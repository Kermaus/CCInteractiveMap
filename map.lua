-- map.lua - interactive map viewer for CC:Tweaked + CC:DirectGPU (v1)
--
-- Usage:   map            start the viewer
--          map refresh    re-download the local overview image
--                         (do this after you regenerate and re-upload the tiles)
--
-- Controls: drag = pan, "+" / "-" / "fit" buttons on the monitor = zoom,
--           arrow keys, "=" and "-" on the computer also work, Q = quit.

local BASE = "https://raw.githubusercontent.com/Kermaus/CCInteractiveMap/refs/heads/main/map_test/"

local MAX_PARALLEL = 4     -- simultaneous tile downloads
local CACHE_LIMIT  = 40    -- tiles kept in memory
local PREFETCH_PX  = 300   -- also download tiles this far outside the screen
local HOVER        = true  -- show block coordinates under the cursor
local L0_FILE      = "map_l0.b64"
local INDEX_FILE   = "map_index_cache.lua"

local args = { ... }
local refresh = (args[1] == "refresh")

local function now() return os.epoch("utc") end
local function rnd(x) return math.floor(x + 0.5) end

------------------------------------------------------------
-- index + local overview image
------------------------------------------------------------
local function httpGet(url)
  local r = http.get(url)
  if not r then return nil end
  local body = r.readAll()
  r.close()
  return body
end

local function readFile(path)
  local f = fs.open(path, "r")
  local s = f.readAll()
  f.close()
  return s
end

local function writeFile(path, data)
  local f = fs.open(path, "w")
  f.write(data)
  f.close()
end

local function loadIndex()
  local txt = httpGet(BASE .. "map_index.lua")
  if txt then
    writeFile(INDEX_FILE, txt)
  elseif fs.exists(INDEX_FILE) then
    txt = readFile(INDEX_FILE)
    print("offline: using the cached index")
  else
    error("cannot download map_index.lua from " .. BASE, 0)
  end
  local fn, err = load(txt, "map_index", "t", {})
  if not fn then error("bad index file: " .. tostring(err), 0) end
  return fn()
end

local index  = loadIndex()
local levels = index.levels
local MAPW, MAPH = index.width_blocks, index.height_blocks
local OX, OZ = index.origin_x, index.origin_z
print(("map %dx%d blocks, origin %d,%d, %d levels"):format(MAPW, MAPH, OX, OZ, #levels))

local L0 = levels[1]
local bgOK = (#L0.tiles == 1)
local L0B64
if bgOK then
  if not refresh and fs.exists(L0_FILE) then
    L0B64 = (readFile(L0_FILE):gsub("%s", ""))
  else
    local body = httpGet(BASE .. L0.tiles[1].file)
    if not body then error("cannot download " .. L0.tiles[1].file, 0) end
    L0B64 = (body:gsub("%s", ""))
    writeFile(L0_FILE, L0B64)
  end
end

------------------------------------------------------------
-- display
------------------------------------------------------------
local gpu = peripheral.find("directgpu")
if not gpu then error("no directgpu peripheral found", 0) end
local display = gpu.autoDetectAndCreateDisplay()
local info = gpu.getDisplayInfo(display)
local W, H = info.pixelWidth, info.pixelHeight
print(("display %dx%d px. Q = quit"):format(W, H))

------------------------------------------------------------
-- view state
------------------------------------------------------------
local fit = math.min(W / MAPW, H / MAPH)
local SCALES = {}
for _, s in ipairs({ 0.125, 0.25, 0.5, 1, 2 }) do
  if s > fit * 1.05 then SCALES[#SCALES + 1] = s end
end
table.insert(SCALES, 1, fit)

local zi = 1
local scale = SCALES[zi]
local cx, cz = MAPW / 2, MAPH / 2   -- view centre, in blocks from the map's top-left corner

local dirty = true
local frame = 0
local lastError
local hoverX, hoverY
local lastHoverKey = ""
local lastHoverDraw = 0
local lastX, lastY, lastT
local dragging = false

local function clampView()
  cx = math.max(0, math.min(MAPW, cx))
  cz = math.max(0, math.min(MAPH, cz))
end

local function setZoom(i)
  zi = math.max(1, math.min(#SCALES, i))
  scale = SCALES[zi]
  dirty = true
end

------------------------------------------------------------
-- tile cache + downloads
------------------------------------------------------------
local cache = {}     -- key -> { data = base64, used = frame, pin = bool }
local pending = {}   -- url -> key
local nPending = 0
local failures = {}  -- key -> time of last failure
local visKeys = {}   -- keys of tiles currently on screen

local function tkey(lv, t) return lv.id .. "/" .. t.file end

if bgOK then
  cache[tkey(L0, L0.tiles[1])] = { data = L0B64, used = 0, pin = true }
end

local function request(lv, t)
  local key = tkey(lv, t)
  local url = BASE .. t.file
  if cache[key] or pending[url] then return end
  if failures[key] and now() - failures[key] < 5000 then return end
  pending[url] = key
  nPending = nPending + 1
  http.request(url)
end

local function onHttp(url, handle, ok)
  local key = pending[url]
  if not key then
    if handle and handle.close then handle.close() end
    return
  end
  pending[url] = nil
  nPending = nPending - 1
  if ok then
    local body = handle.readAll()
    handle.close()
    cache[key] = { data = (body:gsub("%s", "")), used = frame }
    if visKeys[key] then dirty = true end
  else
    failures[key] = now()
    if handle and handle.close then handle.close() end
  end
end

local function evict(keep)
  local n = 0
  for _ in pairs(cache) do n = n + 1 end
  while n > CACHE_LIMIT do
    local oldKey, oldUsed
    for k, v in pairs(cache) do
      if not v.pin and not keep[k] and (not oldUsed or v.used < oldUsed) then
        oldKey, oldUsed = k, v.used
      end
    end
    if not oldKey then break end
    cache[oldKey] = nil
    n = n - 1
  end
end

------------------------------------------------------------
-- layout + drawing
------------------------------------------------------------
local function pickLevel(s)
  for i = 1, #levels do
    if levels[i].px_per_block >= s - 1e-6 then return levels[i] end
  end
  return levels[#levels]
end

-- works out which tiles are on screen and which should be downloaded
local function layout()
  local lv = pickLevel(scale)
  local ppb = lv.px_per_block
  local vx0 = cx - W / (2 * scale)
  local vz0 = cz - H / (2 * scale)
  local vis, fetch, keep = {}, {}, {}
  local missing = false
  for _, t in ipairs(lv.tiles) do
    local sx0 = rnd((t.x / ppb - vx0) * scale)
    local sy0 = rnd((t.y / ppb - vz0) * scale)
    local sx1 = rnd(((t.x + t.w) / ppb - vx0) * scale)
    local sy1 = rnd(((t.y + t.h) / ppb - vz0) * scale)
    local key = tkey(lv, t)
    if sx1 > 0 and sx0 < W and sy1 > 0 and sy0 < H then
      vis[#vis + 1] = { key = key, x = sx0, y = sy0, w = sx1 - sx0, h = sy1 - sy0 }
      keep[key] = true
      if not cache[key] then missing = true end
    end
    if not cache[key]
       and sx1 > -PREFETCH_PX and sx0 < W + PREFETCH_PX
       and sy1 > -PREFETCH_PX and sy0 < H + PREFETCH_PX then
      local dx = (sx0 + sx1) / 2 - W / 2
      local dy = (sy0 + sy1) / 2 - H / 2
      fetch[#fetch + 1] = { lv = lv, t = t, d = dx * dx + dy * dy }
    end
  end
  table.sort(fetch, function(a, b) return a.d < b.d end)
  visKeys = keep
  return { lv = lv, vx0 = vx0, vz0 = vz0, vis = vis, fetch = fetch, keep = keep, missing = missing }
end

local function schedule(L)
  for _, f in ipairs(L.fetch) do
    if nPending >= MAX_PARALLEL then break end
    request(f.lv, f.t)
  end
end

local function drawJpeg(b64, x, y, w, h)
  if w < 1 or h < 1 then return end
  local ok, err = pcall(gpu.loadJPEGRegionBytes, display, b64, x, y, w, h)
  if not ok and tostring(err) ~= lastError then
    lastError = tostring(err)
    print("draw error: " .. lastError)
  end
end

local BTN = {
  { label = "+",   x = W - 52, y = 8,   w = 44, h = 44, act = "in" },
  { label = "-",   x = W - 52, y = 58,  w = 44, h = 44, act = "out" },
  { label = "fit", x = W - 52, y = 108, w = 44, h = 44, act = "fit" },
}

local function drawUi(L, nLoaded)
  gpu.fillRect(display, 0, 0, 340, 24, 0, 0, 0)
  local txt = ("x%.2f  L%d  tiles %d/%d  net %d"):format(scale, L.lv.id, nLoaded, #L.vis, nPending)
  if lastError then txt = txt .. "  ERR" end
  gpu.drawText(display, txt, 6, 3, 255, 255, 255, "Arial", 14, "bold")
  for _, b in ipairs(BTN) do
    gpu.fillRect(display, b.x, b.y, b.w, b.h, 30, 30, 40)
    gpu.drawText(display, b.label, b.x + 8, b.y + 10, 255, 255, 255, "Arial", 18, "bold")
  end
end

local function render()
  frame = frame + 1
  local L = layout()

  gpu.clear(display, 10, 12, 16)

  -- coarse background while detailed tiles are still loading
  if L.missing and bgOK and L.lv.id ~= 0 then
    local bw, bh = rnd(MAPW * scale), rnd(MAPH * scale)
    if bw <= 4000 and bh <= 4000 then
      drawJpeg(L0B64, rnd(-L.vx0 * scale), rnd(-L.vz0 * scale), bw, bh)
    end
  end

  local nLoaded = 0
  for _, v in ipairs(L.vis) do
    local c = cache[v.key]
    if c then
      nLoaded = nLoaded + 1
      if not c.pin then c.used = frame end
      drawJpeg(c.data, v.x, v.y, v.w, v.h)
    end
  end

  schedule(L)
  evict(L.keep)
  drawUi(L, nLoaded)
  gpu.updateDisplay(display)
end

local function drawHover()
  local bx = OX + (cx - W / (2 * scale)) + hoverX / scale
  local bz = OZ + (cz - H / (2 * scale)) + hoverY / scale
  gpu.fillRect(display, 0, H - 26, 300, 26, 0, 0, 0)
  gpu.drawText(display, ("X %d   Z %d"):format(math.floor(bx), math.floor(bz)),
    6, H - 23, 255, 255, 255, "Arial", 16, "bold")
  gpu.updateDisplay(display)
end

------------------------------------------------------------
-- input
------------------------------------------------------------
local function onButton(x, y)
  for _, b in ipairs(BTN) do
    if x >= b.x and x < b.x + b.w and y >= b.y and y < b.y + b.h then
      if b.act == "in" then
        setZoom(zi + 1)
      elseif b.act == "out" then
        setZoom(zi - 1)
      else
        cx, cz = MAPW / 2, MAPH / 2
        setZoom(1)
      end
      return true
    end
  end
  return false
end

local function handleEvent(e)
  local ts = e.timestamp or now()
  if e.type == "mouse_click" then
    lastX, lastY, lastT = e.x, e.y, ts
    dragging = not onButton(e.x, e.y)
  elseif e.type == "mouse_drag" then
    if dragging then
      if lastX and ts - lastT < 400 then
        cx = cx - (e.x - lastX) / scale
        cz = cz - (e.y - lastY) / scale
        clampView()
        dirty = true
      end
      lastX, lastY, lastT = e.x, e.y, ts
    end
  elseif e.type == "mouse_hover" then
    if e.x and e.x >= 0 and e.y >= 0 then
      hoverX, hoverY = e.x, e.y
    else
      hoverX = nil
    end
  end
end

local function pollGpu()
  local n = 0
  while n < 200 do
    local ok, has = pcall(gpu.hasEvents, display)
    if not ok or not has then break end
    local ok2, e = pcall(gpu.pollEvent, display)
    if not ok2 or not e then break end
    n = n + 1
    handleEvent(e)
  end
end

local function handleKey(code)
  local step = 100 / scale
  if code == keys.q then
    return true
  elseif code == keys.equals or code == keys.numPadAdd then
    setZoom(zi + 1)
  elseif code == keys.minus or code == keys.numPadSubtract then
    setZoom(zi - 1)
  elseif code == keys.left then
    cx = cx - step; clampView(); dirty = true
  elseif code == keys.right then
    cx = cx + step; clampView(); dirty = true
  elseif code == keys.up then
    cz = cz - step; clampView(); dirty = true
  elseif code == keys.down then
    cz = cz + step; clampView(); dirty = true
  end
  return false
end

------------------------------------------------------------
-- main loop
------------------------------------------------------------
local function main()
  local timer = os.startTimer(0.05)
  while true do
    local e = { os.pullEventRaw() }
    local ev = e[1]
    if ev == "terminate" then
      return
    elseif ev == "timer" and e[2] == timer then
      pollGpu()
      if dirty then
        dirty = false
        render()
      else
        if nPending < MAX_PARALLEL then schedule(layout()) end
        if HOVER and hoverX then
          local hk = hoverX .. "," .. hoverY .. "," .. frame
          if hk ~= lastHoverKey and now() - lastHoverDraw > 150 then
            lastHoverKey = hk
            lastHoverDraw = now()
            drawHover()
          end
        end
      end
      timer = os.startTimer(0.05)
    elseif ev == "http_success" then
      onHttp(e[2], e[3], true)
    elseif ev == "http_failure" then
      onHttp(e[2], e[4], false)
    elseif ev == "key" then
      if handleKey(e[2]) then return end
    end
  end
end

local ok, err = pcall(main)
pcall(gpu.removeDisplay, display)
if not ok then printError(tostring(err)) end
print("viewer closed")
