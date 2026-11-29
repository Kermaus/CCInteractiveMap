-- map.lua - interactive map viewer for CC:Tweaked + CC:DirectGPU (v2)
--
-- Usage:   map            start the viewer
--          map update     download the newest map.lua from GitHub and start it
--          map refresh    re-download the local overview image
--                         (do this after you regenerate and re-upload the tiles)
--
-- Controls: drag = pan, "+" / "-" / "fit" buttons = zoom,
--           short tap (finger held still ~0.3 s) = place a marker and show its coordinates,
--           on the computer: arrow keys, "=" and "-" zoom/pan, Q = quit.
--
-- v2 changes: while you drag, a coarser (lighter) level is drawn and the sharp
-- tiles come back when you stop; the screen is only cleared when there is a gap
-- to fill; coarse tiles are preloaded as a backdrop; hover coordinates were
-- replaced by the tap marker (the mod sends hover events only twice a second).

local BASE = "https://raw.githubusercontent.com/Kermaus/CCInteractiveMap/refs/heads/main/map_test/"

local MAX_PARALLEL = 4     -- simultaneous tile downloads
local CACHE_LIMIT  = 60    -- tiles kept in memory
local PREFETCH_PX  = 500   -- also download tiles this far outside the screen
local MOVE_MS      = 350   -- after this long without movement the sharp level is drawn
local MARK_MS      = 300   -- hold still this long to place the marker
local MAX_TARGET   = 4000  -- DirectGPU refuses JPEG targets of 4096 px and more
local CLEAR_EVERY_FRAME = false  -- true = always clear the screen first (more flicker, no stale pixels)
local L0_FILE      = "map_l0.b64"
local INDEX_FILE   = "map_index_cache.lua"

local SELF_URL = "https://raw.githubusercontent.com/Kermaus/CCInteractiveMap/refs/heads/main/map.lua"

local args = { ... }
local refresh = (args[1] == "refresh")

-- "map update": download the newest map.lua over this file and start it
if args[1] == "update" then
  local prog = shell.getRunningProgram()
  local r = http.get(SELF_URL)
  if not r then
    printError("cannot download " .. SELF_URL)
    return
  end
  local code = r.readAll()
  r.close()
  local f = fs.open(prog, "w")
  f.write(code)
  f.close()
  print("updated, starting...")
  shell.run(prog)
  return
end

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
local levels = index.levels          -- levels[i].id == i - 1, coarsest first
local MAPW, MAPH = index.width_blocks, index.height_blocks
local OX, OZ = index.origin_x, index.origin_z
print(("map %dx%d blocks, origin %d,%d, %d levels"):format(MAPW, MAPH, OX, OZ, #levels))

-- tile grid of every level (tile size is not stored per level, so work it out)
for _, lv in ipairs(levels) do
  local single = (#lv.tiles == 1 and lv.tiles[1].w == lv.w and lv.tiles[1].h == lv.h)
  if single then
    lv.tw, lv.th = lv.w, lv.h
  else
    lv.tw, lv.th = index.tile, index.tile
  end
  lv.ncols = math.ceil(lv.w / lv.tw)
  lv.nrows = math.ceil(lv.h / lv.th)
  lv.cell = {}
  for _, t in ipairs(lv.tiles) do
    lv.cell[rnd(t.y / lv.th) * lv.ncols + rnd(t.x / lv.tw)] = t
  end
end

local L0 = levels[1]
local L0B64
do
  local t = L0.tiles[1]
  if not refresh and fs.exists(L0_FILE) then
    L0B64 = (readFile(L0_FILE):gsub("%s", ""))
  else
    local body = httpGet(BASE .. t.file)
    if not body then error("cannot download " .. t.file, 0) end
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
local lastMove = 0
local wasMoving = false
local lastX, lastY, lastT
local dragging = false
local pendingMark
local mark                          -- { x = blocks, z = blocks } from the map's top-left corner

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
local watchKeys = {} -- keys of tiles that matter for the current picture

local function tkey(lv, t) return lv.id .. "/" .. t.file end

cache[tkey(L0, L0.tiles[1])] = { data = L0B64, used = 0, pin = true }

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
    if watchKeys[key] then dirty = true end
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
-- planning what to draw
------------------------------------------------------------
local function pickLevel(s)
  for i = 1, #levels do
    if levels[i].px_per_block >= s - 1e-6 then return levels[i] end
  end
  return levels[#levels]
end

-- all grid cells of a level that touch the screen (plus a ring of `ring` screen pixels)
local function cellsFor(lv, vx0, vz0, ring)
  local ppb = lv.px_per_block
  local rb = ring / scale
  local x0 = math.max(0, (vx0 - rb) * ppb)
  local y0 = math.max(0, (vz0 - rb) * ppb)
  local x1 = math.min(lv.w, (vx0 + W / scale + rb) * ppb)
  local y1 = math.min(lv.h, (vz0 + H / scale + rb) * ppb)
  local out = {}
  if x1 <= x0 or y1 <= y0 then return out end
  local i0 = math.floor(x0 / lv.tw)
  local i1 = math.min(lv.ncols - 1, math.floor((x1 - 1e-6) / lv.tw))
  local j0 = math.floor(y0 / lv.th)
  local j1 = math.min(lv.nrows - 1, math.floor((y1 - 1e-6) / lv.th))
  for j = j0, j1 do
    for i = i0, i1 do
      local px, py = i * lv.tw, j * lv.th
      local pw = math.min(lv.tw, lv.w - px)
      local ph = math.min(lv.th, lv.h - py)
      local sx0 = rnd((px / ppb - vx0) * scale)
      local sy0 = rnd((py / ppb - vz0) * scale)
      local sx1 = rnd(((px + pw) / ppb - vx0) * scale)
      local sy1 = rnd(((py + ph) / ppb - vz0) * scale)
      local t = lv.cell[j * lv.ncols + i]
      out[#out + 1] = {
        lv = lv, t = t, key = t and tkey(lv, t),
        x = sx0, y = sy0, w = sx1 - sx0, h = sy1 - sy0,
        on = (sx1 > 0 and sx0 < W and sy1 > 0 and sy0 < H),
        d = ((sx0 + sx1) / 2 - W / 2) ^ 2 + ((sy0 + sy1) / 2 - H / 2) ^ 2,
      }
    end
  end
  return out
end

local function plan()
  local T = pickLevel(scale)
  local moving = (now() - lastMove) < MOVE_MS
  local D = T
  if moving and T.id > 0 then D = levels[T.id] end     -- one level coarser while moving
  local B = (D.id > 0) and levels[D.id] or nil         -- backdrop: coarser than D

  local vx0 = cx - W / (2 * scale)
  local vz0 = cz - H / (2 * scale)

  local dCells = cellsFor(D, vx0, vz0, PREFETCH_PX)
  local bCells = B and cellsFor(B, vx0, vz0, 0) or {}
  local tCells = (D ~= T) and cellsFor(T, vx0, vz0, 0) or {}

  local P = {
    T = T, D = D, B = B, vx0 = vx0, vz0 = vz0,
    gap = false, missing = false,
    fetch = {}, keep = {}, draw = {}, back = {},
  }

  -- outside the map -> something has to be cleared
  if vx0 < 0 or vz0 < 0 or vx0 + W / scale > MAPW or vz0 + H / scale > MAPH then
    P.gap = true
  end

  for _, c in ipairs(dCells) do
    if c.on then
      if not c.t then
        P.gap = true                                    -- unexplored (black) area
      elseif cache[c.key] then
        P.draw[#P.draw + 1] = c
        P.keep[c.key] = true
      else
        P.gap, P.missing = true, true
        P.keep[c.key] = true
      end
    end
    if c.t and not cache[c.key] then
      P.fetch[#P.fetch + 1] = { lv = c.lv, t = c.t, p = (c.on and 1e9 or 2e9) + c.d }
    end
  end

  for _, c in ipairs(bCells) do
    if c.on and c.t then
      P.keep[c.key] = true
      if cache[c.key] then
        P.back[#P.back + 1] = c
      else
        P.fetch[#P.fetch + 1] = { lv = c.lv, t = c.t, p = 0 + c.d }   -- backdrop first
      end
    end
  end

  for _, c in ipairs(tCells) do
    if c.on and c.t then
      P.keep[c.key] = true
      if not cache[c.key] then
        P.fetch[#P.fetch + 1] = { lv = c.lv, t = c.t, p = 3e9 + c.d }
      end
    end
  end

  table.sort(P.fetch, function(a, b) return a.p < b.p end)
  watchKeys = P.keep
  return P
end

local function schedule(P)
  for _, f in ipairs(P.fetch) do
    if nPending >= MAX_PARALLEL then break end
    request(f.lv, f.t)
  end
end

------------------------------------------------------------
-- drawing
------------------------------------------------------------
local function drawJpeg(b64, x, y, w, h)
  if w < 1 or h < 1 or w > MAX_TARGET or h > MAX_TARGET then return end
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

local function drawUi(P, nDrawn)
  gpu.fillRect(display, 0, 0, 340, 24, 0, 0, 0)
  local txt = ("x%.2f  L%d  tiles %d  net %d"):format(scale, P.D.id, nDrawn, nPending)
  if lastError then txt = txt .. "  ERR" end
  gpu.drawText(display, txt, 6, 3, 255, 255, 255, "Arial", 14, "bold")

  for _, b in ipairs(BTN) do
    gpu.fillRect(display, b.x, b.y, b.w, b.h, 30, 30, 40)
    gpu.drawText(display, b.label, b.x + 8, b.y + 10, 255, 255, 255, "Arial", 18, "bold")
  end

  if mark then
    local sx = rnd((mark.x - P.vx0) * scale)
    local sy = rnd((mark.z - P.vz0) * scale)
    if sx > -12 and sx < W + 12 and sy > -12 and sy < H + 12 then
      gpu.fillRect(display, sx - 12, sy - 1, 25, 3, 255, 0, 255)
      gpu.fillRect(display, sx - 1, sy - 12, 3, 25, 255, 0, 255)
    end
    gpu.fillRect(display, 0, H - 26, 300, 26, 0, 0, 0)
    gpu.drawText(display, ("X %d   Z %d"):format(math.floor(OX + mark.x), math.floor(OZ + mark.z)),
      6, H - 23, 255, 0, 255, "Arial", 16, "bold")
  end
end

local function render()
  frame = frame + 1
  local P = plan()

  if P.gap or CLEAR_EVERY_FRAME then gpu.clear(display, 10, 12, 16) end

  -- coarse backdrop only while detailed tiles are still on their way
  if P.missing then
    for _, c in ipairs(P.back) do
      local e = cache[c.key]
      if not e.pin then e.used = frame end
      drawJpeg(e.data, c.x, c.y, c.w, c.h)
    end
    -- last resort: the overview image, if it fits the 4000 px limit
    if #P.back == 0 and P.D.id > 0 then
      drawJpeg(L0B64, rnd(-P.vx0 * scale), rnd(-P.vz0 * scale), rnd(MAPW * scale), rnd(MAPH * scale))
    end
  end

  for _, c in ipairs(P.draw) do
    local e = cache[c.key]
    if not e.pin then e.used = frame end
    drawJpeg(e.data, c.x, c.y, c.w, c.h)
  end

  schedule(P)
  evict(P.keep)
  drawUi(P, #P.draw)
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
    if onButton(e.x, e.y) then
      dragging = false
      pendingMark = nil
    else
      dragging = true
      pendingMark = { x = e.x, y = e.y, t = now() }
    end
  elseif e.type == "mouse_drag" then
    if dragging then
      if pendingMark and math.abs(e.x - pendingMark.x) + math.abs(e.y - pendingMark.y) > 8 then
        pendingMark = nil
      end
      if lastX and ts - lastT < 400 then
        local dx, dy = e.x - lastX, e.y - lastY
        if dx ~= 0 or dy ~= 0 then
          cx = cx - dx / scale
          cz = cz - dy / scale
          clampView()
          lastMove = now()
          dirty = true
        end
      end
      lastX, lastY, lastT = e.x, e.y, ts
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
    cx = cx - step; clampView(); lastMove = now(); dirty = true
  elseif code == keys.right then
    cx = cx + step; clampView(); lastMove = now(); dirty = true
  elseif code == keys.up then
    cz = cz - step; clampView(); lastMove = now(); dirty = true
  elseif code == keys.down then
    cz = cz + step; clampView(); lastMove = now(); dirty = true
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

      -- held still long enough: place the marker
      if pendingMark and now() - pendingMark.t > MARK_MS then
        local vx0 = cx - W / (2 * scale)
        local vz0 = cz - H / (2 * scale)
        mark = { x = vx0 + pendingMark.x / scale, z = vz0 + pendingMark.y / scale }
        print(("marker: X %d  Z %d"):format(math.floor(OX + mark.x), math.floor(OZ + mark.z)))
        pendingMark = nil
        dirty = true
      end

      -- stopped moving: bring back the sharp tiles
      local moving = (now() - lastMove) < MOVE_MS
      if wasMoving and not moving then dirty = true end
      wasMoving = moving

      if dirty then
        dirty = false
        render()
      elseif nPending < MAX_PARALLEL then
        schedule(plan())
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
