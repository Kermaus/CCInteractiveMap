-- map.lua - interactive map + cannon network for CC:Tweaked + CC:DirectGPU (v3)
--
-- Usage:   map            start the viewer (also acts as the hub: it listens for agent.lua)
--          map update     download the newest map.lua from GitHub and start it
--          map refresh    re-download the local overview image
--
-- Controls: drag = pan, "+" / "-" / "fit" buttons (left) = zoom,
--           tap a marker or a row in the right panel = select a device,
--           tap an empty spot (hold still ~0.3 s) = coordinate marker with distance to the selected device,
--           "Center" button = centre the map on the selected device,
--           on the computer: arrow keys, "=" and "-" zoom/pan, Q = quit.
--
-- v3: devices from the network (agent.lua) are shown as coloured markers; the
-- selected one gets a range circle and an info block; offline devices turn grey.

local BASE = "https://raw.githubusercontent.com/Kermaus/CCInteractiveMap/refs/heads/main/map_test/"
local SELF_URL = "https://raw.githubusercontent.com/Kermaus/CCInteractiveMap/refs/heads/main/map.lua"
local PROTOCOL = "artynet"

local MAX_PARALLEL = 4     -- simultaneous tile downloads
local CACHE_LIMIT  = 60    -- tiles kept in memory
local PREFETCH_PX  = 500   -- also download tiles this far outside the screen
local MOVE_MS      = 350   -- after this long without movement the sharp level is drawn
local MARK_MS      = 300   -- hold still this long for a tap
local MAX_TARGET   = 4000  -- DirectGPU refuses JPEG targets of 4096 px and more
local OFFLINE_MS   = 10000 -- no message for this long = device offline
local DEVICE_RENDER_MS = 700  -- at most one redraw per this time because of device updates
local HIT_PX       = 16    -- how close a tap must be to a marker
local PANEL_W      = 230
local CLEAR_EVERY_FRAME = false  -- true = always clear the screen first (more flicker, no stale pixels)
local L0_FILE      = "map_l0.b64"
local INDEX_FILE   = "map_index_cache.lua"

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
-- display and network
------------------------------------------------------------
local gpu = peripheral.find("directgpu")
if not gpu then error("no directgpu peripheral found", 0) end
local display = gpu.autoDetectAndCreateDisplay()
local info = gpu.getDisplayInfo(display)
local W, H = info.pixelWidth, info.pixelHeight
local VW = W - PANEL_W                -- width of the map area; the panel is on the right
print(("display %dx%d px (map area %d). Q = quit"):format(W, H, VW))

local netOK = false
for _, name in ipairs(peripheral.getNames()) do
  if peripheral.getType(name) == "modem" then
    local m = peripheral.wrap(name)
    if m.isWireless and m.isWireless() then
      rednet.open(name)
      netOK = true
    end
  end
end
if not netOK then print("warning: no wireless/ender modem, devices will not show up") end

------------------------------------------------------------
-- view state
------------------------------------------------------------
local fit = math.min(VW / MAPW, H / MAPH)
local SCALES = {}
for _, s in ipairs({ 0.125, 0.25, 0.5, 1, 2 }) do
  if s > fit * 1.05 then SCALES[#SCALES + 1] = s end
end
table.insert(SCALES, 1, fit)

local zi = 1
local scale = SCALES[zi]
local cx, cz = MAPW / 2, MAPH / 2   -- view centre, in blocks from the map's top-left corner

local dirty = true
local devDirty = false
local lastRenderAt = 0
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
-- devices (from agent.lua)
------------------------------------------------------------
local devices = {}   -- computer id -> last message (+ seen, lx/ly/lz = last known position)
local selected       -- id of the selected device
local page = 0
local lastSig = ""
local lastSigAt = 0

local function isOnline(d, t) return (t or now()) - d.seen < OFFLINE_MS end

local function colorKey(d)
  local c = d.color or {}
  return tostring(c[1]) .. "," .. tostring(c[2]) .. "," .. tostring(c[3])
end

local function sortedDevices()
  local list = {}
  for _, d in pairs(devices) do list[#list + 1] = d end
  table.sort(list, function(a, b)
    local an, bn = tostring(a.name):lower(), tostring(b.name):lower()
    if an ~= bn then return an < bn end
    return a.id < b.id
  end)
  return list
end

local function onDevice(m)
  local old = devices[m.id]
  m.seen = now()
  if m.fix and m.x then
    m.lx, m.ly, m.lz = m.x, m.y, m.z
  elseif old then
    m.lx, m.ly, m.lz = old.lx, old.ly, old.lz
  end
  devices[m.id] = m
  if not old then devDirty = true return end
  if now() - old.seen >= OFFLINE_MS then devDirty = true end
  if old.fix ~= m.fix or old.name ~= m.name or old.range ~= m.range
     or old.mobile ~= m.mobile or colorKey(old) ~= colorKey(m) then
    devDirty = true
  end
  if m.lx and not old.lx then devDirty = true end
  if m.lx and old.lx and (math.abs(m.lx - old.lx) + math.abs(m.lz - old.lz)) * scale >= 2 then
    devDirty = true
  end
end

-- notices devices going offline / coming back
local function checkSig()
  local t = now()
  local parts = {}
  for id, d in pairs(devices) do
    parts[#parts + 1] = id .. (isOnline(d, t) and "1" or "0")
  end
  table.sort(parts)
  local sig = table.concat(parts, ",")
  if sig ~= lastSig then
    lastSig = sig
    devDirty = true
  end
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

-- all grid cells of a level that touch the map area (plus a ring of `ring` screen pixels)
local function cellsFor(lv, vx0, vz0, ring)
  local ppb = lv.px_per_block
  local rb = ring / scale
  local x0 = math.max(0, (vx0 - rb) * ppb)
  local y0 = math.max(0, (vz0 - rb) * ppb)
  local x1 = math.min(lv.w, (vx0 + VW / scale + rb) * ppb)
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
        on = (sx1 > 0 and sx0 < VW and sy1 > 0 and sy0 < H),
        d = ((sx0 + sx1) / 2 - VW / 2) ^ 2 + ((sy0 + sy1) / 2 - H / 2) ^ 2,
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

  local vx0 = cx - VW / (2 * scale)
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
  if vx0 < 0 or vz0 < 0 or vx0 + VW / scale > MAPW or vz0 + H / scale > MAPH then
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
-- drawing helpers
------------------------------------------------------------
local function drawJpeg(b64, x, y, w, h)
  if w < 1 or h < 1 or w > MAX_TARGET or h > MAX_TARGET then return end
  local ok, err = pcall(gpu.loadJPEGRegionBytes, display, b64, x, y, w, h)
  if not ok and tostring(err) ~= lastError then
    lastError = tostring(err)
    print("draw error: " .. lastError)
  end
end

local function txt(s, x, y, r, g, b, size)
  local ok, err = pcall(gpu.drawText, display, s, x, y, r, g, b, "Arial", size or 14, "bold")
  if not ok and tostring(err) ~= lastError then
    lastError = tostring(err)
    print("text error: " .. lastError)
  end
end

local function trunc(s, n)
  s = tostring(s)
  if #s > n then return s:sub(1, n - 1) .. "." end
  return s
end

-- map-relative blocks <-> screen pixels for a given plan
local function toScreen(bx, bz, P)
  return rnd((bx - P.vx0) * scale), rnd((bz - P.vz0) * scale)
end

------------------------------------------------------------
-- left buttons, panel layout
------------------------------------------------------------
local BTN = {
  { label = "+",   x = 8, y = 34,  w = 44, h = 44, act = "in" },
  { label = "-",   x = 8, y = 84,  w = 44, h = 44, act = "out" },
  { label = "fit", x = 8, y = 134, w = 44, h = 44, act = "fit" },
}

local PX = VW                      -- left edge of the panel
local LIST_Y, ROW_H, ROWS = 34, 24, 14
local PAGE_Y = LIST_Y + ROWS * ROW_H + 4
local INFO_Y = PAGE_Y + 38
local CENTER_Y = H - 44

local function devPos(d)
  if d and d.lx then return d.lx - OX, d.lz - OZ end
  return nil
end

local function drawDevices(P)
  local t = now()
  local sel = selected and devices[selected]

  -- range circle of the selected device
  if sel then
    local bx, bz = devPos(sel)
    if bx then
      local sx, sy = toScreen(bx, bz, P)
      local c = sel.color or { 255, 255, 255 }
      if sel.range then
        local rpx = sel.range * scale
        if rpx >= 3 and rpx <= 2500 then
          gpu.drawCircle(display, sx, sy, rpx, c[1], c[2], c[3], false)
          if rpx > 2 then gpu.drawCircle(display, sx, sy, rpx - 1, c[1], c[2], c[3], false) end
        end
      end
      if sel.minrange then
        local mpx = sel.minrange * scale
        if mpx >= 3 and mpx <= 2500 then
          gpu.drawCircle(display, sx, sy, mpx, math.floor(c[1] / 2), math.floor(c[2] / 2), math.floor(c[3] / 2), false)
        end
      end
    end
  end

  -- markers
  for _, d in ipairs(sortedDevices()) do
    local bx, bz = devPos(d)
    if bx then
      local sx, sy = toScreen(bx, bz, P)
      if sx > -16 and sx < VW + 16 and sy > -16 and sy < H + 16 then
        local c = d.color or { 200, 200, 200 }
        local on = isOnline(d, t)
        gpu.drawCircle(display, sx, sy, 9, 0, 0, 0, true)
        if on then
          gpu.drawCircle(display, sx, sy, 7, c[1], c[2], c[3], true)
        else
          gpu.drawCircle(display, sx, sy, 7, 100, 100, 100, true)
        end
        if d.id == selected then
          gpu.drawCircle(display, sx, sy, 13, 255, 255, 255, false)
          gpu.drawCircle(display, sx, sy, 14, 255, 255, 255, false)
        end
      end
    end
  end
end

local function drawMark(P)
  if not mark then return end
  local sx, sy = toScreen(mark.x, mark.z, P)
  if sx > -12 and sx < VW + 12 and sy > -12 and sy < H + 12 then
    gpu.fillRect(display, sx - 12, sy - 1, 25, 3, 255, 0, 255)
    gpu.fillRect(display, sx - 1, sy - 12, 3, 25, 255, 0, 255)
  end
  gpu.fillRect(display, 0, H - 26, 300, 26, 0, 0, 0)
  txt(("X %d   Z %d"):format(math.floor(OX + mark.x), math.floor(OZ + mark.z)),
    6, H - 23, 255, 0, 255, 16)
end

local function drawPanel()
  local t = now()
  gpu.fillRect(display, PX, 0, PANEL_W, H, 18, 20, 28)
  gpu.fillRect(display, PX, 0, 2, H, 60, 64, 80)

  local list = sortedDevices()
  local online = 0
  for _, d in ipairs(list) do if isOnline(d, t) then online = online + 1 end end
  txt(("Devices %d (%d online)"):format(#list, online), PX + 10, 8, 255, 255, 255, 15)

  local pages = math.max(1, math.ceil(#list / ROWS))
  if page > pages - 1 then page = pages - 1 end

  for r = 1, ROWS do
    local d = list[page * ROWS + r]
    if not d then break end
    local y = LIST_Y + (r - 1) * ROW_H
    local on = isOnline(d, t)
    if d.id == selected then gpu.fillRect(display, PX + 4, y, PANEL_W - 8, ROW_H - 2, 50, 56, 80) end
    local c = d.color or { 200, 200, 200 }
    if on then
      gpu.fillRect(display, PX + 10, y + 5, 12, 12, c[1], c[2], c[3])
      txt(trunc(d.name, 17), PX + 28, y + 3, 255, 255, 255, 14)
    else
      gpu.fillRect(display, PX + 10, y + 5, 12, 12, 90, 90, 90)
      txt(trunc(d.name, 17), PX + 28, y + 3, 140, 140, 140, 14)
    end
    local sr, sg, sb = 80, 220, 80
    if not on then sr, sg, sb = 220, 60, 60 elseif not d.fix then sr, sg, sb = 255, 170, 0 end
    gpu.fillRect(display, PX + PANEL_W - 20, y + 7, 8, 8, sr, sg, sb)
  end

  if pages > 1 then
    gpu.fillRect(display, PX + 8, PAGE_Y, 60, 28, 40, 44, 60)
    gpu.fillRect(display, PX + PANEL_W - 68, PAGE_Y, 60, 28, 40, 44, 60)
    txt("<", PX + 32, PAGE_Y + 5, 255, 255, 255, 16)
    txt(">", PX + PANEL_W - 44, PAGE_Y + 5, 255, 255, 255, 16)
    txt((page + 1) .. "/" .. pages, PX + PANEL_W / 2 - 14, PAGE_Y + 7, 200, 200, 200, 13)
  end

  -- info block of the selected device
  local sel = selected and devices[selected]
  if sel then
    local y = INFO_Y
    local function line(s, r, g, b)
      txt(s, PX + 10, y, r or 220, g or 220, b or 220, 13)
      y = y + 20
    end
    local c = sel.color or { 255, 255, 255 }
    line(trunc(sel.name, 22), c[1], c[2], c[3])
    line(tostring(sel.kind) .. (sel.mobile and ", mobile" or ", fixed"))
    local on = isOnline(sel, t)
    if sel.lx then
      line(("X %d  Y %d  Z %d"):format(rnd(sel.lx), rnd(sel.ly or 0), rnd(sel.lz)))
    else
      line("position unknown")
    end
    line("range " .. (sel.range and tostring(rnd(sel.range)) or "-") ..
         "  min " .. tostring(rnd(sel.minrange or 0)))
    if not on then
      line("OFFLINE", 220, 60, 60)
    elseif not sel.fix then
      line("NO FIX", 255, 170, 0)
      if sel.why then line(trunc(sel.why, 24), 255, 170, 0) end
    else
      line("online", 80, 220, 80)
    end

    local bx, bz = devPos(sel)
    if mark and bx then
      local dist = math.sqrt((mark.x - bx) ^ 2 + (mark.z - bz) ^ 2)
      line(("mark: %d blocks"):format(rnd(dist)))
      if sel.range and dist > sel.range then
        line("OUT OF RANGE", 220, 60, 60)
      elseif dist < (sel.minrange or 0) then
        line("TOO CLOSE", 255, 170, 0)
      elseif sel.range then
        line("IN RANGE", 80, 220, 80)
      end
    end

    if bx then
      gpu.fillRect(display, PX + 10, CENTER_Y, PANEL_W - 20, 34, 40, 44, 60)
      txt("Center", PX + PANEL_W / 2 - 28, CENTER_Y + 8, 255, 255, 255, 16)
    end
  else
    txt("tap a device", PX + 10, INFO_Y, 150, 150, 150, 13)
  end
end

local function drawUi(P, nDrawn)
  gpu.fillRect(display, 0, 0, 340, 24, 0, 0, 0)
  local s = ("x%.2f  L%d  tiles %d  net %d"):format(scale, P.D.id, nDrawn, nPending)
  if lastError then s = s .. "  ERR" end
  txt(s, 6, 3, 255, 255, 255, 14)

  for _, b in ipairs(BTN) do
    gpu.fillRect(display, b.x, b.y, b.w, b.h, 30, 30, 40)
    txt(b.label, b.x + 8, b.y + 10, 255, 255, 255, 18)
  end
end

local function render()
  frame = frame + 1
  lastRenderAt = now()
  devDirty = false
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

  drawDevices(P)
  drawMark(P)
  drawPanel()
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

local function panelClick(x, y)
  local list = sortedDevices()
  if y >= LIST_Y and y < LIST_Y + ROWS * ROW_H then
    local d = list[page * ROWS + math.floor((y - LIST_Y) / ROW_H) + 1]
    if d then
      selected = d.id
      dirty = true
    end
  elseif y >= PAGE_Y and y < PAGE_Y + 28 then
    local pages = math.max(1, math.ceil(#list / ROWS))
    if x < PX + PANEL_W / 2 then
      page = math.max(0, page - 1)
    else
      page = math.min(pages - 1, page + 1)
    end
    dirty = true
  elseif selected and y >= CENTER_Y and y < CENTER_Y + 34 then
    local bx, bz = devPos(devices[selected])
    if bx then
      cx, cz = bx, bz
      clampView()
      lastMove = 0
      dirty = true
    end
  end
end

-- a short tap on the map: select a marker if one is under the finger, else place the coordinate marker
local function mapTap(x, y)
  local vx0 = cx - VW / (2 * scale)
  local vz0 = cz - H / (2 * scale)
  local best, bestD
  for _, d in pairs(devices) do
    local bx, bz = devPos(d)
    if bx then
      local sx, sy = rnd((bx - vx0) * scale), rnd((bz - vz0) * scale)
      local dd = (sx - x) ^ 2 + (sy - y) ^ 2
      if dd <= HIT_PX * HIT_PX and (not bestD or dd < bestD) then best, bestD = d, dd end
    end
  end
  if best then
    selected = best.id
  else
    mark = { x = vx0 + x / scale, z = vz0 + y / scale }
    print(("marker: X %d  Z %d"):format(math.floor(OX + mark.x), math.floor(OZ + mark.z)))
  end
  dirty = true
end

local function handleEvent(e)
  local ts = e.timestamp or now()
  if e.type == "mouse_click" then
    lastX, lastY, lastT = e.x, e.y, ts
    if e.x >= PX then
      dragging = false
      pendingMark = nil
      panelClick(e.x, e.y)
    elseif onButton(e.x, e.y) then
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

      -- held still long enough: a tap on the map
      if pendingMark and now() - pendingMark.t > MARK_MS then
        local pm = pendingMark
        pendingMark = nil
        mapTap(pm.x, pm.y)
      end

      -- stopped moving: bring back the sharp tiles
      local moving = (now() - lastMove) < MOVE_MS
      if wasMoving and not moving then dirty = true end
      wasMoving = moving

      -- devices going offline / coming back
      if now() - lastSigAt > 500 then
        lastSigAt = now()
        checkSig()
      end
      if devDirty and now() - lastRenderAt > DEVICE_RENDER_MS then dirty = true end

      if dirty then
        dirty = false
        render()
      elseif nPending < MAX_PARALLEL then
        schedule(plan())
      end
      timer = os.startTimer(0.05)
    elseif ev == "rednet_message" then
      local msg = e[3]
      if e[4] == PROTOCOL and type(msg) == "table" and msg.id then onDevice(msg) end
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
