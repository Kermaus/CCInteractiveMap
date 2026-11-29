-- agent.lua v1 - reports this cannon to the map hub over rednet (ender/wireless modem)
--
-- Runs next to arty.lua or arty_lite.lua on the same computer and sends a short
-- message every few seconds: name, position, range, colour, mobile or fixed.
-- It does not touch the cannon and does not change arty / arty_lite.
--
-- Usage:
--   agent                       first run asks a few questions, then reports (prints a line each time)
--   agent bg                    report silently (for startup or a second tab)
--   agent status                show the settings and one reading
--   agent set name <text>       device name shown on the map
--   agent set kind arty|lite    which program runs on this computer
--   agent set mobile yes|no     moving platform or fixed base
--   agent set color <r> <g> <b> marker colour, 0-255 each
--   agent set range <blocks>|auto   range circle; auto = max range from arty's charges and length
--   agent set interval <sec>    seconds between messages (default 3)

local args = { ... }

local PROTOCOL = "artynet"
local CFG_FILE = "agent.cfg"
-- same physics constants as arty.lua (used only to work out the max range circle)
local GRAVITY, DRAG, SPEED_PER_CHARGE = 0.05, 0.01, 2.0

local PALETTE = {
  { 255, 80, 80 }, { 80, 200, 255 }, { 120, 255, 120 }, { 255, 200, 60 },
  { 200, 120, 255 }, { 255, 140, 0 }, { 0, 230, 200 }, { 255, 105, 180 },
}

------------------------------------------------------------
-- settings
------------------------------------------------------------
local cfg = {}

local function loadCfg()
  cfg = {}
  if fs.exists(CFG_FILE) then
    local f = fs.open(CFG_FILE, "r")
    local t = textutils.unserialize(f.readAll())
    f.close()
    if type(t) == "table" then cfg = t end
  end
end

local function saveCfg()
  local f = fs.open(CFG_FILE, "w")
  f.write(textutils.serialize(cfg))
  f.close()
end

local function readTable(file)
  if not fs.exists(file) then return {} end
  local f = fs.open(file, "r")
  local t = textutils.unserialize(f.readAll())
  f.close()
  if type(t) == "table" then return t end
  return {}
end

local function detectKind()
  if fs.exists("arty.cfg") then return "arty" end
  if fs.exists("arty_lite.cfg") then return "lite" end
  return "arty"
end

local function fillDefaults()
  local id = os.getComputerID()
  cfg.name = cfg.name or os.getComputerLabel() or ("cannon" .. id)
  cfg.kind = cfg.kind or detectKind()
  if cfg.mobile == nil then cfg.mobile = false end
  cfg.color = cfg.color or PALETTE[(id % #PALETTE) + 1]
  cfg.interval = cfg.interval or 3
end

local function cannonCfg()
  return readTable(cfg.kind == "lite" and "arty_lite.cfg" or "arty.cfg")
end

------------------------------------------------------------
-- hardware and position
------------------------------------------------------------
local hw = {}

local function findHardware()
  if not hw.mount then hw.mount = peripheral.find("cannon_mount") end
  if not hw.nav then hw.nav = peripheral.find("navigation_table") end
  if not hw.alt then hw.alt = peripheral.find("altitude_sensor") end
end

local samples = {}

-- ship version of arty: position of the mount from the navigation table (same maths as arty.lua)
local function readShip(c)
  if not hw.nav then return nil, "navigation_table not found" end
  local nav, alt = hw.nav, hw.alt
  local raw = {}
  pcall(parallel.waitForAll,
    function() raw.hasT = nav.hasTarget() end,
    function() raw.D = nav.getDistanceToTarget() end,
    function() raw.dy = nav.getVerticalOffsetToTarget() end,
    function() raw.h = nav.getHeading() end,
    function() raw.b = nav.getBearing() end,
    function() if alt then raw.y = alt.getHeight() end end
  )
  if not raw.hasT then return nil, "nav table has no target" end
  if not (raw.D and raw.dy and raw.h and raw.b) then return nil, "nav table returned no data" end
  if not raw.y then return nil, "altitude sensor not found" end

  local origin = c.origin or { 0, 0 }
  local arrow = c.arrow or 0
  local ytrim = c.ytrim or 0
  local offset = c.offset or { 0, 0, 0 }
  local smooth = c.smooth or 3

  local dh = math.sqrt(math.max(0, raw.D * raw.D - raw.dy * raw.dy))
  local phi = math.rad(raw.h - raw.b + arrow)
  local tx = origin[1] - dh * math.sin(phi)
  local tz = origin[2] - dh * math.cos(phi)
  local ty = raw.y + ytrim

  local hr = math.rad(raw.h)
  local f, r, u = offset[1], offset[2], offset[3]
  local mx = tx + f * math.sin(hr) - r * math.cos(hr)
  local mz = tz + f * math.cos(hr) + r * math.sin(hr)
  local my = ty + u

  samples[#samples + 1] = { mx, my, mz }
  while #samples > smooth do table.remove(samples, 1) end
  local sx, sy, sz = 0, 0, 0
  for _, s in ipairs(samples) do
    sx, sy, sz = sx + s[1], sy + s[2], sz + s[3]
  end
  local n = #samples
  return { x = sx / n, y = sy / n, z = sz / n }
end

local function readPos(c)
  if cfg.kind == "lite" then
    if not hw.mount then return nil, "cannon_mount not found" end
    local ok, info = pcall(hw.mount.getInfo)
    if not (ok and type(info) == "table" and info.x and info.y and info.z) then
      return nil, "cannon reports no coordinates"
    end
    return { x = info.x, y = info.y, z = info.z }
  end

  if c.platform == "ground" then
    if c.pos then return { x = c.pos[1], y = c.pos[2], z = c.pos[3] } end
    if gps then
      local x, y, z = gps.locate(1)
      if x then return { x = x, y = y, z = z } end
    end
    return nil, "no position (arty set pos x y z)"
  end

  return readShip(c)
end

------------------------------------------------------------
-- max range (same flight model as arty.lua, target at the mount's height)
------------------------------------------------------------
local function flight(theta, speed, height, length)
  local th = math.rad(theta)
  local c, s = math.cos(th), math.sin(th)
  local x = length * c
  local y = height + length * s
  local vx, vy = speed * c, speed * s
  for _ = 1, 8000 do
    local nx, ny = x + vx, y + vy
    if y > 0 and ny <= 0 then
      local f = y / (y - ny)
      return x + (nx - x) * f
    end
    x, y = nx, ny
    vy = vy - GRAVITY
    vx = vx * (1 - DRAG)
    vy = vy * (1 - DRAG)
    if y <= 0 and vy < 0 then return nil end
  end
  return nil
end

local function maxRange(speed, length)
  local best, bestA
  for a = 0, 89 do
    local r = flight(a, speed, 0, length)
    if r and (not best or r > best) then best, bestA = r, a end
  end
  if not best then return nil end
  local lo, hi = math.max(0, bestA - 1), bestA + 1
  local g = (math.sqrt(5) - 1) / 2
  local function f(t) return flight(t, speed, 0, length) or -1 end
  local c1, c2 = hi - g * (hi - lo), lo + g * (hi - lo)
  for _ = 1, 40 do
    if f(c1) > f(c2) then hi = c2 else lo = c1 end
    c1, c2 = hi - g * (hi - lo), lo + g * (hi - lo)
  end
  return f((lo + hi) / 2)
end

local rcache = { key = nil, val = nil }

local function rangeFor(c)
  if cfg.range then return cfg.range end
  local charges, length = c.charges or 0, c.length or 0
  if charges <= 0 then return nil end
  local key = charges .. "/" .. length
  if rcache.key ~= key then
    rcache.key = key
    rcache.val = maxRange(SPEED_PER_CHARGE * charges, length)
  end
  return rcache.val
end

------------------------------------------------------------
-- message
------------------------------------------------------------
local function snapshot()
  findHardware()
  local c = cannonCfg()
  local pos, why = readPos(c)
  return {
    v = 1,
    id = os.getComputerID(),
    name = cfg.name,
    kind = cfg.kind,
    mobile = cfg.mobile,
    color = cfg.color,
    x = pos and pos.x or nil,
    y = pos and pos.y or nil,
    z = pos and pos.z or nil,
    range = rangeFor(c),
    minrange = c.minrange or 30,
    fix = (pos ~= nil),
    why = why,
    t = os.epoch("utc"),
  }
end

local function line(m)
  if m.fix then
    return ("%s  %d %d %d  range %s"):format(m.name, math.floor(m.x + 0.5), math.floor(m.y + 0.5),
      math.floor(m.z + 0.5), m.range and tostring(math.floor(m.range + 0.5)) or "-")
  end
  return m.name .. "  NO FIX: " .. tostring(m.why)
end

local function openModems()
  local opened = false
  for _, name in ipairs(peripheral.getNames()) do
    if peripheral.getType(name) == "modem" then
      local m = peripheral.wrap(name)
      if m.isWireless and m.isWireless() then
        rednet.open(name)
        opened = true
      end
    end
  end
  return opened
end

local function run(silent)
  if not openModems() then error("no wireless/ender modem found", 0) end
  if not silent then print("agent " .. cfg.name .. " (" .. cfg.kind .. ", " ..
    (cfg.mobile and "mobile" or "fixed") .. "), Ctrl+T to stop") end
  while true do
    local ok, msg = pcall(snapshot)
    if not ok then
      msg = {
        v = 1, id = os.getComputerID(), name = cfg.name, kind = cfg.kind,
        mobile = cfg.mobile, color = cfg.color, fix = false, why = tostring(msg),
        t = os.epoch("utc"),
      }
    end
    rednet.broadcast(msg, PROTOCOL)
    if not silent then print(line(msg)) end
    sleep(cfg.interval or 3)
  end
end

------------------------------------------------------------
-- commands
------------------------------------------------------------
local function ask(q, default)
  write(q .. (default and (" [" .. tostring(default) .. "]") or "") .. " ")
  local s = read()
  if s == nil or s == "" then return default end
  return s
end

local function setup()
  print("agent setup (answers are saved in " .. CFG_FILE .. ")")
  cfg.name = ask("device name:", cfg.name)
  local kind = ask("program on this computer (arty / lite):", cfg.kind)
  if kind == "arty" or kind == "lite" then cfg.kind = kind end
  local mob = ask("moving platform? (y/n):", cfg.mobile and "y" or "n")
  cfg.mobile = (mob == "y" or mob == "yes")
  saveCfg()
end

local function clamp255(v) return math.max(0, math.min(255, math.floor(v + 0.5))) end

local function cmdSet(a)
  local key, val = a[2], a[3]
  if not key then
    print("keys: name kind mobile color range interval")
    return
  end
  if key == "name" then
    if not val then print("usage: agent set name <text>") return end
    cfg.name = table.concat(a, " ", 3)
  elseif key == "kind" then
    if val ~= "arty" and val ~= "lite" then print("kind: arty or lite") return end
    cfg.kind = val
  elseif key == "mobile" then
    cfg.mobile = (val == "yes" or val == "y" or val == "true")
  elseif key == "color" then
    local r, g, b = tonumber(a[3]), tonumber(a[4]), tonumber(a[5])
    if not (r and g and b) then print("usage: agent set color <r> <g> <b>  (0-255)") return end
    cfg.color = { clamp255(r), clamp255(g), clamp255(b) }
  elseif key == "range" then
    if val == "auto" then
      cfg.range = nil
    else
      local n = tonumber(val)
      if not n or n <= 0 then print("usage: agent set range <blocks>|auto") return end
      cfg.range = n
    end
  elseif key == "interval" then
    local n = tonumber(val)
    if not n or n < 1 then print("usage: agent set interval <seconds>  (1 or more)") return end
    cfg.interval = n
  else
    print("unknown key: " .. key)
    return
  end
  saveCfg()
  print("saved")
end

local function cmdStatus()
  print("name " .. cfg.name .. "  kind " .. cfg.kind .. "  " .. (cfg.mobile and "mobile" or "fixed"))
  print("color " .. table.concat(cfg.color, " ") .. "  interval " .. cfg.interval ..
    "  range " .. (cfg.range and tostring(cfg.range) or "auto"))
  print("id " .. os.getComputerID() .. "  protocol " .. PROTOCOL)
  local ok, m = pcall(snapshot)
  if ok then print(line(m)) else print("error: " .. tostring(m)) end
end

------------------------------------------------------------
local firstRun = not fs.exists(CFG_FILE)
loadCfg()
fillDefaults()

local cmd = args[1]
if cmd == "set" then
  cmdSet(args)
elseif cmd == "status" then
  cmdStatus()
elseif cmd == "bg" then
  if firstRun then
    printError("run  agent  once to set it up")
    return
  end
  local ok, e = pcall(run, true)
  if not ok and tostring(e) ~= "Terminated" then printError(tostring(e)) end
else
  if firstRun then setup() end
  local ok, e = pcall(run, false)
  if not ok and tostring(e) ~= "Terminated" then printError(tostring(e)) end
end
