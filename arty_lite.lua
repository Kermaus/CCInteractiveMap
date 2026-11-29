-- arty_lite.lua v1.0 : ground version of the cannon aiming program (CC:CBC).
-- Quick method only: powder charges + barrel length, no tables.
-- The cannon position is taken from the cannon mount itself (getInfo x, y, z),
-- so no navigation table, altitude sensor or ship heading is needed.
--
-- Usage:
--   arty_lite <x> <y> <z> [-mot] [-high] [-auto] [-ui]   aim at a target
--   arty_lite last [flags]                                aim at the saved target
--   arty_lite set <key> <value>                           change a saved setting
--   arty_lite status                                      settings and cannon readings
--   arty_lite aim <yaw> <pitch>                           move the cannon by hand
--   arty_lite fire                                        fire once
-- Flags: -mot  keep re-aiming when the cannon position changes
--        -high lobbed arc (default low)   -auto  armed auto-fire (with countdown)
--        -ui   stay on the monitor with buttons, without tracking
-- Everything is shown on the Advanced Monitor above the computer when present.

local args = { ... }

---------------------------------------------------------------------
-- constants and settings
---------------------------------------------------------------------
local GRAVITY = 0.05
local DRAG = 0.01
local SPEED_PER_CHARGE = 2.0      -- blocks/tick per powder charge
local FUSE_MARGIN = 10            -- ticks before impact
local FIRE_HOLD = 0.5             -- seconds the fire signal stays on
local CFG_FILE = "arty_lite.cfg"
local MIN_W, MIN_H = 24, 20       -- smallest monitor (chars) for the dashboard

local DEFAULTS = {
  charges = 0, length = 0,
  zero = 0,                       -- compass bearing (0=N 90=E 180=S 270=W) of yaw 0
  yawsign = 1,                    -- +1 if yaw grows clockwise, -1 otherwise
  pitchmin = -30, pitchmax = 60,  -- mount limits
  tol = 0.3,                      -- degrees: "on target"
  step = 0.1,                     -- degrees: smallest change that is re-sent
  tick = 0.5,                     -- seconds between updates
  minrange = 30,                  -- refuse closer targets
  autoshots = 1, autodelay = 5, autocooldown = 10, autohold = 3,
  monitor = "top",
}

local cfg = {}

local function copy(t)
  if type(t) ~= "table" then return t end
  local r = {}
  for k, v in pairs(t) do r[k] = copy(v) end
  return r
end

local function loadCfg()
  cfg = copy(DEFAULTS)
  if fs.exists(CFG_FILE) then
    local f = fs.open(CFG_FILE, "r")
    local data = textutils.unserialize(f.readAll())
    f.close()
    if type(data) == "table" then
      for k, v in pairs(data) do cfg[k] = v end
    end
  end
end

local function saveCfg()
  local f = fs.open(CFG_FILE, "w")
  f.write(textutils.serialize(cfg))
  f.close()
end

---------------------------------------------------------------------
-- small helpers
---------------------------------------------------------------------
local atan2 = math.atan2 or function(y, x) return math.atan(y, x) end

local function wrap180(a) return (a + 180) % 360 - 180 end
local function f0(v) return string.format("%.0f", v) end
local function f1(v) return string.format("%.1f", v) end
local function xyz(t) return f0(t[1]) .. " " .. f0(t[2]) .. " " .. f0(t[3]) end

---------------------------------------------------------------------
-- physics: tick-by-tick flight (move, then gravity, then drag)
---------------------------------------------------------------------
-- height: mount height above the target plane (negative if the target is higher)
-- Returns range from the mount and flight ticks when the shell comes down
-- through the target plane, or nil.
local function flight(theta, speed, height, length)
  local th = math.rad(theta)
  local c, s = math.cos(th), math.sin(th)
  local x = length * c
  local y = height + length * s
  local vx, vy = speed * c, speed * s
  local ticks = 0
  for _ = 1, 8000 do
    local nx, ny = x + vx, y + vy
    ticks = ticks + 1
    if y > 0 and ny <= 0 then
      local f = y / (y - ny)
      return x + (nx - x) * f, ticks - 1 + f
    end
    x, y = nx, ny
    vy = vy - GRAVITY
    vx = vx * (1 - DRAG)
    vy = vy * (1 - DRAG)
    if y <= 0 and vy < 0 then return nil end
  end
  return nil
end

local function reach(theta, speed, height, length)
  return (flight(theta, speed, height, length))
end

local function bisect(pred, lo, hi)
  for _ = 1, 45 do
    local mid = (lo + hi) / 2
    if pred(mid) then hi = mid else lo = mid end
  end
  return (lo + hi) / 2
end

-- Full solve: both arcs for a horizontal range.
local function solveModel(speed, height, length, rng)
  local out = { maxRange = 0, peak = 0 }
  local best, bestA
  local a = -89
  while a <= 89 do
    local r = reach(a, speed, height, length)
    if r and (not best or r > best) then best, bestA = r, a end
    a = a + 1
  end
  if not best then
    out.lowErr = "shell never reaches the target plane"
    out.highErr = out.lowErr
    return out
  end

  local lo, hi = bestA - 1, bestA + 1
  local g = (math.sqrt(5) - 1) / 2
  local function f(t) return reach(t, speed, height, length) or -1 end
  local c1, c2 = hi - g * (hi - lo), lo + g * (hi - lo)
  for _ = 1, 40 do
    if f(c1) > f(c2) then hi = c2 else lo = c1 end
    c1, c2 = hi - g * (hi - lo), lo + g * (hi - lo)
  end
  local peak = (lo + hi) / 2
  local peakR = f(peak)
  out.maxRange, out.peak = peakR, peak

  if rng > peakR then
    out.lowErr = "out of range (max " .. f0(peakR) .. ")"
    out.highErr = out.lowErr
    return out
  end

  local function pred(t) return (reach(t, speed, height, length) or -1) >= rng end

  if pred(-89) then
    out.lowErr = "target too close (pitch below -89)"
  else
    out.low = { pitch = bisect(pred, -89, peak) }
  end

  if pred(89) then
    out.highErr = "target too close for the high arc"
  else
    out.high = { pitch = bisect(function(t) return not pred(t) end, peak, 89) }
  end
  return out
end

-- Warm start for tracking: secant search near the previous pitch.
-- slope: +1 for the low arc (range grows with pitch), -1 for the high arc.
local function refine(p0, speed, height, length, rng, slope)
  local function f(t)
    local r = reach(t, speed, height, length)
    if not r then return nil end
    return r - rng
  end
  local a = p0
  local fa = f(a)
  if not fa then return nil end
  local b = p0 + 0.3
  local fb = f(b)
  if not fb then return nil end
  if (fb - fa) * slope <= 0 then return nil end
  for _ = 1, 12 do
    if math.abs(fb) < 0.02 then
      if math.abs(b - p0) > 8 then return nil end
      return b
    end
    local d = fb - fa
    if d == 0 then return nil end
    local c = b - fb * (b - a) / d
    if c < -89 or c > 89 then return nil end
    a, fa = b, fb
    b = c
    fb = f(b)
    if not fb then return nil end
  end
  return nil
end

---------------------------------------------------------------------
-- geometry
---------------------------------------------------------------------
-- compass bearing: 0 = north (-Z), 90 = east (+X)
local function bearingTo(dx, dz)
  return math.deg(atan2(dx, -dz)) % 360
end

local function yawFor(bearing, zero, sign)
  return ((bearing - zero) * sign) % 360
end

local ZERO_LETTERS = { N = 0, E = 90, S = 180, W = 270 }

local function parseZero(s)
  local v = ZERO_LETTERS[string.upper(s)]
  if v then return v end
  v = tonumber(s)
  if v then return v % 360 end
  return nil
end

-- Full aim solution. pos = { x, y, z }, tgt = { x, y, z }, arc = "low"/"high"
local function computeAim(pos, tgt, arc, prevPitch)
  local dx, dz = tgt[1] - pos.x, tgt[3] - pos.z
  local rng = math.sqrt(dx * dx + dz * dz)
  local dh = tgt[2] - pos.y
  local bearing = bearingTo(dx, dz)
  local res = {
    rng = rng, dh = dh, bearing = bearing,
    yaw = yawFor(bearing, cfg.zero, cfg.yawsign),
  }
  if cfg.charges <= 0 then
    res.err = "set charges first: arty_lite set charges <n>"
    return res
  end
  local speed = SPEED_PER_CHARGE * cfg.charges
  local height = -dh
  local pitch
  if prevPitch then
    pitch = refine(prevPitch, speed, height, cfg.length, rng, arc == "low" and 1 or -1)
  end
  if not pitch then
    local m = solveModel(speed, height, cfg.length, rng)
    res.maxRange, res.peak = m.maxRange, m.peak
    local shot = m[arc]
    if not shot then
      res.err = m[arc .. "Err"] or "no solution"
      return res
    end
    pitch = shot.pitch
  end
  local _, ticks = flight(pitch, speed, height, cfg.length)
  res.pitch = pitch
  res.ticks = ticks
  if ticks then res.fuse = math.max(0, math.floor(ticks - FUSE_MARGIN)) end
  return res
end

---------------------------------------------------------------------
-- hardware: only the cannon mount; its own coordinates give the position
---------------------------------------------------------------------
local hw = {}

local function mountInfo()
  if not hw.mount then return nil end
  local ok, info = pcall(hw.mount.getInfo)
  if ok and type(info) == "table" then return info end
  return nil
end

local function readPosition()
  local info = mountInfo()
  if not info then return nil, "cannot read the cannon (not assembled?)" end
  if not (info.x and info.y and info.z) then
    return nil, "cannon reports no coordinates"
  end
  return { x = info.x, y = info.y, z = info.z }
end

---------------------------------------------------------------------
-- output: monitor above the computer if there is one, otherwise console
---------------------------------------------------------------------
local ui = { win = nil, old = nil, w = 0, h = 0, color = false, cache = {},
             dash = false, buttons = {} }
local live = false

local function outInit()
  local side = cfg.monitor
  if side and peripheral.isPresent(side) and peripheral.getType(side) == "monitor" then
    local m = peripheral.wrap(side)
    m.setTextScale(0.5)
    local w, h = m.getSize()
    ui.side, ui.w, ui.h = side, w, h
    ui.color = m.isColor()
    ui.win = window.create(m, 1, 1, w, h)
    ui.old = term.redirect(ui.win)
    ui.dash = (w >= MIN_W and h >= MIN_H)
    if ui.color then ui.win.setBackgroundColor(colors.black) end
    ui.win.clear()
    ui.win.setCursorPos(1, 1)
  end
end

local function outClose()
  if ui.old then term.redirect(ui.old) end
end

-- console only (events and errors)
local function con(msg)
  if ui.win then
    local cur = term.redirect(term.native())
    print(msg)
    term.redirect(cur)
  else
    print(msg)
  end
end

-- error: monitor (when not in the live dashboard) and console
local function err(msg)
  if ui.win and not live then
    if ui.color then ui.win.setTextColor(colors.red) end
    print(msg)
    if ui.color then ui.win.setTextColor(colors.white) end
  end
  if ui.win then con(msg) elseif printError then printError(msg) else print(msg) end
end

---------------------------------------------------------------------
-- run state
---------------------------------------------------------------------
local st = {
  state = "IDLE", msg = "", target = nil, arc = "low",
  mot = false, auto = false, running = true, needAim = true,
  pos = nil, aim = nil, cur = nil, lastSent = nil,
  onTarget = false, stable = 0, limit = false,
  shots = 0, lastShot = -1e9, countdownEnd = nil, pendingFire = nil,
  maxRange = nil, report = nil,
}

local function doFire(force)
  local info = mountInfo()
  if info and info.assembled == false then
    st.msg = "cannon is not assembled"
    return false
  end
  if not force and not st.onTarget then
    st.msg = "not on target"
    return false
  end
  hw.mount.fire(true)
  sleep(FIRE_HOLD)
  hw.mount.fire(false)
  st.msg = "FIRED"
  con("fired")
  return true
end

-- read position, solve, send angles when they changed
local function refreshAim()
  local pos, why = readPosition()
  if not pos then
    st.state, st.msg, st.limit = "NO FIX", why or "no position", true
    return
  end
  st.pos = pos
  local prev = st.aim and st.aim.pitch
  local aim = computeAim(pos, st.target, st.arc, prev)
  if aim.maxRange then st.maxRange = aim.maxRange end
  st.aim = aim

  if aim.err then
    st.state, st.msg, st.limit = "NO SOLUTION", aim.err, true
    aim.pitch = nil
    return
  end
  if aim.rng < cfg.minrange then
    st.state, st.msg, st.limit = "TOO CLOSE", "closer than " .. f0(cfg.minrange), true
    return
  end
  if aim.pitch > cfg.pitchmax or aim.pitch < cfg.pitchmin then
    st.state, st.limit = "PITCH LIMIT", true
    st.msg = "needs pitch " .. f1(aim.pitch) .. " (limits " .. f0(cfg.pitchmin)
             .. ".." .. f0(cfg.pitchmax) .. ")"
    return
  end

  st.limit = false
  st.msg = ""
  local ls = st.lastSent
  if not ls or math.abs(wrap180(aim.yaw - ls.yaw)) > cfg.step
     or math.abs(aim.pitch - ls.pitch) > cfg.step then
    hw.mount.setTargetAngles(aim.yaw, aim.pitch)
    st.lastSent = { yaw = aim.yaw, pitch = aim.pitch }
  end
end

-- compare the real cannon angles with the wanted ones
local function checkCannon()
  local info = mountInfo()
  st.cur = info
  local a = st.aim
  if st.limit or not (a and a.pitch and info and info.yaw and info.pitch) then
    st.onTarget, st.stable = false, 0
    return
  end
  local ok = math.abs(wrap180(info.yaw - a.yaw)) < cfg.tol
             and math.abs(info.pitch - a.pitch) < cfg.tol
  if ok then
    st.onTarget = true
    st.stable = st.stable + 1
    st.state = "ON TARGET"
  else
    st.onTarget = false
    st.stable = 0
    st.state = "AIMING"
  end
end

local function autoStep()
  if not st.auto then st.countdownEnd = nil return end
  if st.shots >= cfg.autoshots then
    st.auto, st.countdownEnd = false, nil
    st.msg = "auto-fire finished"
    con("auto-fire finished")
    return
  end
  if not (st.onTarget and st.stable >= cfg.autohold) then
    st.countdownEnd = nil
    return
  end
  local now = os.clock()
  if now - st.lastShot < cfg.autocooldown then return end
  if not st.countdownEnd then
    st.countdownEnd = now + cfg.autodelay
    con("auto-fire in " .. f0(cfg.autodelay) .. " s (STOP cancels)")
    return
  end
  if now >= st.countdownEnd then
    if doFire(false) then
      st.shots = st.shots + 1
      st.lastShot = now
    end
    st.countdownEnd = nil
  end
end

---------------------------------------------------------------------
-- dashboard on the monitor
---------------------------------------------------------------------
local function put(y, text, fg)
  if y < 1 or y > ui.h then return end
  text = string.sub(text, 1, ui.w)
  local key = text .. "|" .. tostring(fg)
  if ui.cache[y] == key then return end
  ui.cache[y] = key
  local win = ui.win
  win.setCursorPos(1, y)
  if ui.color then
    win.setBackgroundColor(colors.black)
    win.setTextColor(fg or colors.white)
  end
  win.write(text .. string.rep(" ", ui.w - #text))
end

local function layoutButtons()
  local w, h = ui.w, ui.h
  local y1, y2 = h - 7, h - 3
  local half, third = math.floor(w / 2), math.floor(w / 3)
  ui.buttons = {
    { id = "fire", x1 = 1, x2 = half - 1, y1 = y1, y2 = y1 + 2 },
    { id = "auto", x1 = half + 1, x2 = w, y1 = y1, y2 = y1 + 2 },
    { id = "track", x1 = 1, x2 = third - 1, y1 = y2, y2 = y2 + 2 },
    { id = "arc", x1 = third + 1, x2 = 2 * third - 1, y1 = y2, y2 = y2 + 2 },
    { id = "stop", x1 = 2 * third + 1, x2 = w, y1 = y2, y2 = y2 + 2 },
  }
end

local function drawButton(b, label, bg, fg)
  if not ui.color then label = "[" .. label .. "]" end
  local key = label .. "|" .. tostring(bg) .. "|" .. tostring(fg)
  if ui.cache[b.id] == key then return end
  ui.cache[b.id] = key
  local win = ui.win
  local width = b.x2 - b.x1 + 1
  for y = b.y1, b.y2 do
    win.setCursorPos(b.x1, y)
    if ui.color then
      win.setBackgroundColor(bg)
      win.setTextColor(fg)
    end
    local line = string.rep(" ", width)
    if y == b.y1 + 1 then
      local pad = math.max(0, math.floor((width - #label) / 2))
      line = string.sub(string.rep(" ", pad) .. label .. string.rep(" ", width), 1, width)
    end
    win.write(line)
  end
  if ui.color then
    win.setBackgroundColor(colors.black)
    win.setTextColor(colors.white)
  end
end

local function stateColor()
  local s = st.state
  if s == "ON TARGET" then return colors.lime end
  if s == "AIMING" then return colors.yellow end
  return colors.red
end

local function drawAll()
  if not (ui.dash and live) then return end
  local a = st.aim or {}
  local cur = st.cur
  put(1, "ARTY  " .. st.state, stateColor())
  put(2, "TGT " .. xyz(st.target))
  put(3, "POS " .. (st.pos and (f0(st.pos.x) .. " " .. f0(st.pos.y) .. " " .. f0(st.pos.z)) or "---"))
  put(4, a.rng and string.format("RNG %.0f  dH %+.0f  %s", a.rng, a.dh, string.upper(st.arc)) or "RNG ---")
  put(5, "YAW " .. (cur and cur.yaw and f1(cur.yaw) or "--") .. " > " .. (a.yaw and f1(a.yaw) or "--"))
  put(6, "PIT " .. (cur and cur.pitch and f1(cur.pitch) or "--") .. " > " .. (a.pitch and f1(a.pitch) or "--"))
  if a.ticks then
    put(7, string.format("FLY %.1fs  FUSE %d", a.ticks / 20, a.fuse or 0))
  else
    put(7, "FLY ---")
  end
  put(8, st.maxRange and ("MAX RANGE " .. f0(st.maxRange)) or "MAX RANGE ---")
  local note = st.msg
  if st.countdownEnd then
    note = "FIRE IN " .. f0(math.max(0, st.countdownEnd - os.clock())) .. "s"
  elseif st.auto then
    note = "AUTO " .. st.shots .. "/" .. cfg.autoshots .. " " .. note
  end
  put(9, note, colors.yellow)

  local pending = st.pendingFire and (os.clock() - st.pendingFire) < 3
  drawButton(ui.buttons[1], pending and "CONFIRM?" or "FIRE",
             pending and colors.orange or colors.red, colors.white)
  drawButton(ui.buttons[2], st.auto and "AUTO ON" or "AUTO OFF",
             st.auto and colors.lime or colors.gray, st.auto and colors.black or colors.white)
  drawButton(ui.buttons[3], st.mot and "TRACK ON" or "TRACK OFF",
             st.mot and colors.lime or colors.gray, st.mot and colors.black or colors.white)
  drawButton(ui.buttons[4], "ARC " .. string.upper(st.arc), colors.blue, colors.white)
  drawButton(ui.buttons[5], (st.mot or st.auto) and "STOP" or "EXIT",
             colors.lightGray, colors.black)
end

local function buttonPressed(id)
  local now = os.clock()
  if id == "fire" then
    if st.pendingFire and now - st.pendingFire < 3 then
      st.pendingFire = nil
      doFire(false)
    else
      st.pendingFire = now
    end
  elseif id == "auto" then
    st.auto = not st.auto
    st.shots, st.countdownEnd = 0, nil
    st.msg = st.auto and "auto-fire armed" or "auto-fire off"
  elseif id == "track" then
    st.mot = not st.mot
    st.needAim = true
  elseif id == "arc" then
    st.arc = (st.arc == "low") and "high" or "low"
    st.aim = nil
    st.needAim = true
  elseif id == "stop" then
    if st.mot or st.auto then
      st.mot, st.auto, st.countdownEnd = false, false, nil
      st.msg = "stopped"
    else
      st.running = false
    end
  end
end

local function handleTouch(x, y)
  for _, b in ipairs(ui.buttons) do
    if x >= b.x1 and x <= b.x2 and y >= b.y1 and y <= b.y2 then
      buttonPressed(b.id)
      return
    end
  end
end

-- console fallback: print only when something really changed
local function consoleReport()
  local a = st.aim
  local r = st.report
  local yaw = a and a.yaw or 0
  local pitch = (a and a.pitch) or 0
  if r and r.state == st.state and r.msg == st.msg
     and math.abs(wrap180(yaw - r.yaw)) < cfg.step
     and math.abs(pitch - r.pitch) < cfg.step then
    return
  end
  st.report = { state = st.state, msg = st.msg, yaw = yaw, pitch = pitch }
  if a and a.pitch then
    con(string.format("%s  yaw %.1f  pitch %.1f  rng %.0f  %s",
        st.state, yaw, pitch, a.rng, st.msg))
  else
    con(st.state .. "  " .. st.msg)
  end
end

---------------------------------------------------------------------
-- main loop (stay running: -mot, -auto, -ui)
---------------------------------------------------------------------
local function step()
  if st.mot or st.needAim then
    refreshAim()
    st.needAim = false
  end
  checkCannon()
  autoStep()
  if ui.dash then drawAll() else consoleReport() end
end

local function runLoop()
  live = ui.dash
  if ui.dash then
    layoutButtons()
    ui.cache = {}
    if ui.color then ui.win.setBackgroundColor(colors.black) end
    ui.win.clear()
  end
  local timer = os.startTimer(0.05)
  while st.running do
    local ev, a, b, c = os.pullEvent()
    if ev == "timer" and a == timer then
      step()
      timer = os.startTimer(cfg.tick)
    elseif ev == "monitor_touch" and ui.dash and a == ui.side then
      handleTouch(b, c)
      if ui.dash then drawAll() end
    elseif ev == "key" and not ui.dash then
      if a == keys.q then
        st.running = false
      elseif a == keys.f then
        local now = os.clock()
        if st.pendingFire and now - st.pendingFire < 3 then
          st.pendingFire = nil
          doFire(false)
        else
          st.pendingFire = now
          con("press F again within 3 s to fire")
        end
      end
    end
  end
  live = false
end

---------------------------------------------------------------------
-- commands
---------------------------------------------------------------------
local function num(s) return tonumber(s) end

local SETTERS = {
  charges = function(a)
    local v = num(a[1]); if not v or v <= 0 then return nil, "charges must be > 0" end
    cfg.charges = v
  end,
  length = function(a)
    local v = num(a[1]); if not v or v < 0 then return nil, "length must be >= 0" end
    cfg.length = v
  end,
  zero = function(a)
    local v = a[1] and parseZero(a[1])
    if not v then return nil, "zero: N E S W or degrees" end
    cfg.zero = v
  end,
  yawsign = function(a)
    local v = num(a[1]); if v ~= 1 and v ~= -1 then return nil, "yawsign: 1 or -1" end
    cfg.yawsign = v
  end,
  monitor = function(a)
    if not a[1] then return nil, "monitor <side>" end
    cfg.monitor = a[1]
  end,
}

for _, key in ipairs({ "pitchmin", "pitchmax", "tol", "step", "tick", "minrange",
                       "autoshots", "autodelay", "autocooldown", "autohold" }) do
  SETTERS[key] = function(a)
    local v = num(a[1])
    if not v then return nil, key .. " <number>" end
    if key == "autoshots" then v = math.max(1, math.floor(v)) end
    if (key == "tick" or key == "step" or key == "tol") and v <= 0 then
      return nil, key .. " must be > 0"
    end
    cfg[key] = v
  end
end

local function cmdSet(a)
  local key = a[2]
  if not key or not SETTERS[key] then
    local names = {}
    for k in pairs(SETTERS) do names[#names + 1] = k end
    table.sort(names)
    print("settings: " .. table.concat(names, " "))
    return
  end
  local rest = {}
  for i = 3, #a do rest[#rest + 1] = a[i] end
  local _, why = SETTERS[key](rest)
  if why then err(why) return end
  saveCfg()
  print(key .. " = " .. tostring(cfg[key]))
end

local function cmdStatus()
  print("arty_lite v1.0 (ground)")
  print("charges " .. tostring(cfg.charges) .. "  length " .. tostring(cfg.length))
  print("zero " .. tostring(cfg.zero) .. "  yawsign " .. tostring(cfg.yawsign))
  print("pitch limits " .. f0(cfg.pitchmin) .. ".." .. f0(cfg.pitchmax))
  if cfg.target then print("last target " .. xyz(cfg.target)) end
  local info = mountInfo()
  if info then
    print("cannon " .. tostring(info.x) .. " " .. tostring(info.y) .. " " .. tostring(info.z))
    print("yaw " .. tostring(info.yaw) .. "  pitch " .. tostring(info.pitch))
  elseif not hw.mount then
    print("cannon_mount not found")
  else
    print("cannon is not readable (not assembled?)")
  end
end

local function cmdAim(a)
  local yaw, pitch = num(a[2]), num(a[3])
  if not (yaw and pitch) then err("usage: arty_lite aim <yaw> <pitch>") return end
  hw.mount.setTargetAngles(yaw, pitch)
  local t0 = os.clock()
  while os.clock() - t0 < 40 do
    local info = mountInfo()
    if info and info.yaw and info.pitch
       and math.abs(wrap180(info.yaw - yaw)) < cfg.tol
       and math.abs(info.pitch - pitch) < cfg.tol then
      print("aimed: yaw " .. f1(info.yaw) .. " pitch " .. f1(info.pitch))
      return
    end
    sleep(0.25)
  end
  err("timeout: the cannon did not reach the angles")
end

local function parseTarget(a, from)
  local nums, flags = {}, {}
  for i = from, #a do
    local s = a[i]
    local n = tonumber(s)
    if n then
      nums[#nums + 1] = n
    elseif string.sub(s, 1, 1) == "-" then
      flags[s] = true
    else
      return nil, nil, "bad argument: " .. s
    end
  end
  local tgt
  if #nums == 3 then
    tgt = nums
  elseif #nums == 0 and cfg.target then
    tgt = cfg.target
  else
    return nil, nil, "give three numbers: arty_lite <x> <y> <z>"
  end
  return tgt, flags
end

-- single aim: solve, aim, wait, report, exit
local function aimOnce()
  refreshAim()
  local a = st.aim
  if st.limit or not (a and a.pitch) then
    err((st.state or "ERROR") .. ": " .. tostring(st.msg))
    return
  end
  print("Target " .. xyz(st.target) .. "  range " .. f0(a.rng) .. "  dH " .. string.format("%+.0f", a.dh))
  print(string.upper(st.arc) .. " arc: yaw " .. f1(a.yaw) .. "  pitch " .. f1(a.pitch))
  if a.ticks then
    print(string.format("flight %.1f s, fuse %d ticks", a.ticks / 20, a.fuse or 0))
  end
  local t0 = os.clock()
  while os.clock() - t0 < 40 do
    checkCannon()
    if st.onTarget then
      print("ON TARGET")
      return
    end
    sleep(0.25)
  end
  err("timeout: the cannon did not reach the angles")
end

local function cmdTarget(a, from)
  local tgt, flags, why = parseTarget(a, from)
  if not tgt then err(why) return end
  if not hw.mount then err("cannon_mount not found") return end
  if cfg.charges <= 0 then err("set charges first: arty_lite set charges <n>") return end

  st.target = { tgt[1], tgt[2], tgt[3] }
  st.arc = flags["-high"] and "high" or "low"
  st.mot = flags["-mot"] or false
  st.auto = flags["-auto"] or false
  cfg.target = st.target
  saveCfg()

  hw.mount.setComputerControl(true)

  if st.mot or st.auto or flags["-ui"] then
    if st.auto then
      con("auto-fire armed: " .. cfg.autoshots .. " shot(s), countdown "
          .. f0(cfg.autodelay) .. " s")
    end
    runLoop()
  else
    aimOnce()
  end
end

local function usage()
  print("arty_lite <x> <y> <z> [-mot] [-high] [-auto] [-ui]")
  print("arty_lite last [flags]")
  print("arty_lite set <key> <value>   (arty_lite set: list)")
  print("arty_lite status | aim yaw pitch | fire")
end

local function run()
  loadCfg()
  outInit()
  hw.mount = peripheral.find("cannon_mount")
  local cmd = args[1]
  if not cmd or cmd == "help" then usage()
  elseif cmd == "set" then cmdSet(args)
  elseif cmd == "status" then cmdStatus()
  elseif cmd == "aim" then
    if not hw.mount then err("cannon_mount not found") else
      hw.mount.setComputerControl(true)
      cmdAim(args)
    end
  elseif cmd == "fire" then
    if not hw.mount then err("cannon_mount not found") else doFire(true) end
  elseif cmd == "last" then cmdTarget(args, 2)
  else cmdTarget(args, 1) end
end

-- test hook: expose the pure functions without touching any peripheral
if ARTY_TEST then
  return {
    flight = flight, solveModel = solveModel, refine = refine,
    bearingTo = bearingTo, yawFor = yawFor, parseZero = parseZero,
    computeAim = computeAim,
    setCfg = function(c) cfg = c end, getCfg = function() return cfg end,
    DEFAULTS = DEFAULTS, copy = copy, run = run, st = st,
  }
end

local ok, e = pcall(run)
outClose()
if not ok and tostring(e) ~= "Terminated" then
  if printError then printError(e) else print(e) end
end
