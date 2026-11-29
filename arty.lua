-- arty.lua v1.0 : aim a Create Big Cannons cannon (CC:CBC) at coordinates.
-- Quick method only: powder charges + barrel length, no calibration tables.
--
-- Position of the cannon comes from the navigation table (compass at world
-- spawn) and the altitude sensor, like in the autopilot. On a ship the cannon
-- angles are relative to the ship, so the ship heading is taken into account.
--
-- Usage:
--   arty <x> <y> <z> [-mot] [-high] [-auto] [-ui]   aim at a target
--   arty last [flags]                                 aim at the saved target
--   arty set <key> <value...>                         change a saved setting
--   arty status                                       show settings and readings
--   arty calib <X> <Z>                                calibrate origin (stand at the nav table)
--   arty aim <yaw> <pitch>                            move the cannon by hand
--   arty fire                                         fire once
-- Flags: -mot  keep tracking while the cannon moves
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
local CFG_FILE = "arty.cfg"
local MIN_W, MIN_H = 24, 20       -- smallest monitor (chars) for the dashboard

local DEFAULTS = {
  charges = 0, length = 0,
  platform = "ship",              -- "ship" (angles relative to the ship) or "ground"
  zero = 0,                       -- ship: degrees clockwise from the nose; ground: compass
  yawsign = 1,                    -- +1 if yaw grows clockwise, -1 otherwise
  offset = { 0, 0, 0 },           -- table -> mount: forward, right, up (blocks)
  origin = { 0, 0 },              -- world X Z the compass in the nav table points to
  arrow = 0,                      -- degrees, if the nav table is not facing the nose
  ytrim = 0,                      -- added to the altitude sensor value
  pitchmin = -30, pitchmax = 60,  -- mount limits
  tol = 0.3,                      -- degrees: "on target"
  step = 0.1,                     -- degrees: smallest change that is re-sent
  tick = 0.5,                     -- seconds between updates
  minrange = 30,                  -- refuse closer targets
  smooth = 3,                     -- position samples averaged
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

-- shipC: compass heading of the ship nose (0 on the ground)
local function yawFor(bearing, shipC, zero, sign)
  return ((bearing - shipC - zero) * sign) % 360
end

local ZERO_LETTERS = {
  ship = { F = 0, R = 90, B = 180, L = 270 },
  ground = { N = 0, E = 90, S = 180, W = 270 },
}

local function parseZero(s, platform)
  local v = ZERO_LETTERS[platform or "ship"][string.upper(s)]
  if v then return v end
  v = tonumber(s)
  if v then return v % 360 end
  return nil
end

-- Full aim solution for a mount position.
-- pos = { x, y, z, shipC }, tgt = { x, y, z }, arc = "low"/"high"
local function computeAim(pos, tgt, arc, prevPitch)
  local dx, dz = tgt[1] - pos.x, tgt[3] - pos.z
  local rng = math.sqrt(dx * dx + dz * dz)
  local dh = tgt[2] - pos.y
  local bearing = bearingTo(dx, dz)
  local res = {
    rng = rng, dh = dh, bearing = bearing,
    yaw = yawFor(bearing, pos.shipC, cfg.zero, cfg.yawsign),
  }
  if cfg.charges <= 0 then
    res.err = "set charges first: arty set charges <n>"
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
-- hardware and position
---------------------------------------------------------------------
local hw = {}

local function findHardware()
  hw.mount = peripheral.find("cannon_mount")
  hw.nav = peripheral.find("navigation_table")
  hw.alt = peripheral.find("altitude_sensor")
end

-- one coherent read of the navigation table and the altitude sensor
local function readNav()
  local nav, alt = hw.nav, hw.alt
  local raw = {}
  parallel.waitForAll(
    function() raw.hasT = nav.hasTarget() end,
    function() raw.D = nav.getDistanceToTarget() end,
    function() raw.dy = nav.getVerticalOffsetToTarget() end,
    function() raw.h = nav.getHeading() end,
    function() raw.b = nav.getBearing() end,
    function() if alt then raw.y = alt.getHeight() end end
  )
  return raw
end

-- world position of the nav table block, or nil and a reason
local function tablePosition(raw)
  if not raw.hasT then
    return nil, "nav table has no target (put an unbound compass in it)"
  end
  if not (raw.D and raw.dy and raw.h and raw.b) then
    return nil, "nav table returned no data"
  end
  if not raw.y then return nil, "altitude sensor not found" end
  local dh = math.sqrt(math.max(0, raw.D * raw.D - raw.dy * raw.dy))
  local phi = math.rad(raw.h - raw.b + cfg.arrow)
  return {
    x = cfg.origin[1] - dh * math.sin(phi),
    z = cfg.origin[2] - dh * math.cos(phi),
    y = raw.y + cfg.ytrim,
  }
end

local samples = {}

local function readPosition()
  if cfg.platform == "ground" then
    if cfg.pos then
      return { x = cfg.pos[1], y = cfg.pos[2], z = cfg.pos[3], shipC = 0 }
    end
    if gps then
      local x, y, z = gps.locate(1)
      if x then return { x = x, y = y, z = z, shipC = 0 } end
    end
    return nil, "no position: arty set pos <x> <y> <z>"
  end

  if not hw.nav then return nil, "navigation_table not found" end
  local raw = readNav()
  local tp, why = tablePosition(raw)
  if not tp then return nil, why end

  -- mount = table + offset rotated by the ship heading
  local hr = math.rad(raw.h)
  local f, r, u = cfg.offset[1], cfg.offset[2], cfg.offset[3]
  local mx = tp.x + f * math.sin(hr) - r * math.cos(hr)
  local mz = tp.z + f * math.cos(hr) + r * math.sin(hr)
  local my = tp.y + u

  samples[#samples + 1] = { mx, my, mz }
  while #samples > cfg.smooth do table.remove(samples, 1) end
  local sx, sy, sz = 0, 0, 0
  for _, s in ipairs(samples) do
    sx, sy, sz = sx + s[1], sy + s[2], sz + s[3]
  end
  local n = #samples
  return { x = sx / n, y = sy / n, z = sz / n, shipC = (180 - raw.h) % 360, h = raw.h }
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

local function mountInfo()
  local ok, info = pcall(hw.mount.getInfo)
  if ok and type(info) == "table" then return info end
  return nil
end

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
  platform = function(a)
    if a[1] ~= "ship" and a[1] ~= "ground" then return nil, "ship or ground" end
    cfg.platform = a[1]
  end,
  zero = function(a)
    local v = a[1] and parseZero(a[1], cfg.platform)
    if not v then
      return nil, cfg.platform == "ship" and "zero: F R B L (relative to the nose) or degrees"
                  or "zero: N E S W or degrees"
    end
    cfg.zero = v
  end,
  yawsign = function(a)
    local v = num(a[1]); if v ~= 1 and v ~= -1 then return nil, "yawsign: 1 or -1" end
    cfg.yawsign = v
  end,
  offset = function(a)
    local f, r, u = num(a[1]), num(a[2]), num(a[3])
    if not (f and r and u) then return nil, "offset <forward> <right> <up>" end
    cfg.offset = { f, r, u }
  end,
  origin = function(a)
    local x, z = num(a[1]), num(a[2])
    if not (x and z) then return nil, "origin <x> <z>" end
    cfg.origin = { x, z }
  end,
  pos = function(a)
    local x, y, z = num(a[1]), num(a[2]), num(a[3])
    if not (x and y and z) then return nil, "pos <x> <y> <z> (ground mode)" end
    cfg.pos = { x, y, z }
  end,
  monitor = function(a)
    if not a[1] then return nil, "monitor <side>" end
    cfg.monitor = a[1]
  end,
}

for _, key in ipairs({ "arrow", "ytrim", "pitchmin", "pitchmax", "tol", "step",
                       "tick", "minrange", "smooth", "autoshots", "autodelay",
                       "autocooldown", "autohold" }) do
  SETTERS[key] = function(a)
    local v = num(a[1])
    if not v then return nil, key .. " <number>" end
    if key == "smooth" or key == "autoshots" then v = math.max(1, math.floor(v)) end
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
  local ok, why = SETTERS[key](rest)
  if why then err(why) return end
  saveCfg()
  local v = cfg[key]
  if type(v) == "table" then
    local parts = {}
    for _, x in ipairs(v) do parts[#parts + 1] = tostring(x) end
    v = table.concat(parts, " ")
  end
  print(key .. " = " .. tostring(v))
end

local function cmdStatus()
  print("arty " .. "v1.0  platform " .. cfg.platform)
  print("charges " .. tostring(cfg.charges) .. "  length " .. tostring(cfg.length))
  print("zero " .. tostring(cfg.zero) .. "  yawsign " .. tostring(cfg.yawsign))
  print("offset " .. xyz(cfg.offset) .. "  origin " .. f1(cfg.origin[1]) .. " " .. f1(cfg.origin[2]))
  print("arrow " .. tostring(cfg.arrow) .. "  ytrim " .. tostring(cfg.ytrim))
  if cfg.target then print("last target " .. xyz(cfg.target)) end
  if cfg.platform == "ship" and hw.nav then
    local raw = readNav()
    local tp, why = tablePosition(raw)
    if raw.h then print("heading " .. f1(raw.h)) end
    if tp then
      print("table " .. f1(tp.x) .. " " .. f1(tp.y) .. " " .. f1(tp.z))
      local pos = readPosition()
      if pos then print("mount " .. f1(pos.x) .. " " .. f1(pos.y) .. " " .. f1(pos.z)) end
    else
      print("position: " .. tostring(why))
    end
  elseif cfg.platform == "ship" then
    print("navigation_table not found")
  end
  local info = hw.mount and mountInfo()
  if info then
    print("cannon yaw " .. tostring(info.yaw) .. " pitch " .. tostring(info.pitch))
  elseif not hw.mount then
    print("cannon_mount not found")
  end
end

local function cmdCalib(a)
  local rx, rz = num(a[2]), num(a[3])
  if not (rx and rz) then err("usage: arty calib <X> <Z>  (real coordinates of the nav table)") return end
  if not hw.nav then err("navigation_table not found") return end
  local raw = readNav()
  if not (raw.hasT and raw.D and raw.dy and raw.h and raw.b) then
    err("nav table has no target or no data")
    return
  end
  local dh = math.sqrt(math.max(0, raw.D * raw.D - raw.dy * raw.dy))
  local phi = math.rad(raw.h - raw.b + cfg.arrow)
  cfg.origin = { rx + dh * math.sin(phi), rz + dh * math.cos(phi) }
  saveCfg()
  print("origin = " .. f1(cfg.origin[1]) .. " " .. f1(cfg.origin[2]))
end

local function cmdAim(a)
  local yaw, pitch = num(a[2]), num(a[3])
  if not (yaw and pitch) then err("usage: arty aim <yaw> <pitch>") return end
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
    return nil, nil, "give three numbers: arty <x> <y> <z>"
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
  if cfg.platform == "ship" and not hw.nav then err("navigation_table not found") return end
  if cfg.charges <= 0 then err("set charges first: arty set charges <n>") return end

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
  print("arty <x> <y> <z> [-mot] [-high] [-auto] [-ui]")
  print("arty last [flags]")
  print("arty set <key> <value>   (arty set: list)")
  print("arty status | calib X Z | aim yaw pitch | fire")
end

local function run()
  loadCfg()
  outInit()
  findHardware()
  local cmd = args[1]
  if not cmd or cmd == "help" then usage()
  elseif cmd == "set" then cmdSet(args)
  elseif cmd == "status" then cmdStatus()
  elseif cmd == "calib" then cmdCalib(args)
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
    computeAim = computeAim, tablePosition = tablePosition,
    setCfg = function(c) cfg = c end, getCfg = function() return cfg end,
    DEFAULTS = DEFAULTS, copy = copy, run = run, st = st,
  }
end

local ok, e = pcall(run)
outClose()
if not ok and tostring(e) ~= "Terminated" then
  if printError then printError(e) else print(e) end
end
