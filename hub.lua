-- hub.lua v1 - text list of the cannons that report over rednet (test of the network)
--
-- Run it on the computer that will later show the map. It listens for the agent
-- messages (agent.lua), keeps a list of devices and marks a device OFFLINE when
-- nothing has been heard from it for OFFLINE_SEC seconds.
--
-- Usage:  hub          (Ctrl+T to stop)

local PROTOCOL = "artynet"
local OFFLINE_SEC = 10

local devices = {}   -- computer id -> last message (+ seen = hub clock in ms)

local function now() return os.epoch("utc") end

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

local function draw()
  local list = {}
  for _, d in pairs(devices) do list[#list + 1] = d end
  table.sort(list, function(a, b) return tostring(a.name) < tostring(b.name) end)

  term.clear()
  term.setCursorPos(1, 1)
  if term.isColor() then term.setTextColor(colors.yellow) end
  print(("devices: %d   offline after %d s"):format(#list, OFFLINE_SEC))

  for _, d in ipairs(list) do
    local age = (now() - d.seen) / 1000
    local online = age < OFFLINE_SEC
    if term.isColor() then term.setTextColor(online and colors.white or colors.gray) end
    local pos = "no fix"
    if d.fix and d.x then
      pos = ("%d %d %d"):format(math.floor(d.x + 0.5), math.floor(d.y + 0.5), math.floor(d.z + 0.5))
    end
    local state = online and "online" or ("OFFLINE " .. math.floor(age) .. "s")
    print(("%s [%s%s] %s r%s %s"):format(
      tostring(d.name), tostring(d.kind), d.mobile and ",mobile" or "", pos,
      d.range and tostring(math.floor(d.range + 0.5)) or "-", state))
    if not d.fix and d.why and online then
      if term.isColor() then term.setTextColor(colors.orange) end
      print("   " .. tostring(d.why))
    end
  end
  if term.isColor() then term.setTextColor(colors.white) end
end

if not openModems() then error("no wireless/ender modem found", 0) end

local timer = os.startTimer(1)
draw()
while true do
  local ev, a, b, c = os.pullEvent()
  if ev == "rednet_message" and c == PROTOCOL and type(b) == "table" and b.id then
    b.seen = now()
    devices[b.id] = b
  elseif ev == "timer" and a == timer then
    draw()
    timer = os.startTimer(1)
  end
end
