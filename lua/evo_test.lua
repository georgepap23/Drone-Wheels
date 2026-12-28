-- evo_test.lua : bench test of the real actuators of Evo-Borne (MicoAir743v2)
--
-- BENCH ONLY. Copy this file to APM/scripts INSTEAD of evoborne.lua and evo_hw.lua
-- (they must not run together: both use UART5 and the wheel outputs).
-- While it runs it blocks ARM, and it moves something only when asked.
--
-- Choose a test with MAVProxy parameters, then set EVT_GO to 1:
--   EVT_TEST 0  nothing (all outputs off)
--   EVT_TEST 1  ping servos 1-4, print which answer and their positions
--   EVT_TEST 2  move servo EVT_SERVO to EVT_POS for EVT_TIME s, then back
--   EVT_TEST 3  run one MDD3A channel: EVT_WHEEL 1 = left (M5/M6), 2 = right
--               (M7/M8); EVT_DIR 1 = forward, 0 = reverse; EVT_DUTY % (max 30)
--               for EVT_TIME s
--   EVT_TEST 4  solenoid MOSFET on for EVT_TIME s: EVT_SOL 1 = left (M9), 2 = right (M10)
--   EVT_TEST 5  move all servos that answer together (one broadcast SYNC WRITE) to
--               EVT_POS for EVT_TIME s, then back: checks that they move at the same time
-- A timed test sets EVT_GO back to 0 when it ends: set it to 1 again to repeat.
-- Setting EVT_GO to 0 stops everything at once.
-- Motion needs a valid RC link and the RC switch (RCx_OPTION 300) LOW, unless
-- EVT_RCREQ is 0 (bench without a transmitter; props off).

-- ================= PARAMETERS =================
local PARAM_KEY = 50
assert(param:add_table(PARAM_KEY, "EVT_", 10), "EVT: could not add param table")
local function add(i, name, default)
  assert(param:add_param(PARAM_KEY, i, name, default), "EVT: could not add EVT_" .. name)
  return Parameter("EVT_" .. name)
end
local P_TEST  = add(1, "TEST", 0)      -- 0 none, 1 ping, 2 servo, 3 wheels, 4 solenoid
local P_GO    = add(2, "GO", 0)        -- 1 = run the selected test
local P_RCREQ = add(3, "RCREQ", 1)     -- 1 = motion needs RC + switch LOW, 0 = bench only
local P_SERVO = add(4, "SERVO", 1)     -- servo ID 1-4 for test 2
local P_POS   = add(5, "POS", 2048)    -- target position 0-4095 for test 2
local P_WHEEL = add(6, "WHEEL", 1)     -- 1 = left, 2 = right for test 3
local P_DIR   = add(7, "DIR", 1)       -- 1 = forward, 0 = reverse for test 3
local P_DUTY  = add(8, "DUTY", 10)     -- % for test 3 (max 30)
local P_TIME  = add(9, "TIME", 2)      -- seconds for tests 2, 3, 4, 5 (max 5)
local P_SOL   = add(10, "SOL", 1)      -- solenoid side for test 4: 1 = left (M9), 2 = right (M10)

-- ================= CONSTANTS =================
local ERR, WARN, INFO = 3, 4, 6
local LOOP_MS = 20
local OUT_TIMEOUT_MS = 200
local MAX_DUTY, MAX_TIME = 30, 5
local MOVE_SPEED, MOVE_ACC = 300, 20         -- slow test move: steps/s, x100 steps/s^2
local IDS = { 1, 2, 3, 4 }
local INST_PING, INST_READ, INST_WRITE, INST_SYNC_WRITE = 0x01, 0x02, 0x03, 0x83
local BROADCAST = 0xFE
local REG_TORQUE, REG_ACC, REG_PRESENT_POS = 40, 41, 56
local OUT_WHEEL = { { 100, 101 }, { 102, 103 } }   -- {A, B} for left and right
local OUT_SOL = { 104, 105 }                       -- {left, right} solenoid MOSFETs
local ALL_OUT = { 100, 101, 102, 103, 104, 105 }

local function say(sev, msg) gcs:send_text(sev, "EVT: " .. msg) end
local function now_ms() return millis():tofloat() end
local function clamp(x, lo, hi) if x < lo then return lo elseif x > hi then return hi end return x end
local function round(x) return math.floor(x + 0.5) end

local function full_pulse()
  local rate = param:get("SERVO_RATE") or 50
  return math.floor(1000000 / math.max(rate, 25))
end

-- ================= PORT, AUTH, OUTPUTS =================
local port = serial:find_serial(0)
local port_ok = port ~= nil
if port_ok then
  port:begin(1000000)            -- ST3020 default baud rate
  port:set_flow_control(0)
else
  say(WARN, "no SERIAL protocol 28 port: servo tests disabled")
end

local auth_id = arming:get_aux_auth_id()
if not auth_id then say(ERR, "no arming auth slot: arming NOT blocked!") end

local ch_of = {}
for _, f in ipairs(ALL_OUT) do
  ch_of[f] = SRV_Channels:find_channel(f)
  SRV_Channels:set_output_scaled(f, 0)     -- clear the "fixed PWM" flag, as evo_hw.lua does
end

local function out(func, pwm)
  local ch = ch_of[func]
  if ch then SRV_Channels:set_output_pwm_chan_timeout(ch, pwm, OUT_TIMEOUT_MS) end
end

-- ================= BUS =================
local function send(id, inst, params)
  local len = #params + 2
  local sum = id + len + inst
  port:write(0xFF); port:write(0xFF); port:write(id); port:write(len); port:write(inst)
  for _, p in ipairs(params) do
    sum = sum + p
    port:write(p)
  end
  port:write((~sum) & 0xFF)
end

local servo = {}
for _, id in ipairs(IDS) do
  servo[id] = { pos = nil, seen = nil, pinged = false }
end

local rx = { st = 0, id = 0, len = 0, data = {} }
local function on_packet(id, len, d)
  local sum = id + len
  for k = 1, len - 1 do sum = sum + d[k] end
  if ((~sum) & 0xFF) ~= d[len] then return end
  local s = servo[id]
  if not s then return end
  if len == 2 then
    -- answer to PING: error byte 0. (Our own echoed PING has the instruction there.)
    if d[1] == 0 then s.pinged = true; s.seen = now_ms() end
    return
  end
  if len ~= 8 then return end                 -- answer to READ 56,6
  local p = d[2] | (d[3] << 8)
  if p & 0x8000 ~= 0 then p = -(p & 0x7FFF) end
  s.pos = p
  s.seen = now_ms()
end

local function read_bus()
  local n = port:available():toint()
  if n > 128 then n = 128 end
  for _ = 1, n do
    local b = port:read()
    if b < 0 then break end
    if rx.st == 0 then
      if b == 0xFF then rx.st = 1 end
    elseif rx.st == 1 then
      rx.st = (b == 0xFF) and 2 or 0
    elseif rx.st == 2 then
      if b ~= 0xFF then rx.id = b; rx.st = 3 end
    elseif rx.st == 3 then
      if b < 2 or b > 10 then rx.st = 0 else rx.len = b; rx.data = {}; rx.st = 4 end
    else
      rx.data[#rx.data + 1] = b
      if #rx.data == rx.len then
        on_packet(rx.id, rx.len, rx.data)
        rx.st = 0
      end
    end
  end
end

local function goal(id, pos)
  send(id, INST_WRITE, { REG_ACC, MOVE_ACC, pos & 0xFF, pos >> 8, 0, 0, MOVE_SPEED & 0xFF, MOVE_SPEED >> 8 })
end

-- One broadcast SYNC WRITE: every listed servo starts its move at the same time.
-- goals[id] = target position for that servo.
local function sync_goal(ids, goals)
  local p = { REG_ACC, 7 }
  for _, id in ipairs(ids) do
    local g = math.floor(clamp(goals[id], 0, 4095))
    for _, b in ipairs({ id, MOVE_ACC, g & 0xFF, g >> 8, 0, 0, MOVE_SPEED & 0xFF, MOVE_SPEED >> 8 }) do
      p[#p + 1] = b
    end
  end
  send(BROADCAST, INST_SYNC_WRITE, p)
end

-- The bus is half-duplex and every write gets a reply. Requests therefore go out one
-- per loop (20 ms), in queue order. A reply always finishes before the next request.
local txq = {}
local function queue(f) txq[#txq + 1] = f end

-- ================= SAFETY =================
local sw = nil
local function motion_ok()
  if P_RCREQ:get() < 1 then return true end
  if not rc:has_valid_input() then return false, "no RC link (EVT_RCREQ 0 for bench)" end
  if not sw then return false, "no RC switch: set RCx_OPTION 300" end
  if sw:get_aux_switch_pos() ~= 0 then return false, "RC switch must be LOW" end
  return true
end

-- ================= TESTS =================
local act = nil                       -- the running test, or nil

local function finish(msg)
  if msg then say(INFO, msg) end
  act = nil
  P_GO:set(0)
end

local function stop_test(msg)
  say(WARN, msg)
  act = nil
  P_GO:set(0)
end

local function begin(test)
  local t = now_ms()
  if test < 1 or test > 5 then return stop_test("set EVT_TEST to 1-5 first") end
  if test == 1 then
    if not port_ok then return stop_test("no bus port") end
    for _, id in ipairs(IDS) do servo[id].pinged = false end
    act = { kind = "ping", t0 = t, test = test, n = 0 }
    return
  end
  local ok, why = motion_ok()
  if not ok then return stop_test("not started: " .. why) end
  local time_s = clamp(P_TIME:get(), 0.5, MAX_TIME)
  if test == 2 then
    if not port_ok then return stop_test("no bus port") end
    local id = math.floor(clamp(P_SERVO:get(), 1, 4))
    local s = servo[id]
    if not s.pos then return stop_test("servo " .. id .. " gives no position (ping it first)") end
    act = { kind = "move", t0 = t, test = test, time = time_s, id = id, back = s.pos,
            goal = math.floor(clamp(P_POS:get(), 0, 4095)), phase = 0 }
  elseif test == 3 then
    local side = (math.floor(P_WHEEL:get()) == 2) and 2 or 1
    local duty = clamp(P_DUTY:get(), 0, MAX_DUTY)
    local fwd = P_DIR:get() >= 1
    act = { kind = "wheel", t0 = t, test = test, time = time_s, side = side, fwd = fwd,
            pwm = round(full_pulse() * duty / 100) }
    say(INFO, string.format("wheels side %d, %s, %.0f %%, %.1f s",
      side, fwd and "forward" or "reverse", duty, time_s))
  elseif test == 4 then
    local side = (math.floor(P_SOL:get()) == 2) and 2 or 1
    local o = OUT_SOL[side]
    act = { kind = "sol", t0 = t, test = test, time = time_s, out = o }
    say(INFO, string.format("solenoid %s (M%d) on for %.1f s",
      side == 1 and "left" or "right", side == 1 and 9 or 10, time_s))
  else
    if not port_ok then return stop_test("no bus port") end
    local ids, back = {}, {}
    for _, id in ipairs(IDS) do
      if servo[id].pos then ids[#ids + 1] = id; back[id] = servo[id].pos end
    end
    if #ids < 2 then return stop_test("need 2 servos with a position (ping first)") end
    act = { kind = "sync", t0 = t, test = test, time = time_s, ids = ids, back = back,
            goal = math.floor(clamp(P_POS:get(), 0, 4095)), phase = 0 }
    say(INFO, string.format("%d servos together -> %d for %.1f s", #ids, act.goal, time_s))
  end
end

-- Run the active test for one loop. Fills `want` (function -> PWM) for the outputs.
local function run_action(t, want)
  local a = act
  local el = t - a.t0
  if a.kind == "ping" then
    -- one PING per 60 ms slot: a reply must finish before the next request goes out
    -- (the bus is half-duplex, so overlapping requests and replies corrupt each other)
    local slot = math.floor(el / 60)
    if slot > a.n and a.n < #IDS then
      a.n = a.n + 1
      local id = IDS[a.n]
      queue(function() send(id, INST_PING, {}) end)
    end
    if a.n >= #IDS and el >= #IDS * 60 + 60 then
      for _, id in ipairs(IDS) do
        local s = servo[id]
        if s.pinged then
          say(INFO, string.format("servo %d answers, position %s", id, tostring(s.pos)))
        else
          say(WARN, string.format("servo %d no answer", id))
        end
      end
      finish("ping done")
    end
  elseif a.kind == "move" then
    if not port_ok then return finish("no bus port") end
    if a.phase == 0 then
      local id, g = a.id, a.goal
      queue(function() send(id, INST_WRITE, { REG_TORQUE, 1 }) end)
      queue(function() goal(id, g) end)
      a.phase = 1
      say(INFO, string.format("servo %d -> %d", a.id, a.goal))
    elseif a.phase == 1 and el >= a.time * 1000 then
      local id, b = a.id, a.back
      queue(function() goal(id, b) end)
      a.phase = 2
      say(INFO, string.format("servo %d -> back to %d", a.id, a.back))
    elseif a.phase == 2 and el >= a.time * 1000 + 1500 then
      finish(string.format("servo %d done, now at %s", a.id, tostring(servo[a.id].pos)))
    end
  elseif a.kind == "sync" then
    if a.phase == 0 then
      for _, id in ipairs(a.ids) do
        queue(function() send(id, INST_WRITE, { REG_TORQUE, 1 }) end)
      end
      local goals = {}
      for _, id in ipairs(a.ids) do goals[id] = a.goal end
      local ids = a.ids
      queue(function() sync_goal(ids, goals) end)
      a.phase = 1
    elseif a.phase == 1 and el >= a.time * 1000 then
      local ids, back = a.ids, a.back
      queue(function() sync_goal(ids, back) end)
      a.phase = 2
      say(INFO, "all servos back")
    elseif a.phase == 2 and el >= a.time * 1000 + 1500 then
      local parts = {}
      for _, id in ipairs(a.ids) do parts[#parts + 1] = string.format("%d:%s", id, tostring(servo[id].pos)) end
      finish("sync done, positions " .. table.concat(parts, " "))
    end
  elseif a.kind == "wheel" then
    if el < a.time * 1000 then
      local ch = OUT_WHEEL[a.side]
      want[ch[1]] = a.fwd and a.pwm or 0
      want[ch[2]] = a.fwd and 0 or a.pwm
    else
      finish("wheels done")
    end
  elseif a.kind == "sol" then
    if el < a.time * 1000 then
      want[a.out] = full_pulse()
    else
      finish("solenoid done")
    end
  end
end

local function step()
  local t = now_ms()
  if not sw then sw = rc:find_channel_for_option(300) end
  if auth_id then arming:set_aux_auth_failed(auth_id, "EVT: test script, ARM blocked") end

  if port_ok then read_bus() end

  local test = math.floor(P_TEST:get())
  if act and (P_GO:get() < 1 or act.test ~= test) then
    act = nil
    say(INFO, "test stopped")
  end
  if not act and P_GO:get() >= 1 then
    begin(test)
  end

  local want = {}
  if act and act.kind ~= "ping" then
    local ok, why = motion_ok()
    if not ok then stop_test("stopped: " .. why) end
  end
  if act then run_action(t, want) end

  -- one bus request per loop: a queued write first, otherwise a position read
  if port_ok then
    if #txq > 0 then
      local f = table.remove(txq, 1)
      f()
    elseif not (act and act.kind == "ping") then
      local id = IDS[(math.floor(t / LOOP_MS) % 4) + 1]
      send(id, INST_READ, { REG_PRESENT_POS, 6 })
    end
  end

  for _, f in ipairs(ALL_OUT) do out(f, want[f] or 0) end
end

function update()
  local ok, err = pcall(step)
  if not ok then
    for _, f in ipairs(ALL_OUT) do pcall(out, f, 0) end
    say(ERR, "internal error, outputs off: " .. tostring(err))
    return update, 1000
  end
  return update, LOOP_MS
end

say(INFO, "loaded: ARM blocked. Set EVT_TEST, then EVT_GO = 1")
return update, 500
