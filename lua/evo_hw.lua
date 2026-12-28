-- evo_hw.lua : hardware driver for the REAL Evo-Borne (MicoAir743v2)
--
-- Runs next to evoborne.lua. evoborne.lua stays exactly the same as in SITL /
-- Gazebo; this script translates its outputs into what the real parts need:
--
--   evoborne.lua output              real part                  this script
--   Script1-4 (94-97) hip PWM   ->   4x Waveshare ST3020        serial bus packets (UART)
--   Script5/6 (98/99) wheel PWM ->   2x Cytron MDD3A            A/B duty-cycle PWM (100-103)
--   (legs moving)               ->   4x JF-0530B solenoid locks MOSFET outputs (104 left, 105 right)
--
-- Do NOT copy this file into the SITL/Gazebo scripts folder: there is no bus
-- there (it just prints "no serial port" and stops).
--
-- Safety
--   - ARM is blocked unless every servo ANSWERS on the bus and reports a
--     position within EVH_TOL of its FLY position, with the locks engaged.
--     (evoborne.lua only knows what it commanded; this checks what happened.)
--   - Wheels only get power when every servo reports the DRIVE position and
--     the locks are engaged, and the vehicle is disarmed.
--   - All outputs of this script are refreshed with a 200 ms timeout and fall
--     back to SERVOx_TRIM = 0 (no pulse). If the script stops or crashes the
--     MDD3A inputs and the solenoid MOSFET drop to 0 V by themselves: wheels
--     stop (brake), solenoids off (locked). Needs SERVO5-9_TRIM = 0, else
--     ARM is blocked.
--
-- Locks (assumed: spring pushes the pin in, energised = pin pulled = unlocked)
--   LOCKED -> legs must move -> solenoids ON, wait EVH_UNLOCK_MS -> MOVING
--   MOVING -> every servo within EVH_TOL of the end position for EVH_LOCK_MS
--          -> solenoids OFF -> LOCKED
--
-- Wiring (see params/evo_borne_fc.parm)
--   UART5 (SERIAL5_PROTOCOL 28) TX/RX/GND -> Waveshare Bus Servo Adapter (A)
--   M5/M6 -> MDD3A left  M1A+M2A / M1B+M2B   (swap A/B if a side runs backwards)
--   M7/M8 -> MDD3A right M1A+M2A / M1B+M2B
--   M9    -> gate of the logic-level MOSFET for the LEFT solenoids (FL, RL), function 104
--   M10   -> gate of the logic-level MOSFET for the RIGHT solenoids (FR, RR), function 105
--   M11   -> right-wheel command (function 99, SERVO11), signal pin unconnected
--
-- Calibration (bench, props OFF): see lua/README.md "Real vehicle".
--   EVH_D_xx / EVH_F_xx are the raw servo positions (0..4095, 4096 = 360 deg)
--   of each leg in DRIVE and FLY. Defaults are equal on purpose: the script
--   refuses to move anything until they are calibrated.
--
-- Masks (bench tests of part of the robot, see lua/PIPELINE_CODE.md)
--   EVH_LEGMASK   bit0 FL, bit1 FR, bit2 RL, bit3 RR. 15 = all four (the robot).
--                 Legs not in the mask are never probed, commanded or checked.
--   EVH_WHEELMASK bit0 left MDD3A (M5/M6), bit1 right MDD3A (M7/M8). 3 = both.
--                 A side not in the mask is held braked (both inputs low).
--   The defaults are the full robot, so the mask does nothing unless changed.

-- ================= CONSTANTS =================
local LOOP_MS        = 20
local OUT_TIMEOUT_MS = 200      -- outputs fall back to 0 if not refreshed
local ALIVE_MS       = 500      -- servo counts as lost after this silence
local RESEND_MS      = 250      -- resend unchanged goals this often
local MSG_MS         = 3000     -- repeat period for warnings

local LEGS      = { "FL", "FR", "RL", "RR" }
local HIP_FUNC  = { 94, 95, 96, 97 }   -- written by evoborne.lua (1000 = DRIVE .. 2000 = FLY)
local WHEEL_L, WHEEL_R = 98, 99        -- written by evoborne.lua (1500 = stop)
local OUT_LA, OUT_LB, OUT_RA, OUT_RB = 100, 101, 102, 103
local OUT_LOCK_L, OUT_LOCK_R = 104, 105          -- solenoid MOSFETs: left legs, right legs

-- Feetech STS protocol (ST3020): FF FF id len inst params.. checksum
local INST_READ, INST_WRITE, INST_SYNC_WRITE = 0x02, 0x03, 0x83
local REG_TORQUE, REG_ACC, REG_PRESENT_POS = 40, 41, 56
local BROADCAST = 0xFE

local ERR, WARN, INFO = 3, 4, 6

-- ================= PARAMETERS =================
local PARAM_KEY = 48
assert(param:add_table(PARAM_KEY, "EVH_", 23), "EVH: could not add param table")
local function add(i, name, default)
  assert(param:add_param(PARAM_KEY, i, name, default), "EVH: could not add EVH_" .. name)
  return Parameter("EVH_" .. name)
end
local P_ENABLE    = add(1, "ENABLE", 1)
local P_BAUD      = add(2, "BAUD", 1000000)
local P_ID, P_D, P_F = {}, {}, {}
for i, n in ipairs(LEGS) do
  P_ID[i] = add(2 + i, "ID_" .. n, i)          -- bus IDs 1..4 (set with the Waveshare tool)
  P_D[i]  = add(6 + i, "D_" .. n, 2048)        -- raw position in DRIVE
  P_F[i]  = add(10 + i, "F_" .. n, 2048)       -- raw position in FLY
end
local P_SPEED     = add(15, "SPEED", 1500)     -- servo max speed, steps/s (evoborne ramps slower)
local P_ACC       = add(16, "ACC", 50)         -- servo acceleration, x100 steps/s^2
local P_TOL       = add(17, "TOL", 40)         -- position tolerance, steps (40 = 3.5 deg)
local P_UNLOCK_MS = add(18, "UNLOCK_MS", 300)  -- solenoid pull-in time before moving
local P_LOCK_MS   = add(19, "LOCK_MS", 300)    -- time in position before releasing solenoids
local P_WHEELS    = add(20, "WHEELS", 1)       -- 1 = drive MDD3A on 100-103, 0 = leave wheels alone
local P_SOL_MAX   = add(21, "SOL_MAX_MS", 8000) -- warn if solenoids stay on longer
local P_LEGMASK   = add(22, "LEGMASK", 15)     -- bit0 FL, bit1 FR, bit2 RL, bit3 RR (15 = all)
local P_WHEELMASK = add(23, "WHEELMASK", 3)    -- bit0 left MDD3A, bit1 right MDD3A (3 = both)

local function say(sev, msg) gcs:send_text(sev, "EVH: " .. msg) end
local function now_ms() return millis():tofloat() end
local function clamp(x, lo, hi) if x < lo then return lo elseif x > hi then return hi end return x end
local function round(x) return math.floor(x + 0.5) end

-- ================= SERIAL PORT =================
local port = serial:find_serial(0)
local port_ok = port ~= nil
if port_ok then
  port:begin(math.floor(P_BAUD:get()))
  port:set_flow_control(0)
else
  say(ERR, "no SERIALx_PROTOCOL 28 port: legs disabled, ARM blocked")
end

-- Claimed before anything else can stop the script, so ARM is always checked.
local auth_id = arming:get_aux_auth_id()

-- ================= OUTPUTS =================
local out_ch = {}
for _, f in ipairs({ OUT_LA, OUT_LB, OUT_RA, OUT_RB, OUT_LOCK_L, OUT_LOCK_R }) do
  out_ch[f] = SRV_Channels:find_channel(f)
end
local function out(func, pwm)
  local ch = out_ch[func]
  if ch then SRV_Channels:set_output_pwm_chan_timeout(ch, pwm, OUT_TIMEOUT_MS) end
end
local function all_off()
  for f, _ in pairs(out_ch) do out(f, 0) end
end
-- Watchdog: set_output_scaled clears the "fixed PWM" flag of these channels,
-- so when an override times out ArduPilot falls back to the scaled value 0,
-- which for a scripting output is SERVOx_TRIM. evo_borne_fc.parm sets TRIM 0
-- (no pulse). Without this a stopped script would leave the last duty cycle
-- on the MDD3A inputs.
local trim_ok = true
for f, ch in pairs(out_ch) do
  SRV_Channels:set_output_scaled(f, 0)
  local tr = param:get("SERVO" .. (ch + 1) .. "_TRIM")
  if tr and tr > 0 then
    trim_ok = false
    gcs:send_text(3, string.format("EVH: set SERVO%d_TRIM 0 (now %d)", ch + 1, tr))
  end
end

-- 100 % duty = one full PWM period at SERVO_RATE
local function full_pulse()
  local rate = param:get("SERVO_RATE") or 50
  return math.floor(1000000 / math.max(rate, 25))
end

-- ================= BUS =================
-- The bus is half-duplex and servos answer every request. Two packets sent in the
-- same loop can collide with a reply and be lost silently. So every packet goes
-- into a queue, and pump() sends at most one per loop (20 ms).
local txq = {}
local TXQ_MAX = 30

local function send_now(id, inst, params)
  local len = #params + 2
  local sum = id + len + inst
  port:write(0xFF); port:write(0xFF); port:write(id); port:write(len); port:write(inst)
  for _, p in ipairs(params) do
    sum = sum + p
    port:write(p)
  end
  port:write((~sum) & 0xFF)
end

local last_drop_msg = 0
local function send(id, inst, params)
  if #txq >= TXQ_MAX then
    table.remove(txq, 1)                 -- queue full: drop the oldest, goals are resent anyway
    if millis():tofloat() - last_drop_msg > 5000 then
      last_drop_msg = millis():tofloat()
      gcs:send_text(WARN, "EVH: bus queue full, dropping a packet")
    end
  end
  txq[#txq + 1] = { id, inst, params }
end

local function pump()
  local pkt = table.remove(txq, 1)
  if pkt then send_now(pkt[1], pkt[2], pkt[3]) end
end

local servo = {}
for i = 1, 4 do
  servo[i] = { id = nil, pos = nil, load = 0, err = 0, seen = nil }
end

-- Legs in EVH_LEGMASK (set in step()). Inactive legs are never used, so their
-- bus IDs may repeat an active one without harm.
local active = { true, true, true, true }
local cfg_ok, cfg_msg = true, nil

local function servo_by_id(id)
  for i = 1, 4 do
    if active[i] and servo[i].id == id then return servo[i] end
  end
  return nil
end

-- Check the masks before anything moves. Returns false and a reason if they are unsafe.
local function check_config(mask, wmask)
  if mask < 1 or mask > 15 then return false, "EVH_LEGMASK must be 1..15" end
  if wmask < 0 or wmask > 3 then return false, "EVH_WHEELMASK must be 0..3" end
  local seen = {}
  for i = 1, 4 do
    if active[i] then
      if seen[servo[i].id] then return false, "two active legs share bus ID " .. servo[i].id end
      seen[servo[i].id] = true
    end
  end
  return true
end

-- status packet parser. Our own requests echo back on a half-duplex bus; a
-- READ request has len 4 and the answer we want has len 8, so echoes are ignored.
local rx = { st = 0, id = 0, len = 0, data = {} }
local function on_packet(id, len, d)
  local sum = id + len
  for k = 1, len - 1 do sum = sum + d[k] end
  if ((~sum) & 0xFF) ~= d[len] then return end
  if len ~= 8 then return end                 -- only answers to our 6-byte READ
  local s = servo_by_id(id)
  if not s then return end
  local p = d[2] | (d[3] << 8)
  if p & 0x8000 ~= 0 then p = -(p & 0x7FFF) end
  s.pos  = p
  s.load = (d[6] | (d[7] << 8)) & 0x3FF       -- 0..1000 = 0..100 % torque
  s.err  = d[1]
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

local function alive(s) return s.seen ~= nil and now_ms() - s.seen < ALIVE_MS end

local function sync_goals(goals)
  local speed = round(clamp(P_SPEED:get(), 0, 3400))
  local acc = round(clamp(P_ACC:get(), 0, 254))
  local p = { REG_ACC, 7 }
  local n = 0
  for i = 1, 4 do
    if active[i] then
      local g = round(clamp(goals[i], 0, 4095))
      for _, b in ipairs({ servo[i].id, acc, g & 0xFF, g >> 8, 0, 0, speed & 0xFF, speed >> 8 }) do
        p[#p + 1] = b
      end
      n = n + 1
    end
  end
  if n > 0 then send(BROADCAST, INST_SYNC_WRITE, p) end
end

-- ================= STATE =================
local ST_PROBE, ST_LOCKED, ST_UNLOCKING, ST_MOVING, ST_OFF, ST_FAULT = 0, 1, 2, 3, 9, 4
local state = ST_PROBE
local t_state = now_ms()
local held = { 0, 0, 0, 0 }        -- goals while locked
local sent = nil                   -- last goals sent
local t_sent = 0
local t_inpos = nil
local poll = 1
local last_msg = {}
local tick = 0
local last_mask = nil             -- EVH_LEGMASK seen on the previous loop

local function warn_every(key, sev, msg)
  local t = now_ms()
  if not last_msg[key] or t - last_msg[key] > MSG_MS then
    last_msg[key] = t
    say(sev, msg)
  end
end

local function set_state(s)
  state = s
  t_state = now_ms()
end

local function calibrated()
  for i = 1, 4 do
    if active[i] and math.abs(P_F[i]:get() - P_D[i]:get()) < 4 * P_TOL:get() then return false, LEGS[i] end
  end
  return true
end

local function hip_goals()
  local g = {}
  for i = 1, 4 do
    local pwm = SRV_Channels:get_output_pwm(HIP_FUNC[i])
    if not pwm or pwm < 900 then return nil end           -- evoborne.lua not driving yet
    local frac = clamp((pwm - 1000) / 1000, 0, 1)
    g[i] = P_D[i]:get() + (P_F[i]:get() - P_D[i]:get()) * frac
  end
  return g
end

local function all_near(target, tol)
  for i = 1, 4 do
    if active[i] then
      local s = servo[i]
      if not alive(s) or not s.pos or math.abs(s.pos - target[i]) > tol then return false, i end
    end
  end
  return true
end

local function differs(a, b, tol)
  for i = 1, 4 do
    if active[i] and math.abs(a[i] - b[i]) > tol then return true end
  end
  return false
end

local function drive_goals(goals)
  local t = now_ms()
  if not sent or differs(goals, sent, 0.5) or t - t_sent > RESEND_MS then
    sync_goals(goals)
    sent = { goals[1], goals[2], goals[3], goals[4] }
    t_sent = t
  end
end

local function at_end(goals)
  -- true when evoborne.lua's command sits at DRIVE or FLY (not mid-ramp)
  local d = { P_D[1]:get(), P_D[2]:get(), P_D[3]:get(), P_D[4]:get() }
  local f = { P_F[1]:get(), P_F[2]:get(), P_F[3]:get(), P_F[4]:get() }
  return (not differs(goals, d, 0.5)) or (not differs(goals, f, 0.5))
end

local function legs_at(which)
  local t = {}
  for i = 1, 4 do t[i] = (which == "F") and P_F[i]:get() or P_D[i]:get() end
  return all_near(t, P_TOL:get())
end

-- ================= WHEELS (MDD3A) =================
local function wheel_side(func, out_a, out_b, enabled, full)
  local pwm = SRV_Channels:get_output_pwm(func)
  local cmd = 0
  if enabled and pwm and pwm >= 900 then cmd = clamp((pwm - 1500) / 500, -1, 1) end
  if math.abs(cmd) < 0.02 then cmd = 0 end
  local w = round(math.abs(cmd) * full)
  if cmd > 0 then out(out_a, w); out(out_b, 0)
  elseif cmd < 0 then out(out_a, 0); out(out_b, w)
  else out(out_a, 0); out(out_b, 0) end                  -- both low = brake
end

-- ================= ARMING =================
local function update_arming()
  if not auth_id then return end
  if not port_ok then
    arming:set_aux_auth_failed(auth_id, "EVH: no bus port (SERIAL protocol 28)")
    return
  end
  if state == ST_FAULT then
    arming:set_aux_auth_failed(auth_id, "EVH: leg FAULT, see GCS text")
    return
  end
  if state == ST_OFF then
    arming:set_aux_auth_failed(auth_id, "EVH: leg driver disabled")
    return
  end
  if not trim_ok then
    arming:set_aux_auth_failed(auth_id, "EVH: SERVO5-9_TRIM must be 0")
    return
  end
  if not cfg_ok then
    arming:set_aux_auth_failed(auth_id, "EVH: " .. tostring(cfg_msg))
    return
  end
  for i = 1, 4 do
    if active[i] and not alive(servo[i]) then
      arming:set_aux_auth_failed(auth_id, "EVH: servo " .. LEGS[i] .. " not answering")
      return
    end
  end
  if state ~= ST_LOCKED then
    arming:set_aux_auth_failed(auth_id, "EVH: legs not locked")
    return
  end
  local ok, i = legs_at("F")
  if not ok then
    arming:set_aux_auth_failed(auth_id, string.format("EVH: leg %s not at FLY (%d, need %d)",
      LEGS[i], servo[i].pos or -1, math.floor(P_F[i]:get())))
    return
  end
  arming:set_aux_auth_passed(auth_id)
end

-- ================= MAIN =================
local function step()
  local t = now_ms()
  for i = 1, 4 do servo[i].id = math.floor(P_ID[i]:get()) end

  -- masks: which legs and sides are in use this run
  local mask = math.floor(P_LEGMASK:get())
  local wmask = math.floor(P_WHEELMASK:get())
  for i = 1, 4 do active[i] = ((mask >> (i - 1)) & 1) == 1 end
  cfg_ok, cfg_msg = check_config(mask, wmask)

  if not port_ok then                    -- no bus: keep outputs off, keep ARM blocked
    all_off()
    update_arming()
    return
  end

  if not cfg_ok then                     -- bad masks: FAULT (recover with EVH_ENABLE 0 then 1)
    if state ~= ST_FAULT then
      all_off()
      set_state(ST_FAULT)
      warn_every("cfg", ERR, "config: " .. tostring(cfg_msg) .. " - FAULT, outputs off")
    end
    txq = {}
    update_arming()
    return
  end

  -- A changed leg mask: a leg switched back in may hold an old target, so hold every
  -- active leg where it is now and FAULT. Toggle EVH_ENABLE 0 then 1 to continue.
  if last_mask ~= nil and last_mask ~= mask then
    for i = 1, 4 do
      if active[i] and servo[i].pos then held[i] = servo[i].pos end
    end
    all_off()
    set_state(ST_FAULT)
    say(WARN, "EVH_LEGMASK changed: FAULT, legs held. Set EVH_ENABLE 0 then 1")
  end
  last_mask = mask

  if P_ENABLE:get() < 1 then
    if state ~= ST_OFF then
      all_off()
      say(WARN, "disabled (EVH_ENABLE 0), outputs off")
      set_state(ST_OFF)
    end
    txq = {}             -- nothing queued may go out while disabled
    update_arming()
    return               -- outputs are no longer refreshed -> they time out to 0
  elseif state == ST_OFF then
    set_state(ST_PROBE); sent = nil
  end

  read_bus()

  -- poll one servo (each servo about every 80 ms). Only when nothing else is waiting,
  -- so position reads never push a goal or torque command back in the queue.
  if #txq == 0 then
    for _ = 1, 4 do                      -- next ACTIVE leg (skips legs not in the mask)
      local i = poll
      poll = poll % 4 + 1
      if active[i] then
        send(servo[i].id, INST_READ, { REG_PRESENT_POS, 6 })
        break
      end
    end
  end

  for i = 1, 4 do
    if active[i] and servo[i].err ~= 0 then
      warn_every("err" .. i, WARN, string.format("servo %s error flags 0x%02X", LEGS[i], servo[i].err))
    end
  end

  local lock_on = false
  local goals = hip_goals()
  local cal_ok, cal_leg = calibrated()

  -- Never move the legs while ARMED: a move that starts or runs in flight is a fault.
  if arming:is_armed() and (state == ST_UNLOCKING or state == ST_MOVING) then
    say(ERR, "armed during a leg move: FAULT")
    set_state(ST_FAULT)
  end

  if state == ST_PROBE then
    local missing = nil
    for i = 1, 4 do
      if active[i] and (not alive(servo[i]) or not servo[i].pos) then missing = missing or i end
    end
    if not cal_ok then
      -- calibration aid: torque OFF so the legs can be moved by hand, and
      -- report the raw positions to copy into EVH_D_xx / EVH_F_xx
      if not last_msg.cal or t - last_msg.cal > MSG_MS then
        for i = 1, 4 do
          if active[i] then send(servo[i].id, INST_WRITE, { REG_TORQUE, 0 }) end
        end
        local p = {}
        for i = 1, 4 do
          p[i] = (active[i] and servo[i].pos) and tostring(servo[i].pos) or "--"
        end
        warn_every("cal", WARN, "calibrate EVH_D_" .. cal_leg .. " / EVH_F_" .. cal_leg)
        say(INFO, string.format("pos FL %s FR %s RL %s RR %s", p[1], p[2], p[3], p[4]))
      end
    elseif missing then
      if t - t_state > 2000 then
        warn_every("probe", WARN, "waiting for servo " .. LEGS[missing] .. " (ID " .. servo[missing].id .. ")")
      end
    else
      -- hold where they are, then switch torque on: no jump at power-up
      for i = 1, 4 do
        if active[i] then held[i] = servo[i].pos end
      end
      drive_goals(held)
      for i = 1, 4 do
        if active[i] then send(servo[i].id, INST_WRITE, { REG_TORQUE, 1 }) end
      end
      say(INFO, "legs in mask found, torque on")
      set_state(ST_LOCKED)
    end

  elseif state == ST_LOCKED then
    drive_goals(held)
    if goals and differs(goals, held, P_TOL:get()) then
      if arming:is_armed() then
        warn_every("armed", WARN, "legs stay locked while ARMED")
      else
        say(INFO, "unlocking legs")
        set_state(ST_UNLOCKING)
        lock_on = true
      end
    end

  elseif state == ST_UNLOCKING then
    drive_goals(held)
    lock_on = true
    if t - t_state >= P_UNLOCK_MS:get() then
      set_state(ST_MOVING); t_inpos = nil
    end

  elseif state == ST_MOVING then
    lock_on = true
    if goals then drive_goals(goals) end
    if goals and at_end(goals) and all_near(goals, P_TOL:get()) then
      t_inpos = t_inpos or t
      if t - t_inpos >= P_LOCK_MS:get() then
        for i = 1, 4 do held[i] = goals[i] end
        lock_on = false
        set_state(ST_LOCKED)
        say(INFO, legs_at("F") and "legs locked in FLY" or "legs locked in DRIVE")
      end
    else
      t_inpos = nil
    end
    -- a leg that never arrives: stop the coil (it would overheat), hold, and FAULT
    if state == ST_MOVING and t - t_state > P_SOL_MAX:get() then
      local _, i = all_near(goals or held, P_TOL:get())
      say(ERR, string.format("leg %s not in place after %ds: FAULT, solenoids off",
        LEGS[i or 1], math.floor(P_SOL_MAX:get() / 1000)))
      for k = 1, 4 do held[k] = servo[k].pos or held[k] end
      lock_on = false
      set_state(ST_FAULT)
    end
  end

  -- FAULT: keep the legs where they stopped, solenoids off, wheels stopped
  if state == ST_FAULT then drive_goals(held) end

  -- solenoids per side: a MOSFET is on only while a leg of its side is active and locking
  local full = full_pulse()
  local left_active  = active[1] or active[3]    -- FL, RL
  local right_active = active[2] or active[4]    -- FR, RR
  out(OUT_LOCK_L, (lock_on and left_active) and full or 0)
  out(OUT_LOCK_R, (lock_on and right_active) and full or 0)

  if P_WHEELS:get() >= 1 then
    local ok = state == ST_LOCKED and legs_at("D") and not arming:is_armed()
    -- a side outside EVH_WHEELMASK is braked (both inputs low), never driven
    wheel_side(WHEEL_L, OUT_LA, OUT_LB, ok and (wmask & 1) == 1, full)
    wheel_side(WHEEL_R, OUT_RA, OUT_RB, ok and (wmask & 2) == 2, full)
  end

  pump()                 -- one bus packet this loop (queued in the order they were made)
  update_arming()

  tick = tick + 1
  if tick % 5 == 0 then
    gcs:send_named_float("EVH", state)
    local p = {}
    for i = 1, 4 do p[i] = servo[i].pos or -1 end
    logger:write("EVHW", "St,P1,P2,P3,P4,Lk", "BhhhhB", state, p[1], p[2], p[3], p[4], lock_on and 1 or 0)
  end
end

local function update()
  local ok, e = pcall(step)
  if not ok then
    pcall(all_off)
    say(ERR, "internal error: " .. tostring(e))
    return update, 1000
  end
  return update, LOOP_MS
end

if not auth_id then say(ERR, "no arming auth slot: arming NOT blocked!") end
say(INFO, "loaded, bus " .. math.floor(P_BAUD:get()) .. " baud")
return update, 500
