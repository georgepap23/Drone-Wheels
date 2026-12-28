-- evoborne.lua : DRIVE/FLY transformation + ground driving (manual and autonomous)
--                for Evo-Borne on ArduCopter
--
-- Runs INSIDE ArduPilot, so the same file works in SITL/Gazebo and on the real
-- MicoAir743v2 (copy to APM/scripts/ on the SD card).
--
-- What it does
--   1. RC switch (RCx_OPTION = 300, RC7 by default): low/mid = DRIVE, high = FLY.
--   2. Moves the 4 hip servos SLOWLY (TRAVEL_MS) instead of jumping 1000 -> 2000.
--   3. In DRIVE (legs folded, disarmed) the normal flight modes become ground
--      modes, like ArduRover:
--        AUTO              drive the mission waypoints up to the first TAKEOFF
--        GUIDED            drive to the point clicked on the map ("Go to location")
--        RTL / SMART_RTL   drive back to home
--        LOITER/BRAKE/POSHOLD  HOLD: stop and stay
--        any other mode    MANUAL: pitch stick = forward/back, roll stick = turn
--   4. AUTO missions can mix driving and flying:
--        WP, WP, ..., TAKEOFF, WP, ..., LAND, WP, ...
--      The ground leg ends at TAKEOFF. With EVO_AUTO_FLY = 0 the pilot switches
--      to FLY and arms (in AUTO). With EVO_AUTO_FLY = 1 the script unfolds the
--      legs and arms by itself, and after a landing in AUTO folds the legs and
--      drives the following ground waypoints.
--   5. Safety interlocks
--        - never transforms while ARMED (switch changes are ignored + warned)
--        - blocks ARM unless the legs are fully in FLY and have settled (SETTLE_MS)
--        - wheels only turn in full DRIVE and DISARMED
--        - RC failsafe or no position -> wheels stop
--        - at boot it waits for the switch to be in DRIVE before doing anything
--        - moving the switch always cancels what the script decided by itself
--
-- Tuning parameters (visible in the GCS parameter list after a reboot):
--   EVO_SPD_MAX    ground speed at full wheel command (m/s)      measure it!
--   EVO_SPEED      cruise speed in AUTO/GUIDED/RTL (m/s)         like WP_SPEED
--   EVO_WP_RADIUS  waypoint reached radius (m)                   like WP_RADIUS
--   EVO_TURN_P     steering gain: wheel turn command per rad of heading error
--   EVO_TURN_MAX   max turn command (0..1)
--   EVO_LOOKAHEAD  path-following look-ahead distance (m)
--   EVO_SPD_P      speed controller gain
--   EVO_AUTO_FLY   1 = transform + arm + take off by itself at a TAKEOFF item
--
-- Output map (params/evo_borne_hybrid.parm, matches sim/models/Evo-Borne/model.sdf)
--   SERVO1-4   rotors (ArduPilot mixer, 33-36)
--   SERVO5-8   hips FL, FR, RL, RR   -> Script1-4 (94-97)
--   SERVO9,11  wheels FL, RL         -> Script5 (98)  = left side
--   SERVO10,12 wheels FR, RR         -> Script6 (99)  = right side
--   One function per side drives both wheels on that side.
--   REAL FC (params/evo_borne_fc.params): the hip and left-wheel functions sit on
--   SERVO12-16 (no pins), the right-wheel function on SERVO11 (signal pin unconnected).
--   lua/evo_hw.lua turns them into ST3020 bus packets, MDD3A A/B duty and the
--   solenoid locks (M9 left, M10 right). Keep the HIPS PWM at 1000/2000 there.

-- ================= SETTINGS (calibrate on the bench) =================
local SW_OPTION = 300

-- { name, SERVOx_FUNCTION, PWM in DRIVE, PWM in FLY }
-- Gazebo model: all four use 1000 = folded, 2000 = unfolded 90 deg.
-- REAL VEHICLE: mirrored servos may need DRIVE/FLY swapped. Start with a small
-- range (e.g. 1400-1600) and widen until each leg just reaches its end stop.
local HIPS = {
  { "FL", 94, 1000, 2000 },
  { "FR", 95, 1000, 2000 },
  { "RL", 96, 1000, 2000 },
  { "RR", 97, 1000, 2000 },
}

local FUNC_WHEEL_L = 98
local FUNC_WHEEL_R = 99
local DEADBAND     = 0.06    -- stick dead band (fraction of full throw)

local TRAVEL_MS     = 2000   -- full DRIVE <-> FLY travel time (slow = lower servo current)
local SETTLE_MS     = 2000   -- wait in FLY before ARM is allowed
local AUTO_ARM_MS   = 3000   -- countdown before the script arms by itself (EVO_AUTO_FLY)
local AUTO_ARM_RETRY_MS = 2000   -- retry period if ArduPilot refuses to arm
local AUTO_ARM_TRY_MS   = 60000  -- give up after this long
local STATUS_MS     = 10000  -- progress message period while navigating
local LOOP_MS       = 20     -- 50 Hz

-- ================= PARAMETERS =================
local PARAM_KEY = 47
assert(param:add_table(PARAM_KEY, "EVO_", 8), "EVO: could not add param table")
local function add(i, name, default)
  assert(param:add_param(PARAM_KEY, i, name, default), "EVO: could not add EVO_" .. name)
  return Parameter("EVO_" .. name)
end
local P_SPD_MAX   = add(1, "SPD_MAX", 0.14)
local P_SPEED     = add(2, "SPEED", 0.12)
local P_WP_RADIUS = add(3, "WP_RADIUS", 0.5)
local P_TURN_P    = add(4, "TURN_P", 1.2)
local P_TURN_MAX  = add(5, "TURN_MAX", 0.8)
local P_LOOKAHEAD = add(6, "LOOKAHEAD", 1.0)
local P_SPD_P     = add(7, "SPD_P", 0.5)
local P_AUTO_FLY  = add(8, "AUTO_FLY", 0)     -- 0 for the first real tests: pilot flies from the switch

-- ================= CONSTANTS =================
local ERR, WARN, INFO = 3, 4, 6
local MODE_AUTO, MODE_GUIDED, MODE_LOITER, MODE_RTL = 3, 4, 5, 6
local MODE_POSHOLD, MODE_BRAKE, MODE_SMART_RTL = 16, 17, 21
local CMD_WAYPOINT, CMD_LOITER_UNLIM, CMD_LOITER_TURNS, CMD_LOITER_TIME = 16, 17, 18, 19
local CMD_RTL, CMD_LAND, CMD_TAKEOFF, CMD_SPLINE_WP = 20, 21, 22, 82
local CMD_VTOL_TAKEOFF, CMD_VTOL_LAND, CMD_NAV_LAST = 84, 85, 95
local CMD_DO_CHANGE_SPEED = 178
local STEP = LOOP_MS / TRAVEL_MS

-- ================= STATE =================
-- transformation
local pos, target = 0.0, 0.0       -- 0 = DRIVE, 1 = FLY
local settle_left = 0
local need_drive = true            -- true = wait for switch in DRIVE (at boot)
local need_drive_warned = false
local armed_warned = false
local was_armed = false
local sw = nil
local sw_last = nil                -- last switch position, to detect moves
local auto_target = nil            -- leg position chosen by the script (nil = follow switch)
local auth_id = arming:get_aux_auth_id()

-- EVO_AUTO_FLY take-off: arm and climb in GUIDED (start_takeoff), then return to
-- AUTO at the hover item. Arming in AUTO did not start the take-off in SITL.
local TAKEOFF_ALT_M  = 5           -- must match the TAKEOFF item in the mission
local takeoff_pending = false      -- legs in FLY and settled: take off next
local takeoff_hover  = nil         -- mission index of the item after TAKEOFF
local takeoff_retry  = 0           -- earliest time to retry a refused arm (ms)
local climbing = false             -- GUIDED take-off in progress

-- ground navigation
local nav = {
  mode = nil,            -- ground mode name last used
  idx = nil,             -- AUTO: mission index being driven
  idx_set = nil,         -- AUTO: index we last pushed with set_current_cmd
  origin = nil,          -- start of the current path segment
  hold_until = nil,      -- AUTO: wait at a waypoint until this time (ms)
  done = false,          -- AUTO/GUIDED/RTL: target reached / mission finished
  speed = nil,           -- AUTO: speed set by DO_CHANGE_SPEED
  takeoff_idx = nil,     -- AUTO: ground leg finished at this TAKEOFF item
  guided_tgt = nil,      -- GUIDED: last target, to detect a new one
  next_status = 0,
  arm_at = nil,          -- EVO_AUTO_FLY: time of the next arming attempt
  arm_until = nil,       -- EVO_AUTO_FLY: give up arming after this time
  flight_idx = nil,      -- AUTO: mission item while flying (Copter resets the
                         --       mission to item 1 when it disarms)
  resume_idx = nil,      -- AUTO: continue the ground leg here after a landing
}
local tick = 0
local manual_ready = false         -- MANUAL: sticks were centred since entering the mode
local manual_wait_said = false

local function say(sev, msg) gcs:send_text(sev, "EVO: " .. msg) end

local function clamp(x, lo, hi)
  if x < lo then return lo elseif x > hi then return hi end
  return x
end

local function wrap_pi(a)
  while a > math.pi do a = a - 2 * math.pi end
  while a < -math.pi do a = a + 2 * math.pi end
  return a
end

local function lerp(a, b, t) return math.floor(a + (b - a) * t + 0.5) end

local function now_ms() return millis():tofloat() end

local function get_yaw()
  if ahrs.get_yaw_rad then return ahrs:get_yaw_rad() end   -- newer ArduPilot
  return ahrs:get_yaw()
end

-- Outputs expire after OUT_TIMEOUT_MS: if this script stops, the hips and wheels
-- fall back to SERVOx_TRIM (0 on the real FC), so evo_hw.lua holds the legs and
-- stops the wheels instead of repeating the last command.
local OUT_TIMEOUT_MS = 200
local function set_fn(func, pwm)
  local ch = SRV_Channels:find_channel(func)
  if ch then SRV_Channels:set_output_pwm_chan_timeout(ch, pwm, OUT_TIMEOUT_MS) end
end

local function write_hips()
  for _, h in ipairs(HIPS) do
    set_fn(h[2], lerp(h[3], h[4], pos))
  end
end

local function set_wheels(left, right)
  local m = math.max(1, math.abs(left), math.abs(right))
  set_fn(FUNC_WHEEL_L, lerp(1500, 2000, left / m))
  set_fn(FUNC_WHEEL_R, lerp(1500, 2000, right / m))
end

local function stick(chan, reverse)
  local v = rc:get_pwm(chan)
  if not v or v < 900 then return 0 end
  local x = (v - 1500) / 500
  if reverse then x = -x end
  if math.abs(x) < DEADBAND then return 0 end
  return clamp(x, -1, 1)
end

-- Leg request from evo_land.lua through the parameter ELD_FOLD (nil = none).
-- The parameter only exists once that script runs, so look it up lazily.
local P_FOLD = Parameter()
local fold_found = false
local function fold_request()
  if not fold_found then
    fold_found = P_FOLD:init("ELD_FOLD")
    if not fold_found then return nil end
  end
  local v = P_FOLD:get()
  if v == nil or v < 0 then return nil end
  return clamp(v, 0.0, 1.0)
end

-- Obstacle avoidance by evo_avoid.lua (parameters EAV_*, only exist when it runs).
-- We publish the target direction (EAV_GOAL deg, + = right of the nose), the
-- distance (EAV_GDIST) and a counter (EAV_GBEAT); it answers with EAV_ACT
-- (1 = steer to EAV_HDG deg instead), EAV_SPD (speed scale 0..1, < 0 = back up
-- at that wheel command). Ignored unless its counter EAV_BEAT keeps changing.
local AV = { "GOAL", "GDIST", "GBEAT", "ACT", "HDG", "SPD", "BEAT" }
local P_AV = {}
local av_found, av_gbeat, av_beat, av_beat_ms = false, 0, nil, 0
local av_dead_said = false
local function avoid_request(err, dist)
  if not av_found then
    av_found = true
    for _, n in ipairs(AV) do
      P_AV[n] = Parameter()
      if not P_AV[n]:init("EAV_" .. n) then av_found = false end
    end
    if not av_found then return err, 1.0 end
  end
  av_gbeat = (av_gbeat + 1) % 10000
  P_AV.GOAL:set(math.deg(err))
  P_AV.GDIST:set(dist)
  P_AV.GBEAT:set(av_gbeat)
  local b = P_AV.BEAT:get()
  if b ~= av_beat then av_beat, av_beat_ms = b, now_ms() end
  if now_ms() - av_beat_ms > 500 then                       -- evo_avoid.lua died: stop, don't drive blind
    if not av_dead_said then say(WARN, "avoidance script stopped: wheels stopped"); av_dead_said = true end
    return err, 0.0
  end
  av_dead_said = false
  local spd = clamp(P_AV.SPD:get() or 1.0, -1.0, 1.0)
  if (P_AV.ACT:get() or 0) > 0 then
    return wrap_pi(math.rad(P_AV.HDG:get() or 0)), spd
  end
  return err, spd
end

local function update_arming()
  if not auth_id then return end
  if pos >= 1.0 and target >= 1.0 and settle_left <= 0 then
    arming:set_aux_auth_passed(auth_id)
  else
    arming:set_aux_auth_failed(auth_id, "EVO: not in FLY position")
  end
end

-- ================= GROUND NAVIGATION =================
local function item_location(it)
  local l = Location()
  l:lat(it:x())
  l:lng(it:y())
  return l
end

-- Drive towards `tgt`, following the line origin -> tgt (pure pursuit).
-- Returns true when within EVO_WP_RADIUS. `stop_at` = slow down on approach.
local function drive_to(loc, tgt, origin, speed, stop_at)
  local dist = loc:get_distance(tgt)
  if dist <= P_WP_RADIUS:get() then return true, dist end

  local bearing = nil
  if origin then
    local seg = origin:get_distance_NE(tgt)                     -- N, E of the segment
    local seg_len = seg:length()
    if seg_len > 1.0 then
      local p = origin:get_distance_NE(loc)
      local t = clamp((p:x() * seg:x() + p:y() * seg:y()) / (seg_len * seg_len), 0, 1)
      local ahead = t + P_LOOKAHEAD:get() / seg_len
      if ahead < 1 then
        local aim_n = seg:x() * ahead - p:x()
        local aim_e = seg:y() * ahead - p:y()
        bearing = math.atan(aim_e, aim_n)
      end
    end
  end
  if not bearing then
    local ne = loc:get_distance_NE(tgt)
    bearing = math.atan(ne:y(), ne:x())
  end

  local yaw = get_yaw()
  local err = wrap_pi(bearing - yaw)

  -- obstacle avoidance (evo_avoid.lua): may replace the heading, slow down or back up
  local av_spd
  err, av_spd = avoid_request(err, dist)
  if av_spd < 0 then
    set_wheels(av_spd, av_spd)                                 -- back up straight
    return false, dist
  end

  local turn_max = P_TURN_MAX:get()
  local turn = clamp(P_TURN_P:get() * err, -turn_max, turn_max)

  -- speed: cruise, slower when pointing the wrong way or approaching a stop
  local v = speed
  if math.abs(err) > math.rad(45) then v = v * 0.3 end
  if stop_at then v = math.min(v, math.max(0.3 * speed, 0.5 * dist)) end
  v = v * av_spd

  local spd_max = math.max(P_SPD_MAX:get(), 0.01)
  local gs = ahrs:groundspeed_vector()
  local fwd = gs:x() * math.cos(yaw) + gs:y() * math.sin(yaw)
  local thr = clamp(v / spd_max + P_SPD_P:get() * (v - fwd) / spd_max, 0, 1)

  set_wheels(thr + turn, thr - turn)
  return false, dist
end

local function status(text)
  local t = now_ms()
  if t >= nav.next_status then
    say(INFO, text)
    nav.next_status = t + STATUS_MS
  end
end

local function reset_nav(mode_name)
  nav.mode = mode_name
  nav.idx, nav.idx_set, nav.origin, nav.hold_until = nil, nil, nil, nil
  nav.done, nav.takeoff_idx, nav.guided_tgt, nav.arm_at = false, nil, nil, nil
  nav.next_status = 0
end

-- AUTO: walk the mission from the current item. Returns nothing; writes wheels.
local function run_auto(loc)
  local n = mission:num_commands()
  if n <= 1 then
    if not nav.done then say(WARN, "AUTO: no mission") end
    nav.done = true
    set_wheels(0, 0)
    return
  end
  -- after a landing, continue after the LAND item
  if nav.idx == nil and nav.resume_idx then
    local r = nav.resume_idx
    nav.resume_idx = nil
    if r < n then
      mission:set_current_cmd(r)
      say(INFO, "AUTO: continue at item " .. r)
    else
      say(INFO, "AUTO: mission complete")
      nav.done = true
      nav.idx = r
      set_wheels(0, 0)
      return
    end
  end
  -- follow "set current waypoint" from the GCS
  local cur = mission:get_current_nav_index()
  if nav.idx == nil or (cur ~= nav.idx_set and cur ~= nav.idx and cur > 0) then
    if nav.idx ~= nil then say(INFO, "AUTO: jump to item " .. cur) end
    nav.idx = math.max(cur, 1)
    nav.idx_set = cur
    nav.origin = loc
    nav.hold_until, nav.done, nav.takeoff_idx = nil, false, nil
  end
  if nav.done or nav.takeoff_idx then
    set_wheels(0, 0)
    return
  end

  -- run non-moving items (DO commands, skipped NAV commands) in one go
  for _ = 1, 20 do
    if nav.idx >= n then
      say(INFO, "AUTO: mission complete")
      nav.done = true
      set_wheels(0, 0)
      return
    end
    local it = mission:get_item(nav.idx)
    local cmd = it:command()
    if cmd == CMD_TAKEOFF or cmd == CMD_VTOL_TAKEOFF then
      nav.takeoff_idx = nav.idx
      if mission:get_current_nav_index() ~= nav.idx then mission:set_current_cmd(nav.idx) end
      nav.idx_set = nav.idx
      if P_AUTO_FLY:get() > 0 then
        say(INFO, "ground leg done: guided take-off")
        takeoff_hover = nav.idx + 1
        takeoff_pending = true
        auto_target = 1.0
      else
        say(INFO, "ground leg done: switch FLY, then ARM")
      end
      set_wheels(0, 0)
      return
    elseif cmd == CMD_DO_CHANGE_SPEED then
      if it:param2() > 0 then
        nav.speed = it:param2()
        say(INFO, string.format("AUTO: speed %.2f m/s", nav.speed))
      end
      nav.idx = nav.idx + 1
    elseif cmd == CMD_WAYPOINT or cmd == CMD_LOITER_UNLIM or cmd == CMD_LOITER_TURNS
        or cmd == CMD_LOITER_TIME or cmd == CMD_SPLINE_WP or cmd == CMD_RTL then
      break                                          -- a place to drive to
    else
      if cmd <= CMD_NAV_LAST then
        say(WARN, "AUTO: skip item " .. nav.idx .. " (cmd " .. cmd .. ")")
      end
      nav.idx = nav.idx + 1
    end
  end

  local it = mission:get_item(nav.idx)
  local cmd = it:command()
  local tgt
  if cmd == CMD_RTL then
    tgt = ahrs:get_home()
  else
    tgt = item_location(it)
    if it:x() == 0 and it:y() == 0 then tgt = nil end       -- "here": nothing to do
  end
  if cmd ~= CMD_RTL and nav.idx_set ~= nav.idx then
    mission:set_current_cmd(nav.idx)                         -- GCS shows the active WP
    nav.idx_set = nav.idx
  end

  -- holding at a reached waypoint?
  if nav.hold_until then
    set_wheels(0, 0)
    if nav.hold_until > 0 and now_ms() >= nav.hold_until then
      nav.hold_until = nil
      nav.origin = tgt or loc
      nav.idx = nav.idx + 1
    end
    return
  end

  local reached, dist = true, 0
  if tgt then
    local nxt = (nav.idx + 1 < n) and mission:get_item(nav.idx + 1) or nil
    local stop_at = cmd ~= CMD_WAYPOINT or it:param1() > 0 or nxt == nil
        or nxt:command() == CMD_TAKEOFF or nxt:command() == CMD_VTOL_TAKEOFF
    reached, dist = drive_to(loc, tgt, nav.origin, nav.speed or P_SPEED:get(), stop_at)
  end
  if not reached then
    status(string.format("AUTO: item %d, %.1f m", nav.idx, dist))
    return
  end

  set_wheels(0, 0)
  say(INFO, "AUTO: reached item " .. nav.idx)
  nav.next_status = 0
  if cmd == CMD_RTL then
    say(INFO, "AUTO: home, mission complete")
    nav.done = true
  elseif cmd == CMD_LOITER_UNLIM then
    nav.hold_until = -1                                       -- forever
  elseif (cmd == CMD_WAYPOINT or cmd == CMD_LOITER_TIME) and it:param1() > 0 then
    nav.hold_until = now_ms() + it:param1() * 1000
  else
    nav.origin = tgt or loc
    nav.idx = nav.idx + 1
  end
end

local function run_goto(loc, tgt, label)
  if not tgt then
    set_wheels(0, 0)
    return
  end
  if nav.guided_tgt == nil or nav.guided_tgt:get_distance(tgt) > 0.5 then
    nav.guided_tgt = tgt
    nav.origin = loc
    nav.done = false
    nav.next_status = 0
  end
  if nav.done then
    set_wheels(0, 0)
    return
  end
  local reached, dist = drive_to(loc, tgt, nav.origin, P_SPEED:get(), true)
  if reached then
    set_wheels(0, 0)
    nav.done = true
    say(INFO, label .. ": reached")
  else
    status(string.format("%s: %.1f m", label, dist))
  end
end

-- One ground-driving step. Only called in full DRIVE, disarmed, switch OK.
local function drive_step()
  local mode = vehicle:get_mode()
  local name
  if mode == MODE_AUTO then name = "AUTO"
  elseif mode == MODE_GUIDED then name = "GUIDED"
  elseif mode == MODE_RTL or mode == MODE_SMART_RTL then name = "RTL"
  elseif mode == MODE_LOITER or mode == MODE_BRAKE or mode == MODE_POSHOLD then name = "HOLD"
  else name = "MANUAL" end
  if name ~= nav.mode then
    reset_nav(name)
    manual_ready, manual_wait_said = false, false   -- MANUAL must wait for centred sticks
    if name ~= "MANUAL" then say(INFO, "ground " .. name) end
  end

  -- RC lost (ArduPilot has detected RC failsafe) -> stop the wheels.
  -- The receiver must not "hold last position" on link loss (with ELRS over
  -- CRSF it stops sending frames, which ArduPilot detects).
  if not rc:has_valid_input() then
    set_wheels(0, 0)
    return
  end

  if name == "MANUAL" then
    local fwd  = stick(2, true)    -- pitch: stick forward = low PWM = drive forward
    local turn = stick(1, false)   -- roll: right = turn right
    -- After a mode change the car must not move until both sticks are back at
    -- centre: a stick held over at the switch would otherwise make it jump.
    if not manual_ready then
      if fwd == 0 and turn == 0 then
        manual_ready = true
        say(INFO, "MANUAL: sticks centred, driving")
      else
        set_wheels(0, 0)
        if not manual_wait_said then
          say(WARN, "MANUAL: centre the sticks to drive")
          manual_wait_said = true
        end
        return
      end
    end
    set_wheels(fwd + turn, fwd - turn)
    return
  end
  if name == "HOLD" then
    set_wheels(0, 0)
    return
  end

  local loc = ahrs:get_location()
  if not loc or not ahrs:healthy() then
    set_wheels(0, 0)
    status(name .. ": no position, stopped")
    return
  end

  if name == "AUTO" then
    run_auto(loc)
  elseif name == "GUIDED" then
    run_goto(loc, vehicle:get_target_location(), "GUIDED")
  else
    run_goto(loc, ahrs:get_home(), "RTL")
  end
end

-- ================= MAIN LOOP =================
-- One control step. Called only through update() below, which catches errors.
local function step()
  if not sw then
    sw = rc:find_channel_for_option(SW_OPTION)
    if not sw then
      say(WARN, "no switch: set RCx_OPTION=300")
      update_arming()
      return
    end
  end

  local sw_pos = sw:get_aux_switch_pos()
  local sw_want = (sw_pos == 2) and 1.0 or 0.0
  if sw_last ~= nil and sw_pos ~= sw_last and auto_target ~= nil then
    auto_target = nil                                 -- pilot took over
    takeoff_pending = false                           -- cancel the guided take-off
    nav.arm_at = nil
    say(INFO, "switch moved: pilot in control")
  end
  sw_last = sw_pos
  local want = auto_target or sw_want
  local armed = arming:is_armed()

  -- remember where the mission is while flying in AUTO
  local in_auto = vehicle:get_mode() == MODE_AUTO
  if armed and in_auto then
    nav.flight_idx = mission:get_current_nav_index()
  elseif armed then
    nav.flight_idx = nil
  end
  -- after a landing in AUTO: continue the ground leg after the LAND item
  if was_armed and not armed then
    nav.resume_idx = nil
    if in_auto and nav.flight_idx then
      local it = mission:get_item(nav.flight_idx)
      if it and (it:command() == CMD_LAND or it:command() == CMD_VTOL_LAND) then
        nav.resume_idx = nav.flight_idx + 1
      end
    end
    nav.flight_idx = nil
    -- EVO_AUTO_FLY: fold by itself
    if nav.resume_idx and P_AUTO_FLY:get() > 0 and target == 1.0 then
      auto_target = 0.0
      want = 0.0
      say(INFO, "landed: folding to continue mission")
    end
  end
  was_armed = armed

  -- wait for the switch in DRIVE at boot
  if need_drive then
    if sw_want == 0.0 then
      need_drive = false
      need_drive_warned = false
      say(INFO, "ready (DRIVE)")
    elseif not need_drive_warned then
      say(WARN, "switch to DRIVE first")
      need_drive_warned = true
    end
  end

  -- evo_land.lua (experimental) may take the legs while flying: ELD_FOLD >= 0
  -- is the wanted leg position (1 = FLY .. 0 = DRIVE), -1 = no request.
  -- Never while ARMED: the legs must not move in flight (the switch branch below
  -- already refuses that case with a warning).
  local ov = fold_request()
  if ov ~= nil and not armed then
    pos, target = ov, ov
    armed_warned = false
    if ov == 0.0 then auto_target = 0.0 end   -- stay in DRIVE after the landing, like "landed: folding"
  elseif not need_drive and want ~= target then
    if armed then
      if not armed_warned then
        say(ERR, "DISARM first! request ignored")
        armed_warned = true
      end
    else
      target = want
      armed_warned = false
      say(INFO, (target == 1.0) and "-> FLY" or "-> DRIVE")
    end
  end
  if want == target then armed_warned = false end

  local was_moving = (pos ~= target)
  if not armed then
    if pos < target then
      pos = math.min(target, pos + STEP)
    elseif pos > target then
      pos = math.max(target, pos - STEP)
    end
  end
  if was_moving and pos == target then
    if target == 1.0 then
      settle_left = SETTLE_MS
      say(INFO, "FLY position reached, settling")
    else
      settle_left = 0
      say(INFO, "DRIVE position reached, wheels enabled")
      reset_nav(nil)
    end
  end
  if settle_left > 0 then
    settle_left = settle_left - LOOP_MS
    if settle_left <= 0 then
      say(INFO, "ready to ARM")
    end
  end

  -- EVO_AUTO_FLY take-off: once the legs are in FLY and settled, switch to GUIDED,
  -- arm and start the take-off to TAKEOFF_ALT_M. ArduPilot's pre-arm checks may
  -- refuse for a few seconds after the legs move, so retry every 2 s.
  if takeoff_pending and not armed and pos == 1.0 and settle_left <= 0 then
    if not rc:has_valid_input() then
      takeoff_pending = false
      say(WARN, "no RC: auto take-off cancelled")
    elseif now_ms() >= takeoff_retry then
      vehicle:set_mode(MODE_GUIDED)
      if arming:arm() then
        vehicle:start_takeoff(TAKEOFF_ALT_M)
        takeoff_pending = false
        climbing = true
        say(INFO, "guided take-off to " .. TAKEOFF_ALT_M .. " m")
      else
        takeoff_retry = now_ms() + AUTO_ARM_RETRY_MS
        say(WARN, "guided ARM refused, retrying, see PreArm")
      end
    end
  end

  -- climbing: when about 90 % of the target altitude is reached, hand back to AUTO
  -- at the hover item, so the mission continues (hover, fly, land, drive)
  if climbing then
    local d = ahrs:get_relative_position_D_home()    -- NED down, m, relative to home
    -- read the arm state now: "armed" was taken at the start of this loop, before
    -- the arm command in this same loop, so it would cancel the climb at once
    if not arming:is_armed() then
      climbing = false
    elseif d == nil then
      say(WARN, "climb: no altitude from AHRS")
    else
      local alt = -d
      if now_ms() >= nav.next_status then                -- debug: altitude every 2 s
        say(INFO, string.format("climb: %.1f m (target %d m)", alt, TAKEOFF_ALT_M))
        nav.next_status = now_ms() + 2000
      end
      if alt >= 0.9 * TAKEOFF_ALT_M then
        climbing = false
        mission:set_current_cmd(takeoff_hover)
        vehicle:set_mode(MODE_AUTO)
        say(INFO, "at altitude: back to AUTO, item " .. takeoff_hover)
      end
    end
  end

  write_hips()
  if pos == 0.0 and target == 0.0 and not armed and not need_drive then
    drive_step()
  else
    if nav.mode ~= nil and nav.mode ~= "MANUAL" then reset_nav(nil) end
    set_wheels(0, 0)
  end
  update_arming()

  tick = tick + 1
  if tick % 10 == 0 then gcs:send_named_float("EVO", pos) end   -- 0 = DRIVE .. 1 = FLY
end

-- Scheduler entry point. An error stops the wheels and retries after 1 s, instead
-- of halting the script with the last command still on the outputs.
function update()
  local ok, err = pcall(step)
  if not ok then
    pcall(set_wheels, 0, 0)
    gcs:send_text(ERR, "EVO: internal error, wheels stopped: " .. tostring(err))
    return update, 1000
  end
  return update, LOOP_MS
end

if not auth_id then say(ERR, "no arming auth slot: arming NOT blocked!") end
-- at boot: legs in DRIVE, wheels stopped, arming blocked
write_hips()
set_wheels(0, 0)
update_arming()
say(INFO, "loaded")
return update, 1000
