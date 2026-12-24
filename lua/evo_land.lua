-- evo_land.lua: EXPERIMENTAL. Land as a car: fold the legs just above the ground.
--
-- Sequence, started by ArduCopter's LAND mode (and ELD_ENABLE = 1):
--   LAND descends -> below ELD_ALT metres: switch to GUIDED and hold the spot
--   (HOLD, ELD_HOLD_S) -> fold the legs FLY -> DRIVE over ELD_FOLD_S (FOLD)
--   -> LAND again -> touchdown, disarm (LANDING) -> back to idle.
--
-- This script does NOT move the legs itself. It only publishes the wanted leg
-- position in the parameter ELD_FOLD (1 = FLY .. 0 = DRIVE, -1 = no request);
-- evoborne.lua applies it (it is the only script that writes the hip servos,
-- and it normally refuses to move them while armed).
--
-- Abort: if the mode changes to anything but LAND/GUIDED during the sequence,
-- the legs go back to FLY at once and the request is released.
--
-- Install (SITL): ln -sf ../../../../lua/evo_land.lua external/ardupilot/ArduCopter/scripts/evo_land.lua

local PARAM_KEY = 49            -- evoborne.lua uses 47, evo_hw.lua 48
local LOOP_MS   = 50

assert(param:add_table(PARAM_KEY, "ELD_", 7), "ELD: could not add param table")
local function add(i, name, default)
  assert(param:add_param(PARAM_KEY, i, name, default), "ELD: could not add ELD_" .. name)
  return Parameter("ELD_" .. name)
end
local P_ENABLE = add(1, "ENABLE", 0)       -- 1 = run the sequence
local P_ALT    = add(2, "ALT", 0.6)        -- height (m) where the fold starts
local P_HOLD_S = add(3, "HOLD_S", 1.5)     -- hold time (s) before folding
local P_FOLD_S = add(4, "FOLD_S", 1.5)     -- fold duration (s)
local P_END    = add(5, "END", 0.0)        -- leg position at the end (0 = full DRIVE)
local P_FOLD   = add(6, "FOLD", -1)        -- request read by evoborne.lua
local P_STILL  = add(7, "STILL_S", 1.5)    -- s of no vertical motion after the descent -> disarm

local ERR, WARN, INFO = 3, 4, 6
local MODE_GUIDED, MODE_LAND = 4, 9

local state = "IDLE"            -- IDLE, HOLD, FOLD, LANDING, ABORT
local t0 = 0

local function say(sev, msg) gcs:send_text(sev, "ELD: " .. msg) end
local function now_ms() return millis():tofloat() end

local descended = false      -- LANDING: the descent has been seen
local still_since = nil      -- LANDING: time the vehicle became still

local function set_state(s)
  state = s
  t0 = now_ms()
  descended = false
  still_since = nil
  say(INFO, s)
end

local function release()
  P_FOLD:set(-1)
  state = "IDLE"
end

local function altitude()
  local d = ahrs:get_relative_position_D_home()   -- NED down from home, m
  if d == nil then return nil end
  return -d
end

function update()
  local armed = arming:is_armed()
  local mode = vehicle:get_mode()

  if state == "IDLE" then
    if P_ENABLE:get() > 0 and armed and mode == MODE_LAND then
      local alt = altitude()
      if alt ~= nil and alt <= P_ALT:get() then
        local here = ahrs:get_location()
        if here then
          vehicle:set_mode(MODE_GUIDED)
          vehicle:set_target_location(here)      -- hold this point
          P_FOLD:set(1.0)                        -- legs stay in FLY, but evoborne.lua now owns them
          set_state("HOLD")
        end
      end
    end
    return update, LOOP_MS
  end

  -- a sequence is running: stop it if the pilot changed mode or the vehicle disarmed
  if not armed then
    if state == "LANDING" then say(INFO, "landed in DRIVE") end
    release()
    return update, LOOP_MS
  end
  if mode ~= MODE_LAND and mode ~= MODE_GUIDED and state ~= "ABORT" then
    say(WARN, "mode changed: legs back to FLY")
    P_FOLD:set(1.0)
    set_state("ABORT")
    return update, LOOP_MS
  end

  local dt = (now_ms() - t0) / 1000.0
  if state == "HOLD" then
    if dt >= P_HOLD_S:get() then set_state("FOLD") end
  elseif state == "FOLD" then
    local f = math.min(1.0, dt / math.max(0.2, P_FOLD_S:get()))
    local end_pos = P_END:get()
    P_FOLD:set(1.0 + (end_pos - 1.0) * f)
    if f >= 1.0 then
      vehicle:set_mode(MODE_LAND)
      set_state("LANDING")
    end
  elseif state == "LANDING" then
    -- On wheels ArduCopter's own land detector never fired (motors kept running,
    -- no disarm). Detect the touchdown ourselves: after we have seen the descent,
    -- the vertical speed stays near 0 for ELD_STILL_S seconds -> disarm.
    local v = ahrs:get_velocity_NED()
    if v ~= nil then
      local vz = v:z()                                  -- m/s, down is positive
      if vz > 0.2 then descended = true end
      if descended and math.abs(vz) < 0.1 then
        if still_since == nil then still_since = now_ms() end
        if (now_ms() - still_since) / 1000.0 >= P_STILL:get() then
          say(INFO, "touchdown: disarming")
          arming:disarm()
          still_since = nil
        end
      else
        still_since = nil
      end
    end
  elseif state == "ABORT" then
    if dt >= 1.0 then release() end
  end
  return update, LOOP_MS
end

say(INFO, "loaded (ELD_ENABLE=" .. tostring(P_ENABLE:get()) .. ")")
return update, 1000
