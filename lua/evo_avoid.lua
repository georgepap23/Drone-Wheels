-- evo_avoid.lua: EXPERIMENTAL. BendyRuler-style obstacle avoidance for DRIVE mode
-- (legs folded, driving on the wheels with evoborne.lua).
--
-- ArduPilot's own BendyRuler (AP_OABendyRuler) only works for the flight
-- controllers, and the Lua API can't call it, so this is the same idea in Lua.
-- It reads the SAME proximity map that flight avoidance uses (PRX1_*, from the LD06).
--
-- Every loop:
--   1. Obstacles = the proximity map (one distance per 45 deg sector). Each one is
--      spread over its sector (3 points, -20/0/+20 deg) because the sensor only
--      says "something at this distance somewhere in this sector".
--   2. If the straight line to the target is clear for EAV_LOOK m (keeping
--      EAV_MARGIN m from every point): no change, evoborne.lua drives as usual.
--   3. If not: test headings in EAV_STEP deg steps, alternating left/right away
--      from the target direction (BendyRuler's fan), and take the first one that is
--      clear. Ties go to the side of the target. The chosen heading is kept while it
--      stays clear (no zig-zag), like BendyRuler's "continue" check.
--   4. Speed: scaled down when something is closer than EAV_SLOW_M in the chosen
--      direction.
--   5. Too close (< EAV_STOP_M in front) or no clear heading: back up straight for
--      EAV_BACK_S s, then choose again. It never spins on the spot against a wall.
--
-- Talks with evoborne.lua through parameters (only the ground AUTO/GUIDED/RTL modes):
--   evoborne -> here : EAV_GOAL (target direction, deg, + = right of the nose),
--                      EAV_GDIST (m to the target), EAV_GBEAT (counter, changes each loop)
--   here -> evoborne : EAV_ACT (1 = steer to EAV_HDG instead of the target),
--                      EAV_HDG (deg, + = right), EAV_SPD (speed scale 0..1,
--                      < 0 = back up at that wheel command), EAV_BEAT (counter)
-- Each side ignores the other if its counter stops changing for 0.5 s.
-- Logged as EAV (LOG_DISARMED 1 needed: driving is always disarmed).
--
-- Install (SITL): ln -sf ../../../../lua/evo_avoid.lua external/ardupilot/ArduCopter/scripts/evo_avoid.lua

local PARAM_KEY = 50            -- evoborne 47, evo_hw 48, evo_land 49
local LOOP_MS   = 50

assert(param:add_table(PARAM_KEY, "EAV_", 19), "EAV: could not add param table")
local function add(i, name, default)
  assert(param:add_param(PARAM_KEY, i, name, default), "EAV: could not add EAV_" .. name)
  return Parameter("EAV_" .. name)
end
-- settings
local P_ENABLE = add(1,  "ENABLE", 0)     -- 1 = avoid obstacles in DRIVE
local P_LOOK   = add(2,  "LOOK", 2.0)     -- look-ahead distance to check (m)
local P_MARGIN = add(3,  "MARGIN", 0.5)   -- clearance from obstacles (m, from the lidar centre)
local P_STEP   = add(4,  "STEP", 10)      -- heading test step (deg)
local P_MAXDEV = add(5,  "MAXDEV", 120)   -- max deviation from the target direction (deg)
local P_SLOW   = add(6,  "SLOW_M", 1.5)   -- slow down when closer than this ahead (m)
local P_STOP   = add(7,  "STOP_M", 0.6)   -- closer than this ahead -> back up (m)
local P_BACK_S = add(8,  "BACK_S", 1.5)   -- back-up time (s)
local P_BACK   = add(9,  "BACK", 0.35)    -- back-up wheel command (0..1)
local P_MINSPD = add(10, "MINSPD", 0.3)   -- lowest speed scale while avoiding
-- link with evoborne.lua (don't change by hand)
local P_GOAL   = add(11, "GOAL", 0)
local P_GDIST  = add(12, "GDIST", 0)
local P_GBEAT  = add(13, "GBEAT", 0)
local P_ACT    = add(14, "ACT", 0)
local P_HDG    = add(15, "HDG", 0)
local P_SPD    = add(16, "SPD", 1.0)
local P_BEAT   = add(17, "BEAT", 0)
local P_SEC    = add(18, "SEC", 22.5)     -- half width of a sector spread (deg)
local P_CONE   = add(19, "CONE", 60)      -- front cone for the STOP check (deg)

local ERR, WARN, INFO = 3, 4, 6
local PRX_GOOD = 2

local beat = 0
local gbeat_last, gbeat_ms = nil, 0
local hold_yaw = nil                 -- chosen heading, world yaw (rad), kept while clear
local side = 0                       -- committed side (+1 right, -1 left, 0 none)
local clear_since = nil              -- time the straight line became clear
local back_until = 0                 -- back-up manoeuvre end time (ms)
local warned_nodata, said = false, ""

local function say(sev, msg) gcs:send_text(sev, "EAV: " .. msg) end
local function now_ms() return millis():tofloat() end
local function clamp(x, lo, hi) return math.max(lo, math.min(hi, x)) end
local function wrap_pi(a)
  while a > math.pi do a = a - 2 * math.pi end
  while a < -math.pi do a = a + 2 * math.pi end
  return a
end
local function once(msg) if msg ~= said then say(INFO, msg); said = msg end end

local function publish(act, hdg_deg, spd)
  P_ACT:set(act)
  P_HDG:set(hdg_deg)
  P_SPD:set(spd)
  beat = (beat + 1) % 10000
  P_BEAT:set(beat)
end

-- obstacle points in the body frame (x forward, y right), metres.
-- Only obstacles closer than `range` (the rest can't matter), each spread over its
-- whole sector (5 points) so there is no gap between two neighbouring sectors.
local function obstacle_points(range)
  local pts = {}
  local spread = math.rad(P_SEC:get())
  for i = 0, proximity:get_object_count() - 1 do
    -- returns angle (deg, + = clockwise/right) and distance, or nil if no data
    local ang, dist = proximity:get_object_angle_and_distance(i)
    if ang and dist and dist > 0 and dist < range then
      local a = math.rad(ang)
      for k = -2, 2 do
        local b = a + k * spread / 2
        pts[#pts + 1] = { dist * math.cos(b), dist * math.sin(b), dist, wrap_pi(b) }
      end
    end
  end
  return pts
end

-- smallest distance from the obstacles to the segment 0 -> len along heading h (body, rad)
local function clearance(pts, h, len)
  local cx, cy = math.cos(h), math.sin(h)
  local best = 1e9
  for _, p in ipairs(pts) do
    local proj = p[1] * cx + p[2] * cy                   -- along the heading
    if proj > 0 then                                     -- ignore what is behind
      local t = math.min(proj, len)
      local dx, dy = p[1] - t * cx, p[2] - t * cy
      best = math.min(best, math.sqrt(dx * dx + dy * dy))
    end
  end
  return best
end

-- nearest obstacle within +-cone of heading h (body, rad)
local function nearest_in_cone(pts, h, cone)
  local best = 1e9
  for _, p in ipairs(pts) do
    if math.abs(wrap_pi(p[4] - h)) <= cone then best = math.min(best, p[3]) end
  end
  return best
end

local function log(act, hdg, spd, goal, fmin, n)
  logger:write("EAV", "Act,Hdg,Spd,Goal,FMin,N", "Bfffff", act, hdg, spd, goal, fmin, n)
end

function update()
  if P_ENABLE:get() <= 0 then
    publish(0, 0, 1.0)
    return update, 200
  end

  -- is evoborne.lua driving to a target right now?
  local gb = P_GBEAT:get()
  if gb ~= gbeat_last then gbeat_last, gbeat_ms = gb, now_ms() end
  if now_ms() - gbeat_ms > 500 then
    hold_yaw, back_until, side, clear_since = nil, 0, 0, nil
    publish(0, 0, 1.0)
    return update, LOOP_MS
  end

  if proximity:get_status() ~= PRX_GOOD then
    if not warned_nodata then say(WARN, "no proximity data, avoidance off"); warned_nodata = true end
    publish(0, 0, 1.0)
    return update, LOOP_MS
  end
  warned_nodata = false

  local now = now_ms()
  local yaw = ahrs:get_yaw_rad()
  local goal = math.rad(P_GOAL:get())                     -- target direction, body frame
  local look = math.max(0.3, math.min(P_LOOK:get(), P_GDIST:get() + 0.3))
  local margin = P_MARGIN:get()
  local pts = obstacle_points(math.max(look, P_SLOW:get()) + margin + 0.5)
  local front_min = nearest_in_cone(pts, 0, math.rad(P_CONE:get()))

  -- something right behind: don't back up into it, just stop
  local rear_min = nearest_in_cone(pts, math.pi, math.rad(45))
  if (now < back_until or front_min < P_STOP:get()) and rear_min < P_STOP:get() then
    back_until = 0
    once("boxed in: stopped")
    publish(1, 0, 0.0)
    log(3, 0, 0, math.deg(goal), front_min, #pts)
    return update, LOOP_MS
  end

  -- backing up?
  if now < back_until then
    publish(0, 0, -P_BACK:get())
    log(2, 0, -P_BACK:get(), math.deg(goal), front_min, #pts)
    return update, LOOP_MS
  end
  if front_min < P_STOP:get() then
    back_until = now + P_BACK_S:get() * 1000
    hold_yaw = nil
    once("too close (" .. string.format("%.2f", front_min) .. " m): backing up")
    publish(0, 0, -P_BACK:get())
    log(2, 0, -P_BACK:get(), math.deg(goal), front_min, #pts)
    return update, LOOP_MS
  end

  -- 1) straight to the target clear? -> no change
  if clearance(pts, goal, look) >= margin then
    hold_yaw = nil
    clear_since = clear_since or now
    if now - clear_since > 1000 then side = 0; said = "" end   -- clear for 1 s: forget the side
    publish(0, 0, 1.0)
    log(0, math.deg(goal), 1.0, math.deg(goal), front_min, #pts)
    return update, LOOP_MS
  end

  clear_since = nil

  -- 2) keep the previous choice while it is still clear
  local h = nil
  if hold_yaw ~= nil then
    local hb = wrap_pi(hold_yaw - yaw)
    if clearance(pts, hb, look) >= margin then h = hb end
  end

  -- 3) BendyRuler fan: closest clear heading to the target, target side first
  if h == nil then
    local step, maxdev = math.rad(math.max(1, P_STEP:get())), math.rad(P_MAXDEV:get())
    -- side: keep the committed one; new avoidance -> the side of the target,
    -- or (target dead ahead) the side where the nearest obstacle is further away
    if side == 0 then
      if math.abs(goal) > math.rad(10) then
        side = (goal > 0) and 1 or -1
      else
        local r = nearest_in_cone(pts, math.rad(60), math.rad(40))
        local l = nearest_in_cone(pts, math.rad(-60), math.rad(40))
        side = (r >= l) and 1 or -1
      end
    end
    for _, sd in ipairs({ side, -side }) do              -- committed side first
      local k = 1
      while h == nil and k * step <= maxdev do
        local cand = wrap_pi(goal + sd * k * step)
        if clearance(pts, cand, look) >= margin then h = cand; side = sd end
        k = k + 1
      end
      if h then break end
    end
    if h == nil then
      back_until = now + P_BACK_S:get() * 1000
      once("no clear heading: backing up")
      publish(0, 0, -P_BACK:get())
      log(2, 0, -P_BACK:get(), math.deg(goal), front_min, #pts)
      return update, LOOP_MS
    end
    hold_yaw = wrap_pi(yaw + h)
    once("blocked: going " .. ((h > 0) and "right" or "left") .. " " .. string.format("%.0f", math.abs(math.deg(h))) .. " deg")
  end

  -- 4) speed: slower when something is close in the chosen direction
  local ahead = nearest_in_cone(pts, h, math.rad(30))
  local w = clamp((P_SLOW:get() - ahead) / math.max(0.1, P_SLOW:get() - P_STOP:get()), 0, 1)
  local spd = clamp(1 - w, P_MINSPD:get(), 1)
  publish(1, math.deg(h), spd)
  log(1, math.deg(h), spd, math.deg(goal), front_min, #pts)
  return update, LOOP_MS
end

publish(0, 0, 1.0)
say(INFO, "loaded (EAV_ENABLE=" .. tostring(P_ENABLE:get()) .. ")")
return update, 1000
