-- dragon_guard.lua: runs inside the flight controller (ArduCopter 4.7.x) and does not need the phone.
-- Copy it to the microSD card as APM/scripts/dragon_guard.lua. The settings files hold this file's
-- checksum (SCR_LD_CHECKSUM, SCR_RUN_CHECKSUM), so the drone refuses to arm when the file is missing,
-- changed or has stopped. After editing it, run tools/script_checksum.py --write.
--
-- It closes these gaps of a copter that is flown by a phone:
--  1. Landed in wind. ArduCopter will not say "landed" while it is asked to lean more than 15 degrees,
--     and on the ground in wind it keeps asking for more, so the motors would run until the battery is
--     empty. When the drone stands on its legs and nothing moves, this script stops the motors.
--  2. GPS lost. ArduCopter does not change to the optical-flow sensor by itself, and its emergency
--     landing without a position drifts with the wind. This script changes to optical flow while the
--     ground is in the sensor's range, changes back when GPS has been good for 5 s, and restarts a
--     landing that has lost its position so that it holds its place again.
--  3. Phone silent during a landing. The camera cradle is brought level so the lens does not face the ground.
--  4. Stop switch (pocket radio, receiver on SERIAL6). ArduCopter itself would arm without it. This script
--     refuses to arm until it hears the handset, with both switches off, and keeps the drone in Land for as
--     long as "land now" is on. In flight a silent handset changes nothing. "Motors off" works without this script.
--  5. Path planner. Does nothing with OA_TYPE 0, as in the settings files (README, "Known limits"). With OA_TYPE 1
--     ArduCopter's planner goes round what the scanner sees on a straight return (RTL). On a retraced path (SmartRTL)
--     it stops at every point and may leave a way that is known to be free. It does not land with something close to
--     the landing point, and outside the fence it hovers until the battery is empty. So this script lets it work
--     only in RTL, inside the fence and away from the landing point.

local VERSION = 3

local MODE_RTL, MODE_LAND, MODE_BRAKE, MODE_SMART_RTL = 6, 9, 17, 21
local DOWN = 25                    -- rangefinder orientation: facing down
local RNG_GOOD = 4                 -- rangefinder status "good"
local SRC_GPS, SRC_FLOW = 0, 1     -- position source sets EK3_SRC1_* and EK3_SRC2_*
local PERIOD_MS = 100

-- height sensor blocked (mud, tape, a leaf)
local BLOCKED_BELOW_M = 0.3        -- a height reading this close to "standing" ...
local BLOCKED_ABOVE_M = 2.0        -- ... while flying this far above home means the height sensor is blocked
-- 1. landed in wind
local LEGS_MARGIN_M = 0.08         -- "standing" = height reading below RNGFND1_GNDCLR + this
local THROTTLE_PART = 0.6          -- ... and throttle below this part of hover throttle
local STILL_SPEED = 0.25           -- ... and climb or sink speed below this, m/s
local STILL_TICKS = 30             -- for 3 s
local BLIND_TICKS = 100            -- without a believable height reading: the same for 10 s
-- 2. GPS
local GPS_BAD_TICKS = 5            -- 0.5 s
local GPS_GOOD_TICKS = 50          -- 5 s
local MIN_SATS = 6
local MAX_HDOP = 250               -- hundredths
local MAX_SPEED_ERR = 1.0          -- m/s, as reported by the receiver
-- 3. phone silent
local PHONE_SILENT_MS = 3000
-- 4. stop switch: channel numbers as set up in the handset (README, "Stop switch")
local CH_LAND, CH_MOTORS, CH_BEAT = 6, 7, 8
local PWM_OFF, PWM_ON = 1200, 1800 -- the limits ArduCopter uses for its switches
local BEAT_TICKS = 50              -- the handset changes CH_BEAT every second: no change for 5 s = not heard
-- what the app reads as DSTOP
local NOT_HEARD, READY, LAND_NOW, MOTORS_OFF, NOT_SET_UP, NOT_FITTED = 0, 1, 2, 3, 4, 5
local WHY_NOT = {
  [NOT_HEARD] = "Guard: stop switch radio not heard",
  [LAND_NOW] = "Guard: stop switch is at LAND NOW",
  [MOTORS_OFF] = "Guard: stop switch is at MOTORS OFF",
  [NOT_SET_UP] = "Guard: stop switch not set up (ch 6, 7)",
}

-- 5. path planner
local PLANNER_ROOM_M = 1.5         -- off closer to the landing point than its margin + this

local hover_throttle = 0.2
local still, blind = 0, 0
local gps_bad, gps_good = 0, 0
local land_without_position = false
local ticks = 0
local planner_fitted = param:get('OA_TYPE') == 1
local planner_on = 1
local stop_fitted = param:get('SERIAL6_PROTOCOL') == 23
local stop_auth = arming:get_aux_auth_id()
local stop_state, beat_high, beat_tick = NOT_HEARD, nil, nil

local function landing()
  local mode = vehicle:get_mode()
  return (mode == MODE_LAND or mode == MODE_RTL or mode == MODE_SMART_RTL) and vehicle:is_landing()
end

-- A hover needs full hover throttle, so low throttle without sinking means the legs carry the weight.
-- Sideways speed is left out on purpose: without GPS the estimate creeps while the drone stands still.
local function weight_on_legs()
  if motors:get_throttle() > THROTTLE_PART * hover_throttle then return false end
  local v = ahrs:get_velocity_NED()
  return v ~= nil and math.abs(v:z()) < STILL_SPEED
end

-- Flying well above home while the height sensor says "almost standing": the sensor is blocked.
local function height_reading_blocked()
  if not arming:is_armed() then return false end
  local above_home = -ahrs:get_relative_position_D_home()
  return above_home > BLOCKED_ABOVE_M
    and rangefinder:distance_orient(DOWN) < rangefinder:ground_clearance_orient(DOWN) + BLOCKED_BELOW_M
end

local function height_says_on_legs()
  if rangefinder:status_orient(DOWN) ~= RNG_GOOD or height_reading_blocked() then return false end
  return rangefinder:distance_orient(DOWN) < rangefinder:ground_clearance_orient(DOWN) + LEGS_MARGIN_M
end

local function stop_motors(why)
  if arming:disarm() then
    gcs:send_text(2, "Guard: landed, motors stopped (" .. why .. ")")
  end
  still, blind = 0, 0
end

local function ground_guard()
  if not arming:is_armed() then
    still, blind = 0, 0
    return
  end
  if not landing() or not weight_on_legs() then
    still = math.max(0, still - 3)          -- one noisy sample does not start the count again
    blind = math.max(0, blind - 3)
    return
  end
  blind = blind + 1
  if height_says_on_legs() then still = still + 1 else still = math.max(0, still - 3) end
  if still >= STILL_TICKS then
    stop_motors("height sensor")
  elseif blind >= BLIND_TICKS then
    stop_motors("no height reading")
  end
end

local function gps_usable()
  local i = gps:primary_sensor()
  if gps:status(i) < 3 then return false end
  if gps:num_sats(i) < MIN_SATS then return false end
  if gps:get_hdop(i) > MAX_HDOP then return false end
  local err = gps:speed_accuracy(i)
  if err and err > MAX_SPEED_ERR then return false end
  return true
end

-- Optical flow is an angle per second: it needs a true height to become a speed. With a blocked height
-- sensor the drone would believe it stands still while the wind carries it away.
local function flow_usable()
  return rangefinder:status_orient(DOWN) == RNG_GOOD and optical_flow:enabled() and optical_flow:healthy()
    and not height_reading_blocked()
end

local function source_guard()
  if gps_usable() then
    gps_good, gps_bad = gps_good + 1, 0
  else
    gps_bad, gps_good = gps_bad + 1, 0
  end
  local source = ahrs:get_posvelyaw_source_set()
  if source == SRC_GPS and gps_bad >= GPS_BAD_TICKS and flow_usable() then
    ahrs:set_posvelyaw_source_set(SRC_FLOW)
    gcs:send_text(2, "Guard: no GPS, optical flow in use")
  elseif source == SRC_FLOW and gps_good >= GPS_GOOD_TICKS then
    ahrs:set_posvelyaw_source_set(SRC_GPS)
    gcs:send_text(5, "Guard: GPS in use")
  end
end

-- A landing without a position estimate keeps drifting even after the estimate returns: ArduCopter stops
-- using the position for the rest of that landing, also when only its own check failed and GPS is fine.
-- Brake is accepted only with a good estimate, so "Brake, then Land" restarts it at the right moment.
local function no_position()
  return vehicle:has_ekf_failsafed() or ahrs:get_location() == nil
end

local function landing_restart()
  if not arming:is_armed() then
    land_without_position = false
    return
  end
  local mode = vehicle:get_mode()
  if mode == MODE_LAND and no_position() then
    land_without_position = true
  end
  if not land_without_position or ticks % 10 ~= 0 then return end
  if mode == MODE_LAND and not no_position() then
    if vehicle:set_mode(MODE_BRAKE) and vehicle:set_mode(MODE_LAND) then
      land_without_position = false
      gcs:send_text(2, "Guard: landing restarted with a position")
    end
  elseif mode == MODE_BRAKE then
    if vehicle:set_mode(MODE_LAND) then     -- never leave it hovering in Brake
      land_without_position = false
    end
  elseif mode ~= MODE_LAND then
    land_without_position = false           -- somebody chose another mode
  end
end

local function cradle_guard()
  if ticks % 10 ~= 0 or not arming:is_armed() or not landing() then return end
  local silent = millis() - gcs:last_seen()
  if silent:toint() > PHONE_SILENT_MS then
    mount:set_angle_target(0, 0, 0, 0, false)
  end
end

local function read_stop_state()
  if not stop_fitted then return NOT_FITTED end
  local beat, land, motors_off = rc:get_pwm(CH_BEAT), rc:get_pwm(CH_LAND), rc:get_pwm(CH_MOTORS)
  if not beat or not land or not motors_off then return NOT_HEARD end
  local high = beat > 1500
  if beat_high ~= nil and high ~= beat_high then beat_tick = ticks end
  beat_high = high
  if not beat_tick or ticks - beat_tick > BEAT_TICKS then return NOT_HEARD end
  if motors_off > PWM_ON then return MOTORS_OFF end
  if land > PWM_ON then return LAND_NOW end
  if land < PWM_OFF and motors_off < PWM_OFF then return READY end
  return NOT_SET_UP
end

local function stop_switch()
  local state = read_stop_state()
  if state ~= stop_state then
    stop_state = state
    gcs:send_named_float('DSTOP', state)    -- at once, and once a second below
    if state == LAND_NOW or state == MOTORS_OFF then gcs:send_text(2, WHY_NOT[state]) end
  end
  if stop_auth then
    if WHY_NOT[state] then
      arming:set_aux_auth_failed(stop_auth, WHY_NOT[state])
    else
      arming:set_aux_auth_passed(stop_auth)
    end
  end
  -- ArduCopter changes to Land once, when the switch moves. A fence, a failsafe or the app could change it again.
  if state == LAND_NOW and arming:is_armed() and vehicle:get_mode() ~= MODE_LAND then
    vehicle:set_mode(MODE_LAND)
  end
end

local function planner_wanted()
  if not arming:is_armed() then return 1 end                 -- as in the settings file, for the app's comparison
  local here, home = ahrs:get_location(), ahrs:get_home()
  if vehicle:get_mode() ~= MODE_RTL or not here or not home then return 0 end
  local margin = param:get('OA_MARGIN_MAX') or 2
  local edge = (param:get('FENCE_RADIUS') or 0) - (param:get('FENCE_MARGIN') or 0) - margin
  local way = here:get_distance(home)
  return way > margin + PLANNER_ROOM_M and way < edge and 1 or 0
end

local function planner_guard()
  if not planner_fitted then return end
  local want = planner_wanted()
  if want ~= planner_on and param:set('OA_TYPE', want) then planner_on = want end
end

local function read_hover_throttle()
  if ticks % 10 ~= 0 then return end
  hover_throttle = param:get('MOT_THST_HOVER') or hover_throttle
end

-- Each job runs on its own, so an error in one does not stop the others.
local JOBS = { stop_switch, planner_guard, read_hover_throttle, source_guard, landing_restart, ground_guard, cradle_guard }
local ERROR_TEXT_TICKS = 50        -- at most one error text in 5 s
local ERROR_SILENT_TICKS = 100     -- no DGUARD value for 10 s after an error
local last_text, last_error = -ERROR_TEXT_TICKS, -ERROR_SILENT_TICKS

local function update()
  ticks = ticks + 1
  for i = 1, #JOBS do
    local ok, err = pcall(JOBS[i])
    if not ok then
      last_error = ticks
      if ticks - last_text >= ERROR_TEXT_TICKS then
        last_text = ticks
        gcs:send_text(2, "Guard error: " .. tostring(err))
      end
    end
  end
  -- The app will not arm unless it hears this value once a second, so a guard with errors keeps the drone down.
  if ticks % 10 == 0 and ticks - last_error > ERROR_SILENT_TICKS then
    gcs:send_named_float('DGUARD', VERSION)
    gcs:send_named_float('DSTOP', stop_state)
  end
  return update, PERIOD_MS
end

gcs:send_text(5, "Guard: version " .. VERSION .. " running")
return update, 1000
