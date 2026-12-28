# Review of the core contract and design

> This is the review of version 1 and 2. What was found and changed while version 3 (obstacles, return, plans) was built is in
> `SPEC-v3.md`, section 2; the state of today with all limits is in `README.md`.

Written before coding, from the header (ABI 1) and DESIGN.md as delivered. The last section was added after the tests.
Numbers come from small calculations, or from ArduCopter SITL step responses recorded for this review with the project's own rig
(copied elsewhere, not edited).

**A** = safety or the feature does not work, **B** = clearly wrong or fragile, **C** = needs a definition.

## Estimator

| # | | Finding | Evidence | Change |
|---|---|---|---|---|
| 1 | A | **"Camera yaw NaN = use vehicle yaw" is wrong when the vehicle banks.** The cradle tilts in the airframe, so a bank swings the optical axis sideways. | Bank 25° (Dragon-S mean lean in 8 m/s wind, SITL) and 20° look-down: 10° off. At 40° look-down: 23° | Axis azimuth is computed from vehicle roll, pitch, yaw and measured elevation |
| 2 | A | **Range from apparent size makes the drone close in when the person sits, crouches or raises both arms.** Posing for photos is the main use. | Sitting (1.75 → 1.25 m) reads as 40 % farther, so the drone closes 29 % of the distance | Head and feet edges are separate measurements. An edge that contradicts the other one and the motion is dropped. If the head edge stays off, the height scale is re-learned, not the range |
| 3 | A | **A systematic size error is treated as white noise.** The filter averages it away and reports far too small a sigma. | 5–8 % height or box error never averages out | 7th state: log height scale with prior `subject_height_sigma`. Parallax (orbit, dronie) then calibrates it |
| 4 | A | **With one candidate in the gate, that candidate always wins**, even if appearance says it is somebody else. When a passer-by hides the subject, the lock moves to the passer-by. | Classic identity switch | Other people get their own tracks. Someone seen *next to* the subject in the same frames can never be the subject. `appearance_min` is a veto |
| 5 | B | Re-acquisition accepts "the only detection", anywhere. | A stranger 40 m away qualifies | Must be within reach of the last position, seen in 3 frames, and not a known other person |
| 6 | B | "Exact for any look-down angle" is not true. The box centre is not the segment centre, a body has depth, and a banked camera sees a slanted person. | Centre bias 0.5–0.9° at 3.5–5 m. Range bias −5 % at −20°, −10 % at −40° | Head and feet are projected into the image with a 0.12 m body radius. This also removes the azimuth singularity below the vehicle |
| 7 | B | Truncated boxes: only the height was skipped, but the *centre* of a cut box is wrong too. If the feet are cut off, "bottom ray meets the ground" gives a range that is too long. | Error = half of what is missing | Only uncut edges are used. At lock: feet ray with the ground if the feet are visible, head ray otherwise, then box width |
| 8 | B | `subject_accel_sigma` does not say per step or per second, so behaviour would change with frame rate. | – | Defined as the 1-sigma velocity change in one second (continuous noise) |
| 9 | B | A frame older than the buffer used the oldest sample. Telemetry jitter is ignored. | 0.3 s of stale attitude at 1 rad/s = 17° | Frames that cannot be matched within 0.2 s are refused. Bearing noise grows with camera rate × 20 ms |
| 10 | B | An autopilot EKF reset (position or yaw jump) looks like a jumping subject. | ArduPilot does reset, e.g. yaw after take-off | Jumps that motion cannot explain are applied to the tracks as well |
| 11 | C | Course is undefined until the person has walked. | – | The vehicle keeps its azimuth until then |

## Planner

| # | | Finding | Evidence | Change |
|---|---|---|---|---|
| 12 | A | **Clipping barriers one after another does not satisfy them all.** | Subject east, fence north-east: result (0, 0), but the keep-out needs ≥ 1 m/s | Exact projection onto the allowed set. If the set is empty, priority is keep-out, then geofence |
| 13 | A | **"Slew limit last" contradicts "the command satisfies every barrier".** | Any subject that turns towards the drone | Barriers come after the slew limit. The step then exceeds `max_accel` only when the previous command already breaks a barrier. ArduPilot shapes the jump |
| 14 | A | **No terrain input.** Height is known only relative to the feet. On a hillside the ground under the drone can be higher than the station. | 20° slope, 12 m ahead of the hiker: ground is 4.4 m higher | `agl` input from the rangefinder both drones carry, `min_agl` barrier |
| 15 | B | `hold_position` = zero velocity contradicts the keep-out radius when the person walks towards the drone. | – | The keep-out also works while holding: the drone backs off. The maximum distance does not (a tripod is not dragged along) |
| 16 | B | Proportional law plus slew limit overshoots from far away, towards the person. | 20 m error at 12 m/s: 1.6 m | Speed follows a braking curve: `min(k·e, sqrt(2a·(e − a/2k²)))` |
| 17 | B | An orbit rate can be impossible. The station then laps the vehicle and the wrap reverses the direction. | v²/d must stay below the accel limit | Tangential speed is capped at `sqrt(0.6·a·d)`, and the station moves at the capped rate |
| 18 | B | At 180° azimuth error, noise flips the direction of travel. | – | The direction is kept until the error is below 150° |
| 19 | B | Shot rates kept running while clamped, lost or outrun. | – | Rate feed-forward is zero at a limit. The shot clock pauses when not tracking |
| 20 | B | The slew limit starts from the last *command*, which is stale after the pilot has flown by hand. | Step up to max speed on re-entry | Starts from the measured velocity |
| 21 | B | One `max_accel` for all axes. | Default ArduPilot climbs with 1.0 m/s² (`WP_ACC_Z`), 2.5 horizontally | `max_accel_z` |
| 22 | C | `u_r` is undefined above the person. | – | Falls back to "backwards from the camera" |

## Aiming

| # | | Finding | Evidence | Change |
|---|---|---|---|---|
| 23 | B | `yaw = β − atan(frame_x)` holds only at the horizon. | Wanted 0.35, got 0.30 at −30° and 0.22 at −50° | Closed-form solution for both axes |
| 24 | B | The image-error integrators wind up when the yaw rate saturates. The yaw one is not needed: a compass error shifts bearing and camera yaw equally and cancels. | – | Yaw integrator removed. The cradle trim compares target and *measured* elevation (phone IMU), so it also works without detections |
| 25 | B | Cradle limits were in world angles, but the stops are on the airframe. | Headwind nose-down 30° uses 30° of upward travel | Limits are relative to the airframe |
| 26 | C | `cam_gain` appears in no formula. | – | First-order smoothing of the cradle target |

## Contract definitions added to the header

- **`LOCAL_POSITION_NED` is relative to the EKF origin, not home** (checked in `GCS_Common.cpp`). The caller must subtract `HOME_POSITION`, or ceiling and geofence are off.
- ATTITUDE and LOCAL_POSITION_NED carry different times. Send one state per ATTITUDE, with the position moved to that time.
- "Corrected for image rotation" means sensor mounting only, never horizon levelling. Otherwise roll is counted twice.
- Return value of `dr_core_lock`, default shot (hold position) and threading (one serial queue) were undefined.
- Guarantees hold for the *estimated* subject and only if they are possible within the speed limit. A person sprinting at the drone can break the true keep-out radius.

## For the hardware and the lead (not solvable in this library)

1. **Tilt-only leaves the full bank in the picture.** SITL lean: Dragon-S 25° at 8 m/s, Dragon-L about 30° at 15 m/s. A levelled 16:9 crop keeps 65 % (20° bank) or 57 % (30°) of the frame width. Add a roll servo on Dragon-L, or film at 0.5x in wind.
2. ~~Cradle travel: at least +45° up and −90° down relative to the airframe.~~ Decided: −70° to +50°, because Dragon-L leans up to 50° in wind. For a shot from straight above the drone stands off as far as the camera can look down (Dragon-L 10.6 m instead of 9 m in calm air).
3. With bank φ, no tilt-only cradle can look further down than 90° − φ.
4. The legal ceiling is above the *ground under the drone*. `max_alt_above_home` is stricter uphill (the drone stops climbing) and not enough downhill.
5. ~~The core has no obstacle sensing.~~ Solved in version 3 (ring, scanner, depth sensor, obstacle memory).
