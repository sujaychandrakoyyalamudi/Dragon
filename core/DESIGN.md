# Dragon autonomy core — first design

> Version 1, kept because `REVIEW.md` refers to it. How the core works today: `README.md`; obstacles, return, plans and wind:
> `SPEC-v3.md`. Sections 1 and 2 still hold. In section 3 the filter now has a 7th state (body height), measures head and feet
> separately and tracks other people too. In section 4 the limits are applied together instead of one after another, speeds
> follow braking curves, a shot goes on while the person is SEARCHING, and the yaw integrator is gone.

The core turns "where is the person in the camera image" into "how should the
drone move and where should the camera point". It is the same compiled code on
the iPhone and in the simulator. Public contract: `include/dragon_core.h`.

```
 phone camera ─► person detector ─► dr_core_frame() ─┐
 phone IMU ───────────────────────► dr_core_set_camera() ─┤   dr_core_step() @20 Hz
 autopilot telemetry ─────────────► dr_core_set_vehicle() ─┘        │
                                                                    ▼
                                    velocity + yaw-rate setpoint ─► autopilot (GUIDED)
                                    camera elevation ─────────────► tilt cradle
```

## 1. Time alignment

Detections arrive 50–150 ms after the frame was captured. The core keeps 2 s
ring buffers of vehicle states and camera attitudes and interpolates both to
the frame's capture time (linear; yaw unwrapped). A frame newer than the newest
sample is extrapolated by at most 0.2 s using velocity; older than the buffer
uses the oldest sample.

## 2. Geometry

Camera axes: `x` right, `y` down, `z` along the optical axis. With optical-axis
azimuth ψ, elevation ε (up positive) and roll ρ (clockwise seen from behind),
in NED:

```
f  = [cos ε cos ψ,  cos ε sin ψ, −sin ε]      forward
r0 = [−sin ψ, cos ψ, 0]                       right at zero roll
d0 = f × r0                                   down at zero roll
r  =  r0 cos ρ + d0 sin ρ ,   d = −r0 sin ρ + d0 cos ρ
ray(xn, yn) = normalise(xn·r + yn·d + f)
```

The camera position is the vehicle position (the lever arm to the lens is
< 0.15 m and ignored).

## 3. Subject tracker (extended Kalman filter)

State: feet position `p` and velocity `v` in NED (6 states). The person is a
vertical segment of height `H` from the feet up; its centre is `c = p − [0,0,H/2]`
(z is down).

**Process model.** Constant velocity with white acceleration noise
`subject_accel_sigma` horizontally and 0.3 m/s² vertically. Vertical velocity
decays with a 2 s time constant (people follow the ground). While no detection
is associated, horizontal velocity also decays with a 2 s time constant so a
lost subject is not extrapolated forever.

**Measurements per associated detection** (Δ = c − camera):

| | measured from the box | predicted |
|---|---|---|
| azimuth | of the ray through the box centre | `atan2(Δy, Δx)` |
| elevation | of that ray | `atan2(−Δz, hypot(Δx, Δy))` |
| apparent height α | angle between rays through top-centre and bottom-centre | angle between (head − camera) and (feet − camera) |
| range (optional) | `range_m` from LiDAR/depth | `|Δ|` |

The apparent-height model is exact for any look-down angle, so one filter fuses
"size" ranging (good near the horizon) with "ground-plane" ranging (good when
looking down; the slowly varying height estimate plays the role of the ground
plane). Noise: bearing `bearing_sigma` (azimuth divided by `max(cos el, 0.2)`),
apparent height `size_sigma_rel·α·(1 + (el/45°)²)`. The height measurement is
skipped when the box is truncated at the top or bottom of the frame or
`|el| > 60°`. Updates use the Joseph form; the covariance is re-symmetrised.

**Initialisation at lock.** Range from the exact apparent-height model along
the centre ray (1-D solve), or `range_m` if given. If the box is truncated
vertically, intersect the bottom-centre ray with the home-altitude plane when
it points more than 5° down, else assume 5 m. Initial 1-σ: 25 % of range along
the ray, 5 % of range + 0.2 m across it, 2 m/s velocity.

**Association.** For every detection in the frame compute the Mahalanobis
distance `m` of (azimuth, elevation, apparent height). Candidates with
`m > gate_sigma` are rejected. Cost `m² − 2 ln(confidence) − 4 ln(appearance)`
(appearance clamped to ≥ 0.05, term dropped when NaN); lowest cost wins.

**Status.** `time_since_seen` ≤ 0.5 s TRACKING; ≤ `coast_time` COASTING;
≤ `lost_time` SEARCHING; beyond that LOST, which only `dr_core_lock` clears. In
SEARCHING the gate is replaced by: accept a detection with appearance ≥ 0.6,
or the only detection with confidence ≥ 0.6 when appearance is unknown, and
re-initialise position from it.

**Course.** Direction of travel = heading of the filtered velocity, updated
only above `course_min_speed`, slew-limited to 60°/s.

## 4. Shot planner

A shot is a station `(d, h, ψ)` around the subject plus rates (see header).
At `dr_core_set_shot` NaN fields take the current geometry. Rates integrate
until `duration` elapses. The station is clamped to the limits.

Let `(d_a, h_a, ψ_a)` be the vehicle's current cylindrical coordinates about
the subject, `u_r` the horizontal unit vector from subject to vehicle and
`u_t` the tangential unit vector (direction of increasing azimuth).

```
v_r = pos_gain·(d − d_a) + distance_rate
v_t = pos_gain·d_a·wrap(ψ − ψ_a) + d_a·azimuth_rate      (zero for DR_AZ_FREE)
v_xy = vel_feedforward·v_subject_xy + v_r·u_r + v_t·u_t
v_up = vel_feedforward·v_subject_up + pos_gain·(h − h_a) + height_rate
```

Controlling in cylindrical coordinates means azimuth changes follow an arc
around the person instead of cutting through the keep-out zone.

**Safety barriers** (applied after the law above, each sets a flag). Relative
to the subject, with `k = pos_gain`:

- inward radial speed ≤ `k·(d_a − min_distance)` — never enter the keep-out cylinder;
- outward radial speed ≤ `k·(max_distance − d_a)`;
- descent ≤ `k·(h_a − min_height)`, climb ≤ `k·(max_height − h_a)`;
- climb ≤ `k·(max_alt_above_home − altitude)`;
- speed away from home ≤ `k·(max_radius_from_home − r_home)`.

Then horizontal and vertical speed clamps, then a slew limit of
`max_accel·dt` on the change of commanded velocity.

`hold_position`, IDLE, SEARCHING and LOST command zero velocity (reached
through the same slew limit). The command is `valid = 0` when the vehicle is
not armed, not in guided mode, or its state is older than 0.5 s; the autopilot's
own setpoint timeout then stops the vehicle.

**Aiming.** Geometric aim plus a slow image-based trim:

```
β        = bearing vehicle → subject centre,   el_c = elevation to subject centre
yaw_des  = β − atan(frame_x) + I_yaw
yaw_rate = yaw_gain·wrap(yaw_des − yaw_cam) + β̇_ff          (clamped)
cam_elev = el_c + atan(frame_y) + I_el                        (clamped to cradle range)
```

`β̇_ff` is the bearing rate implied by the commanded vehicle velocity and the
subject velocity. `I_yaw`, `I_el` integrate the measured image error of fresh
detections (< 0.2 s old) with gain 0.3/s, clamped to ±0.3 rad; they absorb
compass error and cradle offset. In SEARCHING the yaw sweeps ±30° at 20°/s
about the last known bearing.

## 5. Guarantees to test

- Determinism: identical inputs give bit-identical outputs.
- No NaN/inf ever leaves the core; non-finite inputs are ignored.
- Barrier property: for any input sequence the commanded velocity satisfies
  every inequality in §4.
- `dr_core_step` costs < 50 µs on a desktop CPU (since v3: 0.2 ms with a full obstacle memory and a search for a way).
