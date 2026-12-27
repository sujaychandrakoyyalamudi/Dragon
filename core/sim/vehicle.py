"""Fast vehicle model for closed-loop tests: a tilting point mass behind ArduCopter's GUIDED velocity controller.

It has the same surface as the SITL rig (sim/harness.py: dt, state, step(), send_velocity_yaw(),
set_wind(), add_gust()), so scenarios.fly() can be given either one.

The controller part copies the structure ArduCopter uses (jerk and acceleration limited velocity
target, integrated position target, position P, velocity PI, lean limit).  Its lags were set to match
step responses recorded in ArduCopter SITL with the project's vehicle files; `python vehicle.py`
prints the comparison.
"""
from __future__ import annotations

import math
import random
from collections import deque
from dataclasses import dataclass, field, replace

G, RHO = 9.80665, 1.225
DEAD_TIME = 0.08        # s from a setpoint to the first reaction
DRAG_FACTOR = 1.1       # SITL leans this much more than the drag figures say (S 1.05, L 1.1)


@dataclass(frozen=True)
class Airframe:
    """All that the simulation assumes about a vehicle: mass with the scanner and places of its parts (hardware/cad), drag
    (sim/vehicles/*.yaml), limits of the flight controller and its take-off (ardupilot/params/*.parm).  What the core assumes is
    in dr_vehicle_config(), core/src/dragon_core.cpp."""
    name: str
    mass: float
    cda: float              # body drag area [m2]
    mdrag: float            # momentum drag coefficient
    disc: float             # total rotor disc area [m2]
    max_speed: float        # WP_SPD
    lean_max: float         # ATC_ANGLE_MAX
    accel: float            # WP_ACC
    accel_z: float          # WP_ACC_Z
    low: float              # m, from the vehicle's centre down to its feet
    scanner: float          # m, from its centre up to the scanner's beam
    lens: tuple             # m, where the main camera sits when it looks level: ahead, to the right, down
    ring: float             # m, distance of the ring's sensors from it
    takeoff: tuple          # height, speed and braking
    jerk: float = 15.0      # PSC_NE_JERK
    jerk_z: float = 5.0


DRAGON_S = Airframe("Dragon-S", 0.841, 0.0242, 0.55, 4 * math.pi / 4 * 0.0899 ** 2, 4.0, math.radians(35), 3.5, 1.0, 0.127, 0.094,
                    (0.014, 0.041, 0.088), 0.12, (2.5, 2.0, 1.0))
DRAGON_L = Airframe("Dragon-L", 1.393, 0.0205, 0.25, 4 * math.pi / 4 * 0.1778 ** 2, 12.0, math.radians(55), 4.0, 1.5, 0.131, 0.091,
                    (0.123, 0.041, 0.084), 0.16, (5.0, 3.0, 1.5))


@dataclass
class State:
    """What the autopilot believes, and (t_ prefix) the truth.  Names as in sim/harness.py.  SI units, radians, NED."""
    t: float = 0.0
    n: float = 0.0
    e: float = 0.0
    d: float = 0.0
    vn: float = 0.0
    ve: float = 0.0
    vd: float = 0.0
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    t_n: float = 0.0
    t_e: float = 0.0
    t_d: float = 0.0
    t_vn: float = 0.0
    t_ve: float = 0.0
    t_vd: float = 0.0
    t_roll: float = 0.0
    t_pitch: float = 0.0
    t_yaw: float = 0.0
    wind: tuple = (0.0, 0.0, 0.0)
    armed: bool = True


def _sqrt_controller(error: float, p: float, limit: float) -> float:
    linear = limit / (p * p)
    e = abs(error)
    return math.copysign(p * e if e <= linear else math.sqrt(2 * limit * (e - linear / 2)), error)


@dataclass
class Wind:
    """Mean wind, Dryden-like turbulence (first-order, 93 m length scale: MIL-F-8785C at 15 m) and 1-cosine gusts."""
    rng: random.Random
    speed: float = 0.0
    from_deg: float = 270.0
    turbulence: float = 0.0
    gusts: list = field(default_factory=list)       # (start, duration, peak, from_deg or None)
    _x: list = field(default_factory=lambda: [0.0, 0.0, 0.0])

    def at(self, t: float, dt: float) -> tuple[float, float, float]:
        sigma = self.turbulence * self.speed
        for i, (scale, ratio) in enumerate(((93.0, 1.0), (93.0, 1.0), (15.0, 0.55))):
            a = math.exp(-dt * max(self.speed, 0.5) / scale)
            self._x[i] = a * self._x[i] + math.sqrt(1 - a * a) * ratio * self.rng.gauss(0, 1)
        along, across = self.speed + sigma * self._x[0], sigma * self._x[1]
        a = math.radians(self.from_deg)
        n, e = -math.cos(a) * along + math.sin(a) * across, -math.sin(a) * along - math.cos(a) * across
        for start, length, peak, direction in self.gusts:
            x = (t - start) / length
            if 0 < x < 1:
                s, b = 0.5 * peak * (1 - math.cos(2 * math.pi * x)), a if direction is None else math.radians(direction)
                n, e = n - math.cos(b) * s, e - math.sin(b) * s
        return n, e, sigma * self._x[2]


class PointMass:
    def __init__(self, frame: Airframe, *, position=(0.0, 0.0, -5.0), yaw=0.0, seed=1, dt=0.01, errors=True):
        self.frame, self.dt = frame, dt
        rng = self.rng = random.Random(seed)
        self.wind_model = Wind(random.Random(seed + 1000))
        self.state = State(n=position[0], e=position[1], d=position[2], yaw=yaw, t_n=position[0], t_e=position[1], t_d=position[2],
                           t_yaw=yaw)
        self._p, self._v = list(position), [0.0, 0.0, 0.0]
        self._pr, self._vr, self._ar = list(position), [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]     # shaped targets
        self._i, self._a = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]     # velocity integrator, thrust acceleration
        self._limited = (0.0, 0.0)      # demanded acceleration while it is more than the lean limit gives
        self._yaw, self._rate, self._yaw_ref, self._rate_ref, self._rate_lag = yaw, 0.0, yaw, 0.0, 0.0
        self._sp, self._sp_t = (0.0, 0.0, 0.0, 0.0), -9.0
        self._waiting = deque()     # setpoints on their way: (time they act, setpoint)
        # Errors of the autopilot's own estimate: slow GPS drift, compass error, noise.
        self._yaw_error = rng.gauss(0, math.radians(3)) if errors else 0.0
        # The drift is an assumption, not a measurement: it wanders at 0.038 m/s per axis (1 sigma) that changes within 20 s.  That is 1.5 m
        # per axis after a minute, the usual wandering of a GPS position.
        self._drift, self._drift_v = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
        self.creep = (0.0, 0.0)     # m/s, true motion of a vehicle that believes to stand still, on top of that
        self._noise = 1.0 if errors else 0.0

    # -------------------------------------------------------------- the interface shared with the SITL harness
    def send_velocity_yaw(self, vn, ve, vd, yaw=None, yaw_rate=None) -> None:
        self._waiting.append((self.state.t + DEAD_TIME, (vn, ve, vd, yaw_rate or 0.0)))

    def set_wind(self, speed, direction_from_deg=None, turbulence=None) -> None:
        w = self.wind_model
        w.speed = speed
        w.from_deg = w.from_deg if direction_from_deg is None else direction_from_deg
        w.turbulence = w.turbulence if turbulence is None else turbulence

    def add_gust(self, peak, duration, delay=0.0, direction_from_deg=None) -> None:
        self.wind_model.gusts.append((self.state.t + delay, duration, peak, direction_from_deg))

    def step(self) -> State:
        f, dt, s, rng = self.frame, self.dt, self.state, self.rng
        t = s.t + dt
        while self._waiting and self._waiting[0][0] <= t:
            self._sp_t, self._sp = self._waiting.popleft()
        sp = self._sp if t - self._sp_t < 1.0 else (0.0, 0.0, 0.0, 0.0)      # GUID_TIMEOUT
        p, v, pr, vr, ar = self._p, self._v, self._pr, self._vr, self._ar

        # Shaping of the velocity target: horizontal as a vector, vertical on its own.
        speed = math.hypot(sp[0], sp[1])
        k = min(1.0, f.max_speed / speed) if speed > 0 else 1.0
        en, ee = k * sp[0] - vr[0], k * sp[1] - vr[1]
        e = math.hypot(en, ee)
        a = min(_sqrt_controller(e, f.jerk / f.accel, f.jerk), f.accel) / e if e > 1e-9 else 0.0
        dn, de = a * en - ar[0], a * ee - ar[1]
        j = min(1.0, f.jerk * dt / max(math.hypot(dn, de), 1e-9))
        ar[0] += j * dn
        ar[1] += j * de
        az = max(-f.accel_z, min(f.accel_z, _sqrt_controller(sp[2] - vr[2], f.jerk_z / f.accel_z, f.jerk_z)))
        ar[2] += max(-f.jerk_z * dt, min(f.jerk_z * dt, az - ar[2]))

        # Position P and velocity PI around the targets, on the autopilot's own estimate.
        # At the lean limit the targets and the integrator do not move further into the direction that is out of reach.
        want = [0.0] * 3
        ep = [pr[i] - p[i] - self._drift[i] for i in range(3)]
        ln, le = self._limited
        far = math.hypot(ep[0], ep[1])
        if far > (reach := f.max_speed ** 2 / (2 * f.accel) + 0.5 * f.accel):   # AC_P_2D: largest position error
            for i in (0, 1):
                pr[i] -= ep[i] * (1 - reach / far)
                ep[i] *= reach / far
        ev = [vr[i] + (_sqrt_controller(ep[i], 1.0, f.accel) if i < 2 else ep[i]) - v[i] for i in range(3)]
        if not (vr[0] * ln + vr[1] * le > 0 and ep[0] * ln + ep[1] * le > 0):
            pr[0] += vr[0] * dt
            pr[1] += vr[1] * dt
        if not (ar[0] * ln + ar[1] * le > 0 and ev[0] * ln + ev[1] * le > 0 and vr[0] * ln + vr[1] * le >= 0):
            vr[0] += ar[0] * dt
            vr[1] += ar[1] * dt
        vr[2] += ar[2] * dt
        pr[2] += vr[2] * dt
        winding = ev[0] * ln + ev[1] * le > 0
        for i in range(3):
            if i == 2 or not winding:
                self._i[i] = max(-9.0, min(9.0, self._i[i] + ev[i] * dt))
            want[i] = ar[i] + (2.0 * ev[i] + self._i[i] if i < 2 else 5.0 * ev[i] + 2 * self._i[i])
        lean, most = math.hypot(want[0], want[1]), G * math.tan(f.lean_max)
        self._limited = (want[0], want[1]) if lean > most else (0.0, 0.0)
        if lean > most:
            want[0] *= most / lean
            want[1] *= most / lean
        for i, tau in enumerate((0.11, 0.11, 0.08)):
            self._a[i] += (want[i] - self._a[i]) * dt / tau

        # Drag in the moving air.
        wind = self.wind_model.at(t, dt)
        rn, re, rd = v[0] - wind[0], v[1] - wind[1], v[2] - wind[2]
        thrust = f.mass * math.hypot(G, self._a[0], self._a[1])
        momentum = f.mdrag * math.sqrt(RHO * f.disc * thrust)
        body = 0.5 * RHO * f.cda * math.sqrt(rn * rn + re * re + rd * rd)
        for i, r in enumerate((rn, re, rd)):
            v[i] += (self._a[i] - DRAG_FACTOR * (body + momentum) * r / f.mass) * dt
            p[i] += v[i] * dt

        # Heading: integrated target, angle P, rate lag.
        self._rate_ref += max(-5.5 * dt, min(5.5 * dt, sp[3] - self._rate_ref))
        self._yaw_ref += self._rate_ref * dt
        self._rate_lag += (self._rate_ref + 4.5 * (self._yaw_ref - self._yaw) - self._rate_lag) * dt / 0.07
        self._rate += (self._rate_lag - self._rate) * dt / 0.07
        self._yaw += self._rate * dt

        c, q, up = math.cos(self._yaw), math.sin(self._yaw), G - self._a[2]
        forward, right = self._a[0] * c + self._a[1] * q, -self._a[0] * q + self._a[1] * c
        pitch = math.atan2(-forward, up) + self._noise * rng.gauss(0, 0.003)
        roll = math.atan2(right * math.cos(pitch), up) + self._noise * rng.gauss(0, 0.003)
        for i in range(3):
            # 1.5 m (1 sigma) in a minute horizontally, 0.5 m for the barometric altitude
            self._drift_v[i] += self._noise * (rng.gauss(0, 0.012 if i < 2 else 0.004) * math.sqrt(dt) - self._drift_v[i] * dt / 20)
            self._drift[i] += (self._drift_v[i] - (self.creep[i] if i < 2 else 0.0)) * dt
        w = self._noise * 0.02
        self.state = State(
            t, p[0] + self._drift[0] + rng.gauss(0, w), p[1] + self._drift[1] + rng.gauss(0, w), p[2] + self._drift[2] + rng.gauss(0, w),
            v[0] + rng.gauss(0, w), v[1] + rng.gauss(0, w), v[2] + rng.gauss(0, w), roll, pitch, self._yaw + self._yaw_error,
            p[0], p[1], p[2], v[0], v[1], v[2], roll, pitch, self._yaw, wind)
        return self.state


def _compare() -> None:
    """Prints the model next to numbers recorded in ArduCopter SITL (4.8-dev, sim/vehicles)."""
    sitl = {"Dragon-S": ([0.02, 0.15, 0.52, 1.08, 1.66, 2.16, 2.59, 2.81, 2.93], [0.021, 0.086, 0.326, 0.705, 1.527],
                         [0.05, 0.20, 0.40, 0.63, 0.86, 1.09, 1.42, 1.62], (8, 0.27, 25.2, 36), (3.8, 4.42, 4.24, 2.72, 2.53, 2.87, 2.65)),
            "Dragon-L": ([0.01, 0.11, 0.47, 1.07, 1.73, 2.30, 2.82, 2.97, 2.96], [0.011, 0.061, 0.293, 0.681, 1.504],
                         [0.03, 0.15, 0.35, 0.58, 0.82, 1.06, 1.38, 1.60], (14, 0.33, 27.8, 41.7), (5.0, 6.49, 6.45, 3.73, 3.80, 4.40, 3.85))}

    def run(frame, cmd, times, read):
        m = PointMass(frame, errors=False)
        out = []
        for i in range(int(times[-1] / m.dt) + 1):
            if any(abs(m.state.t - x) < m.dt / 2 for x in times):
                out.append(round(read(m.state), 3))
            m.send_velocity_yaw(*cmd[:3], yaw_rate=cmd[3])
            m.step()
        return out

    def way(frame, wind, before, after):        # metres still flown forward after the command changes
        m = PointMass(frame, errors=False, seed=3)
        m.set_wind(wind, 0, 0.18 if wind else 0)
        for command, steps in ((0, 800), (before, 600), (after, 500)):
            start, most = m.state.t_n, 0.0
            for _ in range(steps):
                m.send_velocity_yaw(command, 0, 0, yaw_rate=0)
                most = max(most, m.step().t_n - start)
        return round(most, 2)

    for frame in (DRAGON_S, DRAGON_L):
        vn, yaw, up, (wind, rms, tilt, tilt_max), (v, *brake) = sitl[frame.name]
        # The recordings were made with the preliminary vehicle data: other mass, drag and lean limit.
        mass, cda, mdrag, speed = (0.56, 0.022, 0.40, 8.0) if frame is DRAGON_S else (1.35, 0.030, 0.10, 15.0)
        stock = replace(frame, mass=mass, cda=cda, mdrag=mdrag, max_speed=speed, lean_max=math.radians(45), accel=2.5, accel_z=1.0, jerk=5.0)
        recorded = replace(stock, accel=5.0, jerk=15.0)
        print(f"{frame.name}, ArduCopter default limits\n  0 -> 3 m/s   SITL {vn}\n             model {run(stock, (3, 0, 0, 0), (.2, .4, .6, .8, 1, 1.2, 1.5, 2, 2.5), lambda s: s.t_vn)}")
        print(f"  0.8 rad/s    SITL {yaw}\n             model {run(stock, (0, 0, 0, .8), (.2, .3, .5, 1, 2), lambda s: s.t_yaw)}")
        print(f"  climb 1.5    SITL {up}\n             model {run(stock, (0, 0, -1.5, 0), (.2, .4, .6, .8, 1, 1.2, 1.5, 2), lambda s: -s.t_vd)}")
        m = PointMass(stock, errors=False, seed=3)
        m.set_wind(wind, 0, 0.18)
        err, tilts = [], []
        for i in range(12000):
            m.send_velocity_yaw(0, 0, 0, yaw_rate=0)
            s = m.step()
            if i > 3000:
                err.append(s.t_n ** 2 + s.t_e ** 2)
                tilts.append(math.degrees(math.acos(math.cos(s.t_roll) * math.cos(s.t_pitch))))
        print(f"  {wind} m/s turbulent hold: SITL rms {rms} m, lean {tilt}/{tilt_max} deg; "
              f"model rms {math.sqrt(sum(err) / len(err)):.2f} m, lean {sum(tilts) / len(tilts):.1f}/{max(tilts):.1f} deg")
        print(f"  way to stop / to turn back from {v} m/s:\n    default limits           SITL {brake[0]} / {brake[1]} m, model {way(stock, 0, v, 0)} / {way(stock, 0, v, -v)} m\n"
              f"    WP_ACC 5, jerk 15        SITL {brake[2]} / {brake[3]} m, model {way(recorded, 0, v, 0)} / {way(recorded, 0, v, -v)} m\n"
              f"    the same in {wind} m/s wind  SITL {brake[4]} / {brake[5]} m, model {way(recorded, wind, v, 0)} / {way(recorded, wind, v, -v)} m")


if __name__ == "__main__":
    _compare()
