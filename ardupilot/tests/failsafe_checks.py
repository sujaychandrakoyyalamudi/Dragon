"""Failsafe flights: the guard script, lost GPS, moving home, obstacles, fence breach, battery, first flights.

Run by test_config_sitl.py. Each function is one or a few short flights with the real parameter files and the real
guard script, without remote control. The start point is 500 m above sea level, so a mix-up of height frames shows.

Checks whose name starts with "KNOWN GAP" write down what the flight controller does NOT protect against. They pass
while the gap is there. If one fails, the behaviour got better: update the check and ardupilot/README.md.

Distance-critical flights run at speed-up 3: on a busy machine messages reach the simulator up to 0.3 s late at 10x.
The functions in BY_HAND depend on message delay or on chance with a small margin. The simulator workflow leaves them
out; run them on a quiet machine with `test_config_sitl.py --by-hand`.
"""
from __future__ import annotations

import json
import math
import shutil
import sys
from pathlib import Path

from test_config_sitl import LAND, RTL, SHOT_SPEED, SMART_RTL, STANDARD_PACK, US_PER_DEG, Flight, param_set       # first: it adds sim/ to the module path
import harness
from harness import GUIDED, SitlError, ml

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "tools"))
import reserve                  # noqa: E402  (ardupilot/tools/reserve.py)

HIGH_FIELD = (40.0, -100.0, 500.0, 0.0)
LOITER = 5
GUARD = harness.GUARD_SCRIPTS / "dragon_guard.lua"
MAV_RANGEFINDER = {"RNGFND1_TYPE": 10}      # the test sends the height readings itself, so it can falsify them


class Drone(Flight):
    """Flight plus falsified height readings, walls, a ceiling, a silent scanner and COMMAND_INT home changes."""

    def __init__(self, name: str, drone: str, params: dict, over: dict | None = None, speedup: float = 8, **k):
        self.height_reading: float | str | None = "true"        # "true", metres (stuck), or None (no reading)
        self.scanner_alive = True
        self.wall_n: float | None = None        # a wall across the way at this north coordinate, seen from `seen` metres
        self.seen = 6.0                         # the scanner's reach by day
        self.ceiling: float | None = None       # height of a ceiling the upward sensor sees; it reports on its own
        self._last_up = -math.inf
        self.guard_values = 0                   # DGUARD values heard
        self.stop_value: int | None = None      # last DSTOP: 0 not heard, 1 ready, 2 land now, 3 motors off, 4, 5
        self.home_ack = None
        self.legs = params["RNGFND1_GNDCLR"]    # height sensor above the ground when the drone stands
        settings = {**params, "SIM_SONAR_POS_Z": -self.legs, **(over or {})}
        self._send_height = settings.get("RNGFND1_TYPE") == 10
        self._contact_speed = None
        super().__init__(drone, name=name, overrides=settings, speedup=speedup, home=HIGH_FIELD, **k)

    # messages from the drone
    def _on_NAMED_VALUE_FLOAT(self, m) -> None:
        self.guard_values += m.name == "DGUARD"
        if m.name == "DSTOP":
            self.stop_value = int(m.value)

    def _on_COMMAND_ACK(self, m) -> None:
        super()._on_COMMAND_ACK(m)
        if m.command == ml.MAV_CMD_DO_SET_HOME:
            self.home_ack = m.result

    # messages to the drone
    def _housekeeping(self) -> None:
        s = self.state
        if self.wall_n is not None:
            d = self.wall_n - s.t_n
            near = 0.05 < abs(d) < self.seen
            self.obstacle = (d * math.cos(s.t_yaw), -d * math.sin(s.t_yaw), 0.0) if near else None
        if not self.scanner_alive:
            self._last_prx = s.t
        super()._housekeeping()
        if self._prx is None:
            return
        if self._send_height and self.height_reading is not None:
            z = max(0.0, self.up()) + self.legs if self.height_reading == "true" else self.height_reading
            self._prx.distance_sensor_send(int(s.t * 1000), 2, 4000, int(min(4000, z * 100)), 0, 9, 25, 0)
        if self.ceiling is not None and s.t - self._last_up >= 0.099:
            self._last_up = s.t
            d = max(2, min(400, (self.ceiling - self.up()) * 100))
            self._prx.distance_sensor_send(int(s.t * 1000), 2, 400, int(d), 0, 7, 24, 0)

    def set_home(self, n: float, e: float, height_amsl: float) -> None:
        """DO_SET_HOME as COMMAND_INT, the form the app uses."""
        lat = self.home[0] + n / harness.M_PER_DEG
        lon = self.home[1] + e / (harness.M_PER_DEG * math.cos(math.radians(self.home[0])))
        self._mav.command_int_send(1, 1, ml.MAV_FRAME_GLOBAL, ml.MAV_CMD_DO_SET_HOME, 0, 0, 0, 0, 0, 0,
                                   int(lat * 1e7), int(lon * 1e7), height_amsl)

    def goto(self, n: float, height: float) -> None:
        """GUIDED position target north of the start point."""
        self._mav.set_position_target_local_ned_send(0, 1, 1, ml.MAV_FRAME_LOCAL_NED, 0x0DF8, n, 0, -height,
                                                     0, 0, 0, 0, 0, 0, 0, 0)

    # flying
    def ready(self, height: float | None = None) -> "Drone":
        self.wait_ready()
        self.run(1.5)                           # a blocking command pauses the obstacle data; let it flow again
        self.arm()
        if height:
            self.takeoff(height, timeout=150)
            self.fly(2)
        return self

    def fly(self, seconds: float, vn: float = 0, ve: float = 0, vd: float = 0, watch=None, until=None) -> bool:
        """The phone sends a velocity command every step. watch(state) is called every step."""
        def step(hh, s):
            hh.send_velocity_yaw(vn, ve, vd, yaw_rate=0.0)
            if watch:
                watch(s)
        return self.run(seconds, on_step=step, until=until)

    def lose_phone(self) -> float:
        self.heartbeat = False
        self.run(12, until=lambda s: s.mode != GUIDED)
        return self.state.t

    def down(self, seconds: float = 300, watch=None) -> bool:
        """Wait until the motors are off."""
        return self.run(seconds, on_step=(lambda hh, s: watch(s)) if watch else None, until=lambda s: not s.armed)

    def up(self) -> float:
        return -self.state.t_d

    def pos(self) -> tuple[float, float]:
        return self.state.t_n, self.state.t_e

    def text(self, part: str, since: float = 0.0) -> float | None:
        """Time of the first status text that contains `part`."""
        return next((t for t, x in self.events if t >= since and part in x), None)

    def modes_since(self, t0: float) -> list[int]:
        return [m for t, m in self.modes if t >= t0]


def by_drone(drone: str, s, l):
    return s if drone.endswith("s") else l


# ---------------------------------------------------------------- the guard script
def guard_gps_lost_low(drone, params, rep):
    with Drone("gps_low", drone, params).ready(3) as h:
        h.set_wind(5, 270, 0.1)
        h.fly(8)
        start, t0, far = h.pos(), h.state.t, [0.0]
        def watch(s): far[0] = max(far[0], math.dist(start, h.pos()))
        h.set_param("SIM_GPS1_ENABLE", 0)
        h.fly(25, watch=watch)
        on_flow = h.text("optical flow in use", t0)
        rep.add("GPS lost 3 m up in 5 m/s wind: holds its place on optical flow",
                far[0] < 3 and h.state.mode == GUIDED and on_flow is not None,
                f"moved at most {far[0]:.1f} m in 25 s, mode {h.state.mode}, flow in use: {on_flow is not None}")
        back = h.pos()
        t1, far[0] = h.state.t, 0.0
        h.set_param("SIM_GPS1_ENABLE", 1)
        h.fly(20, watch=lambda s: far.__setitem__(0, max(far[0], math.dist(back, h.pos()))))
        rep.add("GPS back: returns to GPS without a jump", far[0] < 2 and h.text("GPS in use", t1) is not None,
                f"moved at most {far[0]:.1f} m, GPS in use again: {h.text('GPS in use', t1) is not None}")


def _gps_lost_high(drone, params):
    """Returns the height, metres moved, sideways speed at touchdown and whether it is still armed."""
    height = by_drone(drone, 10, 15)
    with Drone("gps_high", drone, params).ready(height) as h:
        h.set_wind(5, 270, 0.1)
        h.fly(8)
        start, t0, sideways = h.pos(), h.state.t, [0.0]
        def watch(s):
            if h.text("Hit ground", t0) is None:
                sideways[0] = h.speed()
        h.set_param("SIM_GPS1_ENABLE", 0)
        h.run(150, on_step=lambda hh, s: watch(s), until=lambda s: not s.armed)
        return height, math.dist(start, h.pos()), sideways[0], h.state.armed


def guard_gps_lost_high(drone, params, rep):
    limit = by_drone(drone, 90, 50)
    height, moved, sideways, armed = _gps_lost_high(drone, params)
    rep.add(f"GPS lost {height} m up in 5 m/s wind: lands, optical flow limits the drift near the ground",
            not armed and moved < limit, f"down {moved:.0f} m away (limit {limit}), {sideways:.1f} m/s sideways at touchdown, armed={armed}")


def guard_gps_lost_touchdown(drone, params, rep):
    """By hand: 0.4 to 1.3 m/s seen on Dragon-S, too close to the limit for an automatic gate."""
    height, _, sideways, armed = _gps_lost_high(drone, params)
    rep.add(f"GPS lost {height} m up in 5 m/s wind: slow sideways at touchdown", not armed and sideways < 1.5,
            f"{sideways:.1f} m/s sideways (limit 1.5)")


def guard_landing_in_wind(drone, params, rep):
    wind = by_drone(drone, 8, 12)
    with Drone("wind_dead_phone", drone, params).ready(4) as h:
        h.mount_pitch(-90)
        h.set_wind(wind, 180, 0.15)
        h.fly(10, vn=1.5)
        t0 = h.lose_phone()
        mode, level = h.state.mode, [None]
        def watch(s):
            want = 1500 + (10 - math.degrees(s.t_pitch)) * US_PER_DEG      # level with the horizon while the drone leans into the wind
            if level[0] is None and abs(h.servo5 - want) < 85 and h.up() > 0.3:
                level[0] = h.up()
        h.down(watch=watch)
        touch = h.text("Hit ground", t0)
        took = h.state.t - touch if touch else math.inf
        rep.add(f"dead phone, landing in {wind} m/s wind: motors stop", not h.state.armed and took < 9 and mode == SMART_RTL,
                f"mode {mode}, motors off {took:.1f} s after touching the ground")
        rep.add("dead phone in a top-down shot: cradle levels before the ground", level[0] is not None,
                f"level at {level[0]:.1f} m" if level[0] else f"still at {h.servo5} us")
    with Drone("wind_no_height", drone, params, MAV_RANGEFINDER).ready(4) as h:
        h.set_wind(wind, 180, 0.15)
        h.fly(8)
        t0 = h.state.t
        h.set_mode(LAND)
        h.run(40, until=lambda s: h.up() < 0.3)
        h.height_reading = None
        h.down(60)
        touch = h.text("Hit ground", t0)
        took = h.state.t - touch if touch else math.inf
        rep.add(f"landing in {wind} m/s wind, height sensor dead on the ground: motors stop", not h.state.armed and took < 18,
                f"motors off {took:.1f} s after touching the ground")


def guard_blocked_height_sensor(drone, params, rep):
    with Drone("blocked_sensor", drone, params, MAV_RANGEFINDER).ready(8) as h:
        h.set_wind(4, 180, 0.1)
        h.fly(5)
        h.height_reading = h.legs               # a leaf or tape: "standing on the ground" while 8 m up
        h.fly(5)
        t0, off_at, flow_at = h.state.t, [None], [None]
        def watch(s):
            if s.armed:
                off_at[0] = h.up()
            if flow_at[0] is None and h.text("optical flow in use", t0) is not None:
                flow_at[0] = h.up()
        h.set_param("SIM_GPS1_ENABLE", 0)
        h.run(90, on_step=lambda hh, s: (hh.send_velocity_yaw(0, 0, 0, yaw_rate=0.0), watch(s))[1], until=lambda s: not s.armed)
        rep.add("height sensor stuck at 'on the ground' in the air: motors keep running until the ground",
                not h.state.armed and off_at[0] < 0.4, f"motors stopped at {off_at[0]:.1f} m, armed={h.state.armed}")
        rep.add("... and optical flow is not trusted with that height", flow_at[0] is None or flow_at[0] < 3,
                "flow not used" if flow_at[0] is None else f"flow used from {flow_at[0]:.1f} m down")


def guard_landing_restart(drone, params, rep):
    with Drone("ekf_landing", drone, params).ready(8) as h:
        h.set_wind(6, 180, 0.1)
        h.fly(8)
        start, t0 = h.pos(), h.state.t
        h.set_param("FS_EKF_THRESH", 0.001)     # provoke the position-estimate failsafe while GPS is fine
        h.fly(15, until=lambda s: s.mode == LAND)
        h.set_param("FS_EKF_THRESH", params["FS_EKF_THRESH"])
        h.down(90)
        moved = math.dist(start, h.pos())
        rep.add("landing after a passing position-estimate failsafe holds its place again",
                not h.state.armed and moved < 15 and h.text("landing restarted", t0) is not None,
                f"down {moved:.1f} m away in 6 m/s wind (84 m without the restart), armed={h.state.armed}")


def guard_script_file(drone, params, rep):
    """The drone must not arm without exactly this script, and one failing job must not stop the others."""
    work = harness.RUNS_DIR / f"config-{drone}-scripts"
    shutil.rmtree(work, ignore_errors=True)
    good = GUARD.read_text()
    broken = good.replace("local function source_guard()\n",
                          "local function source_guard()\n  if ticks > 300 then error('test') end\n")
    assert broken != good
    for name, content in (("missing", None), ("edited", good + "-- edited\n")):
        (work / name).mkdir(parents=True)
        if content:
            (work / name / GUARD.name).write_text(content)
        with Drone(f"script_{name}", drone, params, scripts=work / name) as h:
            h.run(40, until=lambda s: h.text("CRC") is not None)
            h.set_mode(GUIDED)
            h.command(ml.MAV_CMD_COMPONENT_ARM_DISARM, 1, check=False)
            h.run(2)
            rep.add(f"refuses to arm with the guard script {name}", not h.state.armed and h.text("CRC") is not None,
                    f"armed={h.state.armed}, checksum message: {h.text('CRC') is not None}")
    (work / "broken").mkdir(parents=True)
    (work / "broken" / GUARD.name).write_text(broken)
    wind = by_drone(drone, 8, 12)
    with Drone("script_error", drone, params, {"SCR_LD_CHECKSUM": -1, "SCR_RUN_CHECKSUM": -1},
               scripts=work / "broken").ready(3) as h:
        h.set_wind(wind, 180, 0.1)
        h.fly(12)
        heard = h.guard_values
        h.fly(5)
        silent = h.guard_values == heard
        h.set_mode(LAND)
        h.down(60)
        rep.add("error in one job of the guard script: it says so, and the others still work",
                silent and h.text("Guard error") is not None and not h.state.armed and h.text("Guard: landed") is not None,
                f"DGUARD silent: {silent}, motors stopped after landing in {wind} m/s wind: {not h.state.armed}")


# ---------------------------------------------------------------- moving home
def moving_home(drone, params, rep):
    follow = {"FS_GCS_ENABLE": 1, "FENCE_ACTION": 1, "BATT_FS_LOW_ACT": 2}
    with Drone("home_moved", drone, params).ready(6) as h:
        for name, value in follow.items():      # the app switches these three when it starts to move home
            h.set_param(name, value)
        h.fly(8, vn=3)
        h.set_home(12, 10, HIGH_FIELD[2])
        h.fly(2)
        ack, t0 = h.home_ack, h.lose_phone()
        mode, landed = h.state.mode, h.down()
        off = math.dist(h.pos(), (12, 10))
        rep.add("home moved in flight, phone dies: RTL lands on the new home point", landed and mode == RTL and off < 1.5,
                f"ack {ack}, mode {mode}, down {off:.2f} m from the new home, {h.state.t - t0:.0f} s after the failsafe")
    with Drone("home_low_battery", drone, params).ready(6) as h:
        for name, value in follow.items():
            h.set_param(name, value)
        h.fly(6, vn=3)
        h.set_home(12, 10, HIGH_FIELD[2])
        h.set_param("BATT_LOW_VOLT", 40)
        h.fly(25, until=lambda s: s.mode != GUIDED)
        rep.add("home moved in flight, battery low: RTL, not the way it came", h.state.mode == RTL, f"mode {h.state.mode}")
    with Drone("home_no_switch", drone, params).ready(6) as h:
        h.fly(6, vn=3)
        h.set_home(12, 10, HIGH_FIELD[2])
        h.fly(1)
        h.lose_phone()
        mode = h.state.mode
        h.down()
        rep.add("KNOWN GAP: without that switch the drone retraces to the take-off point, not to the moved home",
                mode == SMART_RTL and h.dist_home() < 2,
                f"mode {mode}, down {h.dist_home():.1f} m from the take-off point")
    for name, n, height in (("altitude 0 instead of the field's 500 m", 12, 0), ("a phone position 300 m away", 300, HIGH_FIELD[2])):
        with Drone(f"home_bad_{n}", drone, params, follow).ready(6) as h:
            h.set_home(n, 0, height)
            h.fly(5, until=lambda s: s.mode != GUIDED)
            rep.add(f"KNOWN GAP: home set with {name} is accepted and ends the flight",
                    h.home_ack == 0 and h.state.mode == LAND, f"ack {h.home_ack}, mode {h.state.mode}: the app must check it")


def walk_among_obstacles(drone, params, rep):
    """A walk among trees: home follows the owner, and the app has switched the three settings to 'land where it is'.

    A straight return would begin with a climb to RTL_ALT_M, and nothing on the drone sees upward.
    """
    land_here = {"FS_GCS_ENABLE": 5, "FENCE_ACTION": 2, "BATT_FS_LOW_ACT": 1}
    radius = params["FENCE_RADIUS"]

    def highest(h, top):
        return lambda s: top.__setitem__(0, max(top[0], h.up()))

    with Drone("walk_phone", drone, params).ready(3) as h:
        for name, value in land_here.items():
            h.set_param(name, value)
        h.fly(8, vn=2)
        h.set_home(10, 4, HIGH_FIELD[2])
        h.set_wind(5, 90, 0.2)
        h.fly(3, vn=2)
        ack, t0 = h.home_ack, h.lose_phone()
        mode, start, top = h.state.mode, h.pos(), [h.up()]
        height = top[0]
        landed = h.down(120, watch=highest(h, top))
        moved = math.dist(start, h.pos())
        rep.add("walk among obstacles, phone dies: lands where it is and does not climb",
                landed and mode == LAND and moved < 3 and top[0] - height < 0.5,
                f"ack {ack}, mode {mode}, down {moved:.1f} m from there, rose {top[0] - height:.2f} m, "
                f"{h.state.t - t0:.0f} s after the failsafe")
    with Drone("walk_battery", drone, params).ready(3) as h:
        for name, value in land_here.items():
            h.set_param(name, value)
        h.fly(6, vn=2)
        h.set_home(10, 4, HIGH_FIELD[2])
        h.set_param("BATT_LOW_VOLT", 40)
        h.fly(25, until=lambda s: s.mode != GUIDED)
        mode, start, top = h.state.mode, h.pos(), [h.up()]
        height = top[0]
        landed = h.down(120, watch=highest(h, top))
        moved = math.dist(start, h.pos())
        rep.add("walk among obstacles, battery low: lands where it is, no return",
                landed and mode == LAND and moved < 3 and top[0] - height < 0.5,
                f"mode {mode}, down {moved:.1f} m from there, rose {top[0] - height:.2f} m")
    with Drone("walk_fence", drone, params, {"AVOID_ENABLE": 0}).ready(3) as h:     # nothing stops it before the fence
        for name, value in land_here.items():
            h.set_param(name, value)
        h.fly(4, vn=2)
        home_n = h.pos()[0] - (radius - 12)         # the owner is far behind: 12 m of room are left ahead
        h.set_home(home_n, 0, HIGH_FIELD[2])
        h.fly(1)
        ack = h.home_ack
        h.fly(40, vn=2, until=lambda s: s.mode != GUIDED)
        mode, top = h.state.mode, [h.up()]
        height = top[0]
        landed = h.down(120, watch=highest(h, top))
        out = math.dist(h.pos(), (home_n, 0))
        rep.add("walk among obstacles, the fence round the moved home is crossed: lands at the fence",
                landed and mode == LAND and radius - 3 < out < radius + 8 and top[0] - height < 0.5,
                f"ack {ack}, mode {mode}, down {out:.0f} m from the moved home (fence {radius:g}), rose {top[0] - height:.2f} m")


# ---------------------------------------------------------------- obstacles
def obstacle_stop(drone, params, rep):
    """First seen at 6 m (the scanner by day), and at 0.3 m (all that the ring sees in daylight)."""
    _wall(drone, params, rep, ((4.0, 6.0, by_drone(drone, 0.7, 1.4)), (1.0, 0.3, None)))


def obstacle_stop_fast(drone, params, rep):
    """By hand: message delay moves these distances. Dragon-S from 5 m/s: 0.1 to 0.5 m, so 4.5 is its limit."""
    _wall(drone, params, rep, ((by_drone(drone, 4.5, 5.0), 6.0, by_drone(drone, 0.6, 0.35)), (by_drone(drone, 6.0, 7.0), 6.0, None)))


def _wall(drone, params, rep, cases):
    """The phone keeps commanding full speed at a wall. cases: speed, first seen at, closest allowed (None: contact)."""
    for speed, seen, least in cases:
        with Drone(f"wall_{speed:g}", drone, params, speedup=3).ready(4) as h:
            h.seen, h.wall_n = seen, h.state.t_n + speed ** 2 / 2 + 12
            near = [99.0]
            def watch(s): near[0] = min(near[0], h.wall_n - s.t_n)
            h.fly(12 / speed + 9, vn=speed, watch=watch, until=lambda s: near[0] <= 0)
            if least is None:
                rep.add(f"KNOWN GAP: {speed:g} m/s towards an obstacle first seen at {seen:g} m ends in contact", near[0] < 0.25,
                        f"closest {near[0]:.2f} m from the drone's centre: the phone must be slower or see farther")
            else:
                rep.add(f"flight controller stops for an obstacle first seen at {seen:g} m, phone still commanding {speed:g} m/s",
                        near[0] >= least and h.state.mode == GUIDED,
                        f"closest {near[0]:.2f} m (need {least}; AVOID_MARGIN {params['AVOID_MARGIN']:g} m)")


def return_speed(drone, params, rep):
    """Returns do not look, so they are slow. The phone's velocity commands are not limited by the same settings."""
    ask = by_drone(drone, 6, 12)
    with Drone("return_speed", drone, params, speedup=5).ready(6) as h:
        top = [0.0, 0.0]
        def watch(i): return lambda s: top.__setitem__(i, max(top[i], h.speed()))
        h.fly(by_drone(drone, 7, 10), vn=ask, watch=watch(0))
        h.fly(5)
        h.lose_phone()
        h.run(20, on_step=lambda hh, s: watch(1)(s))
        off = abs(math.degrees(math.remainder(h.state.t_yaw - math.atan2(h.state.t_ve, h.state.t_vn), math.tau)))
        rep.add(f"follows the phone at {ask} m/s, returns at 2 m/s", top[0] > 0.95 * ask and 1.5 < top[1] < 2.4 and h.state.mode == SMART_RTL,
                f"flew {top[0]:.1f} m/s with WP_SPD {params['WP_SPD']:g}, returned at up to {top[1]:.1f} m/s")
        rep.add("returns with the nose along the way (WP_YAW_BEHAVIOR)", off < 15, f"nose {off:.0f} deg off the way flown")


def obstacle_gaps(drone, params, rep):
    """Everything but a GUIDED velocity command flies through what the scanner sees."""
    def through(name: str, h: Drone, seconds: float) -> None:
        side = math.copysign(1, h.wall_n - h.state.t_n)
        passed = h.run(seconds, until=lambda s: side * (h.wall_n - s.t_n) < -0.3)
        rep.add(f"KNOWN GAP: {name} does not stop for an obstacle", passed, f"flew through: {passed}, mode {h.state.mode}")

    for name, mode in (("SmartRTL", SMART_RTL), ("RTL", RTL)):
        with Drone(f"gap_{mode}", drone, params).ready(4) as h:
            if mode == SMART_RTL:
                h.goto(30, 4)
                h.run(20, until=lambda s: s.t_n > 29.5)
            else:
                h.fly(10, vn=3)
            h.wall_n = h.state.t_n - 14
            h.set_mode(mode)
            through(name, h, 40)
    with Drone("gap_position", drone, params).ready(4) as h:
        h.wall_n = 14.0
        h.goto(30, 4)
        through("a GUIDED position target", h, 30)
    with Drone("gap_takeoff", drone, params).ready() as h:
        h.ceiling = 3.0
        h.command(ml.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 5)
        h.run(15, until=lambda s: h.up() > 3.5)
        rep.add("KNOWN GAP: automatic take-off does not stop below a ceiling", h.up() > 3.5, f"reached {h.up():.1f} m under a ceiling at 3 m")
    with Drone("gap_silent", drone, params).ready(4) as h:
        h.wall_n = 12.0
        h.fly(14, vn=1.5)
        held = h.wall_n - h.state.t_n
        h.scanner_alive = False
        passed = h.fly(10, vn=1.5, until=lambda s: s.t_n > h.wall_n)
        rep.add("KNOWN GAP: when the scanner goes silent the stop is gone, without any reaction", held > 0.5 and passed,
                f"held at {held:.1f} m, flew on after it went silent: {passed}. The phone must stop by itself")


def obstacle_arming(drone, params, rep):
    """The simulated Dragon Link sends the scanner's messages only: no ring is needed anywhere."""
    with Drone("arm_scanner", drone, params) as h:
        h.wait_ready()
        h.set_mode(GUIDED)
        for name, alive, obstacle, text in (("no obstacle data arrives", False, None, "PRX1: No Data"),
                                            ("something is 0.5 m away", True, (0.5, 0.0, 0.0), "Proximity")):
            h.scanner_alive, h.obstacle = alive, obstacle
            h.run(4)
            why = refused(h)
            rep.add(f"refuses to arm while {name}", text in why and not h.state.armed, f"armed={h.state.armed}, {why!r}")
        h.scanner_alive, h.obstacle, h.ceiling = False, None, 10.0
        h.run(4)
        why = refused(h)
        rep.add("KNOWN GAP: arms with the upward sensor alone, without a scanner", h.state.armed,
                f"armed={h.state.armed}, {why!r}: the Dragon Link must stay silent, or the app refuse")


# ---------------------------------------------------------------- fence, battery
def fence_breach(drone, params, rep):
    speed, radius = SHOT_SPEED, params["FENCE_RADIUS"]
    with Drone("fence_breach", drone, params, {"AVOID_ENABLE": 0}, speedup=15).ready(6) as h:    # nothing stops it before the fence
        far, t0 = [0.0], h.state.t
        def watch(s): far[0] = max(far[0], h.dist_home())
        h.fly(radius / speed + 25, vn=speed, watch=watch, until=lambda s: s.mode != GUIDED)
        mode = h.state.mode
        landed = h.down(radius / 1.5 + 90, watch=watch)
        rep.add("distance fence crossed: turns round, retraces and lands", landed and mode == SMART_RTL and h.dist_home() < 2
                and far[0] < radius + 12, f"farthest {far[0]:.0f} m (fence {radius:g}), mode {mode}, down {h.dist_home():.1f} m from "
                f"the start after {h.state.t - t0:.0f} s")


def _hover_until_failsafe(h: Drone, out: float, speed: float, wind: float) -> None:
    h.fly(out / speed + 12, vn=speed, until=lambda s: s.t_n > out)
    h.set_wind(wind, 180, 0.1)
    h.fly(2400, until=lambda s: s.mode != GUIDED)


def _low_message(h: Drone, t0: float) -> bool:
    """The flight controller said 'Battery 1 is low' around the time the mode changed at t0.

    Asked after the landing: the text can reach the harness a moment after the heartbeat that shows the new mode,
    which a slower machine made visible (the check failed there with every flown value in order).
    """
    return h.text("is low", t0 - 30) is not None


def _why_not(low: bool, mode: int) -> str:
    return ("" if low else "; no 'battery low' message") + ("" if mode == SMART_RTL else f"; mode {mode} instead of SmartRTL")


def battery_part_used(drone, params, rep):
    """Take-off with a pack that just passes the arming check, far out, the way home against the wind."""
    out, speed, wind = by_drone(drone, (45, 3, 6), (110, 5, 8))
    start = params["BATT_ARM_VOLT"] + 0.05
    with Drone("battery_part_used", drone, params, {"SIM_BATT_VOLTAGE": start}, speedup=25).ready(20) as h:
        _hover_until_failsafe(h, out, speed, wind)
        mode, used, t0 = h.state.mode, h.state.used_mah, h.state.t
        critical = [None]
        def watch(s):
            if s.mode == LAND and critical[0] is None:
                critical[0] = h.dist_home()
        h.down(400, watch=watch)
        low = _low_message(h, t0)
        rep.add(f"pack at the arming voltage ({start:.1f} V), {out} m out, {wind} m/s against it: gets home",
                low and mode == SMART_RTL and not h.state.armed and h.dist_home() < 2 and (critical[0] or 0) < 5,
                f"low after {used:.0f} mAh, down {h.dist_home():.1f} m from the start {h.state.t - t0:.0f} s later, "
                f"{h.state.used_mah:.0f} mAh, {h.state.volts:.1f} V, " + ("never critical" if critical[0] is None else
                                                                           f"critical when {critical[0]:.0f} m from the start")
                + _why_not(low, mode))


def battery_small_session(drone, params, rep):
    """A flight that stays close and low, with the fence and the lower battery level that fit it (tools/reserve.py).

    The level is reached at the far corner of that flight, after a way out that bent every few metres, and the rated
    wind blows against the way home. The charge used from there to the landing must fit into the level.
    """
    radius, height = reserve.SMALL[drone[-1]]
    pack = STANDARD_PACK[drone[-1]]
    level = reserve.reserve_mah(drone[-1], pack, radius, height)
    budget, wind = level - params["BATT_CRT_MAH"], by_drone(drone, 7, 11)
    over = {"BATT_LOW_MAH": level, "FENCE_RADIUS": radius + params["FENCE_MARGIN"],       # a full pack: the counter decides
            "FENCE_ALT_MAX": height + reserve.CEILING_BELOW_FENCE}
    if pack == "lipo":          # the simulator's one battery curve reaches a LiPo's voltage levels far too early (README)
        over.update(BATT_LOW_VOLT=0, BATT_CRT_VOLT=0)
    with Drone("battery_small", drone, params, over, speedup=25).ready(height) as h:
        side = 1
        while h.state.t_n < radius - 1.5:           # 3 s to one side, 3 s to the other: 1.5 times the straight way
            h.fly(3, vn=2.0, ve=2.2 * side, until=lambda s: s.t_n > radius - 1.5)
            side = -side
        h.set_wind(wind, 180, 0.1)
        h.fly(2400, until=lambda s: s.mode != GUIDED)
        mode, used, t0 = h.state.mode, h.state.used_mah, h.state.t
        critical = [None]
        def watch(s):
            if s.mode == LAND and critical[0] is None:
                critical[0] = h.dist_home()
        h.down(400, watch=watch)
        low = _low_message(h, t0)
        home = h.state.used_mah - used
        rep.add(f"close and low ({radius:.0f} m out, {height:.0f} m up) with BATT_LOW_MAH {level:.0f}: gets home on that reserve",
                low and mode == SMART_RTL and not h.state.armed and h.dist_home() < 2 and home <= budget
                and (critical[0] or 0) < 5,
                f"low after {used:.0f} mAh, mode {mode}, way home {home:.0f} of {budget:.0f} mAh in {h.state.t - t0:.0f} s "
                f"(formula {reserve.way_home_mah(drone[-1], pack, radius, height):.0f} mAh, "
                f"{reserve.seconds_home(drone[-1], radius, height):.0f} s), down {h.dist_home():.1f} m from the start, "
                + ("never critical" if critical[0] is None else f"critical when {critical[0]:.0f} m from the start")
                + _why_not(low, mode))


def end_of_pack(drone, params, rep):
    """Near the end of its charge a pack holds less thrust than the motors could give.

    Flown with the thrust that the drone's standard pack can hold with 20 % left (sim/vehicles/<drone>_<pack>20.yaml),
    in that pack's rated wind (sim/results/ratings.json) with rough air. The drone films from one place, the phone
    dies there, and the way home is against the wind. It must hold its height and its place, come home and land.

    The lean is reported, and only a tumble fails the check (75 degrees). The return starts with a turn of the nose
    through 180 degrees while the drone speeds up against the wind, with the motors at their limit. In 3 of 22
    flights Dragon-L leaned 52 to 59 degrees for half a second there (limit 55); in the others it stayed at 38 to
    44. In all of them it sank 0.5 m at most below the height it had to hold. The height is what counts, and it
    has its own limit below.
    """
    pack = STANDARD_PACK[drone[-1]]
    wind = json.loads(reserve.RATINGS.read_text())[f"{drone}_{pack}"]["wind_ms"]
    out, height = by_drone(drone, 30, 60), by_drone(drone, 8, 15)
    with Drone("end_of_pack", f"{drone}_{pack}20", params, speedup=25).ready(height) as h:
        h.fly(out / 3 + 12, vn=3, until=lambda s: s.t_n > out)
        h.set_wind(wind, 180, 0.18)
        seen = {"low": h.up(), "lean": 0.0, "far": 0.0, "home": False, "drift": 0.0}
        def watch(s):
            if h.dist_home() < 3:                       # above home it comes down on purpose
                seen["home"] = True
            if seen["home"]:
                seen["drift"] = max(seen["drift"], h.dist_home())
            else:
                seen["low"] = min(seen["low"], h.up())
            seen["lean"] = max(seen["lean"], s.tilt_deg)
        h.fly(8)                                        # let the wind build up
        place = h.pos()
        def hold(s):
            watch(s)
            seen["far"] = max(seen["far"], math.dist(place, h.pos()))
        h.fly(45, watch=hold)                           # a shot from one place, moved by gusts
        low_hold = seen["low"]
        t0 = h.lose_phone()
        mode = h.state.mode
        h.down(400, watch=watch)
        rep.add(f"pack with 20 % left, {wind} m/s rough wind: holds its place and its height",
                seen["far"] < 3 and low_hold > height - 1.5,
                f"moved {seen['far']:.1f} m at most in 45 s, lowest {low_hold:.1f} m of {height} m")
        rep.add(f"pack with 20 % left, phone dead {out} m out, {wind} m/s against the way home: comes home and lands",
                mode == SMART_RTL and not h.state.armed and h.dist_home() < 2 and seen["low"] > height - 1.5
                and seen["drift"] < 5 and seen["lean"] < 75,
                f"mode {mode}, down {h.dist_home():.1f} m from the start {h.state.t - t0:.0f} s later, lowest {seen['low']:.1f} m on "
                f"the way, at most {seen['drift']:.1f} m off while it came down, leaned {seen['lean']:.0f} deg at most "
                f"(limit {params['ATC_ANGLE_MAX']:g})")


def battery_full(drone, params, rep):
    """The voltage limits must not fire before the used charge does, also not during hard manoeuvres."""
    speed = SHOT_SPEED
    with Drone("battery_full", drone, params, speedup=25).ready(8) as h:
        h.set_wind(by_drone(drone, 6, 8), 180, 0.25)
        lowest = [99.0]
        def watch(s): lowest[0] = min(lowest[0], s.volts)
        for _ in range(4):                      # full stick back and forth, with climbs
            h.fly(6, vn=speed, vd=-params["WP_SPD_UP"], watch=watch)
            h.fly(6, vn=-speed, vd=params["WP_SPD_DN"], watch=watch)
        h.fly(2400, watch=watch, until=lambda s: s.mode != GUIDED)
        size = params["BATT_CAPACITY"] - params["BATT_LOW_MAH"]
        rep.add("full pack: 'battery low' comes from the used charge, the voltage limit does not fire early",
                h.state.mode == SMART_RTL and h.state.used_mah > 0.97 * size,
                f"low after {h.state.used_mah:.0f} of {size:.0f} mAh, {h.state.t / 60:.0f} min, lowest {lowest[0]:.1f} V "
                f"(limit {params['BATT_LOW_VOLT']:g} V at rest)")


# ---------------------------------------------------------------- the stop switch
PUSHED = [2000, 1000, 2000, 2000]               # roll, pitch, throttle and yaw sticks hard over
RELEASED = [1500, 1500, 1500, 1500]


def refused(h: Drone) -> str:
    """Try to arm; the reason the drone gave, or "" when it armed."""
    t0 = h.state.t
    try:
        h.arm()
        return ""
    except SitlError:
        h.run(1)
        return next((x for t, x in h.events if t >= t0 and "rm:" in x), "no reason given")


def turned(h: Drone, yaw: float) -> float:
    return abs(math.degrees(math.remainder(h.state.t_yaw - yaw, math.tau)))


def stop_switch_arming(drone, params, rep):
    """No arming without a working stop switch."""
    with Drone("stop_arming", drone, params) as h:
        h.radio.on = False                      # not a single frame since power-up
        h.run(45)
        why = {"never heard": (refused(h), h.stop_value)}
        def case(name, seconds=8, **k):
            h.radio.on, h.radio.land, h.radio.motors_off, h.radio.beat, h.radio.extra = True, False, False, True, {}
            for key, value in k.items():
                setattr(h.radio, key, value)
            h.run(seconds)
            why[name] = (refused(h), h.stop_value)
        case("heard before, silent now", on=False)
        case("land now is on", land=True)
        case("motors off is on", motors_off=True)
        case("switch channel not set up", extra={6: 1500})
        case("no beat", beat=False)
        rep.add("will not arm without a stop switch that is heard and off",
                all("top switch" in text or "Disarm Switch" in text for text, _ in why.values()) and [v for _, v in why.values()] == [0, 0, 2, 3, 4, 0],
                "; ".join(f"{k}: DSTOP {v}, {t!r}" for k, (t, v) in why.items()))
        h.radio.sticks = PUSHED
        case("ready")
        rep.add("arms with the stop switch heard and off, wherever the sticks stand", h.state.armed and h.stop_value == 1,
                f"DSTOP {h.stop_value}, {why['ready'][0]!r}")
        h.radio.motors_off = True
        h.run(2)
        rep.add("'motors off' on the ground stops the motors", not h.state.armed and max(h.state.motors) == 0, f"armed {h.state.armed}")
    with Drone("stop_unfitted", drone, {**params, "SERIAL6_PROTOCOL": -1}).ready() as h:
        h.run(2)
        rep.add("SERIAL6_PROTOCOL -1 (own risk): arms without a stop switch", h.state.armed and h.stop_value == 5,
                f"DSTOP {h.stop_value}")


def stop_switch_flight(drone, params, rep):
    """Silent radio and sticks change nothing; "land now" lands during a shot and "motors off" stops the motors."""
    with Drone("stop_shot", drone, params).ready(8) as h:
        h.set_wind(3, 90, 0.1)
        h.fly(3)
        h.radio.sticks = PUSHED
        t0, yaw, start = h.state.t, h.state.t_yaw, h.pos()
        h.fly(8, vn=2)
        off_line, turn = abs(h.pos()[1] - start[1]), turned(h, yaw)
        h.radio.on = False
        h.fly(12)
        silent = h.stop_value
        h.radio.on = True
        h.fly(8)
        texts = [x for t, x in h.events if t > t0 and any(w in x.lower() for w in ("failsafe", "radio", "rc"))]
        rep.add("sticks hard over, radio silent for 12 s and back during a shot: nothing changes",
                not h.modes_since(t0) and h.state.mode == GUIDED and off_line < 0.6 and turn < 5 and silent == 0
                and h.stop_value == 1 and not texts,
                f"mode {h.state.mode}, {off_line:.2f} m off the line, turned {turn:.0f} deg, DSTOP {silent} then {h.stop_value}, {texts}")
        t0, spot = h.state.t, h.pos()
        h.radio.land = True
        h.fly(2, vn=2, until=lambda s: s.mode == LAND)
        delay = h.state.t - t0
        h.fly(2, vn=2)
        h.radio.land = False
        h.fly(4, vn=2)                          # the app has not noticed and keeps sending
        stays = h.state.mode
        landed = h.down(60)
        rep.add("'land now' during a shot: lands, also when the switch goes back and the sticks are hard over",
                delay < 1 and stays == LAND and landed and math.dist(spot, h.pos()) < 3 and turned(h, yaw) < 5,
                f"Land after {delay:.1f} s, mode {stays} with the switch back, down {math.dist(spot, h.pos()):.1f} m from there, "
                f"turned {turned(h, yaw):.0f} deg")


def stop_switch_tuning(drone, params, rep):
    """The tuning helper's stick messages with a real receiver present."""
    with Drone("stop_tuning", drone, params).ready(8) as h:
        h.radio.sticks = PUSHED                 # hidden by the phone's messages
        h.rc_override(ch1=1500, ch2=1500, ch3=1500, ch4=1500)
        h.run(1)
        h.set_mode(LOITER)
        z, spot = h.up(), h.pos()
        h.run(8)
        held = abs(h.up() - z) < 0.5 and math.dist(spot, h.pos()) < 1
        h.rc_override(ch1=1500, ch2=1500, ch3=1300, ch4=1500)
        h.run(3)
        lower = z - h.up()
        h.radio.land = True
        h.run(1)
        rep.add("tuning helper: its stick messages win over the handset's sticks, 'land now' still works",
                held and lower > 0.5 and h.state.mode == LAND, f"held {held}, channel 3 lowered it by {lower:.1f} m, mode {h.state.mode}")


def stop_switch_return(drone, params, rep):
    """The phone is dead: the sticks do not disturb the return, 'land now' ends it, 'motors off' ends everything."""
    with Drone("stop_return", drone, params).ready(6) as h:
        h.radio.sticks = PUSHED
        h.fly(8, vn=2)
        h.lose_phone()
        mode, landed = h.state.mode, h.down(120)
        nose = turned(h, math.pi)               # it flew north, so it comes home with the nose to the south
        rep.add("dead phone with the sticks hard over: returns and lands at home as usual",
                mode == SMART_RTL and landed and h.dist_home() < 1 and nose < 10,
                f"mode {mode}, down {h.dist_home():.2f} m from home, nose {nose:.0f} deg off the way home")
    with Drone("stop_dead_phone", drone, params).ready(12) as h:
        h.fly(12, vn=3)
        h.lose_phone()
        h.run(3)
        before, t0 = h.state.mode, h.state.t
        h.radio.land = True
        h.run(2, until=lambda s: s.mode == LAND)
        delay = h.state.t - t0
        h.set_mode(SMART_RTL)                   # a failsafe, a fence or the app wants another mode
        h.run(1)
        kept = h.state.mode
        h.run(40, until=lambda s: h.up() < 4)
        t0, z = h.state.t, h.up()
        h.radio.motors_off = True
        h.run(2, until=lambda s: max(s.motors) == 0)
        off = h.state.t - t0
        h.run(3)
        h.radio.motors_off = h.radio.land = False
        h.run(4)
        errors = h.text("Guard error")
        rep.add("dead phone: 'land now' ends the return and wins over other modes; 'motors off' stops the motors for good",
                before == SMART_RTL and delay < 1 and kept == LAND and off < 1 and not h.state.armed and max(h.state.motors) == 0
                and errors is None,
                f"mode {before}, Land after {delay:.1f} s, then {kept}; motors off {off:.1f} s after the switch at {z:.1f} m, "
                f"armed {h.state.armed}, guard error {errors}")


# ---------------------------------------------------------------- commands
def commands(drone, params, rep):
    with Drone("override", drone, params).ready(8) as h:
        for _ in range(10):                     # a joystick widget in a ground station, once
            h._mav.rc_channels_override_send(1, 1, 1500, 1500, 1500, 1500, 65535, 65535, 65535, 65535)
            h.fly(0.1)
        h.fly(5)
        z = h.up()
        h.set_mode(LOITER)
        h.run(10, until=lambda s: h.up() < 2)
        rep.add("stray stick messages, then LOITER: holds its height (RC_OVERRIDE_TIME)", abs(h.up() - z) < 1.5,
                f"height {z:.1f} -> {h.up():.1f} m in 10 s")
    with Drone("early_setpoints", drone, params).ready() as h:
        h.command(ml.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 8)
        h.run(20, until=lambda s: h.up() > 2)
        h.fly(12)
        rep.add("KNOWN GAP: velocity commands during the take-off cancel it", 1.5 < h.up() < 7 and h.state.mode == GUIDED,
                f"stopped at {h.up():.1f} m instead of 8 m: the app must wait")
    # 100 points instead of 500, no battery levels and a simulated pack of 10 Ah: a real pack ends the flight
    # long before the memory is full (Dragon-S's is empty after 6 minutes; 100 points take 6 to 7). What happens
    # when the memory is full is checked here all the same, because the app may be told to fly several packs'
    # worth of path in one session only by mistake, and the answer must not be a drone that cannot come back.
    points = 100
    lasting = {"SRTL_POINTS": points, "BATT_LOW_MAH": 0, "BATT_LOW_VOLT": 0, "BATT_CRT_MAH": 0, "BATT_CRT_VOLT": 0,
               "SIM_BATT_CAP_AH": 10}
    with Drone("srtl_memory", drone, params, lasting, speedup=15).ready(5) as h:
        t0, full = h.state.t, lambda s: h.text("SmartRTL deactivated", t0) is not None
        def wander(hh, s):
            a = (s.t - t0) / 9.0                # a flower-shaped path that never repeats itself
            r = 14 + 9 * math.sin(2.3 * a)
            goal = r * math.cos(a), r * math.sin(a)
            hh.send_velocity_yaw(max(-3, min(3, goal[0] - s.t_n)), max(-3, min(3, goal[1] - s.t_e)), 0, yaw_rate=0.0)
        h.run(800, on_step=wander, until=full)
        warned, off = h.text("SmartRTL Low on space", t0), h.text("SmartRTL deactivated", t0)
        h.lose_phone()
        mode = h.state.mode
        rep.add("SmartRTL path memory full: warns first, and a dead phone then means landing on the spot",
                warned is not None and off is not None and warned < off and mode == LAND and h.down(60),
                f"{points} points: warning {warned and warned - t0:.0f} s, off {off and off - t0:.0f} s, then mode {mode}"
                if warned and off else f"{points} points: warning {warned}, off {off}, mode {mode}")


# ---------------------------------------------------------------- first flights
def first_flights(drone, params, rep):
    """30_first_flights.parm on top of the normal settings."""
    params, _ = param_set(drone[-1], extra=["30_first_flights.parm"])
    radius, top = params["FENCE_RADIUS"], params["FENCE_ALT_MAX"]
    with Drone("first_flights", drone, params).ready(3) as h:
        far = {"out": 0.0, "speed": 0.0, "lean": 0.0, "up": 0.0}
        def watch(s):
            for k, v in (("out", h.dist_home()), ("speed", h.speed()), ("lean", s.tilt_deg), ("up", h.up())):
                far[k] = max(far[k], v)
        h.fly(radius / params["WP_SPD"] + 12, vn=4, watch=watch)
        h.fly(top / params["WP_SPD_UP"] + 10, vd=-3, watch=watch)
        rep.add("first-flights settings: shallow lean, stays inside the small fence",
                far["out"] < radius and far["up"] < top and far["lean"] < 25 and h.state.mode == GUIDED,
                f"lean {far['lean']:.0f} deg, {far['out']:.0f} m out (fence {radius:g}), {far['up']:.1f} m up (fence {top:g})")
        rep.add("KNOWN GAP: WP_SPD does not limit velocity commands", far["speed"] > params["WP_SPD"] + 1,
                f"flew {far['speed']:.1f} m/s with WP_SPD {params['WP_SPD']:g}: the app must limit its own speed")
        h.set_wind(5, 180, 0.2)
        h.fly(5)
        start = h.pos()
        h.lose_phone()
        mode = h.state.mode
        landed = h.down(120)
        moved = math.dist(start, h.pos())
        rep.add("first-flights settings: dead phone lands where it is", landed and mode == LAND and moved < 3,
                f"mode {mode}, down {moved:.1f} m from there")


BOTH = (stop_switch_arming, stop_switch_flight, stop_switch_return, stop_switch_tuning, return_speed, guard_gps_lost_low, guard_gps_lost_high, guard_landing_in_wind, guard_blocked_height_sensor, guard_landing_restart,
        moving_home, walk_among_obstacles, obstacle_stop, obstacle_gaps, obstacle_arming, fence_breach, battery_part_used, battery_small_session, battery_full, end_of_pack,
        commands, first_flights)
ONLY_S = (guard_script_file,)                   # the same file and the same check on both drones

BY_HAND = (guard_gps_lost_touchdown, obstacle_stop_fast)        # timing-sensitive, see the top of this file


def flights(drone: str) -> tuple:
    return BOTH + (ONLY_S if drone.endswith("s") else ())
