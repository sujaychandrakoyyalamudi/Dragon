"""ArduCopter SITL <-> the Dragon Link firmware core <-> a simulated phone.

Builds on the repository's flight-test harness (sim/harness.py), which plays the phone: it
sends heartbeats, commands and velocity setpoints with system id 255. Here every byte between
the two passes through the bridge, exactly as on the drone:

    ArduCopter SITL --TCP--> bridge (libdragon_link) --notifications--> phone (harness)
    ArduCopter SITL <--TCP-- bridge <--Bluetooth writes, cut at random places-- phone
                             ^ 8x8 grids of 7 simulated sensors looking at world.World and
                               the packets of a simulated scanning LiDAR, as far as fitted

Time is simulated time, taken from the flight controller's time stamps. Frames towards the
flight controller leave no faster than a 460800 baud serial line would carry them. The simulator
does not wait for this program, so on a busy computer our answers can arrive late; `lag` records
by how much (simulated milliseconds, measured with MAVLink TIMESYNC ten times a second).
"""
import dataclasses
import math
import os
import pathlib
import random
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
REPO = HERE.parents[3]
sys.path[:0] = [str(REPO / "sim"), str(REPO / "ardupilot" / "tools"), str(HERE.parents[1] / "python")]
SCRATCH = pathlib.Path(os.environ.get("DRAGON_LINK_SITL_DIR", pathlib.Path.home() / "build-link" / "sitl"))
SCRATCH.mkdir(parents=True, exist_ok=True)

import harness  # noqa: E402

harness.RUNS_DIR = SCRATCH      # run directories and lock files stay out of the repository

import vehicle_model  # noqa: E402
from harness import Harness, SitlError, ml  # noqa: E402,F401
from load_params import wanted  # noqa: E402

import dragon_link as dl  # noqa: E402
from world import Tof, World, rot  # noqa: E402

INSTANCE = int(os.environ.get("DRAGON_LINK_SITL_INSTANCE", "60"))   # TCP port 5760 + 10 * 60
UART_BYTES_PER_MS = 46.08
PROXIMITY_HEALTH = ml.MAV_SYS_STATUS_SENSOR_PROXIMITY

# Settings that need real hardware, and what the simulator uses instead.
NOT_IN_SIM = ("FRAME_", "MOT_PWM_TYPE", "SERVO_BLH_", "SERVO_DSHOT_ESC", "BRD_", "NTF_", "SERIAL", "BATT_MONITOR",
              "BATT_AMP_PERVLT", "FLOW_TYPE", "RNGFND1_TYPE")
STAND_INS = {"FLOW_TYPE": 10, "SIM_FLOW_ENABLE": 1, "RNGFND1_TYPE": 100, "SIM_RC_FAIL": 1}

# Centre to the outermost point: Dragon-S the foam strip round its rings (the guard frame ends at 149 mm, the strip is
# 10 mm thick), Dragon-L the tips of its propellers (motors 150 mm out, 7-inch propellers). hardware/cad/README.md.
BODY_RADIUS = {"s": 0.160, "l": 0.240}
PACK = {"s": "lipo", "l": "liion"}          # each drone's standard pack (ardupilot/tools/load_params.py)

# These flights test the sensors, the bridge and the stop, and several of them last longer than one pack: Dragon-S's
# reserve turns it home after 800 mAh, which is two and a half minutes. So the simulated pack holds BENCH_PACK times
# the charge at the same voltage and resistance, and the flight controller is told that size. What the battery
# settings do is tested with the real pack in ardupilot/tests.
BENCH_PACK = 10


def flight_params(drone):
    """The repository's own parameter files, as they are now."""
    values = {k: v for k, v in wanted(drone, PACK[drone]).items() if not k.startswith(NOT_IN_SIM)}
    return {**values, **STAND_INS}


class Rig(Harness):
    def __init__(self, drone, world=None, *, tof=None, ring=True, lidar=None, lidar_configured=True, overrides=None,
                 seed=1, bridge_config=None, speedup=6, name="run", **kw):
        self.drone = drone
        self.world = world or World()
        self.tof = tof or Tof()
        self.rng = np.random.default_rng(seed)
        self.cuts = random.Random(seed)
        self.now = self.t0 = 700_000            # the bridge's own clock differs from the flight controller's
        config = bridge_config or dl.DragonLink(drone.upper()).config()     # as a new board: ring and LiDAR
        config.ring = ring                      # False: no ring fitted
        self.lidar = lidar                      # world.Lidar or None = none fitted
        self.lidar_on = True                    # False: the LiDAR is dead
        self._lidar_since = None                # when the bridge switched it on
        if not (lidar and lidar_configured):
            config.lidar.type = dl.LIDAR_NONE   # otherwise the bridge finds out by itself which one it is
        self.link = dl.DragonLink(drone.upper(), self.now, config=config)
        self.lidar_setup = self.link.info().lidar
        self.reach_m = max([self.tof.reach_m] * ring + ([lidar.reach_m] if lidar and lidar_configured else []))
        self.link.phone(dl.NUS_TX | dl.STATUS)
        self.fc_ms = None
        self.uart_credit = 0.0
        self.uart_log = []                      # (ms, frame) while recording
        self.record_uart = False
        self.sensors_on = 0x7F                  # bit n = sensor n delivers grids
        self.bridge_on = True                   # False: the board is dead, the flight controller hears nothing
        self.phone_on = True                    # False: the phone sends nothing at all
        self.obstacles_on = True                # False: drop only the bridge's obstacle messages
        self.fake_gcs = False                   # True: break the heartbeat rule on purpose
        self.laptop = False                     # True: a monitor laptop (254) also sends heartbeats
        self._extra_ms = self._ping_ms = 0
        self.lag = []                           # age of our data when it reaches the flight controller, ms
        mounts = self.link.info().sensors
        self.fitted = [i for i in range(8) if mounts[i].flags & dl.MOUNT_ENABLED]   # none without a ring
        self._rays = {i: self.tof.rays(mounts[i], mounts[i].flags & dl.MOUNT_TURNED) for i in self.fitted}
        self._pos = {i: np.array([mounts[i].x_mm, mounts[i].y_mm, mounts[i].z_mm]) / 1000 for i in self.fitted}
        self._next = {i: self.now + 13 * i for i in self.fitted}     # each sensor runs on its own clock
        self._late = []                                 # grids on their way: (due, sensor, grid)
        self.pose = None                                # truth: position, attitude matrix
        self.clear = math.inf                           # truth: distance to the nearest obstacle now ...
        self.min_clear = math.inf                       # ... and the smallest so far
        self.track = []                                 # (t, n, e, d, vn, ve, vd, clearance)
        self.prx = {}                                   # sector 0..7 or "up" -> (t, metres) as ArduPilot reports it
        self.health = {}                                # SYS_STATUS bits as the phone sees them
        self._truth = ml.MAVLink(None)
        self._truth.robust_parsing = True
        self._monitor = ml.MAVLink(None, srcSystem=254, srcComponent=190)
        self._impostor = ml.MAVLink(None, srcSystem=255, srcComponent=196)
        params = flight_params(drone)
        params["BATT_CAPACITY"] *= BENCH_PACK
        params.update(overrides or {})
        vehicle = vehicle_model.load_vehicle(f"dragon_{drone}")
        vehicle = dataclasses.replace(vehicle, capacity_ah=BENCH_PACK * vehicle.capacity_ah)
        if not params.get("SCR_ENABLE"):        # without scripts ArduPilot hides the settings that belong to them
            params = {k: v for k, v in params.items() if k == "SCR_ENABLE" or not k.startswith("SCR_")}
        super().__init__(vehicle, run_dir=SCRATCH / name, instance=INSTANCE, speedup=speedup,
                         step_hz=20, telemetry_hz=50, overrides=params, **kw)
        for k, v in params.items():
            if float(f"{v:g}") != v:            # the start-up files carry six digits only (script checksums need more)
                self.set_param(k, v)
        self.command(ml.MAV_CMD_SET_MESSAGE_INTERVAL, ml.MAVLINK_MSG_ID_DISTANCE_SENSOR, 1e5)
        self.command(ml.MAV_CMD_SET_MESSAGE_INTERVAL, ml.MAVLINK_MSG_ID_SYS_STATUS, 2e5)

    # ---- phone -> bridge -> flight controller
    def write(self, data):
        if not self.phone_on:
            return
        at = 0
        while at < len(data):
            n = self.cuts.randrange(1, 183)
            self.link.from_phone(data[at:at + n], self.now)
            at += n

    def _uart(self, elapsed_ms):
        if self.fc_ms is None:
            self.uart_credit = 1e9      # the clock is not known yet: do not pace
        else:
            self.uart_credit = min(self.uart_credit + elapsed_ms * UART_BYTES_PER_MS, 64 + elapsed_ms * UART_BYTES_PER_MS)
        out = b""
        while self.uart_credit > 0:
            frames = self.link.to_fc(limit=1)
            if not frames:
                break
            self.uart_credit -= len(frames[0])
            if self.record_uart:
                self.uart_log.append((self.now, frames[0]))
            msgid = int.from_bytes(frames[0][7:10], "little")
            if not self.obstacles_on and msgid in (11037, 132):
                continue
            out += frames[0]
        if out and self.bridge_on:
            self._sock.sendall(out)
        if self.fc_ms is not None and self.now - self._ping_ms >= 100:
            self._ping_ms = self.now
            self._sock.sendall(self._monitor.timesync_encode(0, (self.now - self._offset) * 1_000_000).pack(self._monitor))

    # ---- flight controller -> bridge -> phone
    def _pump(self):
        try:
            data = self._sock.recv(4096)
        except TimeoutError:
            raise SitlError(f"no data from SITL for 15 s, see {self._log_path}") from None
        except OSError as err:
            raise SitlError(f"link to SITL failed: {err}") from None
        if not data:
            raise SitlError(f"SITL closed the connection, see {self._log_path}")
        for m in self._truth.parse_buffer(data) or ():
            kind = m.get_type()
            if kind == "ATTITUDE":
                if self.fc_ms is None:
                    self._offset = self.now - m.time_boot_ms
                self.fc_ms = m.time_boot_ms
            elif kind == "SIM_STATE":
                self._on_truth(m)
            elif kind == "TIMESYNC" and m.tc1:
                self.lag.append((m.tc1 - m.ts1) / 1e6)
        self.link.from_fc(data, self.now)
        target = self.now + 10 if self.fc_ms is None else self.fc_ms + self._offset
        self._uart(0)
        while self.now < target:
            ms = min(10, target - self.now)
            self.now += ms
            self._tick(ms)
        for kind, note in self.link.to_phone(self.now, 182):
            if kind == dl.NUS_TX:           # also with the bridge "dead", so that the test can watch
                for m in self._mav.parse_buffer(note) or ():
                    handler = getattr(self, "_on_" + m.get_type(), None)
                    if handler:
                        handler(m)

    def _tick(self, ms):
        """Up to 10 ms of the bridge's life."""
        if self.pose is not None:
            if self.lidar:
                self._lidar(ms)
            for i in self.fitted:
                if self.now >= self._next[i]:
                    self._next[i] += self.tof.period_ms
                    if self.sensors_on & (1 << i):
                        g = self.tof.grid(self.world, *self.pose, self._pos[i], self._rays[i], self.rng)
                        self._late.append((self.now + self.tof.latency_ms, i, g))
        while self._late and self._late[0][0] <= self.now:
            _, i, (mm, status, targets) = self._late.pop(0)
            self.link.grid(i, mm, self.now, status, targets)
        self.link.poll(self.now)
        if self.now - self._extra_ms >= 1000:
            self._extra_ms = self.now
            if self.laptop:
                self.link.from_monitor(self._monitor.heartbeat_encode(6, 8, 0, 0, 0).pack(self._monitor), self.now)
            if self.fake_gcs:
                self._sock.sendall(self._impostor.heartbeat_encode(18, 8, 0, 0, 0).pack(self._impostor))
        self._uart(ms)

    def _lidar(self, ms):
        """The LiDAR talks when it has power and has spun up; the bridge hears it at the right data rate.
        One that is not configured has its own power here and talks all the time."""
        port = self.link.lidar_port()
        if self.lidar_setup.type != dl.LIDAR_NONE:
            if not port.power:
                self._lidar_since = None
                return
            self._lidar_since = self._lidar_since or self.now
            if self.now - self._lidar_since < self.lidar.spin_up_ms or port.baud != self.lidar.baud:
                return
        data = self.lidar.run(self.world, *self.pose, self.lidar_setup, ms, self.rng)
        if self.lidar_on:
            self.link.from_lidar(data, self.now)

    def _on_truth(self, m):
        lat0, lon0, alt0, _ = self.home
        p = np.array([(m.lat_int * 1e-7 - lat0) * harness.M_PER_DEG,
                      (m.lon_int * 1e-7 - lon0) * harness.M_PER_DEG * math.cos(math.radians(lat0)), alt0 - m.alt])
        self.pose = (p, rot(m.roll, m.pitch, m.yaw))
        self.true_yaw = m.yaw
        self.clear = float(self.world.clearance(p))
        self.min_clear = min(self.min_clear, self.clear)
        if self.fc_ms is not None:
            self.track.append((self.fc_ms / 1000, *p, m.vn, m.ve, m.vd, self.clear))

    # ---- what the phone learns
    def _on_DISTANCE_SENSOR(self, m):
        if 10 <= m.id <= 17:
            self.prx[m.id - 10] = (self.state.t, m.current_distance / 100, m.max_distance / 100)
        elif m.id == 19:
            self.prx["up"] = (self.state.t, m.current_distance / 100, m.max_distance / 100)

    def _on_SYS_STATUS(self, m):
        super()._on_SYS_STATUS(m)
        self.health = {"present": bool(m.onboard_control_sensors_present & PROXIMITY_HEALTH),
                       "enabled": bool(m.onboard_control_sensors_enabled & PROXIMITY_HEALTH),
                       "healthy": bool(m.onboard_control_sensors_health & PROXIMITY_HEALTH)}

    # ---- helpers for the tests
    def reported(self, key, max_age=0.6):
        """ArduPilot's own idea of the distance in a sector (0 = nose, clockwise) or "up"; None = nothing."""
        t, d, limit = self.prx.get(key, (-1e9, 0, 0))
        return d if self.state.t - t <= max_age and d < limit - 0.005 else None

    def speed(self):
        return math.hypot(self.state.t_vn, self.state.t_ve)

    def texts(self, since=0.0):
        return [text for t, text in self.events if t >= since]

    def up_and_ready(self, height):
        self.wait_ready()
        self.arm()
        self.takeoff(height)

    def hover(self, seconds, yaw=0.0, on_step=None):
        def step(h, s):
            h.send_velocity_yaw(0, 0, 0, yaw=yaw)
            return on_step(h, s) if on_step else None
        return self.run(seconds, on_step=step)
