"""Fly the real ArduCopter code (SITL) from Python, headless, in simulated time.

    from harness import Harness

    with Harness("dragon_s", speedup=10) as h:
        h.wait_ready()
        h.arm()
        h.takeoff(10)
        h.set_wind(6, direction_from_deg=270, turbulence=0.18)
        h.run(30, on_step=lambda h, s: h.send_velocity_yaw(1.0, 0.0, 0.0, yaw=0.0))

One SITL process per Harness, talking MAVLink over TCP; no MAVProxy. The step callback runs
at a fixed rate of *simulated* time taken from message timestamps, so results do not depend on
`speedup`. All positions are local north/east/down in metres from the home point, angles are
radians and sim time `t` is seconds since the autopilot booted.
"""
from __future__ import annotations

import csv
import fcntl
import math
import os
import shutil
import socket
import subprocess
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

os.environ["MAVLINK20"] = "1"
from pymavlink.dialects.v20 import ardupilotmega as ml  # noqa: E402

import vehicle_model as vm  # noqa: E402
from wind import Gust, WindModel  # noqa: E402

SITL_BINARY = Path(os.environ.get("ARDUPILOT_DIR", "/home/user/ardupilot")) / "build/sitl/bin/arducopter"
GUARD_SCRIPTS = Path(__file__).resolve().parent.parent / "ardupilot" / "scripts"
RUNS_DIR = vm.SIM_DIR / "runs"
HOME = (40.0, -100.0, 0.0, 0.0)             # lat, lon, altitude AMSL [m], heading [deg]
M_PER_DEG = 111318.84502145034              # ArduPilot's LATLON_TO_M

STABILIZE, ALT_HOLD, GUIDED, LOITER, RTL, LAND = 0, 2, 4, 5, 6, 9
EKF_GOOD = 0b1000110111                     # attitude, velocities, absolute and predicted position
EKF_CONST_POS = 1 << 7
PREARM_OK = 1 << 28


class SitlError(RuntimeError):
    pass


@dataclass
class State:
    """Latest telemetry. Fields starting with t_ are simulator truth, the rest is what ArduPilot believes."""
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
    rates: tuple = (0.0, 0.0, 0.0)          # body p, q, r [rad/s]
    t_n: float = 0.0
    t_e: float = 0.0
    t_d: float = 0.0
    t_vn: float = 0.0
    t_ve: float = 0.0
    t_vd: float = 0.0
    t_roll: float = 0.0
    t_pitch: float = 0.0
    t_yaw: float = 0.0
    t_acc: tuple = (0.0, 0.0, 0.0)          # body specific force [m/s^2]
    motors: tuple = (0.0, 0.0, 0.0, 0.0)    # command between spin-min (0) and spin-max (1)
    nav_roll: float = 0.0                   # attitude ArduPilot asks for [deg]
    nav_pitch: float = 0.0
    volts: float = 0.0
    amps: float = 0.0
    used_mah: float = 0.0
    wind: tuple = (0.0, 0.0, 0.0)           # air velocity sent to the simulator, NED [m/s]
    setpoint: tuple = (math.nan,) * 5       # vn, ve, vd, yaw, yaw_rate last sent
    mode: int = -1
    armed: bool = False
    ekf_flags: int = 0
    ekf_variance: float = 0.0               # largest of the EKF test ratios, 1 = rejecting

    @property
    def tilt_deg(self) -> float:
        return math.degrees(math.acos(max(-1.0, min(1.0, math.cos(self.t_roll) * math.cos(self.t_pitch)))))

    @property
    def nav_tilt_deg(self) -> float:
        return math.degrees(math.acos(math.cos(math.radians(self.nav_roll)) * math.cos(math.radians(self.nav_pitch))))


CSV_FIELDS = ("t phase n e d vn ve vd roll_deg pitch_deg yaw_deg p_dps q_dps r_dps t_n t_e t_d t_vn t_ve t_vd t_roll_deg t_pitch_deg "
              "t_yaw_deg t_ax t_ay t_az m1 m2 m3 m4 nav_roll nav_pitch volts amps used_mah wind_n wind_e wind_d "
              "sp_vn sp_ve sp_vd sp_yaw sp_yaw_rate mode armed ekf_flags ekf_variance").split()


class _InstanceLock:
    """Reserve a SITL instance number (-I) whose ports are free, safe across processes."""

    def __init__(self, wanted: int | None):
        lock_dir = RUNS_DIR / ".locks"
        lock_dir.mkdir(parents=True, exist_ok=True)
        for i in ([wanted] if wanted is not None else range(40)):
            handle = open(lock_dir / f"instance_{i}", "w")
            try:
                fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except OSError:
                handle.close()
                continue
            if self._ports_free(i):
                self.index, self._handle = i, handle
                return
            handle.close()
        raise SitlError("no free SITL instance" if wanted is None else f"SITL instance {wanted} is in use")

    @staticmethod
    def _ports_free(i: int) -> bool:
        for kind, ports in ((socket.SOCK_STREAM, (5760, 5762, 5763, 5766)), (socket.SOCK_DGRAM, (5501,))):
            for port in ports:
                with socket.socket(socket.AF_INET, kind) as s:
                    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                    try:
                        s.bind(("127.0.0.1", port + 10 * i))
                    except OSError:
                        return False
        return True

    def release(self) -> None:
        self._handle.close()


class PocketRadio:
    """The stop switch: an ExpressLRS receiver's CRSF frames on SERIAL6. Set the attributes at any time."""

    def __init__(self, port: int):
        self.on = True                      # False = switched off, out of range or battery empty: no frames at all
        self.land = self.motors_off = False
        self.sticks = [1500, 1500, 1500, 1500]      # channels 1 to 4
        self.beat = True                    # channel 8 changes every second
        self.extra: dict[int, int] = {}     # other channel values, e.g. {6: 1500}
        self.received = 0                   # bytes the flight controller sent to the receiver
        self._port, self._sock = port, None

    def send(self, t: float) -> None:
        if self._sock is None:
            try:
                self._sock = socket.create_connection(("127.0.0.1", self._port), timeout=1)
            except OSError:
                return                      # the simulator opens the port a moment after its start
            self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self._sock.setblocking(False)
        try:
            self.received += len(self._sock.recv(65536))
        except BlockingIOError:
            pass
        if not self.on:
            return
        us = dict(enumerate([*self.sticks, 1000, 2000 if self.land else 1000, 2000 if self.motors_off else 1000,
                             2000 if self.beat and int(t) % 2 else 1000] + [1500] * 8, start=1)) | self.extra
        bits = sum(round((us[c] - 1500) * 1.6 + 992) << 11 * (c - 1) for c in range(1, 17))
        body = b"\x16" + bits.to_bytes(22, "little")
        crc = 0
        for byte in body:
            crc ^= byte
            for _ in range(8):
                crc = (crc << 1 ^ (0xD5 if crc & 0x80 else 0)) & 0xFF
        self._sock.send(b"\xc8" + bytes([len(body) + 1]) + body + bytes([crc]))

    def close(self) -> None:
        if self._sock is not None:
            self._sock.close()


class Harness:
    """One simulated vehicle. See the module docstring for a minimal example.

    vehicle       name of a file in vehicles/, a path, or a vehicle_model.Vehicle
    speedup       simulated seconds per wall second to aim for
    step_hz       rate of step() and of the on_step callback, in simulated time
    instance      SITL instance number; None picks a free one, so parallel runs just work
    overrides     extra ArduPilot parameters for this run, e.g. {"ATC_ANGLE_MAX": 30}
    scripts       folder of the flight-controller scripts, copied into the run when the overrides switch scripting on
    model         extra keyword arguments for vehicle_model.write_vehicle_files, e.g. plant=... to simulate a
                  vehicle that differs from the spec the autopilot was set up for
    """

    def __init__(self, vehicle, run_dir: str | Path | None = None, *, speedup: float = 10, step_hz: int = 20,
                 telemetry_hz: int | None = None, instance: int | None = None, home=HOME,
                 overrides: dict | None = None, seed: int = 1, turbulence_height_m: float = 15.0,
                 binary: str | Path = SITL_BINARY, scripts: str | Path = GUARD_SCRIPTS, **model):
        self.vehicle = vehicle if isinstance(vehicle, vm.Vehicle) else vm.load_vehicle(vehicle)
        self.run_dir = Path(run_dir) if run_dir else RUNS_DIR / f"{self.vehicle.name}-{time.strftime('%H%M%S')}-{os.getpid()}"
        self.speedup, self.home = speedup, home
        self.dt = 1.0 / step_hz
        self.telemetry_hz = telemetry_hz or 2 * step_hz
        self.wind_model = WindModel(turbulence_height_m, seed)
        self.state = State()
        self.events: list[tuple[float, str]] = []       # (sim time, STATUSTEXT)
        self.rows: list[tuple] = []
        self.phase = "boot"
        self.heartbeat = True       # False = the link to the phone is lost
        self.params: dict[str, float] = {}
        self._acks: dict[int, int] = {}
        self._param_errors: set[str] = set()
        self._last_beat = self._last_wind = -math.inf
        self._wind_sent = (None, None, None)
        self._rc: dict[int, int] = {}
        self._next_t: float | None = None
        self.radio: PocketRadio | None = None   # there when the settings have an RC receiver on SERIAL6
        self._has_radio = bool(overrides) and overrides.get("SERIAL6_PROTOCOL") == 23
        self._proc = self._sock = self._lock = None

        if not Path(binary).exists():
            raise SitlError(f"{binary} not found; run sim/setup_ardupilot.sh first")
        if self.run_dir.exists():
            shutil.rmtree(self.run_dir)
        paths = vm.write_vehicle_files(self.vehicle, self.run_dir, overrides=overrides, prefix="run", **model)
        if overrides and overrides.get("SCR_ENABLE") == 1:
            # the real settings refuse to arm without the guard script: give SITL the same file
            (self.run_dir / "scripts").mkdir()
            for lua in sorted(Path(scripts).glob("*.lua")):
                shutil.copy(lua, self.run_dir / "scripts" / lua.name)
        try:
            self._launch(binary, paths, instance)
            for name in ("SCR_LD_CHECKSUM", "SCR_RUN_CHECKSUM"):    # the settings files keep only six digits
                if overrides and name in overrides:
                    self.set_param(name, overrides[name])
        except BaseException:
            self.close()
            raise

    # ------------------------------------------------------------ process and link
    def _launch(self, binary, paths, instance) -> None:
        self._lock = _InstanceLock(instance)
        self.instance = self._lock.index
        cmd = [str(binary), "--wipe", "--model", f"x:{paths['frame'].name}", "--speedup", str(self.speedup),
               "-I", str(self.instance), "--home", ",".join(str(x) for x in self.home),
               "--defaults", f"{paths['flight'].name},{paths['sitl'].name}"]
        self._log_path = self.run_dir / "sitl.log"
        with open(self._log_path, "wb") as log:
            self._proc = subprocess.Popen(cmd, cwd=self.run_dir, stdin=subprocess.DEVNULL, stdout=log,
                                          stderr=subprocess.STDOUT)
        self.radio = PocketRadio(5766 + 10 * self.instance) if self._has_radio else None
        self._mav = ml.MAVLink(self, srcSystem=255, srcComponent=190)
        self._mav.robust_parsing = True
        deadline = time.monotonic() + 20
        while True:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            # A small receive window makes SITL wait for us instead of running ahead.
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4096)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            try:
                sock.connect(("127.0.0.1", 5760 + 10 * self.instance))
                break
            except OSError:
                sock.close()
                if self._proc.poll() is not None or time.monotonic() > deadline:
                    raise SitlError(f"SITL did not start, see {self._log_path}") from None
                time.sleep(0.05)
        sock.settimeout(15)
        self._sock = sock
        while self.state.mode < 0:
            self._pump()
        fast, step = self.telemetry_hz, 1 / self.dt
        for msg_id, hz in ((ml.MAVLINK_MSG_ID_ATTITUDE, fast), (ml.MAVLINK_MSG_ID_LOCAL_POSITION_NED, fast),
                           (ml.MAVLINK_MSG_ID_SIM_STATE, fast), (ml.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, fast),
                           (ml.MAVLINK_MSG_ID_NAV_CONTROLLER_OUTPUT, step), (ml.MAVLINK_MSG_ID_BATTERY_STATUS, 5),
                           (ml.MAVLINK_MSG_ID_EKF_STATUS_REPORT, 5), (ml.MAVLINK_MSG_ID_SYS_STATUS, 2)):
            self.command(ml.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 1e6 / hz)
        text = self._log_path.read_text(errors="replace")
        if "Ignored unknown param" in text or "unknown param" in text.lower():
            bad = [ln for ln in text.splitlines() if "unknown param" in ln.lower()]
            raise SitlError("parameter names not known to this ArduPilot: " + "; ".join(bad))
        while self.state.t <= 0:
            self._pump()

    def write(self, data: bytes) -> None:       # called by the pymavlink encoder
        self._sock.sendall(data)

    def _pump(self) -> None:
        """Read whatever the simulator sent; blocks until there is something."""
        try:
            data = self._sock.recv(4096)
        except TimeoutError:
            raise SitlError(f"no data from SITL for 15 s, see {self._log_path}") from None
        except OSError as err:
            raise SitlError(f"link to SITL failed: {err}") from None
        if not data:
            raise SitlError(f"SITL closed the connection, see {self._log_path}")
        for msg in self._mav.parse_buffer(data) or ():
            handler = getattr(self, "_on_" + msg.get_type(), None)
            if handler:
                handler(msg)

    def _on_ATTITUDE(self, m) -> None:
        s = self.state
        s.t = m.time_boot_ms * 1e-3
        s.roll, s.pitch, s.yaw = m.roll, m.pitch, m.yaw
        s.rates = (m.rollspeed, m.pitchspeed, m.yawspeed)

    def _on_LOCAL_POSITION_NED(self, m) -> None:
        s = self.state
        s.n, s.e, s.d, s.vn, s.ve, s.vd = m.x, m.y, m.z, m.vx, m.vy, m.vz

    def _on_SIM_STATE(self, m) -> None:
        s, (lat0, lon0, alt0, _) = self.state, self.home
        s.t_n = (m.lat_int * 1e-7 - lat0) * M_PER_DEG
        s.t_e = (m.lon_int * 1e-7 - lon0) * M_PER_DEG * math.cos(math.radians(lat0))
        s.t_d = alt0 - m.alt
        s.t_vn, s.t_ve, s.t_vd = m.vn, m.ve, m.vd
        s.t_roll, s.t_pitch, s.t_yaw = m.roll, m.pitch, m.yaw
        s.t_acc = (m.xacc, m.yacc, m.zacc)

    def _on_SERVO_OUTPUT_RAW(self, m) -> None:
        lo = vm.PWM_MIN + vm.SPIN_MIN * (vm.PWM_MAX - vm.PWM_MIN)
        span = (vm.SPIN_MAX - vm.SPIN_MIN) * (vm.PWM_MAX - vm.PWM_MIN)
        self.state.motors = tuple(max(0.0, min(1.0, (p - lo) / span))
                                  for p in (m.servo1_raw, m.servo2_raw, m.servo3_raw, m.servo4_raw))

    def _on_NAV_CONTROLLER_OUTPUT(self, m) -> None:
        self.state.nav_roll, self.state.nav_pitch = m.nav_roll, m.nav_pitch

    def _on_BATTERY_STATUS(self, m) -> None:
        if m.id == 0:
            self.state.volts = sum(v for v in m.voltages if v != 65535) * 1e-3
            self.state.amps, self.state.used_mah = m.current_battery * 1e-2, float(m.current_consumed)

    def _on_EKF_STATUS_REPORT(self, m) -> None:
        self.state.ekf_flags = m.flags
        self.state.ekf_variance = max(m.velocity_variance, m.pos_horiz_variance, m.pos_vert_variance, m.compass_variance)

    def _on_SYS_STATUS(self, m) -> None:
        self._prearm_ok = bool(m.onboard_control_sensors_health & PREARM_OK)

    def _on_HEARTBEAT(self, m) -> None:
        if m.get_srcComponent() == 1:
            self.state.mode = m.custom_mode
            self.state.armed = bool(m.base_mode & ml.MAV_MODE_FLAG_SAFETY_ARMED)

    def _on_STATUSTEXT(self, m) -> None:
        self.events.append((self.state.t, m.text.strip("\x00 ")))

    def _on_COMMAND_ACK(self, m) -> None:
        self._acks[m.command] = m.result

    def _on_PARAM_VALUE(self, m) -> None:
        self.params[m.param_id] = m.param_value

    def _on_PARAM_ERROR(self, m) -> None:
        self._param_errors.add(m.param_id)

    # ------------------------------------------------------------ simulated time
    def step(self) -> State:
        """Advance one step of simulated time (1/step_hz) and return the new state."""
        if self._next_t is None:
            self._next_t = self.state.t
        self._next_t += self.dt
        while self.state.t < self._next_t - 1e-3:
            self._pump()
        if self.state.t > self._next_t + 5 * self.dt:       # after a pause in stepping, do not race to catch up
            self._next_t = self.state.t
        self._housekeeping()
        self._record()
        return self.state

    def run(self, duration: float, on_step: Callable[["Harness", State], object] | None = None,
            until: Callable[[State], bool] | None = None) -> bool:
        """Step for `duration` simulated seconds, calling on_step(harness, state) after every step.

        Stops early and returns True when on_step returns False or until(state) becomes true.
        """
        end = self.state.t + duration
        while self.state.t < end - 1e-3:
            s = self.step()
            if on_step is not None and on_step(self, s) is False:
                return True
            if until is not None and until(s):
                return True
        return False

    def _housekeeping(self) -> None:
        t = self.state.t
        if self.heartbeat and t - self._last_beat >= 0.999:
            self._last_beat = t
            self._mav.heartbeat_send(ml.MAV_TYPE_GCS, ml.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        if self.radio:
            self.radio.send(t)
        if self._rc:
            self._mav.rc_channels_override_send(1, 1, *(self._rc.get(c, 65535) for c in range(1, 9)))
        if t - self._last_wind >= 0.0499:
            self._last_wind = t
            self._send_wind(self.wind_model.velocity(t))

    def _send_wind(self, v: tuple[float, float, float]) -> None:
        self.state.wind = v
        speed = math.sqrt(sum(x * x for x in v))
        direction = math.degrees(math.atan2(-v[1], -v[0])) if speed > 1e-6 else self._wind_sent[1] or 0.0
        elevation = math.degrees(math.asin(max(-1.0, min(1.0, -v[2] / speed)))) if speed > 1e-6 else 0.0
        new = (speed, direction, elevation)
        for name, value, old in zip(("SIM_WIND_SPD", "SIM_WIND_DIR", "SIM_WIND_DIR_Z"), new, self._wind_sent):
            if old is None or abs(value - old) > 1e-3:
                self._param_set(name, value)
        self._wind_sent = new

    def _record(self) -> None:
        s, deg = self.state, math.degrees
        self.rows.append((s.t, self.phase, s.n, s.e, s.d, s.vn, s.ve, s.vd, deg(s.roll), deg(s.pitch), deg(s.yaw),
                          *map(deg, s.rates), s.t_n, s.t_e, s.t_d, s.t_vn, s.t_ve, s.t_vd, deg(s.t_roll), deg(s.t_pitch), deg(s.t_yaw),
                          *s.t_acc, *s.motors, s.nav_roll, s.nav_pitch, s.volts, s.amps, s.used_mah, *s.wind,
                          *s.setpoint, s.mode, int(s.armed), s.ekf_flags, s.ekf_variance))

    def column(self, *names: str, phase: str | None = None) -> list:
        """Logged values, one list per name (a single list for one name), optionally for one phase only."""
        rows = self.rows if phase is None else [r for r in self.rows if r[1] == phase]
        out = [[r[CSV_FIELDS.index(n)] for r in rows] for n in names]
        return out[0] if len(names) == 1 else out

    # ------------------------------------------------------------ commands
    def command(self, cmd: int, *args: float, timeout: float = 5.0, check: bool = True) -> int:
        """COMMAND_LONG with a wait for the acknowledgement; returns the MAV_RESULT."""
        self._acks.pop(cmd, None)
        self._mav.command_long_send(1, 1, cmd, 0, *(list(args) + [0.0] * (7 - len(args))))
        end = self.state.t + timeout
        while cmd not in self._acks:
            self._pump()
            if self.state.t > end:
                raise SitlError(f"command {cmd} not acknowledged")
        if check and self._acks[cmd] != ml.MAV_RESULT_ACCEPTED:
            raise SitlError(f"command {cmd} {args} rejected with result {self._acks[cmd]}; recent messages: "
                            f"{[e[1] for e in self.events[-4:]]}")
        return self._acks[cmd]

    def _param_set(self, name: str, value: float) -> None:
        self._mav.param_set_send(1, 1, name.encode(), float(value), ml.MAV_PARAM_TYPE_REAL32)

    def set_param(self, name: str, value: float) -> None:
        """Set a parameter and wait until ArduPilot confirms it."""
        self.params.pop(name, None)
        self._param_set(name, value)
        self._await_param(name)
        if abs(self.params[name] - value) > 1e-4 * max(1.0, abs(value)):
            raise SitlError(f"{name}: asked for {value}, got {self.params[name]}")

    def get_param(self, name: str) -> float:
        self.params.pop(name, None)
        self._mav.param_request_read_send(1, 1, name.encode(), -1)
        self._await_param(name)
        return self.params[name]

    def _await_param(self, name: str) -> None:
        self._param_errors.discard(name)
        end = self.state.t + 5
        while name not in self.params:
            self._pump()
            if name in self._param_errors or self.state.t > end:
                raise SitlError(f"parameter {name} does not exist or was refused")

    def set_mode(self, mode: int) -> None:
        self.command(ml.MAV_CMD_DO_SET_MODE, ml.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode)
        if not self.run(5, until=lambda s: s.mode == mode):
            raise SitlError(f"mode {mode} not entered")

    def wait_ready(self, timeout: float = 90) -> None:
        """Wait for the EKF, GPS and all pre-arm checks."""
        self._prearm_ok = False

        def ready(s: State) -> bool:
            return s.ekf_flags & EKF_GOOD == EKF_GOOD and not s.ekf_flags & EKF_CONST_POS and self._prearm_ok
        if not self.run(timeout, until=ready):
            raise SitlError(f"not ready to arm after {timeout:.0f} s: EKF flags {self.state.ekf_flags:#x}, "
                            f"{sorted({e[1] for e in self.events if 'rm' in e[1]})}")

    def arm(self) -> None:
        self.set_mode(GUIDED)
        self.command(ml.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        if not self.run(5, until=lambda s: s.armed):
            raise SitlError("vehicle did not arm")

    def takeoff(self, altitude: float, timeout: float = 60) -> None:
        self.command(ml.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, altitude)
        if not self.run(timeout, until=lambda s: abs(s.t_d + altitude) < 0.3 and abs(s.t_vd) < 0.2):
            raise SitlError(f"take-off to {altitude} m not completed, now at {-self.state.t_d:.1f} m")

    def send_velocity_yaw(self, vn: float, ve: float, vd: float, yaw: float | None = None,
                          yaw_rate: float | None = None) -> None:
        """GUIDED velocity setpoint in north/east/down m/s, with a heading [rad], a yaw rate [rad/s] or neither.

        ArduPilot stops the vehicle GUID_TIMEOUT (1 s) after the last setpoint, so send this from every step.
        """
        mask = 0x1C7 | (0x400 if yaw is None else 0) | (0x800 if yaw_rate is None else 0)
        self._mav.set_position_target_local_ned_send(
            int(self.state.t * 1000), 1, 1, ml.MAV_FRAME_LOCAL_NED, mask, 0, 0, 0, vn, ve, vd, 0, 0, 0,
            yaw or 0.0, yaw_rate or 0.0)
        self.state.setpoint = (vn, ve, vd, math.nan if yaw is None else yaw, math.nan if yaw_rate is None else yaw_rate)

    def send_attitude_thrust(self, roll: float, pitch: float, yaw: float, thrust: float) -> None:
        """GUIDED attitude [rad] and collective 0..1; needs GUID_OPTIONS bit 3 (value 8) for direct thrust."""
        cr, sr, cp, sp, cy, sy = (f(x / 2) for x in (roll, pitch, yaw) for f in (math.cos, math.sin))
        q = [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
             cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy]
        self._mav.set_attitude_target_send(int(self.state.t * 1000), 1, 1, 0b111, q, 0, 0, 0, thrust)

    def rc_override(self, **channels: int) -> None:
        """Hold RC channels at a PWM value, e.g. rc_override(ch3=1500) before LOITER; no arguments releases them."""
        if not channels:
            self._mav.rc_channels_override_send(1, 1, *([0] * 8))
        self._rc = {int(k[2:]): v for k, v in channels.items()}

    # ------------------------------------------------------------ wind
    def set_wind(self, speed: float, direction_from_deg: float | None = None, turbulence: float | None = None,
                 vertical: float | None = None) -> None:
        """Change the wind at any time.

        speed               mean horizontal wind [m/s]
        direction_from_deg  where it comes from, 0 = north, 90 = east
        turbulence          Dryden intensity, sigma of the horizontal gustiness / mean speed (0.1 calm air over open
                            ground, 0.2 normal, 0.3 behind trees or buildings)
        vertical            steady updraft [m/s]
        Arguments left out keep their value.
        """
        self.wind_model.set(speed, direction_from_deg, turbulence, vertical)

    def add_gust(self, peak: float, duration: float, delay: float = 0.0, direction_from_deg: float | None = None) -> None:
        """Schedule a 1-cosine gust that adds `peak` m/s to the wind, starting `delay` seconds from now."""
        self.wind_model.gusts.append(Gust(self.state.t + delay, duration, peak, direction_from_deg))

    # ------------------------------------------------------------ shutdown
    def write_csv(self, path: str | Path | None = None) -> Path:
        path = Path(path) if path else self.run_dir / "telemetry.csv"
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(CSV_FIELDS)
            w.writerows([f"{x:.5g}" if isinstance(x, float) and i else f"{x:.3f}" if isinstance(x, float) else x
                         for i, x in enumerate(r)] for r in self.rows)
        return path

    def close(self) -> None:
        """Stop SITL, release the ports and write telemetry.csv and events.txt. Safe to call twice."""
        if self.radio is not None:
            self.radio.close()
        if self._sock is not None:
            self._sock.close()
            self._sock = None
        if self._proc is not None:
            self._proc.terminate()
            try:
                self._proc.wait(3)
            except subprocess.TimeoutExpired:
                self._proc.kill()
                self._proc.wait()
            self._proc = None
            for junk in ("eeprom.bin", "terrain"):
                p = self.run_dir / junk
                shutil.rmtree(p) if p.is_dir() else p.unlink(missing_ok=True)
        if self._lock is not None:
            self._lock.release()
            self._lock = None
        if self.rows:
            self.write_csv()
            (self.run_dir / "events.txt").write_text("".join(f"{t:9.2f}  {text}\n" for t, text in self.events))

    def __enter__(self) -> "Harness":
        return self

    def __exit__(self, *exc) -> None:
        self.close()
