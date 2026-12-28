#!/usr/bin/env python3
"""Run the Dragon Link firmware logic on a PC, from Python.

This is a thin ctypes wrapper around the shared library that CMakeLists.txt in
the directory above builds from the same C files as the firmware. Time is always
passed in by the caller (milliseconds), so a test can run faster than real time.

    link = DragonLink("S")                    # settings of a new board: ring and LiDAR fitted
    link.phone(NUS_TX | STATUS | RANGES)      # a phone has subscribed
    link.from_fc(uart_bytes, now_ms)          # flight controller -> bridge
    link.from_phone(ble_bytes, now_ms)        # phone -> bridge
    link.grid(0, distances_mm, now_ms)        # 64 distances of the front sensor
    link.from_lidar(lidar_bytes, now_ms)      # the scanning LiDAR
    link.poll(now_ms)                         # at least every 10 ms
    uart_out = b"".join(link.to_fc())         # bridge -> flight controller
    for kind, data in link.to_phone(now_ms):  # bridge -> phone, one entry per
        ...                                   # Bluetooth notification

Disarmed, the bridge sends no obstacle messages unless everything that is fitted delivers. To test
with less, say so: link.config_write(OP_RING, bytes([0])), or change a Config and pass it in.

Run this file for a self-test:  python dragon_link.py [--library PATH]
The library is searched in $DRAGON_LINK_LIB and in the usual build directories.
"""
import ctypes as C
import os
import pathlib
import sys

NUS_TX, STATUS, RANGES, SCAN = 1, 2, 4, 8  # dl_chr_t
MM_NO_TARGET, MM_INVALID, MM_MASKED = 0xFFFF, 0xFFFE, 0xFFFD
(OP_NOP, OP_SAVE, OP_RANGING, OP_AIRFRAME, OP_MOUNT, OP_MASK, OP_LEARN, OP_RESTART, OP_WIFI,
 OP_LIDAR, OP_LIDAR_FILTER, OP_RING) = range(12)
LIDAR_NONE, LIDAR_AUTO, LIDAR_STL27L, LIDAR_LD19 = range(4)
MOUNT_ENABLED, MOUNT_FACES, MOUNT_UP, MOUNT_MIRROR, MOUNT_TURNED = 1, 2, 4, 8, 16
FLAGS = {
    0x0001: "FC_HEARD", 0x0002: "FC_ARMED", 0x0004: "PHONE_READY", 0x0008: "PAIRING_OPEN",
    0x0010: "RANGING_ON", 0x0020: "SENSOR_POWER", 0x0040: "SENSOR_FAULT", 0x0080: "SERVO_FAULT",
    0x0100: "WIFI_ON", 0x0200: "CONFIG_UNSAVED", 0x0400: "PRX_HELD", 0x0800: "LIDAR_OK",
    0x1000: "LIDAR_POWER", 0x2000: "LAPTOP_ID",
}


class _Struct(C.LittleEndianStructure):
    def as_dict(self):
        out = {}
        for name, *_ in self._fields_:
            value = getattr(self, name)
            out[name] = list(value) if isinstance(value, C.Array) else value
        return out

    def __repr__(self):
        return f"{type(self).__name__}({self.as_dict()})"


class Mount(_Struct):
    _fields_ = [(n, C.c_int16) for n in ("x_mm", "y_mm", "z_mm", "yaw_cdeg", "pitch_cdeg", "roll_cdeg")] + [
        ("flags", C.c_uint8), ("reserved", C.c_uint8), ("mask", C.c_uint8 * 8)]


class LidarSetup(_Struct):
    _fields_ = [("type", C.c_uint8), ("flags", C.c_uint8)] + [
        (n, C.c_int16) for n in ("x_mm", "y_mm", "z_mm", "yaw_cdeg")] + [
        ("min_mm", C.c_uint16), ("max_mm", C.c_uint16)] + [
        (n, C.c_uint8) for n in ("bright", "dark", "min_points", "turns")]


class Config(_Struct):
    _fields_ = [("airframe", C.c_uint8), ("ranging_on", C.c_uint8), ("rate_hz", C.c_uint8),
                ("ring", C.c_uint8), ("custom_layout", C.c_uint8), ("custom_lidar", C.c_uint8),
                ("min_mm", C.c_uint16), ("max_mm", C.c_uint16),
                ("mount", Mount * 8), ("lidar", LidarSetup)]


class Status(_Struct):
    _fields_ = [("version", C.c_uint8), ("fault_code", C.c_uint8), ("flags", C.c_uint16),
                ("uptime_ms", C.c_uint32)] + [
        (n, C.c_uint8) for n in ("sensors_fitted", "sensors_ok", "fc_sysid", "ranging_hz")] + [
        (n, C.c_uint16) for n in ("fc_age_ms", "phone_age_ms", "nearest_mm", "nearest_deg", "up_mm",
                                  "cycle_ms")] + [
        (n, C.c_uint32) for n in ("to_phone_frames", "to_fc_frames", "obstacle_frames",
                                  "telemetry_skipped", "important_lost", "to_fc_lost", "fc_rx_errors",
                                  "phone_rx_errors")] + [
        ("ble_payload", C.c_uint16), ("ble_interval", C.c_uint16)] + [
        (n, C.c_uint8) for n in ("ble_phy", "queue_percent", "last_cmd_seq", "last_cmd_result",
                                 "learn_state", "learn_percent")] + [
        ("servo_faults", C.c_uint16), ("lidar_type", C.c_uint8), ("lidar_reserved", C.c_uint8),
        ("lidar_turns", C.c_uint16), ("lidar_points", C.c_uint16), ("lidar_noise", C.c_uint16),
        ("lidar_errors", C.c_uint32)]

    @property
    def flag_names(self):
        return {name for bit, name in FLAGS.items() if self.flags & bit}


class Ranges(_Struct):
    _fields_ = [("sensor", C.c_uint8), ("reserved", C.c_uint8), ("cycle", C.c_uint16),
                ("time_ms", C.c_uint32), ("mm", C.c_uint16 * 64)]


class Scan(_Struct):
    """bin[n] looks n * bin_deg degrees clockwise from the nose; 5 cm steps, 0 = nothing."""
    _fields_ = [("version", C.c_uint8), ("flags", C.c_uint8), ("sequence", C.c_uint16),
                ("time_ms", C.c_uint32), ("turn_ms", C.c_uint16), ("bin_deg", C.c_uint8),
                ("count", C.c_uint8), ("bin", C.c_uint8 * 180)]

    @classmethod
    def parse(cls, data):
        return cls.from_buffer_copy(bytes(data).ljust(C.sizeof(cls), b"\0"))


class Info(_Struct):
    _fields_ = [(n, C.c_uint8) for n in ("version", "board", "airframe", "flags", "fw_major", "fw_minor",
                                         "fw_patch", "ranging_hz")] + [
        ("range_min_mm", C.c_uint16), ("range_max_mm", C.c_uint16), ("device_id", C.c_uint8 * 2),
        ("reserved", C.c_uint8 * 2), ("build", C.c_char * 16), ("sensors", Mount * 8),
        ("lidar", LidarSetup)]


class Vec3(_Struct):
    _fields_ = [("x", C.c_float), ("y", C.c_float), ("z", C.c_float)]


class Scene(_Struct):
    """face[layer][sector]: layer 0 = straight down .. 4 = straight up, sector 0 = nose, clockwise.
    level and lidar are per sector, see dl_scene_t in core/dl_ranging.h."""
    _fields_ = [("face", (Vec3 * 8) * 5), ("face_m", (C.c_float * 8) * 5), ("faces", C.c_uint8),
                ("level", Vec3 * 8), ("level_m", C.c_float * 8), ("lidar", Vec3 * 8),
                ("lidar_m", C.c_float * 8), ("up_m", C.c_float), ("nearest_m", C.c_float), ("nearest_deg", C.c_float)]


class _Identity(_Struct):
    _fields_ = [("board", C.c_uint8), ("wifi_supported", C.c_bool), ("lidar_always_on", C.c_bool),
                ("device_id", C.c_uint8 * 2), ("build", C.c_char * 16)]


class _Todo(_Struct):
    _fields_ = [("save_config", C.c_bool), ("wifi_change", C.c_bool), ("wifi_on", C.c_bool),
                ("restart_sensors", C.c_uint8)]


class LidarPort(_Struct):
    _fields_ = [("power", C.c_bool), ("baud", C.c_uint32)]


class Monitor(_Struct):
    _fields_ = [("passed", C.c_uint32), ("dropped", C.c_uint32), ("as_phone", C.c_bool)]


for _cls, _size in ((Mount, 22), (LidarSetup, 18), (Config, 204), (Status, 80), (Ranges, 136),
                    (Scan, 192), (Info, 226)):
    assert C.sizeof(_cls) == _size, _cls


def find_library():
    name = "libdragon_link" + (".dylib" if sys.platform == "darwin" else ".so")
    here = pathlib.Path(__file__).resolve().parent.parent
    places = [os.environ.get("DRAGON_LINK_LIB", "")]
    places += [here / "build" / name, pathlib.Path.home() / "build-link" / "host" / name]
    for p in places:
        if p and pathlib.Path(p).is_file():
            return str(p)
    raise FileNotFoundError(f"{name} not found: build it with cmake or set DRAGON_LINK_LIB")


def load_library(path=None):
    lib = C.CDLL(str(path or find_library()))
    ms = C.c_uint32
    size = C.c_size_t
    link = C.c_void_p
    for name, result, args in (
        ("dl_config_defaults", None, [C.POINTER(Config), C.c_uint8]),
        ("dl_config_valid", C.c_bool, [C.POINTER(Config)]),
        ("dl_link_size", size, []),
        ("dl_link_init", None, [link, C.POINTER(Config), C.POINTER(_Identity), C.c_void_p, ms]),
        ("dl_link_poll", None, [link, ms]),
        ("dl_link_from_fc", None, [link, C.c_char_p, size, ms]),
        ("dl_link_to_fc", size, [link, C.c_char_p, size]),
        ("dl_link_log_to_fc", None, [link, C.c_uint8, C.c_char_p]),
        ("dl_link_phone", None, [link, C.c_uint8]),
        ("dl_link_from_phone", None, [link, C.c_char_p, size, ms]),
        ("dl_link_to_phone", C.c_int, [link, ms, C.c_char_p, size, C.POINTER(size)]),
        ("dl_link_from_monitor", None, [link, C.c_char_p, size, ms]),
        ("dl_link_monitor", Monitor, [link, ms]),
        ("dl_link_config_write", C.c_uint8, [link, C.c_char_p, size, ms]),
        ("dl_link_get_status", None, [link, C.POINTER(Status), ms]),
        ("dl_link_get_info", None, [link, C.POINTER(Info)]),
        ("dl_link_get_config", None, [link, C.POINTER(Config)]),
        ("dl_link_get_scene", None, [link, C.POINTER(Scene)]),
        ("dl_link_take_todo", _Todo, [link]),
        ("dl_link_sensor_lost", None, [link, C.c_uint8]),
        ("dl_link_from_lidar", None, [link, C.c_char_p, size, ms]),
        ("dl_link_lidar_port", LidarPort, [link]),
        ("dl_link_grid", None, [link, C.c_uint8, C.c_int16 * 64, C.c_uint8 * 64, C.c_uint8 * 64, ms]),
    ):
        fn = getattr(lib, name)
        fn.restype = result
        fn.argtypes = args
    return lib


class DragonLink:
    """One bridge. All times are milliseconds from any starting point; they may wrap."""

    def __init__(self, airframe="S", now_ms=0, library=None, config=None):
        self.lib = load_library(library)
        if config is None:
            config = Config()
            self.lib.dl_config_defaults(C.byref(config), ord(airframe))
        if not self.lib.dl_config_valid(C.byref(config)):
            raise ValueError("impossible settings")
        identity = _Identity(255, True, False, (C.c_uint8 * 2)(0, 1), b"python")
        self._mem = C.create_string_buffer(self.lib.dl_link_size() + 16)
        self._l = C.c_void_p((C.addressof(self._mem) + 15) & ~15)
        self._out = C.create_string_buffer(600)
        self.lib.dl_link_init(self._l, C.byref(config), C.byref(identity), None, self._t(now_ms))

    @staticmethod
    def _t(now_ms):
        return int(now_ms) & 0xFFFFFFFF

    def poll(self, now_ms):
        self.lib.dl_link_poll(self._l, self._t(now_ms))

    def from_fc(self, data, now_ms):
        self.lib.dl_link_from_fc(self._l, bytes(data), len(data), self._t(now_ms))

    def to_fc(self, limit=1000):
        """Frames waiting for the UART, oldest first, one bytes object per frame."""
        frames = []
        while len(frames) < limit:
            n = self.lib.dl_link_to_fc(self._l, self._out, 600)
            if n == 0:
                break
            frames.append(self._out.raw[:n])
        return frames

    def phone(self, subscribed):
        """Which notifications the phone wants (NUS_TX | STATUS | RANGES | SCAN); 0 = no phone."""
        self.lib.dl_link_phone(self._l, subscribed)

    def from_phone(self, data, now_ms):
        self.lib.dl_link_from_phone(self._l, bytes(data), len(data), self._t(now_ms))

    def to_phone(self, now_ms, payload=182, limit=1000):
        """Notifications due now as (NUS_TX, STATUS, RANGES or SCAN, bytes). Use `limit`
        to imitate a slow radio."""
        out = []
        n = C.c_size_t()
        while len(out) < limit:
            kind = self.lib.dl_link_to_phone(self._l, self._t(now_ms), self._out, payload, C.byref(n))
            if kind == 0:
                break
            out.append((kind, self._out.raw[:n.value]))
        return out

    def from_monitor(self, data, now_ms):
        """One datagram from a laptop on the Wi-Fi link."""
        self.lib.dl_link_from_monitor(self._l, bytes(data), len(data), self._t(now_ms))

    def monitor(self, now_ms):
        return self.lib.dl_link_monitor(self._l, self._t(now_ms))

    def log_to_fc(self, text, severity=6):
        self.lib.dl_link_log_to_fc(self._l, severity, text.encode())

    def grid(self, sensor, mm, now_ms, status=None, targets=None):
        """One sensor's 64 distances in mm, zone order as ST's driver returns them. Without
        `status` and `targets`, a distance <= 0 means "nothing seen" and others are valid."""
        mm = [int(v) for v in mm]
        status = [5 if v > 0 else 255 for v in mm] if status is None else [int(v) for v in status]
        targets = [int(v > 0) for v in mm] if targets is None else [int(v) for v in targets]
        self.lib.dl_link_grid(self._l, sensor, (C.c_int16 * 64)(*mm), (C.c_uint8 * 64)(*status),
                              (C.c_uint8 * 64)(*targets), self._t(now_ms))

    def sensor_lost(self, sensor):
        self.lib.dl_link_sensor_lost(self._l, sensor)

    def from_lidar(self, data, now_ms):
        self.lib.dl_link_from_lidar(self._l, bytes(data), len(data), self._t(now_ms))

    def lidar_port(self):
        """What the board does with the LiDAR: .power = its 5 V are on, .baud = it listens at this
        data rate. Changes only in poll()."""
        return self.lib.dl_link_lidar_port(self._l)

    def config_write(self, opcode, payload=b"", now_ms=0, seq=0, save=False):
        """Returns 0 or the DL_RESULT_ error code."""
        cmd = bytes((opcode, seq, int(save), len(payload))) + payload
        return self.lib.dl_link_config_write(self._l, cmd, len(cmd), self._t(now_ms))

    def take_todo(self):
        return self.lib.dl_link_take_todo(self._l)

    def _get(self, cls, fn, *args):
        out = cls()
        fn(self._l, C.byref(out), *args)
        return out

    def status(self, now_ms):
        return self._get(Status, self.lib.dl_link_get_status, self._t(now_ms))

    def info(self):
        return self._get(Info, self.lib.dl_link_get_info)

    def config(self):
        return self._get(Config, self.lib.dl_link_get_config)

    def scene(self):
        return self._get(Scene, self.lib.dl_link_get_scene)


# ---- self-test ----------------------------------------------------------------------------------

def _self_test(library):
    import math
    import random
    import struct

    from pymavlink.dialects.v20 import ardupilotmega as mav

    def parse(data):
        return mav.MAVLink(None).parse_buffer(bytes(data)) or []

    checks = 0

    def check(condition):
        nonlocal checks
        checks += 1
        assert condition

    rng = random.Random(1)
    fc = mav.MAVLink(None, srcSystem=1, srcComponent=1)
    phone = mav.MAVLink(None, srcSystem=255, srcComponent=190)

    def ring_only(airframe):
        config = Config()
        load_library(library).dl_config_defaults(C.byref(config), ord(airframe))
        config.lidar.type = LIDAR_NONE
        return DragonLink(config=config, library=library)

    for _ in range(30):
        link = ring_only("S")
        link.phone(NUS_TX)
        now = 0

        # flight controller -> phone, in random pieces, nothing may be lost or reordered
        stream = b""
        for i in range(60):
            if i % 3 == 0:
                stream += fc.command_ack_encode(rng.randrange(1000), rng.randrange(5)).pack(fc)
            elif i % 3 == 1:
                stream += fc.statustext_encode(6, b"x" * rng.randrange(1, 50)).pack(fc)
            else:
                stream += fc.param_value_encode(b"P%d" % i, rng.random(), 9, 60, i).pack(fc)
        received = b""
        payload = rng.randrange(20, 245)
        at = 0
        while at < len(stream):
            n = rng.randrange(1, 90)
            link.from_fc(stream[at:at + n], now)
            at += n
            now += 5
            for kind, data in link.to_phone(now, payload):
                check(kind == NUS_TX and len(data) <= payload)
                received += data
        received += b"".join(d for _, d in link.to_phone(now + 10, payload))
        check(received == stream)

        # phone -> flight controller, with the bridge's own frames in between
        sent = [phone.command_long_encode(1, 1, 400 + i, 0, *[rng.random()] * 7).pack(phone)
                for i in range(40)]
        stream = b"".join(sent)
        uart = b""
        at = 0
        while at < len(stream):
            n = rng.randrange(1, 180)
            link.from_phone(stream[at:at + n], now)
            at += n
            now += 40
            for s in range(7):
                link.grid(s, [1500] * 64, now)
            link.poll(now)
            for frame in link.to_fc():
                check(len(parse(frame)) == 1)
                uart += frame
        messages = parse(uart)
        check([m.get_msgbuf() for m in messages if m.get_srcSystem() == 255] == sent)
        own = [m for m in messages if m.get_srcSystem() != 255]
        check({m.get_type() for m in own} == {"HEARTBEAT", "OBSTACLE_DISTANCE_3D", "DISTANCE_SENSOR"})
        check(all((m.get_srcSystem(), m.get_srcComponent()) == (1, 196) for m in own))
        for m in own:  # pymavlink builds the very same bytes
            again = mav.MAVLink(None, srcSystem=1, srcComponent=196)
            again.seq = m.get_seq()
            check(type(m)(*[getattr(m, f) for f in m.get_fieldnames()]).pack(again) == m.get_msgbuf())

    # grids for the phone, settings, status
    link = ring_only("L")
    link.phone(RANGES | STATUS)
    link.from_fc(fc.heartbeat_encode(2, 3, 1, 0, 4).pack(fc), 1000)
    for s in range(7):
        link.grid(s, [0, -5, 50] + [1000 + s] * 61, 1000)
    link.poll(1000)
    notes = link.to_phone(1000)
    check([k for k, _ in notes] == [STATUS] + [RANGES] * 7)
    grids = [Ranges.from_buffer_copy(d) for k, d in notes if k == RANGES]
    check([g.sensor for g in grids] == list(range(7)))
    check(all(list(g.mm[:4]) == [MM_NO_TARGET, MM_NO_TARGET, MM_INVALID, 1000 + g.sensor] for g in grids))
    status = Status.from_buffer_copy(notes[0][1])
    check(status.sensors_ok == 0x7F and {"FC_HEARD", "RANGING_ON"} <= status.flag_names)
    check(link.config_write(OP_MASK, bytes([2, 0] + [255] * 8), now_ms=1000, seq=9) == 0)
    check(list(link.info().sensors[2].mask) == [255] * 8 and link.status(1000).last_cmd_seq == 9)
    check(link.config_write(OP_MASK, bytes([9, 0] + [255] * 8)) == 3)
    check(link.info().airframe == ord("L") and link.info().build == b"python")
    check(abs(link.scene().nearest_m - 1.14) < 0.01 and link.scene().up_m > 1.0)   # ahead: 0.137 + 1.000

    # no ring, only the scanning LiDAR: a wall 4 m ahead between -30 and +30 degrees, sent as an
    # LD19 would
    link = DragonLink("L", library=library)
    link.phone(SCAN | RANGES)
    check(link.status(0).sensors_fitted == 0x7F and link.info().lidar.type == LIDAR_AUTO)
    check(link.config_write(OP_RING, bytes([0])) == 0)
    check(link.status(0).sensors_fitted == 0 and not any(m.flags & MOUNT_ENABLED for m in link.info().sensors))
    check(link.config_write(OP_LIDAR, struct.pack("<BB4h", LIDAR_AUTO, 0, 0, 0, -60, 0)) == 0)
    boot = 0
    while not (link.lidar_port().power and link.lidar_port().baud == 230400):
        link.poll(boot)
        boot += 10
    check(2000 <= boot <= 2520)     # on after two seconds, then half a second at 921600 baud
    for packet in range(38 * 6):
        start = packet * 9.6
        body = struct.pack("<BBHH", 0x54, 0x2C, 3600, round(start * 100) % 36000)
        for i in range(12):
            deg = (start + i * 0.8 + 180) % 360 - 180
            seen = abs(deg) <= 30
            body += struct.pack("<HB", round(4000 / math.cos(math.radians(deg))) if seen else 0, 200 * seen)
        body += struct.pack("<HH", round((start + 8.8) * 100) % 36000, packet * 8 // 3 % 30000)
        crc = 0
        for byte in body:
            crc ^= byte
            for _ in range(8):
                crc = (crc << 1 ^ (0x4D if crc & 0x80 else 0)) & 0xFF
        link.from_lidar(body + bytes([crc]), boot + packet * 8 // 3)
    now = boot + packet * 8 // 3
    for s in range(7):
        link.grid(s, [0] * 64, now)
    link.poll(now)
    notes = link.to_phone(now, 244)
    check([k for k, _ in notes] == [SCAN] and len(notes[0][1]) == 192)
    check(link.lidar_port().power and "LIDAR_POWER" in link.status(now).flag_names)
    scan = Scan.parse(notes[0][1])
    check(scan.bin_deg == 2 and scan.count == 180 and 79 <= scan.bin[0] <= 80)
    check(sum(b != 0 for b in scan.bin) in (30, 31, 32) and scan.bin[14] and scan.bin[166])
    check(link.status(now).lidar_type == LIDAR_LD19 and link.status(now).lidar_turns == 1000)
    check(link.info().lidar.max_mm == 12000 and link.info().lidar.z_mm == -60)
    lidar_points = [round(m, 2) for m in link.scene().lidar_m]
    check(lidar_points[0] == 4.0 and lidar_points[2:7] == [0] * 5)
    sent = [m for frame in link.to_fc() for m in parse(frame) if m.get_type() == "OBSTACLE_DISTANCE_3D"]
    check(len(sent) == 4 and abs(sent[0].x - 4.0) < 0.01 and sent[0].max_distance > 12)
    print(f"dragon_link.py: {checks} checks, 0 failed")


if __name__ == "__main__":
    import argparse

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--library")
    _self_test(ap.parse_args().library)
