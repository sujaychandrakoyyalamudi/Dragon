"""ctypes binding of the Dragon autonomy core (include/dragon_core.h).

    import dragon_core as dc
    core = dc.Core(dc.vehicle_config(dc.VEHICLE_L))
    core.set_vehicle(t=0.0, pos=(0, 0, -5), vel=(0, 0, 0), roll=0, pitch=0, yaw=0, armed=1, guided=1)
    command = core.step(0.05)

The structs mirror the header field by field.  Sizes are checked against the library when it is
loaded, names and order against the header in tests/test_binding.py.
"""
from __future__ import annotations

import ctypes as C
import os
from pathlib import Path

ABI_VERSION = 3
NAN = float("nan")

AZ_WORLD, AZ_COURSE, AZ_FREE = 0, 1, 2
IDLE, TRACKING, COASTING, SEARCHING, LOST = range(5)
STATUS = ("IDLE", "TRACKING", "COASTING", "SEARCHING", "LOST")
VEHICLE_S, VEHICLE_L = 0, 1
LIMITS = ("MIN_DISTANCE", "MAX_DISTANCE", "HEIGHT", "CEILING", "GEOFENCE", "SPEED", "ACCEL", "YAW_RATE", "CAM_RANGE", "GROUND",
          "OBSTACLE", "TILT", "CAREFUL_CEILING", "CAREFUL_SINK", "NOD", "BYSTANDER")
EVT_ITEM_CHANGED, EVT_PLAN_DONE, EVT_ARRIVED, EVT_RETURN_FAILED, EVT_BLOCKED, EVT_WIND_LIMIT, EVT_RANGEFINDER = (1 << i for i in range(7))
FRAME_NED, FRAME_BODY, FRAME_CAMERA = range(3)
MODE_SHOT, MODE_PLAN, MODE_RETURN, MODE_HOLD = range(4)
ITEM_SHOT, ITEM_PATH, ITEM_WAIT, ITEM_RETURN = range(4)
AIM_SUBJECT, AIM_POINT, AIM_AHEAD = range(3)
PATH_WORLD, PATH_SUBJECT = range(2)
RET_IDLE, RET_DIRECT, RET_TRAIL, RET_SEARCH, RET_ARRIVED, RET_FAILED = range(6)
OBS_SOURCES, PLAN_MAX_ITEMS, PLAN_MAX_POINTS = 4, 64, 512
CUT_LEFT, CUT_TOP, CUT_RIGHT, CUT_BOTTOM = 1, 2, 4, 8


class Struct(C.Structure):
    def __repr__(self):
        return f"{type(self).__name__}({', '.join(f'{n}={getattr(self, n)!r}' for n, _ in self._fields_)})"


def _doubles(names):
    return [(n, C.c_double) for n in names.split()]


class Vec3(Struct):
    _fields_ = _doubles("x y z")

    def __iter__(self):
        return iter((self.x, self.y, self.z))


class VehicleState(Struct):
    _fields_ = [("t", C.c_double), ("pos", Vec3), ("vel", Vec3), *_doubles("roll pitch yaw agl"), ("armed", C.c_int32), ("guided", C.c_int32)]


class CameraAttitude(Struct):
    _fields_ = _doubles("t elevation roll yaw")


class Detection(Struct):
    _fields_ = [*_doubles("xn_min yn_min xn_max yn_max confidence appearance range_m range_sigma_m"), ("truncated", C.c_int32)]


class Shot(Struct):
    _fields_ = [("azimuth_ref", C.c_int32), ("hold_position", C.c_int32),
                *_doubles("distance height azimuth distance_rate height_rate azimuth_rate duration frame_x frame_y")]


class Limits(Struct):
    _fields_ = _doubles("min_distance max_distance min_height max_height max_alt_above_home max_radius_from_home max_speed_xy "
                        "max_speed_up max_speed_down min_agl max_accel max_accel_z max_yaw_rate cam_elevation_min cam_elevation_max "
                        "max_cam_rate max_tilt")


class Config(Struct):
    _fields_ = [*_doubles("subject_height subject_height_sigma subject_accel_sigma bearing_sigma size_sigma_rel gate_sigma "
                          "appearance_min coast_time lost_time pos_gain vel_feedforward yaw_gain cam_gain course_min_speed"),
                ("limits", Limits),
                *_doubles("vehicle_radius obstacle_margin obstacle_radius obstacle_self_radius obstacle_memory obstacle_brake obstacle_ground "
                          "sense_range depth_range depth_half_fov return_distance return_height return_speed search_time stuck_time scan_range obstacle_react"),
                ("careful", C.c_int32), ("careful_ceiling", C.c_double), ("scan_height", C.c_double), ("scan_lean", C.c_double)]


class Subject(Struct):
    _fields_ = [("t", C.c_double), ("status", C.c_int32), ("pos", Vec3), ("vel", Vec3), *_doubles("pos_sigma range course time_since_seen")]


class Command(Struct):
    _fields_ = [("t", C.c_double), ("valid", C.c_int32), ("vel", Vec3), *_doubles("yaw_rate cam_elevation cam_rate"),
                ("limit_flags", C.c_uint32), *_doubles("pred_xn pred_yn"), ("mode", C.c_int32), ("events", C.c_int32)]


class Obstacle(Struct):
    _fields_ = [("pos", Vec3), ("radius", C.c_double)]


class PlanItem(Struct):
    _fields_ = [("kind", C.c_int32), ("tag", C.c_int32), ("shot", Shot), ("duration", C.c_double), ("path_first", C.c_int32),
                ("path_count", C.c_int32), ("path_frame", C.c_int32), ("speed", C.c_double), ("aim", C.c_int32), ("aim_point", Vec3)]


class MissionStatus(Struct):
    _fields_ = [("mode", C.c_int32), ("item", C.c_int32), ("tag", C.c_int32), *_doubles("item_elapsed item_progress"),
                ("return_phase", C.c_int32), ("return_eta", C.c_double), ("home_valid", C.c_int32), ("home_point", Vec3),
                ("obstacle_count", C.c_int32), ("nearest_obstacle", C.c_double)]


STRUCTS = (Vec3, VehicleState, CameraAttitude, Detection, Shot, Limits, Config, Subject, Command, Obstacle, PlanItem, MissionStatus)  # header order


def _find() -> Path:
    if "DRAGON_CORE_LIB" in os.environ:
        return Path(os.environ["DRAGON_CORE_LIB"])
    root = Path(__file__).resolve().parent.parent
    for name in ("libdragon_core.so", "libdragon_core.dylib"):
        if (root / "build" / name).exists():
            return root / "build" / name
    raise FileNotFoundError(f"build the library first: cmake -S {root} -B {root}/build && cmake --build {root}/build")


def load(path: str | Path | None = None) -> C.CDLL:
    lib = C.CDLL(str(path or _find()))
    p = C.c_void_p
    det = C.POINTER(Detection)
    for name, result, args in (
            ("dr_abi_version", C.c_uint32, []), ("dr_abi_struct_size", C.c_uint32, [C.c_int32]),
            ("dr_vehicle_config", Config, [C.c_int32]), ("dr_default_config", Config, []),
            ("dr_core_create", p, [C.POINTER(Config)]), ("dr_core_destroy", None, [p]),
            ("dr_core_set_config", None, [p, C.POINTER(Config)]),
            ("dr_core_set_vehicle", None, [p, C.POINTER(VehicleState)]), ("dr_core_set_camera", None, [p, C.POINTER(CameraAttitude)]),
            ("dr_core_lock", C.c_int32, [p, C.c_double, det, C.c_int32, C.c_int32]),
            ("dr_core_frame", C.c_int32, [p, C.c_double, det, C.c_int32]),
            ("dr_core_set_shot", None, [p, C.c_double, C.POINTER(Shot)]),
            ("dr_core_step", Command, [p, C.c_double]), ("dr_core_subject", Subject, [p]),
            ("dr_core_obstacles", None, [p, C.c_int32, C.c_int32, C.c_double, p, C.c_int32]),
            ("dr_core_set_mode", None, [p, C.c_int32]),
            ("dr_core_set_plan", C.c_int32, [p, C.POINTER(PlanItem), C.c_int32, C.POINTER(Vec3), C.c_int32]),
            ("dr_core_plan_start", None, [p, C.c_double]), ("dr_core_plan_next", None, [p]),
            ("dr_core_mission", None, [p, C.POINTER(MissionStatus)])):
        f = getattr(lib, name)
        f.restype, f.argtypes = result, args
    if lib.dr_abi_version() != ABI_VERSION:
        raise ImportError(f"library has ABI {lib.dr_abi_version()}, binding has {ABI_VERSION}")
    for i, s in enumerate((*STRUCTS, None)):
        if lib.dr_abi_struct_size(i) != (C.sizeof(s) if s else 0):
            raise ImportError(f"size of struct {i} ({s.__name__ if s else 'none expected'}) differs: library {lib.dr_abi_struct_size(i)}")
    return lib


_lib: C.CDLL | None = None


def lib() -> C.CDLL:
    global _lib
    if _lib is None:
        _lib = load()
    return _lib


def vehicle_config(vehicle: int = VEHICLE_S) -> Config:
    return lib().dr_vehicle_config(vehicle)


def shot(azimuth_ref=AZ_FREE, *, hold=0, distance=NAN, height=NAN, azimuth=NAN, distance_rate=0.0, height_rate=0.0, azimuth_rate=0.0,
         duration=0.0, frame_x=0.0, frame_y=0.0) -> Shot:
    return Shot(azimuth_ref, hold, distance, height, azimuth, distance_rate, height_rate, azimuth_rate, duration, frame_x, frame_y)


def detection(x0, y0, x1, y1, confidence=0.9, appearance=NAN, range_m=NAN, range_sigma_m=NAN, truncated=0) -> Detection:
    return Detection(x0, y0, x1, y1, confidence, appearance, range_m, range_sigma_m, truncated)


def item(kind=ITEM_SHOT, shot=None, tag=0, duration=0.0, path_first=0, path_count=0, path_frame=PATH_WORLD, speed=0.0, aim=AIM_SUBJECT,
         aim_point=(0, 0, 0)) -> PlanItem:
    return PlanItem(kind, tag, shot or Shot(), duration, path_first, path_count, path_frame, speed, aim, Vec3(*aim_point))


class Core:
    def __init__(self, config: Config | None = None):
        self._lib = lib()
        self._c = self._lib.dr_core_create(C.byref(config) if config is not None else None)
        if not self._c:
            raise MemoryError("dr_core_create")

    def __del__(self):
        if getattr(self, "_c", None):
            self._lib.dr_core_destroy(self._c)
            self._c = None

    def set_config(self, config: Config) -> None:
        self._lib.dr_core_set_config(self._c, C.byref(config))

    def set_vehicle(self, t, pos, vel, roll, pitch, yaw, agl=NAN, armed=1, guided=1) -> None:
        self._lib.dr_core_set_vehicle(self._c, C.byref(VehicleState(t, Vec3(*pos), Vec3(*vel), roll, pitch, yaw, agl, armed, guided)))

    def set_camera(self, t, elevation, roll=0.0, yaw=NAN) -> None:
        self._lib.dr_core_set_camera(self._c, C.byref(CameraAttitude(t, elevation, roll, yaw)))

    def lock(self, t, detections, index) -> int:
        return self._lib.dr_core_lock(self._c, t, (Detection * len(detections))(*detections), len(detections), index)

    def frame(self, t, detections) -> int:
        return self._lib.dr_core_frame(self._c, t, (Detection * len(detections))(*detections), len(detections))

    def set_shot(self, t, s: Shot) -> None:
        self._lib.dr_core_set_shot(self._c, t, C.byref(s))

    def step(self, t) -> Command:
        return self._lib.dr_core_step(self._c, t)

    def subject(self) -> Subject:
        return self._lib.dr_core_subject(self._c)

    def obstacles(self, source, frame, t, points) -> None:
        """points: C-contiguous float64 array of shape (n, 4) with x, y, z, radius, or a sequence of such rows."""
        if hasattr(points, "ctypes"):
            assert points.dtype == "float64" and points.flags.c_contiguous and points.shape[1:] == (4,), points.shape
            data, n = points.ctypes.data, len(points)
        else:
            data, n = (Obstacle * len(points))(*(Obstacle(Vec3(*p[:3]), p[3]) for p in points)), len(points)
        self._lib.dr_core_obstacles(self._c, source, frame, t, data, n)

    def set_mode(self, mode) -> None:
        self._lib.dr_core_set_mode(self._c, mode)

    def set_plan(self, items, path=()) -> int:
        return self._lib.dr_core_set_plan(self._c, (PlanItem * len(items))(*items), len(items), (Vec3 * len(path))(*(Vec3(*p) for p in path)), len(path))

    def plan_start(self, t) -> None:
        self._lib.dr_core_plan_start(self._c, t)

    def plan_next(self) -> None:
        self._lib.dr_core_plan_next(self._c)

    def mission(self) -> MissionStatus:
        out = MissionStatus()
        self._lib.dr_core_mission(self._c, C.byref(out))
        return out
