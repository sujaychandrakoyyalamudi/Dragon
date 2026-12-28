"""Compares python/dragon_core.py with the header, name by name, and flies a few steps through it."""
import ctypes
import math
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "python"))
import dragon_core as dc  # noqa: E402


def header_structs(text):
    """{C name: [(field name, C type), ...]} in the order of the header."""
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    out = {}
    for body, name in re.findall(r"typedef struct \{(.*?)\} (\w+);", text, flags=re.S):
        fields = []
        for line in filter(None, (s.strip() for s in body.split(";"))):
            kind, names = line.split(None, 1)
            fields += [(n.strip(), kind) for n in names.split(",")]
        out[name] = fields
    return out, text


def main():
    structs, text = header_structs((ROOT / "include" / "dragon_core.h").read_text())
    types = {"double": ctypes.c_double, "int32_t": ctypes.c_int32, "uint32_t": ctypes.c_uint32}
    assert len(structs) == len(dc.STRUCTS), (list(structs), [s.__name__ for s in dc.STRUCTS])
    for (name, fields), py in zip(structs.items(), dc.STRUCTS):
        assert name == "dr_" + re.sub(r"(?<!^)(?=[A-Z])", "_", py.__name__).lower(), (name, py.__name__)
        assert [(n, types[k]) for n, k in fields] == list(py._fields_), f"{name}: {fields} != {py._fields_}"
        types[name] = py
    for c, value in re.findall(r"\b(DR_[A-Z0-9_]+)\s*=\s*(1 << \d+|\d+)", text) + [("DR_ABI_VERSION", re.search(r"DR_CORE_ABI_VERSION (\d+)", text)[1])]:
        n = c[3:]
        if n.startswith("LIM_"):
            assert 1 << dc.LIMITS.index(n[4:]) == eval(value), c
        elif n.startswith("TRACK_"):
            assert dc.STATUS[int(value)] == n[6:] and getattr(dc, n[6:]) == int(value), c
        else:
            assert getattr(dc, n) == eval(value), c

    core = dc.Core(dc.vehicle_config(dc.VEHICLE_L))
    lock = -1
    for i in range(200):
        t = 0.05 * i
        core.set_vehicle(t, (0, 0, -5), (0, 0, 0), 0, 0, 0)
        core.set_camera(t, -0.3)
        d = [dc.detection(-0.03, -0.07, 0.03, 0.06)]
        lock = core.frame(t, d) if i else core.lock(t, d, 0)
        assert lock == 0
        command = core.step(t)
        assert command.valid == 1 and all(math.isfinite(x) for x in command.vel)
    assert core.subject().status == dc.TRACKING
    print(f"binding matches the header: {len(structs)} structs, {sum(map(len, structs.values()))} fields")


if __name__ == "__main__":
    main()
