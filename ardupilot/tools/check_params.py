#!/usr/bin/env python3
"""Check Dragon parameter files against ArduPilot's own parameter list.

    python3 tools/check_params.py                 # check params/*.parm
    python3 tools/check_params.py --refresh apm.pdef.json
                                                  # rebuild tools/param_meta.json

apm.pdef.json comes from an ArduPilot checkout of the version being flown:
    python3 Tools/autotest/param_metadata/param_parse.py --vehicle ArduCopter --format json

Checks: the name exists in that version; a value with a documented range lies
inside it; a value with a documented list of choices is one of them; a bitmask
uses only documented bits. Exit status 1 on any error. In the generated tuning
files (15_*) a value outside the documented range is only a warning: computed
gains for small airframes can lie outside the range ArduPilot documents as
typical, and ArduPilot does not clamp them.
"""
import glob
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
META = os.path.join(HERE, "param_meta.json")
PARAMS = os.path.join(HERE, "..", "params")


def read_parm(path):
    out = []
    with open(path) as f:
        for n, line in enumerate(f, 1):
            line = line.split("#", 1)[0].strip()
            if not line:
                continue
            parts = line.replace(",", " ").split()
            if len(parts) != 2:
                raise SystemExit(f"{path}:{n}: expected NAME,VALUE")
            out.append((n, parts[0], float(parts[1])))
    return out


def flatten(pdef):
    names = {}
    for group in pdef.values():
        if isinstance(group, dict):
            for name, meta in group.items():
                if isinstance(meta, dict):
                    names[name] = meta
    return names


def refresh(pdef_path):
    names = flatten(json.load(open(pdef_path)))
    used = set()
    for path in glob.glob(os.path.join(PARAMS, "*.parm")):
        used.update(name for _, name, _ in read_parm(path))
    meta = {"_all_names": sorted(names)}
    for name in sorted(used):
        m = names.get(name)
        if m is None:
            continue
        entry = {"title": m.get("DisplayName", "")}
        if "Range" in m:
            entry["range"] = [float(m["Range"]["low"]), float(m["Range"]["high"])]
        if "Values" in m:
            entry["values"] = sorted(float(k) for k in m["Values"])
        if "Bitmask" in m:
            entry["bits"] = sorted(int(k) for k in m["Bitmask"])
        if "Units" in m:
            entry["units"] = m["Units"]
        meta[name] = entry
    json.dump(meta, open(META, "w"), indent=0, sort_keys=True)
    print(f"wrote {META}: {len(names)} names, {len(meta) - 1} detailed")


def check():
    meta = json.load(open(META))
    all_names = set(meta["_all_names"])
    errors = 0
    count = 0
    for path in sorted(glob.glob(os.path.join(PARAMS, "*.parm"))):
        soft = os.path.basename(path).startswith("15_")
        seen = set()
        for n, name, value in read_parm(path):
            count += 1
            where = f"{os.path.basename(path)}:{n}: {name}"
            if name in seen:
                print(f"ERROR {where} set twice in one file")
                errors += 1
            seen.add(name)
            if name not in all_names:
                print(f"ERROR {where} is not a parameter of this ArduCopter version")
                errors += 1
                continue
            m = meta.get(name)
            if m is None:
                print(f"ERROR {where} has no detail in param_meta.json (run --refresh)")
                errors += 1
                continue
            if "bits" in m:
                iv = int(value)
                bad = [b for b in range(32) if iv >= 0 and (iv >> b) & 1 and b not in m["bits"]]
                if iv != value or bad:
                    print(f"ERROR {where} = {value}: undocumented bits {bad}")
                    errors += 1
            elif "values" in m and "range" not in m:
                if value not in m["values"]:
                    print(f"ERROR {where} = {value}: not one of {m['values']}")
                    errors += 1
            elif "range" in m:
                lo, hi = m["range"]
                if not lo <= value <= hi:
                    if soft:
                        print(f"WARN  {where} = {value}: outside the documented {lo} .. {hi}")
                    else:
                        print(f"ERROR {where} = {value}: outside {lo} .. {hi}")
                        errors += 1
    print(f"{count} settings checked, {errors} error(s)")
    return errors


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "--refresh":
        refresh(sys.argv[2])
    else:
        import reserve              # the battery levels must fit the fence (reserve.py)
        errors = check()
        sys.argv.append("--check")
        sys.exit(1 if errors + reserve.main() else 0)
