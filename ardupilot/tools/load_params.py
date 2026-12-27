#!/usr/bin/env python3
"""Load the Dragon parameter files into a flight controller and verify them.

    pip install pymavlink pyserial
    python3 load_params.py --connect /dev/tty.usbmodem1101 --drone s --battery lipo
    python3 load_params.py --connect /dev/tty.usbmodem1101 --drone l --battery lipo --check

--connect   serial device of the flight controller's USB port, or tcp:host:port
--drone     s or l
--battery   liion or lipo (the pack that will be flown first; the app switches later). Dragon-S has only lipo
--check     only compare, change nothing

Some groups of settings only appear after their "type" setting is stored and
the controller restarts (camera mount, harmonic notch, ...), so the tool
writes, restarts the controller, writes again, and finally reads everything
back. Props off while doing this.
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
PARAMS = os.path.join(HERE, "..", "params")
FILES = {
    ("s", "lipo"): ["00_common.parm", "10_dragon_s.parm", "15_dragon_s_tune.parm", "20_batt_s_lipo_1800.parm"],
    ("l", "liion"): ["00_common.parm", "10_dragon_l.parm", "15_dragon_l_tune.parm", "20_batt_l_liion_4500.parm"],
    ("l", "lipo"): ["00_common.parm", "10_dragon_l.parm", "15_dragon_l_tune.parm", "20_batt_l_lipo_2200.parm"],
}


def read_parm(path: str) -> list[tuple[str, float]]:
    out = []
    with open(path) as f:
        for line in f:
            line = line.split("#", 1)[0].strip()
            if line:
                name, value = line.replace(",", " ").split()
                out.append((name, float(value)))
    return out


def wanted(drone: str, battery: str, extra: list[str] | None = None) -> dict[str, float]:
    """Later files override earlier ones."""
    values: dict[str, float] = {}
    for name in FILES[(drone, battery)] + list(extra or []):
        path = name if os.path.isabs(name) else os.path.join(PARAMS, name)
        if not os.path.exists(path):
            raise SystemExit(f"missing parameter file {path}")
        values.update(read_parm(path))
    return values


def same(a: float, b: float) -> bool:
    return math.isclose(a, b, rel_tol=1e-5, abs_tol=1e-6)


class Controller:
    def __init__(self, address: str, baud: int = 115200):
        self.address, self.baud = address, baud
        self.m = None
        self.connect()

    def connect(self, timeout: float = 60.0) -> None:
        end = time.time() + timeout
        last = None
        while time.time() < end:
            try:
                self.m = mavutil.mavlink_connection(self.address, baud=self.baud, source_system=250,
                                                    source_component=mavutil.mavlink.MAV_COMP_ID_SYSTEM_CONTROL,
                                                    autoreconnect=False)
                hb = self.m.wait_heartbeat(timeout=10)
                if hb is not None:
                    return
            except Exception as e:  # port not there yet after a restart
                last = e
            time.sleep(1.0)
        raise SystemExit(f"no heartbeat from {self.address}: {last}")

    def read(self, name: str, timeout: float = 1.5, tries: int = 3) -> float | None:
        for _ in range(tries):
            self.m.mav.param_request_read_send(self.m.target_system, self.m.target_component, name.encode(), -1)
            end = time.time() + timeout
            while time.time() < end:
                msg = self.m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.3)
                if msg is not None and msg.param_id.rstrip("\x00") == name:
                    return float(msg.param_value)
        return None

    def write(self, name: str, value: float, timeout: float = 1.5, tries: int = 3) -> float | None:
        for _ in range(tries):
            self.m.mav.param_set_send(self.m.target_system, self.m.target_component, name.encode(), value,
                                      mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
            end = time.time() + timeout
            while time.time() < end:
                msg = self.m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.3)
                if msg is not None and msg.param_id.rstrip("\x00") == name:
                    return float(msg.param_value)
        return None

    def armed(self) -> bool:
        hb = self.m.recv_match(type="HEARTBEAT", blocking=True, timeout=3)
        return bool(hb and hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def version(self) -> str:
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                     mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE, 0,
                                     mavutil.mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0)
        msg = self.m.recv_match(type="AUTOPILOT_VERSION", blocking=True, timeout=3)
        if msg is None:
            return "unknown"
        v = msg.flight_sw_version
        return f"{(v >> 24) & 255}.{(v >> 16) & 255}.{(v >> 8) & 255}"

    def reboot(self) -> None:
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                     mavutil.mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 0, 1, 0, 0, 0, 0, 0, 0)
        time.sleep(2.0)
        try:
            self.m.close()
        except Exception:
            pass
        time.sleep(4.0)
        self.connect()


def apply(c: Controller, values: dict[str, float], change: bool) -> tuple[list, list, list]:
    """Returns (changed, missing, wrong)."""
    changed, missing, wrong = [], [], []
    for name, value in values.items():
        now = c.read(name)
        if now is None:
            missing.append(name)
        elif not same(now, value):
            if not change:
                wrong.append((name, now, value))
                continue
            got = c.write(name, value)
            if got is None or not same(got, value):
                wrong.append((name, got, value))
            else:
                changed.append((name, now, value))
    return changed, missing, wrong


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--connect", required=True)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--drone", choices=["s", "l"], required=True)
    ap.add_argument("--battery", choices=["liion", "lipo"], required=True)
    ap.add_argument("--extra", action="append", default=[], help="another .parm file applied last")
    ap.add_argument("--check", action="store_true", help="compare only")
    ap.add_argument("--no-reboot", action="store_true")
    ap.add_argument("--allow-missing", action="store_true",
                    help="do not fail on settings this firmware does not have (simulator)")
    args = ap.parse_args()

    if (args.drone, args.battery) not in FILES:
        ap.error(f"Dragon-{args.drone.upper()} has no {args.battery} pack")
    values = wanted(args.drone, args.battery, args.extra)
    c = Controller(args.connect, args.baud)
    print(f"connected: ArduPilot {c.version()}, system {c.m.target_system}; {len(values)} settings")
    if c.armed():
        print("the vehicle is ARMED - refusing to touch parameters")
        return 2

    if args.check:
        _, missing, wrong = apply(c, values, change=False)
    else:
        total = 0
        for attempt in (1, 2, 3):
            changed, missing, wrong = apply(c, values, change=True)
            total += len(changed)
            for name, old, new in changed:
                print(f"  {name}: {old:g} -> {new:g}")
            if not changed and not missing:
                break
            if args.no_reboot or attempt == 3:
                break
            print(f"pass {attempt}: {len(changed)} written, {len(missing)} not visible yet; restarting the controller")
            c.reboot()
        print(f"{total} settings written")
        _, missing, wrong = apply(c, values, change=False)

    for name in missing:
        print(f"MISSING {name}: this firmware has no such setting")
    for name, got, want in wrong:
        print(f"WRONG   {name}: controller has {got}, file wants {want:g}")
    bad = len(wrong) + (0 if args.allow_missing else len(missing))
    print("OK: controller matches the files" if not bad else f"{bad} problem(s)")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
