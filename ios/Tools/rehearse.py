#!/usr/bin/env python3
"""Starts ArduCopter's simulator with the drone's real settings, in real time, so that the app can be tried without a drone.

    /home/user/venvs/sim/bin/python ios/Tools/rehearse.py [--drone s|l] [--battery liion|lipo] [--wind 5]

Then open the app, on the iPhone in the same Wi-Fi or in Xcode's iPhone simulator on this Mac: Drone, Start a rehearsal, and enter
this computer's address and the port that is printed here. The app plays a person who stands in front of the drone and walks round
a square once the drone flies. The keyboard here takes the place of the stop switch: type l, m or r and Return. Stop with Ctrl-C.
--check flies the app's engine against it instead, without an app.
"""
from __future__ import annotations

import argparse
import socket
import sys
import tempfile
import threading
from dataclasses import replace
from pathlib import Path

from sitl_rig import PACKS, Harness, Session, settings, show


def address() -> str:
    """This computer's address in its network."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(("192.0.2.1", 9))      # sends nothing
            return s.getsockname()[0]
        except OSError:
            return "127.0.0.1"


def stop_switch(radio) -> None:
    """The handset at the keyboard. As on the real one, "motors off" works only while "land now" is on."""
    for line in sys.stdin:
        key = line.strip().lower()
        if key == "l":
            radio.land = not radio.land
            radio.motors_off = False
        elif key == "m":
            radio.motors_off = radio.land and not radio.motors_off
        elif key == "r":
            radio.on = not radio.on
        else:
            print("l: “land now” on or off.  m: “motors off”, only while “land now” is on.  r: switch the handset off or on.", flush=True)
            continue
        print("handset off" if not radio.on else "“motors off”" if radio.motors_off else "“land now”" if radio.land else "handset on, both switches off", flush=True)


def main() -> int:
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--drone", choices=("s", "l"), default="s")
    a.add_argument("--battery", choices=("liion", "lipo"), default="liion")
    a.add_argument("--first-flights", action="store_true", help="with the settings for the first flights, as the app has it at the start")
    a.add_argument("--wind", type=float, default=0, help="m/s, with some turbulence")
    a.add_argument("--check", action="store_true")
    o = a.parse_args()
    runs = Path(tempfile.mkdtemp(prefix="dragon-rehearsal-"))
    if o.check:
        with Session(o.drone, "real-time", o.battery, run_dir=runs, speedup=1, first_flights=o.first_flights, waits=False) as s:
            r = s.fly(600)
        out = {"drone": f"Dragon-{o.drone.upper()}", "battery": o.battery, "session": "engine in real time", "wall_s": round(s.state.t), **r}
        show(out)
        return 0 if out["passed"] else 1
    import vehicle_model as vm      # from sim/, on the path thanks to sitl_rig
    pack = PACKS[(o.drone, o.battery)]
    vehicle = replace(vm.load_vehicle(f"dragon_{o.drone}"), mass=pack["mass_kg"], capacity_ah=pack["capacity_mah"] / 1000, resistance=pack["resistance_ohm"])
    with Harness(vehicle, runs, overrides=settings(o.drone, o.battery, first_flights=o.first_flights), speedup=1) as h:
        h.heartbeat = False
        if o.wind:
            h.set_wind(o.wind, 200, 0.18)
        print(f"Dragon-{o.drone.upper()} is switched on. In the app: Drone, Start a rehearsal, address {address()}, port {5762 + 10 * h.instance}.\n"
              "In Xcode's iPhone simulator on this Mac the address is 127.0.0.1.\n"
              "The stop switch is this keyboard: l and Return flips “land now”, on and off again. m is “motors off”, r switches the handset off and on.\n"
              "Stop with Ctrl-C.", flush=True)
        threading.Thread(target=stop_switch, args=(h.radio,), daemon=True).start()
        try:
            while True:
                h.step()
        except KeyboardInterrupt:
            print("\nSwitched off.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
