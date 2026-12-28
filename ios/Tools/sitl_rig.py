"""Flies the iPhone app's flight logic against the real ArduCopter code, in simulated time.

The wind-test rig in sim/ starts ArduCopter (SITL) with the physics of each drone, steps its clock and makes the wind.
`dragon-sitl` (ios/DragonKit/Sources/dragon-sitl) is the app without its screen and without real sensors. It connects to
the simulator's second serial port as the phone and does everything: checks, arming, take-off, filming, landing. This
module keeps the two in step and collects what the app reports. The flight controller runs the real settings from
ardupilot/params; only what the simulator does not have is replaced (see ardupilot/tests/test_config_sitl.py).
"""
from __future__ import annotations

import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from dataclasses import replace
from pathlib import Path

REPO = Path(__file__).absolute().parents[2]
for folder in ("sim", "ardupilot/tools", "ardupilot/tests"):
    sys.path.insert(0, str(REPO / folder))

import yaml  # noqa: E402

import publish_results  # noqa: E402
from harness import GUARD_SCRIPTS, Harness, SitlError, ml  # noqa: E402
from load_params import FILES, wanted  # noqa: E402
from test_config_sitl import NOT_IN_SIM, STAND_INS, STANDARD_PACK  # noqa: E402

RESULTS = REPO / "ios" / "TestResults"
GUIDED, RTL, LAND, BRAKE, SMART_RTL = 4, 6, 9, 17, 21
MODES = {4: "GUIDED", 6: "RTL", 9: "LAND", 17: "BRAKE", 21: "SMART_RTL", 0: "STABILIZE", 5: "LOITER"}
# The drone's second pack; None = it has only one.
OTHER_PACK = {d: next((b for x, b in FILES if x == d and b != STANDARD_PACK[d]), None) for d in STANDARD_PACK}


def tool() -> Path:
    """The dragon-sitl program: $DRAGON_SITL, or the newest one that `swift build` has made."""
    if "DRAGON_SITL" in os.environ:
        return Path(os.environ["DRAGON_SITL"])
    found = sorted(REPO.glob(".build/*/dragon-sitl"), key=lambda p: p.stat().st_mtime)
    if not found:
        raise SystemExit("build the app's logic first:  swift build -c release --product dragon-sitl")
    return found[-1]


def rated(drone: str, battery: str) -> tuple[float, float]:
    """The wind that this drone may fly in with this pack: mean and gust, m/s."""
    r = json.loads((REPO / "sim/results/ratings.json").read_text())[f"dragon_{drone}_{battery}"]
    return r["wind_ms"], r["gust_ms"]


def vehicle(drone: str, battery: str):
    """The drone with this pack, as the sizing has it."""
    import vehicle_model as vm      # from sim/
    name, capacity = f"dragon_{drone}", wanted(drone, battery)["BATT_CAPACITY"]
    pack = next(c for c in yaml.safe_load((REPO / "sizing/options.yaml").read_text())[name] if (c["chemistry"], c["capacity_mah"]) == (battery, capacity))
    mass = json.loads((REPO / "sizing/results/lean_vs_airspeed.json").read_text())[f"{name}_{battery}"]["mass_g"]
    return replace(vm.load_vehicle(name), mass=mass / 1000, capacity_ah=capacity / 1000, resistance=pack["resistance_mohm"] / 1000)


def settings(drone: str, battery: str, changes: dict | None = None, first_flights: bool = False) -> dict[str, float]:
    """The real parameter files, without what the simulator cannot do."""
    files = wanted(drone, battery, ["30_first_flights.parm"] if first_flights else None)
    values = {k: v for k, v in files.items() if not k.startswith(NOT_IN_SIM) and not k.endswith("_FLTE")}
    # The simulated drone rests on its middle; its height sensor belongs above the ground by the length of the legs.
    return {**values, **STAND_INS, "SIM_SONAR_POS_Z": -values["RNGFND1_GNDCLR"], **(changes or {})}


class App:
    """The running dragon-sitl process and what it has said."""

    def __init__(self, arguments: list[str], log: Path):
        self.time, self.done = -math.inf, False
        self.messages: list[dict] = []
        self.world: dict = {}
        self.killed = False
        self._read_so_far = 0
        self._news = threading.Condition()
        self.log = log
        self._errors = open(log.with_suffix(".stderr"), "w")
        self.process = subprocess.Popen([str(tool()), *arguments, "--log", str(log)], stdout=subprocess.PIPE, stderr=self._errors, text=True, bufsize=1)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self) -> None:
        for line in self.process.stdout:
            with self._news:
                if line.startswith("T "):
                    self.time = float(line[2:])
                elif line.startswith("{"):
                    message = json.loads(line)
                    if message["kind"] == "world":
                        self.world = message
                    else:
                        self.messages.append(message)
                self._news.notify_all()
        with self._news:
            self.done = True
            self._news.notify_all()

    def wait(self, t: float, patience: float = 60) -> None:
        """Until the app has come as far as the simulator."""
        with self._news:
            if self.time == -math.inf and not self.done:
                # It has not heard anything yet. The simulator must go on meanwhile, or it would never answer the app's first question.
                self._news.wait(0.05)
                return
            if not self._news.wait_for(lambda: self.done or self.time >= t, patience):
                raise SitlError(f"the app stands still at {self.time:.2f} s, the simulator is at {t:.2f} s")

    def message(self, kind: str) -> dict | None:
        return next((m for m in reversed(self.messages) if m["kind"] == kind), None)

    def news(self) -> list[dict]:
        """What it has said since the last call."""
        begin, self._read_so_far = self._read_so_far, len(self.messages)
        return self.messages[begin:self._read_so_far]

    def kill(self) -> None:
        self.killed = True
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGKILL)
        self.process.wait()
        self._errors.close()


class Session(Harness):
    """One flight. `on_phase(session, name)` is called when the app reports a phase; `on_step(session)` after every step.
    `waits`: the simulator waits for the app after every step; without it both run in real time.
    `owner`: somebody holds the stop switch as the app asks for: "land now" is on while they are at the drone, and goes off when they have
    stepped back. `battery`: None = the drone's standard pack."""

    def __init__(self, drone: str, session: str, battery: str | None = None, *, run_dir: Path, changes: dict | None = None, seed: int = 1,
                 speedup: float = 8, app: list[str] | None = None, first_flights: bool = False, on_phase=None, on_step=None, waits: bool = True,
                 owner: bool = True, **options):
        battery = battery or STANDARD_PACK[drone]
        self.modes: list[tuple[float, int]] = []
        super().__init__(vehicle(drone, battery), run_dir, overrides=settings(drone, battery, changes, first_flights), seed=seed, speedup=speedup, **options)
        # The app is the only one who speaks to the flight controller; this side only makes the wind.
        self.heartbeat = False
        self.laptop = ml.MAVLink(self, srcSystem=254, srcComponent=190)
        self.drone, self.session, self.battery, self.seed = drone, session, battery, seed
        self.files = settings(drone, battery, first_flights=first_flights)
        self.arguments = ["--first-flights", "on" if first_flights else "off", *(app or [])]
        self.on_phase, self.on_step, self.waits, self.owner = on_phase, on_step, waits, owner
        self.radio.land = True
        self.lag: list[float] = []
        self.checks: list[dict] = []
        self.app = self.start_app(session)

    def start_app(self, session: str) -> App:
        log = Path(self.run_dir) / f"app-{session.replace(' ', '-')}.jsonl"
        self.app = App(["--connect", f"tcp:127.0.0.1:{5762 + 10 * self.instance}", "--drone", self.drone.upper(), "--battery", self.battery,
                        "--session", session, "--seed", str(self.seed), *self.arguments], log)
        self._steps_back = None
        return self.app

    def _hold_switch(self) -> None:
        """It takes the owner two seconds to step back."""
        state, step, now = self.app.world.get("state"), self.app.world.get("step"), self.state.t
        if self.state.armed or self.app.killed:
            return
        self._steps_back = (self._steps_back or now) if step == "stepBack" else None
        if self._steps_back and now >= self._steps_back + 2:
            self.radio.land = False
        elif state in ("checking", "preflight", "landed"):
            self.radio.land = True

    def _on_HEARTBEAT(self, m) -> None:
        super()._on_HEARTBEAT(m)
        if m.get_srcComponent() == 1 and (not self.modes or self.modes[-1][1] != m.custom_mode):
            self.modes.append((self.state.t, m.custom_mode))

    def check(self, name: str, ok: bool, detail: str) -> None:
        self.checks.append({"name": name, "ok": bool(ok), "detail": detail})

    def fly(self, limit: float = 600) -> dict:
        """Until the app has finished or was killed on purpose. Returns its result."""
        end = self.state.t + limit
        while not self.app.done and not self.app.killed and self.state.t < end:
            self.advance()
        result = self.app.message("result")
        if result is None and self.app.killed:
            result = {"checks": [{k: v for k, v in m.items() if k != "kind"} for m in self.app.messages if m["kind"] == "check"], "numbers": {}}
        if result is None:
            tail = Path(self.app.log).with_suffix(".stderr").read_text()[-600:]
            raise SitlError(f"the app ended without a result (exit code {self.app.process.poll()}): {tail}")
        return result

    def advance(self) -> None:
        s = self.step()
        if self.waits:
            self.app.wait(s.t - 0.10)
            if not self.app.done and self.app.time > -math.inf:
                self.lag.append(s.t - self.app.time)
        if self.owner:
            self._hold_switch()
        for m in self.app.news():
            if m["kind"] == "phase" and self.on_phase:
                self.on_phase(self, m["name"])
        if self.on_step:
            self.on_step(self)

    def advance_for(self, seconds: float, until=None) -> bool:
        """Goes on without waiting for the app, for example after it was killed."""
        return self.run(seconds, on_step=lambda h, s: self.on_step(self) if self.on_step else None, until=until)

    def mode_names(self, since: float = 0) -> list[str]:
        return [MODES.get(m, str(m)) for t, m in self.modes if t >= since]

    def close(self) -> None:
        if getattr(self, "app", None):
            self.app.kill()
        super().close()


def fly(drone: str, session: str, battery: str | None = None, *, name: str | None = None, runs: Path, limit: float = 600, finish=None, **options) -> dict:
    """One session from start to end. Failures of any kind are results, too. `finish(session, result)` may go on flying and add
    checks with session.check()."""
    name, battery = name or session, battery or STANDARD_PACK[drone]
    began = time.time()
    out: dict = {"drone": f"Dragon-{drone.upper()}", "battery": battery, "session": name, "checks": [], "numbers": {}}
    try:
        with Session(drone, session, battery, run_dir=runs / f"{drone}-{battery}-{name.replace(' ', '-')}", **options) as s:
            try:
                result = s.fly(limit)
                out.update(checks=result["checks"], numbers=result["numbers"])
                if finish:
                    finish(s, out)
            finally:
                out["checks"] = out["checks"] + s.checks
                out["modes"] = s.mode_names()
                if s.lag:
                    out["app_behind_simulator_ms"] = [round(1000 * x) for x in (sorted(s.lag)[len(s.lag) // 2], max(s.lag))]
    except SitlError as err:
        out["checks"].append({"name": "simulation", "ok": False, "detail": str(err)})
    out["passed"] = bool(out["checks"]) and all(c["ok"] for c in out["checks"])
    out["wall_s"] = round(time.time() - began)
    return out


def show(r: dict) -> None:
    print(f"{'PASS' if r['passed'] else 'FAIL'}  {r['drone']} {r['battery']} {r['session']}  ({r['wall_s']} s)", flush=True)
    for c in r["checks"]:
        print(f"      {'ok  ' if c['ok'] else 'FAIL'} {c['name']}: {c['detail']}", flush=True)


def software() -> dict:
    """What was tested: revisions of the parts, and whether they had changes that are not committed."""
    def git(*a: str) -> str:
        return subprocess.run(["git", "-C", str(REPO), *a], capture_output=True, text=True).stdout.strip()
    parts = ("core", "ios/DragonKit/Sources", "ardupilot/params", "ardupilot/scripts", "sim")
    return {p: (git("log", "-1", "--format=%h", "--", p) or "?") + (" + changes" if git("status", "--short", "--", p) else "") for p in parts}


def table(rows: list[list], head: list[str]) -> str:
    lines = [head, ["---"] * len(head), *rows]
    return "\n".join("| " + " | ".join(str(c) for c in r) + " |" for r in lines) + "\n"


def save(name: str, title: str, results: list[dict], text: str, **more) -> None:
    """ios/TestResults/<name>.json with everything, <name>.md with the table."""
    RESULTS.mkdir(parents=True, exist_ok=True)
    data = {"what": title, "date": time.strftime("%Y-%m-%d", time.gmtime()), "software": software(), **more, "results": results}
    (RESULTS / f"{name}.json").write_text(json.dumps(data, indent=1) + "\n")
    (RESULTS / f"{name}.md").write_text(f"# {title}\n\n{text}")
    publish_results.main()
