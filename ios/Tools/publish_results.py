#!/usr/bin/env python3
"""Writes the short form of ios/TestResults into ios/README.md, between its two markers. The sessions call it with --save.

    python3 ios/Tools/publish_results.py
"""
from __future__ import annotations

import json
from pathlib import Path

IOS = Path(__file__).absolute().parents[1]
BEGIN, END = "<!-- results: written by ios/Tools/publish_results.py from ios/TestResults -->\n", "<!-- end of results -->"
SHOTS = {"walk": "following a walk, 1.4 m/s", "run": "following a run, 3.5 m/s", "orbit": "circle", "dronie": "dronie"}


def load(name: str) -> dict | None:
    f = IOS / "TestResults" / f"{name}.json"
    return json.loads(f.read_text()) if f.exists() else None


def flown(data: dict) -> str:
    return f"Flown on {data['date']} with " + ", ".join(f"`{part}` {version}" for part, version in data["software"].items()) + "."


def sessions(data: dict) -> str:
    results = data["results"]
    names = list(dict.fromkeys(r["session"] for r in results))
    failed = [f"- {r['session']}, {r['drone']}: " + "; ".join(f"{c['name']} ({c['detail']})" for c in r["checks"] if not c["ok"])[:300] for r in results if not r["passed"]]
    text = (f"**Whole flights and failures: {len(results) - len(failed)} of {len(results)} passed**, Li-ion packs, {len(names)} sessions with each drone: "
            f"{'; '.join(names)}. (P1 to P13 are the rules in [ardupilot/README.md](../ardupilot/README.md).) Every check: "
            f"[sitl_sessions.md](TestResults/sitl_sessions.md). {flown(data)}\n")
    longest = [f"- {r['drone']}, phone dead a second before the app would have turned back because of its long path: {c['detail']}."
               for r in results for c in r["checks"] if c["name"] == "before the battery makes it land"]
    return text + ("\n" + "\n".join(longest) + "\n" if longest else "") + ("\nFailed:\n\n" + "\n".join(failed) + "\n" if failed else "")


def filming(data: dict) -> str:
    results = {(r["drone"], *r["session"].split(", ")): r for r in data["results"]}

    def cells(drone: str, shot: str, air: str) -> list[str]:
        r = results.get((drone, shot, air))
        if r is None or not r["numbers"].get("framing_deg"):
            return ["-", "-"]
        missed = {c["name"] for c in r["checks"] if not c["ok"]}
        out = []
        for name, key, unit in (("framing", "framing_deg", "°"), ("distance", "distance_m", " m")):
            # Where the distance changes on purpose there is no mark for it.
            value = f"{r['numbers'][key][1]:.1f}{unit}" if name == "framing" or shot in ("walk", "orbit") else "-"
            out.append(f"**{value}**" if name in missed else value)
        return out

    rows = [[SHOTS[s], air, *cells("Dragon-S", s, air), *cells("Dragon-L", s, air)] for s in SHOTS for air in ("calm", "wind", "gusts")]
    head = ["Shot", "Air", "S: off its place", "S: off its distance", "L: off its place", "L: off its distance"]
    outside = sum(r["numbers"].get("outside_s", 0) for r in data["results"])
    good = sum(r["passed"] for r in data["results"])
    others = [r for r in data["results"] if r["session"].split(", ")[0] not in SHOTS]
    telling = ("flies back the way it came", "lands where it started", "touches nothing")
    text = (f"**Filming in wind: {good} of {len(results)} passed**, LiPo packs. Wind: Dragon-S 8 m/s with gusts to 12, Dragon-L 15 m/s with gusts to 20. The "
            "numbers are what 95 % of the pictures stay below: how far the person is from their place in the picture (72° wide), and how far the drone is from "
            f"its distance. Bold: beyond the mark of 8°, or of 2 m (S) and 3 m (L). The person was out of the picture for {outside:.0f} seconds in all flights "
            "together.\n\n")
    text += "\n".join("| " + " | ".join(r) + " |" for r in [head, ["---"] * len(head), *rows]) + "\n\n"
    text += "\n".join(f"- {r['drone']}, {r['session']}: {'passed' if r['passed'] else '**failed**'}; "
                      + "; ".join(c["detail"] if c["ok"] else f"NOT: {c['name']} ({c['detail']})" for c in r["checks"] if not c["ok"] or c["name"] in telling)
                      + "." for r in others)
    return text + f"\n\nAll numbers: [sitl_wind.md](TestResults/sitl_wind.md). {flown(data)}\n"


def main() -> None:
    readme = IOS / "README.md"
    text = readme.read_text() if readme.exists() else ""
    if BEGIN not in text or END not in text:
        return print("ios/README.md has no place for the results")
    parts = [f(d) for f, d in ((sessions, load("sitl_sessions")), (filming, load("sitl_wind"))) if d]
    before, rest = text.split(BEGIN)
    readme.write_text(before + BEGIN + "\n" + "\n".join(parts) + "\n" + END + rest.split(END, 1)[1])


if __name__ == "__main__":
    main()
