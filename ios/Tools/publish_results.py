#!/usr/bin/env python3
"""Writes the short form of ios/TestResults into ios/README.md, between its two markers. The sessions call it with --save.

    python3 ios/Tools/publish_results.py
"""
from __future__ import annotations

import json
from collections import Counter
from pathlib import Path

IOS = Path(__file__).absolute().parents[1]
BEGIN, END = "<!-- results: written by ios/Tools/publish_results.py from ios/TestResults -->\n", "<!-- end of results -->"
PACK = {"liion": "Li-ion", "lipo": "LiPo"}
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
    usual = {d: Counter(r["battery"] for r in results if r["drone"] == d).most_common(1)[0][0] for d in ("Dragon-S", "Dragon-L")}
    text = (f"**Whole flights and failures: {len(results) - len(failed)} of {len(results)} passed**, {len(names)} sessions, "
            f"{' and '.join(f'{d} with its {PACK[b]} pack' for d, b in usual.items())} where nothing else is said. All of them, with every check: "
            "[sitl_sessions.md](TestResults/sitl_sessions.md). (P1 to P15 in their names are the rules in [ardupilot/README.md](../ardupilot/README.md).) "
            f"{flown(data)}\n")
    longest = [f"- {r['drone']}, {PACK[r['battery']]} pack, phone dead a second before the app would have turned back because of its long path: {c['detail']}."
               for r in results for c in r["checks"] if c["name"] == "before the battery makes it land"]
    return text + ("\n" + "\n".join(longest) + "\n" if longest else "") + ("\nFailed:\n\n" + "\n".join(failed) + "\n" if failed else "")


def careful(results: list[dict]) -> str:
    """The walks in careful mode: one row for every lens and wind."""
    rows, drones = {}, ("Dragon-S", "Dragon-L")
    for d in drones:
        for i, r in enumerate(x for x in results if x["drone"] == d):
            (what, wind), n = r["session"].split(", "), r["numbers"]
            off = f"{n['distance_m'][1]:.1f} m" if n.get("distance_m") else "-"
            missed = any(c["name"] == "distance" and not c["ok"] for c in r["checks"])
            rows.setdefault((i, what.split()[1]), {})[d] = [wind, f"**{off}**" if missed else off, f"{n['stood_still_s']:.0f} s" if "stood_still_s" in n else "-"]
    table = [["Lens", *(f"{d[-1]}: {what}" for d in drones for what in ("wind", "off its distance", "stood still"))]]
    table += [["---"] * 7] + [[lens, *(c for d in drones for c in by.get(d, ["-"] * 3))] for (_, lens), by in sorted(rows.items())]
    return (f"**The same walk in *Careful*: {sum(r['passed'] for r in results)} of {len(results)} passed.** With the 1x lens the pictures come with depth, with the "
            "0.5x lens only the scanning LiDAR sees the way ahead. “Stood still” is the longest time in one piece.\n\n"
            + "\n".join("| " + " | ".join(r) + " |" for r in table) + "\n\n")


def filming(data: dict) -> str:
    slow = [r for r in data["results"] if r["session"].startswith("careful")]
    results = {(r["drone"], *r["session"].split(", ")): r for r in data["results"] if r not in slow}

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
    good = sum(r["passed"] for r in results.values())
    others = [r for r in results.values() if r["session"].split(", ")[0] not in SHOTS]
    telling = ("flies back the way it came", "lands where it started", "keeps its gap to walls and trees")
    winds = ", ".join(f"{d} {mean} m/s with gusts to {gust}" for d, (mean, gust) in data.get("rated", {}).items())
    text = (f"**Filming in wind: {good} of {len(results)} passed**, LiPo packs. Wind, the strongest that these allow: {winds}. The "
            "numbers are what 95 % of the pictures stay below: how far the person is from their place in the picture (72° wide), and how far the drone is from "
            f"its distance. Bold: beyond the mark of 8°, or of 2 m (S) and 3 m (L). The person was out of the picture for {outside:.0f} seconds in all flights "
            "together.\n\n")
    text += "\n".join("| " + " | ".join(r) + " |" for r in [head, ["---"] * len(head), *rows]) + "\n\n" + (careful(slow) if slow else "")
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
