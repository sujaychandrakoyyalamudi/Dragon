#!/usr/bin/env python3
"""Run a build or test command and turn its errors into GitHub annotations.

    python3 ios/Tools/ci_run.py "Unit tests" swift test

The logs of a run cannot be read everywhere, annotations can: every `file:line: error: text` becomes one, and when the
command fails the end of its output is attached as a notice. GitHub shows ten annotations of a kind per step, so what
goes beyond is packed into the last one.
"""
from __future__ import annotations

import os
import re
import subprocess
import sys

ERROR = re.compile(r"^(?P<file>/?[^\s:][^:]*):(?P<line>\d+):(?:(?P<col>\d+):)? (?:fatal )?error: (?P<text>.*)$")
OTHER = re.compile(r"^(?:xcodebuild: |ld: |clang: |swift: |\S*: )?(?:fatal )?error: (?!fatalError$).+|^Undefined symbols.*|^The following build commands failed.*")
COLOUR = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
MOST = 9


def escape(text: str, prop: bool = False) -> str:
    text = text.replace("%", "%25").replace("\r", "%0D").replace("\n", "%0A")
    return text.replace(":", "%3A").replace(",", "%2C") if prop else text


def main() -> int:
    title, command = sys.argv[1], sys.argv[2:]
    print(f"$ {' '.join(command)}", flush=True)
    process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace")
    lines = []
    for line in process.stdout:
        sys.stdout.write(line)
        lines.append(COLOUR.sub("", line.rstrip("\n")))
    status = process.wait()
    sys.stdout.flush()

    found, seen = [], set()
    for line in lines:
        located, other = ERROR.match(line), OTHER.match(line)
        if (not located and not other) or line in seen:
            continue
        seen.add(line)
        if located:
            path = os.path.relpath(located["file"]) if located["file"].startswith("/") else located["file"]
            if path.startswith(".."):       # a system header: GitHub cannot show it
                found.append((None, None, f"{os.path.basename(path)}:{located['line']}: {located['text']}"))
            else:
                found.append((path, located["line"], located["text"]))
        else:
            found.append((None, None, line))
    found.sort(key=lambda f: f[0] is None)      # what points into our files first
    for path, number, text in found[:MOST]:
        where = f"file={escape(path, True)},line={number}," if path else ""
        print(f"::error {where}title={escape(title, True)}::{escape(text)}")
    if len(found) > MOST:
        rest = "\n".join(f"{p}:{n}: {t}" if p else t for p, n, t in found[MOST:MOST + 60])
        print(f"::error title={escape(title, True)}: {len(found) - MOST} more::{escape(rest)}")
    summary = [x for x in lines if re.search(r"Executed \d+ tests?|Test Suite 'All tests'|BUILD SUCCEEDED|TEST SUCCEEDED|^PASS |sessions passed", x)]
    if status:
        print(f"::notice title={escape(title, True)} failed with status {status}, last lines::{escape(chr(10).join(lines[-60:]))}")
    elif summary:
        print(f"::notice title={escape(title, True)}::{escape(summary[-1].strip())}")
    return status


if __name__ == "__main__":
    sys.exit(main())
