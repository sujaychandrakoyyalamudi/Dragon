#!/usr/bin/env python3
"""Checksum of the guard script, as ArduPilot computes it for SCR_LD_CHECKSUM and SCR_RUN_CHECKSUM.

    python3 tools/script_checksum.py            # print it and say whether params/00_common.parm agrees
    python3 tools/script_checksum.py --write    # put it into params/00_common.parm

ArduPilot takes a CRC32 (start value 0, no final inversion) of every script file, combines the files
with XOR and compares the lowest 23 bits, which is what survives a parameter being sent as a float.
With the two parameters set, the drone refuses to arm when the script is missing, edited or stopped.
"""
import os
import re
import sys
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = os.path.join(HERE, "..", "scripts")
COMMON = os.path.join(HERE, "..", "params", "00_common.parm")
MASK = 0x007FFFFF


def file_crc(path: str) -> int:
    data = open(path, "rb").read()
    return zlib.crc32(data, 0xFFFFFFFF) ^ 0xFFFFFFFF


def checksum() -> int:
    total = 0
    for name in sorted(os.listdir(SCRIPTS)):
        if name.endswith(".lua"):
            total ^= file_crc(os.path.join(SCRIPTS, name))
    return total & MASK


def stored() -> dict[str, int]:
    out = {}
    for line in open(COMMON):
        m = re.match(r"(SCR_(?:LD|RUN)_CHECKSUM),(-?\d+)", line)
        if m:
            out[m.group(1)] = int(m.group(2))
    return out


def main() -> int:
    want = checksum()
    if "--write" in sys.argv:
        text = open(COMMON).read()
        text = re.sub(r"(SCR_(?:LD|RUN)_CHECKSUM),-?\d+( *)",
                      lambda m: f"{m.group(1)},{want}".ljust(len(m.group(0))), text)
        open(COMMON, "w").write(text)
    have = stored()
    ok = have == {"SCR_LD_CHECKSUM": want, "SCR_RUN_CHECKSUM": want}
    print(f"guard script checksum {want}; params/00_common.parm has {have}: {'agrees' if ok else 'DOES NOT AGREE'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
