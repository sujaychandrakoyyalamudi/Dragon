#!/bin/sh
# Refresh what the app copies or generates from other parts of the repository. Unit tests fail when this is needed.
set -e
cd "$(dirname "$0")/../.."
cp firmware/link/include/dragon_link_protocol.h firmware/link/layouts/dragon_s.h firmware/link/layouts/dragon_l.h ios/DragonKit/Sources/CDragonLink/protocol/
python3 ios/Tools/gen_tables.py
