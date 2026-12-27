#!/usr/bin/env bash
# Everything the wind rig produces, in order. About an hour on four free cores.
#   SIM_PY=/home/user/venvs/sim/bin/python SIZING_PY=/home/user/venvs/sizing/bin/python ./run_all.sh
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
SIM_PY="${SIM_PY:-/home/user/venvs/sim/bin/python}"
SIZING_PY="${SIZING_PY:-/home/user/venvs/sizing/bin/python}"
JOBS="${JOBS:-4}"
PACKS="$(cd vehicles && ls dragon_*20.yaml | sed 's/\.yaml$//' | tr '\n' ' ')"   # one file per battery, written by sync_from_sizing.py

"$SIZING_PY" sync_from_sizing.py                           # masses, hover power, drag and pack limits from sizing/
"$SIM_PY" verify_vehicle.py                                # does the simulated drone match its spec?
"$SIM_PY" run_wind_hold.py dragon_s dragon_l --jobs "$JOBS"  # motors at full strength
"$SIM_PY" run_wind_hold.py $PACKS --jobs "$JOBS"             # thrust limited to what each pack can hold
"$SIM_PY" run_sensitivity.py dragon_s dragon_l --jobs "$JOBS"
"$SIM_PY" export_tune.py                                   # tuning values -> ardupilot/params/15_*_tune.parm
"$SIM_PY" make_report.py                                   # result tables in README.md
