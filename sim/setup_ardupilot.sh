#!/usr/bin/env bash
#
# Fetch and build everything the Dragon wind rig needs. Idempotent: a second
# run only re-checks and does an incremental (no-op) build.
#
#   1. Python venv  /home/user/venvs/sim        from sim/requirements.txt
#   2. ArduPilot    /home/user/ardupilot        shallow clone of one release tag
#   3. SITL binary  /home/user/ardupilot/build/sitl/bin/arducopter
#
# Overrides (environment variables):
#   ARDUPILOT_TAG=Copter-4.7.3   release tag to build, or "latest" to resolve
#                                the newest non-RC Copter-x.y.z tag on GitHub
#   ARDUPILOT_DIR, SIM_VENV, JOBS, PYTHON
#
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ARDUPILOT_URL="${ARDUPILOT_URL:-https://github.com/ArduPilot/ardupilot.git}"
ARDUPILOT_DIR="${ARDUPILOT_DIR:-/home/user/ardupilot}"
SIM_VENV="${SIM_VENV:-/home/user/venvs/sim}"
# Pinned for reproducibility. This was the newest stable Copter tag on 2026-12-26.
ARDUPILOT_TAG="${ARDUPILOT_TAG:-Copter-4.7.3}"
JOBS="${JOBS:-$(nproc)}"
PYTHON="${PYTHON:-python3}"

# Only what a SITL copter build compiles; ChibiOS, gtest, gbenchmark, gsoap,
# Micro-XRCE-DDS etc. are left out on purpose.
SUBMODULES=(
    modules/waf
    modules/mavlink
    modules/littlefs
    modules/lwip
    modules/DroneCAN/DSDL
    modules/DroneCAN/dronecan_dsdlc
    modules/DroneCAN/libcanard
    modules/DroneCAN/pydronecan
)

say() { printf '\n== %s\n' "$*"; }
die() { printf 'ERROR: %s\n' "$*" >&2; exit 1; }

for tool in git g++ "$PYTHON"; do
    command -v "$tool" >/dev/null || die "$tool not found (apt-get install -y git g++ python3-venv)"
done

newest_tag() {
    git ls-remote --tags --refs "$ARDUPILOT_URL" 'Copter-*' |
        sed -n 's#.*refs/tags/\(Copter-[0-9]*\.[0-9]*\.[0-9]*\)$#\1#p' | sort -V | tail -1
}

# ---------------------------------------------------------------- 1. venv
say "Python venv: $SIM_VENV"
if [ ! -x "$SIM_VENV/bin/python" ]; then
    mkdir -p "$(dirname "$SIM_VENV")"
    "$PYTHON" -m venv "$SIM_VENV"
fi
REQ_STAMP="$SIM_VENV/.requirements.sha256"
REQ_HASH="$(sha256sum "$HERE/requirements.txt" | cut -d' ' -f1)"
if [ "$(cat "$REQ_STAMP" 2>/dev/null || true)" != "$REQ_HASH" ]; then
    "$SIM_VENV/bin/pip" install --quiet --disable-pip-version-check -r "$HERE/requirements.txt"
    echo "$REQ_HASH" > "$REQ_STAMP"
else
    echo "requirements unchanged"
fi

# ---------------------------------------------------------------- 2. source
if [ "$ARDUPILOT_TAG" = latest ]; then
    ARDUPILOT_TAG="$(newest_tag)"
    [ -n "$ARDUPILOT_TAG" ] || die "could not list Copter tags from $ARDUPILOT_URL"
fi
say "ArduPilot $ARDUPILOT_TAG in $ARDUPILOT_DIR"

if [ ! -d "$ARDUPILOT_DIR/.git" ]; then
    git -c advice.detachedHead=false clone --quiet --depth 1 --single-branch \
        --branch "$ARDUPILOT_TAG" "$ARDUPILOT_URL" "$ARDUPILOT_DIR"
fi
cd "$ARDUPILOT_DIR"
if ! git rev-parse --verify --quiet "refs/tags/$ARDUPILOT_TAG" >/dev/null; then
    git fetch --quiet --depth 1 origin "refs/tags/$ARDUPILOT_TAG:refs/tags/$ARDUPILOT_TAG"
fi
if [ "$(git rev-parse HEAD)" != "$(git rev-parse "refs/tags/$ARDUPILOT_TAG^{commit}")" ]; then
    git diff --quiet || die "$ARDUPILOT_DIR has local changes; refusing to switch tag"
    git -c advice.detachedHead=false checkout --quiet "$ARDUPILOT_TAG"
fi
git submodule --quiet sync --recursive "${SUBMODULES[@]}"
git submodule --quiet update --init --recursive --depth 1 --jobs 4 -- "${SUBMODULES[@]}"
echo "HEAD $(git rev-parse HEAD)"

# ---------------------------------------------------------------- 3. build
say "Building SITL arducopter (-j$JOBS)"
export PATH="$SIM_VENV/bin:$PATH"      # waf and its code generators use this python3
export CC="${CC:-gcc}" CXX="${CXX:-g++}"

WAF=("$SIM_VENV/bin/python" ./waf)
CONF_STAMP=build/.dragon_configure
CONF_KEY="$ARDUPILOT_TAG $CC $CXX $SIM_VENV"
if [ ! -f build/c4che/sitl_cache.py ] || [ "$(cat "$CONF_STAMP" 2>/dev/null || true)" != "$CONF_KEY" ]; then
    "${WAF[@]}" configure --board sitl --disable-tests --no-submodule-update
    echo "$CONF_KEY" > "$CONF_STAMP"
fi
"${WAF[@]}" -j"$JOBS" copter

BIN="$ARDUPILOT_DIR/build/sitl/bin/arducopter"
[ -x "$BIN" ] || die "build finished but $BIN is missing"

say "Done"
echo "binary : $BIN"
echo "python : $SIM_VENV/bin/python"
if NEW="$(newest_tag 2>/dev/null)" && [ -n "$NEW" ] && [ "$NEW" != "$ARDUPILOT_TAG" ]; then
    echo "note   : a newer stable tag exists ($NEW); set ARDUPILOT_TAG=$NEW to use it"
fi
