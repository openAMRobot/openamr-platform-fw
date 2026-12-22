#!/usr/bin/env bash
# Build the portable Teensy application in an isolated directory. No upload.
set -euo pipefail

ROOT=$(CDPATH= cd -- "$(dirname -- "$0")/../../.." && pwd)
DEST=${1:?"usage: $0 /absolute/or/relative/build-directory"}
mkdir -p -- "$DEST"
DEST=$(CDPATH= cd -- "$DEST" && pwd)
BASE="$DEST/linorobot2_hardware"
PIN=aaf9d59cd18c0cd1905be6fdae9ea5c99961a766

new_clone=false
if [[ ! -d "$BASE/.git" ]]; then
    if [[ -e "$BASE" ]]; then
        echo "Refusing to overwrite non-git path: $BASE" >&2
        exit 2
    fi
    git clone --no-checkout --filter=blob:none https://github.com/linorobot/linorobot2_hardware.git "$BASE"
    new_clone=true
fi
# Refuse to discard local changes before checkout. A --no-checkout clone has
# neither a populated index nor a usable HEAD, so this check applies only to
# an existing dependency tree. Use a fresh destination for each rebuild.
if [[ "$new_clone" == false ]] && [[ -n $(git -C "$BASE" status --porcelain) ]]; then
    echo "Refusing to overwrite existing build-tree changes: $BASE" >&2
    exit 2
fi
# Fetch and check out the pinned dependency before validating its identity.
if ! git -C "$BASE" cat-file -e "$PIN^{commit}" 2>/dev/null; then
    git -C "$BASE" fetch origin "$PIN"
fi
git -C "$BASE" checkout --detach "$PIN"
actual=$(git -C "$BASE" rev-parse HEAD)
if [[ "$actual" != "$PIN" ]]; then
    echo "Expected linorobot2 $PIN, found $actual" >&2
    exit 2
fi
OVERLAY="$ROOT/boards/teensy_4_0/linorobot2_overlay"
PORTABLE="$ROOT/boards/teensy_4_0/portable_zd"
cp -a "$OVERLAY/lib/encoder/." "$BASE/firmware/lib/encoder/"
cp -a "$OVERLAY/lib/pid/." "$BASE/firmware/lib/pid/"
cp "$OVERLAY/config/lino_base_config.h" "$BASE/config/lino_base_config.h"
cp "$OVERLAY/firmware/platformio.ini" "$BASE/firmware/platformio.ini"
cp "$PORTABLE/firmware.ino" "$PORTABLE/teensy_zd_board.cpp" \
   "$PORTABLE/teensy_zd_board.h" "$PORTABLE/teensy_zd_command.h" \
   "$PORTABLE/teensy_zd_budget.h" "$PORTABLE/teensy_zd_fault.h" \
   "$PORTABLE/teensy_zd_i2c_guard.h" "$PORTABLE/teensy_zd_imu_health.h" \
   "$PORTABLE/teensy_zd_safe_level.h" \
   "$BASE/firmware/src/"
# PlatformIO discovers direct children of lib/. Each portable library has
# its own src/ root; the backend occurs exactly once in the dependency graph.
cp -a "$ROOT/firmware/common" "$BASE/firmware/lib/oamr_common"
cp -a "$ROOT/firmware/drive_core" "$BASE/firmware/lib/oamr_drive_core"
cp -a "$ROOT/firmware/drive/zd_pwm_encoder" "$BASE/firmware/lib/oamr_zd_pwm_encoder"
rm "$BASE/firmware/lib/oamr_zd_pwm_encoder/src/zd_test_provider.c"
mkdir -p "$BASE/firmware/lib/oamr_drive/src"
cp -a "$ROOT/firmware/drive/include" "$BASE/firmware/lib/oamr_drive/"
cp -a "$ROOT/firmware/drive/src/." "$BASE/firmware/lib/oamr_drive/src/"
# fix3.3 item 2: PJRC Wire's bus recovery TwoWire::force_clock() did unmasked
# whole-port GDIR read/modify/writes on the port of motor pins 20/21/1. A copy
# of the framework's Wire library in the project lib/ (which the PlatformIO LDF
# prefers to framework libraries) has force_clock() forward to the board's
# oamr_wire_force_clock(); CI checks the patched source and the linked code.
export ROS_DISTRO=${ROS_DISTRO:-jazzy}
(cd "$BASE/firmware" && python3 -m platformio pkg install -e teensy40)
PIO_HOME=${PLATFORMIO_CORE_DIR:-$HOME/.platformio}
WIRE_SRC="$PIO_HOME/packages/framework-arduinoteensy/libraries/Wire"
if [[ ! -f "$WIRE_SRC/WireIMXRT.cpp" ]]; then
    echo "Cannot find the framework Wire library: $WIRE_SRC" >&2
    exit 2
fi
rm -rf "$BASE/firmware/lib/Wire"
cp -a "$WIRE_SRC" "$BASE/firmware/lib/Wire"
python3 "$PORTABLE/patch_wire_recovery.py" "$BASE/firmware/lib/Wire/WireIMXRT.cpp"
# Optional extra compiler flags appended to build_flags (default empty: unchanged build).
export EXTRA_BUILD_FLAGS=${EXTRA_BUILD_FLAGS:-}
python3 - "$BASE/firmware/platformio.ini" <<'PY'
from pathlib import Path
import os
import sys
p = Path(sys.argv[1])
s = p.read_text()
old = "build_flags = -I ../config"
new = ("build_flags = -I ../config -I lib/oamr_common/include "
       "-I lib/oamr_drive_core/include -I lib/oamr_drive/include "
       "-I lib/oamr_zd_pwm_encoder/include -D OAMR_ZD_BOARD_TEENSY=1 "
       # T7: the MPU9250 driver's I2Cdev::readBytes calls go through the
       # board's length check (teensy_zd_board.cpp).
       "-Wl,--wrap=_ZN6I2Cdev9readBytesEhhhPhtPv")
extra = os.environ.get("EXTRA_BUILD_FLAGS", "").strip()
if extra:
    new += " " + extra
if old not in s:
    raise SystemExit("Cannot locate the PlatformIO build_flags line")
p.write_text(s.replace(old, new))
PY

cd "$BASE/firmware"
export ROS_DISTRO=${ROS_DISTRO:-jazzy}
python3 -m platformio run -e teensy40
sha256sum .pio/build/teensy40/firmware.hex
