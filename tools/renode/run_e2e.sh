#!/usr/bin/env bash
# SPDX-License-Identifier: MIT
# Renode end-to-end tests of the real H723 images (docs/guides/renode-e2e.md).
#
#   tools/renode/run_e2e.sh [--setup-only] [pytest args...]
#
# Fetches and builds what is missing into $OAMR_E2E_CACHE (default build/renode_e2e), once:
#   Renode 1.16.1 portable (SHA-256 checked), libmicroros for both images
#   (tools/uros/build_libmicroros.sh), both ELFs, openamr_base_msgs for the host,
#   upperbody-fw ctl017_sim at $OAMR_E2E_UBFW_REF, vcan0 and vcan1 (sudo), the agent image.
# Then runs pytest tests/renode_e2e. Needs ROS 2 Jazzy in /opt/ros/jazzy, docker (or
# OAMR_E2E_AGENT_BIN), arm-none-eabi-gcc, can-utils, python3-can, git, cmake, ninja.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
CACHE="${OAMR_E2E_CACHE:-$ROOT/build/renode_e2e}"
RENODE_URL="https://github.com/renode/renode/releases/download/v1.16.1/renode-1.16.1.linux-portable-dotnet.tar.gz"
RENODE_SHA256="00e113cdbd0f5354cf2f64bbe3f5a070d8958409542fca66e45ac97d982938c0"
UBFW_URL="${OAMR_E2E_UBFW_URL:-https://github.com/openAMRobot/openamr-upperbody-fw.git}"
UBFW_REF="${OAMR_E2E_UBFW_REF:-night-shift/fw6-lift-node-fix-2026-12-04}"
AGENT_IMAGE="${OAMR_E2E_AGENT_IMAGE:-microros/micro-ros-agent:jazzy}"
BOARD="$ROOT/boards/stm32/OpenAMRobot"
export OAMR_E2E_CACHE="$CACHE"
mkdir -p "$CACHE"

step() { printf '== %s\n' "$*"; }

if [ ! -x "$CACHE/renode_1.16.1-dotnet_portable/renode" ]; then
  step "Renode 1.16.1"
  curl -fsSL -o "$CACHE/renode.tar.gz" "$RENODE_URL"
  echo "$RENODE_SHA256  $CACHE/renode.tar.gz" | sha256sum -c --quiet
  tar -xzf "$CACHE/renode.tar.gz" -C "$CACHE"
fi

for iface in vcan0 vcan1; do
  if [ ! -e "/sys/class/net/$iface" ]; then
    step "$iface"
    sudo modprobe vcan
    sudo ip link add dev "$iface" type vcan
  fi
  sudo ip link set up "$iface"
done

build_uros() {  # dir meta
  if [ ! -f "$CACHE/$1/libmicroros.a" ] && [ ! -f "$CACHE/$1/lib/libmicroros.a" ]; then
    step "libmicroros $1 ${2:-default meta}"
    env -i HOME="$HOME" PATH=/usr/local/bin:/usr/bin:/bin ${2:+OAMR_UROS_META=$2} \
      bash "$ROOT/tools/uros/build_libmicroros.sh" "$CACHE/$1" > "$CACHE/$1.log" 2>&1 \
      || { tail -20 "$CACHE/$1.log"; exit 1; }
  fi
}
build_uros uros_a ""
build_uros uros_b colcon-zd.meta

build_elf() {  # dir preset uros extra...
  local dir="$1" preset="$2" uros="$3"; shift 3
  step "ELF $preset"
  cmake --preset "$preset" -S "$BOARD" -B "$CACHE/build/$dir" -DOAMR_UROS_DIR="$CACHE/$uros" "$@" \
    > "$CACHE/build-$dir.log" 2>&1 || { tail -20 "$CACHE/build-$dir.log"; exit 1; }
  cmake --build "$CACHE/build/$dir" -j"$(nproc)" >> "$CACHE/build-$dir.log" 2>&1 \
    || { tail -20 "$CACHE/build-$dir.log"; exit 1; }
}
(cd "$BOARD" && build_elf a-uros zltech_canopen-micro-ROS-Release uros_a)
(cd "$BOARD" && build_elf b-uros-fake zd_pwm_encoder-micro-ROS-Release uros_b \
  -DOAMR_ZD_FAKE_COUNTERS=ON)

set +u  # the ROS setup scripts read unset variables
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
if [ ! -f "$CACHE/msgs_ws/install/setup.bash" ]; then
  step "openamr_base_msgs for the host"
  mkdir -p "$CACHE/msgs_ws/src"
  rm -rf "$CACHE/msgs_ws/src/openamr_base_msgs"
  cp -r "$(find "$CACHE/uros_a" -type d -path '*ros2/openamr_base_msgs' | head -1)" \
    "$CACHE/msgs_ws/src/"
  (cd "$CACHE/msgs_ws" && colcon build --packages-select openamr_base_msgs > build.log 2>&1) \
    || { tail -20 "$CACHE/msgs_ws/build.log"; exit 1; }
fi
# shellcheck disable=SC1091
source "$CACHE/msgs_ws/install/setup.bash"
set -u

if [ ! -x "$CACHE/ubfw/build/tools/ctl017_sim/ctl017_sim" ]; then
  step "ctl017_sim from upperbody-fw $UBFW_REF"
  rm -rf "$CACHE/ubfw"
  git clone -q --depth 1 -b "$UBFW_REF" "$UBFW_URL" "$CACHE/ubfw"
  cmake -S "$CACHE/ubfw" -B "$CACHE/ubfw/build" -G Ninja > "$CACHE/ubfw.log" 2>&1
  cmake --build "$CACHE/ubfw/build" --target ctl017_sim >> "$CACHE/ubfw.log" 2>&1 \
    || { tail -20 "$CACHE/ubfw.log"; exit 1; }
fi
git -C "$CACHE/ubfw" rev-parse HEAD > "$CACHE/ubfw.rev"

if [ -z "${OAMR_E2E_AGENT_BIN:-}" ]; then
  docker image inspect "$AGENT_IMAGE" > /dev/null 2>&1 || docker pull -q "$AGENT_IMAGE"
fi

if [ "${1:-}" = "--setup-only" ]; then
  exit 0
fi

step "pytest tests/renode_e2e"
cd "$ROOT/tests/renode_e2e"
exec python3 -m pytest -p no:cacheprovider -rA "$@"
