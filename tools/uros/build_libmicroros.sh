#!/bin/bash
# SPDX-License-Identifier: MIT
#
# Builds libmicroros.a (and its include tree) for the STM32H723 images: micro-ROS Jazzy for a Cortex-M7 with hard float, XRCE-DDS over a custom framed transport (the UART byte
# transport of the firmware), the interface package openamr_base_msgs added. Runs as root inside the container named in versions.env (ros:jazzy-ros-base, pinned by digest):
#
#   docker run --rm -v "$PWD:/work" -w /work ros:jazzy-ros-base@sha256:... bash tools/uros/build_libmicroros.sh /work/libmicroros
#
# Output (the directory given as the first argument): libmicroros.a, include/ (the headers of every package built, flattened as the micro-ROS tools do), built_packages (the
# remote and commit of every repository that went in: the lock of what was built) and available_ros2_types. The CMake variable OAMR_MICROROS_LIB_DIR of the firmware points here.
#
# Know-how from micro_ros_stm32cubemx_utils (jazzy): create_firmware_ws.sh generate_lib, the extra package, build_firmware.sh with a toolchain file and a colcon.meta, the
# flattening of the include paths. What is pinned: the container image, micro_ros_setup, the interface package, the toolchain; the repositories that create_firmware_ws.sh itself
# clones (the ROS 2 packages of the jazzy branch) are not pinned by upstream: built_packages records them, and CI keeps it as an artifact of the run.
# No -u: the setup scripts of ROS 2 read variables that they do not set (AMENT_TRACE_SETUP_FILES).
set -eo pipefail
export PIP_BREAK_SYSTEM_PACKAGES=1

HERE="$(cd "$(dirname "$0")" && pwd)"
# shellcheck disable=SC1091
source "${HERE}/versions.env"

OUT="$(realpath -m "${1:-$PWD/libmicroros}")"
WS="${UROS_WS:-/tmp/uros_ws}"
export DEBIAN_FRONTEND=noninteractive

echo "== tools"
apt-get update -qq
apt-get install -y -qq --no-install-recommends git curl ca-certificates xz-utils rsync python3-pip python3-vcstool python3-rosdep python3-colcon-common-extensions \
    build-essential cmake > /dev/null
python3 -m pip install --break-system-packages -q catkin_pkg lark-parser empy==3.3.4 > /dev/null

mkdir -p /opt/arm-gcc
curl --fail --silent --show-error --location --retry 5 -o /tmp/arm-gcc.tar.xz "${UROS_ARM_GCC_URL}"
echo "${UROS_ARM_GCC_SHA256}  /tmp/arm-gcc.tar.xz" | sha256sum --check
tar -xf /tmp/arm-gcc.tar.xz -C /opt/arm-gcc --strip-components=1
export PATH="/opt/arm-gcc/bin:${PATH}"
arm-none-eabi-gcc --version | head -1

echo "== micro_ros_setup ${UROS_MICRO_ROS_SETUP_SHA}"
rm -rf "${WS}"
mkdir -p "${WS}/src"
git clone --quiet https://github.com/micro-ROS/micro_ros_setup.git "${WS}/src/micro_ros_setup"
git -C "${WS}/src/micro_ros_setup" checkout --quiet "${UROS_MICRO_ROS_SETUP_SHA}"
cd "${WS}"
# shellcheck disable=SC1091
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || rosdep init > /dev/null
rosdep update --rosdistro "${ROS_DISTRO:-jazzy}" > /dev/null
rosdep install --from-paths src --ignore-src -y -q > /dev/null
colcon build --event-handlers console_cohesion- > /dev/null
# shellcheck disable=SC1091
source install/local_setup.bash

echo "== the firmware workspace (generate_lib)"
ros2 run micro_ros_setup create_firmware_ws.sh generate_lib

echo "== the extra package openamr_base_msgs ${UROS_INTERFACES_SHA}"
mkdir -p /tmp/interfaces
curl --fail --silent --show-error --location --retry 5 -o /tmp/interfaces.tar.gz "https://codeload.github.com/openAMRobot/openamrobot-interfaces/tar.gz/${UROS_INTERFACES_SHA}"
tar -xzf /tmp/interfaces.tar.gz -C /tmp/interfaces --strip-components=1
mkdir -p firmware/mcu_ws/extra_packages
cp -R /tmp/interfaces/ros2/openamr_base_msgs firmware/mcu_ws/extra_packages/openamr_base_msgs
test -f firmware/mcu_ws/extra_packages/openamr_base_msgs/msg/BaseStatus.msg

echo "== build"
export TOOLCHAIN_PREFIX=arm-none-eabi-
export RET_CFLAGS="${UROS_CFLAGS}"
ros2 run micro_ros_setup build_firmware.sh "${HERE}/toolchain.cmake" "${HERE}/colcon.meta"

echo "== collect"
find firmware/build/include/ -name "*.c" -delete
rm -rf "${OUT}"
mkdir -p "${OUT}/include"
cp -R firmware/build/include/* "${OUT}/include/"
cp firmware/build/libmicroros.a "${OUT}/libmicroros.a"
# The headers of a package are in <pkg>/<pkg>/...: flatten them as micro_ros_stm32cubemx_utils does, so that <pkg>/msg/foo.h is found.
pushd firmware/mcu_ws > /dev/null
PKGS="$(colcon list | awk '{print $1}')"
popd > /dev/null
for pkg in ${PKGS}; do
    if [ -d "${OUT}/include/${pkg}/${pkg}" ]; then
        rsync -r "${OUT}/include/${pkg}/${pkg}/" "${OUT}/include/${pkg}/"
        rm -rf "${OUT}/include/${pkg}/${pkg}"
    fi
done
test -f "${OUT}/include/openamr_base_msgs/msg/base_status.h"

echo "== the lock of what went in"
( cd firmware && for g in $(find "$(pwd)" -name .git -type d); do
      ( cd "${g}" && echo "$(git config --get remote.origin.url) $(git rev-parse HEAD)" )
  done | sort > "${OUT}/built_packages" )
find firmware/mcu_ws/ros2 firmware/mcu_ws/extra_packages \( -name "*.msg" -o -name "*.srv" -o -name "*.action" \) | awk -F"/" '{print $(NF-2)"/"$NF}' | sort > "${OUT}/available_ros2_types"
{
    echo "image ${UROS_ROS_IMAGE}"
    echo "micro_ros_setup ${UROS_MICRO_ROS_SETUP_SHA}"
    echo "openamrobot-interfaces ${UROS_INTERFACES_SHA}"
    echo "toolchain $(arm-none-eabi-gcc --version | head -1)"
    echo "cflags ${UROS_CFLAGS}"
} > "${OUT}/build_inputs"
arm-none-eabi-size -t "${OUT}/libmicroros.a" | tail -1
sha256sum "${OUT}/libmicroros.a"
echo "done: ${OUT}"
