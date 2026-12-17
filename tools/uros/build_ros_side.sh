#!/bin/bash
# SPDX-License-Identifier: MIT
#
# The ROS 2 side of the Renode micro-ROS tests: a workspace with the micro-ROS agent (built from source at the commit of ros_side.env), micro_ros_msgs and the interface package
# openamr_base_msgs (openamrobot-interfaces at the commit of versions.env). Run on an Ubuntu 24.04 machine with ROS 2 Jazzy installed (ros-jazzy-ros-base) and sudo:
#
#   bash tools/uros/build_ros_side.sh "$PWD/ros_ws"
#
# Result: <workspace>/install/setup.bash (the tests source it; it chains to /opt/ros/jazzy). The agent fetches the Micro-XRCE-DDS-Agent at the tag that its own CMake names.
# No -u: the ROS 2 setup scripts read variables that they do not set.
set -eo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
# shellcheck disable=SC1091
source "${HERE}/versions.env"
# shellcheck disable=SC1091
source "${HERE}/ros_side.env"

WS="$(realpath -m "${1:-$PWD/ros_ws}")"
export DEBIAN_FRONTEND=noninteractive

sudo apt-get install -y --no-install-recommends git curl ca-certificates cmake build-essential python3-colcon-common-extensions python3-rosdep python3-vcstool \
    libasio-dev libtinyxml2-dev libssl-dev > /dev/null

rm -rf "${WS}"
mkdir -p "${WS}/src"
git clone --quiet https://github.com/micro-ROS/micro-ROS-Agent.git "${WS}/src/micro_ros_agent"
git -C "${WS}/src/micro_ros_agent" checkout --quiet "${UROS_AGENT_SHA}"
git clone --quiet https://github.com/micro-ROS/micro_ros_msgs.git "${WS}/src/micro_ros_msgs"
git -C "${WS}/src/micro_ros_msgs" checkout --quiet "${UROS_MSGS_SHA}"
mkdir -p "${WS}/src/openamrobot-interfaces"
curl --fail --silent --show-error --location --retry 5 "https://codeload.github.com/openAMRobot/openamrobot-interfaces/tar.gz/${UROS_INTERFACES_SHA}" | tar -xz -C "${WS}/src/openamrobot-interfaces" --strip-components=1
# Only the base messages: the navigation and UI packages are not part of this interface and need packages that the tests do not.
rm -rf "${WS}/src/openamrobot-interfaces/ros2/openamr_nav_msgs" "${WS}/src/openamrobot-interfaces/ros2/openamr_ui_msgs"

# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init > /dev/null
rosdep update --rosdistro jazzy > /dev/null
rosdep install --from-paths "${WS}/src" --ignore-src -y -q --rosdistro jazzy > /dev/null

cd "${WS}"
colcon build --base-paths src --packages-up-to micro_ros_agent openamr_base_msgs --event-handlers console_cohesion-
test -f install/setup.bash
{
    echo "micro-ROS-Agent ${UROS_AGENT_SHA}"
    echo "micro_ros_msgs ${UROS_MSGS_SHA}"
    echo "openamrobot-interfaces ${UROS_INTERFACES_SHA}"
    dpkg-query -W -f='ros-jazzy-ros-base ${Version}\n' ros-jazzy-ros-base
} | tee install/ROS_SIDE_INPUTS
