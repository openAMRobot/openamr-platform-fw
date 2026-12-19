# libmicroros for the STM32H723 images

`build_libmicroros.sh` builds micro-ROS Jazzy for the Cortex-M7 of the base controller and puts `libmicroros.a` and the headers in a directory; CMake is then given that directory
(`-DOAMR_MICROROS_LIB_DIR=<dir>`) and the image links the micro-ROS client (`board_uros.c`). Without the variable the image has no ROS code.

```
docker run --rm -v "$PWD:/work" -w /work "$(. tools/uros/versions.env && echo $UROS_ROS_IMAGE)" bash tools/uros/build_libmicroros.sh /work/libmicroros
cmake --preset Release-Robot -DOAMR_MICROROS_LIB_DIR=$PWD/libmicroros   # in boards/stm32/OpenAMRobot
```

| File | What |
|---|---|
| versions.env | every pinned input: the ROS 2 Jazzy image (by digest), micro_ros_setup (commit), openamrobot-interfaces (commit of the PR #38 branch: the package openamr_base_msgs), the Arm toolchain (URL and SHA-256), the compiler flags |
| colcon.meta | the options of the micro-ROS packages: custom framed transport, no UDP, TCP or serial profile, 2 publishers, 4 subscriptions, stream history 4, entity creation and destroy timeouts and the reliable publish timeout 1000 ms (the library default, now named key by key and checked against the generated config.h: tools/ci/check_uros_rmw_config.py) |
| toolchain.cmake | the cross-compilation file (from micro_ros_stm32cubemx_utils, jazzy) |
| build_libmicroros.sh | the build; writes libmicroros.a, include/, built_packages (remote and commit of every repository that went in), available_ros2_types, build_inputs |
| ros_probe.py | the ROS 2 node of the Renode tests (the host side) |
| ros_side.env, build_ros_side.sh | the host side of the Renode tests: the micro-ROS agent built from source at the commit the platform manifest pins (7c932329, there is no binary package for Jazzy), micro_ros_msgs, and openamr_base_msgs, into a ROS 2 workspace whose install/setup.bash the tests source (cached in CI by these files) |

What is pinned and what is not: the container, micro_ros_setup, the interface package and the toolchain are. The ROS 2 packages that `create_firmware_ws.sh` clones from the jazzy branches are **not** pinned by
upstream: the build records their commits in `built_packages`, and the CI job prints them in its summary and keeps the library as an artifact; the Actions cache key of the library is the hash of versions.env and the three build files, so the
same inputs give the same library until a file here changes. A bit-for-bit reproducible library is not claimed.

The library is built by the workflow `firmware-microros-lib.yml` (called by the Renode workflow, also runnable by hand) and cached by the content of `tools/uros`.
