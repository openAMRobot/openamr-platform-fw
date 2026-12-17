# H723 base controller, Phase 2 step 2.4: micro-ROS client and status topics, build, Renode and CI evidence

Step 2.4 of Phase 2: `/base/status` at 10 Hz and `/base/aux_status` at 5 Hz from the controller, `/cmd_vel`, a host heartbeat and an enable request from the host into the PART B host struct, over a
micro-ROS client on the UART of the Jetson. What it does, the settings and the open points are in [micro-ros-status](../hardware/stm32h723/micro-ros-status.md). **Renode is not the robot**: the agent and the ROS 2
node are real, the UART header of the Jetson, the cable and the electrical layer are not (first power-up items 33 to 35).

## Tools and pins

| What | Version or commit |
|---|---|
| arm-none-eabi-gcc | Arm GNU Toolchain 13.2.rel1, 13.2.1 20231009 (the tarball and SHA-256 of the other workflows) |
| host gcc | 13.3.0 with AddressSanitizer and UndefinedBehaviorSanitizer; CMake 3.31.6, Ninja 1.12.1 |
| libmicroros build | container `ros:jazzy-ros-base` at the digest 72ddfbf0…, micro_ros_setup 38bab801, the toolchain above; the library is `688f06ec…` (12306618 bytes) for the colcon.meta of a724772; ROS 2 repositories that upstream does not pin: the lock is the file `built_packages` of the artifact |
| interface | openamrobot-interfaces PR #38 (open, proposed), head 04981e825c31: `openamr_base_msgs`; I8 rev 3 and the rev 4 and 5 addenda; no field redefined |
| micro-ROS agent in the tests | micro-ROS-Agent at 7c932329 (the commit the platform manifest pins), micro_ros_msgs at b1ef8520, built from source in CI (`tools/uros/build_ros_side.sh`: there is no Debian package for Jazzy), ROS 2 Jazzy from apt |
| Renode / Robot | 1.17.1 (the action builds the revision e91f8232) / Robot Framework 6.1.1 |

## The commits of step 2.4 (remote SHAs)

| Commit | Content |
|---|---|
| `a724772` | `firmware/base_status`: the status content, base_stopped, boot_id; 11 host tests, 123 checks |
| `1e134ba`, `0787cce` | libmicroros built in CI from pinned inputs (`tools/uros`, `firmware-microros-lib.yml`); the first run stopped at `set -u` (a ROS 2 setup script), fixed in `0787cce` |
| `9601f24` | the board client: UART byte transport with an interrupt TX ring, `board_uros`, `board_base_status`, the loop, the build settings, the Robot tests and the three micro-ROS images |
| `137cb96`, `2537cca` | the agent built from source (the Debian package does not exist), the micro-ROS tests in a job of their own, only `openamr_base_msgs` of the interface repository |
| `b8d20e0`, `f20baae`, `531ab86` | the logs of the agent and the probe, and the record of the client, on the console of a failed micro-ROS test; the ROS side cached as soon as it is built |
| `c481b19`, `0e67c05` | the agent started from its workspace; python3-numpy; the probe on the system Python |
| `6a65ada` | **the cause of the dropped sessions**: a reliable publish needs a delivery wait (below) |
| `4360238` | the entity creation waits up to 1000 ms; the probe's queue is deeper than the publisher's |
| this commit | the numbers and the document |

## Findings that the first CI runs gave

1. **rmw_publish returns an error on a reliable stream unless the agent confirms within the publisher's session timeout.** I had set the timeout to 0 so that a publish never waits; the library then reported an
   error for every message (the data was sent: the agent created the entities and received the messages), and after 20 errors in a row the client dropped the session and made a new one. The record of the
   client (`publish_errors` 25 a second, `last_error` 1) and the source of `rmw_publish` showed it; the contract fixes the QoS as reliable (CONTRACT.md, "QoS and publish behavior"), so the timeout is 20 ms
   (`OAMR_UROS_PUBLISH_TIMEOUT_MS`). The wait is a run of the transport's read, which runs the main-loop service (Y32, supervisor, watchdog), so the safety path is not delayed by it.
2. The probe subscribed with the contract's depth of 1 and lost a message that its executor had not taken before the next arrived (a gap of one in the sequence). The probe's queue is 100 deep; the publisher keeps depth 1.
3. One creation of the entities on the 921600 image failed at the /cmd_vel subscription after 200 ms (the agent was slow under load): the creation timeout is 1000 ms (the agent is pinged first, so a missing agent costs 40 ms).
4. The CI scaffolding took more runs than the firmware (no Debian agent package, `set -u` in ROS 2 setup scripts, the agent started without its workspace, numpy not seen by the runner's Python, a malformed
   dump keyword). Each is a commit above; none changed the status content or the safety path.

## Results at `4360238`

Host tests (gcc 13.3.0, ASan and UBSan): common 1 of 1, drive 15 of 15, transport 2 of 2, base_io 15 of 15, motion 2 of 2, base_status 1 of 1 (11 tests, 123 checks). Cross-builds with arm-none-eabi-gcc 13.2.1 (text, data, bss,
without the library, local and CI): Release 61112/96/51520, Release-X3 61120/96/51520, Release-Robot 61112/96/51520, Release-Robot-921600 61184/96/51520 (bss includes the 32 KB heap reserve and the 2 KB TX ring);
with the library: Release-Robot-Uros 143784/37712/70672, Release-Robot-921600-Uros 143864/37712/70672, Debug-Robot-Uros 196552/37712/70680. The memory, DMA and FDCAN checks pass on every image.

Robot suite, CI job `renode-boot` (six images, the whole of PART B and the four status-record tests: rates and content of the fill, pacing, base_stopped, the Y32 fault) and job `renode-uros` (three images, the tests tagged
`uros`; every other test skips there):

| Test (tag uros) | What it checks | Result |
|---|---|---|
| The Agent Connects And The Status Topics Arrive At Their Rates In Order | one session; /base/status 10.0002 Hz (longest gap 101 ms) and /base/aux_status 4.9999 Hz (201 ms) at 115200, 10.0007 Hz and 5.0005 Hz at 921600; boot_id the controller's; no skipped sequence number; the lift permit UNKNOWN | pass on both |
| A Command Over ROS Reaches The CAN Frames | the heartbeat, /cmd_vel and the enable counter fill the host struct; the supervisor enables; the velocity targets at the drive model are those of the twist; the same enable counter again is not a new request | pass on both |
| A Restarted Agent Is Reconnected | the agent is killed (the client notices) and a new one is found; the sequence goes on counting by one | pass on both |
| The Link Load Is Measured | 29.7 % of the line sent and 22.3 % received at 115200 (3424 and 2571 B/s); 3.7 % and 2.8 % at 921600; no refused byte, no write timeout | pass on both |
| A Hang Of The Main Loop Resets The Controller Into The Safe State | Debug image only (`board_debug_stall_request`): the watchdog resets the controller about 100 ms after the last refresh (uwTick restarts), the reserved outputs never go high, the supervisor is disabled and the drive's brake never released after the reset, and the client connects again | pass |

ELF files that Renode ran in the micro-ROS job (SHA-256): Release-Robot-Uros `eb9e0746e73f9bf15693ee1233630e719ed84f6332202c58e1aea545387ea516`, Release-Robot-921600-Uros
`d1a64d731349041acf94cc101b6c80a0bc8d5a2f2f4be7afbe41b9a4acf35620`, Debug-Robot-Uros `3e80fb2654c59740326cb33f2888a0971216713a21d9808a9c8546d8b759f223`. The six images of `renode-boot` are listed in its
step summary ("ELF SHA-256").

## Core diff against the step 2.1 base (64b5848)

`git diff 64b5848 --stat -- firmware/drive_core firmware/common firmware/drive tests/host/common tests/host/drive`: the same seven files, 2002 insertions and 5 deletions, as at the end of PART B. **Step 2.4 changed nothing in the core
directories.**

## CI (PR #97)

| Job | Run |
|---|---|
| libmicroros (cache hit or build, artifact `libmicroros`) | [4360238](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50168863760/job/154711221234) |
| Renode micro-ROS tests (real agent, ROS 2 Jazzy) | [green, 3 images](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50168863760/job/154714046695) |
| Renode boot tests (six images) | [green, six images](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50168863760/job/154711220560) |
| STM32H723 Release / Debug | [Release](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50168863369/job/154711220243) / [Debug](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50168863369/job/154711220848) |
| Host module tests | [green](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50168863547/job/154711221506) |

Red jobs on the way (each commit above has its job): `1e134ba` libmicroros (`set -u`), `9601f24` and `137cb96` to `531ab86` the micro-ROS job (the findings above).

## What is not proven

The Jetson, its UART header, the cable, the error rate of the link at either baud rate, the I8 session protocol (not implemented), the topic names of the three subscriptions (provisional), a stale-data
consumer, the lift permit (placeholders), the RNG of the boot identity on a real power-up (hash of the SRAM pattern, the unique ID and the reset flags), and base_stopped (provisional, settings). The fields that the
proposal does not have (base_stopped, a Y32 field in the aux message) are open points for the owner.
