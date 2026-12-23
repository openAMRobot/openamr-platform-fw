# micro-ROS client and the status topics (Phase 2, step 2.4)

Status: **the client and the two status topics are in the firmware; what ran is Renode against a real micro-ROS agent and a ROS 2 Jazzy node in CI, never a robot.** The numbers
in section 7 are filled from those runs (the evidence document of the step has the CI links).

Sources: the I8 interface package `openamr_base_msgs` of openamrobot-interfaces **PR #38 (open, a proposal, not approved)** at commit 04981e825c312f0b359d8dd1a44a0261c89ce354 (BaseStatus,
BaseAuxStatus, BaseFault, BaseSubsystemStatus, BaseMotionConstraint; CONTRACT.md: I8 rev 3 frozen on 6 Nov, the rev 4 and rev 5 addenda); micro-ROS Jazzy (micro_ros_setup, rclc, the
Micro XRCE-DDS client over a custom framed transport); decision D-24 and #95 for the drive path that the status reports. No field is redefined: the firmware fills the fields
of the message, and the ones it cannot know stay at the message's 0 (UNKNOWN).

## 1. The pieces

```text
board_motion_obs()      what the motion path observes after each pass (supervisor, drive, host, Y32, wheel speeds)
  -> oamr_base_status   firmware/base_status: the content of both messages as plain C, the pacing (10 Hz, 5 Hz, sequence +1), base_stopped, the boot identity
  -> board_base_status  the filled messages (board_base_status_msg / _aux_msg), the record by symbol (board_base_record)
  -> board_uros         the micro-ROS client: session, publishers, subscriptions; fills the host struct
  -> board_transport    the UART byte path: receive interrupt into a ring, transmit interrupt out of a ring (no DMA, no IDLE flag)
```

The messages are **filled every period whether or not a host is connected** (the record shows them, and the Renode tests read them there); the client publishes the latest one that is
pending. A message that the client could not publish before the next one was filled is replaced and counted (`overwritten` in the record): the host sees a gap in the sequence.

**How a client lives in a main loop without an RTOS.** `board_loop_pass()` is a full pass of the loop (`board_loop_service()`: the clock, the inputs, the sense, the drive path, the status, and the
watchdog refresh as its last step, as one cycle of the loop gate) followed by `board_uros_poll()`. Everything of the client that can wait for the agent (the session creation, a ping, a
publish, the destruction of an entity) waits inside the transport's read and write, and those **run `board_loop_service()` while they wait**. So the CAN, the drive, the supervisor, the Y32 stop
and the refresh of the watchdog go on, with the same checks, whatever the agent does; a client call that never reaches the transport is a hang of the loop, and the independent watchdog resets
the controller (the Debug image has a test for it). The client never calls `board_loop_service()` from an interrupt and `board_loop_service()` never calls the client.

## 2. The topics

| Topic | Type | Direction | QoS | Rate | Notes |
|---|---|---|---|---|---|
| `/base/status` | `openamr_base_msgs/BaseStatus` | published | reliable, transient-local, depth 1 | 10 Hz, stale after 0.5 s (the consumer's limit) | boot_id, sequence, monotonic_us, the fault list (codes of the group 18001..) |
| `/base/aux_status` | `openamr_base_msgs/BaseAuxStatus` | published | reliable, transient-local, depth 1 | 5 Hz, stale after 0.6 s | boot_id, sequence, the lift permit as UNKNOWN placeholders |
| `/cmd_vel` | `geometry_msgs/Twist` | subscribed | best effort | the host's rate | each message is one command: payload, then `cmd_seq` + 1 in the host struct |
| `/base/host_heartbeat` | `std_msgs/UInt32` | subscribed | reliable | the host's rate | **the counter** is copied into `host_hb_seq`: a value that does not change is no heartbeat |
| `/base/enable_request` | `std_msgs/UInt32` | subscribed | reliable | on a request | **the counter** is copied into `enable_seq`: a change is one request, the same value again (at 2 Hz) is nothing |
| `/base/fault_reset_request` | `std_msgs/UInt32` | subscribed | reliable | on a request | (18 Dec) **the counter** is copied into `fault_reset_seq`: a change is one request to reset a latched drive fault; an enable request never resets a fault and this request never enables |

The names of the last three (`/base/host_heartbeat`, `/base/enable_request`, `/base/fault_reset_request`) are **PROVISIONAL**, to be aligned with the host owners (the Jetson-side software that publishes them). Interfaces issue #51 is the proposed UI operator heartbeat for C7; it is NOT the Jetson to H723 session and does not define these topics. The I8 challenge/response and the session epoch are **not in this phase** (owner, 18 Dec); the contract says the wire details of the session live in I8.
Freshness is the local receipt time (the firmware's 64-bit clock when the message is taken from the executor); a ROS or header timestamp is never used, and `header.stamp` of the published
messages is not set.

## 3. What the status says, and what it does not

| Field | Value | Why |
|---|---|---|
| `controller_id`, `firmware_version`, `contract_version` | "stm32h723_gate_b", the commit of the tree, 1 | the message's own examples; the commit is passed by CMake |
| `boot_id` | a 32-bit identity, never 0, **+1 at a warm reset, a hash at power-up** | the contract: it changes on every boot. The hash is of what the SRAM powered up with, the unique device ID and the reset flags: different with probability, not by proof. TODO(Evans): the RNG, if it is enabled in the clock tree |
| `sequence`, `monotonic_us` | +1 per message, the 64-bit clock | |
| `state` | READY with the drive configured and no fault, FAULTED with a fault of severity FAULT, DEGRADED with a warning only, INITIALIZING before the drive is configured | derived from the fault list as the contract says |
| `operating_state` | LOCKED until the supervisor is enabled, RUN while it is | E-01 rev 4: boot is LOCKED, RUN needs motion allowed. CHARGING, INHIBITED, CHARGER_FAULT are not produced |
| `readiness`, `ui_stop_active`, `host_stop_active`, `base_estop_pressed`, `reset_pressed`, `reset_required`, `charge_inhibit_active`, `charger_fault`, `session_epoch_counter` | UNKNOWN (0) | the readiness latch, UI Stop, the E-stop and RESET contact inputs (removed by Architecture E), the charger and the session are not implemented in the firmware: unknown is never healthy |
| `command_acceptance`, `recovery` | ACCEPTING in RUN, else REJECTING; REQUIRED after any stop, NOT_REQUIRED in RUN, UNKNOWN at boot | a stop needs a new enable request (step 2.2 part B) |
| `host_link` | OK with a live host heartbeat, else LOST | |
| `applied_command_*` | the twist after the limits and the ramp while the supervisor is enabled or stopping; OK, TIMEOUT (non-latching) or INHIBITED | |
| `safety_ok` | the **Y32 diagnostic**: YES closed, NO open, UNKNOWN unknown or not settled | diagnostic only, not a safety input |
| `faults` | 18001 command timeout, 18002 host link lost, 18003 driver comm lost, 18004 driver fault, 18005 feedback invalid, 18010 safety input unknown, 18012 PNOZ diagnostic not enabled, 18023 drive config mismatch | with severity, source, lifecycle (ACTIVE or LATCHED) and `inhibits_motion` |
| `subsystems`, `constraints` | the motor driver and the encoders; the speed ceiling | |
| `reset_cause`, `reset_flags_raw` | the decoded cause (power-on, brown-out, watchdog, software, pin) and the raw RCC_RSR flags captured at boot | decision 6 of the proposal is open |
| `BaseAuxStatus.lift_permit` | OBS_UNKNOWN, reason UNKNOWN (1), max age 0 | Phase 3 produces it. A zero maximum age is invalid in the contract and says "no permit exists yet" |

**base_stopped** (provisional pending B5): both wheels below 1 r/min for 500 ms from the drive's velocity feedback (settings `OAMR_BASE_STOPPED_RPM_X100`, `OAMR_BASE_STOPPED_HOLD_MS`); invalid feedback is
not stopped. **The proposal's messages have no field for it** ("base-stopped evidence is not defined as a message in this candidate"), so it is in `board_base_record` and the C interface
(`board_base_stopped()`) only. The Y32 state has a field in BaseStatus (`safety_ok`), not in BaseAuxStatus.

## 4. The public interfaces that other work builds on

Stable from the step 2.4 push; a change needs a note in the commit message:

- the host struct `board_host_if` (`oamr_host_if_t`, 24 bytes: `linear_mps`, `angular_rps`, `cmd_seq`, `host_hb_seq`, `enable_seq` at 16, and since 18 Dec `fault_reset_seq` at 20) and its rules ([zlac-motion-path.md](zlac-motion-path.md) section 2);
- the observations `oamr_base_obs_t` (`board_motion_obs()`): supervisor state and stop cause (`oamr_motion_state_t`, `oamr_stop_cause_t`), drive state, wheel speeds, Y32, host liveness; and `board_motion_record`
  and `board_drive_record` (symbols, word indexes in the headers);
- the loop: `board_loop_pass()`, `board_loop_service()` (the pass without the client; the only place that refreshes the watchdog), the checks `OAMR_LOOP_CHECK_CLOCK`, `_INPUTS`, `_SENSE`
  of the loop gate (`_COMMS` is still reserved);
- the CAN1 API of `board_can.h` (`board_can1_start`, `_send`, `_tx_ready`, `_pop`, `_poll_state`); there is no CAN2 or CAN3 API yet;
- the status structs `oamr_base_status_t` and `oamr_base_aux_t`, `board_base_status_msg()`, `board_base_aux_msg()`, `board_base_stopped()`, `board_base_boot_id()`.

## 5. Memory and the build

The client allocates its session and entities from the newlib heap (`_sbrk` in DTCM): `_Min_Heap_Size` is 0x8000 in the linker script (and `ProjectManager.HeapSize` in the .ioc, kept equal), a build-time check
that 32 KB are left above the .bss and below the stack. The linker script has a `.noinit` section after .bss (the boot counter). **Both are hand edits that a CubeMX regeneration would remove:** items 7.1 and
7.2 of [h723-cubemx-checklist](../../bringup/h723-cubemx-checklist.md). The library is built by `tools/uros/build_libmicroros.sh` in the pinned ROS 2 Jazzy container ([tools/uros/README.md](../../../tools/uros/README.md)); an
image links it only when CMake is given `OAMR_MICROROS_LIB_DIR`, and without it there is no ROS code in the image.

**The timeouts of the library (finding H5 of the independent firmware audit, 18 Dec).** The time that the client waits for the agent to confirm the creation of one entity (the session, the node, a publisher, a subscription) is a value of the **build of libmicroros**
(`RMW_UXRCE_ENTITY_CREATION_TIMEOUT`, `RMW_UXRCE_ENTITY_DESTROY_TIMEOUT` and `RMW_UXRCE_PUBLISH_RELIABLE_TIMEOUT` in `tools/uros/colcon.meta`), not a setting of the firmware. Until 19 Dec `oamr_base_config.h` said 200 ms
(`OAMR_UROS_SESSION_TIMEOUT_MS`), nothing used that macro, and the library ran at its default of **1000 ms** (the generated `config.h` of every library built so far shows 1000 for all three). The effective value is kept at 1000 ms;
the claim of 200 ms is gone. What now keeps the numbers from drifting apart: the three keys are named one by one in `colcon.meta`; `board_uros.c` has a `_Static_assert` of the firmware's macros
(`OAMR_UROS_ENTITY_CREATION_TIMEOUT_MS`, `OAMR_UROS_ENTITY_DESTROY_BUILD_MS`) against the library's own `rmw_microxrcedds_c/config.h`, so a library built with other values does not link into an image; the library workflow runs
`tools/ci/check_uros_rmw_config.py` on the generated `config.h` (a key that the library's CMake does not know is ignored without a word, the generated file is the proof); the board-number dump of the Renode tests carries
`microros_entity_creation_timeout_ms`. The entity wait runs the main-loop service (`t_read`), so a creation that the agent never answers ends after the timeout and the safety path and the watchdog refresh go on meanwhile. **1000 ms is PER ENTITY (owner, Evans, 19 Dec)**: it is not a deadline for the whole creation or for the session (the creation is nine stages, and the Renode figures below are a few tens of milliseconds with an agent that answers); the destruction of an entity does not wait (the destroy session timeout of the context is overridden to 0 in `board_uros.c`, so the library's destroy timeout is not used for a lost agent), and a reliable publish waits at most `OAMR_UROS_PUBLISH_TIMEOUT_MS` (20 ms), not the library's 1000 ms.
**The creation in parts** is in the record (`board_uros_record`, version 2): `handshake_us` (the ping), `support_init_us` (the session), `entities_us`, `create_us_max`, `create_max_gap_us` (the longest time between two passes of the main loop
during a creation), `create_stage_now` (the stage that is running, 0 when none) and `attempts`. **Measured in Renode** (CI run of 2fd5638, job 155691801496 of the micro-ROS tests, the two images at 115200 and 921600 baud, an agent that answers at once, virtual time): a whole creation takes 39.3 to 40.0 ms (ping 1.4 ms, session 1.7 ms, entities 37.6 to 38.3 ms); the longest time between two passes of the main loop during it was 9.8 and 15.3 ms (the stall budget is 45 ms); with the agent stopped (SIGSTOP) inside the creation of the first publisher the wait ended after 1014 ms (the entity timeout of 1000 ms plus 14 ms) and the longest gap between two passes was 5.1 to 5.3 ms. These are the figures of a model and of an agent on the same machine, not of a Jetson. **Open (TODO(Evans)):** whether 200 ms should bound one entity instead of 1000 ms; the numbers in a Renode run say how long a
creation takes with an agent that answers at once (job logs of "The Session Is Created In Parts With The Loop Serviced Between Them"), not what a Jetson under load needs.

**The creation is undone only for what was created** (additional item to H5). The nine stages (session, node, the two publishers, the four subscriptions, the executor) are recorded in a sequence (`oamr_stage_seq`, `firmware/transport`, with a host test): a stage is marked when it succeeded, and
the teardown of a lost agent or of a failed creation releases the existing stages from the highest to the lowest, once each, a failing release counted in `destroy_errors` and the teardown going on. Before, the teardown called the finaliser of every entity,
including those that a failed creation never made. The record has `stages_created` (the mask at the end of the last creation, before its teardown) and `teardowns`.

## 6. What the tests do and do not prove

They run the firmware as it is flashed (the same ELF) in Renode with a **real** micro-ROS agent (Jazzy, built from source at the commit the platform pins) on a pseudo-terminal of the UART and a ROS 2 node that subscribes the two status topics
with the publisher's QoS and publishes the four inputs: the session is created, the topics arrive at their rates with the sequence counting by one and no gap longer than the stale limits, a /cmd_vel
over ROS gives the velocity frames on CAN1, a killed and restarted agent is found again, and (Debug image) a hang of the main loop resets the controller. Renode has no bit timing, no real UART errors and
no electrical layer; the agent runs in real time against virtual time (the test paces them); the host side is the test node, not the Jetson, and nothing proves that a Jetson with its UART header
reaches the controller. The first power-up checklist has the items for that (41, 42 and 43).
Two tests cover the creation (H5): "The Session Is Created In Parts With The Loop Serviced Between Them" (the parts are timed, one attempt, no failure, the main loop is never left for more than 45 ms, the design budget of a stall (it was 90 ms in the first version; the CI measured 5 to 22 ms)) and "A Delayed Creation Is Bounded By
The Entity Timeout And The Loop Goes On" (the agent is stopped with SIGSTOP while an entity is being created: the creation fails after the entity timeout, once, the tick goes on, and a new agent is found). Renode has the agent in real time against virtual
time, so these bound the firmware's own waiting, not the delay of a real Jetson.

## 7. Link load and the baud rate

Measured in CI by the test "The Link Load Is Measured" (ten seconds of virtual time, both topics at their rates, /cmd_vel and the heartbeat at 20 Hz, the enable counter at 2 Hz, the agent confirming
every reliable message), jobs 154714046695 (4360238) and 154762152209 (1a95d3b), the two runs give the ranges:

| Build baud | The controller sends | The controller receives | Of the line (10 bits a byte) |
|---|---|---|---|
| 115200 | 3424 to 3852 B/s | 2571 to 4422 B/s | **29.7 to 33.4 %** and 22.3 to 38.4 % |
| 921600 | 3428 to 3867 B/s | 2577 to 4503 B/s | 3.7 to 4.2 % and 2.8 to 4.9 % |

Rates seen by the probe in the run of 4360238: /base/status 10.0002 Hz (longest gap 101 ms) and /base/aux_status 4.9999 Hz (longest gap 201 ms) at 115200; 10.0007 Hz (101 ms) and 5.0005 Hz (201 ms) at 921600;
no skipped sequence number, no byte refused by the transmit ring, no write timeout. About 3.4 kB/s out is the 15 messages a second (about 230 bytes each, with the framing and the reliable-stream
traffic) plus the heartbeats of the stream.

**Decided 18 Dec (owner): 115200 is the default and 921600 stays a build option until it has been tested on the real UART of the Jetson (first power-up item 41).** 115200 carries today's content with 60 % of the line free in each direction, so it is enough for the first power-up and is the default. A longer fault list
(up to 16 faults, 16 subsystems and 8 constraints in one message: not measured, a few hundred bytes more), a second subscribed topic or an error rate on a real cable would use that margin; 921600 gives a factor 8 and costs nothing
in the firmware (a build setting), but its error rate on the real UART header of the Jetson is not known (first power-up item 41). The baud rate stays a build setting
(`OAMR_MICROROS_UART_BAUD`: 115200, 230400, 460800, 921600); the images of CI are built at 115200 and at 921600, and both pass the same tests.

## 7b. The slots of the client

The library's pools are static (`tools/uros/colcon.meta`): `RMW_UXRCE_MAX_NODES` 1, `_MAX_PUBLISHERS` 2, `_MAX_SUBSCRIPTIONS` 4, `_MAX_SERVICES` 1, `_MAX_CLIENTS` 1, `_MAX_HISTORY` 4 (the topics are publishers plus subscriptions, 6). The client uses one node, two publishers (/base/status,
/base/aux_status) and four subscriptions (/cmd_vel, /base/host_heartbeat, /base/enable_request, /base/fault_reset_request), and its executor has four handles: **there is no spare subscription or publisher slot.** A fifth subscription (for example the ArmStatus
topic that a later step may want) needs `RMW_UXRCE_MAX_SUBSCRIPTIONS` 5, a fifth executor handle and a rebuilt library (a changed `colcon.meta` changes the cache key of the library workflow); without that the creation fails in that stage **every time it is
tried** and the controller never connects. `board_uros.c` has `_Static_assert`s of the slots it uses against the generated `config.h`, so a library with fewer slots stops the build instead of failing at run time. What a fifth subscription would cost in RAM
(history slots, the message buffers) is not measured. TODO(Evans): the budget of subscriptions the base controller must carry in this phase.

## 8. Open points

0. Publishing on a reliable stream waits for the agent's confirmation (`OAMR_UROS_PUBLISH_TIMEOUT_MS`, 20 ms): with a wait of 0 the library reports an error for every message although it was sent. The wait runs the main-loop service, so the safety path is not delayed by it; a message that is not confirmed in time is kept and sent again before any newer one, with the same sequence number (a consumer may see a repeat, never a skip). The session ends after two pings without an answer or after 5 s of failed publishes (`OAMR_UROS_PUBLISH_STALL_MS`).
1. The names and types of the three subscribed topics (`/base/host_heartbeat`, `/base/enable_request`, `/base/fault_reset_request`): provisional, to be aligned with the host owners (interfaces #51 is the UI operator heartbeat for C7, not the Jetson to H723 session). The I8 challenge/response and the session epoch are not in this phase (owner, 18 Dec).
2. The fields that PR #38 does not have: base_stopped, and the Y32 state in the aux message; a decision on a field or a separate topic for the base-stopped evidence (Decisions 1 and 8 of the proposal).
3. The RNG for the boot identity; the reset-cause mapping (decision 6); the stale limits are the consumer's and are not enforced here.
4. The micro-ROS agent for the robot runs on the Jetson (platform-manifest pins the source of micro_ros_agent at 7c932329); CI builds the agent from source at that same commit (tools/uros/build_ros_side.sh; the Debian package ros-jazzy-micro-ros-agent does not exist) together with micro_ros_msgs and openamr_base_msgs, and caches the result.
