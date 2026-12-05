# Renode end-to-end tests of the H723 images

`tools/renode/run_e2e.sh` boots the real STM32H723 ELF (the same file that is flashed, not a host
build) in Renode 1.16.1 and drives it like the robot. Then it runs the pytest scenarios in
`tests/renode_e2e/`.

**Nothing here is hardware or safety evidence.** The rig checks that the firmware logic, the
CANopen traffic and the micro-ROS contract behave as the sources say, on a CPU model. See
"Model limits" below.

## The rig

```
real ELF in Renode (STM32H743 platform + tests/renode/stm32h723-additions.repl)
  FDCAN1 - CAN hub - SocketCAN bridge - vcan0 - ZLAC8015D emulator (tools/can_sil, commissioned)
  FDCAN3 - CAN hub - SocketCAN bridge - vcan1 - CTL-017 node (upperbody-fw ctl017_sim)
  USART3 - pty (CreateUartPtyTerminal) - micro-ROS agent (serial, 115200) - DDS - rclpy probe
```

- Renode 1.16.1 portable dotnet build, SHA-256
  `00e113cdbd0f5354cf2f64bbe3f5a070d8958409542fca66e45ac97d982938c0`. Renode 1.16.1 has
  `machine CreateSocketCANBridge`, so the existing emulators run unchanged on vcan.
- CTL-017: `tools/ctl017_sim` of openamr-upperbody-fw, branch
  `night-shift/fw6-lift-node-fix-2026-12-04` (PR #22), built for the host. It runs the node
  application and CANopen dictionary. Arguments are the test values of that repository's
  `tests/ctl017_vcan`.
- Agent: `microros/micro-ros-agent:jazzy` in docker (`--net host`), or a local binary through
  `OAMR_E2E_AGENT_BIN`. The client uses DDS domain 0, which is the rclc default.
- Images:
  - a: `zltech_canopen-micro-ROS-Release` (`OAMR_ZLAC_DEVELOPMENT_CALIBRATION=ON`).
  - b: `zd_pwm_encoder-micro-ROS-Release` with `-DOAMR_ZD_FAKE_COUNTERS=ON`. This is the
    no-output adapter: encoder counts come from the `app_zd_mailbox` RAM fields.
  - libmicroros for both images comes from `tools/uros/build_libmicroros.sh`. Image b uses
    `colcon-zd.meta`.
- Timing: the image polls in its main loop and never sleeps, so Renode runs as many
  instructions as the host allows. The CAN emulators and the agent run in wall time. Two
  settings keep both clocks close together:
  - `cpu PerformanceInMips` (`OAMR_E2E_MIPS`, default 6) sets the instructions per virtual
    second.
  - `e2e_throttle` (`tools/renode/e2e_time.py`) stops virtual time from running ahead of
    wall time.

  On a 2-core runner, virtual time runs at about 0.75 x wall time. Every
  `results.jsonl` line of `test_status_rate` records both clocks. Firmware timeouts are
  therefore measured on a clock about 25 % slower than the emulators' heartbeats.
- `e2e_clock` makes the SysTick input follow each `SystemCoreClock` write, so one HAL tick is
  one virtual millisecond. Renode's H7 RCC model has no PLL, so the HAL computes 4 MHz or
  64 MHz. The clock tree itself is not checked.

## Running it

```
tools/renode/run_e2e.sh                   # setup if missing, then all scenarios, both images
OAMR_E2E_IMAGES=a tools/renode/run_e2e.sh -k cmd_vel
tools/renode/run_e2e.sh --setup-only
```

Needs: Ubuntu 24.04, ROS 2 Jazzy in `/opt/ros/jazzy`, docker, `gcc-arm-none-eabi`,
`can-utils`, `python3-can`, `python3-pytest`, cmake, ninja, git, curl, and sudo to create
vcan0 and vcan1. Everything the script builds is cached in `OAMR_E2E_CACHE` (default
`build/renode_e2e`): Renode, both libmicroros builds (about 15 min each the first time), both
ELFs, `openamr_base_msgs` for the host and `ctl017_sim`.

The artifacts of each image are in `$OAMR_E2E_OUT/<image>/` (default
`build/renode_e2e/out`):

| File | Content |
|---|---|
| `renode.log` | Renode monitor and log |
| `e2e.resc` | the script that was run |
| `vcan0.candump.log`, `vcan1.candump.log` | `candump -L` traces of both buses |
| `agent-N.log` | micro-ROS agent log, one per agent start (`-v4`) |
| `ctl017_sim.log` | CTL-017 node log |
| `topics.jsonl` | every `/base/status`, `/base/aux_status` and `/odom/unfiltered` message, with host time |
| `results.jsonl` | the evidence each test recorded |

## Scenarios and what each one proves

All scenarios of one image share one boot and run in file order. Every scenario that breaks
something restores it before it returns.

| Test | Image | Proves (on the model) |
|---|---|---|
| `test_boot_identity` | a, b | The image boots on the H743 model, a micro-ROS session comes up over USART3, and `/base/status` carries `controller_id`, contract 1, `firmware_version` and `host_link` OK. |
| `test_status_rate` | a, b | `/base/status` comes every 250 ms of firmware time (median, `uros_h723_serial.h` lab period at 115200 baud) with no sequence gaps; `/base/aux_status` also arrives. A busy loop delays single publications by up to about 30 ms without skipping any. This is not the 10 Hz of I8: the lab serial budget sets it. |
| `test_zlac_readback_and_nmt` | a | The read-back cycle on CAN1 starts at 1018h:01, contains 6060h and the TPDO mappings, repeats, and gets no abort from a commissioned drive. The image writes no 6040h controlword, no 2010h store and no SDO download. It sends **no NMT on CAN1**: `app_drive.c` leaves `configure_drive` and `start_drive_nmt` off, and the development calibration flag does not change that. |
| `test_cmd_vel_disabled[forward,turn,stop]` | a, b | `/cmd_vel` reaches the drive path. With no permit provider the inhibit has `NO_PROVIDER` (0x0001), the targets sent are 0/0, every RPDO on 301h is zero (a) or outputs stay disabled (b), and `/base/status` says `applied_command_state` INHIBITED with zero applied speeds. It turns to TIMEOUT once the stream stops (200 ms). |
| `test_feedback_to_odom` | a, b | a: ZLAC TPDO feedback at 30 rpm on both wheels gives `/odom/unfiltered` vx = 30 rpm x 2 pi / 60 x 0.098 m, with wz near 0. b: 800 fake counts on both wheels move the pose by 800 / 1024 x 2 pi x 0.1 m (within 2 %), with heading unchanged. Frames are `odom` and `base_link`. |
| `test_drive_heartbeat_loss` | a | The drive stops talking, then DRIVER_COMM_LOST (18003), reason DRIVE_COMMS, MOTOR_DRIVER STALE and the inhibit `HEARTBEAT` appear within 5 s (seen: 0.5 s). When the heartbeat returns, the fault clears. |
| `test_fdcan1_bus_off` | a | FDCAN1 PSR.BO forced by a read hook gives inhibit `BUS` and DRIVER_COMM_LOST. Releasing the hook clears it. Register level only (see limits). |
| `test_agent_restart` | a, b | The agent stops, then nothing is published. The agent restarts, then the same boot (`boot_id`) reconnects within 30 s (seen: 1 to 1.5 s), and `/cmd_vel` is taken again. |
| `test_can3_lift_link` | a, b | After the harness's NMT start, the CTL-017 heartbeat 710h, TPDO1 190h and 8-byte TPDO2 290h are on CAN3, and `lift_link` is OK. The image sends **no RPDO1 210h** and no NMT of its own. |
| `test_lift_heartbeat_loss` | a, b | The CTL-017 process stops (SIGSTOP), then `lift_link` goes LOST within 5 s (seen: 0.6 s). It resumes and gets an NMT start, then OK. |
| `test_can3_light_getac_request` | a, b | NOT RUN (xfail): `app_base_io_request_aux()` is the only path to RPDO2 310h and it has no caller, so nothing on the host can trigger a light or Getac request. The test checks only that no 310h appears. |
| `test_reset_cause[...]` | a, b | `model-default`: Renode has no RCC_RSR, so the image reads 0 and says UNKNOWN. The other cases reset the MCU with RSR (offset D0h) hooked to POR+BOR+PIN, IWDG1+PIN, SFT+PIN, PIN or BOR+PIN. `/base/status` of the new boot reports POWER_ON, WATCHDOG, SOFTWARE, PIN or BROWNOUT, with `reset_flags_raw` equal to the injected value. This tests the decode path, not the hardware flags. |
| `test_mcu_reset_agent_kept` | a, b | Three MCU resets with the agent left running. xfail, non-strict: see the findings. |

## Findings

- **Same XRCE client key on every boot; reconnect after an MCU reset is unreliable.**
  `rmw_microxrcedds` seeds `rand()` from `uxr_nanos()`, which the image derives from
  `HAL_GetTick`, and draws the client key from it. The tick value at that point is the same on
  every boot, so each boot asks for key 0x7ACEDFB1. In 2 of 6 resets with the agent kept
  running, the agent recreated the session and every entity, but no `/base/status` reached the
  host within 30 s. Restarting the agent recovers. The rig shows the cause is somewhere in the
  agent session reuse. A boot-unique seed (for example the cycle counter XOR the reset flags,
  as `boot_id` already does) is the likely fix. That is a product change for the Option A/B
  owners, so this package does not make it.
- **No lift NMT start** (known, fw8-qa-fixes): the image never sends NMT start to node 10h on
  CAN3. The harness sends it.
- **Option A sends no NMT on CAN1**, even with the development calibration. The drive stays in
  whatever state it booted in, so a drive that powers up pre-operational would send no TPDOs.
  This needs a decision by the Option A owner. It is not a defect the rig proves.
- Other known fw8-qa-fixes defects, not exercised here (the probe does not subscribe to the
  range topics): MB7060 age scale and NaN ranges, Range frame IDs, RX callback time stamps.

## Model limits

The STM32H743 platform of Renode 1.16.1 plus `stm32h723-additions.repl` has:

- no clock tree (no PLL; baud rates, CAN bit timing and timer frequencies are not checked);
- no CAN bit timing, no acknowledgement and no arbitration. A frame is accepted when it is
  written. No error counters, so bus-off and error passive are only forced register reads;
- no UART inversion and no electrical signal levels: the pty carries bytes;
- no GPIO levels (light, Getac and the safety inputs are not driven);
- no RCC_RSR (reset flags are injected), no option bytes, no watchdog reset, and no real flash
  timing;
- a CPU that runs whatever instruction rate the host gives it. The rate is capped here so that
  firmware and bus clocks stay close, but they are not equal (about 0.75 x).

Pass on this rig means the firmware logic and its bus and topic contract agree with the sources
on a model. It says nothing about the board, the drives, the wiring or the safety function.
