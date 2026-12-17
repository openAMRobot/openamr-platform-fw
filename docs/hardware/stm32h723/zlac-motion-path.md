# ZLAC8015D motion path on the H723 (Phase 2, step 2.2 part B)

Status: **the enable, the stops, the limits and the odometry are in the firmware and were run only in Renode against a model of the drive**
([the model](../../guides/renode-h723.md#the-zlac8015d-model)), never on a drive. The numbers marked *test value* below are not measurements and not
recommendations: they exist so that the path can be built and run before the owner sets the real ones (`3). The part that
configures the drive and reads it back is [zlac-drive-path.md](zlac-drive-path.md). The publication of the odometry and the receipt of `/cmd_vel` are
step 2.4 (micro-ROS); here the host side is a struct in RAM (`2).

Sources: CiA 402 (device control state machine and the controlwords of its transitions), CiA 301 (SDO, heartbeat), IEC 60204-1 section 9.2.2
(stop categories 0 and 1), the ZLAC8015D CANopen communication routine of the vendor (a public copy of an earlier version than the V1.07 of the pinned
table: https://gist.github.com/viorels/44560cab37456adaaf78c1e933190510, section 3.2 "control word switching state"), decisions D-24 (platform-fw #68), OD-6, H-06b,
#95 (the drive core). The owner's rules of 17 December are quoted where they decide something.

## 1. The pieces

```text
board_host_if (RAM struct, written by the micro-ROS adapter of step 2.4 / by the Renode tests through the ELF symbol)
   -> oamr_host_observer   firmware/motion_safety/src/host_if.c        stamps the LOCAL time when a counter changes
   -> oamr_motion_t        firmware/motion_safety/src/motion_supervisor.c   the enable and every stop (portable, no HAL)
   -> the hooks of #95     permit / command_fresh / report_fault / request_state   (board_motion.c)
   -> oamr_drive_control   firmware/drive_core (#95, unchanged): limits, wheel targets, odometry, the velocity frame every 20 ms
   -> the ZLAC backend     firmware/drive/zltech_canopen (core, unchanged by this part)
   -> the frame guard      board_drive_frame_class()   -> FDCAN1 (board_can.c)
```

One main-loop pass (`board_drive_poll`, then `board_motion_poll`): receive the frames of FDCAN1 (the answers to the controlword go to the supervisor, the
rest to the backend), poll the backend, read the host struct, tick the supervisor (the stop of a cause is sent **in the pass that sees it**), and every 20 ms
(`OAMR_CONTROL_PERIOD_MS`) tick the drive control. A pass takes about 7.7 ms at the 20 MIPS of the Renode CPU (the sense pass dominates; `stm32h723.resc`).

The supervisor owns the controlword. The drive control's own request hook (`request_state`, level based) is only counted: it can never enable.

## 2. The host interface

`board_host_if` (`firmware/motion_safety/include/oamr/host_if.h`, 20 bytes, symbol `board_host_if`):

| Offset | Field | Meaning |
|---|---|---|
| 0 | `linear_mps` (float) | body forward speed of the last `/cmd_vel` |
| 4 | `angular_rps` (float) | body angular speed (counter-clockwise positive) |
| 8 | `cmd_seq` | changes with every `/cmd_vel` message; written **after** the payload |
| 12 | `host_hb_seq` | changes with every host heartbeat (the adapter's own periodic counter) |
| 16 | `enable_seq` | a **change** is one enable request; a level, or a value that is held, is nothing |

- Freshness is the **local receipt time**: the firmware stamps its own 64-bit clock when it observes a new counter value. A ROS or header timestamp is never used.
- The firmware reads a consistent copy: payload first, then `cmd_seq` read again; a copy that raced the writer is dropped and read again in the next pass.
- The counters present at boot are taken as already seen: a stale value in RAM is no command, no heartbeat and no enable request.
- The adapter must: write the payload and then bump `cmd_seq`; bump `host_hb_seq` at least every 500 ms (the watchdog; every 100 ms or faster is advisable, so that
  one lost message is not a stop); bump `enable_seq` **once** per deliberate enable request (never periodically, never as a level).

## 3. The settings

CMake cache variables (`boards/stm32/OpenAMRobot/CMakeLists.txt`), each range-checked by `#error` in `Config/oamr_drive_config.h`. **Defaults leave the wheel geometry,
the encoder counts and the acceleration and angular limits unset, which makes the enable refuse (reason `CONFIG`).** `OAMR_BRINGUP_TEST_VALUES=1` fills the unset ones with the
*test values* in the last column (a value given on its own always wins); `OAMR_ZLAC_RULINGS_APPROVED` is 0 until the owner has ruled (`zlac-drive-path.md` `8).

| Setting | Unit | Default | Test value (`OAMR_BRINGUP_TEST_VALUES=1`) | Source |
|---|---|---|---|---|
| `OAMR_MAX_LINEAR_MMPS` | mm/s | 300 | - | owner: 0.3 m/s; 0.5 m/s is the design maximum once the brake resistor is proven; the core's `OAMR_LINEAR_CEILING_MPS` (0.5) can only be lowered, range 1 to 500 |
| `OAMR_LINEAR_DECEL_MMPS2` | mm/s2 | 1500 | - | owner: 1.5 m/s2 (P-03 item 30 A6). The 1.0 m/s2 hold-and-move (CARRY) value is **not** a setting: STOWED only, OD-6 |
| `OAMR_LINEAR_ACCEL_MMPS2` | mm/s2 | unset (TODO(Evans)) | 500 | none recorded |
| `OAMR_MAX_ANGULAR_MRPS`, `OAMR_ANGULAR_ACCEL_MRPS2`, `OAMR_ANGULAR_DECEL_MRPS2` | mrad/s, mrad/s2 | unset (TODO(Evans)) | 1000, 2000, 2000 | none recorded |
| `OAMR_WHEEL_RADIUS_UM` | um | unset (TODO(Evans), measured) | 100000 | test value only: the 0.2 m wheel diameter of the Gate A unit of the Option B overlay (`boards/teensy_4_0/linorobot2_overlay/config/lino_base_config.h`), another robot |
| `OAMR_TRACK_UM` | um | unset (TODO(Evans), measured) | 460000 | test value only: the 0.46 m wheel distance of the same unit |
| `OAMR_ENCODER_COUNTS_PER_REV` | counts | unset (TODO(Evans), measured wheels up) | 4096 | test value only (the model's own) |
| `OAMR_WHEEL_LEFT_SIGN`, `OAMR_WHEEL_RIGHT_SIGN` | +1 / -1 | 1 / -1 (TODO(Evans), bench) | - | mounting; measured at the first power-up, wheels up |
| `OAMR_CMD_VEL_TIMEOUT_MS` | ms | 200 | - | owner |
| `OAMR_HOST_HB_TIMEOUT_MS` | ms | 500 | - | owner |
| ZLAC heartbeat | ms | 3 missed periods of 100 ms = 300 ms | - | owner (the consumer of #95; unchanged) |
| `OAMR_CONTROL_PERIOD_MS` | ms | 20 | - | the event-timer period of the feedback PDOs and of the bus-load analysis of D-24 (platform-fw #49, 1.35 %) |
| `OAMR_ENABLE_STEP_TIMEOUT_MS` | ms | 200 | - | proposal (TODO(Evans)): the time the drive has per step of the enable sequence |
| `OAMR_RAMP_MAX_MS` | ms | 500 | - | proposal (TODO(Evans)): the longest controlled stop (0.3 m/s at 1.5 m/s2 takes 200 ms) |
| `OAMR_DISABLE_RETRY_MS` | ms | 100 | - | proposal (TODO(Evans)): repeat of an unconfirmed disable |
| Y32 stop budget | ms | 50 | - | owner: from the change of PC8 to the first frame of the stop sequence, debounce (`OAMR_Y32_STABLE_US`, 10 ms) included |

## 4. The enable

Motion needs **all** of these at the moment of the request (the request is the change of `enable_seq`):

1. Y32 closed (debounced; unknown and open are not closed), 2. the read-back passed and the owner's rulings are approved, 3. the ZLAC heartbeat alive,
4. fresh encoders (feedback of both wheels), 5. a live host heartbeat, 6. a fresh command, 7. the drive in "switch on disabled" without a fault,
8. the geometry, limits and counts valid (`CONFIG`), 9. the boot configuration finished, 10. the bus healthy, and no unconfirmed disable pending.

If one is missing the request is **refused and consumed** (the reasons are the bits of `last_reject`, `OAMR_REJECT_*` in `motion_supervisor.h`): it does not wait for the
condition to come back. If all are true the supervisor sends `0x0006`, `0x0007`, `0x000F` to `6040h` (SDO download, node 1), each when the statusword shows the state that
the previous one gives (CiA 402: ready to switch on 0x31, switched on 0x33, operation enabled 0x37), within `OAMR_ENABLE_STEP_TIMEOUT_MS` per step, else the enable fails
and the drive is disabled (cause `ENABLE_FAILED`). Velocity targets that are not zero are possible only after `operation enabled`.

After any stop **nothing re-enables by itself**: Y32 closing again, the cause going away, the drive recovering, a held counter, a host that keeps sending: none of them. Only a
**new** request with every condition true enables again.

## 5. The stop-response table

Two classes. **Immediate** (stop category 0 of IEC 60204-1: power to the actuators removed at once): the **first frame of the stop sequence** is the controlword `0x0000`
(*disable voltage*, CiA 402 transitions 7, 9, 10 and 12; in the vendor table "Disable voltage: bits 0, X, X, 0, X"), sent in the main-loop pass in which the cause is seen; the
zero-target velocity frame follows in the same pass; the disable is repeated every `OAMR_DISABLE_RETRY_MS` until the statusword shows "switch on disabled" (or a fault).
**Controlled** (stop category 1): the supervisor feeds a zero command to the drive control, whose rate limiter ramps the wheel targets to zero at the deceleration setting
(power stays on); when the targets are zero, or after `OAMR_RAMP_MAX_MS`, the same disable follows.

**The first frame of the stop sequence**, precisely: the first frame on CAN1 after the cause that is the SDO expedited download `2B 40 60 00 00 00 00 00` with identifier `0x601`
(6040h:00 = 0x0000, node 1). It is measured as the time at which the drive (in Renode: the model of the drive) receives it. On a real bus add the frame itself (111 to 135 bits, 222 to
270 us at 500 kbit/s; Davis et al., Real-Time Systems 35, 2007) and at most one frame in progress.

| Cause | Detected by | Class | Frames, in order | Measured in Renode (virtual time, from the cause) | After it |
|---|---|---|---|---|---|
| Y32 open or unknown | the debounced contacts (10 ms) | immediate | `0x0000` to 6040h; zero velocity frame | **10.6 ms** to the first frame (budget 50 ms) | disabled; a new request needs Y32 closed |
| ZLAC heartbeat lost | 3 missed periods (300 ms from the last heartbeat) | immediate | same | 235 ms after the cause = 300 ms after the last heartbeat | disabled; the drive path is in the heartbeat fault; a new request is refused until the heartbeat is back |
| Drive fault (statusword fault, EMCY, fault code) | the next feedback frame (20 ms) | immediate | same | 14.8 ms | disabled; the drive stays in its fault (the firmware never sends a fault reset); a request is refused (`DRIVE_STATE`) |
| Read-back failure (an object no longer matches) | the read-back poll (a pass over the table takes 280 ms) | immediate | same | 232 ms | disabled; a request needs the read-back to match again |
| Feedback lost, bus-off, bus failure | the feedback age; the controller state | immediate | same | not measured separately | as above |
| Drive power loss / restart | the heartbeat, then the drive's boot-up message | immediate, **unconfirmed** | `0x0000` repeated every 100 ms; no target | cause ZLAC heartbeat | the supervisor stays "disabling" (the drive cannot confirm); a request is refused (`STOP_UNCONFIRMED`) until the MCU is reset |
| Host heartbeat lost | 500 ms without a change of `host_hb_seq` | controlled | zero command, ramp, then `0x0000` | first frame 610 ms after the last heartbeat (500 ms + a ramp of 110 ms from 0.2 m/s) | disabled; a request is accepted when the heartbeat is back |
| `/cmd_vel` stale | 200 ms without a change of `cmd_seq` | controlled | zero command, ramp, then `0x0000` | first frame 310 ms after the last command (200 ms + the ramp) | disabled; a request needs a fresh command |
| An enable step fails | the statusword does not follow in time, or the drive aborts the write | immediate | `0x0000` | - | disabled |

**The brakes.** The firmware has no output for the wheel brakes: J3 is the drive's own brake output, configured by 2030h:07 and :08, which are still placeholders (the rulings are
open: [zlac-drive-path.md](zlac-drive-path.md) `8). What J3 does at power-up, in operation enabled and at disable is the drive's, and is a **bench item**. The model assumes the usual
meaning (released only in operation enabled) and the Robot tests check that it is off at boot and after every stop. With *disable voltage* the motor is released (the vendor routine:
"6041 low 4 bits 0000, motor is released"), so the robot coasts until the brake output applies the brakes; **with the placeholders unset J3 may do nothing at all**.

**Open, for the owner (`9, 1):** immediate stop by *disable voltage* (implemented, torque removed at once, the robot coasts or is held by the brakes) or by *quick stop*
(`0x0002`, a controlled stop at the drive's own 6085h deceleration, then disable). The firmware sends only `0x0000`, `0x0006`, `0x0007` and `0x000F`; `0x0002` and the fault reset `0x0080` are
refused by the sender.

## 6. The frame guard in part B

`board_drive_frame_class()` now lets onto CAN1: the velocity frame of node 1 (`0x301`, 8 bytes) **with zero targets always** (a disabled drive path sends them every 20 ms, so
that 2000h, the drive's communication loss, never fires while the controller is alive) and with any other target **only while the supervisor is enabled or stopping**
(`board_motion_targets_permitted()`); it still refuses 2010h, 6040h, 60FFh by SDO, SYNC, extended frames and every other NMT command. The controlword has its own sender
(`board_drive_controlword_frame()`) that builds the frame only for the four values above. Before the drive is started (NMT operational) the velocity frame is not sent at all
(`rpdo_held` in the motion record): the boot is SDO uploads, SDO downloads and NMT, as in part A.

## 7. State readable by symbol

`board_motion_record` (`App/Inc/board_motion.h`, 64 words): the supervisor state (0 disabled, 1 enabling, 2 enabled, 3 stopping, 4 disabling), the cause of the last stop and the first
since boot, the reasons of the last refusal, the counters of the requests, the controlwords sent, the time of the cause and of the first frame, the permit, the clamp count, the
**odometry** (pose x, y, yaw in micrometres and micro-radians, the distance, the measured speed and angular speed, the position counters, the jumps rejected). Publication is step 2.4.

## 8. Findings

1. **Two requests on the drive's SDO server.** The stop is sent at once, whether or not a read-back upload is in flight (waiting for it would cost the 50 ms budget). CiA 301 lets an SDO
   server handle one transfer at a time and puts the burden on the client. Whether the ZLAC answers both, drops one or aborts is a bench item; the backend's retries (`zlac-drive-path.md`) recover a dropped
   upload. A stop that does not depend on the SDO server is to map 6040h into an RPDO (a PDO frame, no handshake): **proposal for the owner**.
2. **The disable is confirmed by the statusword**, which comes in the feedback PDO every 20 ms. A drive that stops sending it (power loss) leaves the supervisor in "disabling" (repeating the controlword) rather than
   assuming that it stopped.
3. After a stop the zero-target frame keeps going out every 20 ms (while the drive is started and the bus is up), so that the drive's own communication-loss watchdog (2000h) stays quiet
   and does not add a second, unrelated fault to a drive that was stopped on purpose.

## 9. Open questions

1. Immediate stop by disable voltage or by quick stop (`5), and whether the controlled stop should end in a disable voltage at all or leave the drive enabled at zero speed (holding torque).
2. A drive fault is never cleared by the firmware (the fault reset `0x0080` is not sent): should a new enable request also reset a drive fault?
3. The acceleration, angular limits, wheel radius, track and counts per revolution (TODO(Evans); test values only above).
4. The rulings for 2026h:03, 2030h:02, 2030h:07 and :08; what J3 does.
5. The real SDO answer time (the retry's late-answer guard is 500 us), the power-up value of 1017h, and the SDO concurrency of `8, 1.
6. After a drive restart the drive path stays in its fault until the MCU is reset (there is no re-configure path); is that acceptable?
7. The host adapter's rates (heartbeat, `/cmd_vel`) for step 2.4.
