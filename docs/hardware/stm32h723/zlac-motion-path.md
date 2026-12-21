# ZLAC8015D motion path on the H723 (Phase 2, step 2.2 part B; stop types and fault reset: integration step 1, 18 Dec)

Status: **the enable, the stops, the limits and the odometry are in the firmware and were run only in Renode against a model of the drive**
([the model](../../guides/renode-h723.md#the-zlac8015d-model)), never on a drive. The numbers marked *test value* below are not measurements and not
recommendations: they exist so that the path can be built and run before the owner sets the real ones (`3). The part that
configures the drive and reads it back is [zlac-drive-path.md](zlac-drive-path.md). The publication of the odometry and the receipt of `/cmd_vel` are
step 2.4 (micro-ROS); here the host side is a struct in RAM (`2).

Sources: CiA 402 (device control state machine and the controlwords of its transitions), CiA 301 (SDO, heartbeat), IEC 60204-1 section 9.2.2
(stop categories 0 and 1), the ZLAC8015D CANopen communication routine of the vendor (a public copy of an earlier version than the V1.07 of the pinned
table: https://gist.github.com/viorels/44560cab37456adaaf78c1e933190510, section 3.2 "control word switching state"), decisions D-24 (platform-fw #68), OD-6, H-06b,
#95 (the drive core), the owner's decisions of 18 December (quick stop for the controlled causes, a separate fault reset, FW-6 as a quick stop). The owner's rules of 17 and 18
December are quoted where they decide something.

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

`board_host_if` (`firmware/motion_safety/include/oamr/host_if.h`, **24 bytes**, symbol `board_host_if`; the offsets of the first five words are those of step 2.4 and never change, a new word is appended at the end):

| Offset | Field | Meaning |
|---|---|---|
| 0 | `linear_mps` (float) | body forward speed of the last `/cmd_vel` |
| 4 | `angular_rps` (float) | body angular speed (counter-clockwise positive) |
| 8 | `cmd_seq` | changes with every `/cmd_vel` message; written **after** the payload |
| 12 | `host_hb_seq` | changes with every host heartbeat (the adapter's own periodic counter) |
| 16 | `enable_seq` | a **change** is one enable request; a level, or a value that is held, is nothing |
| 20 | `fault_reset_seq` | (appended 18 Dec) a **change** is one request to reset a latched drive fault; same edge rules; it never enables, and an enable never resets a fault |

- Freshness is the **local receipt time**: the firmware stamps its own 64-bit clock when it observes a new counter value. A ROS or header timestamp is never used.
- The firmware reads a consistent copy: payload first, then `cmd_seq` read again; a copy that raced the writer is dropped and read again in the next pass.
- The counters present at boot are taken as already seen: a stale value in RAM is no command, no heartbeat and no enable request.
- The adapter must: write the payload and then bump `cmd_seq`; bump `host_hb_seq` at least every 500 ms (the watchdog; every 100 ms or faster is advisable, so that
  one lost message is not a stop); bump `enable_seq` **once** per deliberate enable request (never periodically, never as a level); bump `fault_reset_seq` **once** per deliberate
  fault reset request, in the same way. The topic names that carry the three counters (`/base/host_heartbeat`, `/base/enable_request`, `/base/fault_reset_request`) are **PROVISIONAL**
  and are to be aligned with the host owners (the Jetson-side software that publishes them). Interfaces issue #51 is the proposed UI operator heartbeat for C7; it is NOT the Jetson to H723 session and does not define these topics. The I8 challenge/response and session epoch are **not in this phase** (owner, 18 Dec).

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
| `OAMR_CMD_VEL_TIMEOUT_MS` | ms | 200 | - | owner; register CMD-VEL-TIMEOUT, at most 200 (compile-time check) |
| `OAMR_HOST_HB_TIMEOUT_MS` | ms | 500 | - | owner; register HOST-HEARTBEAT-TIMEOUT, at most 500 (compile-time check) |
| ZLAC heartbeat | ms | 3 missed periods of 100 ms = 300 ms | - | owner (the consumer of #95; unchanged) |
| `OAMR_CONTROL_PERIOD_MS` | ms | 20 | - | the event-timer period of the feedback PDOs and of the bus-load analysis of D-24 (platform-fw #49, 1.35 %) |
| `OAMR_ENABLE_STEP_TIMEOUT_MS` | ms | 200 | - | proposal (TODO(Evans)): the time the drive has per step of the enable sequence |
| `OAMR_RAMP_MAX_MS` | ms | 500 | - | proposal (TODO(Evans)): the longest quick stop before the disable voltage follows anyway (0.3 m/s at 1.5 m/s2 takes 200 ms; the drive's own 6085h decides the real time) |
| `OAMR_DISABLE_RETRY_MS` | ms | 100 | - | proposal (TODO(Evans)): repeat of an unconfirmed disable |
| Y32 stop budget | ms | 50 | - | owner: from the change of PC8 to the first frame of the stop sequence, debounce (`OAMR_Y32_STABLE_US`, 10 ms) included |

## 4. The enable

Motion needs **all** of these at the moment of the request (the request is the change of `enable_seq`):

1. Y32 closed (debounced; unknown and open are not closed), 2. the read-back passed and the owner's rulings are approved, 3. the ZLAC heartbeat alive,
4. fresh encoders (feedback of both wheels), 5. a live host heartbeat, 6. a fresh command, 7. the drive in "switch on disabled" without a fault,
8. the geometry, limits and counts valid (`CONFIG`), 9. the boot configuration finished, 10. the bus healthy, and no unconfirmed disable pending,
11. **no drive fault latched** (`FAULT_LATCHED`), 12. **no battery inhibit** of FW-6 (`BATTERY`), 13. **no denied permit** (`PERMIT`).

If one is missing the request is **refused and consumed** (the reasons are the bits of `last_reject`, `OAMR_REJECT_*` in `motion_supervisor.h`): it does not wait for the
condition to come back. If all are true the supervisor sends `0x0006`, `0x0007`, `0x000F` to `6040h` (SDO download, node 1), each when the statusword shows the state that
the previous one gives (CiA 402: ready to switch on 0x31, switched on 0x33, operation enabled 0x37), within `OAMR_ENABLE_STEP_TIMEOUT_MS` per step, else the enable fails
and the drive is disabled (cause `ENABLE_FAILED`). Velocity targets that are not zero are possible only after `operation enabled`.

After any stop **nothing re-enables by itself**: Y32 closing again, the cause going away, the drive recovering, a held counter, a host that keeps sending: none of them. Only a
**new** request with every condition true enables again. This includes the low-battery inhibit: after a battery stop the supervisor stays disabled until the battery is OK again **and** a fresh
enable request arrives; there is no automatic restart.

### 4.1 The fault latch and the fault reset (owner, 18 Dec)

**An enable never resets a drive fault.** A drive fault (statusword fault, EMCY, fault code) stops the drive with *disable voltage* and **latches**: `fault_latched` in the supervisor, the bit
`FAULT_LATCHED` in `last_reject` of every enable request while it is set. The latch survives the drive recovering by itself. Only the **fault reset request** (a change of `fault_reset_seq`, offset 20) clears it:

1. the supervisor is disabled, the bus is healthy and the drive's heartbeat is alive (else the request is refused with the reason in `last_fault_reset_reject`);
2. if the statusword shows the fault state, the controlword **0x0080** (bit 7, CiA 402 transition 15, "fault" to "switch on disabled") is sent; when the drive shows "switch on disabled"
   (within `OAMR_ENABLE_STEP_TIMEOUT_MS`) the latch is cleared, else `fault_resets_failed` counts and the fault stays latched;
3. if the drive already shows "switch on disabled" (it recovered by itself), the request clears the supervisor's latch without a controlword;
4. the request is ignored in any other state of the supervisor, and when there is nothing to reset. A held counter is not a request. A fault reset **enables nothing**: a fresh enable request follows it.

The drive-path faults that are not the drive's own (read-back mismatch, an SDO abort, a drive that restarted after its configuration: [zlac-drive-path.md](zlac-drive-path.md)) are **not** cleared by a fault reset;
they need the cause removed (read-back) or an MCU reset, as before.

**EMCY: the interim rule (owner, 18 Dec; a CHANGE, to be revisited after the bench).** An EMCY of the drive (`emcy_active`) is checked **apart from** a drive fault that 0x0080 can clear. While an EMCY is
active:
- an **enable** request is refused (reason `EMCY_ACTIVE` together with `DRIVE_STATE`) and consumed;
- a **fault reset** request is **refused and consumed**: the reason (`OAMR_REJECT_EMCY_ACTIVE`, 0x10000) is in `last_fault_reset_reject` (the motion record word 58) and `fault_resets_refused` counts it, **no 0x0080 is
  sent**, the latch stays, and a held counter does nothing; a reset that is already running does **not** finish as a success while the fault persists (`fault_resets_failed` counts, the latch stays);
- the same holds for a fault code that is still reported with the drive in "switch on disabled" (reason `DRIVE_STATE`): the latch is not cleared.
The recovery is: **a fresh reset request after the refusal, a fresh "switch on disabled" confirmation with the fault gone, then a separate fresh enable request.** A fault **without** an EMCY (the drive in the fault
state, no EMCY, no fault code) is reset by 0x0080 as before. Open (first power-up item 46): whether the drive needs a reset to clear its EMCY at all; if it does, this rule deadlocks the recovery and Evans decides the recovery rule.
Tests: host `test_a_fault_reset_with_an_active_emcy_is_refused_and_consumed`, `..._does_not_clear_the_latch_of_a_recovered_drive`, `test_a_running_fault_reset_does_not_finish_as_a_success_while_the_emcy_persists`,
`test_a_fault_without_an_emcy_is_reset_by_0x0080`, `test_a_fault_code_that_persists_after_the_reset_keeps_the_latch`, `test_an_enable_with_an_active_emcy_is_refused_with_its_reason`. The Renode drive model has no EMCY
frames, so there is no Robot test of an EMCY.

## 5. The stop table (cause, stop type, frames)

**One table**, in the code as `oamr_stop_type()` (`firmware/motion_safety/src/motion_supervisor.c`, host-tested row by row) and here. Owner's decision, 18 Dec: the **controlled** causes stop with a
CiA 402 **QUICK STOP**; the drive fault, the read-back mismatch and the loss of the drive's power stop with **DISABLE VOLTAGE** (controlword 0x0000); the Y32 / E-stop is cut by the hardware anyway and keeps the
0x0000 frame as before.

| Cause (`oamr_stop_cause_t`) | Stop type | First frame | Tests |
|---|---|---|---|
| `/cmd_vel` stale (200 ms) | **QUICK STOP** | 6040h = **0x0002** | host: `stop_case`; Robot: "Every Cause Of A Stop ...", row `cmd_vel_stale` |
| Host heartbeat lost (500 ms) | **QUICK STOP** | 0x0002 | same, row `host_heartbeat`; micro-ROS: "A Command Over ROS ..." |
| Permit denied to the supervisor (`board_motion_permit_deny_mask`, `permit_denied`) | **QUICK STOP** | 0x0002 | same, row `permit_denied`; "A Denied Permit Refuses The Enable" |
| FW-6: low battery, BMS stale, BMS and A disagree, no battery state (`board_bms_motion_inhibit()`) | **QUICK STOP**, then inhibited, **no automatic restart** | 0x0002 | same, row `battery`; "A Battery That Inhibits ..."; "A Stale BMS With A Also Low ..." |
| Drive fault (statusword fault, EMCY, fault code) | **DISABLE VOLTAGE** | 6040h = **0x0000** | host; Robot row `drive_fault`; "A Latched Drive Fault Is Reset Only By Its Own Request" |
| Read-back mismatch | **DISABLE VOLTAGE** | 0x0000 | host; Robot row `readback` |
| Drive power loss (the drive's heartbeat lost) | **DISABLE VOLTAGE** | 0x0000 (repeated: the drive cannot confirm) | host; Robot rows `zlac_heartbeat` and `power_loss` |
| Y32 open or unknown (the E-stop chain) | **DISABLE VOLTAGE** (the hardware cuts the power anyway) | 0x0000, within the 50 ms budget | host; Robot row `y32` and "Y32 Open Gives The First Stop Frame Within The Budget" |
| Feedback lost, bus failure, an enable step that fails | DISABLE VOLTAGE (**owner, 18 Dec: kept**) | 0x0000 | host (a controlled stop needs the bus and the feedback) |

A cause that is seen while the drive is not yet in "operation enabled" (during the enable sequence) is always *disable voltage*: nothing is moving, and quick stop is a transition of "operation enabled".
An immediate cause that appears during a quick stop wins: the disable voltage goes out at once.

**QUICK STOP, in order** (CiA 402 / IEC 61800-7-201, device control state machine; the controlword bit 2 is "quick stop", active low): the **first frame** is the SDO expedited download
`2B 40 60 00 02 00 00 00` (identifier `0x601`, 6040h:00 = 0x0002, transition 11 "operation enabled" to "quick stop active"), sent in the main-loop pass in which the cause is seen; the zero-velocity frame
follows in the same pass and the supervisor withdraws the permit (no non-zero target goes out afterwards). The drive brakes at **its own quick-stop deceleration**: the object **6085h** (quick stop deceleration)
and the option code **605Ah** are *drive settings*; the firmware writes neither and does not read them back, because **their values on the real ZLAC8015D are not known to us** (the model's 6085h is a 10 ms ramp,
a test value). **Item 45 comes first** (owner, 18 Dec): record what the real drive supports (are 605Ah and 6085h there), their values and units, the stopping time and the final statusword. After Evans has approved the measured behaviour and
the expected values, the supported objects are **pinned by read-back and the enable is refused on a failed check**; **no automatic writes and no store**. Until then: documents and checklist only. The supervisor leaves "stopping" when (a) the drive shows
"switch on disabled" by itself (a 605Ah that ends the quick stop there), or (b) **the shared `base_stopped` rule says standstill** (section 5.1) and the quick-stop frame is out, or (c) after
`OAMR_RAMP_MAX_MS`; in (b) and (c) the controlword **0x0000** follows (transition 12, "quick stop active" to "switch on disabled"), repeated until the statusword confirms. A quick-stop frame that the drive
does not follow (the statusword still shows "operation enabled") is sent again every `OAMR_DISABLE_RETRY_MS`.

**DISABLE VOLTAGE, in order** (stop category 0 of IEC 60204-1: power to the actuators removed at once): the **first frame** is the SDO expedited download `2B 40 60 00 00 00 00 00` (identifier `0x601`, 6040h:00 = 0x0000,
CiA 402 transitions 9, 10 and 12) in the pass in which the cause is seen; the zero-velocity frame follows in the same pass; the disable is repeated every `OAMR_DISABLE_RETRY_MS` until the statusword shows
"switch on disabled" (or a fault). Measured in Renode: Y32 **10.6 ms** (budget 50 ms), ZLAC heartbeat 235 ms after the cause (300 ms after the last heartbeat), drive fault 14.8 ms, read-back 232 ms. These are model times;
the Y32 time on the scope is first power-up item 28.

**The first frame of the stop sequence** is measured as the time at which the drive (in Renode: the model of the drive) receives it. On a real bus add the frame itself (111 to 135 bits, 222 to
270 us at 500 kbit/s; Davis et al., Real-Time Systems 35, 2007) and at most one frame in progress. The quick-stop frame of a controlled cause comes 200 ms (`/cmd_vel`) or 500 ms
(host heartbeat) after the last message, plus one main-loop pass.

| After the stop | |
|---|---|
| `/cmd_vel` stale, host heartbeat lost, permit denied | disabled; a request is accepted when its condition is back (a fresh command, the heartbeat, the permit) |
| FW-6 | disabled and **inhibited** until `board_bms_motion_inhibit()` is false; an enable request while it is true is refused and consumed (`BATTERY`); when the battery is OK again **nothing moves** until a fresh request |
| Y32 | disabled; a new request needs Y32 closed |
| Drive fault | disabled; **latched**; only the fault reset request (section 4.1) clears it; then a fresh enable |
| ZLAC heartbeat lost | disabled; the drive path is in the heartbeat fault; a request is refused until the heartbeat is back |
| Drive power loss / restart | the supervisor stays "disabling" (the drive cannot confirm) and refuses a request (`STOP_UNCONFIRMED`) until the MCU is reset |
| Read-back failure | disabled; a request needs the read-back to match again |

**The brakes.** The firmware has no output for the wheel brakes: J3 is the drive's own brake output, configured by 2030h:07 and :08, which are still placeholders (the rulings are
open: [zlac-drive-path.md](zlac-drive-path.md) 8). What J3 does at power-up, in operation enabled, in quick stop and at disable is the drive's, and is a **bench item**. The model assumes the usual
meaning (released only in operation enabled) and the Robot tests check that it is off at boot, in quick stop and after every stop. With *disable voltage* the motor is released (the vendor routine:
"6041 low 4 bits 0000, motor is released"), so the robot coasts until the brake output applies the brakes; **with the placeholders unset J3 may do nothing at all**.

### 5.1 base_stopped: one rule, one setting, one value

`base_stopped` is **one portable rule** (`oamr_base_stopped_t`, `firmware/base_status/include/oamr/base_status.h`: both **absolute** wheel speeds **strictly below** `rpm_threshold`, **continuously** for `hold_us`, from the drive's velocity
feedback; **the first qualifying sample starts the hold, also at time zero** (fixed 18 Dec: the old start sentinel 1 let an unsigned 0 - 1 satisfy the hold at once); invalid or stale feedback, a non-finite speed, a clock that went back, or boot is **UNKNOWN** (never stopped); valid but moving, or still qualifying, is **NO**; the hold done is **YES**: `oamr_base_stopped_obs()`), **one setting** (`OAMR_BASE_STOPPED_RPM_X100` = 100, i.e. 1 rpm, and `OAMR_BASE_STOPPED_HOLD_MS` = 500 ms; PROVISIONAL pending B5)
and **one value** per pass, `board_base_stopped()` (`App/Inc/board_base_status.h`, updated in `board_base_status_poll()` once per main-loop pass). Its consumers today: the status record
(`board_base_record.stopped`; the proposed messages have no field for it) and **the quick stop above** (`wheels_stopped` of the supervisor, `board_motion_record.standstill`). **The lift permit of Phase 3
must take this same value (`board_base_stopped()`, or the same portable `oamr_base_stopped_t` instance), and must not compute a second rule or add a second setting**: two thresholds would let the
permit and the stop disagree about whether the base has stopped.

## 6. The frame guard in part B

`board_drive_frame_class()` now lets onto CAN1: the velocity frame of node 1 (`0x301`, 8 bytes) **with zero targets always** (a disabled drive path sends them every 20 ms, so
that 2000h, the drive's communication loss, never fires while the controller is alive) and with any other target **only while the supervisor is enabled**
(`board_motion_targets_permitted()`; a quick stop withdraws the permit at once); it still refuses 2010h, 6040h, 60FFh by SDO, SYNC, extended frames and every other NMT command. The controlword has its own sender
(`board_drive_controlword_frame()`) that builds the frame only for the six values 0x0000, 0x0002, 0x0006, 0x0007, 0x000F and 0x0080 (the quick stop and the fault reset since 18 Dec). Before the drive is started (NMT operational) the velocity frame is not sent at all
(`rpdo_held` in the motion record): the boot is SDO uploads, SDO downloads and NMT, as in part A.

## 7. State readable by symbol

`board_motion_record` (`App/Inc/board_motion.h`, 64 words): the supervisor state (0 disabled, 1 enabling, 2 enabled, 3 stopping = quick stop running, 4 disabling), the cause of the last stop, its **type** (1 quick stop, 2 disable voltage) and the first
since boot, the reasons of the last refusal, the counters of the requests, the controlwords sent, the time of the cause and of the first frame, the permit, the clamp count, the
**odometry** (pose x, y, yaw in micrometres and micro-radians, the distance, the measured speed and angular speed, the position counters, the jumps rejected), and since 18 Dec the fault latch, the
fault reset counters and the last refusal, the quick stops sent, the permit mask, the battery inhibit and the standstill as the supervisor saw them. Publication of the status is step 2.4.

## 8. Findings

1. **Two requests on the drive's SDO server.** The stop is sent at once, whether or not a read-back upload is in flight (waiting for it would cost the 50 ms budget). CiA 301 lets an SDO
   server handle one transfer at a time and puts the burden on the client. Whether the ZLAC answers both, drops one or aborts is a bench item; the backend's retries (`zlac-drive-path.md`) recover a dropped
   upload. A stop that does not depend on the SDO server is to map 6040h into an RPDO (a PDO frame, no handshake): **proposal for the owner**.
2. **The disable is confirmed by the statusword**, which comes in the feedback PDO every 20 ms. A drive that stops sending it (power loss) leaves the supervisor in "disabling" (repeating the controlword) rather than
   assuming that it stopped.
3. After a stop the zero-target frame keeps going out every 20 ms (while the drive is started and the bus is up), so that the drive's own communication-loss watchdog (2000h) stays quiet
   and does not add a second, unrelated fault to a drive that was stopped on purpose.

## 9. Open questions

1. **Decided 18 Dec:** quick stop for the controlled causes, disable voltage for the rest **including feedback loss, bus failure and an enable step that fails** (section 5); an enable never resets a fault (section 4.1).
   Open: the values of 605Ah and 6085h on the real drive (item 45: record first, pin only after Evans approves, by read-back, no automatic writes), and what the robot does physically on a disable voltage (the brakes, item 31).
2. The acceleration, angular limits, wheel radius, track and counts per revolution (TODO(Evans); test values only above; not blocking).
3. The rulings for 2026h:03, 2030h:02, 2030h:07 and :08; what J3 does (TODO(Evans); not blocking).
4. The real SDO answer time (the retry's late-answer guard is 500 us), the power-up value of 1017h, and the SDO concurrency of 8.1: a quick stop is also an SDO write, so it shares the open item. A stop that does
   not depend on the SDO server is to map 6040h into an RPDO.
5. After a drive restart the drive path stays in its fault until the MCU is reset (there is no re-configure path); is that acceptable?
6. **EMCY and the fault reset (interim rule of section 4.1):** whether a reset is needed to clear the EMCY at all is a bench item (46). If it is, the recovery rule goes back to Evans.
7. **Decided 18 Dec:** FW-6 stops the robot also for a **stale BMS** even when A is fresh and healthy (every FW-6 fault bit is an inhibit): the stale fault is reported, an enable is refused while any FW-6 fault remains, and a fresh enable
   is needed after the recovery. Tests: host `test_bms_motion_chain` (stale BMS with A normal, low A with a stale BMS, a low battery both sources show), Robot "A Stale BMS With A Normal Quick Stops ...".
8. The BaseFault codes of the battery state: [a proposal](fw6-basefault-proposal.md); gaps go to the group-18001 registry owner (platform-fw #10 / interfaces #30); no ID is allocated here.
