# H723 lift permit and base motion interlock (lane H, Phase 3)

**Lane H. Needs two human approvals, one of them Evans. Nothing is powered with this before approval.** Design status: draft for review. Not hardware-tested: it has
been built, host-tested and run in Renode against a model of CTL-017 (what that proves and does not prove: the last section).

The stop of the robot is **hardwired** (Pilz PNOZ s3 and two ABB AF26 in series, Architecture E, 7.17-K) and **never depends on this firmware**. PG0 and PG1 stay
reserved outputs held low. There is no CYCLE/MAKE logic. Nothing here is a safety function with a performance level claimed: the permit is one of the conditions
under which CTL-017, the final local gate of the lift, accepts a lift command; CTL-017 stays the gate.

## 1. What the firmware does

| Part | What | Where |
|---|---|---|
| lift permit producer | the base controller is the **only** producer of the lift permit: one flag and one reason code, every 50 ms, on FDCAN3 | `firmware/safety/base_permit`, `firmware/lift_link/lift_permit` |
| CTL-017 link | NMT master, heartbeat producer and consumer, permit frame, status supervision; node 0x10, 500 kbit/s classic CANopen | `firmware/lift_link/lift_link`, `App/Src/board_can3.c` |
| base motion interlock | a wheel command is rejected unless fresh, current-session ArmStatus says both arms are STOWED and idle | `firmware/safety/motion_interlock`, the permit hook in `App/Src/board_motion.c` |
| board glue | wheel feedback, Y32, drive fault, loop health, FDCAN3, the record `board_lift_record`, the ArmStatus host struct `arm_status_if` | `App/Src/board_lift.c`, `Config/oamr_lift_config.h` |

The logic is portable C11 (no HAL, no clock calls: time is passed in). The board adapter is the only code that touches FDCAN3. Nothing in the image is specific to Renode.

Decisions this follows (Evans, 15 and 17 Dec; public references in brackets): poses **STOWED only** (OD-6; CARRY is future work and stays a pose class that is never
permitted; #84's `approved_poses` mask, its CONFLICT C8, is resolved to STOWED only); "base stopped" is the E-01 rev 5 rule, both wheels below 1 rpm continuously for 500 ms
(settings, provisional pending B5); the frame and the reason codes are the I8 Lift Permit design v0; the producer is the base, CTL-017 is the final gate (platform-fw #20, D14).

## 2. The grant rule

The permit flag is 1 only when **all** of these hold at the evaluation:

1. the base is stopped: both wheels below the limit continuously for the hold time, from **valid, fresh** ZLAC feedback; invalid or stale feedback is "not stopped" and restarts the hold;
2. fresh, current-session ArmStatus says both arms and the combined pose are **STOWED**, with no active trajectory, jog, motion or stopping, and healthy controllers;
3. the base controller's own health is OK (the main loop's clock, input and sense checks);
4. no blocking fault: a latched drive-path fault, the Y32 contacts not confirmed closed (open or unknown), or FDCAN3 bus-off;
5. the CTL-017 link is alive.

It is withdrawn **at the evaluation that sees a loss** (one main-loop pass), and the link sends a frame in that same pass (section 4), not at the next 50 ms. After boot or reset nothing survives:
the producer starts with no evidence and no session, the permit is 0 with reason UNKNOWN, and it is granted only after a fresh complete evidence set has been seen.
Restoring replays no lift command: this firmware has no function that builds RPDO1 or RPDO2 (section 4), and a Robot test checks that no such frame is ever on the bus.

The evaluation is the model of #84 (`tools/spec/model.py`, `BasePermitModel`), ported to C and replayed against its ten vectors (section 8). Order of the reasons (the first that applies):
not configured; wheel feedback missing or stale; base moving; stop not yet qualified; ArmStatus missing; ArmStatus stale; arm fault; arm motion; arm pose; base fault; link lost.

**Stop criterion.** Each wheel's feedback (606Ch, 0.1 rpm resolution, converted to rad/s by the drive backend) must be below the limit (`OAMR_LIFT_STOP_WHEEL_MRPM`, 1000 = 1 rpm) at every evaluation of the hold
(`OAMR_LIFT_STOP_HOLD_MS`, 500). The two wheels are judged **each on its own**: wheels turning in opposite directions each below 1 rpm are "stopped" by this rule. The model of #84 uses a
different criterion (body speed v and yaw rate w from the two wheels, with a track width, 0.01 m/s and 0.02 rad/s); both are supported by the core, each only when its limits are configured, and the
vectors run on the v / w one unchanged. The board configures the per-wheel one only (no track width is needed). **For Evans:** the two differ; the rpm rule is the one decided.

**Freshness** is the local time at which this firmware saw the evidence arrive; no ROS or header timestamp is used. A wheel sample older than `OAMR_LIFT_WHEEL_STALE_MS` (100) is not
"stopped" evidence; an ArmStatus message older than `OAMR_LIFT_ARM_STALE_MS` (200) is stale. Both are TODO(Evans) settings (the 200 ms is the test value of the #84 vectors).
A counter value that is already in the ArmStatus struct at start is stale RAM and not a message.

**Re-grant, and "never restored automatically".** The contract (`docs/ctl017_permit_contract.md` section 1) says the permit is "never restored automatically or replayed". `model.py` has no latch:
when the evidence is complete again the flag is granted again with the next frame (the vectors `permit_base_06` and `permit_ctl_03` show it), and that is what this firmware does. The reading that
makes the two agree: what is never restored automatically is the **lift's motion**: after a withdrawal CTL-017 needs a new permit **and** a new command (`docs/safety/lift-motion.md` section 3.5 of
the same branch, vector P11). The permit flag itself comes back with the evidence. If Evans wants the flag to stay at 0 after a withdrawal until a deliberate step (a latch that needs an operator
action), that is a different rule and a new vector; it is not implemented. The firmware never sends a lift command, so it cannot restore a motion by itself in any case.

## 3. Reason codes

I8 Lift Permit design v0 (Evans, 15 Dec 2026); the contract section 4.6 carries the same table. CTL-017 copies the code into 0x2104:02 and does not interpret it.

| Code | Name | When the producer sends it (internal reason of #84's model) |
|---|---|---|
| 0 | NONE | the permit is granted |
| 1 | UNKNOWN | boot (`BOOT`), not configured (`NOT_CONFIGURED`), and **any denial during the first `OAMR_LIFT_UNKNOWN_HOLD_MS` (1000) after start** (a report only: the deny does not depend on it) |
| 2 | BASE_MOVING | a wheel at or above the limit (`BASE_MOVING`), or the base has not yet been below it for the whole hold (`BASE_STOP_NOT_QUALIFIED`) |
| 3 | BASE_FEEDBACK_INVALID | a wheel's feedback is missing, invalid or older than the wheel limit |
| 4 | ARM_STATUS_MISSING | no accepted ArmStatus (none yet, a rejected message, a wrong or no session, a report marked invalid) |
| 5 | ARM_STATUS_STALE | the last accepted ArmStatus is older than the arm limit |
| 6 | ARM_POSE_UNSAFE | either arm, or the combined pose, is not STOWED (CARRY, OTHER and UNKNOWN included) |
| 7 | ARM_MOTION_ACTIVE | either arm's motion state is not idle |
| 8 | ARM_CONTROLLER_FAULT | either arm's health is not OK |
| 9 | BASE_FAULT | the base's health is not OK, or a blocking fault (section 2, item 4) |
| 10 | CTL017_LINK_LOST | the CTL-017 link is not alive |

Two internal reasons share a code (`BASE_MOVING`/`BASE_STOP_NOT_QUALIFIED` and `BOOT`/`NOT_CONFIGURED`); the UNKNOWN window is the only place where the wire code is less specific than the internal reason.
Why a window: right after boot every evidence source is still arriving (the drive path alone takes about a second to be configured); "unknown" is the honest answer for that time, and the grant is
not delayed by it. The window's length is a TODO(Evans) setting.

## 4. The permit frame and the CTL-017 link

Contract: openamr-upperbody-fw, branch `night-shift/fw9-lift-motion-fix2-2026-12-16` (head 5ad4996): `docs/ctl017_permit_contract.md` (blob 99ff07cb, last changed in commit 5352d52),
`docs/ctl017_object_dictionary.md` (blob 362c3a45, last changed in commit aa8485d), and for the CTL-017 side of the rules `docs/safety/lift-motion.md` sections 3 and 4. This firmware redefines none of them.

| Item | Value | Source |
|---|---|---|
| frame | RPDO3 of node 0x10, COB-ID **0x410**, **6 bytes**, base to CTL-017 | decision of 15 Dec; contract 4.1 (a default-connection-set slot of node 0x10), lift-motion 4.1 |
| byte 0 | flag u8: 1 = permit, 0 = no permit (the producer sends only 0 or 1; the consumer treats any other value as no permit) | contract 4.5 |
| bytes 1 to 2 | producer boot identity u16, the low 16 bits of the I8 boot_id | contract 4.3 |
| bytes 3 to 4 | sequence u16, +1 per frame transmitted by this boot, 65535 wraps to 0, the first frame of a boot is 1 | contract 4.2; lift-motion 4.2 rule 2 (forward = difference 1 to 32767 mod 2^16) |
| byte 5 | reason u8 | contract 4.6 |
| byte order | little endian | CANopen (CiA 301). **The contract states no byte order for this object**; its OD says "little endian" for TPDO1 (OD section 3) and lift-motion 4.1 says "u16 LE" for boot and sequence: this firmware sends little endian, and a host test pins the bytes |
| period | **50 ms** (`OAMR_LIFT_PERMIT_PERIOD_MS`), anchored: a late pass does not move the next frame; a frame the controller refuses is repeated at the next pass and does not use up its sequence number | decision of 15 Dec; contract 4.4 (the period belongs to the producer) |
| withdrawal | a change from 1 to 0 sends a frame **at once** (an extra frame; the grid restarts 50 ms after it) | this design; the contract says "withdrawn at once" |
| stale at CTL-017 | **200 ms** (CTL-017's 0x1402:05, `OAMR_LIFT_PERMIT_STALE_MS`, recorded here, enforced by the node) | decision of 15 Dec; lift-motion 4.1 |

The timeouts are **separate settings and never merged** (contract 4.4): permit period 50 ms and stale time 200 ms (the stale time covers at least two periods: a static assert); the
consumer timeout of CTL-017's heartbeat 300 ms (D15); the TPDO1 status timeout 300 ms (TODO(Evans)); the base's heartbeat period 100 ms (the OD's proposal, TODO(Evans)).

Other frames of the link (OD sections 1 to 3, from the base controller, node 0x01, as NMT master):

- **NMT start** (0x000: 0x01 0x10) when CTL-017's heartbeat is alive and says boot-up, pre-operational or stopped (the PDOs run in OPERATIONAL only), repeated every `OAMR_LIFT_NMT_RETRY_MS` (100) until it is operational; never sent to a node that has not been heard; nothing else is ever sent on 0x000.
- **Heartbeat** 0x701: the boot-up message (one byte 0x00), then 0x05 every 100 ms. CTL-017 consumes it with 300 ms; its lift refuses MOVE_TO_STOP with cmd_result 12 while it is stale.
- **Heartbeat consumer** of 0x710 with 300 ms (D15). **TPDO1 LiftStatus** (0x190) is kept (state, flags, position, active stop, last_seq, cmd_result, status_counter); the counter is supervised as D15 says: a gap of more than 3 is lost, trusted again after 3 frames in sequence; a node boot-up or any non-operational heartbeat starts the supervision again. TPDO2 and EMCY are counted, the EMCY code is kept; no decision rests on them. cmd_result is recorded (`last_cmd_result`), nothing acts on it.
- **The link is alive** when the heartbeat is within its timeout, the last heartbeat said OPERATIONAL, and the TPDO1 status is in sequence and fresh. (The OD does not define "link alive" for the base; this is the definition of this firmware, and it is stricter than the heartbeat alone.)
- **NEVER SENT: RPDO1 LiftCommand (0x210) and RPDO2 AuxCommand (0x310)**, and no SDO. The module has no function that builds them.

FDCAN3 is configured by the generated code (500 kbit/s, one standard filter, RX FIFO 0 of 16, TX FIFO of 4, `FDCAN3_IT0` enabled) and started by `board_can3_start()` with a classic mask filter on the node number (0x010, mask 0x07F: EMCY 0x090,
TPDO1 0x190, TPDO2 0x290, SDO answer 0x590, heartbeat 0x710). Same shape as `board_can.c`; the one change of that file is a three-line branch in `HAL_FDCAN_RxFifo0Callback` that hands the FDCAN3 event to `board_can3_rx_fifo0()`.
FDCAN1 and FDCAN2 behave as before; FDCAN2 stays silent.

## 5. ArmStatus (placeholder schema) and the host interface

The schema is **not agreed with manipulation**; every field and encoding below is a TODO(Evans) placeholder, and the micro-ROS subscriber is a later step (2.4). ArmStatus reaches the firmware the way the
`/cmd_vel` host struct does: a plain struct in RAM, the symbol `arm_status_if` (`oamr_arm_status_if_t`, 17 words), written payload first and `update_counter` last by the adapter (a debugger, or the Renode feeder, until then).

| Field | Meaning (placeholder) |
|---|---|
| `session_current` | the session the adapter has established with the manipulation side; 0 = none: every report is rejected |
| per arm: `identity` | which arm controller (carried, not used in a decision) |
| per arm: `session` | must equal `session_current`; a change of `session_current` drops the evidence at once |
| per arm: `sequence` | must advance (wrap-safe) between two accepted reports of that arm; a repeat or a step back is rejected |
| per arm: `pose_class` | 0 UNKNOWN, 1 STOWED, 2 CARRY, 3 OTHER (the values of `oamr_pose_t`); anything else is UNKNOWN; only STOWED is permitted |
| per arm: `motion_state` | 0 = idle; any other value (trajectory, jog, motion, stopping, unknown) is "active" |
| per arm: `health` | 0 = OK; any other value is "not healthy" |
| per arm: `validity` | 1 = valid; any other value drops the evidence |
| `bimanual_pose` | the combined pose class, as the #84 vectors carry one; only STOWED is permitted. **Not in the list of fields decided on 17 Dec**: kept because the oracle needs it |
| `update_counter` | a change is one new message; its local receipt time is the freshness |

Missing or stale ArmStatus denies. The freshness limit is a TODO(Evans) setting (`OAMR_LIFT_ARM_STALE_MS`).

## 6. The base motion interlock

Wheel commands are rejected unless fresh, current-session ArmStatus says both arms are STOWED and idle. Missing or stale ArmStatus denies. It uses the same arm evidence as the permit (one
source, one freshness limit); it looks at nothing else. `oamr_motion_interlock_check()` decides and counts every check and every denial.

**Where it is hooked.** The drive control of #95 sends zero velocity targets unless the permit hook of `board_motion.c` says GRANTED. That hook now says GRANTED only when the motion supervisor's
permit **and** the interlock allow (the supervisor is asked first, so the interlock is checked, and counted, only when targets would otherwise pass). This is the whole change to the part B files
(`board_motion.c`: one expression and one include).

**What a denial is.** It zeroes the targets of that control tick. It is **not** a stop of the supervisor: the supervisor stays enabled, and the targets flow again when the evidence is complete again (a
fresh /cmd_vel is still needed, as always). If the interlock should instead stop the supervisor, so that a deliberate new enable is needed after an arm leaves STOWED, that needs a new stop cause in
`motion_supervisor.h` (`OAMR_STOP_ARMS`) and an input of `oamr_motion_inputs_t`; this was not done because it changes the part B files and their tests. **For the advisor and Evans.**

**Bench profile "no arms fitted"** (Stage 1, arms unplugged). A build option (CMake cache variable `OAMR_BENCH_NO_ARMS`, preset `Bench-NoArms`) that **skips the ArmStatus check of the motion interlock and nothing
else**. Every skipped check is counted (`interlock_bench_skips`) and the profile is in the record from the first pass (`bench_no_arms`, `deploy_profile`) for the status of step 2.4 to publish. It is OFF in
every release preset: the four Release presets set the deploy profile (`OAMR_DEPLOY_PROFILE`, which also defaults to ON for any other Release build), CMake refuses `OAMR_BENCH_NO_ARMS` together with it (a CI step
runs it and requires the failure), and `oamr_lift_config.h` stops the compiler with `#error` for both defined (a host test compiles it).
**What it does to the permit: nothing.** With no ArmStatus the permit stays denied with reason ARM_STATUS_MISSING (4), forever, however stopped the base is, and the Robot test checks it. With ArmStatus fresh and
STOWED the permit is judged as in any build. It can never make the lift permit grant without arms evidence.

## 7. Settings (`Config/oamr_lift_config.h`, CMake cache variables of the same name)

| Setting | Default | Source or status |
|---|---|---|
| `OAMR_LIFT_PERMIT_PERIOD_MS` | 50 | decision of 15 Dec; range 10 to 100 |
| `OAMR_LIFT_PERMIT_STALE_MS` | 200 | decision of 15 Dec (CTL-017's setting, recorded only); at least two periods |
| `OAMR_LIFT_HB_CONSUMER_TIMEOUT_MS` | 300 | D15 |
| `OAMR_LIFT_HB_PRODUCER_MS` | 100 | OD proposal, TODO(Evans) |
| `OAMR_LIFT_STATUS_TIMEOUT_MS` | 300 | TODO(Evans) |
| `OAMR_LIFT_NMT_RETRY_MS` | 100 | TODO(Evans) |
| `OAMR_LIFT_UNKNOWN_HOLD_MS` | 1000 | TODO(Evans) |
| `OAMR_LIFT_STOP_HOLD_MS` | 500 | E-01 rev 5, provisional pending B5 |
| `OAMR_LIFT_STOP_WHEEL_MRPM` | 1000 | E-01 rev 5, provisional pending B5 |
| `OAMR_LIFT_WHEEL_STALE_MS` | 100 | TODO(Evans) |
| `OAMR_LIFT_ARM_STALE_MS` | 200 | TODO(Evans) with the manipulation owners (the vectors' test value) |
| TPDO1 gap limit and resync frames | 3 and 3 | D15 (constants) |
| `OAMR_BENCH_NO_ARMS`, `OAMR_DEPLOY_PROFILE` | off, on in release | section 6 |

The boot identity is the **I8 boot_id of /base/status** (step 2.4, `board_base_boot_id()`; `board_lift_init()` runs after `board_base_status_init()`): a counter in a no-init RAM that counts up across a reset that keeps power,
and a hash of the SRAM pattern, the unique device id and the reset flags at power-up (`oamr_boot_id_next`, firmware/base_status). The permit frame carries its **low 16 bits**. So the frame's identity changes with
every warm reset (65536 resets until it repeats), and at power-up repeats with the probability of a 16-bit collision (contract 4.2 and 4.3 name both limits). A restart of the base is therefore seen by CTL-017 as a boot
identity change (lift-motion 4.2 rule 7: withdraw, new baseline, a grant at the next forward frame), and the frame's identity and /base/status carry the same boot_id (a Robot test compares them).

## 8. Tests and evidence

- **The #84 vectors** (`tests/spec/vectors/permit_*.yaml`, byte for byte as on #84): the ten files, checked against `tools/spec/model.py` (unchanged) and replayed against the C code through
  `tests/host/safety/permit_vector_driver.c` (changed only to refuse any pose set but STOWED), with gcc, AddressSanitizer and UndefinedBehaviorSanitizer (`tests/spec/test_permit_vectors.py`). No vector is weakened.
- **Host tests** (`tests/host/safety`): the permit core (STOWED only, the stop criterion to the microsecond, freshness, sessions and sequences, configuration), the interlock (including the bench profile), the link (frame
  layout and little endian, period and anchoring, retry without using a sequence number, wrap, immediate withdrawal, NMT start, heartbeats, the three timeouts, the status gaps, nothing but link frames), the orchestration (boot, every grant
  condition, every withdrawal with its code, re-grant, reset, sessions, stale RAM, bench and deploy), and the settings header with its refusals.
- **Renode** (`tests/renode/robot/oamr_lift_permit.robot`, run on a release image and on the bench image): the permit at boot (UNKNOWN, 50 ms, incrementing sequence, the boot identity), grant only with every condition, each
  withdrawal with its code, re-grant without a lift command, wheel motion and the hold, the model's stale rule, a frame of another session, the watchdog reset, the interlock with missing, stale and unsafe ArmStatus, the deploy and bench reports.
  The node on the bus is `tests/renode/models/OamrCtl017Model.cs`, a model of CTL-017 **made from the contract**: it implements the NMT, the heartbeat consumer and producer, TPDO1/TPDO2, the permit rules 1 to 11 of lift-motion 4.2 with the 200 ms stale rule on
  its own clock, and the command admission of lift-motion 3.2 (cmd_result 0x80 for no permit), and has test options to stop answering, to drop the permit frames, to restart, and to inject frames including one of another session. It is a test instrument, not CTL-017's firmware.
  The ArmStatus comes from `OamrArmFeeder.cs`, which stands in for the micro-ROS adapter.

## 9. What this does not prove

- That CTL-017's real firmware, or the real lift, behaves as the model does: the model is built from the contract documents, not from a measurement and not from CTL-017's code.
- Any timing on the real bus: Renode has no CAN bit timing, arbitration or error counters; the real period, jitter and the withdrawal latency are first power-up items.
- Anything about the real drive's feedback (the ZLAC model is an assumption of a drive), the real arms' ArmStatus (the schema is a placeholder), or the real Y32.
- That the thresholds are right: 1 rpm, 500 ms, 200 ms and the others are decisions or TODO(Evans) settings, not validated values.
- Safety integrity: no performance level, no failure analysis. The hardwired chain removes the lift motor power independently of this.

## 10. For Evans

1. **Reason mapping.** BASE_STOP_NOT_QUALIFIED is sent as BASE_MOVING (2); BOOT and NOT_CONFIGURED as UNKNOWN (1); the UNKNOWN window of the first second (section 3).
2. **Re-grant.** The flag is granted again as soon as the evidence is complete (model.py, the vectors); the contract's "never restored automatically" is read as being about the lift's motion (section 2). A latch is a decision for you.
3. **Boot identity** is the 32-bit boot_id of step 2.4 cut to 16 bits (section 7): 16 bits repeat by chance at power-up, and after 65536 warm resets; the contract (4.2) already lists the 32-bit variants (a full 8-byte frame).
4. **ArmStatus** schema, freshness limit, and the combined pose field (section 5).
5. **Link alive** includes the operational state and the TPDO1 status (section 4); the contract does not define it.
6. **Stop criterion**: per wheel in rpm (decided) against the v / w of the vectors (section 2).
7. **Interlock denial** zeroes targets and does not stop the supervisor (section 6).
8. **Blocking fault** is a drive-path fault, Y32 not confirmed closed, or FDCAN3 bus-off; a statusword fault of the drive that the part B supervisor handles is not in it.
9. **The contract documents and lift-motion.md differ** in the numbering of RPDO1 ops (the OD: 2 CLEAR_FAULT and 3 START_HOMING; lift-motion 3: 2 START_HOMING and 3 CLEAR_FAULT); the base sends no command, so this firmware does not depend on it, and the model implements STOP and MOVE_TO_STOP only.
10. **Contract gaps**: no byte order is stated for the permit; the "boot identity changes and the flag stays permit" vector (P6) ends in an unfinished sentence ("not trusted until (owner rule)"); lift-motion 4.2 rule 1 and 7 resolve it as a baseline frame plus one forward frame, which the model follows.
11. **/base/aux_status**: `lift_permit`, its reason code and `lift_permit_max_age_ms` are still the placeholders of step 2.4 (UNKNOWN, 1, 0): the phase 2 Robot and host tests assert them, so they are not overridden here. The values are available: `board_lift_record` holds the flag and the reason code, and the stale time CTL-017 applies is `OAMR_LIFT_PERMIT_STALE_MS`. Hooking them is two lines in `board_base_status.c` and the change of three expectations of the phase 2 tests.
12. **base_stopped** is computed twice with the same rule and separate settings: `oamr_base_stopped_t` of step 2.4 (`OAMR_BASE_STOPPED_RPM_X100`, `OAMR_BASE_STOPPED_HOLD_MS`, for the status record) and the permit's (`OAMR_LIFT_STOP_WHEEL_MRPM`, `OAMR_LIFT_STOP_HOLD_MS`). The permit's is the one that gates the lift; `board_lift_base_stopped()` returns it. Unifying the two settings is a decision for Evans and the phase 2 owner.
