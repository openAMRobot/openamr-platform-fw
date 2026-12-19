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
permitted; #84's `approved_poses` mask, its CONFLICT C8, is resolved to STOWED only); "base stopped" is the **one shared base_stopped rule** of the firmware (E-01 rev 5: both wheels below 1 rpm continuously for 500 ms; settings
OAMR_BASE_STOPPED_RPM_X100 and OAMR_BASE_STOPPED_HOLD_MS, provisional pending B5; Evans, 18 Dec, decision 5; docs/hardware/stm32h723/zlac-motion-path.md section 5.1) (section 7.1); the frame and the reason codes are the I8 Lift Permit design v0; the producer is the base, CTL-017 is the final gate (platform-fw #20, D14).

## 2. The grant rule

The permit flag is 1 only when **all** of these hold at the evaluation:

1. the base is stopped, **by the one shared rule** (`board_base_stopped()`, section 7.1): both wheels below the limit continuously for the hold time, from valid ZLAC feedback; invalid feedback is "not stopped" and restarts the hold;
2. fresh, current-session ArmStatus says both arms and the combined pose are **STOWED**, with no active trajectory, jog, motion or stopping, and healthy controllers;
3. the base controller's own health is OK (the main loop's clock, input and sense checks);
4. no blocking fault: a latched drive-path fault, the Y32 contacts not confirmed closed (open or unknown), or FDCAN3 bus-off;
5. the CTL-017 link is alive.

It is withdrawn **at the evaluation that sees a loss** (one main-loop pass), and the link sends a frame in that same pass (section 4), not at the next 50 ms. After boot or reset nothing survives:
the producer starts with no evidence and no session, the permit is 0 with reason UNKNOWN, and it is granted only after a fresh complete evidence set has been seen.
Restoring replays no lift command: this firmware has no function that builds RPDO1 or RPDO2 (section 4), and a Robot test checks that no such frame is ever on the bus.

The evaluation is the model of #84 (`tools/spec/model.py`, `BasePermitModel`), ported to C and replayed against its ten vectors (section 8). Order of the reasons (the first that applies):
not configured; wheel feedback not valid; base moving; stop not yet qualified; ArmStatus missing; ArmStatus stale; arm fault; arm motion; arm pose; base fault; link lost.

**Stop criterion.** There is none in the permit. The permit producer takes a **stop evidence** once per pass from the one base_stopped rule (section 7.1): STOPPED, NOT_QUALIFIED (both wheels
below the limit now, the hold not complete), MOVING, or UNKNOWN (the wheel feedback is not valid). The model of #84 judges the wheels from samples (the v / w criterion with a track width, the
hold, the freshness); that computation is **not in the firmware any more**: the vector driver carries it in its own test harness (`tests/host/safety/wheel_stop_harness.h`) and hands the result to the same
producer as the evidence, so the ten vectors still run unchanged against the producer that is in the image.

**Freshness** of the ArmStatus is the local time at which this firmware saw the evidence arrive; no ROS or header timestamp is used. An ArmStatus message older than `OAMR_LIFT_ARM_STALE_MS` (200) is
stale (a TODO(Evans) setting: 200 is the test value of the #84 vectors). The freshness of the wheel feedback is the drive backend's (it refuses a sample older than `OAMR_ZLAC_FEEDBACK_MAX_AGE_US`, 60 ms): the
permit has no wheel freshness setting. A counter value that is already in the ArmStatus struct at start is stale RAM and not a message.

**Re-grant, and "never restored automatically".** The contract (`docs/ctl017_permit_contract.md` section 1) says the permit is "never restored automatically or replayed". `model.py` has no latch:
when the evidence is complete again the flag is granted again with the next frame (the vectors `permit_base_06` and `permit_ctl_03` show it), and that is what this firmware does. The reading that
makes the two agree: what is never restored automatically is the **lift's motion**: after a withdrawal CTL-017 needs a new permit **and** a new command (`docs/safety/lift-motion.md` section 3.5 of
the same branch, vector P11). The permit flag itself comes back with the evidence. If Evans wants the flag to stay at 0 after a withdrawal until a deliberate step (a latch that needs an operator
action), that is a different rule and a new vector; it is not implemented. The firmware never sends a lift command, so it cannot restore a motion by itself in any case.

**Decided (Evans, 19 Dec, after the independent audit's 19 Dec spot-check): re-grant is OK, conditional on a receiver-observed withdrawal.** The motion-enabled receiver (openamr-upperbody-fw #29, `docs/safety/lift-motion.md` around line 119 and lines 144 to 150, and `docs/ctl017_permit_contract.md` P11) requires a **new permit generation AND a new command** before a motion resumes; a repeated RPDO1 is a keep-alive, not a command. So the **permission** may be freshly recomputed and granted again when the evidence is complete, and the **motion** may not resume by itself. The contract's literal sentence that the permit is "never restored automatically" (its line 9) should say that: permission may be recomputed, motion may not resume. This applies to the receiver that has the motion state, not to the raw optional PDO layer (a receiver without it sees only flags).
The condition is that the receiver **observes the withdrawal**. This firmware sends a recovered grant on a later period (after the deny is known to be transmitted, section 8a), but CTL-017 cannot discard a command on a withdrawal that it never sees (a deny lost on the bus) or that it sees only as a timeout of the frames; P11 therefore does not close the delivery finding H3: the delivery of the deny (section 8a) is what makes the receiver's observation likely, and a real-bus measurement (first power-up item 49) is what shows it.

## 3. Reason codes

I8 Lift Permit design v0 (Evans, 15 Dec 2026); the contract section 4.6 carries the same table. CTL-017 copies the code into 0x2104:02 and does not interpret it.

| Code | Name | When the producer sends it (internal reason of #84's model) |
|---|---|---|
| 0 | NONE | the permit is granted |
| 1 | UNKNOWN | boot (`BOOT`), not configured (`NOT_CONFIGURED`), and **any denial during the first `OAMR_LIFT_UNKNOWN_HOLD_MS` (1000) after start** (a report only: the deny does not depend on it) |
| 2 | BASE_MOVING | the shared rule says not stopped with valid feedback: a wheel at or above the limit (`BASE_MOVING`), or both below it for less than the hold (`BASE_STOP_NOT_QUALIFIED`) |
| 3 | BASE_FEEDBACK_INVALID | the wheel feedback is not valid (missing, invalid, stale: the drive backend's validity) |
| 4 | ARM_STATUS_MISSING | no accepted ArmStatus (none yet, a rejected message, a wrong or no session, a report marked invalid) |
| 5 | ARM_STATUS_STALE | the last accepted ArmStatus is older than the arm limit |
| 6 | ARM_POSE_UNSAFE | either arm, or the combined pose, is not STOWED (CARRY, OTHER and UNKNOWN included) |
| 7 | ARM_MOTION_ACTIVE | either arm's motion state is not idle |
| 8 | ARM_CONTROLLER_FAULT | either arm's health is not OK |
| 9 | BASE_FAULT | the base's health is not OK, or a blocking fault (section 2, item 4) |
| 10 | CTL017_LINK_LOST | the CTL-017 link is not alive |

Two internal reasons share a code (`BASE_MOVING`/`BASE_STOP_NOT_QUALIFIED` and `BOOT`/`NOT_CONFIGURED`); the UNKNOWN window is the only place where the wire code is less specific than the internal reason.
Why a window: right after boot every evidence source is still arriving (the drive path alone takes about a second to be configured), so a denial in that second is reported with the reason UNKNOWN (1) and not with a cause that may only be a source that has not arrived yet.
**The first second is for reporting an unknown reason on a denial. It is not a grace period and not a mandatory wait** (Evans, 18 Dec): the CAN flag is false at boot, a grant needs fresh, complete evidence **also within that first second** (a host test and the Robot test show a grant before 1000 ms), and the reason of a grant is NONE. After the window a denial carries its actual reason.
In the aux report a running producer that is denying says NO with the reason 1 while the window masks it; the actual cause stays in the diagnostic record (`reason_internal` of `board_lift_record`). The window's length is a TODO(Evans) setting.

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
| byte order | **little endian** (decided) | the 15 Dec decision, written into the permit contract by the docs proposal openamr-upperbody-fw #29 (draft; it also finishes vector P6 and notes the 16-bit boot identity as an open item). Until it is merged the contract file of the branch cited above states no byte order; CANopen (CiA 301) and its OD (TPDO1) and lift-motion 4.1 ("u16 LE") agree with it. A host test pins the bytes |
| period | **50 ms** (`OAMR_LIFT_PERMIT_PERIOD_MS`), anchored: a late pass does not move the next frame; a frame the controller refuses is repeated at the next pass and does not use up its sequence number | decision of 15 Dec; contract 4.4 (the period belongs to the producer) |
| withdrawal | a change from 1 to 0 **latches a pending deny and its reason** and sends a frame **at once** (an extra frame; the grid restarts 50 ms after it). Until a frame whose payload is the deny has been accepted by the CAN controller, **no other permit frame is sent**: a refused send, and evidence that recovers before the retry, cannot turn the withdrawal into a grant on the wire (the frame that finally goes out is the deny with the latched reason; the next frame, on the grid, follows the live flag). A deny never carries the reason 0 (0 is only for a grant; NONE with a denial is sent as UNKNOWN). **Accepted is not delivered** (independent firmware audit, 19 Dec spot-check, finding H3): after acceptance no permit frame is sent, a grant least of all, until the controller **reports the transmission** of the deny (TXBTO); a deny that is cancelled, flushed or no longer known is queued again (a new frame, a new sequence, after a fifth of the permit period). `permit_withdraw_frames` counts the deny payloads **accepted** by the controller; `permit_withdraw_transmitted` counts the ones whose **transmission the controller reported** (the delivered withdrawals: still not an acknowledgement from CTL-017 and not proof that it acted; that is a hardware observation); `permit_withdraw_lost` the ones that never went out. The flag of a flapping decision keeps the **latest** denial reason (the reason latched at the latest 1-to-0 transition), not the first | this design; the contract says "withdrawn at once"; independent firmware audit, 18 Dec, finding H3 |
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
`/cmd_vel` host struct does: a plain struct in RAM, the symbol `arm_status_if` (`oamr_arm_status_if_t`, 17 words), published with an **odd / even generation** (`update_counter`, the last word) by the adapter (a debugger, or the Renode feeder, until then): see the protocol below.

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
| `update_counter` | the **generation** of the snapshot: odd while the producer is writing, even when it is complete; a new even value is one new message, and its local receipt time is the freshness |

**Publication protocol** (independent firmware audit, 18 Dec, finding H8). The 17 words are shared with a producer that is not synchronised with the main loop, so a word-by-word copy is not coherent by itself (a reader could take a mixed payload under a counter that has not moved yet). The snapshot is a **seqlock**:
the producer makes the generation odd, writes the 16 payload words, then makes it even (`oamr_arm_status_publish()`, fences between); the reader (`oamr_arm_status_read()`, used by `board_lift.c`) takes a copy only between two reads of the **same even** generation and tries again otherwise (four attempts per pass). Only such a copy is one complete message, and only a complete generation refreshes the evidence:
a producer that stops between two words leaves the generation odd and nothing is accepted from it (the evidence ages out as ARM_STATUS_STALE); the permit core also ignores an odd generation. A generation that is odd at start-up is ignored, and the first even one is only remembered (stale RAM, as before). Passes in which the snapshot could not be read are counted (`arm_unstable_reads` of the record).
A producer written for the first version of the interface (a plain +1 per message, the counter last) must be changed: its odd values are read as "writing".

**Limit of the protocol, to be reworked before any asynchronous C producer is wired** (independent firmware audit, 19 Dec spot-check, finding H8). The protocol is correct for the model's writer (the Renode feeder, which stops between words and which the host tests interleave), but it is **not** a memory model for C: the reader (`board_lift.c`, `arm_word()`) reads a plain struct through a volatile word pointer, and fences do not make racing accesses to the plain payload atomic. Two C contexts that run concurrently (an interrupt or another thread writing, the main loop reading) would need either **serialised ownership** (the producer fills a private copy and hands it over in one step, for instance by a critical section or by the main loop being the only context that touches the interface) or a **real array of atomic words** with ordered single-writer publication at **both** ends. No asynchronous subscriber is wired in this branch (the writers are the debugger, the Renode feeder and the host tests), so nothing is wrong today; the micro-ROS subscriber of a later step must not simply call `oamr_arm_status_publish()` from its callback and rely on this.

Missing or stale ArmStatus denies. The freshness limit is a TODO(Evans) setting (`OAMR_LIFT_ARM_STALE_MS`).

## 6. The base motion interlock

Wheel commands are rejected unless fresh, current-session ArmStatus says both arms are STOWED and idle. Missing or stale ArmStatus denies. It uses the same arm evidence as the permit (one
source, one freshness limit); it looks at nothing else. `oamr_motion_interlock_check()` decides and counts every check and every denial.

**Where it is hooked.** The drive control of #95 sends zero velocity targets unless the permit hook of `board_motion.c` says GRANTED. That hook now says GRANTED only when the motion supervisor's
permit **and** the interlock allow (the supervisor is asked first, so the interlock is checked, and counted, only when targets would otherwise pass). This is the whole change to the part B files
(`board_motion.c`: one expression and one include).

**What a denial is.** It zeroes the targets of that control tick. It is **not** a stop of the supervisor: the supervisor stays enabled, and the targets flow again when the evidence is complete again (a
fresh /cmd_vel is still needed, as always). **Decided (Evans, 18 Dec): zeroing the targets is correct for the interlock, with no supervisor stop.**

**The interlock and the supervisor's "permit denied" quick stop are two different things, and stay separate.** Since integration step 2 the supervisor has an input for a denied permit
(`oamr_motion_inputs_t.permit_denied`, fed by `board_motion_permit_deny_mask` and set with `board_motion_permit_deny(bits, deny)`): while the drive is enabled a denial is the stop cause
`OAMR_STOP_PERMIT_DENIED`, a **quick stop** (`oamr_stop_type()`: 0x0002), and an enable request is refused with `OAMR_REJECT_PERMIT`. **Bit 0 of the mask is reserved for the lift permit, and Phase 3 does not set it, and neither
does the interlock.** Reasons:

- The **lift permit flag** must not feed it: the permit is 0 whenever the base moves (it needs a stopped base), so wiring it to the quick stop would stop the robot every time it drives. The permit is a message to CTL-017, not a condition for the wheels.
- The **interlock** is a condition for the wheels (an arm that leaves STOWED, or no ArmStatus, in a robot that is moving), and the decision above is that it only zeroes the targets of the tick. Using bit 0 would turn each such tick into a quick stop with an
  enable that must be requested again, and would change the supervisor's record (`permit_deny_mask`, `OAMR_REJECT_PERMIT`) for a case that is not a lift permit.
- The two are counted apart: the interlock in `board_lift_record` (checks, allowed, denied, bench skips), the supervisor's denial in `board_motion_record` words 53 to 63.

If Evans later wants the arms leaving STOWED to quick-stop a moving robot, the interlock's decision (not the permit flag) would set a bit of the mask other than bit 0 or bit 0 itself by a decision: nothing else changes.
The phase 2 supervisor is not changed by this branch.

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
| `OAMR_LIFT_ARM_STALE_MS` | 200 | TODO(Evans) with the manipulation owners (the vectors' test value) |
| TPDO1 gap limit and resync frames | 3 and 3 | D15 (constants) |
| `OAMR_BENCH_NO_ARMS`, `OAMR_DEPLOY_PROFILE` | off, on in release | section 6 |

**Removed in integration step 2:** `OAMR_LIFT_STOP_HOLD_MS`, `OAMR_LIFT_STOP_WHEEL_MRPM` and `OAMR_LIFT_WHEEL_STALE_MS`. A build that still passes one is refused (CMake and the settings header; two host tests), not ignored. There is no alias.

### 7.1 base_stopped: one rule, one setting

The firmware has **one** base_stopped rule: `oamr_base_stopped_t` (`firmware/base_status`), updated once per main-loop pass in `board_base_status_poll()` and read through `board_base_stopped()`; its settings are
`OAMR_BASE_STOPPED_RPM_X100` (100 = 1 r/min) and `OAMR_BASE_STOPPED_HOLD_MS` (500) in `Config/oamr_base_config.h` (E-01 rev 5, provisional pending B5; Evans, 18 Dec, decision 5; docs/hardware/stm32h723/zlac-motion-path.md section 5.1
says the lift permit must take this value and must not compute a second rule or add a second setting). Its consumers are the status record, the supervisor's quick stop and **this permit**.
The board hands the permit three facts of that one state per pass (`oamr_lift_stop_evidence()`): the feedback is valid (`board_motion_obs()->feedback_valid`), both wheels are below the limit now
(`board_base_stopped_below()`, an additive accessor in `board_base_status.c` of the same state: `below_since_us != 0`), and the rule says stopped. The permit has no wheel speed, limit, hold time or freshness of its own, and the vectors'
v / w criterion lives only in the test harness. A build check keeps it so: the three removed settings are refused, and the core has no wheel input.

### 7.2 /base/aux_status: the permit as the host sees it

`lift_permit`, `lift_permit_reason_code` and `lift_permit_max_age_ms` of `BaseAuxStatus` are the producer's report (before integration step 2 they were the placeholder UNKNOWN, 1, 0). The mapping, decided by Evans on 18 Dec:

| Field | Value |
|---|---|
| `lift_permit` | **YES (2)** when the permit flag is 1; **NO (1)** when it is 0, with any reason, **including the reason UNKNOWN that the first second masks a cause with**. **OBS_UNKNOWN (0) with the reason UNKNOWN (1) and an age of 0 is only for "no producer"** (the lift module is not running, for instance after an initialisation fault: the placeholder stays) |
| `lift_permit_reason_code` | the **reason byte of the permit frame, widened to the message field**: one shared table of 0 to 10 (section 3; the same table is in openamr-upperbody-fw #29 and in the proposed BaseAuxStatus): 0 **only for a grant**, 1 UNKNOWN, 2 to 10 as the table. It reports the producer's **decision**; it is **not an acknowledgement from the lift**: CTL-017 may not have received or acted on the frame |
| `lift_permit_max_age_ms` | **400** (decided by Evans, 18 Dec: ok for the REPORT): CTL-017's stale time for the frames, 200 ms (`OAMR_LIFT_PERMIT_STALE_MS`; contract 4.4, CTL-017 0x1402:05, lift-motion 4.1), plus one publication period of the message, 200 ms (`OAMR_BASE_AUX_PERIOD_MS`). **0 is invalid** and is never published by a running producer |

**Scope of the 400 ms.** It is the age bound of the **report** that a host reads, no more. It does **not** extend the 200 ms timeout that CTL-017 applies to the permit frames, and it does not change the 50 ms period of the frames. The host ages a **new, in-sequence observation** from its **local receipt time** (the message has no timestamp the host may use) and applies its own ceiling; an invalid, expired or retained old sample can never grant.
The aux report is information for the host; CTL-017 never reads it and stays the gate.
**Lag.** The report is the permit as of the previous main-loop pass (the status is filled before the permit is computed in a pass), so it lags the frames by **one pass at the aux sampling point**. The pass takes of the order of a millisecond, but that is an estimate and **not a bound on CAN or ROS delivery**: /base/aux_status is published at 5 Hz, and a message that is not confirmed in time is kept and sent again, so a host can see a report that is older than one pass by up to the delay of the transport; that is what the age bound and the host's own receipt time are for.

The boot identity is the **I8 boot_id of /base/status** (step 2.4, `board_base_boot_id()`; `board_lift_init()` runs after `board_base_status_init()`): a counter in a no-init RAM that counts up across a reset that keeps power,
and a hash of the SRAM pattern, the unique device id and the reset flags at power-up (`oamr_boot_id_next`, firmware/base_status). The permit frame carries its **low 16 bits**. So the frame's identity changes with
every warm reset (65536 resets until it repeats), and at power-up repeats with the probability of a 16-bit collision (contract 4.2 and 4.3 name both limits). A restart of the base is therefore seen by CTL-017 as a boot
identity change (lift-motion 4.2 rule 7: withdraw, new baseline, a grant at the next forward frame), and the frame's identity and /base/status carry the same boot_id (a Robot test compares them).

## 8. Tests and evidence

- **The #84 vectors** (`tests/spec/vectors/permit_*.yaml`, byte for byte as on #84): the ten files, checked against `tools/spec/model.py` (unchanged) and replayed against the C code through
  `tests/host/safety/permit_vector_driver.c` (it refuses any pose set but STOWED, and turns the vectors' wheel samples into the producer's stop evidence with `wheel_stop_harness.h`, test code only), with gcc (`tests/spec/test_permit_vectors.py`). No vector is weakened.
- **Host tests** (`tests/host/safety`): the permit core (STOWED only, the stop criterion to the microsecond, freshness, sessions and sequences, configuration), the interlock (including the bench profile), the link (frame
  layout and little endian, period and anchoring, retry without using a sequence number, wrap, immediate withdrawal, NMT start, heartbeats, the three timeouts, the status gaps, nothing but link frames), the orchestration (boot, every grant
  condition, every withdrawal with its code, re-grant, reset, sessions, stale RAM, bench and deploy), and the settings header with its refusals.
- **Renode** (`tests/renode/robot/oamr_lift_permit.robot`, run on a release image and on the bench image): the permit at boot (UNKNOWN, 50 ms, incrementing sequence, the boot identity), grant only with every condition, each
  withdrawal with its code, re-grant without a lift command, wheel motion and the hold, the model's stale rule, a frame of another session, the watchdog reset, the interlock with missing, stale and unsafe ArmStatus, the deploy and bench reports.
  The node on the bus is `tests/renode/models/OamrCtl017Model.cs`, a model of CTL-017 **made from the contract**: it implements the NMT, the heartbeat consumer and producer, TPDO1/TPDO2, the permit rules 1 to 11 of lift-motion 4.2 with the 200 ms stale rule on
  its own clock, and the command admission of lift-motion 3.2 (cmd_result 0x80 for no permit), and has test options to stop answering, to drop the permit frames, to restart, and to inject frames including one of another session. It is a test instrument, not CTL-017's firmware.
  The ArmStatus comes from `OamrArmFeeder.cs`, which stands in for the micro-ROS adapter.

## 8a. Delivery on the lift bus (finding H3, 19 Dec spot-check)

The FDCAN3 transmit FIFO has 4 elements, is strictly in order and retries by itself (`main.c`: `TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION`, automatic retransmission, no transmit events). Accepting a frame into it is not sending it: a grant that was accepted earlier can still be queued ahead of the deny of a withdrawal, and the heartbeat and NMT frames compete for the same elements.
There is **one mechanism** for this on the firmware: the transmit tracker of `firmware/transport` (`can_tx_tracker.h`, finding H2 of the motion path, with its exact-request identity), the same module that FDCAN1 uses, on the registers TXBRP, TXBTO, TXBCF and TXBCR. `firmware/lift_link/src/lift_tx.c` is only the mapping of the lift link frames onto it (`oamr/lift_tx.h`), not a second tracker:

- a **grant** (permit flag 1) is the tracker TARGET, a **deny** (permit flag 0) its CONTROL (a stop-class frame), heartbeat and NMT its OTHER;
- the **last element is reserved for a deny**: a heartbeat, an NMT start and a grant are refused while only that element is free (`tx_refused_reserved`); a deny is refused only when nothing at all is free (`tx_refused_full`) and is then retried at the next pass;
- a **deny supersedes the grants that are still queued**: their cancellation is requested before it is queued (`tx_grants_cancelled` counts the ones that never went out). A cancel that loses the race to the bus (the frame is already on the wire) is counted (`tx_cancel_lost_race`); that grant was then on the bus **before** the deny, by the order of the FIFO, and the deny follows it at once. A later grant does not cancel an earlier one (the tracker cancels targets only for a stop-class frame); grants queued while the bus is stuck carry the same flag and are cancelled together by the deny;
- **acceptance is told from completion**: the tracker gives every accepted frame an identity, and the link asks what became of the identity of its deny: pending, transmitted (TXBTO, for that very request) or not sent (cancelled in TXBCF, flushed, finished with neither flag: `tx_unknown_completions`, or no longer kept). Only a transmitted deny counts as delivered and ends the hold on the other permit frames (`permit_grants_withheld` counts the passes in which a due frame was held back);
- **overlapping withdrawals are booked** (round 5, independent firmware audit, 19 Dec round-4 spot-check): the link keeps a **ledger** of the accepted denies (four places) and asks for the fate of EACH, so that a second withdrawal while the first deny is still in the hardware does not forget the first: accepted = transmitted + lost + outstanding at every instant (`permit_withdraw_frames`, `permit_withdraw_transmitted`, `permit_withdraw_lost`, `deny_inflight` for "not empty"). A lost deny is sent again only if it is the latest one, so that the latest denial reason is the one that is delivered; while all four places are taken a latched deny is held (`permit_deny_held`), not forgotten;
- **nothing is sent on a clock that cannot be trusted**: `board_lift_poll()` (the retries, the heartbeat, the NMT start and the permit frames) is called only on a pass whose time is valid and returns at once when `board_loop_time_valid()` is false; the host test of the loop (`test_board_loop_clock.c`) checks that it is not called after the clock has failed or is not proven. The own 200 ms stale rule of CTL-017 withdraws the permit on the silence.

What it does not prove: that the real controller frees the FIFO element of a cancelled frame at once (the free level after a cancel in FIFO mode), that TXBTO is set at the times the model assumes, or the order after a bus error. These are first power-up observations (checklist item 49, with a CAN logger). The Renode controller model reports TXBTO for every transmitted frame; it has no bus errors.

## 8b. A failed clock: the lift stays silent (accepted by Evans, 19 Dec; independent firmware audit, 19 Dec round-4 spot-check)

When the loop clock cannot be trusted (`board_loop_time_valid()` is false: a failed clock, or one whose proof is not complete) the base controller sends **nothing** on the lift bus: no permit frame (not even a deny), no retry, no heartbeat, no NMT start. The lift poll is skipped by the loop and, as a guard of its own, `board_lift_poll()` returns before it reads or sends anything (`tests/host/base_io/test_board_lift_clock_guard.c` compiles the real file and checks that nothing is read, sent or counted on such a pass). The permit then ends **at the receiver**, by CTL-017's own stale rule.

What that rule is, and is not:

- **The 200 ms is counted from the last VALID grant that CTL-017 RECEIVED**, plus the service latency of the receiver. It is **not** a 200 ms deadline from the moment the H723 clock failed: grants that were already accepted by the CAN controller of the base (it retries by itself and keeps its queue) can still go out and be received after the failure, each one advancing the receiver's timer. A grant that is already in the hardware is not recalled (the tracker cancels queued grants only when a deny is queued, and the lift poll does nothing on a failed clock).
- The 200 ms is the receiver's setting (`OAMR_LIFT_PERMIT_STALE_MS`, CTL-017 0x1402:05); this firmware only records it. Nothing here measures it.
- **Unconfirmed, a bench item before powered motion** (first power-up checklist, item 60): on the real receiver, with grants queued in the controller of the base and the H723 clock made to fail, verify (a) that the permit expires at the receiver, (b) that its outputs are inhibited, (c) that nothing is replayed when the queued grants go out or when the link comes back, and (d) the real worst-case time from the last valid grant received.

## 9. What this does not prove

- That CTL-017's real firmware, or the real lift, behaves as the model does: the model is built from the contract documents, not from a measurement and not from CTL-017's code.
- Any timing on the real bus: Renode has no CAN bit timing, arbitration or error counters; the real period, jitter and the withdrawal latency are first power-up items.
- Anything about the real drive's feedback (the ZLAC model is an assumption of a drive), the real arms' ArmStatus (the schema is a placeholder), or the real Y32.
- That the thresholds are right: 1 rpm, 500 ms, 200 ms and the others are decisions or TODO(Evans) settings, not validated values.
- Safety integrity: no performance level, no failure analysis. The hardwired chain removes the lift motor power independently of this.

## 10. For Evans and Alex

Approvals and merge order: #99 needs the approval of **Evans and of Alex** before it is merged or anything is powered with it; the order is #95, #96, #97, then #99.

Decided on 18 Dec and done: the interlock zeroes targets with no supervisor stop and the lift permit is **not** wired to bit 0 of the supervisor's permit-denied mask (section 6); the 16-bit boot identity stays and a 32-bit frame is an open item on both sides; the permit takes the one shared base_stopped (section 7.1) and the one-line accessor `board_base_stopped_below()` in `board_base_status.c` is accepted (if the Phase 2 owner takes it over, the same implementation is carried forward, there is no second one);
/base/aux_status carries the producer's report with the mapping of section 7.2; the byte order is little endian (section 4); the independent audit's findings H3 (a withdrawal is delivered as a deny), H6 for CAN3 and H8 (the ArmStatus snapshot) are fixed (`docs/bringup/h723-phase3-audit-fixes-evidence.md`).

Open, for Evans and Alex:

1. **Which base faults and inhibits block the lift permit** (section 11): the set (eight causes) is listed there with file and line, with what is not in it. FW-6, the supervisor's fault latch and the current drive fault evidence were added on the audit's request (19 Dec, round 3); the **host heartbeat** is the eighth, an explicit decision of Evans (19 Dec, round 5) that Alex has not yet seen. Evans will confirm the set with Alex before #99 is powered; the seven and the eighth are to be approved separately.
2. **Re-grant.** Decided by Evans on 19 Dec: OK, conditional on a receiver-observed withdrawal (section 2): the flag is granted again as soon as the evidence is complete and the deny is known to be transmitted; the motion needs a new permit generation and a new command (#29, P11). The contract's line 9 ("never restored automatically") should be amended to say so. A latch that needs an operator action remains a different rule, not implemented.
3. **Reason mapping.** BASE_STOP_NOT_QUALIFIED is sent as BASE_MOVING (2); BOOT and NOT_CONFIGURED as UNKNOWN (1); the first second masks the reason of a denial (section 3).
4. **ArmStatus** schema, freshness limit, and the combined pose field (section 5).
5. **Link alive** includes the operational state and the TPDO1 status (section 4); the contract does not define it.
6. **Separate base quick stop for arms leaving STOWED** while the base moves: for Evans and Alex later (section 6). Nothing sets bit 0 of the deny mask.
7. **Boot identity**: 16 bits repeat by chance at power-up (one in 65536) and after 65536 warm resets, and then CTL-017 does not see a restart; the 32-bit boot_id in an 8-byte frame is the way to close it (contract 4.2) and needs both sides.
8. **Contract documents.** Byte order, the P6 rule and the RPDO1 values are in openamr-upperbody-fw #29 (draft); on the newest lift branch lift-motion.md and the OD agree on RPDO1 (2 = CLEAR_FAULT, 3 = START_HOMING). The base sends no command; the model implements STOP and MOVE_TO_STOP only.
9. **The lift controller board** may change: nothing on this side changes (FDCAN3, 0x410, the same frames) and nothing here names a controller part; a host test (`tests/spec/test_ctl017_neutral.py`) fails if a lift-controller part number or board name appears in the model, the lift link code, the Robot test or this document.
10. **Hardware results** are recorded separately from CI: none exist for this branch (no power-up, no bus measurement, no lift).

## 11. Which base faults and inhibits block the lift permit today

**The set below is the one the firmware implements now: eight causes. Seven were agreed in the audit of 19 Dec (round 3) and are in #99 since 3c5ed9b; the eighth, the host heartbeat, is an explicit owner decision of Evans (19 Dec, round 5) that Alex has not yet seen: a signature on the seven does not approve the eighth. Evans will confirm the set with Alex before #99 is powered.** The permit is denied with the reason BASE_FAULT (9) whenever `base_health_ok` is false or `blocking_fault` is true; the link, the stop evidence and the arm evidence have their own reasons (section 3).
The proposal of openamrobot-interfaces #38 (head 04981e8, CONTRACT.md lines 98 to 101) says that **"relevant" base faults and inhibits deny** the permit, without listing them; this section lists what the firmware does so that the two owners can agree which are relevant.

**Blocking** (all read in the same main-loop pass: the causes are combined in `firmware/lift_link/src/lift_blocking.c:7`, handed in at `App/Src/board_lift.c:218`, `App/Src/board_lift.c:219`, `App/Src/board_lift.c:220`, `App/Src/board_lift.c:221`, `App/Src/board_lift.c:222`, `App/Src/board_lift.c:223`, `App/Src/board_lift.c:224`, `App/Src/board_lift.c:225`, combined at `App/Src/board_lift.c:226`, passed as in.blocking_fault at `App/Src/board_lift.c:237` and, with the loop's own health, to the permit core at `firmware/lift_link/src/lift_permit.c:152`, which denies at `firmware/safety/src/base_permit.c:197`; the cause bits are in the record word blocking_mask, OAMR_LIFT_BLOCK_*):

| Bit | Cause | Where it is read |
|---|---|---|
| 0x01 DRIVE_RECORD | a drive-path fault: board_drive_record.fault != 0 (the ZLAC backend: refused configuration, FDCAN1 not started, SDO abort or timeout, read-back mismatch or failed verification, NMT not confirmed, TX failure, drive heartbeat lost, bus-off, blocked frame, drive restarted, heartbeat fallback, identity, size mismatch: BOARD_DRIVE_FAULT_* 1 to 16 of board_drive.h) | `App/Src/board_lift.c:218`; the record is set at `App/Src/board_drive.c:257` |
| 0x02 Y32 | the Y32 contacts not confirmed closed (open **or unknown**) | `App/Src/board_lift.c:219` |
| 0x04 LIFT_BUS_OFF | FDCAN3 bus-off | `App/Src/board_lift.c:220` |
| 0x08 FW6 | **FW-6**: the battery inhibit (low battery, BMS stale or disagreeing) **and FW-6 without a state yet** (board_bms_motion_inhibit() is true while FW-6 is not ready or has no state) | `App/Src/board_lift.c:221`; `App/Src/board_bms.c:258` |
| 0x10 SUPERVISOR | the **motion supervisor's fault latch or a fault reset still pending** (sup.fault_latched or sup.fr_pending): set when the drive faults, also while the drive is disabled (`firmware/motion_safety/src/motion_supervisor.c:291`, `firmware/motion_safety/src/motion_supervisor.c:583`); it is cleared **only by a fault reset request of the host** (`firmware/motion_safety/src/motion_supervisor.c:538`), not by the fault going away. The permit therefore stays withdrawn after the drive has recovered by itself, until the host asks for the reset (the same word as BOARD_MOTION_REC_FAULT_LATCHED) | read through board_motion_lift_view(): `App/Src/board_motion.c:548`, `App/Src/board_motion.c:442` |
| 0x20 DRIVE_FAULT | the **current drive fault evidence**: (st.inhibit & OAMR_DRIVE_INHIBIT_FAULT) != 0, or st.drive_fault_code != 0. On this backend the fault inhibit covers an EMCY of the drive (st.emcy_active), an **invalid or stale statusword** and the **statusword fault bit** (including fault reaction active) (`firmware/drive/zltech_canopen/src/zlac_backend.c:1081`). The status message's drive_fault (`App/Src/board_motion.c:506`) is **not** used: it leaves out the statusword. No other inhibit bit is evidence of a fault (heartbeat, command, feedback, read-back, bus, configuration are not read here) | `firmware/lift_link/src/lift_blocking.c:25`, set from the backend state at `App/Src/board_motion.c:549` |
| 0x40 MOTION_VIEW | **fail closed**: the backend state could not be read in the last pass of the motion path, that pass has not run, or it is older than one permit period | `App/Src/board_motion.c:547`, `App/Src/board_motion.c:442` |
| 0x80 HOST | **the host heartbeat** (the eighth cause; Evans, 19 Dec: lifting needs a live host): the host heartbeat observer of the motion path says, in this pass, that the host is not alive: **never seen** (also at boot: no host, no permit), or **older than its timeout** (500 ms by default, OAMR_HOST_HB_TIMEOUT_MS), a CHANGED host_hb_seq counting as a heartbeat. It is **not** the operator or UI heartbeat and **not** the freshness of /cmd_vel. The permit comes back, from fresh complete evidence, when the host is seen again (the permit has no hold of its own). An invalid view blocks by itself (MOTION_VIEW) | `App/Src/board_motion.c:486` (the same predicate as BOARD_MOTION_REC_HOST_ALIVE: `firmware/motion_safety/src/host_if.c:68`), published at `App/Src/board_motion.c:550` |
| (health) | the loop's own health: the inputs poll and the sense sample not fresh (inputs_ok && sense_ok); on a failed clock the lift poll is not called at all and CTL-017 expires the last permit (section 8b) | `App/Src/board_loop.c:92`, `App/Src/board_loop.c:99`, passed at `App/Src/board_loop.c:119` and read at `App/Src/board_lift.c:236` |

**Denied by other conditions of the permit** (not "base fault"): the CTL-017 link not alive (oamr_lift_link_alive(), `firmware/lift_link/src/lift_link.c:235`, read at `App/Src/board_lift.c:238`); the base not stopped by the shared rule, or its feedback not valid (`App/Src/board_lift.c:234`); the wheel feedback read at `App/Src/board_lift.c:206`; missing, stale, wrong-session, moving, unhealthy or non-STOWED arm evidence (`App/Src/board_lift.c:207`).

**Not in the set, on purpose** (not to be added without the owners):

| Candidate | What it does today |
|---|---|
| "base enabled", stale wheel commands, the lift's own deny bit | not read: a stopped, disabled base is the normal state for a lift, and a stale wheel command does not move the base; bit 0 of the supervisor's deny mask (`App/Src/board_motion.c:496`) is reserved for the lift permit and **not set** (section 6) |
| the freshness of /cmd_vel and the operator (UI) heartbeat | `App/Src/board_motion.c:493`: quick stops of the supervisor; no effect on the permit. The host heartbeat above is the 500 ms observer of host_hb_seq, a different thing |
| the supervisor's state (not enabled, stopping, disabling) and its last stop cause (oamr_stop_cause_t, `firmware/motion_safety/include/oamr/motion_supervisor.h:96`) | not read by the permit (the fault **latch** is, above) |
| the drive's heartbeat, the read-back state, the bus inhibit and the configuration inhibit **as the supervisor sees them** | `App/Src/board_motion.c:500`, `App/Src/board_motion.c:498`, `App/Src/board_motion.c:508`, `App/Src/board_motion.c:509`; the backend's own faults of the same kind are in the set through board_drive_record.fault, the supervisor's copies are not. Whether further ZLAC supervision is required for lifting is a separate decision of the owners |
| the **node EMCY of the lift bus** (CTL-017's own EMCY on 0x090) | **counted, not examined**: oamr_lift_link_on_frame() counts it and keeps its code (`firmware/lift_link/src/lift_link.c:212`), and oamr_lift_link_alive() (`firmware/lift_link/src/lift_link.c:235`) does not look at it. It is **not** an EMCY of the ZLAC drive, which is in the set through DRIVE_FAULT: the two are different frames on different buses with different counters (the lift record's emcy_frames counts only the node's) |
| the status fields without an input today (E-stop observed, reset required, charger fault) | UNKNOWN in /base/status; nothing to read |

How to read it: a **stopped** base is the condition for the permit, and the set withdraws it for every fault of the base that makes the drive untrustworthy while it is stopped (the battery, a drive fault that is current or latched, a state that cannot be read) and for the loss of the host. The inner time guard of the lift poll is at `App/Src/board_lift.c:192`.
