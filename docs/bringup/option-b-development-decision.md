# Option B development decision — portable Teensy firmware and physical bring-up

**Owner:** Evans Klenam Kwashie-Seyram, electrical owner
**Date:** 11 December 2026
**Baseline:** `27ca0e64e2ab8e24f818227174a633d7da52cd43`
**Working branch:** `fw6/option-b-bench`

## Objective

Deliver the shared portable drive logic on the **existing Teensy robot**, with a real
PWM/direction output adapter, and iterate through supervised physical bring-up until the
robot drives correctly. The already deployed Teensy firmware (linorobot2 overlay, Gate A) is a separate
configuration for its original interface; it is **INCOMPATIBLE with the direct FWD/REV harness** and is not a rollback image for it.

Host tests, builds and signal checks are preparation, not the deliverable. The intended
sequence is:

1. verify the shared logic and Teensy adapter without commanding motion;
2. with the wheels supported off the ground, verify startup-disabled outputs, encoder
   direction/scale and a deliberate low-duty output on each wheel;
3. test low-speed forward, reverse, turn, zero command, command timeout and host disconnect;
4. proceed to loaded bench and then on-robot driving only after the preceding stage has a
   signed result and the people present agree to continue;
5. record physical problems, correct the firmware or wiring and repeat.

The first implementation must not infer success from a build, CAN-SIL, Renode or host test.

## Configuration and enable policy

- Portable logic uses C interfaces (`extern "C"` when included from C++); Arduino, Teensy,
  micro-ROS and STM32 APIs stay in board or transport adapters.
- Teensy board configuration uses the deployed robot interface, not Option A geometry or
  an invented H723 pin map: **0.46 m track**, **0.20 m wheel diameter**, and AS5040
  **1,024 counts per wheel revolution**.
- Both battery packs remain the existing series lead-acid arrangement, measured just over
  27 V. No DC-DC converter or extra traction supply is added. The ZBLD 28.8 V limit is a
  record note only.
- The real output adapter is present in the Teensy build. **Outputs are disabled at boot**
  and require a deliberate enable after valid encoder observations and a live host session.
- A fresh non-zero command alone never performs the initial enable or clears a disable
  latch. After re-enable, a new command is required.
- Command watchdog: **200 ms** (CMD-VEL-TIMEOUT, 20 Dec 2026; 500 ms before fix3.2). A known disconnect immediately clears the command and
  disables outputs. More than **2 s** without host activity latches disabled and requires
  deliberate re-enable.
- Stage 1 bench motion limits, approved by Evans on 14 December 2026: **0.30 m/s** linear,
  **0.6 rad/s** angular and **0.45 m/s** wheel rim speed; acceleration/deceleration
  **0.3/0.5 m/s²** linear and **1.0/1.5 rad/s²** angular. Reason: ≤ 0.3 m/s Stage 1 rule;
  the lab robot has no brakes and coasts; gentler deceleration limits regen spikes on the
  lead-acid bus. The 0.5 m/s compile-time ceiling, the command watchdog and the `/cmd_vel`
  reject thresholds (|linear.x| > 2.0 m/s, |angular.z| > 10 rad/s, non-zero holonomic
  fields) are unchanged.
- Direction changes pass through neutral/zero duty; FWD and REV are never asserted together.
- Zero duty means the ZBLD coasts; it is not a physical brake or a certified stop function.

## Powered-session and approval boundary

This document establishes the development path; it is not by itself a powered-session
record or physical acceptance. Before each powered stage, record the exact source and
artifact hashes, wiring/polarity verification, test setup, operator, independent observer,
stop method, speed/duty limits and the electrical owner's written session approval. Safety-
path implementation still requires two human approvals including the platform lead.

For an on-robot run with arms present, both arms must have a fresh, valid accepted state of
**STOWED only (Alex, 12 Dec, OD-6); CARRY is future work** before base movement. Missing, stale, invalid, UNKNOWN or OTHER blocks
motion. There is no automatic resume after STOP. ArmStatus remains Proposed until its
producer, consumer and software-lead acceptance exist; a test substitute must not be called
an accepted deployed ArmStatus chain. An arm-free base-only rig must be identified as such
in the session record rather than pretending the arm check passed.

CARRY is future work (OD-6); its limits and footprint remain unapproved and unused. The first powered tests do not approve them.

## RC.2 evidence levels

- **L1:** exact-source host tests.
- **L2:** exact-artifact SIL or Renode results.
- **L3:** signed outputs-connected, no-load bench record.
- **L4:** signed powered bench with load under the electrical owner's written session
  approval.
- **L5:** on-robot evidence.

Keep failed and blocked attempts alongside passing reruns. Do not promote a lower evidence
level to a higher one.

## Physical-output boundary

The H723 adapter remains separate and is not released by the Teensy work. Its actual pins,
timer allocation, conditioning and authorised permit provider are still unavailable. The
Teensy pin map comes from the deployed configuration and must be checked against the robot
before applying motor power.
