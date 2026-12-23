# H723 base controller, Phase 3 (lane H), integration step 2: the shared base_stopped and the permit in /base/aux_status, evidence

**Lane H. Needs two human approvals, one of them Evans. Nothing is powered with this.** Draft PR #99. This document is the evidence of integration step 2 on top of
[h723-phase3-build-evidence](h723-phase3-build-evidence.md) (the first integration, up to 791adc9). The design is in [h723-lift-permit](../safety/h723-lift-permit.md). Nothing here is hardware evidence.

## What changed

| Layer | Change |
|---|---|
| merge | feat/h723-phase2 at 6e2cb96 (the BMS on FDCAN2, the stop table `oamr_stop_type()`, the fault latch with its own reset, FW-6 as a stop cause, the one shared base_stopped) by a merge commit; ten conflicts, all "keep both" (below) |
| permit core | `firmware/safety/base_permit` has no wheel input, limit, hold time or freshness: it takes a **stop evidence** (UNKNOWN, MOVING, NOT_QUALIFIED, STOPPED) once per pass. Its configuration is `configured` and `arm_stale_us` |
| lift permit | `firmware/lift_link/lift_permit`: the inputs carry `base_stop`; new `oamr_lift_stop_evidence()` (feedback valid, wheels below now, stopped) and `oamr_lift_permit_aux()` (the report for /base/aux_status) |
| settings | `OAMR_LIFT_STOP_HOLD_MS`, `OAMR_LIFT_STOP_WHEEL_MRPM`, `OAMR_LIFT_WHEEL_STALE_MS` removed, no alias; CMake and the settings header refuse a build that passes one (three host tests, the CMake check) |
| board | `board_lift.c`: the evidence from `board_base_stopped()`, `board_motion_obs()->feedback_valid` and `board_base_stopped_below()`; `board_lift_aux()`; the record loses three settings and gets the evidence and the aux report (216 bytes). `board_base_status.c`: one additive accessor and the hook that fills the three lift fields |
| status core | `oamr_base_obs_t` has three additive fields; `oamr_base_aux_fill()` copies them when the age bound is not 0, else keeps the placeholder (UNKNOWN, 1, 0) |
| tests | host: the permit core, the evidence mapping, the aux report, the aux fill, the settings refusals; the vector driver turns the vectors' wheel samples into the evidence with `tests/host/safety/wheel_stop_harness.h` (test code only); Robot: the lift suite follows the 24-byte host struct and FW-6, reads the aux words, one new test; `oamr_boot.robot` checks the aux words and has a micro-ROS test with the real agent; `tests/spec/test_ctl017_neutral.py` |
| docs | the lift design document (sections 6, 7.1, 7.2, 10), the first power-up checklist (row 49), this document |

The interlock is **not** wired to the supervisor's permit-denied quick stop (bit 0 of `board_motion_permit_deny_mask` is reserved and not set by this branch): the lift permit is 0 whenever the base moves, and the interlock only zeroes the targets (Evans, 18 Dec).
The phase 2 supervisor, the stop table and the fault latch are not changed.

**Conflicts of the merge** (all kept both ways): `board_can.c` (the receive callback: FDCAN2 for the BMS, FDCAN3 for the lift link), `CMakeLists.txt` (settings and sources), `tests/renode/stm32h723.resc` (the Daly BMS on CAN2 and CTL-017 on CAN3), `tools/renode/gen_board_vars.py` and `test_gen_board_vars.py`, the Renode workflow (the build definitions of the Robot-921600 image get `OAMR_DEPLOY_PROFILE=1`),
`oamr_boot.robot` (the "only FDCAN1, the BMS query and the lift link are active" tests), and three documents (the lift items are section 9 of the CubeMX checklist and rows 48 to 50 of the first power-up checklist).

**Core of #95 (files that exist at 64b5848):** none changed in this step either. Files of phase 2 touched by additive edits, each a minimal hook: `firmware/base_status/include/oamr/base_status.h` and `src/base_status.c` (three fields and the fill), `App/Inc/board_base_status.h` and `App/Src/board_base_status.c` (two record words, the accessor, the hook), nothing in the supervisor.

## Results before the push (this sandbox)

- **Host tests**, gcc 13.3 (the compiler of the CI runners), AddressSanitizer and UndefinedBehaviorSanitizer where the project sets them, warnings as errors: all projects of `tests/host` pass (base_io 15, base_status 1, bms 5, common 1, drive 15, motion 2, **safety 16**, transport 2) and `tests/spec` **58** (the 55 of before and three of the neutrality test).
  The safety binaries: `test_base_permit` 14 tests, 114 checks; `test_motion_interlock` 7, 29; `test_lift_link` 17, 264; `test_lift_permit` 19, 92; `test_lift_config` 4, 12; and the 11 configuration probes. `test_base_status` 12 tests, 127 checks.
- **The #84 vectors**: the ten files and `tools/spec/model.py` are byte for byte those of #84; the 29 cases of the seven permit_base files agree with the C producer (`test_c_base_permit_matches_vector`, 29 passed), through the harness.
- **Cross build**, arm-none-eabi-gcc 13.2.1 (Arm GNU Toolchain 13.2.rel1), no compiler warning in project code on any image; `check_dma_placement.py`, `check_stm32_memory.py` (Debug and Release-Defaults), `check_fdcan_config.py`, `tools/ci` unit tests (67), `tools/renode` unit tests (17) and `check_h723_map.py` pass.
- **Renode 1.17.1 (portable), on the Release image below:** `oamr_lift_permit.robot` 12 passed, 1 skipped (the bench test); on the Bench-NoArms image 1 passed, 12 skipped; `oamr_boot.robot` 60 passed, 7 skipped (the micro-ROS tests and the tests that need other images);
  `oamr_bms.robot` 11 passed. On the Release-Robot-921600 image built with the settings of the CI job, the boot and BMS suites together: 70 passed, 8 skipped. The micro-ROS tests, including the new one, need libmicroros and the ROS 2 side
  and are run by the CI job only: **they were not run in this sandbox.**
- **The BMS suite** (`oamr_bms.robot`, which came with the merge and which the CI job runs after the boot suite on four images) had one test that said "FDCAN3 sees no frame at all"; the first CI run of this step showed it (225 frames on FDCAN3, the lift link). It now checks that FDCAN3 carries only the lift link's frames. The first run's Renode job was cancelled by me after the first four images had failed on that one test, to get its log; a second run of the head was cancelled by me a few minutes after it had started, to add the corrections of this document to the push.

Images (`images.sh` output; the SHA-256 is of the ELF; data 96 in all):

| Image (CMake) | text | bss | SHA-256 |
|---|---|---|---|
| Release, test values and rulings approved | 70440 | 54600 | faad157341b4a44fd3a5e31a2988144d79586604640895265846add088d79e50 |
| Release-X3, same settings | 70440 | 54600 | 01c6915d36052a7c446bdd29b36061b3089ef4dc8b58922f545c30e084c15531 |
| Release-Robot, same settings | 70440 | 54600 | 5bbd30d41039ec6a098bd85cc2918db02df46305dbab1ea6238ebddc355b8bd8 |
| Release-Robot-921600, same settings, 200 ms, 300 and 295, and the BMS and FW-6 settings of the CI job (board 2, 500 ms, 4 periods, 23000 mV, 600 mV, Life counter rule on) | 70528 | 54600 | 80c8a777736e4f671f2d7a99c8be8d1e2f20970ad637ee4aa15a008dea034b04 |
| Release-Defaults (no test values, rulings open) | 70392 | 54600 | a89885eff39775e2ade5fbfa6add7437865ad46ebd335f3d3bc01561829c66cf |
| Release-Rulings-Open (test values, rulings open) | 70440 | 54600 | 4da893382d5b63857e614e6aafeadc5d88c48030bf59413286fc06f493e0a95d |
| **Bench-NoArms** (bench profile, test values, rulings approved) | 70440 | 54600 | 4389f95748f93060a25058cd1b580a644cf15c5d20a4b4890d99d5ef4eed3a9a |
| Debug (default settings; data 96) | 129656 | 54608 | 3c9cb2ab5eae02de58305f14670c2e117855644fb42ed7e984b469c5eea8e1f8 |

The Release image run in Renode here is the first of the table. The CI job prints the SHA-256 of every ELF it runs ("Robot ran ELF" lines); the report that goes with this step compares them with this table.
The same Release image built from the phase 2 head 6e2cb96 (without Phase 3): text 66072, bss 53376; Phase 3 adds 4368 bytes of code and 1224 bytes of RAM.

## What this proves, and what it does not

- The permit is granted and withdrawn from the shared base_stopped: the stop evidence shows MOVING while a wheel turns, NOT_QUALIFIED while the hold runs, STOPPED after it; the record's base_stopped and `board_base_record.stopped` are one value (Robot).
- /base/aux_status carries YES, NO with the frame's reason code, or UNKNOWN, and an age bound of 400 ms (Robot on the record words; the new micro-ROS test checks it with the real agent in CI only).
- **Not proven:** the micro-ROS test in this sandbox; the real BaseAuxStatus definition (the reason codes are those of the permit frame, the I8 Lift Permit design v0, not a table of the message); anything on the real lift, the real bus or the real drive. The 400 ms bound is a design choice (open item 7 of the design document).
