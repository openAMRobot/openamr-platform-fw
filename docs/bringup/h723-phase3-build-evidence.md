# H723 base controller, Phase 3 (lane H): the lift permit and the base motion interlock, build, Renode and CI evidence

**Lane H. Needs two human approvals, one of them Evans. Nothing is powered with this.** Draft PR #99, stacked on #97, #96 and #95. Integration step 2 (the shared base_stopped, the permit in /base/aux_status) is in [h723-phase3-integration-step2-evidence](h723-phase3-integration-step2-evidence.md); where this document speaks of the permit's own stop settings, it is superseded by it. The design is in
[h723-lift-permit](../safety/h723-lift-permit.md); the model the firmware ran against is in [renode-h723](../guides/renode-h723.md). Nothing here is hardware evidence.

## Tools

| Tool | Version |
|---|---|
| arm-none-eabi-gcc | Arm GNU Toolchain 13.2.rel1 (Build arm-13.7), 13.2.1 20231009 (the tarball of the Renode workflow; the STM32 build job uses the Ubuntu package of the same release) |
| host gcc | 13.3.0 (the compiler of the CI runners), AddressSanitizer and UndefinedBehaviorSanitizer on, warnings as errors |
| CMake / Ninja | as the earlier steps |
| Renode | 1.17.1 portable (the CI action builds the revision e91f8232), Robot Framework 6.1.1 |
| Python | 3.13 locally with PyYAML 6.0.3 and pytest 9.0.3 (the CI job installs the Ubuntu packages) |

## Commits of the branch (remote SHAs)

The branch was created from the head of feat/h723-phase2 of that moment, **26e54e9**. Merge commits only; no rebase, no force.

| Commit | Content | CI |
|---|---|---|
| `6f144e0` | portable permit producer, interlock and link logic, the #84 vectors, host tests (on 26e54e9) | host jobs, STM32 build and quality green; the Renode job red: the failure of its base 26e54e9, see below |
| `e5a116b` | merge of feat/h723-phase2 at 82d5766 | the Renode job red in one image (Release-Rulings-Open): the failure of its base 82d5766, see below |
| `a9b74e6` | merge of feat/h723-phase2 at d4eff2b (the fix of the torn read) | Renode green; the STM32 build run was cancelled by the next push |
| `2c815bc` | the FDCAN3 port, the board glue, the interlock hook, the CTL-017 model, the Robot suite, docs | host jobs, STM32 build, quality green; the Renode job red: the grep of a CMake message that CMake wraps, see below |
| `041d533` | the workflow step fixed (white space collapsed) | superseded before it finished by the next push |
| `7641071` | merge of feat/h723-phase2 at 4001cc2 (the part B documents); the rows of the first power-up checklist renumbered | **all jobs green**, below |
| `5fca70b` | the first version of this document | docs only |
| `9b510cb` | merge of feat/h723-phase2 at 0787cce (step 2.4 so far) | Renode boot job green; the others green |
| `2ab9ffc` | merge of feat/h723-phase2 at 137cb96 (the micro-ROS client); the conflicts in the CMake lists, the loop, the Renode tools were kept both ways, the two checklists renumbered | the Renode micro-ROS job red: the same job was red on 137cb96 itself (phase 2 CI work in progress) |
| `7f0d8f8` | the permit frame carries the I8 boot_id of /base/status (replaces the provisional device identity) | red: the init order of `board_loop.c` was lost in the merge (the frame's boot identity was 0), see below |
| `de25945` | merge of feat/h723-phase2 at 6a65ada (micro-ROS CI fixes) | |
| `791adc9` | the Robot test of the watchdog reset: a lost line break | **all jobs green**, below |
| this commit | merge of feat/h723-phase2 at 10177a0, and this document | see the PR |

Red jobs of earlier commits and what they were (all the first run that saw the cause):

- **26e54e9 (the base) and 6f144e0:** the Renode job failed in three of its six images on "Wrong Value Of A Read-Back Object Keeps The Drive Disabled" (`board_drive_record.first_bad` 1601h:00 instead of the object read). Not caused by Phase 3: the same job failed on 26e54e9 itself. The part B author found the cause (a torn read: update_record() stored a first value and replaced it a few statements later, and Renode can stop the CPU inside the function) and fixed it in d4eff2b; 82d5766 was an earlier attempt that left one image (Release-Rulings-Open) failing, which is what e5a116b merged. Merging d4eff2b (a9b74e6) made the job green.
- **2c815bc:** the step "The bench profile is refused in a deploy build" compared a line of CMake's message that CMake wraps over two lines, so the grep failed although CMake refused the configuration as it should; the bench image and its Robot run were skipped after it. Fixed in 041d533 (the text is compared with the white space collapsed). The only Phase 3 defect that reached CI.
- **2ab9ffc, 7f0d8f8 and 2fc56da:** the boot identity moved to the boot_id of step 2.4 (`board_base_boot_id()`), which needs `board_base_status_init()` to have run. In the merge the call order of `board_loop_init()` was the one of the merge, and my edit that put `board_lift_init()` after it was not part of the commit, so the permit frame carried identity 0 and two Robot tests failed (the frame's identity differs from /base/status; the identity does not change with the reset). Fixed in 9e80732 (merged in 2fc56da). A second defect of mine in the same Robot test (an edit that joined two keyword calls on one line, so a variable was not set) was found by running the lift suite locally on the 2fc56da image and fixed in 791adc9. Both were mine; the firmware defect was in the branch for three pushes.
- **The Renode micro-ROS job** (step 2.4 of phase 2, not part of Phase 3) was red on 2ab9ffc, 7f0d8f8 and 2fc56da, and also on the phase 2 heads 137cb96, c481b19 and 6a65ada: the agent, probe and environment of that job were being fixed by the phase 2 owner (c481b19, 0e67c05, 531ab86, 6a65ada, 4360238). It is green on 791adc9, with no change of mine to it.
- **7641071, STM32 build, Release:** the step "Install Arm GNU toolchain" (apt) hit its 15 minute limit and was cancelled; the job was re-run (attempt 2) and passed. Infrastructure, not code.

## Local results (before each push)

**Host tests**, gcc 13.3.0 with ASan and UBSan, all seven projects of `tests/host` (base_io 15 of 15, common 1, drive 15, motion 2, **safety 13**, transport 2) and `tests/spec` (55 tests): all pass, no warning.
The safety project: `test_base_permit` 13 tests, 104 checks; `test_motion_interlock` 7 tests, 29 checks; `test_lift_link` 17 tests, 264 checks; `test_lift_permit` 18 tests, 86 checks; `test_lift_config` 4 tests, 14 checks; and 8 ctest cases that compile the settings header with different definitions (the bench profile alone and the deploy profile alone compile; both together, a value other than 0 or 1, a permit period of 5 or 101, a stale time under two periods are refused with the expected message); the vector driver builds with the same flags.
`tools/renode` unit tests 15 (two new), `tools/ci` unit tests 67, `check_fdcan_config.py`, the DMA placement and the memory policy checks on Debug and Release: pass; no compiler warning in project code on any image.

**The permit vectors of #84** (`tests/spec/vectors/permit_*.yaml`, byte for byte as on #84, branch night-shift/fw3-safety-base-2026-12-03; `tools/spec/model.py` unchanged): ten files, seven of kind permit_base (29 cases, each replayed through the C code by `permit_vector_driver`) and three of kind permit_ctl017 (checked against the model only; the C# model follows the same rules). Results of `tests/spec/test_permit_vectors.py` (55 tests): each of the ten files agrees with the model (10), the mutation of one expectation is detected in each (10), the parameters are named and marked, the unconfigured producer never permits, every vector asks for STOWED only, every reason of the table is exercised, **29 of 29 cases agree with the C code under ASan and UBSan**, and the driver refuses any pose set but STOWED (exit status 3). No vector was changed or weakened. The one change to the driver and to the permit core against #84 is the one decided: STOWED only (OD-6, the mask of CONFLICT C8 is gone), plus a per-wheel stop criterion (E-01 rev 5) that the vectors do not use.

**Images**, arm-none-eabi-gcc 13.2.1, the six images of the CI plus the bench image and Debug (text, data, bss; the SHA-256 is of the ELF; **the SHA-256 of each Release image is the one that the Renode job of 791adc9 reports in its "Robot ran ELF" lines**, so Renode ran the files built locally):

| Image (CMake) | text | data | bss | SHA-256 |
|---|---|---|---|---|
| Release, test values and rulings approved | 66160 | 96 | 52896 | 9615912ba63bae6eb1635717fde77f7d03dc49d30c598f5355da96677a1ab3e5 |
| Release-X3, same settings | 66160 | 96 | 52896 | a55173f5d222587e3bd4c0f0114c840e9fc0dd66fbf0c42875cf69db1496826b |
| Release-Robot, same settings | 66160 | 96 | 52896 | 0d6e094573d0c24a992ca64d0f3286787f8bcf7a63d14b2fe684fcaf3cb09737 |
| Release-Robot-921600, same settings, 200 ms, 300 and 295 | 66240 | 96 | 52896 | 78ebabe940e6d0dbe654ce3982f50a7637971f80ceb73582e182dd8e3343d3b5 |
| Release-Defaults (no test values, rulings open) | 66112 | 96 | 52896 | a5b4145ec6093eb1b29c9914b67aaf599aee9e002ce0cf1860045cde17b25d43 |
| Release-Rulings-Open (test values, rulings open) | 66160 | 96 | 52896 | 4a872e2e44a36f02815f07b406f0e28026c8f3711301f037e7ca3092a00b9175 |
| **Bench-NoArms** (bench profile, test values, rulings approved) | 66168 | 96 | 52896 | 832cdad7d4a6d93b4f726890a5191a3b9ccb58debe0a1c537993dcc304f8d529 |
| Debug (default settings) | 121232 | 96 | 52904 | 4787b2fac31790ccccaadd4ae09bbcd4ec6c88143095e57a2947f595ec115e9d |

The bss is 52896 because the phase 2 head carries the buffers of the micro-ROS client (step 2.4). The images were built at the merge of 10177a0; their SHA-256 equal those that the Renode job of 791adc9 ran (Debug: built locally, the CI job builds it without running it in Renode).

The same Release image built from the phase 2 head 10177a0 (without Phase 3): text 61160, data 96, bss 51520; Phase 3 adds 5000 bytes of code and 1376 bytes of RAM (the queue, the link, the permit and the record).

**Robot suites.**
`oamr_boot.robot` (the existing suite, 53 tests as run; two of its checks changed for FDCAN3, see below): the first local run on the Release image had one failure, the frame count of FDCAN3 (the monitor 32, the firmware's counter 35: frames still in the transmit FIFO when the emulation stopped), which the check now allows for (the 4 FIFO elements, and no refused frame); all 53 pass on each of the six images in CI.
`oamr_lift_permit.robot` (13 tests, new): on the deploy image 12 pass and 1 is skipped (the bench test); on the bench image 1 passes and 12 are skipped (the ones that need ArmStatus to grant). Locally and in CI.

| Test | Result (deploy / bench image) | What it checks |
|---|---|---|
| Boot Denies The Permit With UNKNOWN And Sends A Frame Every 50 Ms | pass / skipped | flag 0 and reason UNKNOWN, boot identity of the record in every frame, sequence +1 per frame, every interval within 40 to 60 ms and the mean within 49 to 51 ms, every frame on the bus, the record's settings equal the header's |
| The Permit Is Denied Whenever One Condition Is Missing (4 rows) | pass / skipped | no ArmStatus (ARM_STATUS_MISSING), no node (CTL017_LINK_LOST), no wheel feedback (BASE_FEEDBACK_INVALID), Y32 open (BASE_FAULT): never granted |
| Grant Needs The Hold Time And Fresh STOWED Idle Arms | pass / skipped | base_stopped is 1 while the permit is 0 for want of arms; the first ArmStatus message grants within 120 ms; flag 1, reason NONE on the bus; the node holds it |
| Each Loss Withdraws The Permit At Once With Its Reason (17 rows) | pass / skipped | stale arms, CARRY and OTHER and UNKNOWN pose of either arm, the combined pose, arm motion, arm fault, report invalid, wrong session, no session, node silent, node not answering, node restart, node leaving operational, Y32 open, drive heartbeat lost: each gives flag 0 within its time with its code, one withdrawal frame at once, and the node drops the permit |
| The Permit Comes Back With The Evidence And Replays Nothing | pass / skipped | the flag returns with the evidence as a new grant of the node; no lift command, no RPDO1 or RPDO2 or SDO on the bus, the node saw no command |
| Wheel Motion Withdraws The Permit And The Hold Starts Again | pass / skipped | host command 0.2 m/s: BASE_MOVING; after the stop, not granted at 0.3 s, granted at 0.8 s |
| The Model Of CTL-017 Sees Stale When The Frames Stop | pass / skipped | valid until the age of 200 ms, stale at 200 to 202 ms, one timeout counted; the firmware's flag stays 1; a new generation after the frames return |
| A Frame Of Another Boot Identity Is Not A Grant | pass / skipped | withdrawn at once, two boot changes, valid again after the baseline and one forward frame |
| After A Watchdog Reset The Permit Is Denied Until Fresh Evidence | pass / skipped | record empty, UNKNOWN, sequence restarts, never 1 in the first 0.5 s, granted again from fresh evidence; the boot identity of the frame is another one (the counter of step 2.4) and the node sees the change |
| Without ArmStatus After A Reset The Permit Stays Denied | pass / skipped | ARM_STATUS_MISSING with every other condition in order, zero messages; granted at the first message |
| The Motion Interlock Rejects Wheel Commands Without Fresh STOWED Idle Arms | pass / skipped | no velocity target without ArmStatus; targets with it; each of stale, CARRY pose, motion, fault, combined pose stops them and the same condition restored lets them flow; the decision is in the record |
| The Deploy Image Reports The Deploy Profile And The Bench Profile Is Off | pass / skipped | deploy_profile 1, bench_no_arms 0, as the header of the image |
| The Bench Profile Skips The Interlock Only And Is Reported | skipped / pass | reported from the first pass; interlock ALLOW_BENCH_NO_ARMS; targets reach the drive without ArmStatus and the skips are counted; the permit stays denied with ARM_STATUS_MISSING, base_stopped 1; with fresh arms it is granted |

CI steps outside Robot: `The bench profile is refused in a deploy build` (`cmake --preset Release -DOAMR_BENCH_NO_ARMS=ON` must fail with the refusal message): passes; the same refusal by the compiler is the host ctest `config_bench_profile_in_deploy_is_refused`.

## Negative controls (local, not part of CI)

| Control | Result |
|---|---|
| a Release image built from 7641071 with the interlock removed from the permit hook of `board_motion.c` | "The Motion Interlock Rejects Wheel Commands Without Fresh STOWED Idle Arms" fails ("a velocity target reached the drive without ArmStatus: 50 != 0"); the rest of the suite is unaffected |
| `cmake --preset Release -DOAMR_BENCH_NO_ARMS=ON` | CMake refuses it (exit 1, the message names the Bench-NoArms preset) |
| `cmake --preset Release -DOAMR_LIFT_PERMIT_PERIOD_MS=5` | the build stops with `#error "OAMR_LIFT_PERMIT_PERIOD_MS is outside 10 to 100"` |
| a mutated vector (one expected permit flipped) | detected for every one of the ten files (`test_permit_mutation_is_detected`) |
| the permit core with a pose set other than STOWED asked for by a vector | the driver exits with status 3 (`test_driver_refuses_a_pose_set_other_than_stowed`) |

## Changes to files of the earlier steps

Core of #95 (files that exist at 64b5848): **none changed**. The phase 3 code is new files (`firmware/safety`, `firmware/lift_link`). Files of the phase 2 branch touched, each by a minimal hook or an additive edit:

| File | Change | Reason |
|---|---|---|
| `boards/stm32/OpenAMRobot/App/Src/board_motion.c` | the permit hook asks the interlock too (one expression, one include) | the interlock must gate the wheel commands of the drive path |
| `App/Src/board_can.c` | three lines: the FDCAN3 event goes to `board_can3_rx_fifo0()` | the HAL has one RX FIFO 0 callback for both buses |
| `App/Src/board_drive.c`, `App/Inc/board_drive.h` | one read-only accessor of the wheel feedback | the permit needs the wheel feedback the backend holds |
| `App/Src/board_loop.c` | init, one poll per pass, the reset of the evidence on a clock discontinuity | the permit runs once per pass |
| `CMakeLists.txt`, `CMakePresets.json` | sources, includes, the settings, the profiles, the Bench-NoArms preset, OAMR_DEPLOY_PROFILE in the Release preset | |
| `tests/renode/robot/oamr_boot.robot` | the feeder started in `Create Board`; the two checks that FDCAN3 is silent now say that it carries only the lift link's frames (and no lift command); a tolerance of the 4 transmit FIFO elements in the frame count | the interlock needs fresh arms for the base to move; FDCAN3 is started |
| `tests/renode/models/OamrCanBusMonitor.cs`, `stm32h723.resc`, `tools/renode/gen_board_vars.py`, `oamr_board_dump.c`, `test_gen_board_vars.py` | the per-identifier count, the node and the feeder declared and attached, the lift numbers | |
| `.github/workflows/firmware-renode-h723.yml` | OAMR_DEPLOY_PROFILE in the build definitions; the lift suite on the Release image and on a Bench-NoArms image; the bench refusal step | |
| docs | the Renode guide, the CubeMX checklist (section 10), the first power-up checklist (rows 48 to 50) | |

## CI (PR #99, head 791adc9: the last commit with a change of firmware or test; the head of this document adds a merge of phase 2 documents and CI changes)

| Job | Result |
|---|---|
| STM32H723 Release | [success](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50167682116/job/154707169240) |
| STM32H723 Debug | [success](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50167682116/job/154707169878) |
| Host module tests | [success](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50167682269/job/154707169572) |
| host-tests | [success](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50167682118/job/154707168666) |
| Renode boot tests (6 images, then the lift suite on Release and on Bench-NoArms) | [success](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50167682443/job/154707169736): oamr_boot on each of six images, oamr_lift_permit 13 on each of two |
| Renode micro-ROS tests (real agent, ROS 2 Jazzy) | [success](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50167682443/job/154707380287) |
| microros-lib / libmicroros | [success](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50167682443/job/154707170194) |
| repository-quality | [success](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50167682656/job/154707170583) (the job quality/test is skipped, as in every run) |
| DCO | [success](https://github.com/openAMRobot/openamr-platform-fw/runs/154707142803) |

## What is not proven

The model of CTL-017 is made from the contract documents, not from CTL-017's code or a measurement. Renode has no CAN bit timing, arbitration or error counters, so the real period, the withdrawal latency on the bus and the bus load are first power-up items (rows 48 to 50 of the checklist). The wheel feedback is a model of the drive; the ArmStatus schema is a placeholder; the thresholds are decisions or TODO(Evans) settings, not validated values. The boot identity of the permit frame is the low 16 bits of the boot_id of step 2.4, which repeats by chance (design document, section 7). No safety integrity claim is made: the hardwired stop chain does not depend on any of this.
