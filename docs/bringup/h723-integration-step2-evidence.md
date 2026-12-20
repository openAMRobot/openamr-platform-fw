# H723 base controller, integration step 2: the decisions and the audit fixes of 18 December, evidence

Branch `feat/h723-phase2` (#97), after `6e2cb96` (integration step 1, all 20 CI jobs green). The decisions of the owner of 18 Dec (answers A1 to A8, D19 to D25, E28, E33, C17) and the independent firmware audit of the same day
(cited as "independent firmware audit, 18 Dec, finding Hn"). One push per finding; this page is extended by each push. Actual hardware results are recorded separately from CI: **no hardware result exists yet** in this page.

## Push 1: the owner's decisions (code, tests, documents)

| Item | Change | Test |
|---|---|---|
| A1, stale BMS with A normal | confirmed, no code change: FW-6 quick-stops an enabled drive for any fault bit | host `test_bms_motion_chain` (3 tests: stale with A normal, stale with A low, low on both); Robot "A Stale BMS With A Normal Quick Stops The Moving Robot And Nothing Restarts" |
| A2 | feedback loss, bus failure, enable-step failure stay disable voltage | the stop table test (`test_the_stop_type_table_is_the_owners`) |
| A3, A4, A5, A7, A8 | documents and checklist only: item 45 record-first, the BaseFault proposal ([fw6-basefault-proposal](../hardware/stm32h723/fw6-basefault-proposal.md)), the flash procedure (release-robot-uros), the I8 and #51 wording, rows 28 and 29 | none (documents) |
| A6, EMCY | a fault reset is refused and consumed while an EMCY is active; a pending reset does not finish as a success while the fault persists; the EMCY is checked apart from a fault 0x0080 can clear (`emcy_active`, `OAMR_REJECT_EMCY_ACTIVE`) | host: six tests in `test_motion_supervisor` (active EMCY, cleared EMCY, a fault without an EMCY, a pending reset, a fault code, an enable) |
| C17, base_stopped | the first valid sample at time zero starts the hold (a flag, not the value 0); the tri-state `oamr_base_stopped_obs()` | host: `test_the_first_sample_at_time_zero_starts_the_hold`, `test_the_three_states_of_the_stopped_rule` |
| D19 to D25 | documents and checklist items 33 to 40 only (poll period 1000 ms kept, Life rule off, plausibility 400 dV, a rejected reading is not an overvoltage protection) | none |
| E28, trial regen values | a release image (`OAMR_RELEASE_IMAGE=1`) refuses the trial defaults 286/282 unless `OAMR_ZLAC_REGEN_TRIAL_ARMS_DISCONNECTED=1` or approved values; warning in the documents; checklist item 51 | `tools/renode/test_gen_board_vars.py` (`test_a_release_image_refuses_the_trial_regen_defaults_unless_acknowledged`); the dry run of the release pipeline |
| E33 | documents: release-x3 is a bench image; X3 + UART9 + micro-ROS needs its own tested, tagged image | none |

**Conflict with the release pipeline (E28), resolved by proposal.** The release workflow builds without test values and with empty settings, so the check would stop it. The workflow now passes `-DOAMR_RELEASE_IMAGE=1` and
`tools/release/settings.args` carries the line `OAMR_ZLAC_REGEN_TRIAL_ARMS_DISCONNECTED=1` with a comment: it is the acknowledgement of the trial (arms disconnected), not an approval for an arm-connected robot. Evans keeps or
removes it (TODO(Evans)).

## Local checks of push 1
gcc-13 13.3.0 with ASan and UBSan: every project under `tests/host` passed (motion, bms with the new chain test, base_status). arm-none-eabi-gcc 13.2.1 (Arm GNU Toolchain 13.2.rel1): the four images with the CI settings built, memory, DMA
and FDCAN checks and the tools unit tests passed. Robot Framework 6.1.1 `--dryrun` of both suites passed against a stub of the Renode keywords; Renode ran in CI only.

## The merge of feat/h723-base-port (#96) at d7bf88b

One merge commit, both sides kept: H1 (ad2d58b, the cumulative clock-health window), H4 (23aaac0, the bounded regulator-ready wait) and H7 (d7bf88b, stdio fails with ENOSYS).

| File | Resolution |
|---|---|
| boards/stm32/OpenAMRobot/CMakeLists.txt | the sources of both sides (`board_stdio.c` added to the sources and to the warnings-as-errors list); the `STM32_Drivers` include block of H4 came without a conflict |
| tests/host/base_io/CMakeLists.txt | the tests of both sides (the robot-UART tests and `test_image_rules` of this branch, `test_board_loop_clock`, `test_board_stdio`, `test_early_wait` of #96) |
| docs/bringup/h723-cubemx-checklist.md | the rows of this branch for the .ioc and the board CMake file, and the three rows of #96 (`syscalls.c`, `system_stm32h7xx.c`, the `STM32_Drivers` include) |
| docs/bringup/h723-phase1-bench-checklist.md | stays deleted here (this branch merged it into the first power-up checklist); its new items 17 to 20 are carried as items 55 to 58 of [the first power-up checklist](h723-first-power-up-checklist.md) |
| boards/stm32/OpenAMRobot/App/Src/board_loop.c | merged without a conflict: the gate of this branch with the `oamr_tick_status_ok()` test and the "invalidate on not OK" branch of #96 (the inputs and the A reading are dropped, the refresh is withheld) |

**What was added to make H1 hold in THIS loop.** On a clock that is not OK this loop does not run the drive path, the BMS, the status or the micro-ROS client (they are inside the trusted-clock branch), so the supervisor, the freshness of the host's command and of the drive's feedback and the
BMS/FW-6 state are not advanced on an untrusted time; and the watchdog is withheld, so the controller resets. When the clock changes epoch the modules of this branch that keep receipt times drop them: the host observer (the heartbeat is not alive and the command is cleared until new ones arrive: `oamr_host_observer_forget_times`), the base_stopped hold
(`oamr_base_stopped_reset`: UNKNOWN until a new valid sample) and the BMS (`oamr_bms_daly_restart`, already there). Tests: `test_board_loop_clock` of #96 ported to this loop (with stand-ins for the drive path, the BMS, the status and the micro-ROS client) and extended: after the stopped TIM13 is caught nothing of
those is polled again and nothing refreshes the watchdog; `test_a_clock_discontinuity_forgets_the_receipt_times`, `test_a_clock_discontinuity_makes_the_stopped_state_unknown`.

## H2: the follow-up fixes, and the provisional rule (history: removed in round 3, B)

The push of finding H2 (4f411e0) needed three follow-up fixes before the Renode boot job was green (the brief allows two; the design question is passed to the owner):

| Commit | Change | Result of the Renode boot job |
|---|---|---|
| 497ef5d | `not ready to switch on` counts as the drive's answer to a stop (the drive restarted after a read-back mismatch) | failed: row "readback" in Release and Release-Robot, `confirm_us` 0 |
| f91706c | the confirmation is also recorded where the drive's statusword ends the disable; the Robot failure message names the states | failed: the same row in the same two images |
| bc82a6e | a supervisor that is DISABLED with a first frame and no confirmation records the confirmation at that tick; the failure message carries the stop time, cause and controlword count | all green (16 of 16 check runs of the dispatched run) |

**History (the rule is removed, see round 3 B below).** The rule of bc82a6e ("DISABLED reached after the first frame counts as the drive's confirmation") is not understood: **the root cause of the two earlier failures was not found.** In the failing rows the supervisor was DISABLED (state 0) and the model's statusword showed switch on disabled (state 1), the first frame had been sent, and `confirm_us` was still 0. The paths that move the supervisor to DISABLED all need the drive's statusword, and each of them was changed to record the confirmation, so the failures should not have survived the second fix; they did, in two of the six images and in none of the other four. The rule may therefore record a confirmation that the drive never sent. It is marked PROVISIONAL in `motion_supervisor.c`, `motion_supervisor.h`, [fdcan-frame-handling](../hardware/stm32h723/fdcan-frame-handling.md) and first power-up item 52, and the Robot failure message of the row keeps the extra fields. It is not iterated on further; the decision is the owner's (TODO(Evans): keep the rule, replace it by a check of the statusword frame on the bus, or find the cause in the Renode run).

## H5: the entity timeouts of the micro-ROS library

**Finding.** The header said the creation of the session and of the entities waits at most 200 ms (`OAMR_UROS_SESSION_TIMEOUT_MS`); nothing used the macro, and the library was built with its default of 1000 ms for the creation and the destroy of an entity and for a reliable publish. Nothing compared the two.

**Change.** (1) `tools/uros/colcon.meta` names `RMW_UXRCE_ENTITY_CREATION_TIMEOUT`, `RMW_UXRCE_ENTITY_DESTROY_TIMEOUT` and `RMW_UXRCE_PUBLISH_RELIABLE_TIMEOUT` one by one, all 1000 (the old combined key `RMW_UXRCE_ENTITY_CREATION_DESTROY_TIMEOUT` is a valid key of the Jazzy library that sets the first two, so the old build was not "ignoring" it: it was never checked, which is the finding). (2) `OAMR_UROS_ENTITY_CREATION_TIMEOUT_MS` and `OAMR_UROS_ENTITY_DESTROY_BUILD_MS` (1000) replace the unused macro; `board_uros.c` has a `_Static_assert` against the generated `config.h`. (3) `tools/ci/check_uros_rmw_config.py` (with a unit test) compares colcon.meta, the generated `config.h` and the firmware header; the library workflow runs it on the generated file. (4) `board_uros_record` version 2: words 22 to 28 (`handshake_us`, `support_init_us`, `entities_us`, `create_max_gap_us`, `create_stage_now`, `create_us_max`, `attempts`). (5) the board-number dump prints `microros_entity_creation_timeout_ms`. (6) two Robot tests (see micro-ros-status.md section 6). The effective value is **kept at 1000 ms**; whether it should be 200 ms is an open question for Evans (TODO(Evans) in `oamr_base_config.h`).

**CI.** The push (2fd5638) ran the two new Robot tests green in both micro-ROS images. Figures: creation 39.3 to 40.0 ms in parts (ping 1.4 ms, session 1.7 ms, entities 37.6 to 38.3 ms), longest gap between two loop passes 9.8 and 15.3 ms, a creation stuck in the first publisher ended after 1014 ms with a longest gap of 5.1 to 5.3 ms. The bounds I had guessed (90 ms, one timeout plus three seconds) held with margin; the gap bound is now the 45 ms design budget (round 3, E).

**Local checks.** gcc-13 13.3.0: host projects pass; the new Python test and the existing CI tool tests pass; arm-none-eabi-gcc 13.2.1: the four images and the three micro-ROS images (Release-Robot, Release-Robot-921600, Debug) build without warnings against the libmicroros of the CI artifact of 6db0e52, the `_Static_assert` holds. The Robot suites pass `--dryrun` against a stub of the Renode keywords; **the two new Robot tests have not been run anywhere before the CI**: their bounds (the gap between two loop passes, one timeout plus three seconds for a failed creation) were my estimates; the gap bound was 90 ms and is now the 45 ms design budget (round 3, E).



## The additional items of H5 (stages, slots, the watchdog freeze policy)

- **Partial creation.** `oamr_stage_seq` (`firmware/transport`, host test `test_stage_seq`: order of creation, reverse teardown, every partial length from 0 to 9 releases only what exists, a failing release counted and the rest released, a second teardown releases nothing) replaces the flag that made the teardown call every finaliser. Record words 29 (`stages_created`) and 30 (`teardowns`). The Robot tests check the mask of a creation that failed in a given stage (agent stopped mid-creation) and 0x1FF after a good one.
- **Slots.** `board_uros.c` asserts the node, publisher and subscription slots against the generated `config.h`; [micro-ros-status section 7b](../hardware/stm32h723/micro-ros-status.md) records that there is no spare slot (an ArmStatus subscription needs a rebuilt library). TODO(Evans): the subscription budget.
- **The watchdog while a debugger halts the core.** [iwdg-debug-freeze-policy](../hardware/stm32h723/iwdg-debug-freeze-policy.md): today's behaviour (frozen in every build), what it implies for a robot, and four options. Nothing is changed. TODO(Evans).
- **First power-up items.** 42 (a halted-debugger reset, the freeze) and 43 (the creation record after the hour) are extended; 41 got the creation record in the H5 push.
\n

## Round 3 (independent firmware audit, 19 Dec spot-check)

### A. The bus-load test: the velocity-frame rate and its gaps

The test "The Bus Load Of The Whole Drive Path Is Counted" keeps **95 to 105 velocity frames per TWO FIRMWARE SECONDS at the default 20 ms period, on every image**; the floor of 90 for all images (the Phase 3 worker's change in #99, commit 944616f) is not taken.
Renode's RCC model ignores FRACN, so on the 25 MHz image the timers run at 187.5 MHz while the firmware computed 191.999816 MHz: a firmware second lasts 1.024 virtual seconds (ratio 0.97656). The window is therefore 2 x that factor of virtual seconds (2.048 s on X3, 2.0 s
elsewhere), computed from the board numbers as the BMS suite does (oamr_bms.robot, Time Scale Of The Model); the load is computed over the actual window. The 11 % load ceiling is kept. **New:** the gaps between the velocity frames (0x301) in the log of the master are checked against a control deadline,
because a count cannot qualify the timing of the targets. No control deadline is agreed in the repository; the default is **two control periods (40 ms at 20 ms)**, a named TODO(Evans) in the test: one late tick is tolerated, two missed ones are not, and the drive's own communication-loss watchdog (2000h) is 200 to 300 ms. The longest gap is logged.

### B. The provisional rule is removed; the stop is recorded coherently and confirmed only by evidence

- **Cause.** The most likely cause of the zero (independent firmware audit, 19 Dec spot-check) is a torn **publication**: the board wrote record word 2 (the state) first and words 66 and 67 (the confirmation) last, with substantial work between, and the Robot test advanced in 20 ms chunks, returned when word 2 matched and read the time with the CPU still paused. It could read the new state and the old zero with the model already disabled. This is a diagnosis, not a replay (no halted-PC trace); the fix does not depend on it being right, because a record that is read coherently shows the supervisor's own value whichever it is.
- **Record.** `board_motion_record` version 2 (80 words, 320 bytes): `generation` (odd while writing, even when committed), `stop_episode`, and the enqueue, transmission and confirmation of the quick stop and of the final disable apart, with the block reasons. The Robot keyword `Committed Stop Record` reads the words between two readings of `generation`, advances the virtual time by 0.5 ms and reads again when the marker is odd or has changed (up to 200 times, then it fails), and the stop row compares one committed episode. The no-response case is kept: a drive that never answers leaves the confirmation at 0, and the row for the lost drive checks that; it is not waited for.
- **Rule.** The confirmation comes only from a new, post-transmission, same-session statusword that matches the command (see [fdcan-frame-handling](../hardware/stm32h723/fdcan-frame-handling.md)). The receipt time is the one the board's receive path stamped on the frame (`last_sw_us` of the backend, passed through `oamr_drive_backend_state_t.statusword_us`), not the time of the pass. The transmission is identified by the request (`oamr_can_tx_send_ex`, `oamr_can_tx_outcome`), not by its time. `session_generation` of the backend is the drive session.
- **Tests (host).** A cached or pre-transmission statusword does not confirm; no transmission does not confirm (and a lost request is replaced by its retry); a wrong state does not confirm (a quick stop that the drive ends by itself, a disable that is not obeyed, a drive in fault); a later request of the same command does not stand in for the one that is followed; a new drive session does not confirm; a matching response confirms at its receipt time, and the two milestones of a controlled stop have two times; a fault that caused the stop is not a confirmation (the old behaviour gave `first_frame_us` = `confirm_us` with only the enqueue), nor is the next pass of a supervisor that could send nothing; a supervisor without transmission evidence never confirms; `test_a_drive_that_restarts_after_the_stop_does_not_confirm_it` replaces the test that blessed "not ready to switch on" as a confirmation; the tracker gives each request its identity and never credits a later frame to it; the backend exposes the receipt time and the session.
- **Rows that cannot confirm.** The Renode row `drive_fault` now expects the confirmation to stay 0 with a block (the drive was already in a fault): the old "+0 us" of that row was exactly the false confirmation.
- **Not proved.** Nothing ran in Renode before the CI. The resolution is one main-loop pass for the transmission and the interrupt for the statusword; the real drive's behaviour after a quick stop (605Ah: quick stop active, or straight to switch on disabled?) is open, and a drive that goes straight to switch on disabled after the quick stop leaves the first milestone unconfirmed (independent state) by design.

### D. The merge of the new #96 fixes (feat/h723-base-port at 083b195)

One merge commit, both sides kept: H4 stackless early wait (7fac0c6, 82542a2), H1 proof of the counter separate from the reconstruction of time (79b94b3), IWDG option B (1e52671) and the docs (083b195). The new workflow `firmware-renode.yml` (Renode early boot Debug and Release, the negative control, the stdio smoke) comes along and runs next to the Renode workflow of this branch.

| File | Resolution |
|---|---|
| boards/stm32/OpenAMRobot/App/Inc/board_loop.h | both declarations: `board_loop_service()` (this branch) and `board_loop_time_valid()` (#96) |
| boards/stm32/OpenAMRobot/Config/oamr_board_config.h | the clock-proof block of #96; the old sense and precharge asserts that this branch had already dropped are not brought back |
| tests/host/base_io/test_board_loop_clock.c | the file of #96 (its tests of the proof, the cadence and the time guard) with the stand-ins of this branch's loop (drive path, BMS, status, micro-ROS) and the new absence checks below |
| docs/bringup/h723-cubemx-checklist.md | the rows of #96 for `system_stm32h7xx.c` (naked assembly) and the `STM32_Drivers` include; the duplicate row is not repeated |
| docs/bringup/h723-phase1-bench-checklist.md | stays deleted here; its new text of items 17 to 21 is items 55 to 59 of [the first power-up checklist](h723-first-power-up-checklist.md), item 7 is option B |
| `early_wait.h`, `test_early_wait.c` | deleted by #96 (the early wait is assembly now) |

**What was added so that the merged loop follows the new clock API.** (1) `board_loop_pass()` polls the micro-ROS client only when `board_loop_time_valid()` is true (a usable clock: a good status AND a fresh proof that TIM13 runs); on every other pass it calls `board_uros_clock_lost()`, which drops the retry of a message that was built before and the status and aux messages that were waiting (`board_base_status_drop_pending()`, counted in the base record words 23 and 24), so that nothing derived from a lost time is published when the clock is usable again. Before, the loop polled the client on a failed clock. (2) `test_board_loop_clock`: after the failure the drive, BMS and status polls and the client poll are NOT called (the counts do not move over 100,000 passes) and `board_uros_clock_lost()` is called on every pass; a healthy loop calls them all on every pass. The test counted the calls of the client but never checked their absence. (3) The freshness users run inside `if (clock_ok)` of the loop (BMS, drive path, status), as before; the receive stamps and the stamps of the transmit tracker are read from `board_clock_now_us()` and are consumed only by those polls. A loop that is slower than the proof's cadence (a pass longer than 63 ms, or no completed proof window for 80 ms) stops refreshing the watchdog: the micro-ROS creation measured 5 to 22 ms between two loop passes, inside that. (4) The lift permit is not in this branch: the same guard (`board_loop_time_valid()`) is the one its retries use in #99.

### C. Transmit capacity for actual stop commands, exact credit, completion before reuse

- **Finding.** All 6040h writes and all zero RPDOs, the routine cyclic zeros included, had stop priority; the host test filled all four elements with zeros at the production reserves, so a stop controlword could find no element. The bus lookup could credit any later completed CONTROL or ZERO frame. The completion flags of a buffer were not retired before the controller reused it.
- **Change.** Classes: a stop controlword (0x0000, 0x0002) is CONTROL, every other 6040h write (06h, 07h, 0Fh, 80h) is OTHER; the zero RPDO of a stop is STOP_ZERO (the supervisor marks it, `board_can1_mark_stop_zero`), the cyclic zero is ZERO. Only CONTROL and STOP_ZERO may use the last element; a routine zero is coalesced into a waiting zero. Every request has an identity; the supervisor and the record of the tracker use it (the lookup by request time is gone from the board). A request whose buffer the controller reuses before the poll is accounted at once from the flags read before the reuse.
- **Tests (host).** Routine zeros coalesce and never take the last element; a stop controlword has an element whatever the routine traffic is (2000 random steps); only stop commands get stop priority (the classifier and the reserves); a stop zero is served only by a waiting stop zero; a completion is accounted when the controller reuses the buffer (a delayed-bus model in which the frame finishes between the poll and the add); the old test that filled the FIFO with zeros now fills it with stop controlwords (its intent: a full queue refuses the next stop and counts it), and the stop's zero in the old tests is explicit.
- **Renode.** The tracker test logs the classes and the coalescing; every stop row checks that no stop frame was refused for lack of an element. The Renode controller transmits at once, so the delayed bus and the race are the host tests', and the physical order and the 50 ms of Y32 are still first power-up item 52.

### E. Small items

- **H6, the dormant defect of the receive path.** The overwrite branch that `board_fdcan_rx.c` copied from the HAL wrapped the index with "& size" instead of a modulo (at a size of 16 it can select index 16). The wrap is a modulo now, the mode is not enabled and stays off (the reset default, blocking): `test_the_receive_fifos_stay_in_blocking_mode` (`test_ioc_contract`) fails if any board source calls `HAL_FDCAN_ConfigRxFifoOverwrite`, writes `RXF0C` or `RXF1C`, or brings the old wrap back, and the comment of the file says so. The pop and acknowledge path of the overwrite mode has no test: do not enable the mode before it has one.
- **H5 documents.** 1000 ms is per entity (not a deadline for the whole creation or session; destruction does not wait, a reliable publish waits 20 ms); the Robot gap assertion is the 45 ms design budget (it was 90 ms; the CI measured 5 to 22 ms).



## Round 5 (independent firmware audit, 19 Dec round-4 spot-check): evidence

Scope fixed by the owner: H2 blocker (the order of the stop's transmission and the drive's answer), the TX-capacity blocker, the H2 diagnostics (identity of the stop-zero, a known transmission is recorded), the precision of the bus-load row, the receive-FIFO-mode check at the start of FDCAN1 and FDCAN2, and the merge of #96's round-5 head. Method: every counterexample is a test that FAILS on the head before the fix, pushed alone and seen red in CI; then the fix; then a mutation that turns the test red again. The tests run the board's own CAN files (`App/Src/board_can.c`, `board_can2.c`, `board_fdcan_rx.c`) on the host against a model of the two FDCAN controllers (`tests/host/can_board`, the vendor HAL replaced by `stubs/stm32h7xx_hal.h`), with the real transmit tracker and the real motion supervisor on top.

### Commits (all by Evans Klenam Kwashie-Seyram, signed off, on top of 953f8c1)

| Step | Commit |
|---|---|
| CI: run every tests/host project, then fail | `aae761c`; the shell of the step was still `bash -e`: `d349545` |
| Tests, red on 953f8c1 | `564702b` (board CAN: B2, F2 identity, FIFO mode), `6a64fc6` (capacity), `5aced2a` (supervisor retries, known TX), `4cc35a0` (bus-load checks) |
| Fix B2 / F2 identity / FIFO mode CAN1 and CAN2 | `fa36c6b` |
| Fix B3 (8 elements, 3 kept for the stop) | `c4478bc` |
| Fix B3 retries and F2 known TX | `191d30f` |
| Fix F4 | `26df80f`, and after the first CI run of the X3 image `c9965af` |
| Documents | `7753da6` |
| Merge of #96 f2e775f (B1, F3, the supply park) | `58d4c7d` |

### CI

| Head | What it shows | Runs |
|---|---|---|
| `4cc35a0` (tests only) | red: the host job stopped at the first failing project (can_board); the six boot legs red at the host checks of `tools/renode` (the F4 tests); the Renode checks green | [host](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50553555742), [boot](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50553551564) |
| `d349545` (the harness runs every project) | **red: 16 round-5 host tests in 3 projects fail together** (can_board 7 tests, motion 4, transport 5 of the new file), the six boot legs red at the host checks | [host](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50555647282), [boot](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50555643417) |
| `7753da6` (the fixes) | green except the bus-load row of the 25 MHz image (the reconciliation took the direct count, 99, against 100 by the counter: a mistake of the new assertion, not of the firmware) | [boot](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50557503699), [release](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50557509673) |
| `c9965af` | all green | [boot](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50559364457), [host](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50559369092), [release](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50559370835) |
| `58d4c7d` (merge of #96) | all green, 56 checks and one skipped; the early-boot checks of #96 run in `firmware-renode.yml` | [boot](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50560978052), [host](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50560981990), [Renode checks](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50560979885), [release](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50560984128) |

### Per item: the class, the tests, the mutation

| Item | Class | Tests (red before, green after) | Mutation that turns it red again |
|---|---|---|---|
| B2 | every confirmation of a stop by a status frame (quick stop, disable voltage, escalation, retry) | `test_a_status_frame_received_before_the_stop_frame_left_is_not_dated_after_it`, `..._whose_interrupt_is_late_...`, `test_the_audits_interleaving_does_not_confirm_the_stop` (the audit's +10 / +11 / +12 case); positive controls `test_a_status_frame_that_comes_after_the_transmission_confirms_the_stop`, `..._after_the_audits_interleaving_confirms_the_stop`; tracker: `test_the_fence_dates_the_transmission_after_the_flags_and_the_acceptance_after_the_add`, `..._without_a_fence_is_known_but_not_ordered`, `..._found_when_the_controller_reuses_the_buffer_...` | the fence returns the clock without draining the receive FIFO: the late-interrupt test fails; the tracker dates the transmission with the caller's time: three tests fail |
| B2 enqueue | the enqueue times of the record | `test_the_enqueue_of_a_stop_frame_is_the_acceptance_boundary_not_the_time_of_the_pass` (added with the fix: its red proof is the mutation, not a CI run) | `board_can1_last_accept_us()` returns 0: fails |
| B3 | every stop command of an escalation and its retries | `test_can_tx_capacity`: the audit's sequence with the production depth and reserves, the fullest routine traffic then the whole escalation, retries on a stuck bus, 40000 random steps that include escalations and retries; `test_motion_supervisor`: `..._still_queued_is_not_queued_again_by_its_retry`, `..._of_an_immediate_stop_...`; the old test `..._a_later_request_of_the_same_command_does_not_stand_in_...` assumed a retry queued behind a held request and now checks that none is made | depth 4 and one stop frame (the numbers of 953f8c1): three tests fail; the supervisor queues the retry again: three tests fail |
| F2 | every stop frame in the record | `test_the_stop_zero_has_its_own_identity_in_the_record`; `test_the_transmission_of_a_stop_frame_is_recorded_when_the_confirmation_is_blocked`, `..._of_a_superseded_stop_frame_is_still_recorded` | the zero keeps the previous identity: fails; the known TX is not recorded: two tests fail |
| F4 | every check of the velocity-frame row | `tools/renode/test_busload_check.py` (12 tests; the Robot row calls the tool) | the edge gaps are not checked: three tests fail |
| FIFO | every start of a controller that uses the shared pop helper | `test_board_can_start` (CAN1 and CAN2, before the notification and the start) | the check removed from CAN1 or from CAN2: the matching test fails |

The local output of every mutation is kept with the round (10 mutations, each red). The CI compilers were used locally (gcc-13 13.3.0 with ASan and UBSan, arm-none-eabi-gcc 13.2.1): all host projects and `tools/ci`, `tools/renode` and `tests/renode/early_boot` unit tests green, every image of the CI builds, `check_early_boot.py` and `check_iwdg_freeze.py` pass on Debug and Release.

### What the design is, and what it is not

* **B2 (the order).** The completion time of a transmission is read by a fence after the tracker has read the completion flags: with the interrupts masked the board drains the receive FIFO of FDCAN1 (every frame the controller holds is stamped with the clock read there) and returns that clock. A frame stamped after the transmission time was therefore received after the controller reported the transmission; one received before is stamped at or before it. A transmission without that fence is "known, order unknown": it is not DONE and the stop is not confirmed. The controller's timestamp counter and a transmit event FIFO would give a second hardware timebase; they are not used, so no `.ioc` setting changed for B2.
* **B3 (the capacity).** FDCAN1's transmit FIFO has 8 elements (it had 4; `.ioc`, `main.c`, `tools/ci/check_fdcan_config.py`: message RAM words 0 to 97, no overlap with FDCAN2): targets take at most 2, routine frames at most 5, the last 3 are for the three distinct stop frames that can be outstanding (the quick stop, the zero targets, the disable voltage). The supervisor does not queue a retry of a stop controlword behind its queued request. A stop-zero retry is coalesced by the tracker. **Admission is capacity, not latency**: on a stuck bus nothing leaves the controller whatever the depth.
* **F4.** On the 25 MHz image the log of the master holds 99 velocity frames where the model's counter says 100; the cause is not established. The assertions use the log, the monitor reconciliation the counter.
* **The merge of #96.** Conflicts: `test_board_loop_clock.c` (the first 19 passes of 1 ms are invalid: the polls number 100000 - 19, the invalid passes clear the micro-ROS state) and the bench checklist (moved here; its items 18 and 19 are first power-up items 56 and 57, its new items 22 to 25 are 64 to 67). `test_every_path_that_reports_time_valid_goes_through_the_proof` also covers the board files of Phase 2. No Robot wait or assertion needed a change: every boot leg stayed green with the clock starting unproven.

### Unconfirmed, and where it goes

| Claim not proven | Why | Bench item |
|---|---|---|
| the controller has stored a received frame in its message RAM before it shows the transmission flag of a later one, so the drain holds every frame received before the transmission | the model assumes it; the datasheet does not state it for this peripheral | first power-up item 60 |
| the masked drain (up to 16 elements) does not lengthen the worst interrupt latency that the watchdog and clock proofs assume | not measured | item 61 |
| the 8-element FIFO and the admission of an escalation on a stuck bus, on silicon | the CI check proves the message RAM layout, not the board | item 62 |
| the receive FIFO mode after the HAL init | the model sets it | item 63 |
| the order of the stop on the physical bus and the 50 ms of Y32 | Renode transmits at once and has no arbitration, acknowledgement or interrupt latency | items 52 and 60 |
| the cause of the one-frame difference between the log and the counter on the 25 MHz image | not investigated | none: reported |

### The images (the six that Renode runs, the head `58d4c7d`; the same hashes as the local CI-compiler build)

| Image | Tests (pass / skip), before and after | SHA-256 |
|---|---|---|
| default | 72 / 9 of 81, unchanged | `08eaef9c6c0999fa5175753f1215ccc738462ad32a667ae95a6faed1df1fc17b` |
| x3 | 72 / 9 of 81, unchanged | `8b211ca785f22915f848796153b60d1afe34db662917104fbf54583d7e14b9b3` |
| robot | 72 / 9 of 81, unchanged | `1ba93d0e9da7e30ba85d29c2d4a80f800b3a67ed7dc04997b470fb76fa13f804` |
| robot921600 | 72 / 9 of 81, unchanged | `ff6dcbdf1ddff8680bda19e2112432777bbdc8d4de4f86e3d5b53964a0c12547` |
| defaults | 46 / 24 of 70, unchanged | `65b366d458bcdc1d2f22fb8e7fd9b68325cd8c5144fa83893d8611c2749bb5d8` |
| rulings-open | 46 / 24 of 70, unchanged | `635050a34f41a7e4051c78403d209c4cbf5c74a83129ffba2f4a6dad2b67906c` |

### Core diff

`git diff 953f8c1 58d4c7d -- firmware/drive_core firmware/common firmware/drive firmware/canopen` is empty. The changes under `firmware/` are `motion_safety` (+91/-25 in the supervisor, +10 in its header), `transport/can_tx_tracker` (+89/-8) and `timebase` (the #96 clock, +76/-8); the board files are `board_can.c`, `board_can.h`, `board_can2.c`, `board_motion.c` and `oamr_drive_config.h`, `main.c` and the `.ioc` for the FIFO depth.
