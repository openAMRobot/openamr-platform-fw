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
