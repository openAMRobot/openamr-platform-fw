# H723 base controller, Phase 2 step 2.3: the Daly BMS on FDCAN2 and FW-6, build, Renode and CI evidence

What the firmware does is in [daly-bms-can](../hardware/stm32h723/daly-bms-can.md) (frames, decoder, freshness, FW-6, the interface for the drive path, open questions); the model it was run against is
in [renode-h723](../guides/renode-h723.md). Everything below was run on hosts, in Renode, and in CI, **never on a BMS or a robot**. The motion supervisor of step 2.2 part B does not take the FW-6 request yet:
that is the integration of the branches (daly-bms-can section 7).

## Tools

| Tool | Version |
|---|---|
| arm-none-eabi-gcc | Arm GNU Toolchain 13.2.rel1 (Build arm-13.7), 13.2.1 20231009 (the tarball of the Renode workflow; the STM32 build job uses the packaged 13.2.rel1 compiler) |
| host gcc | 13.3.0, AddressSanitizer and UndefinedBehaviorSanitizer on, -Wall -Wextra -Werror -Wconversion -Wshadow -Wpedantic |
| CMake / Ninja | 3.31.6 / 1.12.1 |
| Renode | 1.17.1 portable (the CI action builds the revision e91f8232), Robot Framework 6.1.1 |

## The commits (remote SHAs, equal to the local ones)

| Commit | Content |
|---|---|
| `4a0bf30` | portable decoder (firmware/bms_daly), FW-6 (firmware/battery_monitor), 41 host tests (tests/host/bms) |
| `c944679` | FDCAN2 port, BMS poll and FW-6 in the main loop, the Daly model for Renode, the board settings, host config test, tools |
| `563a56d` | the BMS and FW-6 Robot suite (10 tests) and the workflow change (both suites on the four images, non-default BMS settings on the 921600 image) |
| `69ba80b` | merge of feat/h723-phase2 (26e54e9, 82d5766) into this branch, conflicts resolved (see the commit message) |
| `0f6344a` | fix of the two failures of the Renode job of 69ba80b (below) |
| `deb80b2` | merge of feat/h723-phase2 (d4eff2b, 4001cc2): phase2 had made the same fix of the first failure; its version of board_drive.c is taken |
| this commit | the documents |

Why merges: the branch was cut from feat/h723-phase2 at 34c97b9. Phase2 then moved three times (step 2.2 part B board code, a fix, its documents), the pull request stopped merging cleanly each time, and **GitHub runs no pull_request workflow on a pull request that does not merge**: the commits `c944679`, `563a56d` and `0f6344a` therefore
have **no CI of their own** (only the DCO check reported). The branch is fast-forward only and cannot be rebased, so each merge commit brings it up to date, and its CI is the CI of the tree that contains all of this
work. `4a0bf30` ran every job before the base moved (below).

The CI of `69ba80b` found two failures in the Renode job, neither in the BMS code: (1) the boot test "Wrong Value Of A Read-Back Object Keeps The Drive Disabled" failed on three of the six images (Release-Defaults, Release-Rulings-Open and the 25 MHz image; the same test fails on phase2's own heads 26e54e9 and 82d5766): the record's `first_bad` was read halfway through the pass that sets it (the Renode tests stop the CPU between two instructions); `0f6344a` stored it once, phase2's `d4eff2b` did the same and is what the branch has now; the test passes on the three images after either change. (2) The BMS test "The Query Goes Out Every Poll Period" on the 25 MHz image: Renode's RCC model ignores the fractional PLL, so the firmware's own clock runs 2.4 percent slow against virtual time; the test now scales by that ratio.

## Local results (before each push)

Host tests (gcc 13.3.0 with ASan and UBSan, all six projects of tests/host): common 1 of 1, base_io 15 of 15, bms 5 of 5, drive 15 of 15, motion 2 of 2, transport 2 of 2. The bms project: test_bms_daly 15 tests, test_bms_poll 9, test_battery_fw6 10, test_bms_fw6_chain 7,
test_bms_config 3. `tools/renode` unit tests (14, with the BMS settings, the daly declaration and the out-of-range refusals), `tools/ci` unit tests 67, `check_fdcan_config.py` (FDCAN2 words [512,610)), the DMA placement and the memory policy checks on every image: all pass; no compiler warning in project code.

Images, arm-none-eabi-gcc 13.2.1, the merged tree deb80b2 (text, data, bss; the same presets and settings as the CI jobs):

| Preset | text | data | bss | SHA-256 |
|---|---|---|---|---|
| Debug | 115152 | 96 | 17936 | ee1a4a0633efe9736c1af8167eb25ddca85ad2e75a959a946b4f83801f5c2791 |
| Release (test values, rulings approved) | 62696 | 96 | 17928 | 9907275a39f5c97a0500eb98c916d397109ec1d4c272a3df22bc0c16f830b90a |
| Release-X3 (the same settings) | 62704 | 96 | 17928 | febb153de29bac5b3bd831a21ebbc2d1a6dc91cd311eecf41a8f08d098a6f8d6 |
| Release-Robot (the same settings) | 62696 | 96 | 17928 | 700cb5c657e54ed9b3df84138ff2f9834549cdf0fe3d72921226f6a168ca4945 |
| Release-Robot-921600 with the ZLAC settings of CI and the BMS settings (board 2, 500 ms, 4 periods, 23000 mV, 600 mV) | 62784 | 96 | 17928 | 5f0289f026092e70b203268babf62c5c943ba78244a9087f798384f428f24ac0 |
| Release-Defaults (no test values) | 62648 | 96 | 17928 | f452e47752c6a1a2664952db1326c2f9fab74cc91394d0ac97f114a6ee70e85b |
| Release-Rulings-Open | 62696 | 96 | 17928 | fc4c2793741c088878679f41a02be12623dde38be221529671a965af307a9305 |

The cost of step 2.3 (Release with test values, phase2 head 82d5766 against this tree): text 58696 to 62696 (+4000 bytes), bss 16160 to 17928 (+1768 bytes: the 16-frame receive queue, the decoder state, the record), data unchanged.

Renode 1.17.1 (portable build, one core): on the merged tree 69ba80b (before the fix of the two failures) the boot suite 45 of 45 run, 44 passed, 1 skipped by design, on the Release image, and the BMS suite 10 of 10;
the BMS suite 10 of 10 on the 921600 image with the non-default settings and on the 25 MHz image after the fix, and on the Release image on the earlier trees; the failing boot test passes on the Release-Defaults, Release-Rulings-Open and 25 MHz images
after the store-once fix (it failed on them before; the same test also failed on the phase2 heads in CI). The CI run of the final tree is the proof for every image; the ELF hashes above are the local ones.

Measured in those runs: the query times of the model are 5, 1005, 2005, ... ms (the poll period without drift); the stale fault appears at the first 10 ms sample after the age limit and never before it; every data ID of the reply set is decoded exactly.

## Negative controls (local, not part of CI)

| Control | Result |
|---|---|
| `cmake -DOAMR_FW6_LOW_BATTERY_MV=22399` and `=22x` | CMake refuses (22400 or higher; a whole number) |
| the macros given to the compiler with CMake bypassed: FW6 threshold 22399, board number 0 and 128, poll period 99 and 10001, stale periods 0 and 11, hysteresis 5001 | each stops with its own #error (and the same set is refused by the unit tests of the tools) |
| an image built with hysteresis 0 run against the default expectations | "The Record Holds The Settings In Use" fails: `fw6_hysteresis_mv: 0 != 500` |
| an image built with board number 3 against a BMS model of board 1 | "Replies Are Decoded" and "A Stale BMS" fail: the BMS is never fresh (the hardware filter rejects the replies), so the filter and the board-number setting reach the image |
| host: a frozen Life counter with `require_life_progress` off | the BMS stays fresh (test_bms_poll), so the rule is what makes the difference |

## Core diff

The files of the drive core and of the common layer are not touched by this branch: `git diff 82d5766 69ba80b --stat -- firmware/drive_core firmware/common firmware/drive firmware/canopen` is empty. Against the step 2.1 base (64b5848) the same directories differ by the changes of step 2.2
that are on feat/h723-phase2 (the optional additions described in zlac-drive-path.md section 10), none of them from this step. No motion, drive-state or Y32 file of phase2 is edited either. The shared files this branch edits are small: `board_loop.c` (two lines, the init and the poll), `board_can.c` (the receive callback forwards FDCAN2), the board `CMakeLists.txt` (sources, include path, settings), `oamr_boot.robot` (two tests that asserted silence on FDCAN2), the Renode tools and the workflow.

## CI (PR #98)

| Commit | Jobs |
|---|---|
| `4a0bf30` | all success: [STM32H723 Release](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50111236706/job/154508458964), [STM32H723 Debug](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50111236706/job/154508459597), [Host module tests](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50111236747/job/154508458629), [host-tests](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50111236907/job/154508459062), [Renode](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50111236598/job/154508458605), [repository-quality](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50111237755/job/154508462378), [DCO](https://github.com/openAMRobot/openamr-platform-fw/runs/154508484276) |
| `c944679`, `563a56d`, `0f6344a` | no workflow could run (the pull request did not merge: see above); DCO success |
| `69ba80b` | success: [Release](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50126337632/job/154561558904), [Debug](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50126337632/job/154561559433), [Host module tests](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50126337520/job/154561559058), [host-tests](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50126337877/job/154561560077), [repository-quality](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50126338346/job/154561561554), [DCO](https://github.com/openAMRobot/openamr-platform-fw/runs/154561535155). **Failure: [Renode](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50126337734/job/154561558819)**, the three images and the one BMS test named above |
| `deb80b2` | **all success**: [Release](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50138669650/job/154605008239), [Debug](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50138669650/job/154605007468), [Host module tests](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50138669637/job/154605007548), [host-tests](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50138669626/job/154605007289), [Renode](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50138669769/job/154605007812) (six images, both suites on the first four, every "Robot ran ELF" check passed), [repository-quality](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50138670552/job/154605011028), [DCO](https://github.com/openAMRobot/openamr-platform-fw/runs/154604992934) |

The skipped job `repository-quality / quality/test` is skipped in every run. The ELF hashes that Renode ran in CI are in the step summary of each run (the Robot output names each ELF's SHA-256 and a step checks it); they were not compared one by one with the local hashes above, which come from the same tarball compiler and the same settings.

## What is not proven

Everything the model assumes (daly-bms-can section 9 and the header of OamrDalyModel.cs): that a query makes the real BMS send the reply set once, which fault frame it sends, the board number, the Life counter, the coding of the MOS bytes, the sign of the current, the numbering of cells and sensors, the byte order of the remaining capacity; the highest safe query rate; the bus timing and wiring; the bus-off
behaviour (the controller model has none, and there is no software recovery); the A input against a meter. No test of this document says anything about the drive: nothing consumes the FW-6 request yet, and what "shutdown" means is the owner's open decision.
