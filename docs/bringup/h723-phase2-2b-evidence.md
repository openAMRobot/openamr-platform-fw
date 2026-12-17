# H723 base controller, Phase 2 step 2.2 part B: build, Renode and CI evidence

Part B of step 2.2: the enable, the stops, the limits and the odometry of the ZLAC8015D path (no wheel ever moved: Renode against a model of the drive). What the firmware does, the stop-response table, the host struct and
the settings are in [zlac-motion-path](../hardware/stm32h723/zlac-motion-path.md); the drive path below it is [zlac-drive-path](../hardware/stm32h723/zlac-drive-path.md); the model is in [renode-h723](../guides/renode-h723.md).
**The numbers marked test value (wheel radius, track, counts per revolution, angular and acceleration limits) are not measurements**, and the owner's rulings for 2026h:03, 2030h:02, 2030h:07/:08 are open.

## Tools

| Tool | Version |
|---|---|
| arm-none-eabi-gcc | Arm GNU Toolchain 13.2.rel1 (Build arm-13.7), 13.2.1 20231009; tarball SHA-256 6cd1bbc1d9ae57312bcd169ae283153a9572bd6a8e4eeae2fedfbc33b115fdbb |
| host gcc | 13.3.0, AddressSanitizer and UndefinedBehaviorSanitizer on |
| CMake / Ninja | 3.31.6 / 1.12.1 |
| Renode | 1.17.1 portable locally (the CI action builds the revision e91f8232), Robot Framework 6.1.1 |

## The commits of part B (remote SHAs)

| Commit | Content |
|---|---|
| `8e78fb2`, `a52a29e`, `59945f9`, `82d35b1` | the owner's decisions of 17 Dec on part A: the commissioning store removed (1), the read-back pause (3), the heartbeat fallback (4), the value fixes (5) |
| `34c97b9` | the portable supervisor and the host observer (`firmware/motion_safety`) with its host tests |
| `26e54e9` | the board glue, the settings, the guard, the Renode model and tests, the CI images |
| `82d5766` | the drive record names the object the board cannot correct by the pin table (the first attempt to fix the Renode failure of `26e54e9` in three images: right in itself, not the cause) |
| `d4eff2b` | `first_bad` of the drive record is stored once per pass (the cause of both Renode failures: a torn read, see "Findings") |
| this commit | the documents |

## Local results (before each push)

Host tests (gcc 13.3.0 with ASan and UBSan, `tests/host/*`, all projects): common 1 of 1, drive 15 of 15 (`test_board_drive_cfg` 18 tests, 333 checks; `test_zlac_hb_fallback` 9 tests, 56 checks; `test_zlac_readback_pause` 4 tests,
29 checks; the earlier drive tests unchanged), transport 2 of 2, base_io 15 of 15 (`test_image_rules` 8 tests, 84 checks: one more rule, no source names 0x6040 but the guard), motion 2 of 2 (`test_host_if` 5 tests, 30 checks;
`test_motion_supervisor` 17 tests, 238 checks). `tools/renode` unit tests 13, `tools/ci` unit tests 67, the DMA, memory-policy and FDCAN checks on every image: all pass, no compiler warning in project code.

Images, arm-none-eabi-gcc 13.2.1, at `d4eff2b` (text, data, bss, SHA-256; bss includes the 0x200 heap reservation):

| Preset (default settings) | text | data | bss | SHA-256 |
|---|---|---|---|---|
| Release | 58656 | 96 | 16160 | 7788fcacd18157f720173e5285feb856410321afcbef4ded2d86dcfa0d30efb3 |
| Release-X3 | 58656 | 96 | 16160 | cea64ac09b1dc3095fe4af5d6145426b3951179fc77f4a7efbbf60707d51681b |
| Release-Robot | 58656 | 96 | 16160 | 2e5913f97debecbb081c9126f24ab71e56af5258c685a9a325e3e7f4d2fc887e |
| Release-Robot-921600 | 58728 | 96 | 16160 | 99db0a09469e5b6effed550d3513bf5b0b6f14f83c96b2b159c28770e7ad8af1 |

The images that Renode runs in CI are these presets with `-DOAMR_BRINGUP_TEST_VALUES=1 -DOAMR_ZLAC_RULINGS_APPROVED=1` (four of them; the 921600 one also with the ZLAC settings), plus two images that must refuse the enable: the default and the
test settings with the rulings open. Their hashes are in the "ELF SHA-256" summary of each CI run.

Robot suite `oamr_boot.robot`, locally on the Release image with the test settings: 52 of 52 tests (1 skipped: the rulings-open test, which belongs to the images without the rulings), including the twelve tests of part B. On
the 25 MHz image the same suite passed except two tests that failed on a timing that the loop's changes had exposed (see "Findings"); both were fixed (findings 1 and 2); the Renode job of every commit is listed under "CI".

Measured in those runs (virtual time):

| What | Value |
|---|---|
| Y32 open to the first stop frame (the disable controlword 0x0000 as the drive model receives it), debounce 10 ms included, ten phases of the loop | **10.8 to 11.2 ms** against the 50 ms of the owner |
| ZLAC heartbeat loss to the first stop frame (300 ms from the last heartbeat) | 235 ms after the cause |
| drive fault (feedback statusword) to the first stop frame | 14.8 ms |
| read-back mismatch to the first stop frame | 232 ms (one pass over the 28 objects takes 280 ms) |
| /cmd_vel stale (200 ms) to the first stop frame, including the ramp | 310 ms |
| host heartbeat lost (500 ms) to the first stop frame, including the ramp | 610 ms |
| deceleration from 0.3 m/s | worst 0.1 s window 1.57 m/s2 against 1.5 (one tick and the 1 r/min quantisation), ramp 0.2 s |
| straight odometry, 0.2 m/s for 2 s | x 372757 um, equal to the counts of the model within two counts |
| turning odometry, 0.5 rad/s for 2 s | yaw 1.005 rad, equal to the counts within three counts |
| CAN1 bus load of the whole drive path (reads paced at 10 ms, velocity frame 20 ms, three feedback PDOs, heartbeat) | **8.4 to 10.2 %** of 500 kbit/s (197 reads with answers, 98 velocity frames, 300 feedback PDOs and 20 heartbeats in 2 s) |

### PerformanceInMips and the Y32 time

The model's CPU runs 20 million instructions a second (`stm32h723.resc`). The main-loop pass averages 0.25 to 0.5 ms in these runs (2000 to 4000 passes per virtual second; the first sense pass is 154000 instructions, 7.7 ms,
and then comes every 20 ms). The measured 10.8 to 11.2 ms is the 10 ms debounce plus about one pass. The real Cortex-M7 at the board's SYSCLK executes the same instructions several times faster than 20 MIPS (even at
0.25 instruction per cycle, a pessimistic figure for code in flash with its wait states, that is more than 45 MIPS at 192 MHz), so a slower CPU than the real one means a slower loop and the figure is conservative for the part
that is the loop. The debounce and the frame time (below 0.3 ms at 500 kbit/s) do not depend on the CPU. What the model does not have: the real ADC time of the sense pass, the real answer time of the drive to an SDO, the time the controller needs
to put the frame on the bus. First power-up item 28 measures the stop on the scope.

## Findings

1. **A poll with an older time than a submission wraps a wait of the core.** The drive control of #95 polls the backend from its tick; when the NMT start was sent in the same pass by the board's own poll,
   the second poll carried the time of the start of the pass, earlier than the submission time that the board's clock had returned for the start, and the core's "now - submitted" wrapped and ended the wait for the
   confirmation of the start (fault 7). It showed up only on the 25 MHz image with the motion settings, where a few instructions decided it. The board now hands the drive control the clock as it is then; a host test documents the
   contract of the core's poll. No change in the core.
2. **The drive record's first_bad was read half-made (a torn read).** The Renode job of `26e54e9` failed in three images and the job of `82d5766` in one (the rulings-open image), always in the tests
   "Wrong Value Of A Read-Back Object Keeps The Drive Disabled" and "A Wrong Data Size Is A Named Fault Before Any Write": `first_bad` read 1601h:00 (a PDO map entry of a factory drive) while the fault and
   `fault_first_object` were right. `82d5766` changed which object the classification names; that was not the cause, and the same image still failed. The failure reproduced locally on the rulings-open image,
   and a debug copy that kept the chosen object in a second field showed the right object there and 1601h:00 in `first_bad` at the same instant: `update_record()` stored the backend's own first mismatch in the
   record and replaced it a few statements later, Robot reads the record with the emulation stopped, and Renode stops the CPU at the end of a time slice, which can be inside that function. `d4eff2b` computes the
   value in a local variable and stores it once. The same image passes both tests locally with it. Any other record that Robot reads while a function updates it in two steps could show the same; the CI run of each commit is the check.
3. **The enable and the disable go through the same SDO server as the read-back poll.** The stop is sent at once, so a read-back request can be in flight: [zlac-motion-path](../hardware/stm32h723/zlac-motion-path.md) section 8 and
   first power-up item 30.
4. The Renode CAN hub, the model and the firmware run in virtual time; a test that reads a record must read values that the firmware stores in one step (finding 2).

## Core diff against the step 2.1 base (64b5848)

`git diff 64b5848 --stat -- firmware/drive_core firmware/common firmware/drive tests/host/common tests/host/drive` (all of part A and part B): seven files, 2002 insertions, 5 deletions:
`zlac_backend.h` (+33), `zlac_backend.c` (+158, the five deleted lines are replaced lines of the same functions), `tests/host/drive/CMakeLists.txt` (+50), `test_zlac_extra_pins.c` (+400, new), `test_board_drive_cfg.c` (new, the board's own tests),
`test_zlac_hb_fallback.c` (+359, new), `test_zlac_readback_pause.c` (+203, new). Part B itself changed **nothing** in the core directories except the board's own test file `test_board_drive_cfg.c` (the guard test, and the contract of the poll time).
The additive, opt-in core additions of 17 Dec (read-back pause, heartbeat fallback) are in [zlac-drive-path](../hardware/stm32h723/zlac-drive-path.md) section 10. The 11 drive tests of #95 are unchanged.

## CI (PR #97)

Job pages of the four code commits of part B (Release = the arm-none-eabi build job, Debug, Host = the host module tests job, Renode = the six images):

| Commit | Release | Debug | Host tests | Renode |
|---|---|---|---|---|
| `34c97b9` | green, [job](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50107320317/job/154494699497) | green, [job](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50107320317/job/154494698564) | green, [job](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50107320171/job/154494698699) | green, [job](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50107319993/job/154494698890) |
| `26e54e9` | green, [job](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50115215235/job/154522443345) | green, [job](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50115215235/job/154522443931) | green, [job](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50115215169/job/154522442222) | **red**: three images, the torn read of finding 2, [job](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50115215180/job/154522442909) |
| `82d5766` | green, [job](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50121767676/job/154557678734) | green, [job](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50121767676/job/154557682773) | green, [job](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50121767207/job/154545505285) | **red**: the rulings-open image, the same cause, [job](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50121767364/job/154545503267) |
| `d4eff2b` | green, [job](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50130412546/job/154575905653) | green, [job](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50130412546/job/154575904940) | green, [job](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50130412227/job/154575906452) | **green**, six images, 294 tests OK and 24 skipped, [job](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50130412530/job/154575905018) |

The Renode job of `d4eff2b` runs the suite on six images (about 190 s each for the four with the motion settings, about 105 s for the two that refuse the enable); the tests that do not apply to an image skip (24 in all).
The ELF files it ran (SHA-256, built with CI's arm-none-eabi-gcc 13.2.1; the first two are the default Release and the test settings with the rulings open, equal to the local builds of the same flags):

| Image (flags) | SHA-256 |
|---|---|
| Release-Defaults (no test values, rulings open) | 7788fcacd18157f720173e5285feb856410321afcbef4ded2d86dcfa0d30efb3 |
| Release-Rulings-Open (`OAMR_BRINGUP_TEST_VALUES=1`) | 11768c7a812817b560b4da66ee403cf8787e6fb9eed2343bad085a5c93ccb2d7 |
| Release-Robot-921600 (test values, rulings approved) | b5e8506c07e8edec887cd503fe0b83c488d0e7a39eb87335d0b4bcd3b6256529 |
| Release (test values, rulings approved) | c79b7f26dee0fbf6b5e39fdeda885d419c63fda581e108ec75d1c0483360bac4 |
| Release-X3 (same flags) | d8bb12d2d82a4ff48dd9f2e92d7b3d4d78a0cf0192dac095fd8540d440b3fff8 |
| Release-Robot (same flags) | ca0ca2a764167d6169a370914c11198d712628dd7a240cc75be2871b622e4bd1 |

The jobs of `82d35b1` and the earlier commits of part A are in the earlier evidence. The red jobs are shown on purpose: the failure was in the test harness reading a half-made record, not in a motion or stop behaviour, and `d4eff2b` is the fix.

## What is not proven

Everything the model assumes: the drive's real answer time, its power-up state, what J3 does, whether a controlword sent while a read-back upload is in flight is answered, what disable voltage does to a moving robot
with real brakes; the wheel radius, the track, the counts per revolution and the acceleration and angular limits (test values only); the rulings. No test of this document says anything about wheels on the ground, brakes, or the regen resistor.
