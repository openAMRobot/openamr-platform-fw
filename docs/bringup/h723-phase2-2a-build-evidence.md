# H723 base controller, Phase 2 step 2.2 part A: build, Renode and CI evidence

Part A of step 2.2: the ZLAC8015D path on CAN1 up to "configured, disabled" (no motion, no enable, no store). What the firmware does is in
[zlac-drive-path](../hardware/stm32h723/zlac-drive-path.md); the model it was run against is in [renode-h723](../guides/renode-h723.md).
Part B (enable rules, watchdogs, limits, odometry, the Y32 stop) is **not started**.

## Tools

| Tool | Version |
|---|---|
| arm-none-eabi-gcc | Arm GNU Toolchain 13.2.rel1 (Build arm-13.7), 13.2.1 20231009; tarball SHA-256 6cd1bbc1d9ae57312bcd169ae283153a9572bd6a8e4eeae2fedfbc33b115fdbb (the one of step 2.1 and of the Renode workflow) |
| host gcc | 13.3.0 (the compiler of the CI runners), AddressSanitizer and UndefinedBehaviorSanitizer on |
| CMake / Ninja | 3.31.6 / 1.12.1 |
| Renode | 1.17.1 portable (the CI action builds the revision e91f8232), Robot Framework 6.1.1 |

## The commits of part A (remote SHAs)

| Commit | Content |
|---|---|
| `7c525fa` | Y32 behind an optocoupler (PC8 inverted, pull-ups), the micro-ROS baud as a build setting, the link-load estimate |
| `d705aa9` | core: `oamr_zlac_config_t.extra_pins` (additive, opt-in) |
| `9cf00fb` | core: validation of PENDING and REPORT extra entries, no replacement of a pinned COMPARE entry, no repeated key |
| `7bcc6b6` | the FDCAN1 port, the boot configuration, the named faults, the boot record, the build settings, the first Robot tests |
| `c009bb7` | the ZLAC8015D model, the Robot tests of the boot path, the drive-restart fault, the commissioning store function, docs |
| this commit | this document |

## Local results (before each push)

Host tests (gcc 13.3.0 with ASan and UBSan, `tests/host/*`, all four projects): common 1 of 1, drive 13 of 13 (`test_board_drive_cfg` 13 tests,
250 checks; `test_zlac_extra_pins` 6 tests, 42 checks; `test_zlac_config_seq` 16 tests, 167 checks; `test_zlac_backend` 17 tests, 3697 checks, the
last two unchanged), transport 2 of 2, base_io 15 of 15 (`test_image_rules` 7 tests, 79 checks). `tools/renode` unit tests 12, `tools/ci` unit tests 67,
`check_fdcan_config.py`, the DMA placement and the memory policy checks on every image: all pass, no compiler warning in project code.

Images, arm-none-eabi-gcc 13.2.1 (text, data, bss, SHA-256; the same files Renode ran):

| Preset | text | data | bss | SHA-256 |
|---|---|---|---|---|
| Release | 44184 | 16 | 13768 | abe00e39d58163b09a9b263389a47649609505cf29455160f78263458853bdd1 |
| Release-X3 | 44192 | 16 | 13768 | 54d43c59c0c47823f01dd0e99aa9a44dffbf0f43860cd9d762d50af7d0904bf0 |
| Release-Robot | 44184 | 16 | 13768 | c05bed8456ff322030066c5102e7dba3b3e74b8a67ccd1322e23203234cbdc7e |
| Release-Robot-921600 (defaults) | 44260 | 16 | 13768 | e677d2dcb5e5264e3c53a70d618b62904bb67150a160baf7c2bd61599cb13401 |
| Release-Robot-921600 with `-DOAMR_ZLAC_COMM_LOSS_MS=200 -DOAMR_ZLAC_REGEN_3_DV=300 -DOAMR_ZLAC_REGEN_4_DV=295` (the image CI builds and tests) | 44260 | 16 | 13768 | 66f5e891eabc2df9cd71f808df7a67fadd4cbdfd3a5c7b79c09103eb0cfe9043 |

Robot suite `tests/renode/robot/oamr_boot.robot` on each of the Release, Release-X3, Release-Robot and the 921600 image with the non-default ZLAC settings: 30 of
30 tests pass on each (the ELFs above; the run prints and records their SHA-256). The 30 tests: Release Image Reaches The Main Loop At The Right Clock;
Outputs Stay Inactive From Reset Into The Main Loop; IWDG1 Runs With The 100 Millisecond Setting; Only FDCAN1 Is Active At Boot; The Drive Boot Record Holds The
Settings In Use; A Drive That Does Not Answer Is Named And Never Enabled; Boot Reaches Configured And Disabled With The Expected SDO Sequence; A Normal Boot Never
Writes 2010h; Wrong Value Of A Read-Back Object Keeps The Drive Disabled (five rows); Wrong Value Of A Written Object Is Written And Read Back; An SDO Abort Keeps
The Drive Disabled; An SDO Abort Of A Write Keeps The Drive Disabled; A Write That The Drive Does Not Keep Keeps It Disabled; An Object That Is Never Answered Keeps
The Drive Disabled; A Drive That Powers Up In Pre-Operational Is Configured; A Drive Whose Heartbeat Cannot Confirm Pre-Operational Is Refused (two rows); A Drive
That Restarts During The Boot Configuration Is Configured Again; A Drive That Restarts After The Configuration Is A Named Fault; The ZLAC Model Follows CiA 402 And
The Velocity PDO; ZLAC Heartbeat Loss Is Detected After Three Missed Periods; IMU INT1 Edges Are Counted By EXTI; the three Y32 tests; the four UART tests; the ADC test;
PLL1 Fractional Divider Is Programmed In The RM0468 Order.

Measured in those runs: the boot of a factory model writes exactly 21 objects (the PDO map, 2000h, 2027h:03, 2027h:04), each verified, and reaches
"configured, disabled" with no write to 2010h and no controlword; the heartbeat loss is detected **302 ms** after the last heartbeat (three periods of
100 ms; not lost at 290 ms).

## Negative controls (local, not part of CI)

| Control | Result |
|---|---|
| the 921600 image with 200 ms and 300/295 tested against the default expectations (no `OAMR_ZLAC_*` variables given to the test) | "The Drive Boot Record Holds The Settings In Use" fails: `comm_loss_ms: 200 != 250`, so a CMake setting that does not match fails the test |
| a Release image that calls `board_drive_commissioning_store(1)` once when configured (this function was removed after part A: there is no firmware path to 2010h) | "A Normal Boot Never Writes 2010h" fails (`1 != 0`: the model counted the write); the sequence test fails too (the drive's answer to the store disturbs the read-back); in the normal image neither the function nor its counter is in the ELF |
| an out-of-range `OAMR_ZLAC_COMM_LOSS_MS` (199, 400), `OAMR_ZLAC_REGEN_3_DV` / `_4_DV` (100, 999, `28v`) | CMake refuses them; with the CMake check bypassed (the macro given directly to the compiler) `oamr_drive_config.h` stops with `#error` |
| host tests of the board list: a wrong read-only object, a read abort, a write abort, a write not kept, a silent drive, a lost heartbeat at three periods, a drive restart, a slow heartbeat before the configuration | each names the expected fault (`test_board_drive_cfg`) |

## Core diff against the step 2.1 base (64b5848)

`git diff 64b5848 --stat -- firmware/drive_core firmware/common firmware/drive tests/host/common tests/host/drive`: five files, 1087 insertions, no deletion:
`zlac_backend.h` +12, `zlac_backend.c` +46, `tests/host/drive/CMakeLists.txt` +32, `test_zlac_extra_pins.c` +400 (new), `test_board_drive_cfg.c` +597 (new; the board's
list against a simulated drive). `firmware/canopen` is unchanged. The 11 existing drive tests and the pinned table are unchanged and pass. The reason of the two core
commits is in their messages and in zlac-drive-path.md section 10.

## CI (PR #97)

| Commit | Jobs |
|---|---|
| `7c525fa` | all success: [STM32H723 Release](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/49974018539/job/154038933419), [STM32H723 Debug](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/49974018539/job/154038933825), [Host module tests](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/49974018568/job/154038933450), [host-tests](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/49974018734/job/154038933569), [Renode boot tests](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/49974018657/job/154038933457), [repository-quality](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/49974019342/job/154038936320), [DCO](https://github.com/openAMRobot/openamr-platform-fw/runs/154038908094) |
| `d705aa9` | all success: [Release](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/49974339304/job/154039971000), [Debug](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/49974339304/job/154039971335), [Host module tests](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/49974339349/job/154039971145), [host-tests](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/49974339407/job/154039970980), [Renode](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/49974339421/job/154039971303), [repository-quality](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/49974339711/job/154039972217), [DCO](https://github.com/openAMRobot/openamr-platform-fw/runs/154039948158) |
| `9cf00fb` | all success: [Release](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50028575181/job/154220110142), [Debug](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50028575181/job/154220110436), [Host module tests](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50028575124/job/154220109625), [host-tests](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50028575106/job/154220109970), [Renode](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50028575248/job/154220110264), [repository-quality](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50028575967/job/154220113132), [DCO](https://github.com/openAMRobot/openamr-platform-fw/runs/154220072549) |
| `7bcc6b6` | all success: [Release](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50033715649/job/154237798368), [Debug](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50033715649/job/154237797795), [Host module tests](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50033715215/job/154237796944), [host-tests](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50033715256/job/154237795625), [Renode](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50033715466/job/154237795879), [repository-quality](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50033716132/job/154237799186), [DCO](https://github.com/openAMRobot/openamr-platform-fw/runs/154237771701) |
| `c009bb7` | all success: [Release](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50045867498/job/154279620423), [Debug](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50045867498/job/154279620072), [Host module tests](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50045867450/job/154279620043), [host-tests](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50045867425/job/154279619943), [Renode](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50045867495/job/154279620200) (4 images, 30 tests each, 120 passed), [repository-quality](https://github.com/openAMRobot/openamr-platform-fw/actions/runs/50045868320/job/154279622244), [DCO](https://github.com/openAMRobot/openamr-platform-fw/runs/154279587555) |

The Renode job of `7bcc6b6` ran ELFs whose SHA-256 are the ones built locally for that commit (Release a0558b3d..., X3 675e6cdd..., Robot 856f14a9...,
Robot-921600 with the ZLAC settings 7343e835...), per the "Robot ran ELF" lines of its log. The Renode job of `c009bb7` ran the four ELFs of the table above: Release abe00e39..., Release-X3 54d43c59..., Release-Robot c05bed84..., Release-Robot-921600 with the ZLAC settings 66f5e891... (the "Robot ran ELF" lines of its log), each equal to the local build.

The skipped job `repository-quality / quality/test` is skipped in every run of part A.

## What is not proven

Everything the model assumes (docs/guides/renode-h723.md): the drive's real object sizes, power-up state and heartbeat, answer latency, the behaviour of 2000h, the effect
of a write of 2010h; the bus load of the read-back poll (a model figure); any value of a real drive. The placeholders of the J3, X0 and emergency-stop objects are
not rulings. No test of this document says anything about wheels, brakes or the regen resistor.
