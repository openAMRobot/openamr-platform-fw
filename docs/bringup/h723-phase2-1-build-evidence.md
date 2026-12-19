# H723 base controller, Phase 2 step 2.1: build, Renode and CI evidence

Build, host-test, Renode and CI evidence only. **Nothing has been flashed or powered.** What a Renode test proves and
what it does not is in docs/guides/renode-h723.md. Step 2.1 covers: the fractional clock for the 25 MHz source (**DIVM 2,
DIVN 30, FRACN 5898**, a 12.5 MHz PLL input), the STOWED-only correction of three documents, no DMA and no IDLE-flag use,
the ring buffer and UART receive path behind one transport adapter, Architecture E (7.17-K), the ADC rules, the Renode UART
and ADC tests, **UART9 as the robot micro-ROS UART** (preset `Release-Robot`), and the **Y32 input on PC8** with its debouncer
(no stop logic: that is step 2.2). The decisions are in docs/hardware/stm32h723/y32-and-robot-uart-proposal.md.

## Tools

| Item | Version |
|---|---|
| Cross compiler | Arm GNU Toolchain 13.2.rel1 (x86_64 Linux, tarball SHA-256 `6cd1bbc1d9ae57312bcd169ae283153a9572bd6a8e4eeae2fedfbc33b115fdbb`), arm-none-eabi-gcc 13.2.1 20231009 (the CI version) |
| Host compilers for the host tests | gcc 13.3.0 (the compiler of the CI runner image, the one every result below counts for) and gcc 14.2.0 (extra) |
| CMake, Ninja | 3.31.6, 1.13.2 |
| Renode | 1.17.1 portable (SHA-256 `ac94177678f0ad8f76f0a95bb1b8ad666b448d9a71545b1a06c80b3a847f8d9c`); in CI the action `antmicro/renode-test-action` v6.1.0 builds Renode e91f8232b77f from source |
| Robot Framework | 6.1 |

## Commands

```
for d in tests/host/*/; do cmake -S $d -B build/host/$(basename $d) -G Ninja -DCMAKE_C_COMPILER=gcc-13 && \
  cmake --build build/host/$(basename $d) && ctest --test-dir build/host/$(basename $d); done
python3 -m unittest discover -s tools/renode -p 'test_*.py'   # board-vars generator
python3 tools/renode/check_h723_map.py                          # platform against RM0468
cd boards/stm32/OpenAMRobot && cmake --preset Release && cmake --build --preset Release
cd boards/stm32/OpenAMRobot && cmake --preset Release-X3 && cmake --build --preset Release-X3
cd boards/stm32/OpenAMRobot && cmake --preset Release-Robot && cmake --build --preset Release-Robot
# Renode (docs/guides/renode-h723.md):
#   OAMR_ELF=<elf> [OAMR_HSE_SOURCE=X3_25MHZ] [OAMR_MICROROS_UART=ROBOT] renode-test tests/renode/robot/oamr_boot.robot
```

Before each push the host tests (gcc 13.3 and 14.2, ASan and UBSan), the three cross-builds, the STM32 CI steps (Debug,
Release and Release-Robot builds, no warnings in project code, the DMA and memory checks, the FDCAN check, the CI tool tests),
the `tools/renode` unit tests, the map check and the Robot suite on every image were run in the sandbox and passed.

Host tests build with `-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer` and
`-Wall -Wextra -Werror -Wconversion -Wshadow -Wstrict-prototypes -Wpedantic`. No existing test was weakened. Tests that
were removed with the feature they tested (Architecture E): `test_dry_contact`, the M threshold, A minus M and precharge
checks in `test_board_config`, the contact-input rows of `test_ioc_contract`, and the Renode test that drove the contact
inputs (replaced by the IMU INT1 EXTI test and the Y32 tests).

## The history rewrite (one time, approved by the owner)

Four commits of the earlier chain (the ring buffer to Architecture E) were red in the CI job `Host module tests`: the
ring-buffer header, as first written, tripped `-Werror=type-limits` of gcc 13 (the CI runner's compiler) while the local
check had used gcc 14 only (the red runs were 49850980494, 49851701792, 49854195524 and 49856622645). The fix commit (35037b0) was folded into the ring-buffer commit and the later commits were
rebuilt on it. The tree of the rewritten head f912cad is **identical** to the tree of the old head 3dc8d47
(`dc40df9b58477cd158e1933f9ffc4fb44909981d`, compared with `git rev-parse <commit>^{tree}` on both heads). The remote ref was updated once with force
(old 3dc8d47 to 4697998, parent 4bcbebe, which is unchanged) and every later commit was pushed as a fast-forward, one by one.

| Old | New | Subject |
|---|---|---|
| 4bcbebe | 4bcbebe (unchanged) | docs: STOWED only |
| 40f0916 + 35037b0 | **4697998** | ring buffer (with the gcc 13 fix) |
| f6d62c3 | **901f725** | no DMA |
| b1aee2e | **5400b6a** | X3 fractional (M5 N76 FRACN6554, superseded below) |
| 24bcdee | **2753b0e** | Architecture E |
| a43419e | **a067ec4** | UART receive, adapter |
| 10c4e23 | **3afd5b3** | ADC Renode test |
| 4697531 | **11e0898** | proposal of the robot USART and Y32 |
| 3dc8d47 | **f912cad** | evidence |
| (35037b0) | folded into 4697998 | gcc 13 fix |

Full SHAs: 4697998e33458fcf8c475f08c115b255500ea94a, 901f7258db28c679eb212f97dd4efa525c4424b6,
5400b6a359bb3df920f5e1740592a126ffcb88da, 2753b0ea07452312e4d436eb8c39f2abe5f9af16, a067ec486726f2d97d480c0e4a7f7b2b88d58788,
3afd5b32b10759138d44ef4ac2683dd04cd8b070, 11e0898999f6744c5fa942e82d6bc240efa7a302, f912cad627eadefaf00d47d1786653cdfcbe5856.

## State at the head of this step

| | Release (8 MHz ST-LINK MCO, USART3) | Release-X3 (25 MHz, fractional) | Release-Robot (UART9) |
|---|---|---|---|
| text / data / bss (bytes) | 28992 / 16 / 8328 | 28996 / 16 / 8328 | 28992 / 16 / 8328 |
| SHA-256 of the ELF | `f8c9747d884b28716c8ac727d7f4544a156a4b84f58ec1c95162e73a6f9443bc` | `3c14907ac87a299f2aaf14f07a8a2e40ccd72890c57f10abcbbf6e974c356acf` | `929056cc6ca04af9aba0b30a7f02ed5e109dc14c2cf3ac093f35f7d30509a2c3` |

The CI Renode job built the same three ELFs (same hashes, the step output of run 49944809834 prints them and the step
"The Robot output names the ELF that was built" greps each hash into the Robot output) and ran the twelve Robot tests on each: 36 of 36 OK.
The firmware sources have not changed since f48732e; d943bdf and later commits are documents.

Host tests at the head: `tests/host/common` 1 test, `tests/host/drive` 11, `tests/host/transport` 2 (`test_byte_ring`,
`test_uart_rx`), `tests/host/base_io` 15 (including `test_clock_config` twice, `test_board_config` and `test_ioc_contract`
each twice (default and robot build), `test_image_rules`): all pass with gcc 13.3 and with gcc 14.2, with the sanitizers.

Robot tests (each passes on all three images): Release Image Reaches The Main Loop At The Right Clock; Outputs Stay Inactive From
Reset Into The Main Loop; IWDG1 Runs With The 100 Millisecond Setting; No FDCAN Frame Is Sent At Boot; IMU INT1 Edges Are
Counted By EXTI; Y32 Starts Unknown, Settles To The Level After The Debounce Time, And A Glitch Is Ignored; A Y32 Pin That Nobody
Drives Reads Low In The Model; Bytes Written Into The Selected UART Reach The Receive Ring Buffer; The Other UART Has No Receive Path
In This Image; A Burst Larger Than The Ring Is Counted And Never Overwrites Unread Bytes; A Battery Voltage Set On The Model ADC Is
Read Back Within One Code; PLL1 Fractional Divider Is Programmed In The RM0468 Order.

Core files unchanged: `git diff --stat 64b5848..HEAD -- firmware/drive_core firmware/common firmware/drive tests/host/common
tests/host/drive` is empty. No Renode-specific code or flag is in the firmware (the tests read symbols from the ELF and
use the model's own inputs).

**Correction of two commit messages.** The messages of 8d95d08 and f48732e say "Robot 11/11" and "Robot 13/13 on each of the three
images". The suite has 10 tests at 8d95d08 and 12 at f48732e (the CI logs and the table below are right); history cannot be
rewritten again.

## Each commit, built and tested on its own

Every commit was exported with `git archive` and built from scratch: host tests with gcc 13.3 and gcc 14.2, the cross-builds, the
`tools/renode` unit tests and the Robot suite on every image that the commit has. (The first nine rows were run on the rewritten
commits before they were pushed; their trees are the pushed trees.) Robot counts are tests x images.

| Commit | Host gcc 13 | Host gcc 14 | Release text/data/bss, SHA-256 prefix | Release-X3 prefix | Release-Robot | Robot |
|---|---|---|---|---|---|---|
| 4bcbebe docs: STOWED only | pass (3 projects) | pass | 31128/16/7496, f1d96c61b0ec | 7803edae2657 | | 5 x 2 |
| 4697998 ring buffer | pass | pass | same | same | | 5 x 2 |
| 901f725 no DMA | pass | pass | 28752/16/7256, 0708ef3795b3 | 11ddbf3e7e0c | | 5 x 2 |
| 5400b6a X3 fractional M5 N76 | pass | pass | same, 0708ef3795b3 | f315d96891a0 | | 6 x 2 |
| 2753b0e Architecture E | pass | pass | 27908/16/7072, 0fe2fd81dffd | 63a5e5c4d0a9 | | 6 x 2 |
| a067ec4 UART receive, adapter | pass | pass | 28228/16/8136, 990008d2f552 | 11fddb2779a8 | | 8 x 2 |
| 3afd5b3 ADC Renode test | pass | pass | same | same | | 9 x 2 |
| 11e0898 proposal | pass | pass | same | same | | 9 x 2 |
| f912cad evidence | pass | pass | same | same | | 9 x 2 |
| 6708af4 X3 M2 N30 FRACN5898 | pass | pass | same, 990008d2f552 | 28232/16/8136, e07ed1ca5229 | | 9 x 2 |
| 8d95d08 UART9 robot transport | pass | pass | 28456/16/8280, de286ab11624 | ed49f130c56d | 4355eff08ad8 | 10 x 3 |
| f48732e Y32 input | pass | pass | 28992/16/8328, f8c9747d884b | 3c14907ac87a | 929056cc6ca0 | 12 x 3 |
| d943bdf docs | pass | pass | same | same | same | 12 x 3 |

The STM32 CI steps (Debug, Release, Release-Robot) were also run on the last four commits: all pass, no warning in project
code. The commits of the old chain are no longer reachable from the branch; the table above replaces their records.

## CI (PR #97)

Every job of every commit below is green, except the two noted. One workflow run id per workflow (`Firmware STM32H723 Renode
boot tests`, `Firmware STM32H723 build`, `Firmware host modules`, `Firmware host tests`, `Repository quality`); DCO is a check run:

| Commit | Renode boot tests | STM32H723 Release and Debug | Host module tests | host-tests | repository-quality | DCO |
|---|---|---|---|---|---|---|
| 4bcbebe | success (49850118891) | success (49850119010) | success (49850119154) | success (49850118836) | success (49850119594) | success |
| 4697998 | success (49940191020) | success (49940190841) | success (49940190917) | success (49940190881) | success (49940191527) | success |
| 901f725 | success (49940228843) | success (49940228819) | success (49940228832) | success (49940228821) | success (49940229289) | success |
| 5400b6a | success (49940255739) | success (49940255743) | success (49940255750) | success (49940255740) | success (49940256290) | success |
| 2753b0e | success (49940329555) | success (49940329624) | success (49940329445) | success (49940329577) | success (49940331046) | success |
| a067ec4 | success (49940383872) | success (49940383668) | success (49940383821) | success (49940383714) | success (49940384257) | success |
| 3afd5b3 | **no run** | **no run** | **no run** | **no run** | **no run** | success |
| 11e0898 | **no run** | **no run** | **no run** | **no run** | **no run** | success |
| f912cad | success (49940428615) | success (49940428616) | success (49940428806) | success (49940428797) | success (49940429390) | success |
| 6708af4 | success (49941046183) | success (49941046135) | success (49941045999) | success (49941046030) | success (49941046534) | success |
| 8d95d08 | success (49943248051) | success (49943247986) | success (49943248013) | success (49943247997) | success (49943248820) | success |
| f48732e | success (49944809834) | success (49944809837) | success (49944810055) | success (49944809869) | success (49944810938) | success |
| d943bdf | success (49945875164) | success (49945875062) | success (49945875111) | success (49945875058) | success (49945875546) | success |

(Workflow runs: https://github.com/openAMRobot/openamr-platform-fw/actions/runs/<id>.) **3afd5b3 and 11e0898 got no workflow
run**: the eight commits of the rewrite were pushed within seconds of each other and GitHub started runs for six of them. Their
trees are identical to the trees of the old commits 10c4e23 (`8ff9836f...`) and 4697531 (`175ac244...`), whose CI had every job green
(Renode 49860978299 and 49862446472, Host module tests 49860977919 and 49862446451); both are local-tested above.

The Renode job of f48732e (run 49944809834) printed the SHA-256 of each ELF it ran and ran the suite on three images, 12 tests each, 36 of 36 OK:

| Image | ELF SHA-256 (CI) | micro-ROS UART (from the firmware's header) |
|---|---|---|
| Release | f8c9747d884b28716c8ac727d7f4544a156a4b84f58ec1c95162e73a6f9443bc | USART3 |
| Release-X3 | 3c14907ac87a299f2aaf14f07a8a2e40ccd72890c57f10abcbbf6e974c356acf | USART3 |
| Release-Robot | 929056cc6ca04af9aba0b30a7f02ed5e109dc14c2cf3ac093f35f7d30509a2c3 | UART9 |

They equal the local builds.

## Negative controls (run locally, not part of CI)

| Control | Result |
|---|---|
| 25 MHz image on the 8 MHz platform | clock test, watchdog-rate test and PLL-order test fail |
| An image that does not enable the RXNE interrupt | the UART tests fail |
| An image that scales the A reading with a Vref 100 mV too high | the ADC test fails (reads 20600 mV for 20000 mV) |
| `DMA_CIRCULAR`, `UART_IT_IDLE` and a `DMA1.*` key injected into the sources and the .ioc | the three test_image_rules tests fail |
| The Release-Robot image tested as if the build had selected USART3 | the byte test, the other-UART test and the burst test fail |
| The default image tested as if the build had selected UART9 | the same three fail |
| An image whose loop never polls the Y32 debouncer | both Y32 tests fail (the state stays unknown) |

## What is not proven

Everything in docs/guides/renode-h723.md, "What they do not prove". In particular: the PLL lock and jitter in fractional mode at a
12.5 MHz input (DS13313 Rev 5 Table 39 gives the lock time for a sigma-delta input of 8 MHz or more, which the setting meets, and the jitter in integer
mode only), the effect of -0.96 ppm on the CAN bit rate, UART framing, noise and overrun on real wiring (the model produces none; the
handling is host-tested), the UART9 clock enable (Renode's RCC model has no alias for UART9), the voltage of the Jetson's J8
header, the ADC front end, the Y32 divider levels, the Y32 high voltage under load (the 5 V maximum internal drop of the PNOZ s3),
the bonding of the SD-50B minus rail, and a floating Y32 input (Renode cannot model one). The Y32 stop logic does not exist yet.
