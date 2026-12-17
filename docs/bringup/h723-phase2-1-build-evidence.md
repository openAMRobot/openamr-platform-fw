# H723 base controller, Phase 2 step 2.1: build, Renode and CI evidence

Build, host-test, Renode and CI evidence only. **Nothing has been flashed or powered.** What a Renode test proves and
what it does not is in docs/guides/renode-h723.md. Step 2.1 covers: the fractional clock for the 25 MHz source, the STOWED-only
correction of three documents, no DMA and no IDLE-flag use, the ring buffer and UART receive path behind one transport
adapter, Architecture E (7.17-K), the ADC rules, the Renode UART and ADC tests, and the proposal for the robot USART and the
Y32 input (not applied).

## Tools

| Item | Version |
|---|---|
| Cross compiler | Arm GNU Toolchain 13.2.rel1 (x86_64 Linux, tarball SHA-256 `6cd1bbc1d9ae57312bcd169ae283153a9572bd6a8e4eeae2fedfbc33b115fdbb`), arm-none-eabi-gcc 13.2.1 20231009 |
| Host compilers for the host tests | gcc 13.3.0 (the compiler of the CI runner image; a step-2.1 commit found that gcc 14 does not warn where gcc 13 does) and gcc 14.2.0 |
| CMake, Ninja | 3.31.6, 1.13.2 |
| Renode | 1.17.1 portable (SHA-256 `ac94177678f0ad8f76f0a95bb1b8ad666b448d9a71545b1a06c80b3a847f8d9c`); in CI the action `antmicro/renode-test-action` v6.1.0 builds Renode e91f8232b77f from source |
| Robot Framework | 6.1 |

## Commands

```
for d in tests/host/*/; do cmake -S $d -B build/host/$(basename $d) -G Ninja && \
  cmake --build build/host/$(basename $d) && ctest --test-dir build/host/$(basename $d); done
python3 -m unittest discover -s tools/renode -p 'test_*.py'   # board-vars generator
python3 tools/renode/check_h723_map.py                          # platform against RM0468
cd boards/stm32/OpenAMRobot && cmake --preset Release && cmake --build --preset Release
cd boards/stm32/OpenAMRobot && cmake --preset Release-X3 && cmake --build --preset Release-X3
# Renode (docs/guides/renode-h723.md): OAMR_ELF=<elf> [OAMR_HSE_SOURCE=X3_25MHZ] renode-test tests/renode/robot/oamr_boot.robot
```

Host tests build with `-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer` and
`-Wall -Wextra -Werror -Wconversion -Wshadow -Wstrict-prototypes -Wpedantic`. No existing test was weakened. Tests that
were removed with the feature they tested (Architecture E): `test_dry_contact`, the M threshold, A minus M and precharge
checks in `test_board_config`, the contact-input rows of `test_ioc_contract`, and the Renode test that drove the contact
inputs (replaced by the IMU INT1 EXTI test).

## State at the head of this step

| | Release (8 MHz ST-LINK MCO) | Release-X3 (25 MHz, fractional) |
|---|---|---|
| text / data / bss (bytes) | 28228 / 16 / 8136 | 28232 / 16 / 8136 |
| SHA-256 of the ELF | `990008d2f5526c0661ddbfdd443625fc05b1784e174df9ef7a0bfce14d476fb6` | `11fddb2779a8328124a88fc217bfd81ff088689174f415fd786241a15fb30f2e` |

The CI Renode job built the same two ELFs (same hashes) and ran the nine Robot tests on each; its step "The Robot output
names the ELF that was built" greps the hash into the Robot output.

Host tests at the head: `tests/host/common` 1 test, `tests/host/drive` 11, `tests/host/transport` 2 (`test_byte_ring`,
`test_uart_rx`), `tests/host/base_io` 13 (including `test_clock_config` twice, `test_ioc_contract`, `test_image_rules`): all pass
with gcc 13.3 and with gcc 14.2, with the sanitizers.

Robot tests (each passes on both images): Release Image Reaches The Main Loop At The Right Clock; Outputs Stay Inactive From
Reset Into The Main Loop; IWDG1 Runs With The 100 Millisecond Setting; No FDCAN Frame Is Sent At Boot; IMU INT1 Edges Are
Counted By EXTI; USART3 Bytes Reach The Receive Ring Buffer; A Burst Larger Than The Ring Is Counted And Never Overwrites Unread
Bytes; A Battery Voltage Set On The Model ADC Is Read Back Within One Code; PLL1 Fractional Divider Is Programmed In The RM0468
Order.

Core files unchanged: `git diff --stat 64b5848..HEAD -- firmware/drive_core firmware/common firmware/drive tests/host/common
tests/host/drive` is empty. No Renode-specific code or flag is in the firmware (the tests read symbols from the ELF and
use the model's own inputs).

## Each commit, built and tested on its own

Every commit was exported with `git archive` and built from scratch: host tests with gcc 13.3 and gcc 14.2, the two
cross-builds, the `tools/renode` unit tests and the Robot suite on both images.

| Commit | Host gcc 13 | Host gcc 14 | Release text/data/bss, SHA-256 prefix | Release-X3 SHA-256 prefix | Robot (both images) | CI `Host module tests` |
|---|---|---|---|---|---|---|
| 4bcbebe docs: STOWED only | pass (3 projects) | pass | 31128/16/7496, f1d96c61b0ec | 7803edae2657 | 5 tests x 2 pass | pass |
| 40f0916 ring buffer | **fail** (-Werror=type-limits in the new header) | pass | same | same | 5 x 2 pass | **fail** |
| f6d62c3 no DMA | **fail** (same) | pass | 28752/16/7256, 0708ef3795b3 | 11ddbf3e7e0c | 5 x 2 pass | **fail** |
| b1aee2e X3 fractional | **fail** (same) | pass | same, 0708ef3795b3 | f315d96891a0 | 6 x 2 pass | **fail** |
| 24bcdee Architecture E | **fail** (same) | pass | 27908/16/7072, 0fe2fd81dffd | 63a5e5c4d0a9 | 6 x 2 pass | **fail** |
| 35037b0 fix for gcc 13 | pass | pass | same | same | 6 x 2 pass | pass |
| a43419e UART receive, adapter | pass | pass | 28228/16/8136, 990008d2f552 | 11fddb2779a8 | 8 x 2 pass | pass |
| 10c4e23 ADC Renode test | pass | pass | same | same | 9 x 2 pass | pass |
| 4697531 robot USART and Y32 proposal | pass | pass | same | same | 9 x 2 pass | pass |

**Four commits (the ring buffer to Architecture E) were not green in the CI job `Host module tests`**: the ring-buffer
header, as written in 40f0916, trips `-Werror=type-limits` of gcc 13 (the CI runner's compiler) and the local check was
done with gcc 14 only. The job stops at the first failing project, so the base_io tests were not run by that job in
those commits. 35037b0 fixes the macro (same accepted sizes) and is green; all of the commits built, passed every other CI job
and passed the Robot tests, and the same checks pass on every commit with gcc 14. History cannot be rewritten on this branch
(fast-forward pushes only), so the red commits stay.

## CI (PR #97)

All jobs, per commit (one workflow run id per workflow; every job of the head commit succeeded):

| Commit | Renode boot tests | STM32H723 Release and Debug | Host module tests | host-tests | repository-quality | DCO |
|---|---|---|---|---|---|---|
| 4bcbebe | success (run 49850118891) | success (49850119010) | success (49850119154) | success | success | success |
| 40f0916 | success (49850980363) | success (49850980471) | **failure** (49850980494) | success | success | success |
| f6d62c3 | success (49851701913) | success (49851702007) | **failure** (49851701792) | success | success | success |
| b1aee2e | success (49854195344) | success (49854195867) | **failure** (49854195524) | success | success | success |
| 24bcdee | success (49856622568) | success (49856622366) | **failure** (49856622645) | success | success | success |
| 35037b0 | success (49857116111) | success (49857115857) | success (49857116045) | success | success | success |
| a43419e | success (49859857333) | success (49859857331) | success (49859857267) | success | success | success |
| 10c4e23 | success (49860978299) | success (49860977991) | success (49860977919) | success | success | success |
| 4697531 | success (49862446472) | success (49862446570) | success (49862446451) | success | success | success |

(Workflow runs: https://github.com/openAMRobot/openamr-platform-fw/actions/runs/<id>.) The Renode job of 4697531 built the two ELFs
of the table above (SHA-256 `990008d2...` and `11fddb27...`, equal to the local builds) and ran the nine Robot tests on each:
all OK.

## Negative controls (run locally, not part of CI)

| Control | Result |
|---|---|
| 25 MHz image on the 8 MHz platform | clock test, watchdog-rate test and PLL-order test fail |
| An image that does not enable the RXNE interrupt | the two USART3 tests fail |
| An image that scales the A reading with a Vref 100 mV too high | the ADC test fails (reads 20600 mV for 20000 mV) |
| `DMA_CIRCULAR`, `UART_IT_IDLE` and a `DMA1.*` key injected into the sources and the .ioc | the three test_image_rules tests fail |

## What is not proven

Everything in docs/guides/renode-h723.md, "What they do not prove". In particular: the PLL lock and jitter at a 5 MHz input in
fractional mode (DS13313 Rev 5 Table 39 gives the lock time for a sigma-delta input of 8 MHz or more and the jitter in
integer mode only), the effect of +0.64 ppm on the CAN bit rate, UART framing, noise and overrun on real wiring (the model
produces none; the handling is host-tested), the ADC front end, and the Y32 divider (a proposal).
