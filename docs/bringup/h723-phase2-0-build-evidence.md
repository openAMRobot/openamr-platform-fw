# H723 base controller, Phase 2 step 2.0: build, Renode and CI evidence

> **Historical record.** The signal names, test names and commit subjects below are those of the commits at the time. Architecture E (7.17-K) later removed the contact inputs, the M input and the contactor parameters and renamed PG0 and PG1; the present pins are in docs/hardware/stm32h723/phase2-pins.md.

Build, host-test, Renode and CI evidence only. **Nothing has been flashed or powered**, and the Renode
model is not hardware evidence (docs/guides/renode-h723.md says what it does and does not prove).

## Identity

- Branch / source commit of the image: `feat/h723-phase2` / `364eb40eb8272ca99847f5e725ae73a873506bbe` (draft PR #97, stacked on #96
  and #95). Base: PR #96 head `7503b9ecdfc238974909aac0ff7b427662b3ce3a`. The image is the same from `e75ff4b` on; the
  commits after it change tests, workflow and docs, plus a comment in `oamr_board_config.h`.
- Core files changed: none. `git diff --stat 64b5848..HEAD -- firmware/drive_core firmware/common firmware/drive tests/host/common tests/host/drive`
  prints nothing (PR #95 head `64b5848`).
- Toolchain: Arm GNU Toolchain 13.2.rel1 (Build arm-13.7), `arm-none-eabi-gcc 13.2.1 20231009`, SHA-256 of the x86_64 Linux
  tarball `6cd1bbc1d9ae57312bcd169ae283153a9572bd6a8e4eeae2fedfbc33b115fdbb`; the same tarball builds the image in CI
  (`firmware-renode-h723.yml` checks the hash). Host: gcc 14.2.0 (Debian 14.2.0-19), CMake 3.31.6, Ninja 1.13.2, Python 3.13.
- Renode 1.17.1: locally the portable build (tarball SHA-256 `ac94177678f0ad8f76f0a95bb1b8ad666b448d9a71545b1a06c80b3a847f8d9c`, build
  1.17.1+20261123gite91f8232b); in CI the source build of commit `e91f8232b77f0b73d8f0804da6d2b231be4af046` (tag v1.17.1) by
  antmicro/renode-test-action `dbc7b9d4a8aeb4a714be9b5421849bdf8702789d` (v6.1.0).
- Build: `cd boards/stm32/OpenAMRobot && cmake --preset <Release|Release-X3|Debug> && cmake --build --preset <same>`.

## Flags

Release, project code (`App/`, warnings as errors there): `-DSTM32H723xx -DUSE_HAL_DRIVER -DUSE_PWR_LDO_SUPPLY` (Release-X3 adds
`-DOAMR_HSE_SOURCE=OAMR_HSE_SOURCE_X3_25MHZ`, Debug adds `-DDEBUG`), `-mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -Wall
-fdata-sections -ffunction-sections -fstack-usage -Os -g0 -std=gnu11` and `-Wall -Wextra -Werror` for `App/`; Debug uses `-O0 -g3`.
Link: `-T STM32H723xG_flash.ld --specs=nano.specs -Wl,--gc-sections -Wl,--print-memory-usage`. Warnings: 0 (Release and Debug).

## Image

| | Phase 1 head 7503b9e (Release) | Release | Release-X3 | Debug |
|---|---|---|---|---|
| text / data / bss | 31072 / 16 / 7480 | 31128 / 16 / 7496 | 31132 / 16 / 7496 | 64620 / 16 / 7512 |
| flash used | 31088 B | 31144 B | 31148 B | |

The Release image grew by 56 bytes over Phase 1: the EXTI callback (`HAL_GPIO_EXTI_Callback`, which the vendored HAL calls and
the counters were missing) and the clock macros; Release-X3 differs from Release by 4 bytes (the constants). The
build with the clock option only (commit `fe41239`) is byte-identical to Phase 1:
`c60c26aeeb271c3f13c7b33067f2dd3f87fb12b08e01a6e39c81edb8d3cf8370`.

SHA-256 (source `364eb40`):

| File | Release | Release-X3 | Debug |
|---|---|---|---|
| `OpenAMRobot.elf` | `f1d96c61b0ec7473dc5150835afbbf75212a3efb451b3e3fb6b2f332bae89c62` | `7803edae2657a75782240eecac5a7086482cefda7ff878e4d9eafcc16e314df3` | `0d506096a38557dadb5bfb8a153ed423bcbd97e93d8f96257f4a52dedf2fc561` |
| `OpenAMRobot.bin` | `7cc1141cbe1c4ca084a210da28002263870e89b1e036cf903017b94e76de27d5` | `6081ac3b74205371c0cd38cedf46de73ab08244eb9890f4992e966c4e729e672` | `070db0d23e7686700c1e682a633db17dd9d900f9ea1f2dd18f896a04677939fd` |
| `OpenAMRobot.hex` | `c326ab4c9feb42f53f6bb60206c32168b2b75aeb26c2f96eb5a69ea731070cbc` | `af29d92858bfc7acc32268108d4ac2961bd06eb81790245a678cab23a2908b5f` | `7dab90b2bfda067fa53b91e8d4834f42f990b3ceaf79792fe19d4cd44fcbfdf8` |

The Release and Release-X3 ELF hashes built in the sandbox and by the CI job (Ubuntu 24.04 runner, same toolchain
tarball) are equal. The Debug ELF contains the build directory (`-g3`).

## Renode (the exact Release ELF)

CI run `https://github.com/openAMRobot/openamr-platform-fw/actions/runs/49766632631` (job 153314613749, success), on the commit
`364eb40`: the job built both ELFs, Renode ran `tests/renode/robot/oamr_boot.robot` on each, and a step checked that the SHA-256
of the built file is in `robot_output.xml`. The Robot console printed:

| Run | ELF SHA-256 that Renode ran | HSE source | Tests |
|---|---|---|---|
| Release | `f1d96c61b0ec7473dc5150835afbbf75212a3efb451b3e3fb6b2f332bae89c62` | STLINK_MCO_8MHZ, 8 MHz | 5 of 5 OK |
| Release-X3 | `7803edae2657a75782240eecac5a7086482cefda7ff878e4d9eafcc16e314df3` | X3_25MHZ, 25 MHz | 5 of 5 OK |

Tests (both runs): Release Image Reaches The Main Loop At The Right Clock; Outputs Stay Inactive From Reset Into The Main
Loop; IWDG1 Runs With The 100 Millisecond Setting; No FDCAN Frame Is Sent At Boot; Stop And Reset Inputs Are Unknown Then
Debounced. The artifact `renode-h723-boot` holds both ELFs, their SHA-256, `robot_output.xml`, `log.html`, `report.html`.

Locally (portable Renode 1.17.1, same ELFs): the same 5 of 5 for both. Negative controls, each an image from the same tree
with one change, run through the same suite: the 25 MHz image on the 8 MHz platform fails "Release Image Reaches The Main Loop
At The Right Clock" (HAL tick not 1 ms) and the watchdog test (tick rate); an image that sets PG0 and clears it again fails
"Outputs Stay Inactive" (CYCLE_OUT went high) and the watchdog test (its PG0/PG1 check); an image that starts FDCAN1 and
queues a frame fails "No FDCAN Frame Is Sent At Boot" (can1mon saw a frame at boot). Before the EXTI fix the input test
failed because `edge_count` was not in the image.

## Host tests (ASan + UBSan)

`cmake -S tests/host/<name> -B <build> -G Ninja`, `cmake --build`, `ctest`. Compile lines carry
`-std=c11 -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer -Wall -Wextra -Werror -Wconversion -Wshadow
-Wstrict-prototypes -Wpedantic` (`base_io`); the X3 clock test adds `-DOAMR_HSE_SOURCE=OAMR_HSE_SOURCE_X3_25MHZ`.

| Project | Result |
|---|---|
| `tests/host/common` | 1 of 1 pass |
| `tests/host/drive` | 11 of 11 pass (unchanged) |
| `tests/host/base_io` | 13 of 13 pass: the 11 of Phase 1 and two new, `test_clock_config` and `test_clock_config_x3` (5 tests, 54 checks each); `test_ioc_contract` 16 tests, 277 checks (was 264) |
| `python3 -m unittest discover -s tests` | OK |
| `tools/ci` unit tests | 67 OK |
| `tools/renode` unit tests | 10 OK (`gen_board_vars` 6, `check_h723_map` 4); `check_h723_map.py` agrees with RM0468 |

The checks in `test_ioc_contract` that compared literal PLL numbers in `main.c` were replaced, not removed: the numbers are
checked against the .ioc through the header, and `main.c` is checked to use the header's names.

## Every commit builds and passes its host tests

For each commit from 7503b9e (exclusive) to `364eb40`, a fresh archive built `tests/host/common`, `drive` and `base_io` with the
sanitizers (all pass) and the Release preset (0 warnings):

| Commit | Subject | common | drive | base_io | Release elf (first 12) |
|---|---|---|---|---|---|
| fe41239 | feat(board): make the HSE source a build option in one clock configuration header | 1/1 | 11/11 | 13/13 | c60c26aeeb27 |
| e75ff4b | fix(board): count EXTI edges with the callback that the vendored HAL calls | 1/1 | 11/11 | 13/13 | f1d96c61b0ec |
| d25a191 | test(renode): add the STM32H723 platform for Renode 1.17.1 and the Release boot tests | 1/1 | 11/11 | 13/13 | f1d96c61b0ec |
| 1304136 | ci(stm32): run the Renode boot tests on the Release ELF built in the same job | 1/1 | 11/11 | 13/13 | f1d96c61b0ec |
| 364eb40 | docs(h723): Renode guide, first power-up checklist, option-byte check, clock links | 1/1 | 11/11 | 13/13 | f1d96c61b0ec |

## CI on 364eb40

Run URLs `https://github.com/openAMRobot/openamr-platform-fw/actions/runs/<id>`: Firmware STM32H723 Renode boot tests 49766632631,
Firmware STM32H723 build 49766632416 (Debug and Release), Firmware host modules 49766632632, Firmware host tests
49766632163, Repository quality 49766633703. All jobs succeeded (the reusable "quality/test" job is skipped), and DCO passed.

## Not verified

Any hardware property; that a 25 MHz crystal oscillates or that the PLL locks at a 1 MHz input; the model's RCC_RSR (no
reset cause after a watchdog reset); the CAN bit timing; ADC values; the real LSI period. The data sheet gap of the 25 MHz
option (PLL input 1 MHz against 2 MHz minimum in DS13313 Table 39) is an open decision (TODO(Evans)).
