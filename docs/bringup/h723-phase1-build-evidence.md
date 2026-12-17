# H723 base port, Phase 1: build and test evidence

> **Historical record.** The signal names, test names and commit subjects below are those of the commits at the time. Architecture E (7.17-K) later removed the contact inputs, the M input and the contactor parameters and renamed PG0 and PG1; the present pins are in docs/hardware/stm32h723/phase2-pins.md.

**Build and host-test evidence only. Nothing has been flashed or powered.** Host tests and
compilation do not prove pin, timing, watchdog or reset behaviour on hardware. The bench steps are in
[h723-first-power-up-checklist](h723-first-power-up-checklist.md).

This record covers the whole branch after the final Phase 1 round (watchdog boot and run periods,
Ethernet not initialised, contact sense decided, 12-bit ADC, A - M and precharge parameters,
checklists). It replaces the earlier records.

## Identity

- UTC date: 16 Dec 2026 (Composio remote sandbox, x86_64 Debian 13)
- Branch / source commit of the image: `feat/h723-base-port` /
  `1bd2e11939605684116cd5b58f4726a79a5d51ab`. Base: draft PR #95 head
  `64b584828cb39a0a5db1bdf279b4bc0372979b55`. A later commit that changes only `docs/` leaves the
  image unchanged (this record is such a commit); any other change needs a rebuild and a new hash.
- Files changed outside `docs/` since `64b5848`: 71 files, 27595 insertions, 50 deletions (18624 of the
  insertions are the vendor HAL ADC driver). Source manifest (same method as the PR #95 record, stated
  exactly): `git diff --raw --no-renames 64b5848 1bd2e11 -- . ':!docs' | sort | sha256sum` =
  `04c044fa5288603bc1ab397190592325909345fe77ae8f29a97e23422bd3a2de`
- Core files changed: none. `git diff --stat 64b5848..HEAD -- firmware/drive_core firmware/common firmware/drive tests/host/common tests/host/drive` is empty.
- History: the commit that added the output pull-down hook was squashed into the Step 2 commit that
  makes its board tables compile (approved by the owner, nothing was pushed), so that every commit
  builds its tests; the table below is the proof.
- Toolchain: Arm GNU Toolchain 13.2.rel1 (Build arm-13.7), `arm-none-eabi-gcc (Arm GNU Toolchain 13.2.rel1 (Build arm-13.7)) 13.2.1 20231009`, x86_64 Linux tarball downloaded from developer.arm.com,
  SHA-256 `6cd1bbc1d9ae57312bcd169ae283153a9572bd6a8e4eeae2fedfbc33b115fdbb`.
  The workflow `firmware-stm32.yml` pins the Ubuntu 24.04 package `gcc-arm-none-eabi`
  `15:13.2.rel1-2`, the same 13.2.rel1 release; that package was not built here.
- Host tools: gcc 14.2.0 (Debian 14.2.0-19), CMake 3.31.6, Ninja 1.12.1, Python 3.13.
- Build: fresh clone in an empty directory, `cd boards/stm32/OpenAMRobot`,
  `cmake --preset Release && cmake --build --preset Release -v`, then the same for `Debug`.
  `.bin` and `.hex` from `arm-none-eabi-objcopy -O binary` / `-O ihex`.
- A second build of this commit in a different directory gave the same Release `.elf`, `.bin` and
  `.hex` and the same Debug `.bin` and `.hex`; the `.map` files and the Debug `.elf` (`-g3`) contain
  the build directory and differ.

## Flags

Release, project code (`App/`; the CMake file adds warnings as errors there):

```
arm-none-eabi-gcc -DSTM32H723xx -DUSE_HAL_DRIVER -DUSE_PWR_LDO_SUPPLY -I.../App/Inc -I.../Config
  -I.../firmware/common/include -I.../firmware/timebase/include -I.../firmware/battery_monitor/include
  -I.../firmware/safety_io/include -I.../Core/Inc -I.../Drivers/STM32H7xx_HAL_Driver/Inc
  -I.../Drivers/STM32H7xx_HAL_Driver/Inc/Legacy -I.../Drivers/BSP/STM32H7xx_Nucleo
  -I.../Drivers/CMSIS/Device/ST/STM32H7xx/Include -I.../Drivers/CMSIS/Include -mcpu=cortex-m7
  -mfpu=fpv5-d16 -mfloat-abi=hard -Wall -fdata-sections -ffunction-sections -fstack-usage -Os -g0
  -std=gnu11 -Wall -Wextra -Werror -c ...
```

`Core/` and the vendor drivers use the same line without the last `-Wall -Wextra -Werror`. Debug
adds `-DDEBUG` (which enables the debug-only hooks) and uses `-O0 -g3` instead of `-Os -g0`. Link:

```
arm-none-eabi-gcc -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -Wall -fdata-sections
  -ffunction-sections -fstack-usage -Os -g0 -T STM32H723xG_flash.ld --specs=nano.specs
  -Wl,-Map=OpenAMRobot.map -Wl,--gc-sections -Wl,--print-memory-usage <objects> -o OpenAMRobot.elf -lm
```

## Image

| | PR #95 head 64b5848 | This commit 1bd2e11 |
|---|---|---|
| Release text / data / bss (`arm-none-eabi-size`) | 20136 / 16 / 6584 | 31072 / 16 / 7480 |
| Debug text / data / bss | 38292 / 16 / 6584 | 64520 / 16 / 7496 |
| Build warnings | 0 | 0 |

The growth over #95 is the new modules, the HAL ADC and IWDG drivers and the board port (Release
+10.9 KB of flash). Not initialising Ethernet alone took 1.7 KB off the Release text (32344 to 30672 B when it
was measured, before the watchdog changes).

SHA-256, this commit:

| File | Release | Debug |
|---|---|---|
| `OpenAMRobot.elf` | `c60c26aeeb271c3f13c7b33067f2dd3f87fb12b08e01a6e39c81edb8d3cf8370` | `76d1ba141f15b30c14cd986b14d1158e8198547ab9931afcbf2e2c08c9a115ee` |
| `OpenAMRobot.bin` | `4fb03f41c13143d1bb50f235b243186443a7f93e75d6d97e9a0aae076561ada8` | `2f233d231e531bc49a85e5d887cb4372bffbe42a14f7722d711c660f6e33e35a` |
| `OpenAMRobot.hex` | `fbafe8a4931f3f579b249c8ea97f45f1388a8a5eed991973102895d527ba1591` | `53ed31adb415e6eb8503dbad30454d0748ca0db37440b0ec413dd2d61e9f5533` |
| `OpenAMRobot.map` | `cf67a6d4bed6011bcd7fd9b2df5bc155dda4a9e49e330ef2c76cf60c8aa8bab4` | `b48007baabab615de3f7273d3ba850f55010f6f0c16fc9899e3e63fa2e62bf55` |

The Debug `.elf` and both `.map` hashes are for the build directory `/home/user/gb`; they differ in
another directory (see Identity). Baseline 64b5848 (same toolchain): Release elf
`4151f4029c58276a677899c5cd35dc7e19b8a8f16a0d9b7964a3a0d95584c580`, Debug elf
`264df77a77ab851e1f4aa9c9ff0520c7c0ac0763678b7fedc96832e5349737e9`.

Image checks (Release and Debug): `check_dma_placement.py` (Rx descriptor 0x30000000, Tx 0x30000060, in
RAM_D2), `check_stm32_memory.py --profile memory-init` (descriptors, stack, SRAM1/SRAM2 split, ETH
init order) and `check_fdcan_config.py` (.ioc against C, message RAM offsets 0 / 512 / 1024
without overlap) all pass. Memory use, Release: DTCMRAM 7304 B, RAM_D2 SRAM1 192 B, flash 31088 B
(Debug flash 64536 B).

Debug-only hooks: `arm-none-eabi-nm` finds **0** `board_debug` symbols in the Release elf and 5 in the
Debug elf (`board_debug_stall_request`, `board_debug_init_time_ms` and the three functions).

## Host tests

`cmake -S tests/host/<name> -B <build> -G Ninja`, `cmake --build`, `ctest`, run from a fresh clone by one
script. The compile lines carry `-fsanitize=address,undefined -fno-sanitize-recover=all
-fno-omit-frame-pointer` and `-Wall -Wextra -Werror -Wconversion -Wshadow -Wstrict-prototypes
-Wpedantic` (`base_io`).

| Project | Result at 1bd2e11 | At 64b5848 |
|---|---|---|
| `tests/host/common` | 1 / 1 pass (7 tests, 2034 checks) | same |
| `tests/host/drive` | 11 / 11 pass (all existing counts unchanged) | same |
| `tests/host/base_io` (new) | 11 / 11 pass | not present |
| `python3 -m unittest discover -s tests` | 14 tests OK | same |
| `tools/ci` unit tests (new, carried) | 67 tests OK | none |

`base_io` (tests / checks): `test_tick_clock` 16 / 137, `test_adc_divider` 6 / 131134,
`test_adc_average` 10 / 79, `test_output_safe_state` 4 / 67, `test_reset_cause` 4 / 42,
`test_loop_gate` 6 / 20, `test_dry_contact` 5 / 39, `test_debounce` 7 / 1080109,
`test_iwdg_timing` 5 / 43, `test_board_config` 11 / 169, `test_ioc_contract` 16 / 264; no failures, no
sanitizer report, no warnings.

## Every commit builds its tests

For every commit from 64b5848 (exclusive) to 1bd2e11, a fresh checkout built and ran `tests/host/common`,
`tests/host/drive` and `tests/host/base_io` with ASan and UBSan (`base_io` is absent in the first three
commits, before it was added). All 30 commits pass. The base 64b5848 itself has common 1/1 and drive 11/11.
This is a host-test proof, not a cross-build of every commit.

| Commit | Subject | common | drive | base_io |
|---|---|---|---|---|
| 87b0ea2 | feat(stm32): carry over the four-slot H723 FDCAN .ioc candidate | 1/1 pass | 11/11 pass | absent |
| a72f52e | feat(stm32): carry over the init code that matches the FDCAN .ioc | 1/1 pass | 11/11 pass | absent |
| 2b2e845 | ci(stm32): carry over the FDCAN and memory-policy checkers | 1/1 pass | 11/11 pass | absent |
| ec00874 | feat(timebase): add a wrap-safe 64-bit monotonic clock with discontinu | 1/1 pass | 11/11 pass | 1/1 pass |
| afa0ddd | feat(battery_monitor): add integer scaling for a resistor-divider ADC | 1/1 pass | 11/11 pass | 2/2 pass |
| e489b26 | feat(safety_io): add boot output safe state and reset-cause interfaces | 1/1 pass | 11/11 pass | 4/4 pass |
| 763b39e | feat(stm32): add board config headers and the .ioc contract test | 1/1 pass | 11/11 pass | 6/6 pass |
| 57b210e | build(stm32): add the STM32H7 HAL IWDG driver | 1/1 pass | 11/11 pass | 6/6 pass |
| 639bb3d | feat(stm32): boot safe outputs, reset cause, monotonic clock and IWDG | 1/1 pass | 11/11 pass | 6/6 pass |
| f98190e | ci(stm32): run the memory-policy, FDCAN and tool-test checks on the H7 | 1/1 pass | 11/11 pass | 6/6 pass |
| f9ef77f | docs: add the H723 Phase 1 baseline and the new-pin proposal | 1/1 pass | 11/11 pass | 6/6 pass |
| 5a1fc95 | docs(bringup): record the Phase 1 pre-flash build and host-test eviden | 1/1 pass | 11/11 pass | 6/6 pass |
| b51c89d | feat(safety_io): add the watchdog loop gate and dry-contact sense help | 1/1 pass | 11/11 pass | 8/8 pass |
| 27ab65e | feat(battery_monitor): average N ADC samples per channel | 1/1 pass | 11/11 pass | 9/9 pass |
| 4f7d86d | fix(h723): set the IWDG1 timeout to 100 ms | 1/1 pass | 11/11 pass | 9/9 pass |
| 9bf7937 | fix(h723): make the TIM13 timebase count at 1 MHz | 1/1 pass | 11/11 pass | 9/9 pass |
| bc72deb | feat(safety_io): add a portable input debouncer | 1/1 pass | 11/11 pass | 10/10 pass |
| 895bc05 | build(stm32): add the STM32H7 HAL ADC driver | 1/1 pass | 11/11 pass | 10/10 pass |
| 7f826be | feat(h723): apply the approved Phase 1 pins, A/M sampling and the loop | 1/1 pass | 11/11 pass | 10/10 pass |
| 69c7bb4 | docs(h723): record the approved pins, the 100 ms watchdog and the bloc | 1/1 pass | 11/11 pass | 10/10 pass |
| f1e99d3 | docs(bringup): record the Phase 1 build and host-test evidence after t | 1/1 pass | 11/11 pass | 10/10 pass |
| 0701c93 | feat(safety_io): add the IWDG timing arithmetic as a portable helper | 1/1 pass | 11/11 pass | 11/11 pass |
| 8790051 | feat(h723): the contact sense is decided: E-stops NC, RESET NO | 1/1 pass | 11/11 pass | 11/11 pass |
| 9c359b5 | feat(h723): run the A/M ADC at 12 bits and document the front end | 1/1 pass | 11/11 pass | 11/11 pass |
| 8fdc180 | feat(h723): add the A - M close value and the precharge timeout parame | 1/1 pass | 11/11 pass | 11/11 pass |
| bc2009b | feat(h723): keep Ethernet configured but do not initialise it (OAMR_ET | 1/1 pass | 11/11 pass | 11/11 pass |
| 1f9a31d | feat(h723): start the watchdog after HAL_Init with a boot period, swit | 1/1 pass | 11/11 pass | 11/11 pass |
| 98ac794 | feat(h723): record the init time in the Debug build | 1/1 pass | 11/11 pass | 11/11 pass |
| 3148c41 | docs(h723): update the pin and baseline docs for the final Phase 1 dec | 1/1 pass | 11/11 pass | 11/11 pass |
| 1bd2e11 | docs(bringup): add the Phase 1 bench checklist and the CubeMX checklis | 1/1 pass | 11/11 pass | 11/11 pass |

## Not verified

- Anything on hardware: boot output levels and the time before GPIO init, the pull-down on CYCLE
  and MAKE, the boot and run watchdog periods, the init time, the freeze in a halted debugger, the
  forced stall and the logged reset cause, TIM13 rate, FDCAN timing on a bus, the ST-LINK MCO
  accuracy (and whether the clock survives with the ST-LINK USB unplugged), ADC readings with the
  real front end, A - M with the inputs tied together, EXTI edges and contact-block bounce,
  FDCAN_CCU_CCFG default. The steps are in the first power-up checklist (formerly the Phase 1 bench checklist).
- The workflow YAML was not run on GitHub; its command lines were run locally.
- CubeMX was not run. The IWDG1 and ADC1 .ioc keys and the EXTI/GPIO entries are hand-written text
  (see the CubeMX checklist).
- The Ubuntu 24.04 package build of the compiler.
