# H723 base port, Phase 1: build and test evidence

**Build and host-test evidence only. Nothing has been flashed or powered.** Host tests and
compilation do not prove pin, timing, watchdog or reset behaviour on hardware.

This record covers the whole branch after the 16 Dec rework (100 ms watchdog, TIM13 at 1 MHz,
the approved pins, A/M sampling, debouncer, loop gate). It replaces the record of 15 Dec.

## Identity

- UTC date: 16 Dec 2026 (Composio remote sandbox, x86_64 Debian 13)
- Branch / source commit of the image: `feat/h723-base-port` /
  `73503d001c8150d7be5c3a78636b9b979f4b821d`. Base: draft PR #95 head
  `64b584828cb39a0a5db1bdf279b4bc0372979b55`. A later commit that changes only `docs/` leaves
  the image unchanged (this record is such a commit); any other change needs a rebuild and a
  new hash.
- Files changed outside `docs/` since `64b5848`: 66 files, 26579 insertions, 49 deletions (18624 of the
  insertions are the vendor HAL ADC driver). Source manifest (same method as the PR #95
  record, stated exactly):
  `git diff --raw --no-renames 64b5848 73503d0 -- . ':!docs' | sort | sha256sum` =
  `e9f651d2c6b88e61fbac36b74398650fdd2bb3094f6e1d5c38beb8d979f93890`
- Core files changed: none. `git diff --stat 64b5848..HEAD -- firmware/drive_core firmware/common firmware/drive tests/host/common tests/host/drive` is empty.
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
adds `-DDEBUG` and uses `-O0 -g3` instead of `-Os -g0`. Link:

```
arm-none-eabi-gcc -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -Wall -fdata-sections
  -ffunction-sections -fstack-usage -Os -g0 -T STM32H723xG_flash.ld --specs=nano.specs
  -Wl,-Map=OpenAMRobot.map -Wl,--gc-sections -Wl,--print-memory-usage <objects> -o OpenAMRobot.elf -lm
```

## Image

| | PR #95 head 64b5848 | This commit 73503d0 |
|---|---|---|
| Release text / data / bss (`arm-none-eabi-size`) | 20136 / 16 / 6584 | 32344 / 16 / 7520 |
| Debug text / data / bss | 38292 / 16 / 6584 | 66552 / 16 / 7520 |
| Build warnings | 0 | 0 |

The growth over #95 is the new modules, the HAL ADC, IWDG and EXTI code and the board port
(Release +12.2 KB of flash, mostly the HAL ADC driver; +936 B of RAM).

SHA-256, this commit:

| File | Release | Debug |
|---|---|---|
| `OpenAMRobot.elf` | `121dfee7fd7757aa9b990666cdf2c92c42aad1d57f357f91d7a4de1611dc6703` | `0ab961e465971d5ea762c9531818e1e58dc51dfef9fe5842dc432414c151fe59` |
| `OpenAMRobot.bin` | `7b381d60fbf4e0487eedfa69aaac6eb44f22a7fabea890fb5a7e4f1aff0b556b` | `9e08aec531deb56ce3ac45fe00f0cfc612da9d40493477f078b9d0fa9bad1957` |
| `OpenAMRobot.hex` | `65313e1f86fd5fc5696651e74509c4ffcb53fef160fe7234d22605978df930a3` | `15203c53506d4d526d9e11db4654ce6380972d1a46f9a034b7cd203ed2b60b4e` |
| `OpenAMRobot.map` | `e0107e81ddced9166680cd372a17bd04070e805c701828c98e162c458c04b0ee` | `f0bad8d06a7859eb2c80fc6ea36373b38c4a42df039a10199c1f29ec7db4f6ea` |

The Debug `.elf` and both `.map` hashes are for the build directory `/home/user/fb`; they differ in
another directory (see Identity). Baseline 64b5848 (same toolchain): Release elf
`4151f4029c58276a677899c5cd35dc7e19b8a8f16a0d9b7964a3a0d95584c580`, Debug elf
`264df77a77ab851e1f4aa9c9ff0520c7c0ac0763678b7fedc96832e5349737e9`.

Image checks (Release and Debug): `check_dma_placement.py` (Rx descriptor 0x30000000, Tx 0x30000060, in
RAM_D2), `check_stm32_memory.py --profile memory-init` (descriptors, stack, SRAM1/SRAM2 split, ETH
init order) and `check_fdcan_config.py` (.ioc against C, message RAM offsets 0 / 512 / 1024
without overlap) all pass. Memory use, Release: DTCMRAM 7344 B, RAM_D2 SRAM1 192 B, flash 32360 B
(Debug flash 66568 B).

## Host tests

`cmake -S tests/host/<name> -B <build> -G Ninja`, `cmake --build`, `ctest`, run from a fresh clone by one
script. The compile lines carry `-fsanitize=address,undefined -fno-sanitize-recover=all
-fno-omit-frame-pointer` and `-Wall -Wextra -Werror -Wconversion -Wshadow -Wstrict-prototypes
-Wpedantic` (`base_io`).

| Project | Result at 73503d0 | At 64b5848 |
|---|---|---|
| `tests/host/common` | 1 / 1 pass (7 tests, 2034 checks) | same |
| `tests/host/drive` | 11 / 11 pass (all existing counts unchanged) | same |
| `tests/host/base_io` (new) | 10 / 10 pass | not present |
| `python3 -m unittest discover -s tests` | 14 tests OK | same |
| `tools/ci` unit tests (new, carried) | 67 tests OK | none |

`base_io` (tests / checks): `test_tick_clock` 16 / 137, `test_adc_divider` 6 / 131134,
`test_adc_average` 7 / 58, `test_output_safe_state` 4 / 67, `test_reset_cause` 4 / 42,
`test_loop_gate` 5 / 15, `test_dry_contact` 3 / 25, `test_debounce` 7 / 1080109,
`test_board_config` 10 / 138, `test_ioc_contract` 12 / 198; no failures, no sanitizer report, no
warnings. `test_tick_clock` keeps its 15 earlier cases, re-based on the 1 MHz board setting, keeps the 2 MHz
rate as extra checks inside them and adds one random test at 1 MHz (16 tests).

## Not verified

- Anything on hardware: boot output levels and the time before GPIO init, the pull-down on CYCLE
  and MAKE, IWDG timing and the freeze in a halted debugger, TIM13 rate, FDCAN timing on a bus,
  the ST-LINK MCO accuracy (and whether the clock survives with the ST-LINK USB unplugged),
  ADC readings with the real filter, EXTI edges and contact-block bounce, FDCAN_CCU_CCFG default.
- The workflow YAML was not run on GitHub; its command lines were run locally.
- CubeMX was not run. The IWDG1 and ADC1 .ioc keys and the EXTI/GPIO entries are hand-written text.
- The Ubuntu 24.04 package build of the compiler.
