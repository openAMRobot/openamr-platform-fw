# H723 base port, Phase 1: build and test evidence

**Build and host-test evidence only. Nothing has been flashed or powered.** Host tests and
compilation do not prove pin, timing, watchdog or reset behaviour on hardware.

## Identity

- UTC date: 15 Dec 2026 (Composio remote sandbox, x86_64 Debian 13)
- Branch / source commit of the image: `feat/h723-base-port` /
  `f9ef77f91a7baef55496a6be151f6adce7a9b5ab`. Base: draft PR #95 head
  `64b584828cb39a0a5db1bdf279b4bc0372979b55`. A later commit that changes only `docs/` leaves
  the image unchanged; any other change needs a rebuild and a new hash.
- Files changed outside `docs/` since `64b5848`: 42 files, 5273 insertions, 47 deletions. Source
  manifest (same method as the PR #95 record, stated exactly):
  `git diff --raw --no-renames 64b5848 f9ef77f -- . ':!docs' | sort | sha256sum` =
  `9f60fefd1b15e81e544450a4b92f1a59b8a799c8f84e2b5e9c995e1afb6eb249`
- Core files changed: none. `git diff --stat 64b5848..HEAD -- firmware/drive_core firmware/common firmware/drive` is empty.
- Toolchain: Arm GNU Toolchain 13.2.rel1 (Build arm-13.7), `arm-none-eabi-gcc (Arm GNU Toolchain 13.2.rel1 (Build arm-13.7)) 13.2.1 20231009`, x86_64 Linux tarball downloaded from developer.arm.com,
  SHA-256 `6cd1bbc1d9ae57312bcd169ae283153a9572bd6a8e4eeae2fedfbc33b115fdbb`.
  The workflow `firmware-stm32.yml` pins the Ubuntu 24.04 package `gcc-arm-none-eabi`
  `15:13.2.rel1-2`, the same 13.2.rel1 release; that package was not built here.
- Host tools: gcc 14.2.0 (Debian 14.2.0-19), CMake 3.31.6, Ninja 1.12.1, Python 3.13.
- Build: fresh clone in an empty directory, `cd boards/stm32/OpenAMRobot`,
  `cmake --preset Release && cmake --build --preset Release -v`, then the same for `Debug`.
  `.bin` and `.hex` from `arm-none-eabi-objcopy -O binary` / `-O ihex`.
- Two builds of this commit in fresh clones of the same directory gave identical `.elf`, `.bin`,
  `.hex` and `.map` SHA-256 for both presets. A build of the docs-only commit that records this
  file, in a different directory, gave the same Release `.elf`, `.bin` and `.hex` and the same
  Debug `.bin` and `.hex`; the `.map` files and the Debug `.elf` (`-g3`) contain the build
  directory and differ.

## Flags

Release, project code (`App/`; the CMake file adds warnings as errors there):

```
arm-none-eabi-gcc -DSTM32H723xx -DUSE_HAL_DRIVER -DUSE_PWR_LDO_SUPPLY -I.../App/Inc -I.../Config
  -I.../firmware/common/include -I.../firmware/timebase/include -I.../firmware/safety_io/include
  -I.../Core/Inc -I.../Drivers/STM32H7xx_HAL_Driver/Inc -I.../Drivers/STM32H7xx_HAL_Driver/Inc/Legacy
  -I.../Drivers/BSP/STM32H7xx_Nucleo -I.../Drivers/CMSIS/Device/ST/STM32H7xx/Include
  -I.../Drivers/CMSIS/Include -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -Wall
  -fdata-sections -ffunction-sections -fstack-usage -Os -g0 -std=gnu11 -Wall -Wextra -Werror -c ...
```

`Core/` and the vendor drivers use the same line without the last `-Wall -Wextra -Werror`. Debug
adds `-DDEBUG` and uses `-O0 -g3` instead of `-Os -g0`. Link:

```
arm-none-eabi-gcc -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -Wall -fdata-sections
  -ffunction-sections -fstack-usage -Os -g0 -T STM32H723xG_flash.ld --specs=nano.specs
  -Wl,-Map=OpenAMRobot.map -Wl,--gc-sections -Wl,--print-memory-usage <objects> -o OpenAMRobot.elf -lm
```

## Image

| | PR #95 head 64b5848 | This commit f9ef77f |
|---|---|---|
| Release text / data / bss (`arm-none-eabi-size`) | 20136 / 16 / 6584 | 25340 / 16 / 7136 |
| Debug text / data / bss | 38292 / 16 / 6584 | 51172 / 16 / 7136 |
| Build warnings | 0 | 0 |

SHA-256, this commit:

| File | Release | Debug |
|---|---|---|
| `OpenAMRobot.elf` | `c2b8c032468b9adc368c4a50e7a159e685aa9f0c7d765ba4e9f4498d0027cd0b` | `14ee08d8f318c4000ddb8c5a581b3245c9dbfabf350b8240eae500aa549f89bf` |
| `OpenAMRobot.bin` | `4dd2a99cc6812fca5f355b68453427e7edcff07dab00e2cd0fc2293dde2c8b05` | `146f1a5536adbf85d37c66d4264e0c25a998e79870136276f7720d2e735a4f23` |
| `OpenAMRobot.hex` | `ef05898a4c1db0998a46352faef18ba80fcc917d555e9dce732d901e7c0b0e0e` | `14c4010f4e5c01cf3a676efd09fa715b5ba19fab9aca2e37e927418322c130b1` |
| `OpenAMRobot.map` | `bdbf4abeca4b5420de044a070cbb0d89975df6f2d536fd33b8ec19ee70f464ae` | `cf265a7faab34b6ff41296ca5bbf6e64d7fac1d4ad0427eeff87612884d2c1c5` |

Baseline 64b5848 (same toolchain): Release elf `4151f4029c58276a677899c5cd35dc7e19b8a8f16a0d9b7964a3a0d95584c580`,
Debug elf `264df77a77ab851e1f4aa9c9ff0520c7c0ac0763678b7fedc96832e5349737e9`.

Image checks (Release and Debug): `check_dma_placement.py` (Rx descriptor 0x30000000, Tx 0x30000060, in
RAM_D2), `check_stm32_memory.py --profile memory-init` (descriptors, stack, SRAM1/SRAM2 split, ETH
init order) and `check_fdcan_config.py` (.ioc against C, message RAM offsets 0 / 512 / 1024
without overlap) all pass. Memory use, Release: DTCMRAM 6960 B, RAM_D2 SRAM1 192 B, flash 25356 B.

## Host tests

`cmake -S tests/host/<name> -B <build> -G Ninja`, `cmake --build`, `ctest`. The compile lines carry
`-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer` and
`-Wall -Wextra -Werror -Wconversion -Wshadow -Wstrict-prototypes -Wpedantic` (`base_io`).

| Project | Result at f9ef77f | At 64b5848 |
|---|---|---|
| `tests/host/common` | 1 / 1 pass (7 tests, 2034 checks) | same |
| `tests/host/drive` | 11 / 11 pass (all existing counts unchanged) | same |
| `tests/host/base_io` (new) | 6 / 6 pass | not present |
| `python3 -m unittest discover -s tests` | 14 tests OK | same |
| `tools/ci` unit tests (new, carried) | 67 tests OK | none |

`base_io`: `test_tick_clock` 15 tests / 125 checks, `test_adc_divider` 6 / 131134,
`test_output_safe_state` 2 / 41, `test_reset_cause` 4 / 42, `test_board_config` 5 / 50,
`test_ioc_contract` 8 / 84; no failures, no sanitizer report, no warnings.

## Not verified

- Anything on hardware: boot output levels and the time before GPIO init, IWDG timing and the
  freeze in a halted debugger, TIM13 rate, FDCAN timing on a bus, the ST-LINK MCO accuracy,
  ADC readings, FDCAN_CCU_CCFG default.
- The workflow YAML was not run on GitHub; its command lines were run locally.
- CubeMX was not run. The IWDG1 .ioc keys are hand-written text.
- The Ubuntu 24.04 package build of the compiler.
