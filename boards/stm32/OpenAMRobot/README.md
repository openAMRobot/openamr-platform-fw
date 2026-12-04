# OpenAMRobot — STM32H723ZG CubeMX Project

## Status

This H723 development image runs the 50 Hz drive service, CAN transport,
base/lift status, retained diagnostics, and optional micro-ROS on USART3.
Option A uses ZLAC8015D on FDCAN1. Its default board image uses the
no-provider drive contract and commands zero wheel targets. Fitted
calibration, commissioning decisions and physical checks remain open.

Build, host and static evidence for the current tree is recorded on
[PR #88](https://github.com/openAMRobot/openamr-platform-fw/pull/88).
The [Teensy overlay](../../teensy_4_0/linorobot2_overlay/README.md) is the
separate deployed firmware.

## Target and tools

- MCU: STM32H723ZGTx (`STM32H723ZGT6`)
- Package: LQFP144
- Project generator: STM32CubeMX 6.18.1
- STM32 firmware package: STM32Cube FW_H7 V1.13.0
- Build system: CMake with Ninja
- Configured system clock: 192 MHz

## Configured peripheral baseline

The current `OpenAMRobot.ioc` records these settings:

| Peripheral | Configuration |
|---|---|
| FDCAN1 | 500 kbit/s, normal mode, four TX FIFO slots, drive-node receive mask |
| FDCAN2 | 250 kbit/s, eight TX FIFO slots, Daly receive filter |
| FDCAN3 | 500 kbit/s, normal mode, four TX FIFO slots, CTL-017 status and separate auxiliary TX adapter |
| SPI4 | Master, 8-bit, PE12 SCK, PE13 MISO, PE14 MOSI, active-low PE11 CS |
| UART4 | Receive-only, 9600 baud, RX inversion enabled |
| UART5 | Receive-only, 9600 baud, RX inversion enabled |
| UART7 | Receive-only, 9600 baud, RX inversion enabled |
| UART8 | Receive-only, 9600 baud, RX inversion enabled |
| USART2 | TF-Luna front; asynchronous, 115200 baud, 8 data bits, no parity, 1 stop bit (115200 8N1), normal polarity (no inversion) |
| USART6 | TF-Luna rear; asynchronous, 115200 baud, 8 data bits, no parity, 1 stop bit (115200 8N1), normal polarity (no inversion) |
| USART3 | ST-LINK VCP, 115200 baud by default. micro-ROS images reserve it for XRCE, and other images use it for diagnostics |
| Ethernet | RMII pin configuration |

PE11 initializes high. IMU INT1 and RESET NO2 remain unassigned. See the
[pin implementation note](../../../docs/hardware/stm32h723/pin-config-implementation-2026-12-04.md)
for the RAM layout and physical validation boundary.

### Runtime UART TX pin exceptions

The following UART TX pins are retained in their CubeMX peripheral assignments but deinitialized at startup in `main.c`, under `USER CODE BEGIN 2`:

- **PA0:** UART4_TX; unused because the MB7060 interface is receive-only.
- **PC12:** UART5_TX; unused because the MB7060 interface is receive-only.
- **PF7:** UART7_TX; unused because the MB7060 interface is receive-only.
- **PE1:** UART8_TX; deinitialized and subsequently configured as a low-speed push-pull GPIO output for the onboard yellow debug LED LD2.

`UART8_RX` remains assigned to PE0 and is unaffected.

These runtime exceptions are documented in the NUCLEO-H723ZG pin map, Section 7. Do not remove the corresponding UART TX assignments from the CubeMX configuration or treat these pins as analog in the pin map.

## Project contents

- `OpenAMRobot.ioc` — editable CubeMX configuration
- `Core/` — generated application and MCU support source
- `Drivers/` — STM32 HAL, CMSIS and Nucleo BSP files
- `cmake/` — CMake support and ARM toolchain configuration
- `CMakeLists.txt` and `CMakePresets.json` — build configuration
- `STM32H723xG_flash.ld` — linker script, including Ethernet descriptor sections in `RAM_D2`
- `startup_stm32h723xx.s` — startup assembly
- `.mxproject` — CubeMX project metadata

Retain vendor licence files, copyright notices, and other notices distributed under `Drivers/`. ST-supplied files remain subject to their applicable licence terms.

## Build prerequisites

A local build requires:

- CMake 3.22 or later
- GNU Arm Embedded toolchain (`arm-none-eabi-gcc` and companion tools)
- Ninja, used by the provided CMake presets

## Build instructions

Run from this directory. `Debug` and `Release` are the default Option A
presets. The explicit Option A presets are `zltech_canopen-Debug`,
`zltech_canopen-Release`, and `zltech_canopen-micro-ROS-Release`.
The corresponding images are in `build/<preset>/`.

```bash
cmake --preset zltech_canopen-Release
cmake --build --preset zltech_canopen-Release
```

For micro-ROS, build the pinned client from the repository root with
`tools/uros/build_libmicroros.sh <archive-dir>`. Pass the absolute archive
directory to the board configure step.

```bash
cmake --preset zltech_canopen-micro-ROS-Release -DOAMR_UROS_DIR=<archive-dir>
cmake --build --preset zltech_canopen-micro-ROS-Release
```

The SPI4 IMU uses bounded foreground polling. Live serial publishers use
the [lab telemetry rates](../../../docs/architecture/h723-serial-telemetry.md).
The `zd_pwm_encoder` presets require the Option B integration tree.
`build-profile.json` identifies development calibration and the remaining
production prerequisites. See [build profiles](../../../docs/guides/build-profiles.md)
and [time base](../../../docs/architecture/time-base.md).

## Verification limits

The board images and portable regressions exercise build configuration and
software behavior. Flashing, physical CAN and serial delivery, fitted sensor
readings, and actuator/safety operation require separate validation. The
STM32 flash and memory checks run against the linked image.

## Licensing

Project-authored and CubeMX-generated board/application files are licensed under the repository's MIT licence, except where otherwise noted. Files supplied by STMicroelectronics retain their original copyright notices and applicable ST licence terms. This project does not relicense ST-provided files; retain their accompanying licence files and notices.
