# OpenAMRobot 2.0 — candidate pin/configuration package

**For Evans review, not for release to fabrication or powered operation.**

This package supplies the requested candidate H723 configuration and connection diagrams while retaining diagnostics and marking unresolved inputs as blocked. It does not grant actuator permission or claim physical CAN, IMU, RESET, electrical, safety, or powered-motion acceptance.

## Baseline and identity

- Source baseline: `44ec5281373a529b39fd4ffcb51fab1b99d755a6`.
- Board: NUCLEO-H723ZG, STM32H723ZGT6, LQFP144.
- IOC target version: CubeMX 6.18.1 / STM32Cube FW_H7 V1.13.0.
- Independent isolated source: `../source/` relative to the package workspace.
- Primary dirty H723 worktree, stashes, and separate Renode worktree were not modified.

## What was changed

- FDCAN1 and FDCAN3 changed from `FDCAN_MODE_BUS_MONITORING` to `FDCAN_MODE_NORMAL`.
- Proposed **four classic-CAN TX FIFO elements per bus**, replacing zero allocation.
- FDCAN2 remains unchanged.
- IOC and generated `main.c` agree.
- Static FDCAN checker now expects the candidate allocation and preserves timing/filter/RAM-overlap checks.
- Comments identify the configuration as a candidate, with no permit provider and no lift motion.
- IMU_CS remains PE11 high as a candidate. IMU polling can proceed without INT1; the exact INT1 pin remains provisional and is not required for initial Option A integration.
- Four TX FIFO elements on each of FDCAN1/FDCAN3 are **accepted for development** as a provisional resource allocation.
- RESET direction is defined as isolated LANBOO NO2 MCU timing/diagnostic only; NO1/KR retains the hardwired sequence. The exact GPIO and physical interface remain provisional.

The FIFO count is not a demonstrated latency bound or delivery guarantee. Actual completion/abort/timeout, production CANopen commissioning/NMT, and physical delivery still need implementation and verification.

## Package contents

| Path | Contents |
|---|---|
| `ioc/OpenAMRobot.ioc` | Candidate CubeMX configuration |
| `ioc/main.c` | Matching generated initialization source |
| `ioc/stm32h7xx_hal_msp.c` | Unchanged MSP pin configuration for cross-check |
| `ioc/check_fdcan_config.py` | Candidate FDCAN timing/TX/RAM checker |
| `pin-register/pin-register.csv` | Function/pin/AF/state/evidence/status/owner crosswalk |
| `pin-register/blocked-decisions.md` | Exact inputs needed from Evans |
| `can/message-ram-layout.md` | Arithmetic and traffic explanation |
| `can/can-id-crosswalk.csv` | Proposed CANopen IDs and implementation status |
| `diagrams/connections-overview.svg/.png/.pdf` | Command/feedback, SPI, CAN3, RESET overview |
| `diagrams/ioc-summary.svg/.png/.pdf` | Source-derived candidate pin summary |
| `evidence/` | Build/test logs, images, hashes, and limitations |
| `NOT_VERIFIED.md` | Explicit hardware and GUI limitations |

**GUI limitation:** CubeMX was not installed in this environment. The IOC was edited as source and checked against generated C and MSP files, but not reopened or regenerated in the GUI. The supplied summary image is source-derived, not a CubeMX screenshot. A GUI pinout export must still be produced on a machine with CubeMX 6.18.1, with any generated differences reviewed rather than overwritten blindly.

## Validation actually completed

- FDCAN checker: FDCAN1 words `[0,361)`, FDCAN2 `[512,946)`, FDCAN3 `[1024,1385)`; no overlap, within the 2560-word checker limit.
- Host runner: **14 suites / 36 CTest tests passed; cppcheck 121 files, exit 0**.
- H723 Debug and Release linked successfully with the candidate CAN configuration.
- Both images passed the retained memory/DMA/linker/IOC/source checks.
- Both diagrams were rendered and visually inspected; overflow/layout issues found in the first renders were corrected.

Exact logs are in `evidence/host-tests.log`, `evidence/board-builds.log`, `evidence/fdcan-config-check.log`, and `evidence/memory-checks.log`.

These results establish source consistency, arithmetic, host behavior, and build/link checks only. They do not establish physical CAN delivery, device acceptance, actual IMU acquisition, RESET behavior, or actuator/safety acceptance.

## Image limitations

The supplied Debug and Release images print `Base I/O: lift link and status only; USART3 diagnostics stream` during configuration. **Micro-ROS is disabled in these images.** They are CAN/diagnostics candidates, not complete `/cmd_vel`-enabled endpoints.

Normal CANopen configuration, NMT, command delivery, feedback, odometry, and diagnostics remain required engineering work. Human-owned RESET/E-stop, motor-enable, braking, watchdog, and automatic-recovery decisions remain separate and unapproved.

See `NOT_VERIFIED.md` and `pin-register/blocked-decisions.md` before using this package in a bench session.
