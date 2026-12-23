# Teensy 4.0 — linorobot2 overlay

> ****INCOMPATIBLE with the direct FWD/REV harness**** (ZBLD.C20 DI wired straight to Teensy 20/21/6/8). The generic
> two-input driver drives the direction pins push-pull (both can be LOW = RUN at boot) and its
> stop zeroes only PWM. Do not flash this image, or use it as a rollback, on that harness; use
> `boards/teensy_4_0/portable_zd/`. It stays valid only for its original interface.

Firmware for the **real OpenAMRobot differential base**, running on a **Teensy 4.0**
(NXP i.MX RT1062, Cortex-M7 @ 600 MHz).

## What this is (and is not)

This is **not** the modular custom firmware planned under `firmware/`
(`encoder_reader`, `motor_controller_bridge`, `sensor_bridge`, `battery_monitor`,
`safety_io`). It is an **overlay on [linorobot2](https://github.com/linorobot/linorobot2)
firmware**: only the files that were changed/added for this robot are kept here. The full
linorobot2 firmware tree is the base; you drop these files on top of it.

Going modular later is a clean migration — the mapping below shows which linorobot2
internals already cover each planned module, so they can be split out one at a time.

## Module mapping (Alex's plan → linorobot2 internals)

| Planned module (`firmware/…`) | Where it lives in this overlay / linorobot2 | Status |
|---|---|---|
| `encoder_reader` | linorobot2 `Encoder` lib reading the AS5040 A/B quadrature (pins in `config/lino_base_config.h`) | ✅ covered |
| `motor_controller_bridge` | linorobot2 `Motor` + `Kinematics` + the per-wheel **PID** (`lib/pid/pid.cpp`) → PWM + DIR to the BLDC drivers | ✅ covered |
| `sensor_bridge` | linorobot2 IMU read (MPU-6500) → `/imu/data_raw` + `/imu/mag`; wheel odometry → `/odom/unfiltered` | ✅ covered |
| `safety_io` | 200 ms `/cmd_vel` **watchdog** (motors stop if commands stop) | 🟡 partial (no HW E-stop / safety_io) |
| `battery_monitor` | — | ⏳ not implemented (no voltage telemetry yet) |
| communication bridge | micro-ROS over USB serial (115200), agent on the host (`openamr-platform-sw/openamrobot_drivers`); Gate A unit (existing robot, v0.0.1); on 2.0 the STM32H723ZG links to the Jetson over Ethernet, micro-ROS over UDP | ✅ covered |

## My changes vs upstream linorobot2

- **`config/lino_base_config.h`** — this robot's pin map (motors PWM 1/5, FWD 20/6, REV 21/8;
  encoders A/B 14·15 left & 11·12 right; IMU I²C on the Teensy 4.0 **default Wire pins** SDA/SCL
  18/19 — `SDA_PIN`/`SCL_PIN` are left commented out, so 18/19 are the hardware default, not
  `#define`d), geometry
  (`WHEEL_DIAMETER 0.2`, `LR_WHEELS_DISTANCE 0.46`), `MOTOR_OPERATING_VOLTAGE 24`,
  `COUNTS_PER_REV 1024`, `BAUDRATE 115200`, PID gains, and the IMU workaround
  `USE_MPU9250_IMU` (the chip is an **MPU-6500**, not the 6050 on the silkscreen).
- **`lib/pid/pid.cpp`** — added **anti-windup**: upstream had an unbounded integral term
  ("catapult" on saturation). The integral now uses **back-calculation**: when the output
  saturates, the excess is subtracted straight back out of the integral
  (`integral -= (pid − limit) / ki`) so `ki · integral` only ever supplies what is actually
  achievable. Unlike a static clamp or conditional freezing, this *bleeds* the windup out, so a
  long saturated rise no longer overshoots.
- **`lib/pid/pid.h`** — declares `PID::reset()` (used by `pid.cpp`); without it the overlay
  does not compile on the pinned base.
- **`lib/encoder/encoder.h`** — period-method RPM in `getRPM()` (the window closes only on a new
  edge; 150 ms without an edge reads as stopped) for fine low-speed resolution. PJRC Encoder
  library, MIT.
- **`firmware/platformio.ini`** — pins `teensy@5.1.0` and every library to the deployed build;
  see [build & flash](../../../docs/flashing/build-and-flash.md).
- **`src/firmware.ino`** — the 50 Hz control loop (upstream) plus:
  - a **velocity feedforward + PID** controller (the feedforward carries the holding PWM so the
    closed-loop response is speed-independent), a **small-window velocity estimator** and an
    **anti-stiction dither** for clean low-speed / docking motion;
  - **debug telemetry** publishers `/debug/left`, `/debug/right`, `/debug/pwm`
    (best-effort: target/measured rpm, encoder counts, PWM) — what made hardware diagnosis
    possible;
  - an **open-loop test mode** subscriber `/debug/openloop` (bounded fixed PWM on both motors, PID
    bypassed, gated by `ENABLE_POWERED_DEBUG`) — used to prove the motors/encoders independently of
    the closed loop;
  - **live tuning** `/debug/tune` (PID gains, right-wheel scale, feedforward, dither) and a
    **runtime encoder ripple table** `/debug/enc_cal` (per-angle rpm correction loaded without a
    reflash).

> The overlay files (`config/lino_base_config.h`, `firmware/platformio.ini`, `lib/pid/pid.cpp`,
> `lib/pid/pid.h`, `lib/encoder/encoder.h`, `src/firmware.ino`) are the **deployed 2026-06-29
> firmware** (feedforward + dither + runtime ripple-table), confirmed in #13. The documentation in
> [`docs/`](../../../docs/) is the reference for the interface contract and matches this code.

## Build & flash

The overlay needs the linorobot2 firmware base — specifically
[`linorobot2_hardware`](https://github.com/linorobot/linorobot2_hardware) branch `jazzy`,
commit `aaf9d59` (2026-04-30; pinned in [`NOTICE.md`](../../../NOTICE.md)). In that checkout
(PlatformIO), copy these files over the matching paths, then build/flash for the Teensy 4.0
target. The published topics are `/cmd_vel` (in), `/odom/unfiltered`, `/imu/data_raw`, `/imu/mag`,
and the `/debug/*` topics above; the host bridges them with the micro-ROS agent. (The firmware
publishes **raw** IMU; the filtered `/imu/data` is produced by the host EKF/Madgwick pipeline.)

> ⚠️ The Teensy 4.0 is **not 5 V tolerant**. The AS5040 encoders must be powered at **3.3 V**
> (5 V supply drives ~5 V on A/B → over-voltage on the MCU). See the hardware repo
> (`openamr-platform-hw/electrical/sensors`).
