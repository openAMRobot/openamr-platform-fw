# Option B bring-up: ZBLD drivers and AS5040 encoders on the H723

*Applies to the STM32H723 board image built with `OAMR_DRIVE_PROFILE=zd_pwm_encoder`.*

Option B drives two ZBLD.C20-120L2R brushless drivers with a speed input
(PWM duty) and FWD/REV direction inputs. Two AS5040 encoders give wheel
feedback as A/B quadrature, read by timers in encoder mode. The H723 runs the
per-wheel speed loop at 50 Hz and the ZBLD does the commutation.

**State of this image: no physical output.** Two things keep it that way:

1. The ZBLD speed and direction pins and their signal conditioning are **not
   released**. `App/Inc/app_zd_board.h` holds placeholders marked
   `TODO(Evans)`, and the real adapter refuses to start. Every image uses the
   **no-output adapter**, which records each request it would have applied
   and touches no pin.
2. No permit provider is linked (`APP_DRIVE_SAFETY_HOOKS` is `NULL`). The
   drive core holds `NO_PROVIDER` inhibit, so every wheel target is zero. The
   output adapter starts disabled and nothing in the image enables it.

The enable boundary is `oamr_zd_backend_enable_outputs()`. The firmware
owner's permit provider calls it, and no code in this repository calls it in
an image. Option B has **no brake**: zero command means zero duty and
direction NONE, so the ZBLD coasts. That is not a stop function.

## Output integrity, readiness and encoder plausibility

- The output keeps two states per wheel: what was requested and what the
  adapter confirmed. If the startup disable is not confirmed, the output
  stays NOT_READY and `oamr_zd_app_init` returns an error. A failed apply or
  disable latches UNCERTAIN: both wheels are disabled, every request and
  enable is refused, and only `oamr_zd_backend_rearm_outputs()` clears it,
  after a fresh confirmed disable of both wheels. The caller is the same as
  for the enable boundary. Break before make compares against the confirmed
  direction.
- Readiness is reported as separate fields (`oamr_zd_app_readiness()`, the
  `ready` member of the debug snapshot, and the `app_zd_readiness` RAM block
  in the board image). The fields are the app-init result, the encoder source
  (real or fake) and its readiness, observation freshness per wheel, the
  output state, whether the output is real, the enable boundary, and whether
  a permit provider is present and granting.
- ENCODER_SUSPECT: when a wheel's confirmed output is non-zero and no encoder
  edge arrives for `encoder_suspect_window_us`, the wheel latches with the
  cause. A count jump or a raw value beyond the timer width latches it as
  well. The wheel output is held at zero, the feedback reads not valid, a
  FEEDBACK_LOST fault carries the cause, and the rearm clears it. The window
  `OAMR_ZD_DEV_ENCODER_SUSPECT_WINDOW_US` (500 ms) is a development
  parameter. Nobody has tuned it: TODO(Evans), set it from the measured
  breakaway time.
- Lab measurement sheet: [option-b-measurement-sheet.md](option-b-measurement-sheet.md).

## What is where

| Part | Path | Runs on |
|---|---|---|
| Quadrature accumulation (wrap, sign, jumps, no-edge) | `firmware/drive/zd_pwm_encoder/src/zd_quadrature.c` | portable |
| Per-wheel controller (feedforward, PID with anti-windup, low-speed estimator, dither, ripple table) | `.../src/zd_wheel_ctrl.c` | portable |
| Output rules and no-output adapter | `.../src/zd_output.c` | portable |
| Backend (`oamr_drive_backend_ops_t`) | `.../src/zd_pwm_encoder_backend.c` | portable |
| Lab values (starting references) | `.../include/oamr/zd_lab_config.h` | portable |
| Topic validation, event log, telemetry | `.../src/zd_app.c` | portable |
| Encoder timers, real adapter (inactive) | `boards/stm32/OpenAMRobot/App/Src/app_zd_board.c` | board |
| Drive glue, mailbox | `boards/stm32/OpenAMRobot/App/Src/app_drive_zd.c` | board |
| Test permit provider (**host and SIL only**) | `.../src/zd_test_provider.c` | never in an image |

The drive core (`firmware/drive_core`) is shared with Option A and is
unchanged.

## Build

Presets (`boards/stm32/OpenAMRobot/CMakePresets.json`):

| Preset | Encoders | Use |
|---|---|---|
| `zd_pwm_encoder-Release` | not configured (counter reads fail, FEEDBACK inhibit) | default Option B image |
| `zd_pwm_encoder-Debug` | not configured | debugging |
| `zd_pwm_encoder-encpins-Release` | TIM3 on PB4/PB5, TIM23 on PF0/PF1 (**candidate pins**) | encoder bring-up once the pins are released |
| `zd_pwm_encoder-renode-Debug` | fake counters from the RAM mailbox | Renode only, never on the robot |

```bash
cd boards/stm32/OpenAMRobot
cmake --preset zd_pwm_encoder-Release && cmake --build build/zd_pwm_encoder-Release
```

micro-ROS. The Option B topic set needs 14 publishers and 3 subscriptions,
which is more than the Option A libmicroros allows. Build it with its own
meta:

```bash
OAMR_UROS_META=colcon-zd.meta tools/uros/build_libmicroros.sh /path/uros_zd
cmake --preset zd_pwm_encoder-Release -B build/zd-uros \
      -DOAMR_BASE_UROS=ON -DOAMR_UROS_DIR=/path/uros_zd
cmake --build build/zd-uros
```

The Option A images do not change: they keep `colcon.meta`, and the Option B
fields exist only when `OAMR_UROS_ZD` is set.

## Host contract

Transport, node name and QoS follow the H723 base image (USART3, 115200
baud). The node is `base_controller`, and the controller id in the status
message is `stm32h723_base_zd`.

| Topic | Type | Direction | QoS | Notes |
|---|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | in | reliable | linear.x and angular.z only; see validation below |
| `/odom/unfiltered` | `nav_msgs/Odometry` | out | as the base image | wheel odometry, 0.46 m track |
| `/imu/data_raw` | `sensor_msgs/Imu` | out | as the base image | created; **not published**: this board has no IMU data yet (H5) |
| `/imu/mag` | `sensor_msgs/MagneticField` | out | best effort | created for message compatibility; **never published with invented data** |
| `/debug/left`, `/debug/right` | `geometry_msgs/Vector3` | out | best effort, 50 Hz | x target rpm, y measured rpm, z accumulated counts |
| `/debug/pwm` | `geometry_msgs/Vector3` | out | best effort, 50 Hz | x left, y right signed controller PWM (0..1023 scale) |
| `/debug/tune` | `geometry_msgs/Twist` | in | reliable | legacy mapping, see below |
| `/debug/enc_cal` | `std_msgs/Float32MultiArray` | in | reliable | 36 left + 36 right ratios |

`/debug/openloop` (raw PWM on both motors) is **not** provided. It is the
legacy powered-debug path and is not in the Option B topic list.

**`/cmd_vel` validation.** Any non-finite field is rejected, as is
|linear.x| > 2 m/s, |angular.z| > 10 rad/s, or any non-zero
linear.y/z or angular.x/y. A rejected message changes nothing and leaves a
`CMD_REJECTED` entry in the log. A message inside those bounds but above the
drive ceiling (0.5 m/s, 1 rad/s proposed) is accepted and clamped by the
drive core.

**`/debug/tune` mapping** (legacy): linear.x, y, z set kp, ki, kd for both
wheels. angular.x > 0 sets the right-wheel output gain (0 < g <= 2).
angular.y > 0 sets kff. angular.z >= 0 sets the dither amplitude. The whole
set is validated first and nothing is applied if any field is bad.

**`/debug/enc_cal`**: fewer than 72 values, or any value outside
[0.5, 2.0] or not finite, rejects the whole message and keeps both tables.
Values beyond 72 are ignored (legacy behaviour).
