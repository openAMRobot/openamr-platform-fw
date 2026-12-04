# Third-party notices

This file lists third-party work that source files of this repository are
derived from. It does not replace the LICENSE and NOTICE files.

## linorobot2_hardware_stm32

- Upstream: https://github.com/krinkin/linorobot2_hardware_stm32, branch
  `stm32`, commit `3123b90846c1f7c8bde5f30d67cffe7ac99c084b`.
- Licence: Apache License 2.0. Copyright its contributors.
- Derived files (modified by OpenAMRobot, 2026; ported from C++ to C11 for
  the STM32H723 Option B backend):
  - `firmware/drive/zd_pwm_encoder/include/oamr/zd_quadrature.h`,
    `firmware/drive/zd_pwm_encoder/src/zd_quadrature.c`: from
    `firmware_stm32/Inc/encoder_math.h` (modular counter delta, seeding).
  - `boards/stm32/OpenAMRobot/App/Src/app_zd_board.c`: encoder timer and
    PWM timer set-up follows `firmware_stm32/Src/stm32_encoder.cpp` and
    `firmware_stm32/Src/stm32_motor.cpp` (HAL encoder mode TI12, x4).
  - The structure of the Option B control step (encoder read, per-wheel PID,
    PWM and direction output at 50 Hz, independent of the host link) follows
    `firmware_stm32/Src/control_loop.cpp`.

## linorobot2_hardware

- Upstream: https://github.com/linorobot/linorobot2_hardware.
- Licence: Apache License 2.0. Copyright (c) 2021 Juan Miguel Jimeno.
- Already present in this repository as the deployed Teensy overlay
  (`boards/teensy_4_0/linorobot2_overlay`, see its README).
- Derived files (modified by OpenAMRobot, 2026; ported to C11):
  `firmware/drive/zd_pwm_encoder/include/oamr/zd_wheel_ctrl.h`,
  `firmware/drive/zd_pwm_encoder/src/zd_wheel_ctrl.c` (PID with
  back-calculation anti-windup, velocity feedforward, small-window velocity
  estimator, dither, encoder ripple table, from the overlay's
  `lib/pid/pid.cpp` and `src/firmware.ino`).
