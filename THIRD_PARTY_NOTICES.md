# Third-party notices

This file lists third-party work that source files of this repository, or the Teensy
images built from it, are derived from. It does not replace the LICENSE and NOTICE files
(`LICENSE`, `LICENSE-Apache-2.0`, `NOTICE.md`, `LICENSING.md`). Each derived file keeps its
own licence header and a statement of the OpenAMRobot changes.

The two `linorobot2` sections below are taken from the same file on the Option B branches
(PR #87, blob `15d4e57`). The PJRC Wire section was added for the Teensy portable image
(fix3.4, 21 Dec 2026), the PJRC Encoder section and the portable sketch entry with the
port to PR #95 (22 Dec 2026).

## linorobot2_hardware_stm32

- Upstream: https://github.com/krinkin/linorobot2_hardware_stm32, branch
  `stm32`, commit `3123b90846c1f7c8bde5f30d67cffe7ac99c084b`.
- Licence: Apache License 2.0 (the upstream `LICENSE` at that commit; no upstream
  `NOTICE` file). Copyright its contributors. A copy of the licence is in
  `LICENSE-Apache-2.0`.
- Derived files (modified by OpenAMRobot, 2026; ported from C++ to C11 for the Option B
  backend, also used by the Teensy portable image):
  - `firmware/drive/zd_pwm_encoder/include/oamr/zd_quadrature.h`,
    `firmware/drive/zd_pwm_encoder/src/zd_quadrature.c`: from
    `firmware_stm32/Inc/encoder_math.h` (modular counter delta, seeding). Changes, as
    stated in the file header: C11, velocity moved to `zd_wheel_ctrl`, count-jump
    rejection, the no-edge interval and a wrapping 32-bit position.
  - The structure of the Option B control step (encoder read, per-wheel PID, PWM and
    direction output at 50 Hz, independent of the host link) follows
    `firmware_stm32/Src/control_loop.cpp`.
- Not on this branch: the STM32 board file `boards/stm32/OpenAMRobot/App/Src/app_zd_board.c`
  listed in the PR #87 version of this file (encoder and PWM timer set-up from
  `firmware_stm32/Src/stm32_encoder.cpp` and `stm32_motor.cpp`). It carries the same terms
  where it exists.

## linorobot2_hardware

- Upstream: https://github.com/linorobot/linorobot2_hardware.
- Licence: Apache License 2.0 (no upstream `NOTICE` file). Copyright (c) 2021 Juan Miguel
  Jimeno. A copy of the licence is in `LICENSE-Apache-2.0`.
- Already present in this repository as the deployed Teensy overlay
  (`boards/teensy_4_0/linorobot2_overlay`, see `NOTICE.md` and its README).
- Derived files (modified by OpenAMRobot, 2026; ported to C11):
  `firmware/drive/zd_pwm_encoder/include/oamr/zd_wheel_ctrl.h`,
  `firmware/drive/zd_pwm_encoder/src/zd_wheel_ctrl.c` (PID with back-calculation
  anti-windup, velocity feedforward, small-window velocity estimator, dither, encoder
  ripple table, from the overlay's `lib/pid/pid.cpp` and `src/firmware.ino`).
- `boards/teensy_4_0/portable_zd/firmware.ino`: derived from the linorobot2 `firmware.ino`
  (Copyright (c) 2021 Juan Miguel Jimeno, Apache-2.0 header kept). Substantially modified by
  OpenAMRobot in 2026 to use the portable C drive controller and the Teensy board adapter
  (`teensy_zd_board.cpp`), as stated in its header. Compiled into the Teensy portable image.

## PJRC Wire library (Teensy 4, `WireIMXRT`)

- Upstream: the `Wire` library of PJRC Teensyduino 1.60, as shipped in the PlatformIO
  package `framework-arduinoteensy` 1.160.0 (platform `teensy@5.1.0`, pinned in
  `boards/teensy_4_0/linorobot2_overlay/firmware/platformio.ini`); public source
  https://github.com/PaulStoffregen/Wire (that repository has no `LICENSE` file; the terms
  are in the file headers).
- Not stored in this repository. `boards/teensy_4_0/portable_zd/build.sh` copies the
  framework's Wire library unchanged into the build tree; `patch_wire_recovery.py` then
  modifies one file, `WireIMXRT.cpp`, which is compiled into the Teensy portable image.
- Copyright (c) 2014-2017, Paul Stoffregen, paul@pjrc.com. `WireIMXRT.cpp` has no licence
  banner of its own; its terms are those of the companion `WireIMXRT.h`, reproduced here
  verbatim:

  ```text
  Wire Library for Teensy LC & 3.X
  Copyright (c) 2014-2017, Paul Stoffregen, paul@pjrc.com

  Development of this I2C library was funded by PJRC.COM, LLC by sales of
  Teensy and related products.  Please support PJRC's efforts to develop
  open source software by purchasing Teensy or other PJRC products.

  Permission is hereby granted, free of charge, to any person obtaining a copy
  of this software and associated documentation files (the "Software"), to deal
  in the Software without restriction, including without limitation the rights
  to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
  copies of the Software, and to permit persons to whom the Software is
  furnished to do so, subject to the following conditions:

  The above copyright notice, development funding notice, and this permission
  notice shall be included in all copies or substantial portions of the Software.

  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
  IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
  FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
  AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
  LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
  OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
  THE SOFTWARE.
  ```

- **Modification by OpenAMRobot (2026, fix3.3):** in `WireIMXRT.cpp` the body of
  `TwoWire::force_clock()` (bus recovery, run by `wait_idle()`) is replaced by a call to
  `oamr_wire_force_clock()`, and a header comment naming the change and this file is
  added at the top of the file (fix3.4). Nothing else in the Wire library is changed.
- `oamr_wire_force_clock()` in `boards/teensy_4_0/portable_zd/teensy_zd_board.cpp` (MIT)
  closely adapts PJRC's recovery sequence (SDA/SCL pads to GPIO, released high, up to nine
  SCL pulses until SDA is released, pads back to LPI2C) and changes how the GPIO direction
  register is written (one bit, interrupts masked) and which pins it accepts. That portion
  is also covered by the PJRC notice above.
- The other files of the Wire library keep their own headers and terms unchanged.
- Distribution: a Teensy portable HEX or ELF contains this modified PJRC code. Distribute
  it together with this notice (it can accompany an existing HEX without changing its
  hash).

## PJRC Encoder library

- Upstream: PJRC Encoder library, http://www.pjrc.com/teensy/td_libs_Encoder.html, as
  vendored in linorobot2_hardware `firmware/lib/encoder/encoder.h` (see `NOTICE.md`).
- File: `boards/teensy_4_0/linorobot2_overlay/lib/encoder/encoder.h`. Both Teensy builds
  copy it into the build tree (`firmware-teensy-gate-a.yml` for the deployed overlay,
  `boards/teensy_4_0/portable_zd/build.sh` for the portable image), so both images contain
  its code.
- Copyright (c) 2011,2013 PJRC.COM, LLC - Paul Stoffregen <paul@pjrc.com>. MIT terms,
  reproduced here verbatim from the file header:

  ```text
  Encoder Library, for measuring quadrature encoded signals
  http://www.pjrc.com/teensy/td_libs_Encoder.html
  Copyright (c) 2011,2013 PJRC.COM, LLC - Paul Stoffregen <paul@pjrc.com>

  Permission is hereby granted, free of charge, to any person obtaining a copy
  of this software and associated documentation files (the "Software"), to deal
  in the Software without restriction, including without limitation the rights
  to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
  copies of the Software, and to permit persons to whom the Software is
  furnished to do so, subject to the following conditions:

  The above copyright notice and this permission notice shall be included in
  all copies or substantial portions of the Software.

  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
  IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
  FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
  AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
  LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
  OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
  THE SOFTWARE.
  ```

- **Modification by OpenAMRobot (2026):** `getRPM()` uses the period method for low-speed
  resolution (the window closes only on a new edge; 150 ms without an edge reads as 0 rpm),
  as stated in the file header. The portable image reads only the count (`read()`).
- Distribution: a Teensy HEX or ELF contains this code. Distribute it together with this
  notice.
