# Teensy 4.0 portable ZBLD firmware — real-output physical bring-up

This is the new portable-controller application for the **existing Teensy robot**. It is
separate from `linorobot2_overlay` (Gate A image). The overlay is **INCOMPATIBLE with the direct FWD/REV harness**: its
generic two-input driver drives the direction pins push-pull (it can hold both DIs LOW = RUN
at boot) and its stop zeroes only PWM, which is unwired in Stage 1. Never flash it, or use it
as a rollback image, while FWD/REV are wired directly to the ZBLD.C20; it stays valid only for
its original interface. The new image
contains the real PWM/FWD/REV adapter and is intended to progress through supervised
powered driving, not to remain a no-output demonstration.

## Board configuration

| Function | Left | Right |
|---|---:|---:|
| PWM, 3 kHz / 10-bit | 1 | 5 |
| FWD | 20 | 6 |
| REV | 21 | 8 |
| Encoder A/B | 14 / 15 | 11 / 12 |

Track **0.46 m**, wheel diameter **0.20 m**, **1,024 counts per wheel revolution**. The PJRC
reader owns the deployed A/B inversion; the portable accumulator uses full signed 32-bit
counts and does not invert them again. AS5040 A/B must remain at **3.3 V**, never 5 V.

## Control behaviour

- Real outputs exist in this build, but are **disabled at boot and on every known disconnect**.
- `/debug/enable` `true` is the deliberate operator enable request. It does not issue motion.
  After any cutoff it is accepted only **200 ms or more after a `false`** that acknowledged
  the latch (one attempt per acknowledgement); a repeated `true` while armed is ignored, and
  a link loss drops an unused acknowledgement.
- Two accepted counter observations and a live host are required before outputs can enable.
- A **new** `/cmd_vel` after enabling is required; a command alone never arms the controller.
- Stage 1 bench motion limits (approved by Evans, 14 Dec 2026): **0.30 m/s** linear,
  **0.6 rad/s** angular and **0.45 m/s** wheel rim speed; acceleration/deceleration
  **0.3/0.5 m/s²** linear and **1.0/1.5 rad/s²** angular. Larger in-range commands are
  clamped; |linear.x| > 2.0 m/s, |angular.z| > 10 rad/s or a non-zero holonomic field is
  rejected. The 0.5 m/s compile-time ceiling is unchanged.
- The normal controller runs at 50 Hz. A 1 ms hardware PIT ISR cuts physical outputs on
  control-loop, command or host expiry even while micro-ROS blocks the main loop.
  Timer allocation failure leaves the board uninitialised and outputs disabled.
- No fresh command for **200 ms** latches neutral (CMD-VEL-TIMEOUT; was 500 ms before the
  22 Dec port). The previous command's age is checked when its replacement arrives, so the
  cut is at ≥ 200 ms whatever the PIT phase; recovery needs a deliberate re-enable.
- No encoder progress for **200 ms** from the first drive of a request puts both outputs
  neutral (stall supervisor, cause bit 9; net progress only, counts first seen after the
  window cannot renew it).
- More than **2 s** without host activity requires deliberate re-enable.
- Agent reconnection, fresh commands or a recovery by themselves never resume motion.
- FWD/REV changes pass through neutral and zero duty; no direct FWD↔REV transition.
- `/debug/openloop` is not exposed. It cannot bypass the enable provider.
- `/debug/pwm.z = 1` means software output enable is active, **not physical motion proof**.
- Neutral/zero duty means coast, not braking or an emergency stop.

## Operator topics

| Topic | Type | Purpose |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | Differential command, only after deliberate enable |
| `/debug/enable` | `std_msgs/Bool` | `true`: request enable; `false`: disable immediately |
| `/debug/tune` | `geometry_msgs/Twist` | Existing controller tuning mapping |
| `/debug/enc_cal` | `std_msgs/Float32MultiArray` | 36 left + 36 right ripple ratios |
| `/odom/unfiltered` | `nav_msgs/Odometry` | Published only while pose is valid |
| `/debug/left`, `/debug/right` | `geometry_msgs/Vector3` | Target RPM, measured RPM, accumulated counts |
| `/debug/pwm` | `geometry_msgs/Vector3` | Signed controller PWM; z = software enabled |

The deployed micro-ROS USB serial transport, 115200 baud, CycloneDDS and domain 0 remain.

## Safety structure

- **Timing.** Safety time is GPT1, free-running at 24 MHz. The 50 Hz control tick runs in
  its own interrupt (`IRQ_SOFTWARE`, priority 160), paced by the 1 ms safety PIT (priority
  64); USB, XRCE, Wire and telemetry run in the sketch loop and cannot delay it. Every
  micro-ROS call is bounded by the next 20 ms frame.
- **Foreground.** Once enabled, a sketch loop silent for **100 ms** latches neutral (cause
  bit 8), whether the PIT or the resumed loop sees it first.
- **Cutoff causes** (`safety_cutoff_mask`): 0 command, 1 host, 2 control tick, 3 link,
  4 setup, 6 PIT gap, 7 clock, 8 sketch loop, 9 stall. A latched ISR keeps evaluating; a
  rearm rechecks real time, host age and an overdue ISR under one mask.
- **Faults.** Every fatal vector (faults, NMI, unattached IRQs, the thermal panic IRQ 64)
  runs the stack-free motor kill first, then the core's crash handler. Enable is refused if
  any slot is unwrapped.
- **Safe levels.** Each of the six motor outputs has a compile-time safe level (LOW, HIGH or
  HIGH-Z, `teensy_zd_safe_level.h`), used by the boot hook (`startup_middle_hook`, before
  the USB delay), every neutral path and the fault kill. Default: FWD/REV (20/21 left, 6/8
  right) wired directly to the ZBLD.C20 DI inputs (10 kΩ to +5 V inside the drive, DI to
  COM = RUN, manual V1.02 §4.1.2): **off = HIGH-Z** (input, no pull or keeper), **run =
  LOW, open drain**; never driven HIGH. A reversal releases the running pin before the
  other is pulled LOW, so FWD and REV are never both on. PWM 1/5 (not wired in Stage 1)
  stay safe LOW. Reset is not Hi-Z: the NXP reset pad state is GPIO input with the keeper
  enabled (pad `0x10B0`) until the early hook clears it, and firmware cannot define the DI
  level in ROM boot, the bootloader or a brown-out. An unpowered Teensy can be back-fed by a
  live drive through the pad clamps and pull both DIs LOW (= RUN). Mitigation: power order
  (Teensy first, drives last; drives off first) and the independent DC cut-off of each
  drive. Teensy 4.0 pads are not 5 V tolerant: with the logic powered and a pin off, about
  0.15 mA per pin flows from the drive's 10 kΩ into the clamp diode (accepted for the bench).
- **Wire.** The build patches PJRC `WireIMXRT.cpp` (pinned SHA-256) so bus recovery cannot
  write a motor pin; a restart reasserts the safe levels. Licence and attribution of the
  patched PJRC file and the other third-party code in the image: `THIRD_PARTY_NOTICES.md`.
- **IMU.** A sample is published only after a clean read, an accepted gyro calibration and
  per-axis stale/range checks; recovery is bounded.

CI (`firmware-teensy-portable-zd.yml`) builds this image and checks the linked ELF for each
of these properties; the artifact carries HEX, ELF, notices, licences and `SHA256SUMS`.

## Build on Ubuntu 24.04

From the repository root:

```bash
python3 -m pip install --user platformio
boards/teensy_4_0/portable_zd/build.sh /tmp/openamrobot-teensy-build
sha256sum /tmp/openamrobot-teensy-build/firmware/.pio/build/teensy40/firmware.hex
```

The script creates an isolated source tree at the pinned linorobot2 commit, applies the
unchanged deployed dependencies and the portable adapter, then runs `pio run -e teensy40`.
It does not upload. Preserve the printed source tree hashes, compiler version, complete
build log and artifact SHA-256 with the bench record.

**Current environment note:** Android PlatformIO cannot obtain the Teensy toolchain binary;
that is an environment failure, not a source/build pass. Use the supported Ubuntu runner.

## Powered sequence

1. Keep a recoverable image whose hash is recorded. With direct FWD/REV wiring the rollback
   image is a recorded portable_zd image, **not** the overlay (Gate A): it is incompatible.
2. Confirm the exact new image hash, actual pin wiring, direct FWD/REV wiring (off = HIGH-Z,
   run = LOW),
   3.3 V encoder signals and independent power-removal method.
3. Wheels supported off the ground; operator and observer present; low command limit agreed.
4. Boot: both PWM pins and all FWD/REV pins must be inactive.
5. Hand-turn each wheel: verify sign and 1,024 counts per wheel revolution.
6. Connect the agent; confirm that commands alone cannot move either wheel.
7. Send `/debug/enable true`, then a fresh low forward command; verify left and right signs.
8. Exercise low forward, reverse, turn and zero command; log targets, measured RPM and PWM.
9. Stop command traffic for 200 ms and confirm a latched neutral; stop the agent and confirm
   immediate disable. Reconnect and verify no resume without `false`, 200 ms, `true`.
10. Only after a signed no-load pass, proceed to loaded bench and then on-robot low-speed
    driving, recording each physical fault, correction and rerun.

These steps require a separately written powered-session approval with operator, observer,
setup, limits, source/artifact identity and stop method. Host tests are not permission for
motion or physical safety acceptance.
