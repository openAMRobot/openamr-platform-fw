# Teensy 4.0 portable ZBLD firmware — real-output physical bring-up

This is the new portable-controller application for the **existing Teensy robot**. It is
separate from `linorobot2_overlay`, which remains the known-working fallback. The new image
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
- No fresh command for **200 ms** forces neutral/zero duty (CMD-VEL-TIMEOUT, fix3.2; was 500 ms).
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

1. Retain the recoverable known-good overlay image and its recorded hash.
2. Confirm the exact new image hash, actual pin wiring, active-high direction polarity,
   3.3 V encoder signals and independent power-removal method.
3. Wheels supported off the ground; operator and observer present; low command limit agreed.
4. Boot: both PWM pins and all FWD/REV pins must be inactive.
5. Hand-turn each wheel: verify sign and 1,024 counts per wheel revolution.
6. Connect the agent; confirm that commands alone cannot move either wheel.
7. Send `/debug/enable true`, then a fresh low forward command; verify left and right signs.
8. Exercise low forward, reverse, turn and zero command; log targets, measured RPM and PWM.
9. Stop command traffic for 200 ms and confirm neutral; stop the agent and confirm immediate
   disable. Reconnect and verify no resume without another deliberate enable.
10. Only after a signed no-load pass, proceed to loaded bench and then on-robot low-speed
    driving, recording each physical fault, correction and rerun.

These steps require a separately written powered-session approval with operator, observer,
setup, limits, source/artifact identity and stop method. Host tests are not permission for
motion or physical safety acceptance.
