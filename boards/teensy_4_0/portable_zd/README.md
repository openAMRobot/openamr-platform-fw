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

### Encoder and telemetry evidence (`/debug/encoders`, fix3.1)

`std_msgs/Float32MultiArray`, best effort, nominally 10 Hz (every fifth prepared telemetry
cycle; it is last in the queue and can be deferred or replaced). 48 float32 values;
counters are since boot and lose unit precision above 2^24. Use deltas, not absolute values.

| Index | Left | Index | Right | Meaning |
|---:|---|---:|---|---|
| 0 | raw | 8 | raw | PJRC reader count = `/debug/left|right` z (as on fallback f7e52cbc) |
| 1 | position | 9 | position | portable odometry accumulator (seeded, net steps > 512/tick rejected) |
| 2, 3 | edges A, B | 10, 11 | edges A, B | serviced pin-change interrupts, pins 14/15 (left), 11/12 (right) |
| 4, 5 | level A, B | 12, 13 | level A, B | input level when sampled (pull-up: 1 when floating) |
| 6 | valid | 14 | valid | last encoder sample accepted by the portable layer |
| 7 | suspect | 15 | suspect | `OAMR_ZD_SUSPECT_*` (1 no edge, 2 jump, 4 wrap) |

| Index | Meaning |
|---:|---|
| 16 | odometry samples taken for publication (fresh, ≤ 40 ms old) |
| 17 | odometry `rcl_publish` returned OK (not host receipt) |
| 18 | publish errors, **all topics together** |
| 19 / 20 | telemetry deferrals / cycles that replaced unpublished messages |
| 21 | short or failed `I2Cdev::readBytes` (wrapped reads only) |
| 22 | prepared cycles without an IMU sample (any reason, incl. backoff) |
| 23 | longest `imu.getData()` call, µs (normally nonzero) |
| 24 / 40 | cutoff causes that latched / causes seen while already latched (bit 0 command, 1 host, 2 control tick, 3 link, 4 setup, 5 trace, 6 PIT gap, 7 clock, 8 sketch loop silent ≥ 100 ms) |
| 25 | fault kill installed on every fatal vector at boot (1) |
| 26 / 27 | transport writes / reads cut by the 20 ms frame deadline (**counts, not timings**) |
| 28 | short I2C reads during the last gyro calibration attempt |
| 29 / 30 | most serviced A+B edges in one control tick, left / right |
| 31 / 32 | ticks above 6,400 edges/s over the measured tick interval (diagnostic only) |
| 33 / 34 | IMU samples that passed all checks (eligible, not delivered) / withheld attempts |
| 35 | stale IMU axes now (bit 0–2 gyro x,y,z; 3–5 accel x,y,z) |
| 36 | stale-axis events |
| 37 / 38 | IMU restart attempts / restarts whose `startSensor()` returned true |
| 39 | encoder jumps rejected from odometry (both wheels) |
| 41 | longest interval between two **control ticks**, µs (nominal 20,000) |
| 42 | longest interval between two **safety PIT** callbacks, µs (nominal 1,000) |
| 43 | longest interval between two sketch loop passes, µs |
| 44 | longest connected-mode loop pass (ping, spin, telemetry), µs |
| 45 | reason the last IMU sample was withheld (bit 0 read, 1 calibration, 2 warm-up, 3 stale axis, 4 range) |
| 46 | gyro calibration accepted (1) |
| 47 | control ticks run |

Reading it: edges stay 0 while a wheel is turned → no signal at the Teensy pin (supply,
cable, connector) **for that wiring state**. Edges on one channel only → that channel is
dead; the decoded count only rocks by ±1. Raw moves but `/debug` z does not → firmware.
16 > 0 but no `/odom/unfiltered` on the host → transport/QoS; 16 = 0 → look at 6/7, 14/15.
The per-pin counts are serviced interrupts, not a lossless edge capture (changes can coalesce).

The trace images (A, B) print the same encoder evidence on the USB console every 500 ms
while no agent has been seen: `E L(14/15) edgesA … edgesB … levelAB … raw … pos …`.

### Timing structure (T3, fix3.1)

The 50 Hz control tick runs in its own interrupt (`IRQ_SOFTWARE`, priority 160), paced by
the 1 ms safety PIT (priority 64) on the free-running GPT1 clock. USB, XRCE, Wire and
telemetry run in the sketch loop and **cannot delay it**; every board entry point the sketch
calls masks only the control IRQ while it touches controller state. After the first
deliberate enable, the 1 ms safety PIT checks the last sketch-loop pass on every callback:
**100 ms without a pass latches neutral** (cause bit 8, fix3.2) at the first serviced
callback at or after the deadline; a late pass cannot clear it, only a deliberate re-enable.
Any foreground wait of 100 ms or more while enabled (Wire timeout path, USB write wait,
IMU restart) therefore trips by design. The command and 2 s host watchdogs and the 21 ms
control-tick cutoff are separate. Measured maxima: indices 41–44.

### Boot and reset state

`startup_middle_hook` drives the six motor pins LOW as GPIO outputs before the core's
~300 ms USB delay and before C++ constructors; `setup()` then configures PWM. From reset
until that hook (ROM boot, clocks), and during reflash or brown-out, the pads are inputs:
**the drive inputs need external pull-downs** (FWD, REV and PWM/speed to the drive COM) for a
defined inactive state.

### Variant F (fault injection, fixture only)

Built only by a manual workflow run (`fault_fixture_image=true`) into the separate artifact
`FAULT-INJECTION-FIXTURE-ONLY-F`. Use only with both motors unplugged **and** both drive DC
inputs isolated, agent stopped before boot. On the console: `ARM F`, then within 5 s
`FAULT T` (left PWM pin 1 at 10 % with all directions LOW, then the thermal panic IRQ 64) or
`FAULT H` (left REV pin 21 HIGH with PWM 0, then a HardFault). Refused unless the fault kill
is installed on every vector. LED pin 13 goes HIGH just before the fault as a timing marker.
After the ~8 s crash wait the board resets and prints the CrashReport.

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
