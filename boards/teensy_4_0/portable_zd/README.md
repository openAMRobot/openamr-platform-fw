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
- **Re-enable after any cutoff (fix3.4):** `/debug/enable false`, wait **≥ 200 ms**, then
  `/debug/enable true` and a fresh `/cmd_vel`. A `true` without such a `false` (for example
  one queued before the trip) is refused, and each `false` allows one attempt. A `false`
  sent before an agent disconnect does not count after the reconnect (fix3.5). A `true`
  while already enabled is ignored: it does not restart any deadline.
- **No-feedback supervisor (fix3.4):** from the first non-zero output of a motion request,
  each wheel must show **2 counts** of progress in the commanded direction within
  **200 ms**; otherwise both outputs go neutral, the board latches cause **bit 9** in `[24]`
  and the wheel shows suspect `0x08`. Dither zeros, repeated commands, rocking or
  wrong-sign counts and single steps above 64 counts do not restart the window; only net
  progress past the reading of the last progress counts (fix3.5). A wheel
  target at or below 0.1 rpm is zero demand (not driven). At 0.05 m/s, 1,024 counts/rev,
  an edge is expected every 12.3 ms (16 counts per window); a steady wheel request below
  about 0.006 m/s trips by design. Development values, not measured breakaway times
  (`zd_lab_config.h`).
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
| `/debug/left`, `/debug/right` | `geometry_msgs/Vector3` | Target RPM, measured RPM, PJRC reader count (raw, as on the fallback; the odometry accumulator is `/debug/encoders` [1]/[9]) |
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
| 7 | suspect | 15 | suspect | `OAMR_ZD_SUSPECT_*` (1 no edge, 2 jump, 4 wrap, 8 no progress for a motion request) |

| Index | Meaning |
|---:|---|
| 16 | odometry samples taken for publication (fresh, ≤ 40 ms old) |
| 17 | odometry `rcl_publish` returned OK (not host receipt) |
| 18 | publish errors, **all topics together** |
| 19 / 20 | telemetry deferrals / cycles that replaced unpublished messages |
| 21 | short or failed `I2Cdev::readBytes` (wrapped reads only) |
| 22 | prepared cycles without an IMU sample (any reason, incl. backoff) |
| 23 | longest `imu.getData()` call, µs (normally nonzero) |
| 24 / 40 | cutoff causes that latched / causes seen while already latched (bit 0 command, 1 host, 2 control tick, 3 link, 4 setup, 5 trace, 6 PIT gap, 7 clock, 8 sketch loop silent ≥ 100 ms; since fix3.3 bit 8 is also recorded in 40; 9 no encoder progress for a motion request, fix3.4) |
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
| 41 | longest interval between two **control ticks**, µs (nominal 20,000); 41–43 and 47 are one locked snapshot |
| 42 | longest interval between two **safety PIT** callbacks, µs (nominal 1,000) |
| 43 | longest interval between two sketch loop passes, µs |
| 44 | longest connected-mode loop pass (ping, spin, telemetry), µs |
| 45 | reason the last IMU sample was withheld (bit 0 read, 1 calibration, 2 warm-up, 3 stale axis, 4 range) |
| 46 | gyro calibration accepted (1) |
| 47 | control ticks run |

Reading it: edges stay 0 while a wheel is turned → no serviced pin interrupts at the Teensy
pin for that wiring state (look at supply, cable, connector; no ISR counts is not proof that
no voltage transitions reached the pin — scope it). Edges on one channel only → the channel
**without** activity is the suspect one; the decoded count only rocks by ±1. Raw moves but
`/debug` z does not → firmware.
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
fix3.3: the resumed pass, a command, host activity or an enable request first checks the old
stamp in the same IRQ-masked section, so **every completed gap of ≥ 100000 µs latches**,
whatever the PIT phase; an enable request that ends such a gap is refused.
Any foreground wait of 100 ms or more while enabled (Wire timeout path, USB write wait,
IMU restart) therefore trips by design. The command and 2 s host watchdogs and the 21 ms
control-tick cutoff are separate. Measured maxima: indices 41–44.

### Safe level of the motor outputs, boot and reset state (fix3.2)

Each of the six motor outputs has a compile-time **safe level** — LOW, HIGH or HIGH-Z (GPIO
input, no pull, no keeper) — in `teensy_zd_safe_level.h`. The one table is applied by
`startup_middle_hook` (before the core's ~300 ms USB delay and before C++ constructors), by
`setup()`, by every neutral path (PIT cutoff, the latched PIT every 1 ms, disable, refused or
zero-duty writes; the PWM pad is detached from FlexPWM) and by the T1 fault kill rows. Since
fix3.3 a write in the direction a wheel is already running only updates the duty (no neutral
notch, no GPIO/FlexPWM remux); a reversal or a start from neutral still passes through the
safe level. The
build default is the **direct ZBLD.C20 wiring**: FWD/REV (20/21 left, 6/8 right) **off =
HIGH-Z, run = LOW, open drain** (latch LOW, pad DSE 7 | ODE, no pull or keeper; never driven
HIGH); PWM 1/5 (not wired in Stage 1) safe LOW. A reversal releases the running pin before
the other one is pulled LOW, so FWD and REV are never both on. CI fails if the linked table
differs from the expected levels (`2,2,2,2,0,0`), or if the boot hook and the kill-row
builder do not read the same table. Trace images print the linked levels in the banner
(`safe level pin:level 20:Z 21:Z 6:Z 8:Z 1:L 5:L run L`).

> **Direct wiring.** Each ZBLD.C20 DI is pulled to +5 V by 10 kΩ inside the drive; DI to
> COM = RUN; FWD and REV together are forbidden (manual V1.02 §4.1.2). Teensy 4.0 pads are
> not 5 V tolerant: while off, about 0.15 mA per pin flows from the drive's 10 kΩ into the
> pad clamp diode (accepted for the bench). Power the Teensy before the drives and switch
> the drives off first. The fix3.1 active-high levels (safe LOW, run HIGH) remain only for
> an interface, by `-D`; the build warns for them.

From reset until the hook (ROM boot, clocks), and during reflash or brown-out, the pads are
inputs with the reset keeper and firmware cannot define the drive inputs. **Design and verify
an inactive state on each side of the actual interface**: identify the conditioning between
each Teensy pin and FWD/REV/VAR, prove both direction inputs inactive and the speed input at
zero demand through power sequencing, reset, reflash, fault and loss of logic. Do not fit
pull-downs from FWD or REV to COM: on these terminals that requests motion.

**I2C bus recovery (fix3.3).** PJRC Wire's `TwoWire::force_clock()` (run by `wait_idle()`
when the bus stays busy > 16 ms) did unmasked read/modify/writes of the whole GPIO6
direction register, which also holds motor pins 20, 21 and 1: a PIT cutoff between its read
and write could be undone (a HIGH-Z pin driven again). `build.sh` builds a project copy of the
framework Wire whose `force_clock()` calls the board's `oamr_wire_force_clock()`: SDA/SCL
only, each GDIR read/modify/write with interrupts masked, a motor pin refused; afterwards,
and after the IMU's `Wire.begin()` restart, the six outputs go back to their safe levels
when the board is latched or its outputs are disabled; while enabled (fix3.4), each wheel
the board last left neutral is put back at its safe level and a wheel being driven is not
touched. Licence and attribution of the patched PJRC file: `THIRD_PARTY_NOTICES.md`. CI checks the patched source and the linked code
(`tools/ci/check_teensy_wire_recovery.py`).

### Variant F (fault injection, fixture only)

Built only by a manual workflow run (`fault_fixture_image=true`) into the separate artifact
`FAULT-INJECTION-FIXTURE-ONLY-F`. Use only with both motors unplugged **and** both drive DC
inputs isolated, agent stopped before boot. On the console: `ARM F`, then within 5 s
`FAULT T` (left PWM pin 1 at 10 % with all directions at their safe level, then the thermal
panic IRQ 64) or `FAULT H` (left REV pin 21 at the run level with PWM safe, then a HardFault). Refused unless the fault kill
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
2. Confirm the exact new image hash, actual pin wiring, direct FWD/REV wiring (off = HIGH-Z,
   run = LOW),
   3.3 V encoder signals and independent power-removal method.
3. Wheels supported off the ground; operator and observer present; low command limit agreed.
4. Boot: both PWM pins and all FWD/REV pins must be inactive.
5. Hand-turn each wheel: verify sign and 1,024 counts per wheel revolution.
6. Connect the agent; confirm that commands alone cannot move either wheel.
7. Send `/debug/enable true`, then a fresh low forward command; verify left and right signs.
   After any cutoff: `false`, ≥ 200 ms, `true`, fresh command (fix3.4).
8. Exercise low forward, reverse, turn and zero command; log targets, measured RPM and PWM.
9. Stop command traffic for 200 ms and confirm neutral; stop the agent and confirm immediate
   disable. Reconnect and verify no resume without another deliberate enable.
10. Only after a signed no-load pass, proceed to loaded bench and then on-robot low-speed
    driving, recording each physical fault, correction and rerun.

These steps require a separately written powered-session approval with operator, observer,
setup, limits, source/artifact identity and stop method. Host tests are not permission for
motion or physical safety acceptance.
