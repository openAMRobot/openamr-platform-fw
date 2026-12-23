# Teensy portable firmware — powered bring-up record

> **Historical (15 Dec 2026, image `8006fa1`, 500 ms watchdog).** Superseded by the
> 22 Dec 2026 port of the #100 production fixes (200 ms command watchdog, stall
> supervisor, acknowledged enable). Results on the old image do not count for the new
> one; a new record with the new image hash is required before any powered session.

**Do not use this template as evidence before the session. Fill every result from observation.**
Host tests and compilation do not authorise or prove powered motion.

## Identity and approval

- UTC date / session: **planned bench session Tue 15 Dec 2026 — not yet approved for power**
- Pre-flash evidence prepared: 14 Dec 2026 (UTC), Stage 1 motion-limit rebuild
- Robot and configuration: existing Teensy robot; **arm-free base-only** proposed. If arms are fitted, do not proceed without a fresh accepted STOWED only (Alex, 12 Dec, OD-6); CARRY is future work, chain.
- PR branch / firmware source commit: `feat/teensy-portable-zd-bringup` / `8006fa19ce0933bf28e38cc37c2edca7666886e4` (draft PR #95, Stage 1 limits). A later commit that changes only `docs/` leaves the image unchanged; any other change needs a rebuild and a new hash.
- Source manifest of the PR-changed files at that commit (same method as the 11 Dec manifest): `9e8b565779e84365fc1b4594e15975047a6944553f0a3433f3ffdc5653130647`
- Firmware HEX SHA-256: `a7ef160032ecc87587a6c34adabd68abaf5b096d50ffdf93d3376dfa7a4d0390`
- Firmware ELF SHA-256: `6c8eb60e357c0ead8dc340004b38a45d3b45347b7bdc2d586bd0c5a3009dbb5c`
- Toolchain / build command / build log: PlatformIO 6.2.0, Teensy 5.1.0, ARM GCC 11.3.1 on x86_64 Debian 13 (Composio remote sandbox); fresh public clone at `8006fa1`, `bash boards/teensy_4_0/portable_zd/build.sh <empty directory>` with micro-ROS built from scratch; log `teensy-build-8006fa1.log` SHA-256 `c3acd47f2d56979a9c5310bc93381dd7f2b3c44df5641ac2e1830574bb156d1b` in evidence bundle `openamrobot-teensy-stage1-8006fa1.tar.gz` SHA-256 `969dd8156d697ca2e646c43db4cd396273ad69d7be082eb713d5169eaec40f0a`. The same full build of `5e5527e` reproduced the 11 Dec HEX byte for byte. Ubuntu 24.04 reproduction remains a required follow-up.
- Firmware Stage 1 motion limits (approved by Evans, 14 Dec 2026): 0.30 m/s linear, 0.6 rad/s angular, 0.45 m/s wheel rim; 0.3/0.5 m/s² linear and 1.0/1.5 rad/s² angular acceleration/deceleration. Unchanged: 0.5 m/s compile-time ceiling, 500 ms command watchdog, rejection of |linear.x| > 2.0 m/s, |angular.z| > 10 rad/s and non-zero holonomic fields.
- Superseded, **do not flash**: the 11 Dec image with the earlier 0.5 m/s / 1.0 rad/s limits, HEX `0f583024d644b6a2afd625edfe55307e940d03d30bae7bf628e1e87470dc9cb1`, ELF `93ae3c8024ef99874ccaf1e5dc7115ad579302212fe0f8ef5388d61dd2d1555a` (snapshot `6aaebbf5eb18b7a5b19230d89d88936e79933d49`, PR head `5e5527e8378e2cb17167b42916af12e76b1645b0`, manifest `b1c6521e509e1d138b957934934b60d092226a0be2fc2217e59f7785cb53c176`). The PR description still links that bundle.
- Actual supply measurement and wiring record: **REQUIRED BEFORE POWER** — do not infer the previous >27 V reading as today's measurement.
- Operator / independent observer: **TO BE NAMED**
- Electrical owner's written session approval: **REQUIRED — NOT GRANTED BY THIS DOCUMENT**
- Platform lead / second required human approval for safety-path implementation: **REQUIRED**
- Independent power-removal method and responsible person: **TO BE NAMED AND REHEARSED**
- Wheels supported / loaded bench / on robot: **L3 wheels supported off ground only**
- Maximum linear/angular command and test duration: **PROPOSED FOR REVIEW** — initial 0.05 m/s and 0.20 rad/s maximum, one bounded motion per step; lower limits may be chosen by the electrical owner. The firmware clamps larger commands to the Stage 1 limits above. No continuous driving from one-shot commands.
- Known-good recoverable overlay image and hash: **REQUIRED — identify and read back before flashing**

## Pre-power checks

| Check | Expected | Observed | Result |
|---|---|---|---|
| Image to flash | SHA-256 `a7ef160032ecc87587a6c34adabd68abaf5b096d50ffdf93d3376dfa7a4d0390`, not the superseded `0f583024…` | | |
| Left motor wiring | PWM 1, FWD 20, REV 21 | | |
| Right motor wiring | PWM 5, FWD 6, REV 8 | | |
| Left encoder | A14 / B15, 3.3 V signals | | |
| Right encoder | A11 / B12, 3.3 V signals | | |
| Boot outputs | Both PWM = 0, all FWD/REV inactive | | |
| Initial `/cmd_vel` | Cannot arm or move | | |
| Hand-turn left | Forward sign correct; 1,024 counts/rev | | |
| Hand-turn right | Forward sign correct; 1,024 counts/rev | | |
| Encoder observations | Two accepted reads before enable completes | | |

Record the initial Teensy topic graph and confirm no unintended `/cmd_vel` publisher is active.

## No-load powered checks (RC.2 L3)

Use a low command agreed in the session approval. Keep the independent stop available.
`STOP` below means zero command/disable and coast unless an independent physical stop is used;
it is not a braking-distance claim.

| Step | Action | Expected observation | Actual / verdict |
|---|---|---|---|
| 1 | Connect agent only | No outputs enabled, no motion | |
| 2 | Publish `/cmd_vel` without enable | Still no motion | |
| 3 | `/debug/enable true`, no new command | Qualifies only; no motion | |
| 4 | New low forward `/cmd_vel` | Both wheels forward; correct sign and count direction | |
| 5 | Zero `/cmd_vel` | Neutral/zero PWM and coast | |
| 6 | Low reverse | Neutral between directions; both wheels reverse | |
| 7 | Low left/right turn | Correct differential wheel direction | |
| 8 | Stop command traffic while main loop and host remain live | At 500 ms, neutral; session may remain armed for a valid fresh command | |
| 9 | New command after timeout | Only normal fresh-command behaviour, no stale restart | |
| 10 | Stop/disconnect agent | Immediate command clear and output disable | |
| 11 | Reconnect agent | No automatic motion; deliberate enable required | |
| 12 | `/debug/enable false` | Immediate neutral/disable | |
| 13 | Block the supervised main-loop operation beyond 21 ms without a fresh command | PIT cutoff neutralises outputs despite blocked micro-ROS work; deliberate enable required | |
| 14 | Keep loop alive but withhold valid host activity beyond 2 s | Neutral/disable; reconnection alone cannot resume | |
| 15 | Disconnect encoder / simulate implausible count only if authorised | Output inhibit and deliberate re-enable required | |

Example commands, only after the exact session has been approved:

```bash
ros2 topic pub --once /debug/enable std_msgs/msg/Bool '{data: true}'
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  '{linear: {x: 0.05}, angular: {z: 0.0}}'
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}'
ros2 topic pub --once /debug/enable std_msgs/msg/Bool '{data: false}'
```

These one-shot commands are not a driving controller. Use a bounded, supervised publisher for
motion commands and record the actual command rate and maximum values.

## Fault-and-fix log

| Attempt | Observed physical behaviour / failed evidence | Cause established | Change and source hash | Rerun result |
|---:|---|---|---|---|
| 1 | | | | |

## Loaded bench (L4) and on-robot (L5)

Separate signed record required for each stage. Include load/support, arms configuration,
valid STOWED only (Alex, 12 Dec, OD-6); CARRY is future work, producer if arms are fitted, speed limits, route/space, observer, stop
performance actually observed, failures and explicit continuation approval. Never mark L4 or
L5 from host, Renode, Gazebo or an L3 result.

Final verdict / remaining limitations / next test:
