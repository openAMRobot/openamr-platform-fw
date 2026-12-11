# Teensy portable firmware — powered bring-up record

**Do not use this template as evidence before the session. Fill every result from observation.**
Host tests and compilation do not authorise or prove powered motion.

## Identity and approval

- UTC date / session:
- Robot and configuration: existing Teensy robot; arm-free base-only / arms fitted (choose):
- Source commit and complete dirty-tree source SHA-256 manifest:
- Firmware artifact SHA-256:
- Toolchain / build command / build log:
- Actual supply measurement and wiring record:
- Operator / independent observer:
- Electrical owner's written session approval:
- Platform lead / second required human approval for safety-path implementation:
- Independent power-removal method and responsible person:
- Wheels supported / loaded bench / on robot:
- Maximum linear/angular command and test duration:
- Known-good recoverable overlay image and hash:

## Pre-power checks

| Check | Expected | Observed | Result |
|---|---|---|---|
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
| 8 | Stop command traffic | At 500 ms, neutral and output disabled | |
| 9 | New command after timeout | Only normal fresh-command behaviour, no stale restart | |
| 10 | Stop/disconnect agent | Immediate command clear and output disable | |
| 11 | Reconnect agent | No automatic motion; deliberate enable required | |
| 12 | `/debug/enable false` | Immediate neutral/disable | |
| 13 | Disconnect encoder / simulate implausible count only if authorised | Output inhibit and deliberate re-enable required | |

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
valid STOWED/CARRY producer if arms are fitted, speed limits, route/space, observer, stop
performance actually observed, failures and explicit continuation approval. Never mark L4 or
L5 from host, Renode, Gazebo or an L3 result.

Final verdict / remaining limitations / next test:
