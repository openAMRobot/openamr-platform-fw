# H723 drive build profiles

Option A Release uses the optimized compiler profile and
`OAMR_ZLAC_DEVELOPMENT_CALIBRATION=ON`. The output directory contains
`build-profile.json`, with mode `development_calibration` and the unconfirmed
required inputs. Turn the development setting off and CMake rejects Option A
while those inputs remain open. The linked binary can also be checked with
`python3 tools/ci/check_stm32_release.py zltech_canopen <build-dir> --qualify-production`.
Ordinary Release checking still verifies the selected backend and the absence
of test inputs.

## Option A fitted inputs

The vendor references below use the ZLAC8015D CANopen Routine V1.07
(2025-07-16, labelled V4.0). Evans owns approval for the fitted Option A
hardware and the V4.2 interpretation.

| Input | Source | Units | Proposed | Measured | Confirmation | Owner | Build usage |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Track | Robot description DRIVE-TRACK placeholder | m | 0.400 | Pending | Unconfirmed | Evans | Wheel mixing and odometry |
| Loaded wheel radius | Owner input cited in A85-4 | m | 0.098 | Pending on fitted A | Unconfirmed | Evans | Wheel mixing, twist and odometry |
| Encoder scale and gear interpretation | Routine p. 42 for 6064h; wheel-side relationship unmeasured | counts per wheel revolution | 16,384; no additional gear multiplier assumed | Pending | Unconfirmed | Evans | Odometry and position-jump threshold |
| Left/right signs | Proposed mounting interpretation | ±1 | +1 / −1 | Pending | Unconfirmed | Evans | Forward-positive feedback and targets |
| Speed units | Routine pp. 36, 42; 2026h subindex conflict | r/min per increment | Target 1; feedback 0.1 | Pending on V4.2 | Unconfirmed | Evans | Command conversion and measured twist |
| Fitted speed and motion limits | App development values | r/min, rad/s, m/s², rad/s² | Target 1000 r/min; plausible feedback 1100 r/min; yaw speed 1.0 rad/s; linear acceleration 0.5 m/s²; yaw acceleration/deceleration 2.0/3.0 rad/s² | Pending | Unconfirmed | Evans | Target conversion, feedback validation and software ramp |
| 2000h and 1017h | D-24 proposal; Routine pp. 27, 30 | ms | Communication loss 250; producer heartbeat 100 | Pending | Unconfirmed for V4.2 | Evans | Pending read-back; reported separately from the consumer timeout |
| 6041h, 2026h and X0 | Routine pp. 36, 38, 41 | bytes, subindex, enumerations | 6041h U16 candidate; 2026h:05/:06 and X0 2026h:03/2030h:02 require rulings | Pending | Unconfirmed for V4.2 | Evans | Pending read-back and qualification gate |
| Read-back and freshness budgets | D-24 and development timing inputs | ms | SDO response 50, read-back age 5000, heartbeat age 300, feedback age 60 | Pending | Unconfirmed as fitted thresholds | Evans | Read-back scheduling and age classification |

## Project ceilings and lab measurements

P-03 rc.2 H13 sets the 0.5 m/s project linear ceiling. Option A also uses it
as the per-wheel rim ceiling. The project travel deceleration input is
1.5 m/s². These bounds are in the development build independently of fitted
measurements.

Option B's lab track is 0.46 m. The Option A development profile and its SIL
fixture use the 0.400 m Option A placeholder.
