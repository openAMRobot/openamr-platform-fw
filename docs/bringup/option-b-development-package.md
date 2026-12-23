# Option B development package — portable Teensy firmware and physical bring-up

## Objective and current status

The deliverable is the **existing Teensy robot driving under the shared portable controller**,
then fixing observed problems through supervised bench iterations. The previously deployed
`linorobot2_overlay` stays separate and is **INCOMPATIBLE with the direct FWD/REV harness**; it is not a rollback image
for that harness.

New implementation: `boards/teensy_4_0/portable_zd/`. It contains the real GPIO/PWM adapter,
a main-loop 50 Hz controller plus an independent 1 ms hardware-timer output cutoff and
the micro-ROS application. Shared C interfaces and logic
remain in `firmware/drive_core/` and `firmware/drive/zd_pwm_encoder/`; the Teensy board owns
only clock, encoders, GPIO/PWM and transport glue.

**Status on 14 December 2026 (Stage 1 motion limits):**

- Evans approved the Stage 1 bench motion limits (0.30 m/s, 0.6 rad/s, 0.45 m/s rim;
  0.3/0.5 m/s² and 1.0/1.5 rad/s²). They are in commit
  `8006fa19ce0933bf28e38cc37c2edca7666886e4` on the PR branch.
- At that commit, on Composio x86_64 Debian 13 (GCC 14.2.0, ASan/UBSan), `tests/host/common` 1/1,
  `tests/host/drive` 11/11 and the Python suite (14 tests) pass. `test_zd_backend` now pins the
  limits, the clamp and the ramp rates.
- A full `build.sh` from a fresh public clone of that commit (PlatformIO 6.2.0, Teensy 5.1.0,
  ARM GCC 11.3.1) produced `firmware.hex` SHA-256
  `a7ef160032ecc87587a6c34adabd68abaf5b096d50ffdf93d3376dfa7a4d0390` and `firmware.elf` SHA-256
  `6c8eb60e357c0ead8dc340004b38a45d3b45347b7bdc2d586bd0c5a3009dbb5c`. This is the image for the
  Stage 1 bench session. The same full build of `5e5527e` reproduced the 11 December HEX byte
  for byte, so the new hash comes from the limit change.
- The 11 December artifact below (`0f583024…`) is superseded and must not be flashed.
- Ubuntu 24.04 reproduction is still pending. No flashing or physical test of this image is
  recorded.

**Status on 11 December 2026:**

- Source and build instructions are in the user-authorised private build snapshot
  `Evans-Kwashie/openamrobot-teensy-build-snapshot`, not in the organisation repository.
- **11/11 host-test projects pass with ASan/UBSan on Composio x86_64 Debian 13** at final
  snapshot `6aaebbf5eb18b7a5b19230d89d88936e79933d49`, including the actual Teensy adapter
  with mocked Arduino/PIT/GPIO/encoders. Ten board scenarios cover cutoff, exact timing,
  deliberate recovery, invalid commands, GPIO preemption and cutoff during provider rearm.
- Independent Claude Opus 5.5 reviews found and rechecked the watchdog, recovery and GPIO
  race defects. At production snapshot `78aa885`, the focused review reported no remaining
  high/medium source defect. Later test-only changes use a null-in-production rearm hook.
- Final application build succeeded with ARM GCC 11.3.1 / PlatformIO Teensy 5.1.0.
  `firmware.hex` SHA-256: `0f583024d644b6a2afd625edfe55307e940d03d30bae7bf628e1e87470dc9cb1`.
  `firmware.elf` SHA-256: `93ae3c8024ef99874ccaf1e5dc7115ad579302212fe0f8ef5388d61dd2d1555a`.
  The backend compiles once and the test-only provider is excluded from the board image.
  Earlier build attempts and intermediate artifacts are preserved separately, not promoted.
- Ubuntu 24.04 reproduction remains pending: the actual remote build host is Debian 13.
- No new image has been flashed and no physical motion has been tested with this code.
- The H723 no-output development work remains separate and does not block Teensy bring-up.

Read the [development decision](option-b-development-decision.md), the
[Teensy build/operator guide](../../boards/teensy_4_0/portable_zd/README.md) and the
[powered bring-up record](teensy-powered-bringup-record.md).

## Verified host tests

Current environment: Composio x86_64 Debian 13, GCC/G++ 14.2.0, CMake 3.31.6,
Ninja 1.12.1, Python 3.13.18. The build is remote Linux, not Termux. Ubuntu 24.04
reproduction remains a separate pending requirement.

```bash
cmake -S tests/host/drive -B build/host/drive-sanitize -G Ninja \
  -DOAMR_SANITIZE=ON -DCMAKE_BUILD_TYPE=Debug
cmake --build build/host/drive-sanitize
ctest --test-dir build/host/drive-sanitize --output-on-failure \
  --no-tests=error --timeout 60
```

Result: **11/11 projects passed**, including the actual Teensy board adapter and:

- odometry invalidation/reseed on feedback failure and implausible counts;
- 200 ms command watchdog with valid stationary feedback;
- known disconnect immediately disables outputs;
- deliberate `/debug/enable`, live host and two accepted encoder observations;
- fresh command after enabling; no enable from command or agent connection alone;
- >2 s host-session loss requires deliberate re-enable;
- no automatic resume after disconnect or feedback/output fault;
- direction-change neutral and output adapter failure integrity;
- controller acceleration from zero rather than an abrupt full-duty step.

An earlier broader `python3 tools/ci/run_host_tests.py` run passed **14 modules** and failed
to build the unrelated **diagnostics** module because `test_fault_capture.c` uses
`CHECK(!"literal")`, rejected by Clang as `-Wstring-conversion`. That separate failure is
not represented as a full host-suite pass.

## Board configuration

- Teensy 4.0, two ZBLD drivers, AS5040 A/B at 3.3 V.
- Left PWM/FWD/REV **1/20/21**; right **5/6/8**.
- Encoder A/B **14/15** left and **11/12** right.
- **0.46 m track**, **0.20 m wheel diameter**, **1,024 counts/wheel revolution**.
- Existing series lead-acid batteries measured just over 27 V; no DC-DC.
- ZBLD 28.8 V maximum remains an engineering note only.

The PJRC reader applies the deployed left A/B inversion once. Both portable counter channels
are 32-bit on Teensy; there is no TIM3/TIM23 truncation or second inversion.

## Output and enable behaviour

- The real adapter is compiled in; **outputs are disabled at boot**.
- `/debug/enable true` requests arming, not motion. `false` disables immediately.
- Enable requires live host, output adapter ready and two accepted counter observations.
- A new `/cmd_vel` is required after enabling. A command never arms by itself.
- The normal controller runs at 50 Hz. A 1 ms PIT ISR cuts physical outputs on loop,
  command or host expiry even when micro-ROS blocks the main loop.
- No command for 200 ms produces neutral/zero duty; known disconnect disables immediately.
- Stage 1 bench motion limits (approved 14 December 2026): **0.30 m/s**, **0.6 rad/s** and
  **0.45 m/s** wheel rim; **0.3/0.5 m/s²** linear and **1.0/1.5 rad/s²** angular
  acceleration/deceleration. The 0.5 m/s compile-time ceiling is unchanged.
- More than 2 s without host activity latches disabled and needs deliberate re-enable.
- `/debug/openloop` is not exposed and cannot bypass the provider.
- FWD/REV never overlap and direction changes pass through neutral.
- Zero duty means coast, not physical braking or a certified stop function.

## Ubuntu 24.04 build

```bash
python3 -m pip install --user platformio
boards/teensy_4_0/portable_zd/build.sh /tmp/openamrobot-teensy-build
```

The script creates an isolated pinned linorobot2 source tree, applies the deployed
configuration/encoder dependencies and new portable application, then builds with
`pio run -e teensy40`. It does not upload. Preserve the complete build log, compiler version,
source-tree manifest, and `firmware.hex` SHA-256.

For the H723 no-output development image only:

```bash
cd boards/stm32/OpenAMRobot
cmake --preset zd_pwm_encoder-Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build --preset zd_pwm_encoder-Release
python3 ../../../tools/ci/test_check_stm32_release.py
python3 ../../../tools/ci/check_stm32_release.py zd_pwm_encoder build/zd_pwm_encoder-Release
python3 ../../../tools/ci/check_stm32_memory.py --profile retained \
  build/zd_pwm_encoder-Release/OpenAMRobot.elf
```

The H723 real output adapter remains blocked pending actual pins, timer allocation,
conditioning and authorised permit provider. Candidate encoder pins are not a release.

## Physical sequence

1. Verify wiring/polarity and boot-disabled outputs; keep a recorded portable_zd image recoverable
   (not the overlay on the direct FWD/REV harness).
2. Wheels supported: encoder sign/scale, no command before enable, low forward/reverse/turn,
   zero command, timeout, disconnect and deliberate re-enable.
3. Record a signed L3 no-load result and every failed attempt/correction.
4. Only then request and perform a loaded L4 bench run, followed by on-robot L5 evidence.
5. Iterate until actual driving is correct; no host result substitutes for this evidence.

## RC.2 timing and ArmStatus

The 11 December RC.2 code freeze is already reached. Treat this new physical-bring-up change
as a declared candidate/exception requiring owner review and affected-gate reruns, not as an
already-frozen artifact. Firmware host/SIL receipts are due 11 December, qualification and
hardware-package review 16 December, independent acceptance 17 December and release decision
18 December. Missing evidence must be explicitly deferred by the release authority.

Interfaces #49 remains Proposed. With arms fitted, both arms require a fresh valid accepted
STOWED only (Alex, 12 Dec, OD-6); CARRY is future work, state before base motion; stale, invalid, UNKNOWN or OTHER blocks and STOP
never auto-resumes. An arm-free base-only run must be recorded as such. CARRY is future work (OD-6); its limits and
footprint remain unapproved and unused.
