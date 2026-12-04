# Option B lab measurement sheet (ZBLD and AS5040 on the H723)

*For Evans and a second operator. Fill in by hand. Nothing on this sheet is a
measured value until someone writes it in. Every electrical and polarity value
is blank on purpose. Task RC2-F03.*

**Holds before any powered step**

- **Supply limit hold.** The ZBLD.C20-120L2R is rated 24 V +-20 %, so its upper
  limit is 28.8 V. The battery pack reaches 29.2 V when full. Do not power a
  ZBLD from the pack until Evans clears this hold.
- **Zero command coasts.** Option B has no brake. Zero command means zero duty
  and direction NONE, so the wheel coasts. That is not a stop function, and
  this sheet does not test one.
- **No physical output in the image.** The output pins and their conditioning
  are not released. Every image uses the no-output adapter, and no image
  links a permit provider. Part 3 needs an image built after both are
  released.

| Field | Value |
|---|---|
| Date, operators | |
| Firmware commit SHA (`git rev-parse HEAD`) | |
| CMake preset | |
| Effective flags (from `compile_commands.json`: `OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER_BUILD`, `OAMR_ZD_ENCODER_PINS`, `OAMR_ZD_FAKE_COUNTERS`) | |
| Toolchain (`arm-none-eabi-gcc --version`) | |
| Image size (`arm-none-eabi-size`: text, data, bss) | |
| Board serial, encoder serials (L, R) | |

## Part 1: de-energized (no supply connected)

| Check | Expected | Seen | OK |
|---|---|---|---|
| Visual: connectors, crimps, strain relief, no loose strands | | | |
| Continuity: encoder L A, B, GND to the H723 pins in the released map | | | |
| Continuity: encoder R A, B, GND to the H723 pins in the released map | | | |
| Encoder supply and the H723 3.3 V rail are not shorted to GND | | | |
| No continuity between ZBLD motor U/V/W or Hall and the H723 | | | |
| Speed-command conditioning fitted per the released schematic (reference) | | | |
| Direction conditioning fitted per the released schematic (reference) | | | |
| COM reference wired per the released schematic | | | |

## Part 2: logic powered, actuator supply isolated

Only the H723 and the encoders are powered. The ZBLD supply is disconnected
and locked out. Image: `zd_pwm_encoder-encpins-Release` (encoder timers on the
candidate pins), only after the pins are released.

**Readiness reported by the image** (`app_zd_readiness` RAM block, or the
debug topics):

| Field | Seen |
|---|---|
| `init_status`, `app_init_ok` | |
| `encoder_source` (1 real, 2 fake), `encoder_source_ready` | |
| `observation_fresh` L / R | |
| `encoder_suspect` L / R | |
| `output_state` (0 NOT_READY, 1 READY, 2 UNCERTAIN), `output_real` | |
| `outputs_enabled`, `permit_present`, `permit_granted` | |

**Encoder hand-turn test.** Mark the wheel. Turn one full wheel revolution
forward by hand, slowly, then one full revolution back. Read the signed
accumulated counts from `/debug/left` and `/debug/right` (field z), or from
`app_zd_mailbox.position` with a debugger.
The counts per wheel revolution are the encoder counts per motor revolution
times the delivered gear ratio. Both of those are still to confirm.

| Wheel | Direction | Position before | Position after | Difference | Expected sign | OK |
|---|---|---|---|---|---|---|
| Left | forward 1 rev | | | | | |
| Left | back 1 rev | | | | | |
| Right | forward 1 rev | | | | | |
| Right | back 1 rev | | | | | |

**Conditioned output signals on the scope.** Use these rows only with an
image that has the real output adapter and the outputs released. Otherwise
leave them blank and write "no output image".

| Duty requested | Speed-command voltage at the ZBLD input, drivers disconnected | Reference point | Notes |
|---|---|---|---|
| 0 % | | | |
| 25 % | | | |
| 50 % | | | |
| 75 % | | | |
| 100 % | | | |

| Signal | Level for FWD | Level for REV | Level for NONE | COM reference |
|---|---|---|---|---|
| Left direction inputs | | | | |
| Right direction inputs | | | | |

| Output pins and conditioning (released map) | |
|---|---|
| Left speed pin, timer, channel | |
| Right speed pin, timer, channel | |
| Left FWD / REV pins | |
| Right FWD / REV pins | |
| Conditioning circuit reference | |

## Part 3: powered commissioning (owned by Evans)

Evans owns this part. Do not start it until the supply limit hold is cleared,
the pins and conditioning are released, and the owner's permit provider is
merged.

| Field | Value |
|---|---|
| ZBLD supply voltage measured at the driver (against the 28.8 V limit) | |
| Supply source and how the 28.8 V limit is held | |
| Wheels off the ground (yes / no) | |
| `/odom/unfiltered` rate seen on the host (`ros2 topic hz`) | |
| `/imu/data_raw` rate seen on the host | |
| `/debug/left`, `/debug/right`, `/debug/pwm` rates seen on the host | |
| Further steps and results (Evans) | |

Signatures: operator ______ second operator ______ Evans ______
