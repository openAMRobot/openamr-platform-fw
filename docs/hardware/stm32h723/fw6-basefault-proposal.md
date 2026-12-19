# FW-6 and the BaseFault codes: a proposal

Status: **a proposal for the group-18001 registry owner** (platform-fw #10 / interfaces #30). **No code is allocated here** and none is produced by the firmware yet: the faults list of `/base/status` has no battery entry
today ([micro-ros-status](micro-ros-status.md) section 3). The ROS status mapping (which `BaseStatus.state`, which `readiness`) is still to do.

Start from what interfaces PR #38 already has (owner, 18 Dec): **18008 BMS_COMM_LOST** and **18009 BMS_FAULT**. Where they fit, they are used as they are; the detailed FW-6 bits stay in the board's own record
(`board_bms_record.fw6_faults`, [daly-bms-can](daly-bms-can.md) section 6). The wording of #38 decides what the two codes mean; the fit below is the reading of the firmware worker.

## The four FW-6 bits

| FW-6 bit | As built | Proposed BaseFault | Fit |
|---|---|---|---|
| `BMS_STALE` 0x02 | no accepted data-ID-2 reply of the BMS for 3 poll periods (just over 3 s at 1000 ms); with the Life rule ON also a frozen Life counter | **18008 BMS_COMM_LOST** | fits |
| `LOW_BATTERY` 0x01 | the voltage (the BMS, else A) is at or below 22.4 V | **gap**: no code for "battery low"; proposed name LOW_BATTERY | gap |
| `DISAGREE` 0x04 | the BMS and A differ by more than 1.0 V (clears at 0.8 V) | **gap**: proposed name BATTERY_SOURCES_DISAGREE | gap |
| `NO_VOLTAGE` 0x08 | neither the BMS nor A gives a valid voltage | **gap**: proposed name BATTERY_VOLTAGE_UNKNOWN | gap |
| (not produced) a fault or alarm reported by the BMS in 0x0409 / 0x040E | decoded and stored only; **no alarm-to-motion mapping is made from the model** (owner, 18 Dec) | **18009 BMS_FAULT** would fit it | unused today |

A new `BaseFault.source` for the battery (the existing values are command, host link, motor driver, safety input, config) is a gap as well. Nothing here allocates an ID or a source value.

## Simultaneous bits

- **One BaseFault per set bit**, in the order of the codes; each is independent. The usual pairs: BMS_STALE with LOW_BATTERY (A is low as well), BMS_STALE with BATTERY_VOLTAGE_UNKNOWN (A is invalid as well), and
  BATTERY_SOURCES_DISAGREE together with LOW_BATTERY at the moment one source drops before the other follows.
- The faults list holds 16 at most (`OAMR_BASE_FAULT_MAX`); more than that is 18015 FAULT_LIST_OVERFLOW (four battery bits cannot cause it alone).

## Clearing

| Bit | Clears when |
|---|---|
| BMS_STALE | a fresh accepted data-ID-2 reply (with the Life rule ON: one that advances Life) |
| LOW_BATTERY | the voltage is at or above threshold + hysteresis (22.4 V + 0.5 V = 22.9 V) |
| DISAGREE | the difference is at or below 1.0 V - 0.2 V = 0.8 V |
| NO_VOLTAGE | any source is valid again |

A BaseFault of these four is **ACTIVE while the bit is set and gone when it clears**; it does not latch (`lifecycle` ACTIVE, not LATCHED), because the supervisor is the latch: see below.

## Motion inhibit

- **Every bit inhibits motion** (`inhibits_motion` true; severity FAULT): an enabled drive gets the **quick stop** (stop cause battery), an enable request is refused while **any** FW-6 fault remains, and **after the
  recovery nothing restarts: a fresh enable request is required** ([zlac-motion-path](zlac-motion-path.md) section 5). So the faults clear, but the status keeps `recovery` REQUIRED until the fresh enable.
- A stale BMS inhibits **even when A is fresh and healthy** (owner, 18 Dec); a stale BMS with A also low behaves the same.
- Before the first FW-6 update after boot the inhibit is true with **no** bit set (the battery state is not known yet): the list is empty and the base is not ready; whether this needs its own entry (the nearest is
  BATTERY_VOLTAGE_UNKNOWN) is a question for the registry owner.

## Questions for the registry owner

1. Do 18008 and 18009 mean what is assumed here (BMS silent / BMS reports a fault)?
2. Codes and names for the three gaps, and a source value for the battery.
3. Does a low battery belong to a group other than 18001 (a power group)?
4. The mapping to `BaseStatus.state` and `readiness` (DEGRADED or FAULTED while any bit is set).
