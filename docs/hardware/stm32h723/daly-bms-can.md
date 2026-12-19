# Daly BMS on FDCAN2 and the FW-6 low-battery rule (Phase 2, step 2.3)

Status: **step 2.3 as built and run in Renode only; nothing here has been seen on a real BMS.** The firmware polls the Daly BMS DL-R10K-FTJ on
FDCAN2, decodes what it answers, judges whether the data are fresh, and turns the pack voltage (the BMS, or the A input when the BMS is stale)
into the FW-6 low-battery fault and a **motion inhibit request**. It does not touch the drive: the drive path takes the request later (section 7).
The model it was run against is in [renode-h723](../../guides/renode-h723.md#the-daly-bms-model).

Sources: Daly's "KVMS internal network CAN protocol, customer version 2026" (cited below as "the sheet"; the first of its three worksheets,
"real-time information", rows as given; the other two worksheets, which are hidden in the file, hold a J1939-style balance-capacity request and
generic EV-BMS state tables and are **not** used), the owner's facts of 17 Dec (board number 1, FDCAN2 at 250 kbit/s, internal 120 ohm
terminator, battery in use 20 to 27.6 V, FW-6 threshold 22.4 V or higher, the A input as the diagnostic backup), the pin and clock documents
([phase2-pins](phase2-pins.md)). The older Daly V1.0 layout (0x18 | 0x90 to 0x98, platform-fw #51) is a different protocol and is **not** used or
accepted. The owner approved publishing the identifiers and scalings here; the sheet itself and its full text are not part of the repository.

## 1. What runs, in what order

Once per main-loop pass, after the A reading (board_loop.c calls board_bms_poll() next to board_drive_poll(); two lines, a clearly separated call):

1. the protocol status and the error counters of FDCAN2 are read (bus-off, error-passive, TEC and REC);
2. every frame in the receive queue is given to the decoder with its receive time (the 64-bit clock, taken in the interrupt);
3. when the poll is due, the bus is healthy (started, not bus-off) and the transmit side is idle (the previous query has left), the query is sent;
4. the BMS freshness and the A input are given to FW-6; the result is kept (section 7) and the record `board_bms_record` is refreshed.

FDCAN1 is not touched (its callback forwards FDCAN2's interrupt to board_can2.c and otherwise behaves as before); FDCAN3 stays initialised and
never started. The hardware filter, queue and counters of FDCAN2 follow board_can.c: one classic mask filter on the extended identifier
0x04 | any data ID | 0x80 | board number (mask 0x1F00FFFF; the board number is a setting), everything else rejected, remote frames too; a 16-frame
software queue; frames and counters in `can2_stats` (same layout as `can1_stats`). **No automatic bus-off recovery** (open item 8): after
a bus-off the BMS goes stale and FW-6 inhibits motion until the controller is reset.

## 2. Settings

Every value that is not a fact is a named setting marked TODO(Evans). The CMake cache variables reach the compiler as NAME_BUILD and are range-checked
by CMake and again by the compiler (#error); the rest are in `Config/oamr_bms_config.h`.

| Setting | Default | Range | Source |
|---|---|---|---|
| OAMR_BMS_BOARD_NUMBER (CMake) | 1 | 1 to 127 | owner (board 1); the sheet marks the number with ** and gives no range; 0, the host 0x80 and the broadcast 0xFF are excluded |
| OAMR_BMS_POLL_PERIOD_MS (CMake) | 1000 | 100 to 10000 | **1000 ms is kept (owner, 18 Dec); the sheet shows 2 s** for the query ("send periodically", row 2); the range only catches a wrong unit; the highest safe rate is open question 5 and first power-up item 37. **No automatic fallback to 2 s:** at 3 stale periods a 2 s poll would also double the detection of a silent BMS from just over 3 s to just over 6 s; any change goes back to Evans |
| OAMR_BMS_STALE_PERIODS (CMake) | 3 | 1 to 10 | owner: stale = no reply for 3 poll periods |
| OAMR_BMS_REQUIRE_LIFE_PROGRESS (CMake) | **0 (off)** | 0 or 1 | owner, 18 Dec: **OFF by default** until Evans has checked on the real Daly that Life rolls on every 0x0402 frame (first power-up item 36); then set 1: no progression of the Life counter is not fresh. The rule is kept and switchable |
| OAMR_BMS_PACK_MAX_DV | 400 (40.0 V) | 0 = off | **kept at 400 dV (owner, 18 Dec)**: the decoder's plausibility ceiling of the pack voltage, above the 29.2 V full 8S pack and below the 43.07 V full scale of A. **300 dV (30.0 V) is a proposal only**: check it against real readings, tolerances and transients first. A larger reading is a refused frame, not a stored one. **A rejected reading is not an overvoltage protection**: it trips no circuit and stops nothing by itself; the charger CV is 27.6 V, and the Daly's own cell overvoltage setting is verified separately |
| OAMR_BMS_CURRENT_ABS_MAX_DA | 0 (off) | 0 = off | **off (owner, 18 Dec), TODO(Evans)** pending the fitted unit's documented range and measurements: the rating of the DL-R10K-FTJ is not in the sheet |
| OAMR_FW6_LOW_BATTERY_MV (CMake) | 22400 | 22400 or higher | owner: 22.4 V or higher. Below it: CMake refuses, the compiler stops (#error), and oamr_fw6_init() returns INVALID |
| OAMR_FW6_HYSTERESIS_MV (CMake) | 500 | 0 to 5000 | **owner, 18 Dec: the default** (0.5 V); the fault clears at threshold + this. A static assert keeps threshold + band at or below the 27.6 V charger voltage |
| OAMR_FW6_DISAGREE_MV | 1000 | - | **owner, 18 Dec: the default** (1.0 V); BMS and A differ by more than this: fault |
| OAMR_FW6_DISAGREE_HYSTERESIS_MV | 200 | below the limit | **owner, 18 Dec: the default** (0.2 V band); clears at limit minus this |

The CI image Release-Robot-921600 is built with non-default values (board 2, 500 ms, 4 periods, 23000 mV, 600 mV) and the Robot tests compare the record with them.

## 3. The frames (the sheet, sheet "real-time information")

Identifier (29 bit, extended): `0x04 | data ID | destination | source`, one byte each. The query is `0x0400FF80` (row 2: data ID 0, destination
0xFF = all boards, source 0x80 = the host; eight data bytes, all 0x00; the sheet writes the identifier as 0x400FF80). A reply is `0x04 | data ID | 0x80 | board`
(for example 0x04028001: data ID 2 of board 1). Multi-byte fields are **big-endian** (the sheet names them _H and _L). The "period" is what the sheet states for
the frame; whether the real BMS sends it once per query or keeps sending is open question 1.

| Data ID | Row | Sheet period | Content as decoded | Needs | Checked (refused otherwise) | Used by |
|---|---|---|---|---|---|---|
| 0x00 | 3 to 5 | 200 ms | cell voltages: Data0 = frame number (1, 2, ...), then 3 cells per frame, u16, 1 mV | 7 bytes | frame number 1 to 11 | diagnostics (33 cells at most) |
| 0x01 | 6 to 8 | 200 ms | cell temperatures: Data0 = frame number, then 7 sensors per frame, u8, raw - 40 = degrees | 8 bytes | frame number 1 to 4 | diagnostics; **positional**: the sheet's labels of the second frame skip "Temper9" (a typo, probably); sensor n of frame k is 7(k-1)+n |
| 0x02 | 9 | 200 ms | **total 0**: pack voltage u16 0.1 V (Data0-1); current u16, raw - 30000 = 0.1 A (Data2-3); SOC u16 0.1 % (Data4-5); Life u8 (Data6) | 7 bytes | SOC at most 100.0 %; pack voltage at most the ceiling setting; \|current\| at most the limit setting if set | **FW-6, freshness** |
| 0x03 | 10 | 1 s | total 1: power, energy, MOS, board and heater temperature, heater current | - | - | known, **not decoded** (counted) |
| 0x04 | 11 | 1 s | cell voltage statistics: max u16 mV, its cell number, min u16 mV, its cell number, difference u16 mV | 8 bytes | max not below min; difference not above max; cell numbers at most 33 | diagnostics |
| 0x05 | 12 | 1 s | temperature statistics: max (raw - 40), its sensor, min (raw - 40), its sensor, difference (1 deg) | 5 bytes | max not below min; sensor numbers at most 28 | diagnostics; the note of the sheet puts "offset -40" after the min sensor number, the min temperature is decoded with the offset like the max (a reading of the layout, open question 9) |
| 0x06 | 13 | 1 s | MOS states: charge, discharge, pre-charge, heater, fan, one byte each, **raw** | 5 bytes | none: the sheet does not give the coding | diagnostics |
| 0x07 | 14 | not given | status 1: battery state (0 idle, 1 charging, 2 discharging), charger detected (0/1), load detected (0/1), DO bits, DI bits | 5 bytes | the three codes | diagnostics |
| 0x08 | 15 | not given | status 2: cell count, NTC count, remaining capacity u32 mAh (Data2-5), cycle count u16 (Data6-7) | 8 bytes | cell count at most 33, NTC count at most 28 | diagnostics; **the byte order of the capacity is not stated** (the sheet gives "Remain Capacity1 to 4", no _H/_L): big-endian is assumed |
| 0x09 | 16 | 1 s | hardware and battery faults: eight flag bytes (voltage, temperature, current and SOC alarms; MOS, AFE, wiring, memory, communication, module faults; balance) | 8 bytes | none | stored raw; the sheet says it is sent by "energy-storage boards" (open question 2) |
| 0x0B | 17 | 1 s | charge info | - | - | known, not decoded |
| 0x0D | 18 | 1 s | current limit | - | - | known, not decoded |
| 0x0E | 19 | 500 ms, "sent actively" | paged faults: Data0 = page number, 7 bytes per page. Alarm levels are 3 bits (0 none, 1 to 7); single faults are one bit. The sheet defines pages 1 and 2 | 8 bytes | page 1 to 4 | stored per page (7 bytes, receive time); `oamr_bms_daly_alarm_level(byte, shift)` reads a level; the sheet says it is the "power-board" fault code (open question 2) |

A frame is **not** stored, and one counter named below counts it, when: it is not an extended data frame of the pattern 0x04 | ID | 0x80 | source (not_bms);
the source is another board (other_board); the data ID is not in the sheet (0x0A, 0x0C, anything above 0x0E: unknown_id); the data ID is known and not decoded
(known_not_decoded); it has fewer data bytes than the table needs (malformed_length); a checked field is outside its definition (malformed_range); it carries error
flags (error_flagged); or its receive time is older than the previous frame of the same ID (time_regressed). The hardware filter already rejects the first two for
real traffic; the decoder repeats the check because it is portable. Unused bytes beyond those listed are not looked at.

## 4. Freshness and the Life counter

- Per data ID the decoder keeps the receive time of the last accepted frame (`oamr_bms_daly_id_fresh()`).
- **The BMS is FRESH** when a data-ID-2 frame arrived not more than stale_periods x poll period ago (3 x 1 s by default). **With the Life rule ON** (OAMR_BMS_REQUIRE_LIFE_PROGRESS=1; it is OFF by default since 18 Dec)
  the frame must carry **a Life value different from the previous accepted data-ID-2 frame**; with the rule off any accepted reply of this board counts and a frozen Life is not a fault. The text below describes the rule ON. The first data-ID-2 frame after the start counts. Any change counts (the step and the direction of
  the counter are not in the sheet: it gives "Life: 0 to 255"; calling it a rolling counter is the reading of the owner and the summary of the sheet), so
  255 to 0 is progress and 77 to 77 is not.
- **WAITING**: nothing has been heard yet and fewer than stale_periods have passed since the start. **STALE**: more than stale_periods x poll period without a
  sign of life, counted from the last one, or from the start when none has come. A reply with a frozen Life is stored (the data are there) and counted
  (life_repeats) but is not a sign of life, so a BMS that answers with a frozen counter goes stale like one that does not answer.
- The test of "3 missed periods": the age is exactly 3 periods and still fresh; one microsecond more is stale (host test); in Renode the fault is up exactly when
  the age that the firmware publishes in the same pass is above the limit, at every 10 ms sample.
- After a clock discontinuity (board_clock_epoch changes) the baselines are restarted and the poll starts again at once.

## 5. The poll

The query is due at the first call, then every period without drift (the schedule advances by the period from the scheduled time, not from the send time). It is sent only
when the bus is healthy **and** the previous query has left the controller (all eight transmit elements free): a missing BMS never acknowledges, the controller retransmits
automatically, and a second query would pile up behind the first. When due and not possible, one "skipped" episode is counted and the query waits; after an outage
one query goes out, never a burst. The query is one extended 8-byte frame: 131 bits, at most 160 with worst-case stuffing (67 + 8n + floor((54 + 8n - 1) / 4) bits for n data bytes, Davis et al., Real-Time Systems 35, 2007), 0.64 ms of a 250 kbit/s bus: 0.06 % at one query per second. The replies are the BMS's own load (the model sends 13 frames per query; the real number is open question 1).

## 6. FW-6

A pure function of the voltages (`firmware/battery_monitor/battery_fw6`). Inputs: the BMS pack voltage if it is fresh (mV; the frame has 0.1 V), "BMS stale", the
A reading if it is fresh and not saturated (mV). Output: fault bits, source, voltage, and the motion inhibit request.

| Fault bit | Set when | Cleared when |
|---|---|---|
| LOW_BATTERY 0x01 | the voltage of the source is at or below the threshold (22.4 V) | the voltage is at or above threshold + hysteresis (22.9 V); with no voltage at all it neither sets nor clears |
| BMS_STALE 0x02 | the BMS is stale (section 4) | the BMS is fresh again, at once |
| DISAGREE 0x04 | BMS and A are both valid and differ by more than the limit (1.0 V) | they differ by the limit minus the band (0.8 V) or less; **held** while they cannot be compared (one is not valid) |
| NO_VOLTAGE 0x08 | neither source is valid: the battery is unknown | a source is valid |

Source: the BMS when valid, else A, else none. At the start the state is NO_VOLTAGE with the inhibit up, so the robot is inhibited until a voltage is known. A BMS that has not
been heard yet but is not stale (the first periods) is not a fault: A is the source then. The request is true whenever any bit is set.

The numbers 22.4 V, 22.9 V (the hysteresis 0.5 V is a proposal), 1.0 V and 0.8 V (proposals) in this table are the defaults.

## 7. The interface for the drive path (and what its consumer is meant to do)

Declared in `App/Inc/board_bms.h` (board) and `oamr/battery_fw6.h` (portable):

- `const oamr_fw6_state_t *board_bms_fw6_state()`: `faults` (the bits above), `source` (NONE, BMS, A), `voltage_mv`, `motion_inhibit`;
- `bool board_bms_motion_inhibit()`: the request alone. It is true until the battery state is known, whenever a fault bit is set, and if the module did not start.

**Wired on 18 Dec (integration step 1; the owner's decision).** The motion supervisor (firmware/motion_safety, board_motion.c) takes `board_bms_motion_inhibit()` as the input `battery_inhibit` of `oamr_motion_inputs_t`, once per pass
(`board_bms_poll()` runs before `board_drive_poll()` in the same pass):
- while the request is true an enable request is **refused and consumed** (reason `OAMR_REJECT_BATTERY`) and nothing is sent to the drive;
- when it turns true while the drive is enabled: the stop cause `OAMR_STOP_BATTERY` and the stop type **QUICK STOP** (CiA 402 controlword 0x0002, then the disable voltage at the standstill: [zlac-motion-path.md](zlac-motion-path.md) section 5);
  not the 50 ms path of Y32, a low battery or a lost BMS is not that kind of hazard;
- when it turns false the supervisor **stays disabled**: **no automatic restart**; only a fresh deliberate enable, with every condition true at that time, enables again (the rule of the supervisor for every stop);
- every fault bit of FW-6 is an inhibit, so a **stale BMS** (also with A normal), a BMS and A that disagree, and a missing battery state stop a moving robot in the same way; a stale BMS with A also low behaves like the low battery.

**"Shutdown" for FW-6 means** (owner, 18 Dec): a controlled stop (quick stop), then motion inhibited until the battery is OK again, with no automatic restart. It does not tell the host (micro-ROS) to park or dock and it switches nothing off
(Architecture E has no firmware-driven contactor: PG0 and PG1 are reserved outputs held low). Tests: host (`test_motion_supervisor`: low battery while moving, enable refused while inhibited, no motion after the recovery until a fresh enable) and
Robot ("A Battery That Inhibits Refuses The Enable And Nothing Restarts After The Recovery", "A Stale BMS With A Also Low Stops The Moving Robot Like A Low Battery", the row `battery` of "Every Cause Of A Stop ...").

Where the module sits in the main loop: `board_bms_init()` after `board_drive_init()` and `board_bms_poll(now_us)` **before** `board_drive_poll(now_us)` in board_loop.c (the supervisor reads the inhibit in the pass), both inside the
existing clock check; it is not a loop-gate check (a BMS fault must not reset the controller).

## 8. What the record shows

`board_bms_record` (symbol, 107 words; the layout is the X-macro list in `App/Inc/board_bms.h`, and the Renode tests take the offsets from it through board.json): the settings in use, the counters (queries sent, skipped, failed;
every refusal counter; per data ID), the health, the decoded values (pack voltage, current, SOC, Life, the statistics, the MOS and status bytes, the fault bytes), the times, and the FW-6 inputs, result and counters.

## 9. Open questions (for the owner, and for Daly where marked)

1. **Request-response or streaming after a query?** Daly said "request-response only"; the sheet gives frame periods of 200 ms to 1 s and marks 0x040E as actively sent. Does one query make the BMS send the whole set once, or keep sending for a while? (Daly, and a candump.) **Capture the bus before any query, then after one query, and report whether it is one burst or a continuing stream** (owner, 18 Dec; items 33 and 34).
2. **Which fault frame does the DL-R10K-FTJ send:** 0x0409 (the sheet: energy-storage boards) or 0x040E (power boards, which pages), or both? Both are decoded. **Keep the raw data; no alarm-to-motion mapping is added from the model** (owner, 18 Dec). Which one feeds anything is not decided; nothing in FW-6 uses either yet (should a BMS alarm level inhibit motion? owner).
3. **The board number** (the sheet has **; the owner says 1; board 1 stays the expected address): confirm it from the replies.
4. **The sign of the current:** which direction is discharge? (raw - 30000, positive above; the sheet does not say which way is positive.) Verify the sign of raw minus 30000 against a known discharge load and against charging (item 36). The current is stored, not used.
5. **The highest safe query rate** (the sheet 2 s, Evans 1 s): ask Daly; measure at the first power-up (item 37). The 1000 ms build setting stays; **no automatic fallback** (it would double the stale detection to about 6 s); a change goes back to Evans.
6. **Does the Life counter roll on every 0x0402 frame, and by how much?** The rule is OFF by default (18 Dec) until this is checked on the real Daly; if it rolls, build with OAMR_BMS_REQUIRE_LIFE_PROGRESS=1.
7. The coding of the MOS state bytes (0x0406): the generic relay table of the third worksheet (0 open, 1 closed, 2 fault) is a candidate, not a statement of the sheet. Record the MOS bytes in known states (item 36).
8. **Bus-off recovery:** not implemented, **no automatic CAN2 bus-off recovery for now** (owner, 18 Dec). The controller stays off after a bus-off (CCCR.INIT is set by the hardware) until reset: the BMS data go stale, FW-6 inhibits, and communications recovery needs a controller reset. If one occurs, log it; do not induce it on the robot. Is a software recovery wanted? The Renode controller model has no error counters and no bus-off, so it cannot be tested there.
9. Whether the numbering of cells and sensors starts at 1 (the Renode model uses 1) is checked on the real unit (item 36). The min-temperature offset (the note of the sheet places the offset text after the sensor number), the byte order of the remaining capacity, the numbering base of cells and sensors (the Renode model uses 1), and the position of the sensors beyond the first frame (the label typo).
10. The values marked TODO(Evans) in section 2: ceiling and current limit (the hysteresis, the disagreement limit and its band are the defaults since 18 Dec).
11. Decided 18 Dec: what FW-6 "shutdown" is (section 7), and (**confirmed by the owner**) that a stale BMS quick-stops an enabled drive even when A is fresh and healthy: the stale fault is reported, an enable is refused while any FW-6 fault remains, a fresh enable is needed after the recovery. Tests: host `test_bms_motion_chain` (stale BMS with A normal, and the low-A case), Robot "A Stale BMS With A Normal Quick Stops The Moving Robot And Nothing Restarts".
12. The BaseFault codes of the battery state: [a proposal](fw6-basefault-proposal.md); the registry owner assigns the IDs.

## 10. Differences between the sheet and the English summary of it

Where the two differ, the sheet is followed.
- The sheet gives the **range "Life: 0 to 255"** only; "rolling counter" is the summary's wording.
- The sheet marks the board number only as **; "board 0x01" comes from the owner, not from the sheet.
- Row 12 (temperature statistics): the sheet puts the offset text after the **min sensor number**, not after the min temperature; the summary says the min temperature has the offset. Decoded as the summary says (open question 9).
- Row 15 (status 2): "Remain Capacity1 to 4" has no _H/_L; the summary calls it u32 and, by its own rule that _H/_L means big-endian, implies a byte order the sheet does not give.
- The summary lists the query as "data ID 0x00, destination 0xFF, source 0x80", which is a reading of the identifier 0x400FF80 (the sheet prints it without the leading zero), consistent with the reply pattern.
- Two of the three worksheets are hidden in the file.
Everything else in the summary (rows 2 to 19: identifiers, byte positions, scalings, periods, notes) matches the sheet.

## 11. First power-up: candump items

Before the board talks (CAN2 listen only, 250 kbit/s, the BMS powered), then with one query by hand (a Linux CAN tool: `cansend can0 0400FF80#0000000000000000` with an
extended identifier), then with the board polling; write down every number:

1. Does the BMS send anything unqueried? Which identifiers, how often, how many bytes (DLC), in 10 s.
2. After one query: which data IDs answer, how many frames each, for how long (one burst or a stream), the spacing, and whether a second query changes it. (Question 1.)
3. Which fault frame, 0x0409 or 0x040E, which pages; the value of every flag byte with the pack idle.
4. The source byte of the replies (the board number).
5. The Life byte of every 0x0402 frame over 30 s: the step, the wrap, whether two frames can carry the same value. (Question 6.)
6. The current raw value with the robot idle, driving with a known load and charging: the sign against the battery state byte of 0x0407. (Question 4.)
7. The coding of the MOS state bytes in each of those states. (Question 7.)
8. The pack voltage, SOC, cell voltages and temperatures against a meter and the A input (checklist items 8 and 33 to 40).
9. The remaining capacity bytes against the BMS's own display or tool (byte order); cell and sensor numbering, and sensor positions beyond seven.
10. The query rate: 2 s, 1 s, 500 ms: any change in the answers, the error counters and the bus load. (Question 5.)
11. The bus: terminator (the board's internal 120 ohm, 60 ohm across the pair with the BMS end fitted), bit timing and sample point at 250 kbit/s; error counters (`can2_stats`) after a minute.

## 12. What the tests prove, and what they do not

Host (gcc 13, ASan and UBSan): the decoder against frames built by hand from the sheet's layouts, every refusal reason, the freshness boundary, the Life rules, the poll schedule, FW-6, the
chain on a simulated clock, and the configuration header (defaults, bit rate, the filter against every data ID, other boards and the older layout). Renode: the same through the real FDCAN2
receive chain (extended identifier, hardware filter, interrupt, queue, 64-bit receive time), the query period without drift, the stale fault at exactly the limit, the frozen Life, low battery and recovery, the A backup, the disagreement,
FDCAN1 and FDCAN3 unaffected. They prove the firmware against a model that answers as this document assumes. They do not prove what the real BMS sends, the bus timing, the electrical side, the
bus-off behaviour, or the A reading against a meter.
