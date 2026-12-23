# ZLAC8015D drive path on CAN1 (Phase 2, step 2.2 parts A and B)

Status: **part A of step 2.2 (this document): the drive is configured and read back, and starts disabled.** Part B (the enable rules, the watchdogs, the speed and
deceleration limits, odometry, the Y32 stop within 50 ms) is in [zlac-motion-path.md](zlac-motion-path.md). Nothing in the firmware writes the store
object 2010h at any step, and the controlword (6040h) is written only by the motion supervisor of part B, never by the configuration. Everything in
these documents was run only in Renode against a model of the drive ([the model](../../guides/renode-h723.md#the-zlac8015d-model)), never on a drive.

Sources: decision D-24 (platform-fw #68, the pinned table and its proposals), the drive core of #95 (`firmware/canopen`,
`firmware/drive`, `firmware/drive_core`), the vendor CANopen routine V1.07 as cited in the pinned table, H-06b (the regen
trial values), CiA 301 (SDO, NMT, heartbeat) and CiA 402 (state machine). Values that none of them gives are named
`TODO(Evans)` parameters in `boards/stm32/OpenAMRobot/Config/oamr_drive_config.h`.

## 1. What the drive core of #95 provides and what the H723 adds

| Function | The core of #95 | The H723 board (this step) |
|---|---|---|
| NMT | `zlac_backend.c`: pre-operational before writes, "start remote node" after a full read-back match (`start_drive_nmt`), both confirmed by the drive's heartbeat | the frame guard lets only these two commands, for node 1, onto the bus |
| SDO | `co_sdo.c`, `co_sdo_download.c`, `co_upload_sched.c`: expedited upload and download, abort decoding, one request at a time with a timeout | `board_can.c` is the frame interface; the frame guard refuses every write that is not a pinned entry with an owner value; the abort code and the object reach the boot record |
| Read-back and configuration | `config_readback.c`, `zlac_backend.c`: read every pinned object, write what differs and has an owner value, read each back, read the table again, then start | the board's entry list (section 2) is given to the core through `oamr_zlac_config_t.extra_pins` (a core change, section 10) |
| Heartbeat consumer | `co_hb_consumer.c`: alive / lost by a timeout | 3 periods of 100 ms = 300 ms (`OAMR_ZLAC_HEARTBEAT_TIMEOUT_US`); named fault after the drive had been configured |
| PDO | `zlac_telemetry.c` decodes the feedback TPDOs; the backend builds the velocity RPDO | the feedback frames are received and decoded; the velocity frame is sent only once the drive has been started, zero targets always and other targets only while the supervisor of part B has granted motion |
| CiA 402 | statusword decoding (`oamr_402_state_from_statusword`); the controlword and the NMT are owned by the safety hooks (`drive_safety_hooks.h`) | the configuration never writes the controlword (the guard refuses 6040h on this path); the motion supervisor of part B has its own sender for six values (0x0000, 0x0002 quick stop, 0x0006, 0x0007, 0x000F, 0x0080 fault reset; the last two kinds since 18 Dec) |
| CAN frame interface | `oamr_co_send_fn` (success = accepted by the controller) and `oamr_co_frame_t` | `App/Src/board_can.c`: FDCAN1 classic frames, one mask filter, 16-frame receive queue with the 64-bit-clock receive time, 4-element hardware transmit FIFO, error and bus-off counters |
| Faults | an event queue (`pop_fault`) and the configuration failure reasons | `board_drive_classify_fault()`: one named fault (section 4) |

What the H723 needed and the core did not have: the FDCAN1 port, the board's objects (2000h, 1017h, 2027h:03/:04, the J3 and
emergency-stop objects), the frame guard, the named fault classification, the boot record, and the build settings. Missing on
purpose, now in part B ([zlac-motion-path.md](zlac-motion-path.md)): the enable, the `/cmd_vel` and host watchdogs, the limits, odometry, the Y32 stop.

The core's object list was checked against the facts of the step: 2000h, 1017h, 6041h width, 2026h:03/:05/:06 and 2030h:02
were pending rulings in the pinned table (read and reported, never compared); 2027h:03/:04 and 2030h:07/:08 were not in it.
All are now compared, and 2000h, 1017h and 2027h:03/:04 are written.

## 2. Every object the firmware reads or writes

All reads are SDO expedited uploads (command 0x40) to node 1 (0x601 -> 0x581). All writes are expedited downloads to the **RAM**
of the drive, each followed by an upload of the same object that must equal the value written. Nothing is written to the
drive's non-volatile memory. "Assumption" means the value is not in a public document: it is a named parameter.

| Object | Size | Direction | Value | Source |
|---|---|---|---|---|
| 1018h:01 vendor ID | 4 | read, compared | 0x00000100 | routine V1.07 p.27 |
| 6060h:00 mode | 1 | read, compared, written if different | 3 (profile velocity) | routine V1.07 p.18 |
| 1401h:02 RPDO type | 1 | read, compared, written | 0xFF | routine V1.07 p.28 |
| 1601h:00 count, :01, :02 | 1, 4, 4 | read, compared, written (count 0, entries, count 2) | 2; 60FF0120h; 60FF0220h | routine V1.07 p.9 |
| 1A00h:00, :01, :02 and 1800h:05 | 1, 4, 4, 2 | read, compared, written | 2; 60640120h; 60640220h; 20 ms | routine V1.07 p.7, p.29, p.30, p.42; the map and the 20 ms are proposals of D-24 |
| 1A01h:00, :01, :02 and 1801h:05 | 1, 4, 4, 2 | read, compared, written | 2; 606C0120h; 606C0220h; 20 ms | the same |
| 1A02h:00, :01 and 1802h:05 | 1, 4, 2 | read, compared, written | 1; 60410010h; 20 ms | the same |
| 2000h:00 communication power-down | 2 (assumption) | read, compared, **written** | 250 ms (build setting, 200 to 300) | owner: 200 to 300 ms; D-24 proposes 250 |
| 1017h:00 heartbeat producer | 2 (CiA 301: UNSIGNED16) | read, compared, **written** | 100 ms | D-24; the unit is milliseconds and the type UNSIGNED16 (CiA 301, object 1017h: a fact) |
| 6041h:00 statusword | 2 (assumption) | read, width only | any | routine V1.07 p.41 (U16), V4.2 unconfirmed |
| 2026h:05 speed resolution | 2 (assumption) | read, compared | 1 | D-24: must read 1 before any speed arithmetic; sub-index :05 or :06 is an open contradiction |
| 2026h:06 | - | read, reported | - | p.36 calls :06 the velocity overshoot, the revision list the resolution |
| 2026h:03 I/O emergency stop mode | 2 (assumption) | read, compared | **0, PLACEHOLDER** | TODO(Evans) |
| 2030h:02 X0 function | 2 (assumption) | read, compared | **0, PLACEHOLDER** | TODO(Evans): 9 = emergency stop in routine V1.07 p.38 |
| 2027h:03 regen threshold, **switch-on (opening)** | 2 (assumption) | read, compared, **written** | 286 (0.1 V; build setting, 200 to 500) | **H-06b TRIAL value only** (28.6 V ON; an earlier ruling had 310); the final value is Evans's. **Exceeds the 28 V maximum of the 24 V Damiao arms: arms DISCONNECTED for the trial** (owner, 18 Dec) |
| 2027h:04 regen threshold, **switch-off (closing)** | 2 (assumption) | read, compared, **written** | 282 (0.1 V; build setting, 200 to 500) | **H-06b TRIAL value only** (28.2 V OFF; an earlier ruling had 300); the final value is Evans's. **Also above the 28 V arm maximum.** An arm-connected release uses explicitly approved settings, never these defaults; a release build refuses them unless acknowledged (release process) |
| 2030h:07, 2030h:08 (the J3 brake output) | 2 (assumption) | read, compared | **0, PLACEHOLDER** | TODO(Evans); the ZLAC documents contradict each other on these and on the power-up default |

Placeholders are not rulings: the firmware reads these four objects, compares them with the number, **never writes them**, and
`OAMR_ZLAC_RULINGS_APPROVED` stays 0 so that the enable (part B) is refused ("rulings open") until the owner has ruled and
measured them. On a real drive that does not hold 0 in them, the boot will therefore stop with the named fault "read-back
mismatch" naming the object; that is the intended behaviour, not a bug.

The range checks: `OAMR_ZLAC_COMM_LOSS_MS` is 200 to 300 (the owner's range); `OAMR_ZLAC_REGEN_3_DV` and `_4_DV` are 200 to
500 (0.1 V), a **unit check only** because the drive's object range is not public (TODO(Evans)). Both are checked by CMake and
again by the compiler (`#error`).

## 3. The boot sequence

1. `board_loop_init()` -> `board_drive_init()`: the backend is configured (`configure_drive` and `start_drive_nmt` on), FDCAN1 is
   started (filter, receive interrupt), the boot record takes the settings in use.
2. The backend reads the 28 objects of the table (one request at a time, 50 ms timeout, no retry).
3. If anything is wrong the sequence ends here with a named fault (section 4). If an object with an owner value differs,
   the backend sends NMT pre-operational, waits for the drive's pre-operational heartbeat, and writes the list in order,
   reading each object back (the PDO map: count to 0, the entries, then the count). Wrong values in objects without an owner
   value are never written.
4. The backend reads the whole table again; every object must match.
5. The backend sends NMT start; the drive's heartbeat must show operational within the window.
6. State "configured, disabled": no further frame except the continuing read-back and whatever the drive sends.

The order observed in Renode for a factory drive (model log, `zlac SdoLog`): reads of 1018:1, 6060, 1401:2, 1601:0-2, 1A00:0-2,
1800:5, 1A01:0-2, 1801:5, 1A02:0-1, 1802:5, 2000, 1017, 6041, 2026:5, 2026:6, 2026:3, 2030:2, 2027:3, 2027:4, 2030:7, 2030:8;
then the writes (each read back) 1601:0=0, :1=60FF0120, :2=60FF0220, :0=2, 1A00 likewise, 1800:5=14h, 1A01, 1801:5, 1A02:0=0, :1,
:0=1, 1802:5=14h, 2000=FAh, 2027:3=11Eh, 2027:4=11Ah; then the table again; then NMT start. The Robot test compares the writes
with this list exactly (the last three values come from the build's own header).

## 4. What each failure does

Every failure leaves the drive disabled and names the fault in `board_drive_record.fault`.

| Fault | Cause | Object in `first_bad` |
|---|---|---|
| SDO abort (3) | the drive aborted a read or a write; the abort code is in `fail_abort_code` | the object |
| SDO timeout (4) | no answer to a request in 50 ms | the first object not answered |
| Size mismatch (16) | an object came back with another data size than expected (checked on every read-back, also after the configuration) | the object |
| Heartbeat fallback (14), identity (15) | the heartbeat did not start after the write of 1017h; the identity read of the fallback did not give the expected device (abort code in the record) | 1017h; 1018h:01 |
| Read-back mismatch (5) | an object without an owner value differs (the J3 objects, 2026h:03/:05, 2030h:02); `fail_read_value` holds what was read | the object |
| Verify (6) | a written value did not read back (the drive acknowledged and kept the old one) | the object |
| NMT not confirmed (7) | pre-operational or operational not seen in the heartbeat in time | the sequence |
| Transmit (8), steps (9), backend init (1), CAN start (2) | the request could not be sent; the write list is longer than the table; a configuration refused at init; FDCAN1 did not start | - |
| Heartbeat lost (10) | three missed periods **after** the drive had been configured | - |
| Bus-off (11), blocked frame (12) | the controller is bus-off; the guard refused a frame | - |
| Drive restarted (13) | the drive's boot-up message after it had been configured: its RAM settings are gone; nothing is written or started again until a deliberate reconfigure | - |

A drive that restarts **before** the first configuration is complete (it was powered after the controller) starts the sequence
again by itself: nothing had been enabled. The fault stays in `fault_first` after the condition clears. In part B a fault never enables anything: only a new
enable request does, with every condition true ([zlac-motion-path.md](zlac-motion-path.md) section 4).

## 5. The boot record

`board_drive_record` (symbol, version 2, 160 bytes, 40 words, layout in `App/Inc/board_drive.h`): magic and version, then the **settings in
use** (node, 2000h, 1017h, 2027h:03, 2027h:04, rulings approved), then the progress (state, fault, first fault, configuration
phase, read-back state, the object and abort code, the heartbeat class, the counters of SDO requests, downloads, verified
reads, NMT commands, frames, and of every frame the guard refused), and the reasons the enable would be refused. It is readable
by symbol with a debugger and by the Renode tests; nothing prints it yet. Version 2 adds the first fault with its object and abort code, the SDO timeouts and retries, the
read-back cycles and the fault count, and the symbol `board_drive_readback[]` (28 entries: key, expected, value read, data size stated, result, abort code) holds what the drive
answered for **every** read-back object, so that the first power-up can record all of them (checklist item 23). `can1_stats` holds the FDCAN1 counters.

## 6. The frame guard

Applied to every frame before the controller sees it (`board_drive_frame_class()`, host-tested): allowed are NMT start and
pre-operational for node 1 and SDO requests to node 1 (uploads of any object; downloads only to a pinned entry with an owner
value). The velocity frame of node 1 passes with zero targets always and with other targets only while the supervisor of part B has granted motion. Refused and counted: 2010h (the
drive's store), 6040h (the controlword, from this path), 60FFh by SDO, other RPDOs, SYNC, any other NMT command, extended and longer frames.

## 7. The store object 2010h: no firmware path

There is no firmware path to the drive's non-volatile memory. The guard refuses 2010h; no image source names the object except that
refusal (a host test, `tests/host/base_io/test_image_rules.c`, scans the sources); the Renode model counts every write it receives to 2010h
(0 in every boot test) and the record counts the guard's refusals (`tx_store_2010h`, 0). A one-time save of the settings is a written
procedure for a person with a bench CAN tool: [zlac-manual-commissioning-store](../../bringup/zlac-manual-commissioning-store.md).

## 8. Open points that stay as named parameters

- The expected values of 2026h:03, 2030h:02, 2030h:07 and :08 (placeholders 0), and the meaning of the two regen thresholds (which is
  switch-on); `OAMR_ZLAC_RULINGS_APPROVED`.
- The sizes of 2000h, 2026h:xx, 2027h:xx, 2030h:xx and 6041h (2 bytes assumed; the pinned table already has 6041h as U16). They are **checked on every read-back**: the data size that the drive states in its expedited upload answer (the e, s and n bits of the command specifier, CiA 301) must equal the expected one, else the named fault "size mismatch" and nothing is written to that object.
- **The drive's heartbeat period at power-up** (section 9): the unit and type of 1017h are known (milliseconds, UNSIGNED16, CiA 301).
- What counts as "communication" for 2000h (any frame addressed to the node, as in the fw6 emulator, is assumed by the model; a bench
  measurement is needed).
- The SDO timeout, read-back age, feedback age and plausibility limits (the values of the core's own tests, not owner values).
- The wheel signs (`OAMR_WHEEL_LEFT_SIGN`, `OAMR_WHEEL_RIGHT_SIGN`, defaults 1 and -1) and the encoder counts per revolution (`OAMR_ENCODER_COUNTS_PER_REV`, no default): settings, measured at the first power-up with the wheels up (checklist item 27).

## 9. Findings for the owner

1. **The read-back poll of the core has no pause; the board sets one.** After the configuration the core keeps reading the whole table in a loop,
   the next request starting as soon as the last one ends. Against the model, which answers one request per millisecond, that was about 1000
   requests per second (884 in the first second). An 8-byte standard frame is 111 bits without stuffing and at most 135 with worst-case stuffing
   (Davis et al., Real-Time Systems 35, 2007, 47 + 8n + floor((34 + 8n - 1) / 4) bits for n data bytes); a request and its answer are 222 to
   270 bits, so 1000 pairs per second were **222 to 270 kbit/s, 44 to 54 % of the 500 kbit/s bus**, before the three feedback TPDOs every 20 ms
   (about 14 kbit/s, 3 %). The owner's decision (17 Dec): an **optional pause between read-back requests in the backend**
   (`oamr_zlac_config_t.readback_min_interval_us`, default 0, which is the behaviour of #95; a core addition, opt-in), set by the H723 to **10 ms**
   (`OAMR_ZLAC_READBACK_PAUSE_US`). Measured against the model: **196 requests in 2 s of virtual time (98 per second)**, i.e. 21.8 to 26.5 kbit/s,
   **4.4 to 5.3 % of the bus**; one pass over the 28 objects takes 280 ms. A real drive that answers more slowly can only lower this figure.
2. **The configuration writes only while the drive's heartbeat is fresh in pre-operational.** The core refuses to write unless the drive's
   heartbeat (within 300 ms) shows pre-operational. A drive whose 1017h at power-up is 0 (no heartbeat) or longer than 300 ms **cannot be configured**:
   the boot stops with "NMT not confirmed" before anything is written. That is safe and named, but if the real ZLAC powers up with
   such a value the sequence cannot write 1017h = 100 ms. The real default is unknown (the fw6 emulator assumes 100 ms): bench item.
3. A drive that sends its boot-up message after the first configuration is a fault (13), not a silent reconfiguration.

## 10. Core changes and the diff against the step 2.1 base

Reason: the drive core cannot hold board-specific objects, and a board list must not be able to weaken the pinned table. Every change is additive and opt-in, the pinned
table and the existing drive tests unchanged:

- `oamr_zlac_config_t.extra_pins` / `n_extra_pins` (`zlac_backend.h`, `zlac_backend.c`): an entry replaces a PENDING entry of the table
  with the same index and sub-index, or is appended (at most 32 entries in all);
- validation of the extra entries: a COMPARE entry has a valid size with expected value and mask that fit; a PENDING or REPORT entry
  holds no value (expected 0, mask 0, no write, size 0 or valid); an entry with the key of a pinned COMPARE entry, or listed twice, is
  refused (INVALID);
- `oamr_zlac_config_t.readback_min_interval_us` (default 0, the behaviour of #95): the pause between read-back requests, section 9, 1;
- `oamr_zlac_config_t.heartbeat_fallback` / `heartbeat_fallback_ms` (default off): for a drive that powers up with no heartbeat or a slow one, after the identity read of 1018h:01
  confirmed the device, 1017h is written to the drive's RAM and the heartbeat must start within 3 periods (new phases `HB_WRITE`, `HB_WAIT`; new failure reasons `IDENTITY` and `HB_FALLBACK`).

Part B changes **nothing** in the core directories: the supervisor and the host observer are a new portable module (`firmware/motion_safety`, host tests in `tests/host/motion`) and the glue is board code.
The diff against the step 2.1 base is reported in the step's evidence document ([h723-phase2-2b-evidence.md](../../bringup/h723-phase2-2b-evidence.md)).
