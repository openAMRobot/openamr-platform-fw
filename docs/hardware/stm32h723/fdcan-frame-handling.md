# FDCAN frame handling on the H723: receive (H6) and transmit (H2)

Status: the receive part (H6) and the transmit part (H2) are built and host-tested. Nothing here ran on a bus: the Renode controller model
has no arbitration, acknowledgement or DLC variants ([renode-h723](../../guides/renode-h723.md)).

## 1. Receive: the element is checked before any byte is copied (independent firmware audit, 18 Dec, finding H6)

**The defect.** The vendor HAL (`HAL_FDCAN_GetRxMessage`, `stm32h7xx_hal_fdcan.c`) reads the DLC field of the receive element and copies `DLCtoBytes[DLC]` bytes (0 to 64) into the caller's buffer, with no bound by the
configured element or by the buffer. The application checked the DLC only **after** the call, so the check came too late for **both** the destination (`uint8_t data[8]` in the interrupt) and the configured
receive element (`FDCAN_DATA_BYTES_8`: two header words and two data words). A larger local buffer alone would not fix it: the read still runs past the 8-byte element into the next element.

**What the manual says.** RM0468 Rev 3, section 61.4.18 "FDCAN Rx buffer and FIFO element", Table 516 (the same table in the Bosch M_CAN User's Manual 3.3.1, Table 49): the DLC field of the element is **stored as received**:
0 to 8 are 0 to 8 data bytes; **9 to 15 are 8 data bytes for a classic frame** and 12, 16, 20, 24, 32, 48 or 64 data bytes for an FD frame. So the element of a classic frame can hold a DLC of 9 to 15 without any
frame being malformed on the bus, and the HAL's table would turn it into 12 to 64 bytes. Whether this silicon revision normalises the stored DLC to 8 is **not stated** by the manual (the table lists 9 to 15 for a classic
frame); the firmware does not depend on it. First power-up item 54 sends such frames on the real controller and reads the counters.

**What the firmware does now.** `board_fdcan_rx_fifo0_pop()` (`App/Src/board_fdcan_rx.c`) takes the oldest element of Rx FIFO 0 by the same index and address arithmetic as the HAL, **without the payload copy**, and hands the element to
the portable `oamr_fdcan_rx_decode()` (`firmware/transport/src/fdcan_rx.c`), which checks, in this order, before reading any data word:
1. at least the two header words are there (`element_words` is the configured element size);
2. the format: FDF clear (the controller is configured for classic frames; an FD element is rejected, `OAMR_FDCAN_RX_REJECT_FORMAT`);
3. the DLC against 8, against the data capacity of the configured element ((words - 2) x 4 bytes) and against the 8-byte destination (`OAMR_FDCAN_RX_REJECT_LENGTH`). A DLC of 9 to 15 is out of contract on these buses (CANopen and the
   Daly BMS use 0 to 8) and is rejected, as the application check always did; the difference is that nothing is copied first.
Only then are the DLC bytes copied. The element is **acknowledged (RXF0A) in every case**, so a malformed element never blocks the FIFO, and **counted**: `can1_stats.rx_malformed` and `can2_stats.rx_malformed` (offset 48 of
`board_can_stats_t`, which is now 52 bytes) and also `rx_rejected`. The interrupt handlers of CAN1 and CAN2 use it; the CAN3 reception is in #99 and takes the same function when #99 merges this.

**Tests.** Host `tests/host/transport/test_fdcan_rx.c` (gcc, ASan, UBSan): the element sits at the very end of a mapped page followed by an unreadable page, and the destination at the end of another such page, so any read
past the configured element or write past the destination is a fault. Cases: a good element, DLC 9 to 15 of a classic frame (rejected, header only), FD elements of every DLC, elements of 2, 3 and 18 words, and a **control**: the HAL-style
copy of the same element faults on the same storage (so the guard is proven to catch the old behaviour). The silicon is not tested; the Renode controller is not asked for a DLC above 8.

## 2. Transmit: a target in the FIFO must not outlive the decision to stop (independent firmware audit, 18 Dec, finding H2)

**The defect.** FDCAN1 has a 4-element transmit **FIFO** (`TxFifoQueueElmtsNbr = 4`, `TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION`, no transmit event FIFO, automatic retransmission on). A FIFO sends in the order of the
requests, not by identifier. A velocity target that was accepted before a stop decision therefore stays requested: with a slow bus (arbitration lost, no acknowledgement, the drive busy) it can go out **after** the stop was decided
and **ahead** of the quick-stop controlword, and a FIFO full of such frames refuses the stop's first frame. "Accepted by the controller" was all the firmware recorded (`first_frame_us` is the **enqueue**, not the delivery).
A frame that is already on the wire cannot be recalled.

**What the firmware does now** (`firmware/transport/src/can_tx_tracker.c` on the registers of FDCAN1, `App/Src/board_can.c`):
- every frame has a **class**: TARGET (a non-zero velocity RPDO 0x300 + node), ZERO (the ROUTINE all-zero velocity RPDO of a disabled drive), STOP_ZERO (the zero RPDO that the supervisor sends as part of a stop: the caller says so,
  the classifier cannot tell it from the routine one), CONTROL (a **stop** controlword: the SDO download of 6040h with 0x0000, disable voltage, or 0x0002, quick stop) or OTHER (SDO reads and writes, NMT, and the enable-sequence
  and fault-reset controlwords 0x06, 0x07, 0x0F, 0x80, which are not stop commands);
- **room is reserved for actual stop commands** (round 3, 19 Dec: until then every 6040h write and every zero RPDO, the routine cyclic zeros included, had stop priority, and the host test filled all four elements with zeros): a TARGET is
  accepted only while **more than 2** of the 4 elements are free (at most 2 targets outstanding), an OTHER frame and a routine ZERO only while **more than 1** is free; **only CONTROL and STOP_ZERO may take the last element**
  (`OAMR_CAN1_TX_RESERVE_TARGET`, `_OTHER` in `oamr_drive_config.h`). A routine zero that finds a zero frame waiting is **coalesced** into it (`coalesced`, no element used, it gets that frame's identity), a STOP_ZERO only into a
  waiting STOP_ZERO, so that cyclic zeros can never fill the FIFO: with nothing but routine traffic in it, an element is always left for a stop controlword (the host test runs 2000 random steps and checks it). A refusal is counted
  (`refused_reserved`, `refused_full`), never hidden;
- every accepted request has an **identity** (a sequence number); the transmission is credited to **that request** (`oamr_can_tx_outcome`), never to a later frame of the same class, and a request whose element the controller reuses
  before the tracker polled it is accounted at that moment from the flags as they were before the reuse (`retired_before_reuse`; the controller clears TXBTO and TXBCF of a buffer when it takes a new request for it);
- the **buffer index** of every accepted element is kept (the mask that the HAL reports for the latest request), and the controller's registers say what became of it: `TXBRP` pending, `TXBTO` transmitted, `TXBCF` cancelled;
- **cancel obsolete targets**: before a CONTROL or ZERO frame is queued, and every pass in which the supervisor has withdrawn the permit, the cancellation (`TXBCR` through `HAL_FDCAN_AbortTxRequest`) of every pending TARGET is requested.
  A cancel on an element that is not yet on the wire finishes (`targets_cancelled`); a cancel that **loses to the bus** (the frame was already in transmission) is seen as a transmission and counted (`cancel_lost_race`): that is the
  transmit-versus-cancel race, handled, not assumed away;
- four times are kept apart for a stop: the **decision** (`stop_us`), the **request** (`first_frame_us`, `stop_cw_us`: the enqueue), the **bus** (`stop_bus_us`: the main-loop poll that saw the controller report THAT request transmitted; the resolution is one main-loop pass
  and it is a poll, not a hardware timestamp) and the **confirmation by the drive** (`confirm_us`: the receipt time of a statusword that came after the transmission and shows the state the command causes, see below). They are in `board_motion_record` (version 2, words 20/21, 22/23, 70/71, 64/65, 66/67 and the final disable at 72 to 77)
  and the transmit counters in `board_can_tx_record` (symbol; layout `board_can_tx_rec_index_t`).

**The confirmation by the drive (independent firmware audit, 19 Dec spot-check, finding H2; replaces the provisional rule of bc82a6e, which is removed).** The stop is recorded in four times, apart: the **decision** (`stop_us`), the **enqueue** (`first_frame_us` of the first frame of any kind, `stop_cw_us` and `disable_cw_us` of the controlwords), the controller-reported **transmission of that very request** (`stop_bus_us`, `disable_bus_us`: the poll that saw it transmitted, an upper bound of the transmission) and the **confirmation**. A request has an identity (the tracker gives each accepted frame a sequence number; the time is not an identity, two frames of one pass have the same time). The confirmation is the **receipt time** that the receive path stamped on a statusword (6041h, the frame 0x380 + node) that
(1) arrived **after** the transmission of that request, (2) in the **same drive session** (the session changes with each boot-up message), and (3) shows the state the command causes: **quick stop active** after the quick stop (milestone 1, `confirm_us`), **switch on disabled** after the disable voltage (the final disable, `disable_confirm_us`; for an immediate stop it is the same event as `confirm_us`), and (4) the state before the request was one that the command changes (operation enabled for the quick stop; operation enabled, quick stop active, switched on or ready to switch on for the disable voltage). **Everything else leaves the time at 0**, and `stop_confirm_block` / `disable_confirm_block` say why: no transmission evidence (not supported, lost, cancelled), independent state (already disabled, in a fault, restarting, or a state this command does not lead to), session changed, superseded (a later stop controlword replaced it before the drive answered), no prior state (no fresh statusword when the request was made). A statusword received before the transmission, a cached state, a fault that is the cause of the stop, a restart (not ready to switch on), another request's transmission and an SDO acknowledgement are not a confirmation. The supervisor being DISABLED is not a confirmation either. A drive that never answers leaves the time at 0 and the record says so. A retry of the command that is followed does not change the request that is followed, unless that request is known not to have gone out.
**The record is published coherently.** `board_motion_record` (version 2) has a commit marker, the word `generation`: odd while the firmware writes the record, even when it is done. A reader takes it, reads the words, takes it again and accepts the words only when both are the same even number, and the words that belong to one stop carry one `stop_episode`. The Renode test reads the record while the CPU is paused; a pause inside the writing used to show a new state with old times (the "confirmation 0 with the supervisor disabled" of the Release images); the keyword `Committed Stop Record` now advances the virtual time by half a millisecond and reads again when the marker is odd or changed.

**Tests.** Host `tests/host/transport/test_can_tx_tracker.c` against a model of the controller with a **delayed bus** (a 4-element FIFO in strict order, TXBRP/TXBTO/TXBCF, a cancel that works on a queued element and loses to one in
transmission, a bus that completes only when the test lets it): room kept for the stop; an old target in the FIFO does not go out after the stop decision (the wire order is: the frame that was already in transmission, the
quick stop, the zero target); the request and the bus time apart; a **full** queue of obsolete targets makes room for the stop; a full queue that cannot be cancelled refuses the stop (counted) and the retry works; a cancel that wins
and one that loses are both counted. `test_motion_supervisor`: the confirmation by the drive is a time of its own. Renode: every stop row checks request <= bus <= request + 20 ms and request <= confirmation, and
"The Transmit Tracker Sees Every Frame Transmitted And Never Starves The Targets". **The Renode controller transmits a frame as soon as it is requested and has no arbitration or acknowledgement
([renode-h723](../../guides/renode-h723.md)), so the race and the delay are exercised on the host only**; the order on the real bus and the 50 ms deadline of Y32 are first power-up item 52.

**What this is not.** It does not make the FIFO a priority queue (the transmit queue mode would, by identifier, but the velocity RPDO 0x301 outranks the controlword SDO 0x601, which is the wrong way round); the stop
traffic gets its room and the obsolete targets are cancelled instead. Changing the controller's configuration (dedicated buffers, a transmit event FIFO with timestamps) is a CubeMX regeneration and is not done here
([the CubeMX checklist](../../bringup/h723-cubemx-checklist.md) item 9.2 records it as a possible follow-up).
