# FDCAN frame handling on the H723: receive (H6) and transmit (H2)

Status: the receive part is built and host-tested; the transmit part is added with finding H2 (see the section at the end when it lands). Nothing here ran on a bus: the Renode controller model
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
