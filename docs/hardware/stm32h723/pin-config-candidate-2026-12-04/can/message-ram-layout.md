# Candidate FDCAN message-RAM crosswalk

**Status:** Proposed for Evans review. This is an arithmetic/configuration check, not an approved hardware amendment or physical CAN test.

The baseline PR is `44ec5281373a529b39fd4ffcb51fab1b99d755a6`. FDCAN1/3 change from bus-monitoring with zero TX FIFO to normal classic CAN with **four TX FIFO elements each, accepted for development**. FDCAN2 is unchanged.

## Inputs used by the source checker

- One standard filter on FDCAN1 and FDCAN3: one 32-bit word each.
- One extended filter on FDCAN2: two 32-bit words.
- 16 RX FIFO0 elements per bus, 18 32-bit words per element.
- Eight-byte classic-CAN TX elements: 18 32-bit words per element.
- Proposed TX FIFO allocation: 4 elements on FDCAN1, 8 on FDCAN2, 4 on FDCAN3.
- No RX FIFO1 or dedicated TX-event allocation is added by this candidate.
- Offsets are words, not bytes. The checker enforces a 2560-word / 10 KiB total region and no overlap.

| Bus | Start word | Filter words | RX FIFO words | TX words | End word, exclusive |
|---|---:|---:|---:|---:|---:|
| FDCAN1 | 0 | 1 | 288 | 72 | 361 |
| FDCAN2 | 512 | 2 | 288 | 144 | 946 |
| FDCAN3 | 1024 | 1 | 288 | 72 | 1385 |

There is unused space between the three extents. FDCAN1 ends at word 361 before FDCAN2 starts at 512; FDCAN2 ends at 946 before FDCAN3 starts at 1024. FDCAN3 ends at 1385, below the checker limit of 2560.

## Proposed traffic

- CAN1: RPDO1 velocity target, SDO uploads, heartbeat, EMCY, position/velocity/status feedback and NMT after the reviewed CANopen implementation. The current backend does not yet implement production commissioning/NMT/controlword operation.
- CAN3: CTL-017 status and heartbeat, SDO, and auxiliary RPDOs after a host request path exists. The current node has no lift-motion implementation.
- Four TX elements per command bus is a **proposed capacity**, not a demonstrated latency bound or delivery guarantee. Full-FIFO, completion, abort, timeout, and recovery behavior still requires implementation and host/board tests.

The source checker at `source/tools/ci/check_fdcan_config.py` is changed to expect this candidate allocation and preserve timing/filter/RAM-overlap checks. It proves source arithmetic only.
