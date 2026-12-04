# H723 pin candidate implementation

The board applies the development allocation from
[the 4 December candidate](pin-config-candidate-2026-12-04/README.md).
The live IOC and generated initialization select normal mode and four TX
FIFO elements for FDCAN1 and FDCAN3. FDCAN2 keeps its eight elements. The
node-1 receive mask and abort handling for FDCAN1, exact extended Daly filter
for FDCAN2, and broad standard receive filter for FDCAN3 carry forward.

The candidate crosswalk and checker overcounted each classic CAN RX and TX
element as 18 words. The pinned STM32H7 HAL header defines
`FDCAN_DATA_BYTES_8` as four words and `FDCAN_DATA_BYTES_64` as 18.
`FDCAN_CalcultateRamBlockAddresses()` uses those element sizes and the actual
configured counts. The common physical RAM contains 2560 words.

| Bus | Standard filter words | Extended filter words | RX FIFO0 words | TX FIFO words | Exclusive range |
| --- | ---: | ---: | ---: | ---: | --- |
| FDCAN1 | 1 | 0 | 64 | 16 | [0, 81) |
| FDCAN2 | 0 | 2 | 64 | 32 | [512, 610) |
| FDCAN3 | 1 | 0 | 64 | 16 | [1024, 1105) |

The adapter activates completion and abort interrupts on the configured
slots. HAL admission, completion and abort are independent observations.
The host fixture fills all four FDCAN3 slots and checks outcomes separately
from FDCAN1. Device confirmation needs a device status frame. The adapter's
CAN3 TX entry accepts the CTL-017 RPDO2 envelope only, as specified by the
object dictionary at `7a0434b9619029442aa8e81997f2f0a5cef5ef3d`, section 5.

SPI4 uses PE12 SCK, PE13 MISO, and PE14 MOSI, with AF5 in the generated MSP.
The active-low `IMU_CS` on PE11 is set high before enabling its output.
IMU INT1 and the RESET NO2 GPIO are unassigned. Physical release and powered
validation remain with Evans.
