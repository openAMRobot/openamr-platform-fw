#!/usr/bin/env python3
"""Check the H723 FDCAN source configuration and shared message RAM."""
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[2]
BOARD = ROOT / "boards/stm32/OpenAMRobot"
MAIN = BOARD / "Core/Src/main.c"
IOC = BOARD / "OpenAMRobot.ioc"
HAL = BOARD / "Drivers/STM32H7xx_HAL_Driver"

DEFAULTS = {
    "Mode": "FDCAN_MODE_NORMAL",
    "FrameFormat": "FDCAN_FRAME_CLASSIC",
    "NominalSyncJumpWidth": "1",
    "StdFiltersNbr": "0",
    "ExtFiltersNbr": "0",
    "RxFifo0ElmtsNbr": "0",
    "RxFifo1ElmtsNbr": "0",
    "RxBuffersNbr": "0",
    "TxEventsNbr": "0",
    "TxBuffersNbr": "0",
    "TxFifoQueueElmtsNbr": "0",
    "RxFifo0ElmtSize": "FDCAN_DATA_BYTES_8",
    "RxFifo1ElmtSize": "FDCAN_DATA_BYTES_8",
    "RxBufferSize": "FDCAN_DATA_BYTES_8",
    "TxElmtSize": "FDCAN_DATA_BYTES_8",
    "TxFifoQueueMode": "FDCAN_TX_FIFO_OPERATION",
}


def pinned_hal_layout() -> tuple[dict[str, int], int]:
    header = (HAL / "Inc/stm32h7xx_hal_fdcan.h").read_text(encoding="utf-8")
    source = (HAL / "Src/stm32h7xx_hal_fdcan.c").read_text(encoding="utf-8")
    elements = {
        name: int(words, 16)
        for name, words in re.findall(
            r"#define\s+(FDCAN_DATA_BYTES_\d+)\s+\(\(uint32_t\)(0x[0-9A-Fa-f]+)U\)",
            header,
        )
    }
    extent = re.search(r"#define FDCAN_MESSAGE_RAM_SIZE (0x[\dA-Fa-f]+)U", source)
    if extent is None or elements.get("FDCAN_DATA_BYTES_8") != 4 or (
        elements.get("FDCAN_DATA_BYTES_64") != 18
    ):
        raise ValueError("could not verify the pinned HAL message RAM layout")
    return elements, int(extent[1], 16) // 4


def check(main_text: str, ioc_text: str) -> tuple[list[tuple[int, int, int]], list[str]]:
    elements, capacity = pinned_hal_layout()
    ioc = dict(line.split("=", 1) for line in ioc_text.splitlines() if "=" in line)
    errors = []
    ranges = []
    for bus, (prescaler, start, std, ext, tx) in {
        1: (6, 0, 1, 0, 4),
        2: (12, 512, 0, 1, 8),
        3: (6, 1024, 1, 0, 4),
    }.items():
        name = f"FDCAN{bus}"
        config = dict(re.findall(rf"\bhfdcan{bus}\.Init\.(\w+)\s*=\s*(\w+);", main_text))
        expected = DEFAULTS | {
            "NominalPrescaler": str(prescaler),
            "NominalTimeSeg1": "13",
            "NominalTimeSeg2": "2",
            "MessageRAMOffset": str(start),
            "StdFiltersNbr": str(std),
            "ExtFiltersNbr": str(ext),
            "RxFifo0ElmtsNbr": "16",
            "TxFifoQueueElmtsNbr": str(tx),
        }
        for field, value in expected.items():
            actual = config.get(field)
            authored = ioc.get(f"{name}.{field}", DEFAULTS.get(field))
            if actual != authored:
                errors.append(f"{name} {field} .ioc/C mismatch ({authored} vs {actual})")
            if actual != value:
                errors.append(f"{name} {field} expected {value}, got {actual}")
        try:
            offset = int(config["MessageRAMOffset"])
            words = (
                int(config["StdFiltersNbr"])
                + 2 * int(config["ExtFiltersNbr"])
                + int(config["RxFifo0ElmtsNbr"]) * elements[config["RxFifo0ElmtSize"]]
                + int(config["RxFifo1ElmtsNbr"]) * elements[config["RxFifo1ElmtSize"]]
                + int(config["RxBuffersNbr"]) * elements[config["RxBufferSize"]]
                + 2 * int(config["TxEventsNbr"])
                + (int(config["TxBuffersNbr"]) + int(config["TxFifoQueueElmtsNbr"]))
                * elements[config["TxElmtSize"]]
            )
        except (KeyError, ValueError):
            errors.append(f"{name} message RAM layout cannot be computed")
            continue
        end = offset + words
        ranges.append((offset, end, bus))
        # The pinned HAL computes an exclusive end address and compares it
        # with the address of the last word of the physical RAM.
        if not 0 <= offset < end <= capacity - 1:
            errors.append(f"{name} message RAM extent [{offset},{end}) exceeds HAL limit")

    for index, (start, end, bus) in enumerate(ranges):
        for other_start, other_end, other_bus in ranges[:index]:
            if start < other_end and other_start < end:
                errors.append(f"FDCAN{bus} message RAM overlaps FDCAN{other_bus}")
    return ranges, errors


def main() -> int:
    ranges, errors = check(MAIN.read_text(encoding="utf-8"), IOC.read_text(encoding="utf-8"))
    for start, end, bus in ranges:
        print(f"FDCAN{bus}: words [{start},{end})")
    for error in errors:
        print(f"::error::{error}")
    if not errors:
        print("PASS: FDCAN .ioc/C timing and non-overlapping message RAM")
    return int(bool(errors))


if __name__ == "__main__":
    sys.exit(main())
