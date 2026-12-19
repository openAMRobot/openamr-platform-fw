# SPDX-License-Identifier: MIT
"""The receive FIFOs of the base controller are in blocking mode (independent firmware audit, 19 Dec spot-check, finding H6).

The pop helper of the three CAN ports (App/Src/board_fdcan_rx.c) is a copy of the HAL's index arithmetic without its payload copy; its overwrite branch is dormant (the Phase 2
branch corrected the wrap to a modulo, and tests/host/base_io/test_ioc_contract.c checks that no source of the board selects the overwrite mode). The lift bus (FDCAN3) also
refuses to START when its RX FIFO 0 is not in blocking mode: this checks that the check is there and comes before the receive interrupt is enabled and the controller started.
"""
import pathlib
import re

ROOT = pathlib.Path(__file__).resolve().parents[2]
BOARD = ROOT / "boards" / "stm32" / "OpenAMRobot"


def _code(path):
    text = path.read_text(encoding="utf-8")
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def test_the_lift_bus_refuses_to_start_with_a_fifo_that_is_not_blocking():
    code = _code(BOARD / "App" / "Src" / "board_can3.c")
    start = code[code.index("bool board_can3_start(void)"):]
    start = start[: start.index("\n}\n")]
    check = start.index("FDCAN_RXF0C_F0OM")
    assert "FDCAN_RX_FIFO_BLOCKING" in start[check:check + 200]
    assert "return false;" in start[check:check + 300]
    assert check < start.index("HAL_FDCAN_ActivateNotification")
    assert check < start.index("HAL_FDCAN_Start")
