#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Board numbers for the Renode boot tests, taken from the firmware's own configuration headers.

Compiles tools/renode/oamr_board_dump.c with the host C compiler against boards/stm32/OpenAMRobot/Config
(the headers the firmware is built from), runs it, and writes into --out:

  board.json            the numbers (clock source, PLL, watchdog, outputs, inputs)
  oamr_h723_board.repl  the platform for this build: tests/renode/platforms/stm32h723.repl plus the HSE
                        frequency of the clock source and a pin monitor wired to every discrete output of
                        the board table

--hse-source is the CMake cache variable OAMR_HSE_SOURCE of the firmware build ("" = the default of
oamr_clock_config.h, or STLINK_MCO_8MHZ, or X3_25MHZ), so the platform's HSE follows the image that is
tested. With --elf the sizes of a few symbols are added to board.json (the tests check layouts they
read through symbols).
"""
import argparse
import json
import os
import struct
import subprocess
import sys
import tempfile

HSE_SOURCES = ("", "STLINK_MCO_8MHZ", "X3_25MHZ")
MICROROS_UARTS = ("", "BENCH", "ROBOT")
MICROROS_BAUDS = ("", "115200", "230400", "460800", "921600")
PIN_MONITOR_ADDRESS = 0xF0000000

INCLUDE_DIRS = (
    "boards/stm32/OpenAMRobot/Config",
    "boards/stm32/OpenAMRobot/App/Inc",
    "firmware/bms_daly/include",
    "firmware/common/include",
    "firmware/battery_monitor/include",
    "firmware/safety_io/include",
    "firmware/timebase/include",
)


BMS_SETTINGS = (("bms_board", "OAMR_BMS_BOARD_NUMBER_BUILD"), ("bms_poll_ms", "OAMR_BMS_POLL_PERIOD_MS_BUILD"),
                ("bms_stale_periods", "OAMR_BMS_STALE_PERIODS_BUILD"), ("fw6_low_mv", "OAMR_FW6_LOW_BATTERY_MV_BUILD"),
                ("fw6_hysteresis_mv", "OAMR_FW6_HYSTERESIS_MV_BUILD"))


def build_and_run_dump(repo, hse_source="", cc=None, microros_uart="", microros_baud="", zlac_comm_loss="", zlac_regen_3="",
                       zlac_regen_4="", bms_board="", bms_poll_ms="", bms_stale_periods="", fw6_low_mv="", fw6_hysteresis_mv=""):
    """Compile and run oamr_board_dump.c, return its stdout."""
    if hse_source not in HSE_SOURCES:
        raise ValueError("hse_source must be one of %r, not %r" % (HSE_SOURCES, hse_source))
    if microros_baud not in MICROROS_BAUDS:
        raise ValueError("microros_baud must be one of %r, not %r" % (MICROROS_BAUDS, microros_baud))
    if microros_uart not in MICROROS_UARTS:
        raise ValueError("microros_uart must be one of %r, not %r" % (MICROROS_UARTS, microros_uart))
    bms = dict(bms_board=bms_board, bms_poll_ms=bms_poll_ms, bms_stale_periods=bms_stale_periods, fw6_low_mv=fw6_low_mv,
               fw6_hysteresis_mv=fw6_hysteresis_mv)
    for name, value in (("zlac_comm_loss", zlac_comm_loss), ("zlac_regen_3", zlac_regen_3), ("zlac_regen_4", zlac_regen_4),
                        *bms.items()):
        if value and not value.isdigit():
            raise ValueError("%s must be a whole number, not %r" % (name, value))
    cc = cc or os.environ.get("CC", "cc")
    src = os.path.join(repo, "tools", "renode", "oamr_board_dump.c")
    with tempfile.TemporaryDirectory() as tmp:
        exe = os.path.join(tmp, "oamr_board_dump")
        cmd = [cc, "-std=c11", "-Wall", "-Wextra", "-Werror", "-o", exe, src]
        for inc in INCLUDE_DIRS:
            cmd += ["-I", os.path.join(repo, inc)]
        if hse_source:
            cmd.append("-DOAMR_HSE_SOURCE=OAMR_HSE_SOURCE_" + hse_source)
        if microros_uart:
            cmd.append("-DOAMR_MICROROS_UART=OAMR_MICROROS_UART_" + microros_uart)
        if microros_baud:
            cmd.append("-DOAMR_MICROROS_UART_BAUD_BUILD=" + microros_baud)
        # The same CMake cache variables the firmware build takes (OAMR_ZLAC_*), as the compile definitions they become.
        for macro, value in (("OAMR_ZLAC_COMM_LOSS_MS_BUILD", zlac_comm_loss), ("OAMR_ZLAC_REGEN_3_DV_BUILD", zlac_regen_3),
                             ("OAMR_ZLAC_REGEN_4_DV_BUILD", zlac_regen_4)):
            if value:
                cmd.append("-D%s=%s" % (macro, value))
        # The BMS and FW-6 settings (OAMR_BMS_*, OAMR_FW6_*), the same way.
        for key, macro in BMS_SETTINGS:
            if bms[key]:
                cmd.append("-D%s=%s" % (macro, bms[key]))
        subprocess.run(cmd, check=True)
        return subprocess.run([exe], check=True, capture_output=True, text=True).stdout


def parse_dump(text):
    board = {"outputs": [], "inputs": [], "adc": []}
    for line in text.splitlines():
        if not line.strip():
            continue
        key, _, value = line.partition("=")
        if key == "output":
            name, port, pin, inactive, pull_down = value.split(",")
            board["outputs"].append({"name": name, "port": port, "pin": int(pin), "inactive": int(inactive),
                                     "pull_down": int(pull_down)})
        elif key == "input":
            name, port, pin, pull, exti = value.split(",")
            board["inputs"].append({"name": name, "port": port, "pin": int(pin), "pull": int(pull), "exti": int(exti)})
        elif key == "adc":
            name, port, pin, rank, channel = value.split(",")
            board["adc"].append({"name": name, "port": port, "pin": int(pin), "rank": int(rank), "channel": int(channel)})
        elif key == "sense":
            board["sense"] = dict(zip(("r_top", "r_bottom", "vref_mv", "bits"), (int(v) for v in value.split(","))))
        elif key == "pll1":
            board["pll1"] = dict(zip(("divm", "divn", "divp", "divq", "divr", "fracn"), (int(v) for v in value.split(","))))
        elif key == "bms_record":
            board["bms_record"] = {name: int(offset) for name, _, offset in (item.partition(":") for item in value.split(","))}
        elif key in ("hse_source", "microros_uart", "microros_instance"):
            board[key] = value
        else:
            board[key] = int(value)
    return board


def board_repl(board, platform_path):
    """The platform of the image under test: the H723 description, the HSE frequency, one pin monitor input per output."""
    lines = [
        "// Generated by tools/renode/gen_board_vars.py from the firmware's configuration headers. Do not edit.",
        "// Clock source of the image under test: %s." % board["hse_source"],
        'using "%s"' % platform_path,
        "",
        "rcc:",
        "    hseFrequency: %d" % board["hse_hz"],
        "",
        "pins: Miscellaneous.OamrPinMonitor @ sysbus 0x%X" % PIN_MONITOR_ADDRESS,
        "    numberOfPins: %d" % len(board["outputs"]),
        "",
    ]
    # The ZLAC8015D of CAN1 (tests/renode/models/OamrZlacModel.cs), on the node number of the firmware's header; the
    # resc attaches it to the CAN1 hub.
    lines += [
        "zlac: Miscellaneous.OamrZlacModel @ sysbus",
        "    nodeId: %d" % board["zlac_node_id"],
        "",
    ]
    # The Daly BMS of CAN2 (tests/renode/models/OamrDalyModel.cs), on the board number of the firmware's header; the resc attaches it
    # to the CAN2 hub.
    lines += [
        "daly: Miscellaneous.OamrDalyModel @ sysbus",
        "    boardNumber: %d" % board["bms_board_number"],
        "",
    ]
    by_port = {}
    for index, out in enumerate(board["outputs"]):
        by_port.setdefault(out["port"], []).append((out["pin"], index))
    for port in sorted(by_port):
        lines.append("gpioPort%s:" % port)
        for pin, index in by_port[port]:
            lines.append("    %d -> pins@%d" % (pin, index))
        lines.append("")
    return "\n".join(lines)


def elf_symbols(path):
    """Name -> (address, size) of the symbols of a 32-bit little-endian ELF (no dependencies)."""
    with open(path, "rb") as f:
        data = f.read()
    if data[:4] != b"\x7fELF" or data[4] != 1 or data[5] != 1:
        raise ValueError("%s is not a 32-bit little-endian ELF" % path)
    e_shoff, = struct.unpack_from("<I", data, 0x20)
    e_shentsize, e_shnum = struct.unpack_from("<HH", data, 0x2E)
    sections = [struct.unpack_from("<IIIIIIIIII", data, e_shoff + i * e_shentsize) for i in range(e_shnum)]
    symbols = {}
    for sec in sections:
        sh_type, sh_offset, sh_size, sh_link, sh_entsize = sec[1], sec[4], sec[5], sec[6], sec[9]
        if sh_type != 2:  # SHT_SYMTAB
            continue
        strtab = sections[sh_link]
        for off in range(sh_offset, sh_offset + sh_size, sh_entsize):
            st_name, st_value, st_size = struct.unpack_from("<III", data, off)
            end = data.index(b"\0", strtab[4] + st_name)
            name = data[strtab[4] + st_name:end].decode()
            if name:
                symbols.setdefault(name, []).append((st_value, st_size))
    return symbols


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--repo", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
    ap.add_argument("--hse-source", default=os.environ.get("OAMR_HSE_SOURCE", ""), choices=HSE_SOURCES)
    ap.add_argument("--microros-uart", default=os.environ.get("OAMR_MICROROS_UART", ""), choices=MICROROS_UARTS,
                    help="the CMake cache variable OAMR_MICROROS_UART of the firmware build (empty = BENCH, USART3)")
    ap.add_argument("--microros-baud", default=os.environ.get("OAMR_MICROROS_UART_BAUD", ""), choices=MICROROS_BAUDS,
                    help="the CMake cache variable OAMR_MICROROS_UART_BAUD of the firmware build (empty = 115200)")
    ap.add_argument("--elf", help="add the sizes of the symbols the tests read")
    ap.add_argument("--zlac-comm-loss", default="", help="OAMR_ZLAC_COMM_LOSS_MS of the build under test (empty = default)")
    ap.add_argument("--zlac-regen-3", default="", help="OAMR_ZLAC_REGEN_3_DV of the build under test (empty = default)")
    ap.add_argument("--zlac-regen-4", default="", help="OAMR_ZLAC_REGEN_4_DV of the build under test (empty = default)")
    ap.add_argument("--bms-board", default="", help="OAMR_BMS_BOARD_NUMBER of the build under test (empty = default)")
    ap.add_argument("--bms-poll-ms", default="", help="OAMR_BMS_POLL_PERIOD_MS of the build under test (empty = default)")
    ap.add_argument("--bms-stale-periods", default="", help="OAMR_BMS_STALE_PERIODS of the build under test (empty = default)")
    ap.add_argument("--fw6-low-mv", default="", help="OAMR_FW6_LOW_BATTERY_MV of the build under test (empty = default)")
    ap.add_argument("--fw6-hysteresis-mv", default="", help="OAMR_FW6_HYSTERESIS_MV of the build under test (empty = default)")
    ap.add_argument("--out", required=True)
    args = ap.parse_args(argv)

    repo = os.path.abspath(args.repo)
    board = parse_dump(build_and_run_dump(repo, args.hse_source, microros_uart=args.microros_uart,
                                                         microros_baud=args.microros_baud, zlac_comm_loss=args.zlac_comm_loss,
                                                         zlac_regen_3=args.zlac_regen_3, zlac_regen_4=args.zlac_regen_4,
                                                         bms_board=args.bms_board, bms_poll_ms=args.bms_poll_ms,
                                                         bms_stale_periods=args.bms_stale_periods, fw6_low_mv=args.fw6_low_mv,
                                                         fw6_hysteresis_mv=args.fw6_hysteresis_mv))
    if args.elf:
        symbols = elf_symbols(args.elf)
        board["symbols"] = {name: {"count": len(found), "address": found[0][0], "size": found[0][1]}
                            for name, found in symbols.items() if name in ("latest", "uart_rx", "rx_storage", "debouncer", "edge_count", "board_loop_pass", "board_reset_log",
                                                                           "uwTick", "SystemCoreClock", "board_drive_record", "can1_stats", "board_drive_readback",
                                                                           "board_bms_record", "can2_stats")}
    os.makedirs(args.out, exist_ok=True)
    with open(os.path.join(args.out, "board.json"), "w") as f:
        json.dump(board, f, indent=2, sort_keys=True)
        f.write("\n")
    platform = os.path.join(repo, "tests", "renode", "platforms", "stm32h723.repl")
    with open(os.path.join(args.out, "oamr_h723_board.repl"), "w") as f:
        f.write(board_repl(board, platform))
    print("hse_source=%s hse_hz=%d micro-ROS UART=%s outputs=%d inputs=%d -> %s" % (
        board["hse_source"], board["hse_hz"], board["microros_instance"], len(board["outputs"]), len(board["inputs"]),
        args.out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
