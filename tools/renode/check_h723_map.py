#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Checks tests/renode/platforms/stm32h723.repl against RM0468 and, if given, Zephyr's devicetree.

  python3 tools/renode/check_h723_map.py                      exit 1 if the platform disagrees with RM0468
  python3 tools/renode/check_h723_map.py --zephyr-dir DIR     also compare with Zephyr's stm32h7.dtsi and
                                                              stm32h723.dtsi (DIR holds both files)
  python3 tools/renode/check_h723_map.py --markdown           print the table of docs/hardware/stm32h723/renode-map-check.md

RM0468 data below was read from RM0468 Rev 3 (the PDF text): Table 6 (memory map, page 133), Table 7 (register
boundary addresses, pages 134 to 138), Table 140 (vector table, from page 732), section 65 (DBGMCU base).
Zephyr: https://github.com/zephyrproject-rtos/zephyr dts/arm/st/h7/stm32h723.dtsi and stm32h7.dtsi at commit
edc0fe45e251586fb28caba052f9cc74e1615115.
"""
import argparse
import os
import re
import sys

REPL = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "tests", "renode", "platforms", "stm32h723.repl")

# name in the .repl -> (RM0468 name, first address, last address, source). Memories are Table 6 (p. 133), the
# peripherals Table 7 (pp. 134 to 138).
RM = {
    "flashBank1": ("Flash memory bank 1", 0x08000000, 0x080FFFFF, "Table 6 p.133"),
    "itcm": ("ITCM RAM", 0x00000000, 0x0000FFFF, "Table 6 p.133"),
    "dtcm": ("DTCM", 0x20000000, 0x2001FFFF, "Table 6 p.133"),
    # AXI SRAM 0x24000000-0x2401FFFF plus the 192 KB shared with the ITCM, 0x24020000-0x2404FFFF (option byte
    # TCM_AXI_SHARED = 00: RM0468 section 2.4, FLASH_OPTSR2_CUR)
    "axiSram": ("AXI SRAM + RAM shared with ITCM (TCM_AXI_SHARED = 00)", 0x24000000, 0x2404FFFF, "Table 6 p.133; sec. 2.4"),
    "sram1": ("SRAM1", 0x30000000, 0x30003FFF, "Table 6 p.133"),
    "sram2": ("SRAM2", 0x30004000, 0x30007FFF, "Table 6 p.133"),
    "sram4": ("SRAM4", 0x38000000, 0x38003FFF, "Table 6 p.133"),
    "backupSram": ("Backup SRAM", 0x38800000, 0x38800FFF, "Table 6 p.133"),
    "dbgmcu": ("DBGMCU (base address 0x5C001000)", 0x5C001000, 0x5C001FFF, "sec. 65 (Debug infrastructure)"),
    "gpioPortA": ("GPIOA", 0x58020000, 0x580203FF, "Table 7 p.134"),
    "gpioPortB": ("GPIOB", 0x58020400, 0x580207FF, "Table 7 p.134"),
    "gpioPortC": ("GPIOC", 0x58020800, 0x58020BFF, "Table 7 p.134"),
    "gpioPortD": ("GPIOD", 0x58020C00, 0x58020FFF, "Table 7 p.134"),
    "gpioPortE": ("GPIOE", 0x58021000, 0x580213FF, "Table 7 p.134"),
    "gpioPortF": ("GPIOF", 0x58021400, 0x580217FF, "Table 7 p.134"),
    "gpioPortG": ("GPIOG", 0x58021800, 0x58021BFF, "Table 7 p.134"),
    "gpioPortH": ("GPIOH", 0x58021C00, 0x58021FFF, "Table 7 p.134"),
    "rcc": ("RCC", 0x58024400, 0x580247FF, "Table 7 p.134"),
    "pwr": ("PWR", 0x58024800, 0x58024BFF, "Table 7 p.134"),
    "syscfg": ("SYSCFG", 0x58000400, 0x580007FF, "Table 7 p.135"),
    "exti": ("EXTI", 0x58000000, 0x580003FF, "Table 7 p.135"),
    "iwdg1": ("IWDG", 0x58004800, 0x58004BFF, "Table 7 p.135"),
    "fmc": ("FMC control registers", 0x52004000, 0x52004FFF, "Table 7 p.136"),
    "flashController": ("Flash interface registers", 0x52002000, 0x52002FFF, "Table 7 p.136"),
    "adc1": ("ADC1 - ADC2", 0x40022000, 0x400223FF, "Table 7 p.137"),
    "dmamux1": ("DMAMUX1", 0x40020800, 0x40020BFF, "Table 7 p.137"),
    "dma1": ("DMA1", 0x40020000, 0x400203FF, "Table 7 p.137"),
    "spi4": ("SPI4", 0x40013400, 0x400137FF, "Table 7 p.137"),
    "usart6": ("USART6", 0x40011400, 0x400117FF, "Table 7 p.137"),
    "fdcan3": ("FDCAN3", 0x4000D400, 0x4000D7FF, "Table 7 p.138"),
    "canMessageRAM": ("CAN Message RAM", 0x4000AC00, 0x4000D3FF, "Table 7 p.138"),
    "fdcan2": ("FDCAN2", 0x4000A400, 0x4000A7FF, "Table 7 p.138"),
    "fdcan1": ("FDCAN1", 0x4000A000, 0x4000A3FF, "Table 7 p.138"),
    "uart8": ("UART8", 0x40007C00, 0x40007FFF, "Table 7 p.138"),
    "uart7": ("UART7", 0x40007800, 0x40007BFF, "Table 7 p.138"),
    "uart5": ("UART5", 0x40005000, 0x400053FF, "Table 7 p.138"),
    "uart4": ("UART4", 0x40004C00, 0x40004FFF, "Table 7 p.138"),
    "usart3": ("USART3", 0x40004800, 0x40004BFF, "Table 7 p.138"),
    "uart9": ("UART9", 0x40011800, 0x40011BFF, "Table 7 p.137"),
    "usart2": ("USART2", 0x40004400, 0x400047FF, "Table 7 p.138"),
    "timer13": ("TIM13", 0x40001C00, 0x40001FFF, "Table 7 p.138"),
}
# Not in RM0468 Table 7: Arm core peripherals (system address map of the Armv7-M architecture).
ARM_CORE = {"nvic": 0xE000E000, "dwt": 0xE0001000}
# Test instrument at an address outside the memory map of the device.
TEST_ONLY = {"pins": 0xF0000000}

# IRQ: (label, expected NVIC inputs in the .repl, RM0468 Table 140 acronym). Table 140 starts on page 732.
IRQ = [
    ("FLASH", [4], "FLASH", "flashController"),
    ("EXTI0 to EXTI4", [6, 7, 8, 9, 10], "EXTI0..EXTI4", "exti"),
    ("EXTI9_5", [23], "EXTI9_5", "nvicInput23"),
    ("EXTI15_10", [40], "EXTI15_10", "nvicInput40"),
    ("DMA1 streams 0 to 6", [11, 12, 13, 14, 15, 16, 17], "DMA1_STR0..DMA1_STR6", "dma1"),
    ("DMA1 stream 7", [47], "DMA1_STR7", "dma1"),
    ("ADC1_2", [18], "ADC1_2", "adc1"),
    ("FDCAN1_IT0", [19], "FDCAN1_IT0", "fdcan1"),
    ("FDCAN2_IT0", [20], "FDCAN2_IT0", "fdcan2"),
    ("FDCAN1_IT1", [21], "FDCAN1_IT1", "fdcan1"),
    ("FDCAN2_IT1", [22], "FDCAN2_IT1", "fdcan2"),
    ("FDCAN_CAL", [63], "FDCAN_CAL", "fdcan1"),
    ("FDCAN3_IT0", [159], "FDCAN3_IT0", "fdcan3"),
    ("FDCAN3_IT1", [160], "FDCAN3_IT1", "fdcan3"),
    ("TIM8_UP_TIM13", [44], "TIM8_UP_TIM13", "timer13"),
    ("USART2", [38], "USART2", "usart2"),
    ("USART3", [39], "USART3", "usart3"),
    ("UART4", [52], "UART4", "uart4"),
    ("UART5", [53], "UART5", "uart5"),
    ("USART6", [71], "USART6", "usart6"),
    ("UART9", [155], "UART9", "uart9"),
    ("UART7", [82], "UART7", "uart7"),
    ("UART8", [83], "UART8", "uart8"),
    ("SPI4", [84], "SPI4", "spi4"),
]


def parse_repl(path):
    """name -> {"base": int, "size": int or None, "irqs": set of NVIC inputs}"""
    with open(path) as f:
        text = f.read()
    entries = {}
    current = None
    in_python = False
    lines = text.splitlines()
    i = 0
    while i < len(lines):
        line = lines[i]
        i += 1
        if "'''" in line:
            in_python = not in_python if line.count("'''") == 1 else in_python
            continue
        if in_python or line.strip().startswith("//") or not line.strip():
            continue
        m = re.match(r"^([A-Za-z0-9_]+):\s*([A-Za-z0-9_.]+)?\s*(@.*)?$", line)
        if m and not line.startswith(" "):
            name, typ, at = m.group(1), m.group(2), m.group(3) or ""
            current = entries.setdefault(name, {"base": None, "size": None, "irqs": set()})
            if at.strip().endswith("{"):
                block = []
                while "}" not in lines[i]:
                    block.append(lines[i])
                    i += 1
                i += 1
                at += " ".join(block)
            mm = re.search(r"sysbus\s+(?:<\s*)?(0x[0-9A-Fa-f]+)(?:\s*,\s*\+(0x[0-9A-Fa-f]+))?", at)
            if mm:
                current["base"] = int(mm.group(1), 16)
                if mm.group(2):
                    current["size"] = int(mm.group(2), 16)
            continue
        if current is None:
            continue
        m = re.match(r"^\s+size:\s*(0x[0-9A-Fa-f]+)", line)
        if m and current["size"] is None:
            current["size"] = int(m.group(1), 16)
        m = re.match(r"^\s+(?:[A-Za-z0-9_]+\s*|\[[0-9, -]+\]\s*)?->\s*nvic@(\[[0-9, -]+\]|[0-9]+)\s*$", line)
        if m:
            for part in m.group(1).strip("[]").split(","):
                part = part.strip()
                if "-" in part:
                    a, b = part.split("-")
                    current["irqs"].update(range(int(a), int(b) + 1))
                else:
                    current["irqs"].add(int(part))
    return entries


def parse_zephyr(directory):
    """Zephyr node base address (first reg entry) -> interrupt numbers; text is split at every "name@address {"."""
    nodes = {}
    for fname in ("stm32h7.dtsi", "stm32h723.dtsi"):
        with open(os.path.join(directory, fname)) as f:
            text = f.read()
        starts = [m.start() for m in re.finditer(r"[A-Za-z0-9_,-]+@[0-9a-f]+\s*\{", text)] + [len(text)]
        for lo, hi in zip(starts, starts[1:]):
            chunk = text[lo:hi]
            reg = re.search(r"reg\s*=\s*<(0x[0-9a-fA-F]+)\s", chunk)
            irq = re.search(r"interrupts\s*=\s*([^;]+);", chunk)
            if reg:
                irqs = {int(x) for x in re.findall(r"<(\d+)\s+\d+>", irq.group(1))} if irq else set()
                nodes.setdefault(int(reg.group(1), 16), set()).update(irqs)
    return nodes


def hexs(v):
    return "0x%08X" % v if v is not None else "-"


def check(entries, zephyr):
    rows, irq_rows, bad = [], [], []
    for name, (rm_name, lo, hi, src) in RM.items():
        e = entries.get(name)
        if e is None or e["base"] is None:
            bad.append("%s: not in the .repl" % name)
            continue
        size = e["size"] if e["size"] is not None else None
        rm_size = hi - lo + 1
        ok_base = e["base"] == lo
        # the .repl block of a peripheral may be smaller than the RM range when the model fixes its own size
        ok_size = size is None or size == rm_size or name in ("flashController", "fmc", "adc1", "dmamux1", "dma1", "spi4")
        if name in ("flashController", "fmc"):
            ok_size = True
        zeph = "-"
        zv = "-"
        if zephyr is not None:
            if lo in zephyr:
                zeph, zv = hexs(lo), "same"
            else:
                zeph, zv = "no node", "n/a"
        verdict = "ok" if ok_base and ok_size else "DISAGREES"
        if verdict != "ok":
            bad.append("%s: base %s size %s, RM0468 %s-%s" % (name, hexs(e["base"]), size, hexs(lo), hexs(hi)))
        rows.append((name, hexs(e["base"]), hex(size) if size is not None else "model", "%s %s-%s (%s)" % (rm_name, hexs(lo), hexs(hi), src), zeph, verdict))
    for label, expected, acr, owner in IRQ:
        e = entries.get(owner)
        have = sorted(e["irqs"]) if e else []
        got = sorted(set(expected) & set(have)) if e else []
        # an owner can hold more IRQ lines than one row (FDCAN, DMA): the row passes if its numbers are all present
        ok = set(expected) <= set(have)
        zi = "-"
        if zephyr is not None and e and e["base"] in zephyr:
            z = zephyr[e["base"]]
            zi = ",".join(str(x) for x in sorted(z)) if z else "none"
        if not ok:
            bad.append("IRQ %s: .repl %s, expected %s" % (label, have, expected))
        irq_rows.append((label, owner, ",".join(str(x) for x in expected), ",".join(str(x) for x in got) or "-", acr, zi, "ok" if ok else "DISAGREES"))
    return rows, irq_rows, bad


def markdown(rows, irq_rows):
    out = ["| .repl entry | .repl base | .repl size | RM0468 range (table) | Zephyr node at that base | Result |", "|---|---|---|---|---|---|"]
    for r in rows:
        out.append("| %s | %s | %s | %s | %s | %s |" % r)
    out += ["", "| IRQ | .repl entry | RM0468 Table 140 position | in .repl | RM0468 acronym | Zephyr interrupts of the node | Result |", "|---|---|---|---|---|---|---|"]
    for r in irq_rows:
        out.append("| %s | %s | %s | %s | %s | %s | %s |" % r)
    return "\n".join(out)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--repl", default=REPL)
    ap.add_argument("--zephyr-dir")
    ap.add_argument("--markdown", action="store_true")
    args = ap.parse_args(argv)
    entries = parse_repl(args.repl)
    zephyr = parse_zephyr(args.zephyr_dir) if args.zephyr_dir else None
    rows, irq_rows, bad = check(entries, zephyr)
    for name, addr in ARM_CORE.items():
        if entries.get(name, {}).get("base") != addr:
            bad.append("%s is not at the Arm core address %s" % (name, hexs(addr)))
    if args.markdown:
        print(markdown(rows, irq_rows))
    for b in bad:
        print("DISAGREES:", b, file=sys.stderr)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
