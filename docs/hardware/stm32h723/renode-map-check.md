# STM32H723 Renode platform: map check

Every region, peripheral base address and interrupt of
`tests/renode/platforms/stm32h723.repl` against the two documents that define the device:

- **RM0468 Rev 3**: Table 6 (memory map, page 133), Table 7 (register boundary addresses, pages 134 to 138),
  Table 140 (NVIC vector table, from page 732), section 2.4 (embedded SRAM, option byte TCM_AXI_SHARED) and
  section 65 (DBGMCU, base address 0x5C001000).
- **Zephyr** `dts/arm/st/h7/stm32h723.dtsi` and the `stm32h7.dtsi` it includes, at commit
  `edc0fe45e251586fb28caba052f9cc74e1615115` (16 Dec 2026).

The tables are produced by `tools/renode/check_h723_map.py`, which reads the .repl and holds the RM0468 numbers
(read from the PDF text) as data. `python3 tools/renode/check_h723_map.py` fails if the platform file leaves them (it runs in
CI and in `test_check_h723_map.py`); with `--zephyr-dir` it also looks up the Zephyr node that has the same base
address, and with `--markdown` it prints the tables below. "Zephyr node at that base" is the node whose first
`reg` entry is that address; "no node" means Zephyr has no node there (see the notes).

The upstream files the platform was derived from are Renode v1.17.1 (commit
`e91f8232b77f0b73d8f0804da6d2b231be4af046`) `platforms/cpus/stm32h7.repl`, `stm32h743.repl` and
`platforms/boards/nucleo_h753zi.repl`, with the model classes of renode-infrastructure
`137582ff0564c25f0bf3ea24870018c87a66f88c`.

## Addresses

| .repl entry | .repl base | .repl size | RM0468 range (table) | Zephyr node at that base | Result |
|---|---|---|---|---|---|
| flashBank1 | 0x08000000 | 0x100000 | Flash memory bank 1 0x08000000-0x080FFFFF (Table 6 p.133) | no node | ok |
| itcm | 0x00000000 | 0x10000 | ITCM RAM 0x00000000-0x0000FFFF (Table 6 p.133) | 0x00000000 | ok |
| dtcm | 0x20000000 | 0x20000 | DTCM 0x20000000-0x2001FFFF (Table 6 p.133) | 0x20000000 | ok |
| axiSram | 0x24000000 | 0x50000 | AXI SRAM + RAM shared with ITCM (TCM_AXI_SHARED = 00) 0x24000000-0x2404FFFF (Table 6 p.133; sec. 2.4) | 0x24000000 | ok |
| sram1 | 0x30000000 | 0x4000 | SRAM1 0x30000000-0x30003FFF (Table 6 p.133) | 0x30000000 | ok |
| sram2 | 0x30004000 | 0x4000 | SRAM2 0x30004000-0x30007FFF (Table 6 p.133) | 0x30004000 | ok |
| sram4 | 0x38000000 | 0x4000 | SRAM4 0x38000000-0x38003FFF (Table 6 p.133) | 0x38000000 | ok |
| backupSram | 0x38800000 | 0x1000 | Backup SRAM 0x38800000-0x38800FFF (Table 6 p.133) | 0x38800000 | ok |
| dbgmcu | 0x5C001000 | 0x1000 | DBGMCU (base address 0x5C001000) 0x5C001000-0x5C001FFF (sec. 65 (Debug infrastructure)) | no node | ok |
| gpioPortA | 0x58020000 | 0x400 | GPIOA 0x58020000-0x580203FF (Table 7 p.134) | 0x58020000 | ok |
| gpioPortB | 0x58020400 | 0x400 | GPIOB 0x58020400-0x580207FF (Table 7 p.134) | 0x58020400 | ok |
| gpioPortC | 0x58020800 | 0x400 | GPIOC 0x58020800-0x58020BFF (Table 7 p.134) | 0x58020800 | ok |
| gpioPortD | 0x58020C00 | 0x400 | GPIOD 0x58020C00-0x58020FFF (Table 7 p.134) | 0x58020C00 | ok |
| gpioPortE | 0x58021000 | 0x400 | GPIOE 0x58021000-0x580213FF (Table 7 p.134) | 0x58021000 | ok |
| gpioPortF | 0x58021400 | 0x400 | GPIOF 0x58021400-0x580217FF (Table 7 p.134) | 0x58021400 | ok |
| gpioPortG | 0x58021800 | 0x400 | GPIOG 0x58021800-0x58021BFF (Table 7 p.134) | 0x58021800 | ok |
| gpioPortH | 0x58021C00 | 0x400 | GPIOH 0x58021C00-0x58021FFF (Table 7 p.134) | 0x58021C00 | ok |
| rcc | 0x58024400 | model | RCC 0x58024400-0x580247FF (Table 7 p.134) | 0x58024400 | ok |
| pwr | 0x58024800 | 0x400 | PWR 0x58024800-0x58024BFF (Table 7 p.134) | 0x58024800 | ok |
| syscfg | 0x58000400 | model | SYSCFG 0x58000400-0x580007FF (Table 7 p.135) | no node | ok |
| exti | 0x58000000 | model | EXTI 0x58000000-0x580003FF (Table 7 p.135) | 0x58000000 | ok |
| iwdg1 | 0x58004800 | model | IWDG 0x58004800-0x58004BFF (Table 7 p.135) | 0x58004800 | ok |
| fmc | 0x52004000 | 0x1000 | FMC control registers 0x52004000-0x52004FFF (Table 7 p.136) | 0x52004000 | ok |
| flashController | 0x52002000 | model | Flash interface registers 0x52002000-0x52002FFF (Table 7 p.136) | 0x52002000 | ok |
| adc1 | 0x40022000 | model | ADC1 - ADC2 0x40022000-0x400223FF (Table 7 p.137) | 0x40022000 | ok |
| dmamux1 | 0x40020800 | model | DMAMUX1 0x40020800-0x40020BFF (Table 7 p.137) | 0x40020800 | ok |
| dma1 | 0x40020000 | model | DMA1 0x40020000-0x400203FF (Table 7 p.137) | 0x40020000 | ok |
| spi4 | 0x40013400 | model | SPI4 0x40013400-0x400137FF (Table 7 p.137) | 0x40013400 | ok |
| usart6 | 0x40011400 | model | USART6 0x40011400-0x400117FF (Table 7 p.137) | 0x40011400 | ok |
| uart9 | 0x40011800 | model | UART9 0x40011800-0x40011BFF (Table 7 p.137) | 0x40011800 | ok |
| fdcan3 | 0x4000D400 | model | FDCAN3 0x4000D400-0x4000D7FF (Table 7 p.138) | 0x4000D400 | ok |
| canMessageRAM | 0x4000AC00 | 0x2800 | CAN Message RAM 0x4000AC00-0x4000D3FF (Table 7 p.138) | no node | ok |
| fdcan2 | 0x4000A400 | model | FDCAN2 0x4000A400-0x4000A7FF (Table 7 p.138) | 0x4000A400 | ok |
| fdcan1 | 0x4000A000 | model | FDCAN1 0x4000A000-0x4000A3FF (Table 7 p.138) | 0x4000A000 | ok |
| uart8 | 0x40007C00 | model | UART8 0x40007C00-0x40007FFF (Table 7 p.138) | 0x40007C00 | ok |
| uart7 | 0x40007800 | model | UART7 0x40007800-0x40007BFF (Table 7 p.138) | 0x40007800 | ok |
| uart5 | 0x40005000 | model | UART5 0x40005000-0x400053FF (Table 7 p.138) | 0x40005000 | ok |
| uart4 | 0x40004C00 | model | UART4 0x40004C00-0x40004FFF (Table 7 p.138) | 0x40004C00 | ok |
| usart3 | 0x40004800 | model | USART3 0x40004800-0x40004BFF (Table 7 p.138) | 0x40004800 | ok |
| usart2 | 0x40004400 | model | USART2 0x40004400-0x400047FF (Table 7 p.138) | 0x40004400 | ok |
| timer13 | 0x40001C00 | model | TIM13 0x40001C00-0x40001FFF (Table 7 p.138) | 0x40001C00 | ok |

## Interrupts

NVIC input numbers, RM0468 Table 140 (vector table; position 0 is the first interrupt after SysTick). An EXTI9_5 or EXTI15_10 row is wired through a combined input, as in the upstream file.

| IRQ | .repl entry | RM0468 Table 140 position | in .repl | RM0468 acronym | Zephyr interrupts of the node | Result |
|---|---|---|---|---|---|---|
| FLASH | flashController | 4 | 4 | FLASH | 4 | ok |
| EXTI0 to EXTI4 | exti | 6,7,8,9,10 | 6,7,8,9,10 | EXTI0..EXTI4 | 6,7,8,9,10,23,40 | ok |
| EXTI9_5 | nvicInput23 | 23 | 23 | EXTI9_5 | - | ok |
| EXTI15_10 | nvicInput40 | 40 | 40 | EXTI15_10 | - | ok |
| DMA1 streams 0 to 6 | dma1 | 11,12,13,14,15,16,17 | 11,12,13,14,15,16,17 | DMA1_STR0..DMA1_STR6 | 11,12,13,14,15,16,17,47 | ok |
| DMA1 stream 7 | dma1 | 47 | 47 | DMA1_STR7 | 11,12,13,14,15,16,17,47 | ok |
| ADC1_2 | adc1 | 18 | 18 | ADC1_2 | 18 | ok |
| FDCAN1_IT0 | fdcan1 | 19 | 19 | FDCAN1_IT0 | 19,21,63 | ok |
| FDCAN2_IT0 | fdcan2 | 20 | 20 | FDCAN2_IT0 | 20,22,63 | ok |
| FDCAN1_IT1 | fdcan1 | 21 | 21 | FDCAN1_IT1 | 19,21,63 | ok |
| FDCAN2_IT1 | fdcan2 | 22 | 22 | FDCAN2_IT1 | 20,22,63 | ok |
| FDCAN_CAL | fdcan1 | 63 | 63 | FDCAN_CAL | 19,21,63 | ok |
| FDCAN3_IT0 | fdcan3 | 159 | 159 | FDCAN3_IT0 | 63,159,160 | ok |
| FDCAN3_IT1 | fdcan3 | 160 | 160 | FDCAN3_IT1 | 63,159,160 | ok |
| TIM8_UP_TIM13 | timer13 | 44 | 44 | TIM8_UP_TIM13 | 44 | ok |
| USART2 | usart2 | 38 | 38 | USART2 | 38 | ok |
| USART3 | usart3 | 39 | 39 | USART3 | 39 | ok |
| UART4 | uart4 | 52 | 52 | UART4 | 52 | ok |
| UART5 | uart5 | 53 | 53 | UART5 | 53 | ok |
| USART6 | usart6 | 71 | 71 | USART6 | 71 | ok |
| UART9 | uart9 | 155 | 155 | UART9 | 155 | ok |
| UART7 | uart7 | 82 | 82 | UART7 | 82 | ok |
| UART8 | uart8 | 83 | 83 | UART8 | 83 | ok |
| SPI4 | spi4 | 84 | 84 | SPI4 | 84 | ok |

Not in the tables (not in RM0468 Table 7, and no Zephyr node): the NVIC at 0xE000E000 and the DWT at
0xE0001000 are Arm core peripherals of the Armv7-M system address map and are kept as in the upstream file; the
test instrument (`pins` at 0xF0000000) is outside the memory map on purpose.

## Result: agreements

All 41 address entries and all 24 interrupt rows agree with RM0468. Where Zephyr has a node at the same base, its
interrupt numbers agree as well. No disagreement between the .repl and RM0468 is left.

## Disagreements found, and what was done

| # | Between | What | Resolution |
|---|---|---|---|
| 1 | Renode upstream H743 file and RM0468 (H723) | flash in two banks of 1 MB (second at 0x08100000); the H723 has one bank, 0x08000000 to 0x080FFFFF (Table 6) | one bank; the flash controller model needs a second block, given a block that is not on the bus |
| 2 | Renode upstream and RM0468 | SRAM3 at 0x30040000 (32 KB), SRAM1 128 KB and SRAM2 128 KB at 0x30000000 and 0x30020000, SRAM4 64 KB, AXI SRAM 512 KB, ITCM 64 KB | SRAM1 16 KB, SRAM2 16 KB at 0x30004000, SRAM4 16 KB, no SRAM3, AXI SRAM 320 KB (Table 6 and section 2.4) |
| 3 | Renode upstream and DS13313 Rev 5 Table 38 | IWDG clock 56 kHz; LSI is 32 kHz typical (29.4 to 33.6 kHz) | 32 kHz |
| 4 | Renode upstream and Zephyr | DMAMUX1 with 115 request inputs (H743); the H723 has 129 (Zephyr stm32h723.dtsi, `dma-requests = <129>`) | 129. RM0468 Table 118 (DMAMUX1 inputs) was not machine-checked for this count |
| 5 | Renode upstream and RM0468 | SPI4 interrupt left unconnected although the SPI model has an IRQ output (position 84 in Table 140, Zephyr 84) | connected to NVIC input 84 |
| 6 | Renode upstream and RM0468 | FDCAN3 absent (H743 has two FDCAN) | FDCAN3 at 0x4000D400, IRQ 159 and 160 (Tables 7 and 140; Zephyr agrees: `can@4000d400`, interrupts 159, 160, 63), message RAM shared with FDCAN1 and 2 (0x4000AC00 to 0x4000D3FF, Table 7) |
| 7 | Zephyr's own comment and RM0468 | stm32h723.dtsi, comment of `sram0`: "AXI SRAM (128KB with shared ITCM 192KB as TCM_AXI_SHARED is 000)". The same node says 320 KB, and RM0468 section 2.4 says 00 means 64 KB ITCM and 320 KB AXI | the comment is wrong, the size is right; the platform follows RM0468 and the **factory default** of the option byte. A part with another setting has another map (01: 128 KB ITCM / 256 KB AXI, 10: 192 / 192, 11: 256 / 128) |
| 8 | Zephyr and RM0468 | Zephyr's FDCAN `reg` second entry is the part of the message RAM that one instance uses (for example FDCAN1 0x4000AC00 size 0x350, FDCAN3 size 0x9F0); RM0468 Table 7 gives one 10 KB message RAM, 0x4000AC00 to 0x4000D3FF | not a disagreement of the address; the platform has the whole 0x2800 bytes as one shared block |
| 9 | RM0468 Table 6 and itself | the system memory row reads "0x1FF00000 - 0x1FEFFFFF" (a misprint) | the system memory area is not modelled (the image does not read it) |
| 10 | Renode RCC model | PLL input range test is written with `&&` instead of `||` in `Pll1Frequecy` (source of renode-infrastructure 137582ff), so it never warns that ref1_ck is outside 1 to 16 MHz | not worked around; the clock check of the boot test does not rely on that warning |
| 11 | RM0468 and DS13313 | PLL input minimum: RM0468 section 8.7.11 has a 1 to 2 MHz range, DS13313 Table 39 gives 2 MHz minimum | affects the 25 MHz clock option only; resolved there with the fractional divider and a 12.5 MHz PLL input (`clock-source-x3.md`) |

## Notes on "no node"

- **flashBank1**: Zephyr's `flash0` node is `flash@8000000` without a `reg` in the SoC file (the size comes from the board file). Its
  `erase-block-size` of 128 KB agrees with a flash of 128 KB sectors; the 1 MB size is RM0468 Table 6.
- **dbgmcu**: Zephyr has no node. The address is RM0468 section 65.
- **syscfg**: Zephyr describes SYSCFG through its clock and EXTI nodes, not as a node of its own.
- **canMessageRAM**: it appears in Zephyr only as the second `reg` entry of the FDCAN nodes (row 8 above).
