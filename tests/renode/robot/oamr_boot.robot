*** Settings ***
Documentation     Boot tests of the Release image of the STM32H723 base controller in Renode 1.17.1.
...               The ELF is the one that is flashed (OAMR_ELF); nothing in it is specific to Renode.
...               Every model gap is handled in the platform, in stm32h723.resc or here, never in the firmware.
...               See docs/guides/renode-h723.md for what these tests prove and what they do not.
Library           OperatingSystem
Library           Process
Library           String
Resource          ${RENODEKEYWORDS}
Suite Setup       Prepare Board
Suite Teardown    Teardown
Test Setup        Create Board
Test Teardown     Test Teardown

*** Variables ***
${REPO}                  ${CURDIR}/../../..
${ELF}                   %{OAMR_ELF=${REPO}/boards/stm32/OpenAMRobot/build/Release/OpenAMRobot.elf}
${HSE_SOURCE}            %{OAMR_HSE_SOURCE=}
# The CMake cache variable OAMR_MICROROS_UART of the build under test: empty or BENCH (USART3), ROBOT (UART9).
${MICROROS_UART}         %{OAMR_MICROROS_UART=}
# The CMake cache variable OAMR_MICROROS_UART_BAUD of the build under test: empty (115200), 230400, 460800 or 921600.
${MICROROS_BAUD}         %{OAMR_MICROROS_UART_BAUD=}
# USART_BRR is at offset 0x0C (RM0468 section 53.8); USART3 is at 0x40004800 and UART9 at 0x40011800 (RM0468 Table 7).
${USART3_BASE}           ${0x40004800}
${UART9_BASE}            ${0x40011800}
${USART_BRR_OFFSET}      ${0x0C}
${OUT}                   %{OAMR_RENODE_OUT=${REPO}/build/renode}
# The CMake cache variables OAMR_ZLAC_COMM_LOSS_MS, OAMR_ZLAC_REGEN_3_DV and OAMR_ZLAC_REGEN_4_DV of the build under test (empty = defaults).
${ZLAC_COMM_LOSS}        %{OAMR_ZLAC_COMM_LOSS_MS=}
${ZLAC_REGEN_3}          %{OAMR_ZLAC_REGEN_3_DV=}
${ZLAC_REGEN_4}          %{OAMR_ZLAC_REGEN_4_DV=}
# The CMake cache variables of the BMS and FW-6 settings of the build under test (empty = the defaults of Config/oamr_bms_config.h).
${BMS_BOARD}             %{OAMR_BMS_BOARD_NUMBER=}
${BMS_POLL_MS}           %{OAMR_BMS_POLL_PERIOD_MS=}
${BMS_STALE_PERIODS}     %{OAMR_BMS_STALE_PERIODS=}
${FW6_LOW_MV}            %{OAMR_FW6_LOW_BATTERY_MV=}
${FW6_HYSTERESIS_MV}     %{OAMR_FW6_HYSTERESIS_MV=}
# Virtual seconds. Init takes about 40000 instructions (2 ms at 20 MIPS); the boot watchdog period is 500 ms.
${BOOT_LIMIT}            0.3
# Renode 1.17.1's RCC model (STM32H7_RCC.cs) computes PLL1 P from DIVM, DIVN and DIVP only: PLL1FRACEN and FRACN1 are
# tags, they are written and read back as 0. For an image with a fractional PLL (the 25 MHz crystal: DIVM 2, DIVN 30,
# FRACN 5898) the HAL therefore computes SystemCoreClock = HSE / DIVM * DIVN / DIVP = 187.5 MHz, the same 187.5 MHz that
# the model runs SysTick at (so the HAL tick stays exact), and not the 191.999816 MHz of the real PLL. Only an image with
# FRACN not 0 gets a tolerance, only on the SystemCoreClock comparison of the clock test, and it is not a number
# chosen by hand: Clock Tolerance Percent computes it from the board numbers as the smallest value that covers exactly
# that omission. The 8 MHz image keeps the exact check, and the tick-rate checks stay exact for both (they also catch
# the HSE of the platform being wrong).
# IWDG1 PR and RLR (RM0468 section 50.4, base 0x58004800 from Table 7); GPIOG IDR and ODR (section 11.4, base 0x58021800).
${IWDG_KR}               ${0x58004800}
# The test instrument (OamrPinMonitor) sits at 0xF0000000, outside the device's memory map; scratch words at 0x10.
${PROBE_SCRATCH_TIME}    ${0xF0000010}
${PROBE_SCRATCH_HIT}     ${0xF0000014}
${PROBE_SCRATCH_ORDER}   ${0xF0000018}
${PROBE_SCRATCH_PLLON}   ${0xF000001C}
${IWDG_PR}               ${0x58004804}
${IWDG_RLR}              ${0x58004808}
${GPIOG_IDR}             ${0x58021810}
${GPIOG_ODR}             ${0x58021814}
# board_sense_t (App/Inc/board_sense.h) as board_sense.c holds it in the symbol latest: valid at 0, time_us (64 bit) at 8,
# a_mv at 16, a_saturated at 20, failures at 24; 32 bytes (the size is checked against the ELF in the suite setup).
${SENSE_STRUCT_SIZE}    32
${SENSE_TIME_AT}        8
${SENSE_A_MV_AT}        16
${SENSE_FAILURES_AT}    24
# The reading of A is compared with the voltage set on the model within ADC_TOLERANCE_CODES 12-bit codes at the input
# (the quantisation of the converter plus the rounding of the integer divider arithmetic); one code at the input is
# (R_top + R_bottom) / R_bottom x Vref / (2^12 - 1).
${ADC_TOLERANCE_CODES}  1
# oamr_uart_rx_t (firmware/transport/include/oamr/uart_rx.h) as board_transport.c holds it in uart_rx: the ring (storage
# pointer 0, mask 4, head 8, tail 12, overflow 16), then received 20, overrun 24, framing 28, noise 32, parity 36; 40 bytes.
# The ring storage is the symbol rx_storage. The firmware has no Renode hook: the test reads these through the ELF.
${RX_STRUCT_SIZE}       40
${RX_HEAD_AT}           8
${RX_TAIL_AT}           12
${RX_OVERFLOW_AT}       16
${RX_RECEIVED_AT}       20
${RX_ERRORS_AT}         24

# oamr_debounce_t (firmware/safety_io/include/oamr/debounce.h) as board_io.c holds the Y32 debouncer in the symbol debouncer:
# stable_us at 0, max_gap_us 4, state (one byte: UNKNOWN 0, LOW 1, HIGH 2) 8, last_sample_us (64 bit) 24, transitions 32,
# glitches 36, gaps 40; 48 bytes. edge_count (board_io.c) has one 32-bit counter per input of the board table, in order.
${DEBOUNCER_STRUCT_SIZE}    48
${DEB_STABLE_US_AT}         0
${DEB_STATE_AT}             8
${DEB_TRANSITIONS_AT}       32
${DEB_GLITCHES_AT}          36
${DEB_UNKNOWN}              0
${DEB_LOW}                  1
${DEB_HIGH}                 2

# board_drive_record_t (App/Inc/board_drive.h) as board_drive.c holds the boot record of the ZLAC drive path in the symbol
# board_drive_record: 32 words of 32 bits, 128 bytes; the offset of each field is 4 x its position in the struct.
${DRIVE_RECORD_SIZE}    160
&{DRIVE_AT}             magic=0    version=4    node_id=8    comm_loss_ms=12    heartbeat_period_ms=16    regen_3_dv=20    regen_4_dv=24
...                     rulings_approved=28    state=32    fault=36    fault_first=40    cfg_phase=44    readback=48    first_bad=52
...                     fail_reason=56    fail_abort_code=60    fail_read_value=64    heartbeat_class=68    nmt_state=72
...                     sdo_requests=76    downloads_sent=80    downloads_ok=84    verify_ok=88    nmt_start_sent=92    nmt_preop_sent=96
...                     frames_sent=100    tx_blocked=104    tx_store_2010h=108    tx_controlword=112    enable_refused=116    polls=120
...                     fault_events=124    fault_first_object=128    fault_first_abort=132    sdo_timeouts=136    sdo_retries=140
...                     readback_cycles=144    fault_count=148
# board_drive_readback_t (App/Inc/board_drive.h), 32 entries of six words: key, expected, value, size, result, abort code.
${READBACK_ENTRIES}     32
# board_can_stats_t (App/Inc/board_can.h) in the symbol can1_stats: started 0, rx_frames 4, rx_queued 8, rx_dropped 12, rx_rejected 16,
# tx_ok 20, tx_full 24, tx_error 28, bus_off 32, error_passive 36, tx_error_counter 40, rx_error_counter 44; 48 bytes.
${CAN_STATS_SIZE}       48
&{CAN_AT}               started=0    rx_frames=4    rx_queued=8    rx_dropped=12    rx_rejected=16    tx_ok=20    tx_full=24    tx_error=28
...                     bus_off=32    error_passive=36    tx_error_counter=40    rx_error_counter=44
# board_drive_state_t and board_drive_fault_t (board_drive.h).
${STATE_CONFIGURING}    1
${STATE_CONFIGURED}     2
${STATE_FAULT}          3
${FAULT_SDO_ABORT}      3
${FAULT_SDO_TIMEOUT}    4
${FAULT_READBACK_MISMATCH}    5
${FAULT_VERIFY}         6
${FAULT_NMT_CONFIRM}    7
${FAULT_HEARTBEAT_LOST}    10
${FAULT_DRIVE_RESTARTED}    13
${FAULT_HB_FALLBACK}    14
${FAULT_IDENTITY}       15
${FAULT_SIZE_MISMATCH}  16
# SDO request identifier to node 1 (0x600 + 1), upload request command byte.
${SDO_REQUEST_ID}       ${0x601}
${SDO_UPLOAD}           ${0x40}

*** Keywords ***
Prepare Board
    Setup
    File Should Exist    ${ELF}
    ${result}=    Run Process    python3    ${REPO}/tools/renode/gen_board_vars.py    --repo    ${REPO}
    ...    --hse-source    ${HSE_SOURCE}    --microros-uart    ${MICROROS_UART}    --microros-baud    ${MICROROS_BAUD}
    ...    --zlac-comm-loss    ${ZLAC_COMM_LOSS}    --zlac-regen-3    ${ZLAC_REGEN_3}    --zlac-regen-4    ${ZLAC_REGEN_4}
    ...    --bms-board    ${BMS_BOARD}    --bms-poll-ms    ${BMS_POLL_MS}    --bms-stale-periods    ${BMS_STALE_PERIODS}
    ...    --fw6-low-mv    ${FW6_LOW_MV}    --fw6-hysteresis-mv    ${FW6_HYSTERESIS_MV}    --elf    ${ELF}    --out    ${OUT}
    Log    ${result.stdout}
    Should Be Equal As Integers    ${result.rc}    0    ${result.stderr}
    ${json}=    Get File    ${OUT}/board.json
    ${board}=    Evaluate    json.loads($json)    modules=json
    Set Suite Variable    ${BOARD}    ${board}
    ${sha}=    Evaluate    hashlib.sha256(open($ELF, 'rb').read()).hexdigest()    modules=hashlib
    Log To Console    \nELF ${ELF}\nSHA-256 ${sha}\nHSE source ${board['hse_source']} (${board['hse_hz']} Hz)\nmicro-ROS UART ${board['microros_instance']}
    Set Suite Metadata    ELF SHA-256    ${sha}
    Set Suite Metadata    HSE source    ${board['hse_source']}
    Set Suite Metadata    micro-ROS UART    ${board['microros_instance']}
    Should Be Equal As Integers    ${board['symbols']['uart_rx']['size']}    ${RX_STRUCT_SIZE}
    ...    msg=oamr_uart_rx_t has changed size: the tests read its fields by offset
    Should Be Equal As Integers    ${board['symbols']['rx_storage']['size']}    ${board['transport_rx_ring_bytes']}
    Should Be Equal As Integers    ${board['symbols']['debouncer']['size']}    ${DEBOUNCER_STRUCT_SIZE}
    ...    msg=oamr_debounce_t has changed size: the tests read its fields by offset
    Should Be Equal As Integers    ${board['symbols']['edge_count']['size']}    ${{ 4 * len($board['inputs']) }}
    ...    msg=edge_count is not one 32-bit counter per input of the board table
    Should Be Equal As Integers    ${board['symbols']['board_drive_record']['size']}    ${DRIVE_RECORD_SIZE}
    ...    msg=board_drive_record_t has changed size: the tests read its fields by offset
    Should Be Equal As Integers    ${board['symbols']['can1_stats']['size']}    ${CAN_STATS_SIZE}
    ...    msg=board_can_stats_t has changed size: the tests read its fields by offset
    Should Be Equal As Integers    ${board['symbols']['latest']['size']}    ${SENSE_STRUCT_SIZE}
    ...    msg=board_sense_t has changed size: the tests read its fields by offset

UART Kernel Clock Of The Model
    [Documentation]    The kernel clock of the UARTs (APB1 and APB2, HCLK / 2) as the HAL computed it in this run, so as the
    ...    baud-rate register was written. Renode's RCC model ignores FRACN (see Clock Tolerance Percent), so for the image with
    ...    a fractional PLL the HAL saw SYSCLK = HSE / DIVM * DIVN / DIVP (187.5 MHz for the 25 MHz crystal), and the divisions
    ...    by the AHB and APB prescalers (2 and 2) follow; for every other image it is the firmware's own number (board.json).
    ${pll}=    Set Variable    ${BOARD['pll1']}
    IF    ${pll['fracn']} == 0    RETURN    ${BOARD['uart_kernel_hz']}
    ${sysclk}=    Evaluate    ${BOARD['hse_hz']} // ${pll['divm']} * ${pll['divn']} // ${pll['divp']}
    RETURN    ${{ ${sysclk} // 4 }}

Clock Tolerance Percent
    [Documentation]    0 for an image whose PLL has no fractional part. Otherwise the smallest tolerance (percent) that
    ...    covers what the model leaves out: the model's SystemCoreClock is HSE / DIVM * DIVN / DIVP (fraction ignored), the
    ...    real PLL gives sysclk_actual_hz (both from the firmware's own config header through board.json). A relative margin of
    ...    1e-9 only absorbs the floating-point division.
    ${pll}=    Set Variable    ${BOARD['pll1']}
    IF    ${pll['fracn']} == 0    RETURN    ${0}
    ${model_hz}=    Evaluate    ${BOARD['hse_hz']} / ${pll['divm']} * ${pll['divn']} / ${pll['divp']}
    ${tolerance}=    Evaluate    abs(${BOARD['sysclk_actual_hz']} - ${model_hz}) * 100.0 / ${BOARD['sysclk_actual_hz']} * (1 + 1e-9)
    Log    the model ignores FRACN: SystemCoreClock ${model_hz} Hz against ${BOARD['sysclk_actual_hz']} Hz, tolerance ${tolerance} %
    Should Be True    0 < ${tolerance} < 5    the model error is not a small fraction of the clock: the platform and the header disagree
    RETURN    ${tolerance}

Create Board
    Reset Emulation
    Execute Command    $repo=@${REPO}
    Execute Command    $elf=@${ELF}
    Execute Command    $board=@${OUT}/oamr_h723_board.repl
    Execute Script     ${REPO}/tests/renode/stm32h723.resc

Symbol Address
    [Arguments]    ${name}
    ${out}=    Execute Command    sysbus GetSymbolAddress "${name}"
    ${address}=    Evaluate    int($out.strip(), 16)
    RETURN    ${address}

Read Word
    [Arguments]    ${address}
    ${out}=    Execute Command    sysbus ReadDoubleWord ${address}
    ${value}=    Evaluate    int($out.strip(), 16)
    RETURN    ${value}

Read Byte
    [Arguments]    ${address}
    ${out}=    Execute Command    sysbus ReadByte ${address}
    ${value}=    Evaluate    int($out.strip(), 16)
    RETURN    ${value}

Drive Record
    [Documentation]    A field of the boot record of the ZLAC drive path (symbol board_drive_record).
    [Arguments]    ${field}
    ${base}=    Symbol Address    board_drive_record
    ${value}=    Read Word    ${{ ${base} + ${DRIVE_AT}[${field}] }}
    RETURN    ${value}

Drive Record Should Be
    [Arguments]    ${field}    ${expected}
    ${value}=    Drive Record    ${field}
    Should Be Equal As Integers    ${value}    ${expected}    board_drive_record.${field}

Can1 Stat
    [Documentation]    A counter of the FDCAN1 port (symbol can1_stats).
    [Arguments]    ${field}
    ${base}=    Symbol Address    can1_stats
    ${value}=    Read Word    ${{ ${base} + ${CAN_AT}[${field}] }}
    RETURN    ${value}

Can2 Stat
    [Documentation]    A counter of the FDCAN2 port (symbol can2_stats, the same layout as can1_stats).
    [Arguments]    ${field}
    ${base}=    Symbol Address    can2_stats
    ${value}=    Read Word    ${{ ${base} + ${CAN_AT}[${field}] }}
    RETURN    ${value}

Daly Value Should Be
    [Arguments]    ${name}    ${expected}
    ${value}=    Daly Value    ${name}
    Should Be Equal As Integers    ${value}    ${expected}    daly ${name}

Daly Value
    [Documentation]    A counter of the Daly BMS model (Renode monitor getter, printed in hex).
    [Arguments]    ${name}
    ${value}=    Monitor Number    daly ${name}
    RETURN    ${value}

Frames On A Bus
    [Documentation]    The frames a monitor saw, as (identifier, data bytes) pairs, from its history (the history holds the first 4096 characters).
    [Arguments]    ${monitor}
    ${history}=    Execute Command    ${monitor} History
    ${frames}=    Evaluate    [(int(i), [int(b, 16) for b in d.split(',')]) for d, i in re.findall(r'Data=\\[([^\\]]*)\\].*?Id=(\\d+)', $history)]    modules=re
    RETURN    ${frames}

Debouncer Field
    [Documentation]    A 32-bit field of the Y32 debouncer (symbol debouncer) at a byte offset.
    [Arguments]    ${offset}
    ${base}=    Symbol Address    debouncer
    ${value}=    Read Word    ${{ ${base} + ${offset} }}
    RETURN    ${value}

Y32 State
    [Documentation]    The debounced state of Y32 as the firmware holds it: 0 unknown, 1 low, 2 high.
    ${base}=    Symbol Address    debouncer
    ${value}=    Read Byte    ${{ ${base} + ${DEB_STATE_AT} }}
    RETURN    ${value}

Input Edge Count
    [Documentation]    EXTI edges counted by the firmware for an input of the board table (edge_count, one counter per input).
    [Arguments]    ${name}
    ${index}=    Evaluate    [i for i, x in enumerate($BOARD['inputs']) if x['name'] == $name][0]
    ${base}=    Symbol Address    edge_count
    ${value}=    Read Word    ${{ ${base} + 4 * ${index} }}
    RETURN    ${value}

Drive Y32 Contacts
    [Documentation]    Drives PC8 to the level of "closed" or "open" contacts (board.json y32_closed_level, from the header).
    [Arguments]    ${contacts}
    ${high}=    Evaluate    bool(${BOARD['y32_closed_level']}) == ($contacts == 'closed')
    Set Input Pin    Y32_IN    ${high}

Y32 Debounced State For
    [Documentation]    The debounced state (1 low, 2 high) that "closed" or "open" contacts give with this polarity.
    [Arguments]    ${contacts}
    ${high}=    Evaluate    bool(${BOARD['y32_closed_level']}) == ($contacts == 'closed')
    ${state}=    Set Variable If    ${high}    ${DEB_HIGH}    ${DEB_LOW}
    RETURN    ${state}

Monitor Number
    [Arguments]    ${command}
    ${out}=    Execute Command    ${command}
    ${value}=    Evaluate    int($out.strip(), 16)
    RETURN    ${value}

Virtual Time
    ${out}=    Execute Command    machine GetTimeSourceInfo
    ${seconds}=    Evaluate    (lambda m: int(m.group(1)) * 3600 + int(m.group(2)) * 60 + int(m.group(3)) + float('0.' + m.group(4)))(re.search(r'Elapsed Virtual Time: (\\d+):(\\d+):(\\d+)\.(\\d+)', $out))    modules=re
    RETURN    ${seconds}

Run For
    [Arguments]    ${seconds}
    Execute Command    emulation RunFor "${seconds}"

Run To Main Loop
    [Documentation]    Runs in 1 ms steps of virtual time until the first pass of the main loop has stamped a
    ...    time into the A reading (board_sense_t.time_us of the symbol latest, found in the ELF; the clock never
    ...    returns 0): that is board_loop_pass running with its TIM13 clock and the ADC read to the end, and no hook
    ...    in the firmware. Fails if that takes longer than BOOT_LIMIT. Returns the virtual time in seconds.
    FOR    ${step}    IN RANGE    1    ${{ int(${BOOT_LIMIT} * 1000) + 1 }}
        Run For    0.001
        ${sampled}=    Last Sample Microseconds
        IF    ${sampled} > 0    BREAK
    END
    Should Be True    ${sampled} > 0    the main loop did not start within ${BOOT_LIMIT} s of virtual time
    ${now}=    Virtual Time
    RETURN    ${now}

Last Sample Microseconds
    ${base}=    Symbol Address    latest
    ${low}=    Read Word    ${{ ${base} + ${SENSE_TIME_AT} }}
    ${high}=    Read Word    ${{ ${base} + ${SENSE_TIME_AT} + 4 }}
    RETURN    ${{ ${high} * 4294967296 + ${low} }}

Uart Rx Field
    [Arguments]    ${offset}
    ${base}=    Symbol Address    uart_rx
    ${value}=    Read Word    ${{ ${base} + ${offset} }}
    RETURN    ${value}

Rx Ring Content
    [Arguments]    ${count}
    ${base}=    Symbol Address    rx_storage
    ${out}=    Execute Command    sysbus ReadBytes ${base} ${count}
    ${bytes}=    Evaluate    [int(x, 16) for x in re.findall(r'0x([0-9A-Fa-f]{2})', $out)]    modules=re
    RETURN    ${bytes}

Test Pattern
    [Arguments]    ${count}
    ${bytes}=    Evaluate    [(i * 7 + 3) & 255 for i in range(${count})]
    RETURN    ${bytes}

Uart Model Name
    [Documentation]    The model of the UART the build selected (board.json microros_instance, from the firmware's own
    ...    config header): usart3 on the bench, uart9 on the robot. The other one is Other Uart Model Name.
    ${name}=    Evaluate    $BOARD['microros_instance'].lower()
    RETURN    ${name}

Other Uart Model Name
    ${name}=    Evaluate    'uart9' if $BOARD['microros_instance'] == 'USART3' else 'usart3'
    RETURN    ${name}

Feed Uart
    [Documentation]    Writes the test pattern into the receive side of a UART model through the model's own input (the
    ...    monitor command WriteChar, queued by the model and delivered at the baud rate the firmware set). The firmware
    ...    has no hook for it.
    [Arguments]    ${model}    ${count}
    ${lines}=    Evaluate    chr(10).join('sysbus.${model} WriteChar %d' % ((i * 7 + 3) & 255) for i in range(${count})) + chr(10)
    Create File    ${OUT}/feed_${model}.resc    ${lines}
    Execute Script    ${OUT}/feed_${model}.resc

Feed Selected Uart
    [Arguments]    ${count}
    ${model}=    Uart Model Name
    Feed Uart    ${model}    ${count}

Sense Field
    [Arguments]    ${offset}
    ${base}=    Symbol Address    latest
    ${value}=    Read Word    ${{ ${base} + ${offset} }}
    RETURN    ${value}

Set Battery Voltage
    [Documentation]    Sets the voltage at the battery input (millivolts) through the divider onto the model ADC channel
    ...    of A (STM32H7_ADC, RESD voltage source of the channel, microvolts at the pin).
    [Arguments]    ${input_mv}
    ${sense}=    Set Variable    ${BOARD['sense']}
    ${pin_uv}=    Evaluate    round(${input_mv} * 1000 * ${sense['r_bottom']} / (${sense['r_top']} + ${sense['r_bottom']}))
    Execute Command    sysbus.adc1 SetVoltage ${pin_uv} ${BOARD['adc'][0]['channel']}
    RETURN    ${pin_uv}

ADC Code Size At The Input Mv
    ${sense}=    Set Variable    ${BOARD['sense']}
    ${mv}=    Evaluate    (${sense['r_top']} + ${sense['r_bottom']}) / ${sense['r_bottom']} * ${sense['vref_mv']} / (2 ** ${sense['bits']} - 1)
    RETURN    ${mv}

Board Input
    [Arguments]    ${name}
    FOR    ${input}    IN    @{BOARD['inputs']}
        IF    '${input['name']}' == '${name}'    RETURN    ${input}
    END
    Fail    no input ${name} in the board table

Set Input Pin
    [Arguments]    ${name}    ${level}
    ${input}=    Board Input    ${name}
    Execute Command    sysbus.gpioPort${input['port']} OnGPIO ${input['pin']} ${level}

Reserved Outputs Never Went High
    FOR    ${name}    IN    RESERVED_OUT_PG0    RESERVED_OUT_PG1
        ${index}=    Evaluate    [i for i, o in enumerate($BOARD['outputs']) if o['name'] == $name][0]
        ${rising}=    Monitor Number    pins RisingEdges ${index}
        ${level}=    Monitor Number    pins Level ${index}
        Should Be Equal As Integers    ${rising}    0    ${name} went high
        Should Be Equal As Integers    ${level}    0    ${name} is high
    END

Output Pin Name
    [Arguments]    ${name}
    ${pin}=    Evaluate    [o['port'] + str(o['pin']) for o in $BOARD['outputs'] if o['name'] == $name][0]
    RETURN    P${pin}

A Wrong Value Is Refused
    [Arguments]    ${index}    ${sub}    ${bad}
    Create Board
    Execute Command    zlac SetObject ${index} ${sub} ${bad}
    Run To Main Loop
    Run For    3.0
    Drive Record Should Be    state    ${STATE_FAULT}
    Drive Record Should Be    fault    ${FAULT_READBACK_MISMATCH}
    Drive Record Should Be    fault_first    ${FAULT_READBACK_MISMATCH}
    Drive Record Should Be    first_bad    ${{ (${index} << 8) | ${sub} }}
    Drive Record Should Be    fail_read_value    ${bad}
    Drive Record Should Be    nmt_start_sent    0
    ${kept}=    Zlac Object    ${index}    ${sub}
    Should Be Equal As Integers    ${kept}    ${bad}    the board wrote to an object that it only reads back
    ${table}=    Readback Table
    ${entry}=    Evaluate    $table[(${index} << 8) | ${sub}]
    Should Be Equal As Integers    ${entry}[1]    ${bad}    the table does not show the value the drive answered
    Should Be Equal As Integers    ${entry}[3]    2    the table does not show a mismatch
    ${log}=    Execute Command    zlac SdoLog
    Should Not Contain    ${log}    W${{ '%X.%d' % (${index}, ${sub}) }}=
    ${starts}=    Zlac Value    NmtStarts
    Should Be Equal As Integers    ${starts}    0
    ${cw}=    Zlac Value    ControlwordWrites
    Should Be Equal As Integers    ${cw}    0
    ${store}=    Zlac Value    Writes2010
    Should Be Equal As Integers    ${store}    0

A Slow Or Absent Heartbeat Is Refused
    [Arguments]    ${power_up_ms}
    Create Board
    Execute Command    zlac SetPowerUpObject 0x1017 0 ${power_up_ms}
    Execute Command    zlac PowerCycle
    Run To Main Loop
    Run For    3.0
    Drive Record Should Be    state    ${STATE_FAULT}
    Drive Record Should Be    fault    ${FAULT_NMT_CONFIRM}
    Drive Record Should Be    nmt_start_sent    0
    Drive Record Should Be    downloads_sent    0
    ${starts}=    Zlac Value    NmtStarts
    Should Be Equal As Integers    ${starts}    0
    ${store}=    Zlac Value    Writes2010
    Should Be Equal As Integers    ${store}    0
    ${cw}=    Zlac Value    ControlwordWrites
    Should Be Equal As Integers    ${cw}    0

Zlac Value
    [Documentation]    A counter or state of the ZLAC model (Renode monitor getter, printed in hex).
    [Arguments]    ${name}
    ${value}=    Monitor Number    zlac ${name}
    RETURN    ${value}

Zlac Object
    [Arguments]    ${index}    ${sub}
    ${value}=    Monitor Number    zlac GetObject ${index} ${sub}
    RETURN    ${value}

Zlac Writes
    [Documentation]    The SDO writes the model received, in order, as "1601.0=0" strings (the model's own log).
    ${log}=    Execute Command    zlac SdoLog
    ${writes}=    Evaluate    re.findall(r'W([0-9A-F]+\\.[0-9]+=[0-9A-F]+);', $log)    modules=re
    RETURN    ${writes}

Run Until Drive State
    [Documentation]    Runs in 20 ms steps of virtual time until the drive record has the state (board_drive_state_t), at most the limit in
    ...    seconds; returns the virtual seconds used.
    [Arguments]    ${state}    ${limit}=5.0
    ${steps}=    Evaluate    int(${limit} / 0.02)
    FOR    ${step}    IN RANGE    0    ${steps}
        ${now}=    Drive Record    state
        IF    ${now} == ${state}    BREAK
        Run For    0.02
    END
    ${now}=    Drive Record    state
    IF    ${now} != ${state}
        ${fault}=    Drive Record    fault
        ${where}=    Drive Record    first_bad
        ${phase}=    Drive Record    cfg_phase
        ${abort}=    Drive Record    fail_abort_code
        Fail    the drive path did not reach state ${state} within ${limit} s: state ${now}, fault ${fault}, object ${{ '%06X' % ${where} }}, configuration phase ${phase}, abort code ${{ '%08X' % ${abort} }}
    END
    RETURN    ${step}

The Expected Boot Writes
    [Documentation]    What the boot writes to a drive with the factory values, in order (objects as "index.sub=value" in hex): the PDO map
    ...    of the pinned table (RPDO 60FFh:01/:02, TPDO0 6064h, TPDO1 606Ch, TPDO2 6041h, event timers 20 ms), then 2000h and the two regen
    ...    thresholds from the build's own header. 1017h is not written when the drive already has 100 ms.
    ${writes}=    Evaluate    ['1601.0=0', '1601.1=60FF0120', '1601.2=60FF0220', '1601.0=2', '1A00.0=0', '1A00.1=60640120', '1A00.2=60640220', '1A00.0=2', '1800.5=14', '1A01.0=0', '1A01.1=606C0120', '1A01.2=606C0220', '1A01.0=2', '1801.5=14', '1A02.0=0', '1A02.1=60410010', '1A02.0=1', '1802.5=14', '2000.0=%X' % ${BOARD['zlac_comm_loss_ms']}, '2027.3=%X' % ${BOARD['zlac_regen_3_dv']}, '2027.4=%X' % ${BOARD['zlac_regen_4_dv']}]
    RETURN    ${writes}

Boot To Configured
    Run To Main Loop
    Run Until Drive State    ${STATE_CONFIGURED}

Zlac Signed Speed
    [Arguments]    ${name}
    ${raw}=    Monitor Number    zlac ${name}
    ${value}=    Evaluate    ${raw} - (1 << 32) if ${raw} >= (1 << 31) else ${raw}
    RETURN    ${value}

Zlac Cia402 State Should Be
    [Arguments]    ${expected}
    ${state}=    Zlac Value    Cia402State
    Should Be Equal As Integers    ${state}    ${expected}

Readback Table
    [Documentation]    What the drive answered for every object of the read-back table (the symbol board_drive_readback): a dictionary key (index << 8 | sub-index) -> [expected, value, size, result, abort code].
    ${count_address}=    Symbol Address    board_drive_readback_count
    ${count}=    Read Word    ${count_address}
    ${base}=    Symbol Address    board_drive_readback
    ${out}=    Execute Command    sysbus ReadBytes ${base} ${{ 24 * ${count} }}
    ${raw}=    Evaluate    bytes(int(x, 16) for x in re.findall(r'0x([0-9A-Fa-f]{2})', $out))    modules=re
    ${words}=    Evaluate    list(struct.unpack('<%dI' % ($count * 6), $raw))    modules=struct
    ${table}=    Evaluate    dict((w[0], list(w[1:])) for w in zip(*[iter($words)] * 6))
    RETURN    ${table}

A Wrong Size Is Refused
    [Arguments]    ${index}    ${sub}    ${size}
    Create Board
    Execute Command    zlac SetObjectSize ${index} ${sub} ${size}
    Run To Main Loop
    Run For    3.0
    ${key}=    Evaluate    (${index} << 8) | ${sub}
    Drive Record Should Be    state    ${STATE_FAULT}
    Drive Record Should Be    fault    ${FAULT_SIZE_MISMATCH}
    Drive Record Should Be    first_bad    ${key}
    Drive Record Should Be    nmt_start_sent    0
    ${table}=    Readback Table
    Should Be Equal As Integers    ${table}[${key}][2]    ${size}    the table does not show the size the drive stated
    Should Be Equal As Integers    ${table}[${key}][3]    3    the table does not show a size mismatch
    ${log}=    Execute Command    zlac SdoLog
    Should Not Contain    ${log}    W${{ '%X.%d' % (${index}, ${sub}) }}=    a size that is not the object's is no reason to write it
    ${store}=    Zlac Value    Writes2010
    Should Be Equal As Integers    ${store}    0

*** Test Cases ***
Release Image Reaches The Main Loop At The Right Clock
    [Documentation]    Reset vector, init, and the first pass of board_loop_pass (found by its symbol in the ELF),
    ...    with SYSCLK 192 MHz and one HAL tick per virtual millisecond.
    ${t_loop}=    Run To Main Loop
    Should Be True    ${t_loop} < ${BOOT_LIMIT}
    ${clock_address}=    Symbol Address    SystemCoreClock
    ${core_clock}=    Read Word    ${clock_address}
    # SystemCoreClock is what the HAL computes from the PLL registers: exactly the header's SYSCLK in integer mode;
    # for an image with a fractional PLL, within the computed tolerance (see Clock Tolerance Percent).
    ${tolerance}=    Clock Tolerance Percent
    Should Be True    abs(${core_clock} - ${BOARD['sysclk_actual_hz']}) <= ${BOARD['sysclk_actual_hz']} * ${tolerance} / 100    SystemCoreClock ${core_clock}
    ${tick_address}=    Symbol Address    uwTick
    ${t0}=    Virtual Time
    ${tick0}=    Read Word    ${tick_address}
    Run For    0.5
    ${t1}=    Virtual Time
    ${tick1}=    Read Word    ${tick_address}
    ${elapsed_ms}=    Evaluate    round((${t1} - ${t0}) * 1000)
    ${ticks}=    Evaluate    ${tick1} - ${tick0}
    Log    virtual ${elapsed_ms} ms, HAL ticks ${ticks}
    Should Be True    abs(${ticks} - ${elapsed_ms}) <= 2    HAL tick is not 1 ms of virtual time: the clock tree and the HSE of the platform disagree
    # The loop keeps running: its own TIM13 microsecond clock (the time of the last A reading, one every 20 ms) follows virtual time.
    ${last_us}=    Last Sample Microseconds
    ${now_us}=    Evaluate    round(${t1} * 1000000)
    Log    last sample ${last_us} us, virtual time ${now_us} us
    Should Be True    0 <= ${now_us} - ${last_us} <= 50000    the main loop is not sampling in step with virtual time

Outputs Stay Inactive From Reset Into The Main Loop
    [Documentation]    The reserved outputs PG0 and PG1 never go high from the first instruction, through init and
    ...    half a second of main loop; every other output ends at its inactive level.
    Run To Main Loop
    Run For    0.5
    FOR    ${index}    ${output}    IN ENUMERATE    @{BOARD['outputs']}
        ${level}=    Monitor Number    pins Level ${index}
        ${rising}=    Monitor Number    pins RisingEdges ${index}
        ${falling}=    Monitor Number    pins FallingEdges ${index}
        Log    ${output['name']}: level ${level}, rising ${rising}, falling ${falling}
        Should Be Equal As Integers    ${level}    ${output['inactive']}    ${output['name']} is not at its inactive level
        IF    ${output['inactive']} == 0
            Should Be Equal As Integers    ${rising}    0    ${output['name']} went high
        ELSE
            Should Be Equal As Integers    ${falling}    0    ${output['name']} went low again
        END
    END
    ${pg0}=    Output Pin Name    RESERVED_OUT_PG0
    ${pg1}=    Output Pin Name    RESERVED_OUT_PG1
    Should Be Equal    ${pg0}    PG0
    Should Be Equal    ${pg1}    PG1
    ${idr}=    Read Word    ${GPIOG_IDR}
    ${odr}=    Read Word    ${GPIOG_ODR}
    Should Be Equal As Integers    ${idr & 0x3}    0    PG0 or PG1 reads high in IDR
    Should Be Equal As Integers    ${odr & 0x3}    0    PG0 or PG1 is high in ODR

IWDG1 Runs With The 100 Millisecond Setting
    [Documentation]    After init the watchdog holds the run setting (PR and RLR of the board config), it does
    ...    not fire while the loop refreshes it, and when the CPU stops it resets the machine about
    ...    100 ms after the last refresh.
    Run To Main Loop
    Run For    0.1
    ${pr}=    Read Word    ${IWDG_PR}
    ${rlr}=    Read Word    ${IWDG_RLR}
    Should Be Equal As Integers    ${pr}    ${BOARD['iwdg_pr_code']}
    Should Be Equal As Integers    ${rlr}    ${BOARD['iwdg_run_reload']}
    # While the loop refreshes it the watchdog never fires: the HAL tick, which a reset would restart from 0, counts on.
    ${tick_address}=    Symbol Address    uwTick
    ${tick_before}=    Read Word    ${tick_address}
    Run For    0.5
    ${tick_after}=    Read Word    ${tick_address}
    Should Be True    498 <= ${tick_after} - ${tick_before} <= 502    uwTick went from ${tick_before} to ${tick_after} in 0.5 s: reset?
    # One-shot hook on the watchdog key register: the moment the loop writes the reload key, halt the CPU and
    # leave the virtual time (microseconds) and a flag in two scratch words of the test instrument. From then on
    # only the watchdog counts: it must not fire before 98 ms and must have fired by 101 ms (nominal 100 ms).
    Execute Command    sysbus AddWatchpointHook ${IWDG_KR} 4 2 "if value == 0xAAAA: cpu.IsHalted = True; self.RemoveAllWatchpointHooks(${IWDG_KR}); from Antmicro.Renode.Core import EmulationManager; self.WriteDoubleWord(${PROBE_SCRATCH_TIME}, int(list(EmulationManager.Instance.CurrentEmulation.Machines)[0].LocalTimeSource.ElapsedVirtualTime.TotalMicroseconds)); self.WriteDoubleWord(${PROBE_SCRATCH_HIT}, 1)"
    FOR    ${step}    IN RANGE    100
        Run For    0.001
        ${hit}=    Read Word    ${PROBE_SCRATCH_HIT}
        IF    ${hit} == 1    BREAK
    END
    Should Be Equal As Integers    ${hit}    1    the loop never refreshed the watchdog
    ${halted_at_us}=    Read Word    ${PROBE_SCRATCH_TIME}
    ${now}=    Virtual Time
    ${early}=    Evaluate    ${halted_at_us} / 1e6 + (${BOARD['iwdg_run_timeout_ms']} - 2) / 1e3 - ${now}
    Run For    ${early}
    ${still_halted}=    Execute Command    cpu IsHalted
    Should Be Equal    ${still_halted.strip()}    True    the watchdog fired earlier than 2 ms before its timeout
    Run For    0.003
    ${after_reset}=    Execute Command    cpu IsHalted
    Should Be Equal    ${after_reset.strip()}    False    the watchdog did not reset the machine within 1 ms after its timeout
    # The image boots again from the reset vector (VTOR is back at the flash address after a reset) and the
    # reserved outputs were never high, through the reset as well.
    Run For    0.05
    ${ticks}=    Read Word    ${tick_address}
    Should Be True    30 <= ${ticks} <= 55    uwTick is ${ticks} 50 ms after the watchdog reset: the image did not boot again
    Reserved Outputs Never Went High

Only FDCAN1 And The BMS Query Are Active At Boot
    [Documentation]    A hub on each of the three FDCAN buses, a monitor on each hub. FDCAN3 is initialised and never started: nothing is
    ...    transmitted on it from reset through init and one second of main loop. FDCAN2 is the Daly BMS bus: the only frame the firmware sends
    ...    on it is the query 0x0400FF80 (the model of the BMS counts every frame it receives, and every one is that query), and every frame
    ...    the firmware sent is on the bus (the monitor count equals the firmware's own transmit counter). FDCAN1 is the ZLAC8015D bus: the
    ...    only frames on it are SDO upload requests (command 0x40) to node 1 (identifier 0x601), the boot read of the pinned objects, and
    ...    every frame the firmware sent is on the bus. A frame sent by another node is counted (control), so silence is not a monitor that
    ...    sees nothing. The ZLAC and BMS models are silenced here: this test is about what the firmware sends.
    Execute Command    zlac Silence true
    Execute Command    daly Silence true
    Run To Main Loop
    Run For    1.0
    ${other}=    Monitor Number    can3mon FrameCount
    Should Be Equal As Integers    ${other}    0    can3mon saw a frame at boot
    ${sent2}=    Can2 Stat    tx_ok
    ${seen2}=    Monitor Number    can2mon FrameCount
    ${queries}=    Daly Value    QueriesReceived
    Should Be True    ${sent2} >= 1    FDCAN2 sent nothing: the BMS poll did not start
    Should Be Equal As Integers    ${seen2}    ${sent2}    the monitor and the firmware disagree on the frames of FDCAN2
    Should Be Equal As Integers    ${queries}    ${sent2}    a frame of FDCAN2 was not the query
    Daly Value Should Be    OtherFramesReceived    0
    Daly Value Should Be    MalformedQueries    0
    ${sent}=    Can1 Stat    tx_ok
    ${full}=    Can1 Stat    tx_full
    ${failed}=    Can1 Stat    tx_error
    ${seen}=    Monitor Number    can1mon FrameCount
    Should Be True    ${sent} >= 1    FDCAN1 sent nothing: the boot read of the drive did not start
    Should Be Equal As Integers    ${seen}    ${sent}    the monitor and the firmware disagree on the frames of FDCAN1
    Should Be Equal As Integers    ${full}    0
    Should Be Equal As Integers    ${failed}    0
    ${frames}=    Frames On A Bus    can1mon
    Should Be True    len(${frames}) >= 1
    FOR    ${frame}    IN    @{frames}
        Should Be Equal As Integers    ${frame}[0]    ${SDO_REQUEST_ID}    a frame that is not for the drive's SDO channel
        Should Be Equal As Integers    ${frame}[1][0]    ${SDO_UPLOAD}    a frame that is not an upload request
    END
    Create CAN Tester    can2hub
    Send ISOTP Message    0x123    0x456    010203
    ${control}=    Monitor Number    can2mon FrameCount
    Should Be True    ${control} > ${seen2}    the monitor did not see a frame that another node sent
    ${other}=    Monitor Number    can3mon FrameCount
    Should Be Equal As Integers    ${other}    0

The Drive Boot Record Holds The Settings In Use
    [Documentation]    The record of the ZLAC drive path (board_drive_record, readable by symbol) shows the settings the image was built
    ...    with: the node, 2000h (ms), the drive heartbeat period (ms), the regen thresholds 2027h:03 and :04 (0.1 V), and that the
    ...    rulings are open. The expected numbers are the ones of the build's own header (board.json), so a CMake setting that does
    ...    not reach the image fails here.
    Run To Main Loop
    Drive Record Should Be    magic    ${0x5A4C4143}
    Drive Record Should Be    version    2
    Drive Record Should Be    node_id    ${BOARD['zlac_node_id']}
    Drive Record Should Be    comm_loss_ms    ${BOARD['zlac_comm_loss_ms']}
    Drive Record Should Be    heartbeat_period_ms    ${BOARD['zlac_heartbeat_period_ms']}
    Drive Record Should Be    regen_3_dv    ${BOARD['zlac_regen_3_dv']}
    Drive Record Should Be    regen_4_dv    ${BOARD['zlac_regen_4_dv']}
    Drive Record Should Be    rulings_approved    ${BOARD['zlac_rulings_approved']}
    Should Be True    200 <= ${BOARD['zlac_comm_loss_ms']} <= 300
    IF    '${ZLAC_COMM_LOSS}' != ''
        Drive Record Should Be    comm_loss_ms    ${ZLAC_COMM_LOSS}
    END
    IF    '${ZLAC_REGEN_3}' != ''
        Drive Record Should Be    regen_3_dv    ${ZLAC_REGEN_3}
    END
    IF    '${ZLAC_REGEN_4}' != ''
        Drive Record Should Be    regen_4_dv    ${ZLAC_REGEN_4}
    END

A Drive That Does Not Answer Is Named And Never Enabled
    [Documentation]    No drive on CAN1: the boot read of the pinned objects times out, the record names the fault (SDO timeout, the first
    ...    object that was not answered) and the drive stays disabled: nothing was written to it (no download, no NMT command), no
    ...    controlword and no store (2010h) was ever attempted, and the enable is refused for four reasons (rulings open, not
    ...    configured, a fault, and part B's enable not built). The ZLAC model is silenced (a drive that is off).
    Execute Command    zlac Silence true
    Run To Main Loop
    Run Until Drive State    ${STATE_FAULT}    10.0
    Drive Record Should Be    fault    ${FAULT_SDO_TIMEOUT}
    Drive Record Should Be    fault_first    ${FAULT_SDO_TIMEOUT}
    ${bad}=    Drive Record    first_bad
    Should Be True    ${bad} != 0    the fault names no object
    Drive Record Should Be    enable_refused    ${0x0F}
    FOR    ${field}    IN    downloads_sent    downloads_ok    verify_ok    nmt_start_sent    nmt_preop_sent    tx_blocked    tx_store_2010h    tx_controlword
        Drive Record Should Be    ${field}    0
    END
    ${requests}=    Drive Record    sdo_requests
    Should Be True    ${requests} >= 1
    ${received}=    Can1 Stat    rx_frames
    Should Be Equal As Integers    ${received}    0

Boot Reaches Configured And Disabled With The Expected SDO Sequence
    [Documentation]    A factory ZLAC model on FDCAN1: the firmware reads the pinned objects, writes exactly the expected list to the drive's RAM
    ...    (2000h and the regen thresholds from the build settings, the PDO map), reads each back, starts the drive's NMT and stops
    ...    there: "configured, disabled". No controlword, no velocity target, no store object 2010h, no RPDO ever reaches the drive; the
    ...    drive stays in CiA 402 "switch on disabled"; FDCAN3 stays silent and FDCAN2 carries only the BMS query and its replies.
    Boot To Configured
    Drive Record Should Be    fault    0
    Drive Record Should Be    fault_first    0
    Drive Record Should Be    readback    2
    Drive Record Should Be    heartbeat_class    2
    Drive Record Should Be    nmt_start_sent    1
    Drive Record Should Be    nmt_preop_sent    1
    Drive Record Should Be    tx_blocked    0
    Drive Record Should Be    tx_store_2010h    0
    Drive Record Should Be    tx_controlword    0
    # Configured and no fault: the enable is still refused, because the rulings are open (bit 0) and the enable is part B (bit 3).
    Drive Record Should Be    enable_refused    9
    ${expected}=    The Expected Boot Writes
    ${writes}=    Zlac Writes
    Should Be Equal    ${writes}    ${expected}
    Drive Record Should Be    downloads_ok    ${{ len(${expected}) }}
    Drive Record Should Be    verify_ok    ${{ len(${expected}) }}
    # The drive holds what was written, to its RAM only.
    ${comm}=    Zlac Object    0x2000    0
    Should Be Equal As Integers    ${comm}    ${BOARD['zlac_comm_loss_ms']}
    ${r3}=    Zlac Object    0x2027    3
    ${r4}=    Zlac Object    0x2027    4
    Should Be Equal As Integers    ${r3}    ${BOARD['zlac_regen_3_dv']}
    Should Be Equal As Integers    ${r4}    ${BOARD['zlac_regen_4_dv']}
    Run For    1.0
    FOR    ${counter}    IN    Writes2010    ControlwordWrites    Rpdo1Frames    SdoAborts
        ${value}=    Zlac Value    ${counter}
        Should Be Equal As Integers    ${value}    0    ${counter}
    END
    ${state}=    Zlac Value    Cia402State
    Should Be Equal As Integers    ${state}    1    the drive left CiA 402 switch on disabled
    ${status}=    Zlac Value    Statusword
    Should Be Equal As Integers    ${status}    80
    ${nmt}=    Zlac Value    NmtState
    Should Be Equal As Integers    ${nmt}    5
    ${tpdo}=    Zlac Value    TpdoFrames
    Should Be True    ${tpdo} > 10    the drive's feedback PDOs did not run
    Drive Record Should Be    state    ${STATE_CONFIGURED}
    ${frames}=    Monitor Number    can3mon FrameCount
    Should Be Equal As Integers    ${frames}    0    can3mon saw a frame
    Daly Value Should Be    OtherFramesReceived    0
    Daly Value Should Be    MalformedQueries    0
    ${queries}=    Daly Value    QueriesReceived
    ${replies}=    Daly Value    FramesSent
    ${seen2}=    Monitor Number    can2mon FrameCount
    Should Be Equal As Integers    ${seen2}    ${{ ${queries} + ${replies} }}    FDCAN2 carries frames that are neither the query nor a reply of the BMS

A Normal Boot Never Writes 2010h
    [Documentation]    2010h is the drive's store object (non-volatile memory). Nothing in a normal boot writes it, whatever the drive holds: from a
    ...    factory drive through configured and a minute of virtual time, the model counts no write to 2010h, its log has none, and the
    ...    firmware's own guard counter is 0. Same for a drive that holds wrong values (the fault path does not store either).
    Boot To Configured
    Run For    5.0
    ${count}=    Zlac Value    Writes2010
    Should Be Equal As Integers    ${count}    0
    ${log}=    Execute Command    zlac SdoLog
    Should Not Contain    ${log}    W2010
    Should Not Contain    ${log}    W6040
    Drive Record Should Be    tx_store_2010h    0

Wrong Value Of A Read-Back Object Keeps The Drive Disabled
    [Documentation]    The drive holds a value that is not the expected one in an object the board only reads back (never writes): the boot stops
    ...    with the named fault "read-back mismatch", naming the object and the value read; the object keeps the wrong value (nothing
    ...    was written to it), the NMT start was not sent, nothing was enabled or stored.
    [Template]    A Wrong Value Is Refused
    0x2030    7    5
    0x2030    8    5
    0x2030    2    9
    0x2026    3    7
    0x2026    5    2

Wrong Value Of A Written Object Is Written And Read Back
    [Documentation]    Wrong values in the objects the board does write (2000h, 2027h:03/:04, 1017h): the boot corrects them in the drive's RAM,
    ...    reads them back, and reaches configured. A wrong 1017h (here 200 ms, still inside the three-period window while the board writes) is written too.
    Execute Command    zlac SetObject 0x2000 0 0x7FFF
    Execute Command    zlac SetObject 0x2027 3 1
    Execute Command    zlac SetObject 0x2027 4 2
    Execute Command    zlac SetObject 0x1017 0 200
    Boot To Configured
    ${writes}=    Zlac Writes
    Should Contain    ${writes}    2000.0=${{ '%X' % ${BOARD['zlac_comm_loss_ms']} }}
    Should Contain    ${writes}    1017.0=64
    Should Contain    ${writes}    2027.3=${{ '%X' % ${BOARD['zlac_regen_3_dv']} }}
    ${hb}=    Zlac Object    0x1017    0
    Should Be Equal As Integers    ${hb}    100
    ${comm}=    Zlac Object    0x2000    0
    Should Be Equal As Integers    ${comm}    ${BOARD['zlac_comm_loss_ms']}
    ${count}=    Zlac Value    Writes2010
    Should Be Equal As Integers    ${count}    0

An SDO Abort Keeps The Drive Disabled
    [Documentation]    The drive aborts an SDO: of a read (an object the drive refuses to give, abort 0x06090030) and of a write (2000h refused,
    ...    0x06010002). Either way the boot stops with the named fault "SDO abort", the object and the abort code in the record, the drive
    ...    is not started and nothing is enabled.
    Execute Command    zlac InjectAbort 0x2026 3 0x06090030
    Run To Main Loop
    Run For    3.0
    Drive Record Should Be    state    ${STATE_FAULT}
    Drive Record Should Be    fault    ${FAULT_SDO_ABORT}
    Drive Record Should Be    first_bad    2106883
    Drive Record Should Be    fail_abort_code    101253168
    Drive Record Should Be    nmt_start_sent    0
    ${starts}=    Zlac Value    NmtStarts
    Should Be Equal As Integers    ${starts}    0
    ${cw}=    Zlac Value    ControlwordWrites
    Should Be Equal As Integers    ${cw}    0

An SDO Abort Of A Write Keeps The Drive Disabled
    Execute Command    zlac InjectAbort 0x2000 0 0x06010002
    Run To Main Loop
    Run For    3.0
    Drive Record Should Be    state    ${STATE_FAULT}
    Drive Record Should Be    fault    ${FAULT_SDO_ABORT}
    Drive Record Should Be    first_bad    2097152
    Drive Record Should Be    fail_abort_code    100728834
    Drive Record Should Be    nmt_start_sent    0
    ${starts}=    Zlac Value    NmtStarts
    Should Be Equal As Integers    ${starts}    0

A Write That The Drive Does Not Keep Keeps It Disabled
    [Documentation]    The drive acknowledges the write of 2027h:03 and keeps the old value: the read-back differs, the fault is "verify", the drive is
    ...    not started.
    Execute Command    zlac IgnoreWrites 0x2027 3
    Run To Main Loop
    Run For    3.0
    Drive Record Should Be    state    ${STATE_FAULT}
    Drive Record Should Be    fault    ${FAULT_VERIFY}
    Drive Record Should Be    first_bad    2107139
    Drive Record Should Be    nmt_start_sent    0

An Object That Is Never Answered Keeps The Drive Disabled
    Execute Command    zlac InjectNoAnswer 0x2030 7
    Run To Main Loop
    Run For    3.0
    Drive Record Should Be    state    ${STATE_FAULT}
    Drive Record Should Be    fault    ${FAULT_SDO_TIMEOUT}
    Drive Record Should Be    first_bad    2109447
    Drive Record Should Be    nmt_start_sent    0

A Drive That Powers Up In Pre-Operational Is Configured
    [Documentation]    The drive comes up in NMT pre-operational (heartbeat running): the boot writes the list, starts the drive and reaches configured.
    Execute Command    zlac PowerUpNmtOperational false
    Execute Command    zlac PowerCycle
    Boot To Configured
    Drive Record Should Be    nmt_start_sent    1
    Drive Record Should Be    fault    0
    ${writes}=    Zlac Writes
    ${expected}=    The Expected Boot Writes
    Should Be Equal    ${writes}    ${expected}
    ${nmt}=    Zlac Value    NmtState
    Should Be Equal As Integers    ${nmt}    5

A Drive Without A Heartbeat Is Configured By The Fallback
    [Documentation]    The drive powers up with 1017h = 0 (no heartbeat): the core of #95 alone cannot configure it (it writes only while the heartbeat shows
    ...    pre-operational). With the heartbeat fallback (owner, 17 Dec) the boot reads the identity (1018h:01), writes 1017h = the configured period to the RAM, reads it
    ...    back, waits for the heartbeat (within 3 periods) and then goes on with the usual list: 1017h is the first write, 1018h:01 was read before it, nothing is stored.
    Execute Command    zlac SetPowerUpObject 0x1017 0 0
    Execute Command    zlac PowerCycle
    Boot To Configured
    Drive Record Should Be    fault    0
    ${writes}=    Zlac Writes
    ${expected}=    The Expected Boot Writes
    Should Be Equal    ${writes}    ${{ ['1017.0=%X' % ${BOARD['zlac_heartbeat_period_ms']}] + ${expected} }}
    ${log}=    Execute Command    zlac SdoLog
    ${identity_read}=    Evaluate    $log.index('R1018.1;')
    ${first_write}=    Evaluate    $log.index('W')
    Should Be True    ${identity_read} < ${first_write}    the identity was not read before the first write
    ${count}=    Zlac Value    Writes2010
    Should Be Equal As Integers    ${count}    0

A Slow Heartbeat Is Configured The Same Way
    Execute Command    zlac SetPowerUpObject 0x1017 0 500
    Execute Command    zlac PowerCycle
    Boot To Configured
    Drive Record Should Be    fault    0
    ${writes}=    Zlac Writes
    Should Be Equal    ${writes}[0]    1017.0=${{ '%X' % ${BOARD['zlac_heartbeat_period_ms']} }}
    ${count}=    Zlac Value    Writes2010
    Should Be Equal As Integers    ${count}    0

An Identity That Cannot Be Read Stops The Fallback Before Any Write
    [Documentation]    No heartbeat and the identity read aborts (0x06090030): the fault "identity" with the abort code of that read, and nothing at all was written to the
    ...    drive (no 1017h, no PDO map), no NMT command was sent, nothing enabled.
    Execute Command    zlac SetPowerUpObject 0x1017 0 0
    Execute Command    zlac PowerCycle
    Execute Command    zlac InjectAbort 0x1018 1 0x06090030
    Run To Main Loop
    Run For    3.0
    Drive Record Should Be    state    ${STATE_FAULT}
    Drive Record Should Be    fault    ${FAULT_IDENTITY}
    Drive Record Should Be    first_bad    ${0x101801}
    Drive Record Should Be    fail_abort_code    ${0x06090030}
    Drive Record Should Be    downloads_sent    0
    ${writes}=    Zlac Value    SdoWrites
    Should Be Equal As Integers    ${writes}    0
    ${starts}=    Zlac Value    NmtStarts
    Should Be Equal As Integers    ${starts}    0

A Heartbeat That Does Not Start After The Write Is A Fault
    [Documentation]    The identity reads, 1017h is written and verified, and the heartbeat does not start within three periods (the drive's producer is off): the fault
    ...    "heartbeat fallback", the only write is 1017h, the drive is not started.
    Execute Command    zlac SetPowerUpObject 0x1017 0 0
    Execute Command    zlac PowerCycle
    Execute Command    zlac HeartbeatOff true
    Run To Main Loop
    Run For    3.0
    Drive Record Should Be    state    ${STATE_FAULT}
    Drive Record Should Be    fault    ${FAULT_HB_FALLBACK}
    Drive Record Should Be    first_bad    ${0x101700}
    ${writes}=    Zlac Writes
    Should Be Equal    ${writes}[0]    1017.0=${{ '%X' % ${BOARD['zlac_heartbeat_period_ms']} }}
    ${count}=    Zlac Value    SdoWrites
    Should Be Equal As Integers    ${count}    1
    Drive Record Should Be    nmt_start_sent    0

A Drive That Restarts During The Boot Configuration Is Configured Again
    [Documentation]    The drive's boot-up message arrives while the first configuration is under way (the drive was powered after the controller):
    ...    the sequence starts again and reaches configured.
    Run To Main Loop
    Run For    0.05
    Execute Command    zlac PowerCycle
    Run Until Drive State    ${STATE_CONFIGURED}    8.0
    Drive Record Should Be    fault    0
    Drive Record Should Be    nmt_start_sent    1
    ${count}=    Zlac Value    Writes2010
    Should Be Equal As Integers    ${count}    0

A Drive That Restarts After The Configuration Is A Named Fault
    [Documentation]    The drive loses its RAM settings (power cycle, boot-up message) after it was configured: the firmware names the fault, writes
    ...    nothing and starts nothing again by itself.
    Boot To Configured
    ${writes_before}=    Zlac Value    SdoWrites
    ${starts_before}=    Zlac Value    NmtStarts
    Execute Command    zlac PowerCycle
    Run For    3.0
    Drive Record Should Be    state    ${STATE_FAULT}
    Drive Record Should Be    fault    ${FAULT_DRIVE_RESTARTED}
    ${writes}=    Zlac Value    SdoWrites
    Should Be Equal As Integers    ${writes}    ${writes_before}
    ${starts}=    Zlac Value    NmtStarts
    Should Be Equal As Integers    ${starts}    ${starts_before}
    ${cw}=    Zlac Value    ControlwordWrites
    Should Be Equal As Integers    ${cw}    0

The Read-Back Table Holds What The Drive Answered For Every Object
    [Documentation]    The symbol board_drive_readback holds, for each of the 28 objects of the read-back table, the key, the expected value, the value read, the size the drive
    ...    stated (the expedited upload answer: the e, s and n bits of the command specifier) and the result: this is what the first power-up records in the evidence document.
    Boot To Configured
    ${table}=    Readback Table
    Should Be Equal As Integers    ${{ len(${table}) }}    28
    # [expected, value, size, result (1 match, 6 reported), abort]
    Should Be Equal    ${table}[${0x200000}]    ${{ [${BOARD['zlac_comm_loss_ms']}, ${BOARD['zlac_comm_loss_ms']}, 2, 1, 0] }}
    Should Be Equal    ${table}[${0x202703}]    ${{ [${BOARD['zlac_regen_3_dv']}, ${BOARD['zlac_regen_3_dv']}, 2, 1, 0] }}
    Should Be Equal    ${table}[${0x202704}]    ${{ [${BOARD['zlac_regen_4_dv']}, ${BOARD['zlac_regen_4_dv']}, 2, 1, 0] }}
    Should Be Equal    ${table}[${0x101801}]    ${{ [256, 256, 4, 1, 0] }}
    ${pair}=    Evaluate    $table[0x604100][2:4]
    Should Be Equal    ${pair}    ${{ [2, 1] }}
    ${pair}=    Evaluate    $table[0x202606][2:4]
    Should Be Equal    ${pair}    ${{ [2, 6] }}
    ${not_matching}=    Evaluate    ['%06X' % k for k, v in $table.items() if v[3] not in (1, 6)]
    Should Be Empty    ${not_matching}    these objects do not match: ${not_matching}

A Wrong Data Size Is A Named Fault Before Any Write
    [Documentation]    The size that the drive states in the answer of an expedited upload is checked on every read-back (CiA 301). An object that comes back with another size
    ...    is the fault "size mismatch" naming it, and the table shows the size stated. A size that is not the object's is no reason to write it (2000h is written otherwise).
    [Template]    A Wrong Size Is Refused
    0x2030    7    1
    0x2000    0    4
    0x2026    5    1

A Lost Reply Of A Read Is Retried
    [Documentation]    One lost reply (the request is acted on, its answer never arrives) is repeated after the 50 ms timeout and the boot goes on: no fault at any time, one timeout and one retry counted.
    Execute Command    zlac LoseReadReplies 0x2030 7 1
    Boot To Configured
    Drive Record Should Be    fault_first    0
    Drive Record Should Be    fault_count    0
    ${timeouts}=    Drive Record    sdo_timeouts
    ${retries}=    Drive Record    sdo_retries
    Should Be Equal As Integers    ${timeouts}    1
    Should Be Equal As Integers    ${retries}    1

A Lost Reply Of A Write Is Retried
    [Documentation]    The reply to the write of 2000h is lost once: the write is repeated (the model got it twice), read back, and the boot reaches configured with no fault.
    Execute Command    zlac LoseWriteReplies 0x2000 0 1
    Boot To Configured
    Drive Record Should Be    fault_first    0
    ${log}=    Execute Command    zlac SdoLog
    ${hex}=    Evaluate    '%X' % ${BOARD['zlac_comm_loss_ms']}
    ${count}=    Evaluate    $log.count('W2000.0=' + $hex + ';')
    Should Be Equal As Integers    ${count}    2
    ${kept}=    Zlac Object    0x2000    0
    Should Be Equal As Integers    ${kept}    ${BOARD['zlac_comm_loss_ms']}

Three Lost Replies Of A Read Are A Fault
    [Documentation]    The request and its two retries are all lost (three attempts of 50 ms): the read-back names the timeout and the object (the first fault stays in the record
    ...    with its object), three timeouts and two retries are counted; the next pass reads the object again and the boot goes on to configured.
    Execute Command    zlac LoseReadReplies 0x2030 7 3
    Run To Main Loop
    Run Until Drive State    ${STATE_CONFIGURED}    10.0
    Drive Record Should Be    fault_first    ${FAULT_SDO_TIMEOUT}
    Drive Record Should Be    fault_first_object    ${0x203007}
    Drive Record Should Be    fault_first_abort    0
    ${timeouts}=    Drive Record    sdo_timeouts
    Should Be Equal As Integers    ${timeouts}    3
    ${retries}=    Drive Record    sdo_retries
    Should Be Equal As Integers    ${retries}    2
    Drive Record Should Be    fault    0
    Drive Record Should Be    nmt_start_sent    1

Three Lost Replies Of A Write Are A Fault
    [Documentation]    The write of 2000h is sent three times and its reply is lost each time: the configuration fails with the timeout of that object and stays failed, the drive is not started.
    Execute Command    zlac LoseWriteReplies 0x2000 0 3
    Run To Main Loop
    Run For    3.0
    Drive Record Should Be    state    ${STATE_FAULT}
    Drive Record Should Be    fault    ${FAULT_SDO_TIMEOUT}
    Drive Record Should Be    first_bad    ${0x200000}
    Drive Record Should Be    nmt_start_sent    0
    ${log}=    Execute Command    zlac SdoLog
    ${count}=    Evaluate    $log.count('W2000.0=')
    Should Be Equal As Integers    ${count}    3

The Read-Back Poll Is Paced
    [Documentation]    The core's read-back poll has no pause of its own (it ran at about 1000 requests per second against the model, 44 to 54 percent of the
    ...    500 kbit/s bus). The board sets the pause between two requests to 10 ms (OAMR_ZLAC_READBACK_PAUSE_US): in two seconds of virtual time after the boot the model
    ...    receives about 200 read requests, never more than 100 per second, and the boot still reaches configured.
    Boot To Configured
    Run For    0.5
    ${before}=    Zlac Value    SdoReads
    Run For    2.0
    ${after}=    Zlac Value    SdoReads
    ${reads}=    Evaluate    ${after} - ${before}
    Log To Console    read-back requests in 2 s: ${reads}
    Should Be True    190 <= ${reads} <= 202    ${reads} read requests in 2 s of virtual time
    Drive Record Should Be    fault    0
    Drive Record Should Be    readback    2

The ZLAC Model Follows CiA 402 And The Velocity PDO
    [Documentation]    A check of the model itself (part B depends on it), with the firmware's own traffic going on: the controlword steps of CiA 402
    ...    (shutdown 06h, switch on 07h, enable operation 0Fh) give "ready to switch on", "switched on" and "operation enabled" (statusword 0x37); the velocity RPDO
    ...    (0x301, left 100 and right -100 r/min, as mapped by the boot) ramps the feedback to the target at the model's ramp; quick stop brings it to 0; a drive fault
    ...    stops it and only a fault reset (80h) clears it. Nothing here is the firmware's doing: the firmware has no enable in part A.
    Boot To Configured
    Execute Command    zlac WriteObject 0x6040 0 0x06
    Zlac Cia402 State Should Be    2
    Execute Command    zlac WriteObject 0x6040 0 0x07
    Zlac Cia402 State Should Be    3
    Execute Command    zlac WriteObject 0x6040 0 0x0F
    Zlac Cia402 State Should Be    4
    ${status}=    Zlac Value    Statusword
    Should Be Equal As Integers    ${status}    ${0x37}
    Execute Command    zlac SendFrame 0x301 "64 00 00 00 9C FF FF FF"
    Run For    0.3
    ${left}=    Zlac Signed Speed    SpeedLeftTenth
    ${right}=    Zlac Signed Speed    SpeedRightTenth
    Should Be Equal As Integers    ${left}    1000
    Should Be Equal As Integers    ${right}    -1000
    ${rpdo}=    Zlac Value    Rpdo1Frames
    Should Be Equal As Integers    ${rpdo}    1
    Execute Command    zlac WriteObject 0x6040 0 0x02
    Run For    0.1
    Zlac Cia402 State Should Be    5
    ${left}=    Zlac Signed Speed    SpeedLeftTenth
    Should Be Equal As Integers    ${left}    0
    Execute Command    zlac InjectFault 0x4
    Zlac Cia402 State Should Be    6
    Execute Command    zlac WriteObject 0x6040 0 0x0F
    Zlac Cia402 State Should Be    6
    Execute Command    zlac WriteObject 0x6040 0 0x80
    Zlac Cia402 State Should Be    1

ZLAC Heartbeat Loss Is Detected After Three Missed Periods
    [Documentation]    The drive stops its heartbeat (everything else works). Counted from the last heartbeat the drive produced: not lost 10 ms before
    ...    three periods (300 ms), lost within one main-loop pass after 300 ms (at most 20 ms at this CPU speed); the fault is
    ...    "heartbeat lost", it stays in the record as the first fault, and the drive path leaves "configured".
    Boot To Configured
    Run For    0.3
    Execute Command    zlac HeartbeatOff true
    ${last}=    Zlac Value    LastHeartbeatMs
    ${now}=    Zlac Value    NowMs
    # Run to 290 ms after the last heartbeat: still alive.
    Run For    ${{ (${last} + 290 - ${now}) / 1000.0 }}
    Drive Record Should Be    heartbeat_class    2
    Drive Record Should Be    fault    0
    # Then in 2 ms steps until the record shows the fault; the time since the last heartbeat is the detection time.
    FOR    ${step}    IN RANGE    0    40
        Run For    0.002
        ${fault}=    Drive Record    fault
        IF    ${fault} != 0    BREAK
    END
    ${at}=    Zlac Value    NowMs
    ${missed}=    Evaluate    ${at} - ${last}
    Log To Console    heartbeat lost detected ${missed} ms after the last heartbeat
    Should Be True    300 <= ${missed} <= 320    heartbeat loss detected ${missed} ms after the last heartbeat
    Drive Record Should Be    fault    ${FAULT_HEARTBEAT_LOST}
    Drive Record Should Be    fault_first    ${FAULT_HEARTBEAT_LOST}
    Drive Record Should Be    state    ${STATE_FAULT}
    ${cw}=    Zlac Value    ControlwordWrites
    Should Be Equal As Integers    ${cw}    0

IMU INT1 Edges Are Counted By EXTI
    [Documentation]    The test drives PG12 (IMU INT1, the only discrete input left since Architecture E removed the
    ...    stop and RESET contacts): every edge reaches EXTI line 12 and the NVIC and is counted in edge_count[0]
    ...    by the firmware's HAL callback. No stop or RESET input exists; the debounced Y32 input and its test come when
    ...    its pin is approved.
    Run To Main Loop
    Set Input Pin    IMU_INT1_IN    false
    Run For    0.01
    ${edges}=    Symbol Address    edge_count
    ${before}=    Read Word    ${edges}
    Set Input Pin    IMU_INT1_IN    true
    Run For    0.01
    Set Input Pin    IMU_INT1_IN    false
    Run For    0.01
    Set Input Pin    IMU_INT1_IN    true
    Run For    0.01
    ${after}=    Read Word    ${edges}
    Should Be Equal As Integers    ${{ ${after} - ${before} }}    3    one count per edge: rising, falling, rising

Y32 Contacts Start Unknown, Settle After The Debounce Time, And A Glitch Is Ignored
    [Documentation]    The test drives PC8 (the board table's Y32_IN, sysbus.gpioPortC OnGPIO 8) explicitly, with the polarity
    ...    of the firmware's own header (board.json y32_closed_level: the optocoupler pulls PC8 LOW when Y32 is high, i.e. when
    ...    the safety contacts are closed). Contacts closed from the start: the debounced state is UNKNOWN in the first pass and
    ...    until the level has been stable for the stable time (OAMR_Y32_STABLE_US), then the level of "closed"; contacts opened:
    ...    still "closed" before that time, "open" after it; a closed pulse shorter than the stable time changes nothing (no
    ...    transition, one glitch counted) while EXTI counts both of its edges. Open or unknown is never read as closed. The
    ...    stop logic is step 2.2: nothing here acts on the state.
    ${stable_s}=    Evaluate    ${BOARD['y32_stable_us']} / 1e6
    ${half}=    Evaluate    ${stable_s} / 2
    ${margin}=    Evaluate    ${stable_s} * 2
    ${closed_state}=    Y32 Debounced State For    closed
    ${open_state}=    Y32 Debounced State For    open
    Drive Y32 Contacts    closed
    Run To Main Loop
    ${state}=    Y32 State
    Should Be Equal As Integers    ${state}    ${DEB_UNKNOWN}    Y32 must be unknown in the first pass, before the stable time
    ${stable_us}=    Debouncer Field    ${DEB_STABLE_US_AT}
    Should Be Equal As Integers    ${stable_us}    ${BOARD['y32_stable_us']}    the debouncer does not use the configured stable time
    Run For    ${half}
    ${state}=    Y32 State
    Should Be Equal As Integers    ${state}    ${DEB_UNKNOWN}    Y32 must still be unknown at half the stable time (unknown is not closed)
    Run For    ${margin}
    ${state}=    Y32 State
    Should Be Equal As Integers    ${state}    ${closed_state}    stable closed contacts must read closed after the stable time
    Drive Y32 Contacts    open
    Run For    ${half}
    ${state}=    Y32 State
    Should Be Equal As Integers    ${state}    ${closed_state}    a level that has not been stable for the stable time must not be accepted
    Run For    ${margin}
    ${state}=    Y32 State
    Should Be Equal As Integers    ${state}    ${open_state}    stable open contacts must read open after the stable time
    ${transitions}=    Debouncer Field    ${DEB_TRANSITIONS_AT}
    ${glitches}=    Debouncer Field    ${DEB_GLITCHES_AT}
    ${edges}=    Input Edge Count    Y32_IN
    Drive Y32 Contacts    closed
    Run For    ${half}
    Drive Y32 Contacts    open
    Run For    ${margin}
    ${state}=    Y32 State
    Should Be Equal As Integers    ${state}    ${open_state}    a closed pulse shorter than the stable time must be ignored
    ${after_transitions}=    Debouncer Field    ${DEB_TRANSITIONS_AT}
    ${after_glitches}=    Debouncer Field    ${DEB_GLITCHES_AT}
    ${after_edges}=    Input Edge Count    Y32_IN
    Should Be Equal As Integers    ${after_transitions}    ${transitions}    the glitch was accepted as a change
    Should Be Equal As Integers    ${after_glitches}    ${{ ${glitches} + 1 }}    the dropped pending change is counted once
    Should Be Equal As Integers    ${after_edges}    ${{ ${edges} + 2 }}    EXTI counts both edges of the glitch

Y32 Open Contacts From The Start Never Read As Closed
    [Documentation]    With the contacts open (PC8 driven to the "open" level) from the first instruction, the debounced state
    ...    is UNKNOWN in the first pass and then "open", and is never the state of "closed" at any moment. The one-way rule of
    ...    step 2.2 (open or unknown is a stop; closed never enables anything) rests on this.
    ${stable_s}=    Evaluate    ${BOARD['y32_stable_us']} / 1e6
    ${closed_state}=    Y32 Debounced State For    closed
    ${open_state}=    Y32 Debounced State For    open
    Drive Y32 Contacts    open
    Run To Main Loop
    FOR    ${step}    IN RANGE    0    5
        ${state}=    Y32 State
        Should Not Be Equal As Integers    ${state}    ${closed_state}    open contacts were read as closed
        Run For    ${stable_s}
    END
    ${state}=    Y32 State
    Should Be Equal As Integers    ${state}    ${open_state}

A Y32 Pin That Nobody Drives Is Not Modelled
    [Documentation]    Renode cannot model a floating input or a pull-up on a GPIO input: an input that no one drives reads
    ...    low, whatever the firmware configured. With the optocoupler polarity, low means "closed", the opposite of the
    ...    hardware, where the external 10 kohm pull-up and the internal one make an unconnected PC8 read high = open = stop.
    ...    So this test documents the model, not the hardware: the firmware debounces what the model gives (low) after the
    ...    stable time, with no edge counted, and the real fault cases (opto open, wire break, pull-up missing) are
    ...    first power-up checks. Every other Y32 test drives the pin explicitly. This one does not drive it at all.
    Run To Main Loop
    ${stable_s}=    Evaluate    ${BOARD['y32_stable_us']} / 1e6
    ${margin}=    Evaluate    ${stable_s} * 2
    ${state}=    Y32 State
    Should Be Equal As Integers    ${state}    ${DEB_UNKNOWN}    unknown in the first pass
    Run For    ${margin}
    ${state}=    Y32 State
    Should Be Equal As Integers    ${state}    ${DEB_LOW}    the model reads an undriven input low
    ${edges}=    Input Edge Count    Y32_IN
    Should Be Equal As Integers    ${edges}    0    no edge was produced by an input that nobody drives

The Selected UART Runs At The Build Setting Baud Rate
    [Documentation]    The baud-rate register (USART_BRR) of the micro-ROS UART of the build holds the kernel clock divided by the
    ...    baud rate, rounded as the HAL does it (16 times oversampling, no prescaler): for the default build the HAL's own value
    ...    from the generated init (115200), for a build with the CMake cache variable OAMR_MICROROS_UART_BAUD (preset
    ...    Release-Robot-921600) the value that board_transport_init() writes. The baud and the kernel clock come from the
    ...    firmware's header through board.json.
    Run To Main Loop
    ${base}=    Set Variable If    '${BOARD['microros_instance']}' == 'USART3'    ${USART3_BASE}    ${UART9_BASE}
    ${brr}=    Read Word    ${{ ${base} + ${USART_BRR_OFFSET} }}
    ${baud}=    Set Variable    ${BOARD['microros_baud']}
    ${kernel_hz}=    UART Kernel Clock Of The Model
    ${want}=    Evaluate    (${kernel_hz} + ${baud} // 2) // ${baud}
    Log    BRR ${brr}, expected ${want} for ${baud} baud at ${kernel_hz} Hz
    Should Be Equal As Integers    ${brr}    ${want}    the baud-rate register does not match the build setting ${baud}

Bytes Written Into The Selected UART Reach The Receive Ring Buffer
    [Documentation]    100 bytes written into the micro-ROS UART of the build (USART3 on the bench, UART9 on the robot) arrive in the ring buffer through the RXNE interrupt: the count, the
    ...    order and the content (read from the ring storage in the ELF), nothing counted as an overflow or an error. The
    ...    ring has no reader until micro-ROS exists (step 2.4), so the bytes stay where the interrupt put them.
    Run To Main Loop
    ${head0}=    Uart Rx Field    ${RX_HEAD_AT}
    Should Be Equal As Integers    ${head0}    0    the ring was not empty before the test wrote anything
    Feed Selected Uart    100
    Run For    0.05
    ${head}=    Uart Rx Field    ${RX_HEAD_AT}
    ${tail}=    Uart Rx Field    ${RX_TAIL_AT}
    ${received}=    Uart Rx Field    ${RX_RECEIVED_AT}
    ${overflow}=    Uart Rx Field    ${RX_OVERFLOW_AT}
    Should Be Equal As Integers    ${head}    100
    Should Be Equal As Integers    ${tail}    0
    Should Be Equal As Integers    ${received}    100
    Should Be Equal As Integers    ${overflow}    0
    FOR    ${offset}    IN RANGE    0    16    4
        ${count}=    Uart Rx Field    ${{ ${RX_ERRORS_AT} + ${offset} }}
        Should Be Equal As Integers    ${count}    0    receive error counter at offset ${offset}
    END
    ${got}=    Rx Ring Content    100
    ${want}=    Test Pattern    100
    Should Be Equal    ${got}    ${want}    the bytes in the ring are not the bytes that were sent

The Other UART Has No Receive Path In This Image
    [Documentation]    Bytes written into the micro-ROS UART that this build did not select (UART9 in the bench image, USART3
    ...    in the robot image) are not received by the firmware: both UARTs are initialised, only the selected one has the
    ...    receive interrupt and the ring, so the ring stays empty and nothing is counted. Then the selected UART still
    ...    delivers its bytes (the unselected one did not disturb it).
    Run To Main Loop
    ${other}=    Other Uart Model Name
    Feed Uart    ${other}    50
    Run For    0.05
    ${head}=    Uart Rx Field    ${RX_HEAD_AT}
    ${received}=    Uart Rx Field    ${RX_RECEIVED_AT}
    ${overflow}=    Uart Rx Field    ${RX_OVERFLOW_AT}
    Should Be Equal As Integers    ${head}    0    the unselected UART ${other} put bytes in the ring
    Should Be Equal As Integers    ${received}    0
    Should Be Equal As Integers    ${overflow}    0
    Feed Selected Uart    20
    Run For    0.02
    ${received}=    Uart Rx Field    ${RX_RECEIVED_AT}
    Should Be Equal As Integers    ${received}    20
    ${got}=    Rx Ring Content    20
    ${want}=    Test Pattern    20
    Should Be Equal    ${got}    ${want}

A Burst Larger Than The Ring Is Counted And Never Overwrites Unread Bytes
    [Documentation]    1500 bytes into a 1024-byte ring that nobody reads: the first 1024 are kept, in order and
    ...    unchanged; the other 476 are dropped and counted in the ring's overflow counter; no UART error is counted.
    Run To Main Loop
    Feed Selected Uart    1500
    Run For    0.3
    ${head}=    Uart Rx Field    ${RX_HEAD_AT}
    ${tail}=    Uart Rx Field    ${RX_TAIL_AT}
    ${received}=    Uart Rx Field    ${RX_RECEIVED_AT}
    ${overflow}=    Uart Rx Field    ${RX_OVERFLOW_AT}
    Should Be Equal As Integers    ${{ ${head} - ${tail} }}    ${BOARD['transport_rx_ring_bytes']}
    Should Be Equal As Integers    ${received}    ${BOARD['transport_rx_ring_bytes']}
    Should Be Equal As Integers    ${overflow}    ${{ 1500 - ${BOARD['transport_rx_ring_bytes']} }}
    FOR    ${offset}    IN RANGE    0    16    4
        ${count}=    Uart Rx Field    ${{ ${RX_ERRORS_AT} + ${offset} }}
        Should Be Equal As Integers    ${count}    0    receive error counter at offset ${offset}
    END
    ${got}=    Rx Ring Content    ${BOARD['transport_rx_ring_bytes']}
    ${want}=    Test Pattern    ${BOARD['transport_rx_ring_bytes']}
    Should Be Equal    ${got}    ${want}    a byte in the full ring was overwritten

A Battery Voltage Set On The Model ADC Is Read Back Within One Code
    [Documentation]    The test sets the voltage of the model's ADC1 channel of A (PA3, channel 15) to what the divider
    ...    would give for 20, 24, 29 and 29.2 V at the battery input and for 0 V, and after a few reading periods
    ...    (20 ms each) reads the averaged value of the firmware (`board_sense_t.a_mv` of the symbol `latest`): within
    ...    ADC_TOLERANCE_CODES 12-bit codes of the set voltage, not saturated, and the reading time advances (the loop
    ...    keeps converting). The firmware starts one conversion at a time, polls it, and averages 16 of them; the
    ...    model has no noise, so this checks the scaling and the averaging path, not the converter.
    Run To Main Loop
    ${code_mv}=    ADC Code Size At The Input Mv
    ${tolerance}=    Evaluate    ${ADC_TOLERANCE_CODES} * ${code_mv}
    Log    one code at the input is ${code_mv} mV, tolerance ${tolerance} mV
    FOR    ${input_mv}    IN    20000    24000    29000    29200    0
        ${before}=    Last Sample Microseconds
        ${pin_uv}=    Set Battery Voltage    ${input_mv}
        Run For    0.1
        ${after}=    Last Sample Microseconds
        ${valid}=    Sense Field    0
        ${reading}=    Sense Field    ${SENSE_A_MV_AT}
        ${saturated}=    Sense Field    20
        ${failures}=    Sense Field    ${SENSE_FAILURES_AT}
        Log To Console    set ${input_mv} mV (${pin_uv} uV at the pin): read ${reading} mV
        Should Be True    ${after} > ${before}    the loop did not take a new reading
        Should Be Equal As Integers    ${{ ${valid} & 255 }}    1
        Should Be Equal As Integers    ${{ ${saturated} & 255 }}    0    a reading in range is not saturated
        Should Be Equal As Integers    ${failures}    0    a conversion failed
        Should Be True    abs(${reading} - ${input_mv}) <= ${tolerance}    set ${input_mv} mV, read ${reading} mV
    END

PLL1 Fractional Divider Is Programmed In The RM0468 Order
    [Documentation]    RM0468 section 8.5.5, PLL initialization phase: FRACN is written, PLL1FRACEN is set (the 0 to 1
    ...    transition latches it), and only then PLL1ON is set. Watchpoint hooks on RCC_PLL1FRACR, RCC_PLLCFGR and RCC_CR
    ...    leave what they saw in the scratch words of the test instrument (the Renode RCC model itself ignores the
    ...    fractional divider). The default image writes FRACN 0 in the same order.
    ${rcc}=    Set Variable    ${0x58024400}
    Execute Command    sysbus AddWatchpointHook ${{ ${rcc} + 0x34 }} 4 2 "self.WriteDoubleWord(${PROBE_SCRATCH_TIME}, value); self.WriteDoubleWord(${PROBE_SCRATCH_HIT}, 1)"
    Execute Command    sysbus AddWatchpointHook ${{ ${rcc} + 0x2C }} 4 2 "if (value & 1) and self.ReadDoubleWord(${PROBE_SCRATCH_ORDER}) == 0: self.WriteDoubleWord(${PROBE_SCRATCH_ORDER}, 1 + self.ReadDoubleWord(${PROBE_SCRATCH_HIT}))"
    Execute Command    sysbus AddWatchpointHook ${rcc} 4 2 "if (value & 0x1000000) and self.ReadDoubleWord(${PROBE_SCRATCH_PLLON}) == 0: self.WriteDoubleWord(${PROBE_SCRATCH_PLLON}, 1 + self.ReadDoubleWord(${PROBE_SCRATCH_ORDER}))"
    Run For    0.02
    ${fracr}=    Read Word    ${PROBE_SCRATCH_TIME}
    ${written}=    Read Word    ${PROBE_SCRATCH_HIT}
    ${fracen_after_fracr}=    Read Word    ${PROBE_SCRATCH_ORDER}
    ${pll_on_after_both}=    Read Word    ${PROBE_SCRATCH_PLLON}
    Should Be Equal As Integers    ${written}    1    RCC_PLL1FRACR was never written
    Should Be Equal As Integers    ${fracr}    ${{ ${BOARD['pll1']['fracn']} * 8 }}    FRACN1 is bits 15:3 of RCC_PLL1FRACR
    Should Be Equal As Integers    ${fracen_after_fracr}    2    PLL1FRACEN was not set after FRACN was written
    Should Be Equal As Integers    ${pll_on_after_both}    3    PLL1ON was set before PLL1FRACEN
