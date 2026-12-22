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
Test Setup        Test Prologue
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
# The micro-ROS image (step 2.4): OAMR_UROS=1 says that the image under test links libmicroros; the tests tagged uros then run (with a real micro-ROS agent and a ROS 2 probe node
# on the PTY of the UART) and every other test is skipped, because the client owns the receive path of that UART. OAMR_UROS_DEBUG=1: the Debug image (the hang test only).
${UROS_IMAGE}            %{OAMR_UROS=0}
${UROS_DEBUG}            %{OAMR_UROS_DEBUG=0}
${ROS_SETUP}             %{OAMR_ROS_SETUP=/opt/ros/jazzy/setup.bash}
${ROS_WS_SETUP}          %{OAMR_ROS_WS_SETUP=}
${UROS_PTY}              /tmp/oamr_uros_pty
${UROS_WORK}             %{OAMR_UROS_WORK=/tmp/oamr_uros_work}
# Any other whole-number CMake cache variable of the build under test, NAME=VALUE separated by spaces (the motion settings,
# OAMR_BRINGUP_TEST_VALUES, OAMR_ZLAC_RULINGS_APPROVED); empty = defaults.
${BUILD_DEFS}            %{OAMR_BUILD_DEFS=}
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
# board_motion_record (App/Inc/board_motion.h): one 32-bit word per BOARD_MOTION_REC_* entry; the indexes are read from the header itself.
${MOTION_RECORD_BYTES}  320
# board_base_record (App/Inc/board_base_status.h) and board_uros_record (App/Inc/board_uros.h): 32 words each; the indexes are read from the headers.
${BASE_RECORD_BYTES}    128
${UROS_RECORD_BYTES}    128
# oamr_host_if_t (firmware/motion_safety/include/oamr/host_if.h) in the symbol board_host_if: linear_mps 0, angular_rps 4, cmd_seq 8, host_hb_seq 12, enable_seq 16, fault_reset_seq 20 (appended 18 Dec).
${HOST_IF_SIZE}         24
${HOST_CMD_AT}          8
${HOST_HB_AT}           12
${HOST_ENABLE_AT}       16
${HOST_FAULT_RESET_AT}  20
# oamr_motion_state_t, oamr_stop_cause_t and OAMR_REJECT_* (firmware/motion_safety/include/oamr/motion_supervisor.h).
${SUP_DISABLED}         0
${SUP_ENABLING}         1
${SUP_ENABLED}          2
${SUP_STOPPING}         3
${SUP_DISABLING}        4
${STOP_BOOT}            1
${STOP_Y32}             2
${STOP_ZLAC_HEARTBEAT}  3
${STOP_HOST_HEARTBEAT}  4
${STOP_CMD_VEL_STALE}   5
${STOP_DRIVE_FAULT}     6
${STOP_READBACK}        7
${STOP_FEEDBACK}        8
${STOP_BUS}             9
${STOP_ENABLE_FAILED}   10
${STOP_PERMIT_DENIED}   11
${STOP_BATTERY}         12
# oamr_stop_type_t: the one table of the stop types (zlac-motion-path.md section 5).
${STOP_TYPE_QUICK}      1
${STOP_TYPE_DISABLE}    2
# The state of the drive model (Cia402State).
${CIA_SWITCH_ON_DISABLED}    1
${CIA_OPERATION_ENABLED}     4
${CIA_QUICK_STOP}       5
${CIA_FAULT}            6
${REJECT_Y32}           ${0x0001}
${REJECT_RULINGS}       ${0x0002}
${REJECT_READBACK}      ${0x0004}
${REJECT_ZLAC_HEARTBEAT}    ${0x0008}
${REJECT_FEEDBACK}      ${0x0010}
${REJECT_HOST_HEARTBEAT}    ${0x0020}
${REJECT_NO_COMMAND}    ${0x0040}
${REJECT_DRIVE_STATE}   ${0x0080}
${REJECT_CONFIG}        ${0x0100}
${REJECT_NOT_CONFIGURED}    ${0x0200}
${REJECT_BUS}           ${0x0400}
${REJECT_STOP_UNCONFIRMED}    ${0x0800}
${REJECT_NOT_DISABLED}  ${0x1000}
${REJECT_FAULT_LATCHED}  ${0x2000}
${REJECT_BATTERY}       ${0x4000}
${REJECT_PERMIT}        ${0x8000}
# The step of the host in virtual seconds: the micro-ROS adapter of step 2.4 will publish /cmd_vel and its heartbeat at about this rate.
${HOST_STEP}            0.02
# board_can_stats_t (App/Inc/board_can.h) in the symbol can1_stats: started 0, rx_frames 4, rx_queued 8, rx_dropped 12, rx_rejected 16,
# tx_ok 20, tx_full 24, tx_error 28, bus_off 32, error_passive 36, tx_error_counter 40, rx_error_counter 44, rx_malformed 48 (finding H6); 52 bytes.
${CAN_STATS_SIZE}       52
# board_can_tx_record (App/Inc/board_can.h, finding H2): byte offsets of the words.
&{CAN_TX_AT}            sent_target=0    sent_zero=4    sent_control=8    sent_other=12    refused_reserved=16    refused_full=20    errors=24    cancel_requests=28
...                     targets_cancelled=32    cancel_lost_race=36    transmitted=40    unknown_completions=44    reserve_target=48    reserve_other=52
...                     sent_stop_zero=72    coalesced=76    retired_before_reuse=80    sent_command=84    commands_cancelled=88
&{CAN_AT}               started=0    rx_frames=4    rx_queued=8    rx_dropped=12    rx_rejected=16    tx_ok=20    tx_full=24    tx_error=28
...                     bus_off=32    error_passive=36    tx_error_counter=40    rx_error_counter=44    rx_malformed=48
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
    ${define_args}=    Evaluate    [a for d in $BUILD_DEFS.split() for a in ('--define', d)]
    ${result}=    Run Process    python3    ${REPO}/tools/renode/gen_board_vars.py    --repo    ${REPO}
    ...    --hse-source    ${HSE_SOURCE}    --microros-uart    ${MICROROS_UART}    --microros-baud    ${MICROROS_BAUD}
    ...    --zlac-comm-loss    ${ZLAC_COMM_LOSS}    --zlac-regen-3    ${ZLAC_REGEN_3}    --zlac-regen-4    ${ZLAC_REGEN_4}    --elf    ${ELF}    --out    ${OUT}
    ...    @{define_args}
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
    Should Be Equal As Integers    ${board['symbols']['board_host_if']['size']}    ${HOST_IF_SIZE}
    ...    msg=oamr_host_if_t has changed size: the tests write its fields by offset
    Should Be Equal As Integers    ${board['symbols']['board_motion_record']['size']}    ${MOTION_RECORD_BYTES}
    ...    msg=board_motion_record has changed size
    ${header}=    Get File    ${REPO}/boards/stm32/OpenAMRobot/App/Inc/board_motion.h
    ${indexes}=    Evaluate    {m[0].lower(): int(m[1]) for m in re.findall(r'BOARD_MOTION_REC_([A-Z0-9_]+) *= *([0-9]+)', $header)}    modules=re
    Set Suite Variable    ${MOTION_IDX}    ${indexes}
    Should Be Equal As Integers    ${board['symbols']['board_base_record']['size']}    ${BASE_RECORD_BYTES}    msg=board_base_record has changed size
    Should Be Equal As Integers    ${board['symbols']['board_uros_record']['size']}    ${UROS_RECORD_BYTES}    msg=board_uros_record has changed size
    ${base_header}=    Get File    ${REPO}/boards/stm32/OpenAMRobot/App/Inc/board_base_status.h
    ${base_indexes}=    Evaluate    {m[0].lower(): int(m[1]) for m in re.findall(r'BOARD_BASE_REC_([A-Z0-9_]+) *= *([0-9]+)', $base_header)}    modules=re
    Set Suite Variable    ${BASE_IDX}    ${base_indexes}
    ${uros_header}=    Get File    ${REPO}/boards/stm32/OpenAMRobot/App/Inc/board_uros.h
    ${uros_indexes}=    Evaluate    {m[0].lower(): int(m[1]) for m in re.findall(r'BOARD_UROS_REC_([A-Z0-9_]+) *= *([0-9]+)', $uros_header)}    modules=re
    Set Suite Variable    ${UROS_IDX}    ${uros_indexes}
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

Time Scale Of The Model
    [Documentation]    Virtual seconds per second of the firmware's own clock. 1 for every image whose PLL has no fractional part. For the 25 MHz image Renode's RCC model ignores FRACN (see Clock Tolerance
    ...    Percent): the timers run at the model's 187.5 MHz while the firmware computed its 1 MHz clock for 191.999816 MHz, so a firmware second lasts 191.999816 / 187.5 = 1.024 virtual seconds (its rate is
    ...    0.97656 of the intended one). Same computation as the BMS suite (oamr_bms.robot, Time Scale Of The Model). A count of what the firmware does per firmware second is taken over a window of
    ...    2 firmware seconds = 2 x this factor of virtual seconds.
    ${pll}=    Set Variable    ${BOARD['pll1']}
    IF    ${pll['fracn']} == 0    RETURN    ${1.0}
    ${model_hz}=    Evaluate    ${BOARD['hse_hz']} / ${pll['divm']} * ${pll['divn']} / ${pll['divp']}
    RETURN    ${{ ${BOARD['sysclk_actual_hz']} / ${model_hz} }}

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

Test Prologue
    [Documentation]    The micro-ROS image runs the tests tagged uros and skips the rest; the other images skip the tests tagged uros.
    Create Board
    ${tags}=    Set Variable    ${TEST TAGS}
    ${is_uros}=    Evaluate    'uros' in $tags
    ${is_hang}=    Evaluate    'uros-hang' in $tags
    Skip If    ${UROS_IMAGE} == 1 and not ${is_uros}    this is a micro-ROS image: only the micro-ROS tests run on it (the client owns the receive path of its UART)
    Skip If    ${UROS_IMAGE} != 1 and ${is_uros}    this image has no micro-ROS client
    Skip If    ${UROS_DEBUG} == 1 and not ${is_hang}    the Debug image runs the hang test only
    Skip If    ${UROS_DEBUG} != 1 and ${is_hang}    the hang test needs the Debug image (board_debug_stall_request)

Set Battery
    [Documentation]    The battery at the voltage given (millivolts) on both sources of FW-6: the model ADC channel of A through its divider, and the Daly BMS model (which shows 0.1 V).
    [Arguments]    ${mv}
    ${sense}=    Set Variable    ${BOARD['sense']}
    ${pin_uv}=    Evaluate    round(${mv} * 1000 * ${sense['r_bottom']} / (${sense['r_top']} + ${sense['r_bottom']}))
    Execute Command    sysbus.adc1 SetVoltage ${pin_uv} ${BOARD['adc'][0]['channel']}
    Execute Command    daly SetPackMillivolts ${mv}

Set Battery Ok
    [Documentation]    Every board starts with a healthy battery (25.6 V) on both sources (Create Board, so also a test that makes its own board): without it FW-6 has no state yet and inhibits motion (board_bms_motion_inhibit()), and the model ADC reads 0 V.
    Set Battery    25600

Create Board
    Reset Emulation
    Execute Command    $repo=@${REPO}
    Execute Command    $elf=@${ELF}
    Execute Command    $board=@${OUT}/oamr_h723_board.repl
    Execute Script     ${REPO}/tests/renode/stm32h723.resc
    Set Battery Ok
    # The ArmStatus of the lift interlock (Phase 3): every test of this file that moves the base has fresh STOWED, idle arms from the start, as the
    # micro-ROS adapter will supply them. The feeder is a test instrument; the lift permit tests (oamr_lift_permit.robot) control it themselves.
    ${arms}=    Symbol Address    arm_status_if
    Execute Command    arms Start ${arms} 50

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

Can3 Stat
    [Documentation]    A counter of the FDCAN3 port (symbol can3_stats, the same layout as can1_stats).
    [Arguments]    ${field}
    ${base}=    Symbol Address    can3_stats
    ${value}=    Read Word    ${{ ${base} + ${CAN_AT}[${field}] }}
    RETURN    ${value}

Lift Bus Carries Only The Link Frames
    [Documentation]    FDCAN3, the CTL-017 lift bus (Phase 3): the base controller sends only the frames of the lift link, its heartbeat 0x701, the permit 0x410 and,
    ...    to a node whose heartbeat it has heard, NMT start 0x000, and NEVER a lift command (RPDO1 0x210, RPDO2 0x310) or an SDO (0x601 to 0x67F). With the
    ...    node model silenced (node_answers false) no NMT start is sent and the count of the monitor is the firmware's own transmit counter less the frames still in the transmit FIFO.
    [Arguments]    ${node_answers}
    ${ids}=    Execute Command    can3mon IdCounts
    ${seen}=    Evaluate    {int(i): int(c) for i, c in re.findall(r'([0-9]+):([0-9]+);', $ids)}    modules=re
    ${others}=    Evaluate    {i: c for i, c in $seen.items() if i not in (0x000, 0x701, 0x410) and not (${node_answers} and i in (0x710, 0x190, 0x290, 0x090))}
    Should Be Empty    ${others}    frames on the lift bus that are not the lift link's: ${others}
    IF    not ${node_answers}
        ${sent}=    Can3 Stat    tx_ok
        ${total}=    Evaluate    sum($seen.values())
        # The frames the firmware has handed to the controller and the model has not yet put on the bus at the instant the emulation stopped are in the transmit FIFO (4 elements).
        Should Be True    0 <= ${sent} - ${total} <= 4    the monitor (${total}) and the firmware (${sent}) disagree on the frames of FDCAN3
        ${full}=    Can3 Stat    tx_full
        ${failed}=    Can3 Stat    tx_error
        Should Be Equal As Integers    ${full}    0    FDCAN3 refused a frame: the transmit FIFO was full
        Should Be Equal As Integers    ${failed}    0    FDCAN3 refused a frame
        ${starts}=    Evaluate    $seen.get(0, 0)
        Should Be Equal As Integers    ${starts}    0    an NMT start was sent to a node that was never heard
    END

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

Fw6 Faults
    [Documentation]    The FW-6 fault word of the firmware's BMS record (symbol board_bms_record, offsets from board.json).
    ${base}=    Symbol Address    board_bms_record
    ${value}=    Read Word    ${{ ${base} + $BOARD['bms_record']['fw6_faults'] }}
    RETURN    ${value}

Motion Record
    [Documentation]    A word of the motion record (the symbol board_motion_record); the field is the name of a BOARD_MOTION_REC_* entry of board_motion.h in lower case.
    [Arguments]    ${field}
    ${base}=    Set Variable    ${BOARD['symbols']['board_motion_record']['address']}
    ${value}=    Read Word    ${{ ${base} + 4 * $MOTION_IDX[$field] }}
    RETURN    ${value}

Attach Uros Pty
    [Documentation]    The UART of the micro-ROS client (UART9, USART3 on the bench image) is connected to a pseudo-terminal that the micro-ROS agent opens as a serial device.
    Execute Command    emulation CreateUartPtyTerminal "uros_pty" "${UROS_PTY}"
    Execute Command    connector Connect sysbus.${BOARD['microros_instance'].lower()} uros_pty

Start Uros Agent
    [Arguments]    ${alias}=agent
    Create Directory    ${UROS_WORK}
    Start Process    bash    -c    source ${ROS_SETUP} && source ${ROS_WS_SETUP} && exec ros2 run micro_ros_agent micro_ros_agent serial --dev ${UROS_PTY} -b ${BOARD['microros_baud']} -v4
    ...    alias=${alias}    stdout=${UROS_WORK}/${alias}.log    stderr=STDOUT

Stop Uros Agent
    [Arguments]    ${alias}=agent
    Terminate Process    ${alias}    kill=${True}

Start Probe
    [Documentation]    The ROS 2 probe node (tools/uros/ros_probe.py): records /base/status and /base/aux_status, publishes what the control file says.
    Remove File    ${UROS_WORK}/probe.jsonl
    Remove File    ${UROS_WORK}/control.json
    Create File    ${UROS_WORK}/control.json    {"cmd_vel": null, "heartbeat": false, "enable": null}
    Start Process    bash    -c    source ${ROS_SETUP} && source ${ROS_WS_SETUP} && exec /usr/bin/python3 ${REPO}/tools/uros/ros_probe.py --out ${UROS_WORK}/probe.jsonl --control ${UROS_WORK}/control.json
    ...    alias=probe    stdout=${UROS_WORK}/probe.log    stderr=STDOUT

Probe Control
    [Arguments]    ${cmd_vel}=null    ${heartbeat}=false    ${enable}=null    ${fault_reset}=null
    Create File    ${UROS_WORK}/control.json    {"cmd_vel": ${cmd_vel}, "heartbeat": ${heartbeat}, "enable": ${enable}, "fault_reset": ${fault_reset}}

Uros Run
    [Documentation]    Virtual time in steps of 0.05 s with a short pause of the wall clock between them (0.08 s for 0.05 s of virtual time: the CI runner shares its cores with the agent, the probe and Renode): the agent and the probe run in real time, the firmware in virtual time, and the pause keeps
    ...    the virtual time from running far ahead of them (a reply of the agent that takes some milliseconds must not look like a hundred milliseconds to the firmware).
    [Arguments]    ${seconds}
    ${steps}=    Evaluate    int(round(${seconds} / 0.05))
    FOR    ${step}    IN RANGE    ${steps}
        Run For    0.05
        Sleep    0.08
    END

Probe Records
    [Arguments]    ${topic}
    ${text}=    Get File    ${UROS_WORK}/probe.jsonl
    ${records}=    Evaluate    [r for r in (json.loads(l) for l in $text.splitlines() if l.strip()) if r.get('topic') == $topic]    modules=json
    RETURN    ${records}

Uros Test Setup
    [Arguments]    ${with_probe}=${True}
    Remove File    ${UROS_WORK}/agent.log
    Drive Y32 Contacts    closed
    Attach Uros Pty
    Start Uros Agent
    IF    ${with_probe}
        Start Probe
    END

Uros Test Teardown
    Run Keyword And Ignore Error    Terminate All Processes    kill=${True}
    Run Keyword If Test Failed    Dump Uros Logs

Dump Uros Logs
    [Documentation]    What the agent and the probe wrote, on the console of a failed test (the first and the last lines): the runner's files are gone with the job.
    ${base}=    Set Variable    ${BOARD['symbols']['board_uros_record']['address']}
    ${words}=    Evaluate    {k: 0 for k in $UROS_IDX}
    FOR    ${field}    ${index}    IN    &{UROS_IDX}
        ${w}=    Read Word    ${{ ${base} + 4 * ${index} }}
        Set To Dictionary    ${words}    ${field}=${w}
    END
    Log To Console    ---- board_uros_record: ${words}
    FOR    ${name}    IN    agent    probe
        ${found}    ${text}=    Run Keyword And Ignore Error    Get File    ${UROS_WORK}/${name}.log
        ${shown}=    Evaluate    ($text if $found == 'PASS' else '(no file)').splitlines()
        ${head}=    Evaluate    chr(10).join($shown[:40] + (['...'] + $shown[-25:] if len($shown) > 65 else $shown[40:]))
        Log To Console    ---- ${name}.log ----\n${head}\n---- end of ${name}.log ----
    END

Uros Record Should Be
    [Arguments]    ${field}    ${expected}    ${message}=
    ${value}=    Uros Record    ${field}
    Should Be Equal As Integers    ${value}    ${expected}    board_uros_record.${field} ${message}

Base Record
    [Documentation]    A word of the status record (the symbol board_base_record, BOARD_BASE_REC_* of board_base_status.h in lower case).
    [Arguments]    ${field}
    ${base}=    Set Variable    ${BOARD['symbols']['board_base_record']['address']}
    ${value}=    Read Word    ${{ ${base} + 4 * $BASE_IDX[$field] }}
    RETURN    ${value}

Uros Record
    [Documentation]    A word of the micro-ROS record (the symbol board_uros_record, BOARD_UROS_REC_* of board_uros.h in lower case).
    [Arguments]    ${field}
    ${base}=    Set Variable    ${BOARD['symbols']['board_uros_record']['address']}
    ${value}=    Read Word    ${{ ${base} + 4 * $UROS_IDX[$field] }}
    RETURN    ${value}

Base Record Should Be
    [Arguments]    ${field}    ${expected}
    ${value}=    Base Record    ${field}
    Should Be Equal As Integers    ${value}    ${expected}    board_base_record.${field}

Lift Permit Of The Aux Record Is The Producers
    [Documentation]    /base/aux_status carries the permit producer's report once it is running (lane H, Phase 3): after the first second the permit is YES (2, reason NONE) or NO (1, with a reason from 1 to 10), and the age bound is the stale time of CTL-017 plus one /base/aux_status period, never 0. The cases of the permit are in oamr_lift_permit.robot.
    ${permit}=    Base Record    lift_permit
    ${reason}=    Base Record    lift_reason
    ${max_age}=    Base Record    lift_max_age
    Should Be True    ${permit} in (1, 2)    the lift permit is still UNKNOWN: ${permit}
    Should Be True    (${permit} == 2 and ${reason} == 0) or (${permit} == 1 and ${reason} >= 1)    permit ${permit} with reason ${reason}
    Should Be Equal As Integers    ${max_age}    ${BOARD['lift_aux_max_age_ms']}

Motion Signed
    [Arguments]    ${field}
    ${raw}=    Motion Record    ${field}
    ${value}=    Evaluate    ${raw} - (1 << 32) if ${raw} >= (1 << 31) else ${raw}
    RETURN    ${value}

Can Tx Record Should Be
    [Arguments]    ${field}    ${expected}
    ${value}=    Can Tx Record    ${field}
    Should Be Equal As Integers    ${value}    ${expected}    board_can_tx_record.${field}

Can Tx Record
    [Documentation]    A word of the transmit record of FDCAN1 (the symbol board_can_tx_record, the tracker of firmware/transport).
    [Arguments]    ${field}
    ${base}=    Set Variable    ${BOARD['symbols']['board_can_tx_record']['address']}
    ${value}=    Read Word    ${{ ${base} + ${CAN_TX_AT}[${field}] }}
    RETURN    ${value}

Motion Time
    [Documentation]    A 64-bit time of the motion record (the _lo and _hi words), microseconds of the board's clock.
    [Arguments]    ${name}
    ${lo}=    Motion Record    ${name}_lo
    ${hi}=    Motion Record    ${name}_hi
    RETURN    ${{ ${hi} * 4294967296 + ${lo} }}

Committed Stop Record
    [Documentation]    The stop record of ONE committed publication (independent firmware audit, 19 Dec spot-check, finding H2). The firmware writes the motion record in the middle of its pass, with the
    ...    commit marker (the word generation) odd while it writes and even when it is done; this test reads the record while the CPU is paused, and a pause can fall inside the writing, so that the state
    ...    word is new and the time words are old (the "confirmation 0 with the supervisor disabled" of the Release images). The words are therefore taken between two readings of the marker: when the marker
    ...    is odd or has changed the virtual time advances by half a millisecond (the firmware finishes the writing) and the words are read again. The 64-bit times are returned under their base names,
    ...    the stop episode is one number. A drive that never answers is not waited for here: the caller compares what a committed record says, a time of 0 included.
    @{words}=    Create List    sup_state    stop_episode    stop_cause    stop_type    stop_confirm_block    disable_confirm_block    last_cw    quick_stops_sent    controlwords_sent
    @{times}=    Create List    stop_us    first_frame_us    stop_cw_us    stop_bus_us    confirm_us    disable_cw_us    disable_bus_us    disable_confirm_us
    FOR    ${attempt}    IN RANGE    200
        ${g1}=    Motion Record    generation
        IF    ${g1} % 2 == 1
            Run For    0.0005
            CONTINUE
        END
        ${rec}=    Create Dictionary    generation=${g1}
        FOR    ${name}    IN    @{words}
            ${value}=    Motion Record    ${name}
            Set To Dictionary    ${rec}    ${name}=${value}
        END
        FOR    ${name}    IN    @{times}
            ${value}=    Motion Time    ${name}
            Set To Dictionary    ${rec}    ${name}=${value}
        END
        ${g2}=    Motion Record    generation
        IF    ${g1} == ${g2}
            RETURN    ${rec}
        END
        Run For    0.0005
    END
    Fail    no committed motion record in 200 attempts (the generation word kept changing or stayed odd)

Motion Record Should Be
    [Arguments]    ${field}    ${expected}
    ${value}=    Motion Record    ${field}
    Should Be Equal As Integers    ${value}    ${expected}    board_motion_record.${field}

Host Write
    [Documentation]    A word of the host interface (the symbol board_host_if), by offset: what the micro-ROS adapter of step 2.4 will do.
    [Arguments]    ${offset}    ${value}
    Execute Command    sysbus WriteDoubleWord ${{ ${BOARD['symbols']['board_host_if']['address']} + ${offset} }} ${value}

Host Bump
    [Arguments]    ${offset}
    ${address}=    Evaluate    ${BOARD['symbols']['board_host_if']['address']} + ${offset}
    ${value}=    Read Word    ${address}
    Execute Command    sysbus WriteDoubleWord ${address} ${{ (${value} + 1) & 0xFFFFFFFF }}

Host Set Twist
    [Documentation]    The payload of /cmd_vel; the sequence counter is not touched (Host Run does that, once per step).
    [Arguments]    ${linear}    ${angular}
    ${words}=    Evaluate    list(struct.unpack('<II', struct.pack('<ff', ${linear}, ${angular})))    modules=struct
    Host Write    0    ${words}[0]
    Host Write    4    ${words}[1]

Host Run
    [Documentation]    Runs virtual time in steps of HOST_STEP; at each step the host bumps its heartbeat counter and the /cmd_vel counter (each only when asked to).
    [Arguments]    ${seconds}    ${heartbeat}=${True}    ${command}=${True}
    ${steps}=    Evaluate    int(round(${seconds} / ${HOST_STEP}))
    FOR    ${step}    IN RANGE    ${steps}
        IF    ${heartbeat}
            Host Bump    ${HOST_HB_AT}
        END
        IF    ${command}
            Host Bump    ${HOST_CMD_AT}
        END
        Run For    ${HOST_STEP}
    END

Host Run Until
    [Documentation]    Host Run in single steps until a word of the motion record has the value; fails after the limit. Returns the virtual seconds used.
    [Arguments]    ${field}    ${value}    ${limit}    ${heartbeat}=${True}    ${command}=${True}
    ${steps}=    Evaluate    int(round(${limit} / ${HOST_STEP}))
    FOR    ${step}    IN RANGE    ${steps}
        ${now}=    Motion Record    ${field}
        IF    ${now} == ${value}
            RETURN    ${{ ${step} * ${HOST_STEP} }}
        END
        Host Run    ${HOST_STEP}    ${heartbeat}    ${command}
    END
    ${now}=    Motion Record    ${field}
    Should Be Equal As Integers    ${now}    ${value}    board_motion_record.${field} did not reach the value within ${limit} s
    RETURN    ${limit}

Require Motion Image
    Skip If    ${BOARD['zlac_rulings_approved']} == 0 or ${BOARD['bringup_test_values']} == 0    this image was not built with the motion test settings and the rulings approved

Boot To Motion Ready
    [Documentation]    Boot, drive configured and disabled, Y32 closed and settled, the host alive (heartbeat and a zero /cmd_vel), no enable request yet.
    Require Motion Image
    Drive Y32 Contacts    closed
    Boot To Configured
    Host Set Twist    0.0    0.0
    Host Run    0.1

Enable The Drive
    [Documentation]    Boot To Motion Ready, one enable request, then until the supervisor is enabled. Returns the virtual seconds the enable took.
    Boot To Motion Ready
    Host Bump    ${HOST_ENABLE_AT}
    ${used}=    Host Run Until    sup_state    ${SUP_ENABLED}    1.0
    RETURN    ${used}

Master Frames
    [Documentation]    The frames the master sent, from the model's log: (virtual microseconds of the receipt, identifier, data in hex), the SDO read requests of the poll left out.
    ${log}=    Execute Command    zlac MasterLog
    ${frames}=    Evaluate    [(int(t), int(i, 16), d) for t, i, d in re.findall(r'([0-9]+):([0-9A-F]+):([0-9A-F]*);', $log)]    modules=re
    RETURN    ${frames}

Controlwords Sent
    [Documentation]    The controlwords of the master frames, in order (SDO download of 6040h, identifier 0x601).
    [Arguments]    ${frames}
    ${words}=    Evaluate    [int(d[10:12] + d[8:10], 16) for t, i, d in $frames if i == 0x601 and d[:8] == '2B406000']
    RETURN    ${words}

Wheel Rpm For
    [Documentation]    The velocity targets (r/min, the sign of each wheel's mounting included) that a body twist gives: v +- w * track / 2 at the wheel rim, / radius, x 60 / 2 pi.
    [Arguments]    ${linear}    ${angular}
    ${radius}=    Evaluate    ${BOARD['wheel_radius_um']} * 1e-6
    ${track}=    Evaluate    ${BOARD['track_um']} * 1e-6
    ${left}=    Evaluate    (${linear} - ${angular} * ${track} / 2) / ${radius} * 60 / (2 * math.pi) * ${BOARD['wheel_left_sign']}    modules=math
    ${right}=    Evaluate    (${linear} + ${angular} * ${track} / 2) / ${radius} * 60 / (2 * math.pi) * ${BOARD['wheel_right_sign']}    modules=math
    RETURN    ${left}    ${right}

Body Speed From Targets
    [Documentation]    The forward speed (m/s) of the body that the velocity targets in the model stand for (the mounting signs undone).
    ${left}=    Zlac Signed Speed    TargetLeft
    ${right}=    Zlac Signed Speed    TargetRight
    ${radius}=    Evaluate    ${BOARD['wheel_radius_um']} * 1e-6
    ${v}=    Evaluate    (${left} * ${BOARD['wheel_left_sign']} + ${right} * ${BOARD['wheel_right_sign']}) / 2 * 2 * math.pi / 60 * ${radius}    modules=math
    RETURN    ${v}

Apply Stop Trigger
    [Documentation]    The cause of a stop, by name (the host triggers are the absence of a counter and are made by Host Run).
    [Arguments]    ${trigger}
    IF    '${trigger}' == 'y32'
        Drive Y32 Contacts    open
    ELSE IF    '${trigger}' == 'zlac_heartbeat'
        Execute Command    zlac HeartbeatOff true
    ELSE IF    '${trigger}' == 'drive_fault'
        Execute Command    zlac InjectFault 0x4
    ELSE IF    '${trigger}' == 'readback'
        Execute Command    zlac SetObject 0x2030 7 5
    ELSE IF    '${trigger}' == 'power_loss'
        Execute Command    zlac PowerCycle
    ELSE IF    '${trigger}' == 'permit_denied'
        Execute Command    sysbus WriteDoubleWord ${BOARD['symbols']['board_motion_permit_deny_mask']['address']} 1
    ELSE IF    '${trigger}' == 'battery'
        Set Battery    22000
    END

Remove Stop Trigger
    [Arguments]    ${trigger}
    IF    '${trigger}' == 'y32'
        Drive Y32 Contacts    closed
    ELSE IF    '${trigger}' == 'zlac_heartbeat'
        Execute Command    zlac HeartbeatOff false
    ELSE IF    '${trigger}' == 'readback'
        Execute Command    zlac SetObject 0x2030 7 0
    ELSE IF    '${trigger}' == 'permit_denied'
        Execute Command    sysbus WriteDoubleWord ${BOARD['symbols']['board_motion_permit_deny_mask']['address']} 0
    ELSE IF    '${trigger}' == 'battery'
        Set Battery Ok
        ${recovered}=    Host Run Until    battery_inhibit    0    5.0
        Log To Console    battery: the inhibit of FW-6 ended ${recovered} s after the recovery of the battery (the BMS answers once per poll period and FW-6 needs the recovery point)
    END

A Stop Stays A Stop
    [Documentation]    The whole life of one stop: the drive is enabled and moving at 0.2 m/s; the cause happens; the supervisor ends disabled with that cause, the drive is no longer in operation
    ...    enabled and the brake output is off, and no non-zero velocity frame follows the first frame of an immediate stop. Then the cause is removed and the host goes on
    ...    (heartbeat, fresh commands, the same enable counter) for a second: nothing re-enables. A NEW enable request then enables again, or is refused with the reason.
    [Arguments]    ${trigger}    ${cause}    ${kind}    ${enables_again}    ${reject_bit}    ${max_ms}
    Create Board
    Log To Console    stop test: ${trigger}
    ${used}=    Enable The Drive
    Host Set Twist    0.2    0.0
    Host Run    1.0
    ${state}=    Zlac Value    Cia402State
    Should Be Equal As Integers    ${state}    4
    Zlac Value Should Be    BrakeReleased    1
    Execute Command    zlac ClearMasterLog
    ${t0}=    Zlac Value    NowUs
    Apply Stop Trigger    ${trigger}
    IF    '${kind}' == 'controlled'
        ${hb}=    Evaluate    '${trigger}' != 'host_heartbeat'
        ${cmd}=    Evaluate    '${trigger}' != 'cmd_vel_stale'
        ${seen}=    Host Run Until    sup_state    ${SUP_STOPPING}    ${{ ${max_ms} / 1000.0 + 1.0 }}    heartbeat=${hb}    command=${cmd}
        Log To Console    ${trigger}: quick stop seen ${seen} s after the cause
        Motion Record Should Be    stop_type    ${STOP_TYPE_QUICK}
        Host Run    0.1    heartbeat=${hb}    command=${cmd}
        Zlac Value Should Be    Cia402State    ${CIA_QUICK_STOP}
        Zlac Value Should Be    BrakeReleased    0
        ${qs_sent}=    Motion Record    quick_stops_sent
        Should Be True    ${qs_sent} >= 1    the quick-stop controlword was not sent
        Motion Record Should Be    sup_state    ${SUP_STOPPING}
        ${ramp}=    Host Run Until    sup_state    ${SUP_DISABLED}    3.0    heartbeat=${hb}    command=${cmd}
        Log To Console    ${trigger}: disabled ${ramp} s later (after the standstill: both wheels below the threshold for the hold time)
        Should Be True    ${ramp} >= 0.3    the supervisor disabled the drive before the standstill hold of base_stopped (${ramp} s)
    ELSE IF    '${kind}' == 'unconfirmed'
        Host Run    1.5
    ELSE
        ${seen}=    Host Run Until    sup_state    ${SUP_DISABLED}    3.0
        Motion Record Should Be    stop_type    ${STOP_TYPE_DISABLE}
    END
    Run For    0.1    # the confirmation is the receipt time of a statusword that comes after the transmission (every 20 ms): it is not there in the pass that disables
    Motion Record Should Be    stop_cause    ${cause}
    Motion Record Should Be    stop_first_cause    ${cause}
    IF    '${kind}' == 'unconfirmed'
        Unconfirmed Stop Stays Disabling    ${reject_bit}
        RETURN
    END
    ${state}=    Zlac Value    Cia402State
    Should Be True    ${state} != 4    the drive is still in operation enabled
    Zlac Value Should Be    BrakeReleased    0
    ${frames}=    Master Frames
    ${first_cw}=    Set Variable If    '${kind}' == 'controlled'    2B40600002000000    2B40600000000000
    ${first}=    Evaluate    next((f for f in $frames if f[1] == 0x601 and f[2] == '${first_cw}'), None)
    Should Not Be Equal    ${first}    ${None}    the first controlword of the stop (${first_cw}) was not sent
    ${latency}=    Evaluate    (${first}[0] - ${t0}) / 1000.0
    Log To Console    ${trigger}: the first frame of the stop (${first_cw}: 0x0002 quick stop, 0x0000 disable voltage) ${latency} ms after the cause (limit of this test ${max_ms} ms)
    Should Be True    ${latency} <= ${max_ms}    the first frame of the stop came ${latency} ms after the cause
    IF    '${kind}' != 'unconfirmed'
        ${late}=    Evaluate    (lambda fr, t: [f for f in fr if f[0] > t and f[1] == 0x301 and f[2] != '0000000000000000'])($frames, $first[0])
        Should Be Empty    ${late}    a velocity target followed the first frame of the stop
    END
    # The stop in four times (finding H2, independent firmware audit, 19 Dec spot-check), all from ONE committed record of ONE episode: the decision, the enqueue of the first frame and of the controlword,
    # the transmission of THAT controlword as the controller reported it (a poll: an upper bound) and the confirmation, the RECEIPT time of a statusword that came after the transmission and shows the state the
    # command causes. A fault that is the cause of the stop is never a confirmation: the drive was already in it.
    ${rec}=    Committed Stop Record
    ${decision}=    Set Variable    ${rec}[stop_us]
    ${req}=    Set Variable    ${rec}[first_frame_us]
    ${cwq}=    Set Variable    ${rec}[stop_cw_us]
    ${bus}=    Set Variable    ${rec}[stop_bus_us]
    ${conf}=    Set Variable    ${rec}[confirm_us]
    ${why}=    Set Variable    episode ${rec}[stop_episode], decision ${decision}, request ${req}, controlword enqueue ${cwq}, bus ${bus}, confirmation ${conf}, block ${rec}[stop_confirm_block], disable enqueue ${rec}[disable_cw_us] bus ${rec}[disable_bus_us] confirmation ${rec}[disable_confirm_us] block ${rec}[disable_confirm_block], cause ${rec}[stop_cause], last controlword ${rec}[last_cw], controlwords sent ${rec}[controlwords_sent], supervisor state ${rec}[sup_state]
    Should Be True    ${rec}[stop_episode] >= 1 and ${decision} > 0 and ${req} >= ${decision}    the decision and the request of the stop are not in order: ${why}
    Should Be True    ${cwq} >= ${req}    the controlword was enqueued before the first frame: ${why}
    IF    '${trigger}' == 'drive_fault'
        Should Be Equal As Integers    ${conf}    0    the drive was already in a fault: its statusword is not the answer to the stop: ${why}
        Should Be True    ${rec}[stop_confirm_block] != 0    the record does not say why the confirmation is unset: ${why}
        Log To Console    ${trigger}: request ${req} us, no confirmation (the fault was the cause), block ${rec}[stop_confirm_block]
    ELSE
        Should Be True    ${bus} >= ${cwq}    the bus time (${bus}) is before the enqueue of the controlword (${cwq}): ${why}
        Should Be True    ${bus} - ${cwq} < 20000    the controller transmitted the controlword ${{ ${bus} - ${cwq} }} us after the enqueue: ${why}
        Should Be True    ${conf} > ${bus}    the confirmation by the drive (${conf}) is not after the transmission (${bus}): ${why}
        Should Be True    ${conf} - ${req} < 500000    the drive confirmed the stop ${{ ${conf} - ${req} }} us after the request: ${why}
        Should Be Equal As Integers    ${rec}[stop_confirm_block]    0    ${why}
        IF    '${kind}' == 'controlled'
            # the quick stop and the final disable are two milestones with two times
            Should Be True    ${rec}[disable_cw_us] > ${conf} and ${rec}[disable_bus_us] >= ${rec}[disable_cw_us] and ${rec}[disable_confirm_us] > ${rec}[disable_bus_us]    the final disable is not in order after the quick stop: ${why}
        ELSE
            Should Be Equal As Integers    ${rec}[disable_confirm_us]    ${conf}    an immediate stop is one controlword: ${why}
        END
        Log To Console    ${trigger}: request ${req} us, enqueue +${{ ${cwq} - ${req} }} us, bus +${{ ${bus} - ${cwq} }} us, drive confirmation +${{ ${conf} - ${bus} }} us after the bus time
    END
    ${tx_cancel_lost}=    Can Tx Record    cancel_lost_race
    Should Be Equal As Integers    ${tx_cancel_lost}    0    a velocity target went out although its cancellation had been requested
    ${tx_refused_full}=    Can Tx Record    refused_full
    Should Be Equal As Integers    ${tx_refused_full}    0    a stop frame found no element in the transmit FIFO
    ${nonzero}=    Zlac Value    RpdoNonZeroFrames
    ${writes}=    Zlac Value    ControlwordWrites
    ${accepted}=    Motion Record    enables_accepted
    Remove Stop Trigger    ${trigger}
    Host Set Twist    0.2    0.0
    Host Run    1.0
    Motion Record Should Be    sup_state    ${SUP_DISABLED}
    Motion Record Should Be    enables_accepted    ${accepted}
    Zlac Value Should Be    RpdoNonZeroFrames    ${nonzero}
    ${state}=    Zlac Value    Cia402State
    Should Be True    ${state} != 4    the drive was enabled again without a request
    ${rejected}=    Motion Record    enables_rejected
    Host Bump    ${HOST_ENABLE_AT}
    IF    ${enables_again}
        ${enabled}=    Run Keyword And Return Status    Host Run Until    sup_state    ${SUP_ENABLED}    1.0
        IF    not ${enabled}
            ${why}=    Motion Record    last_reject
            ${inhibit}=    Motion Record    battery_inhibit
            ${bms}=    Symbol Address    board_bms_record
            ${fw6}=    Read Word    ${{ ${bms} + $BOARD['bms_record']['fw6_faults'] }}
            Fail    the fresh request after the stop of ${trigger} did not enable: last_reject ${why}, battery_inhibit ${inhibit}, fw6_faults ${fw6}
        END
        Motion Record Should Be    enables_accepted    ${{ ${accepted} + 1 }}
        Zlac Value Should Be    BrakeReleased    1
    ELSE
        Host Run    0.3
        Motion Record Should Be    sup_state    ${SUP_DISABLED}
        Motion Record Should Be    enables_rejected    ${{ ${rejected} + 1 }}
        ${reject}=    Motion Record    last_reject
        Should Be True    (${reject} & ${reject_bit}) == ${reject_bit}    the request was refused for ${reject}, not for ${reject_bit}
        ${state}=    Zlac Value    Cia402State
        Should Be True    ${state} != 4
    END

Unconfirmed Stop Stays Disabling
    [Documentation]    A drive that has gone away cannot confirm the disable by its statusword: the supervisor stays in "disabling", repeats the disable controlword, sends no
    ...    target, and refuses a new request (the last disable is not confirmed, the drive path is not configured).
    [Arguments]    ${reject_bit}
    Motion Record Should Be    sup_state    ${SUP_DISABLING}
    # No answer from the drive: the confirmation stays unset in a committed record (it is not waited for, and it is not made up).
    ${rec}=    Committed Stop Record
    Should Be Equal As Integers    ${rec}[confirm_us]    0    a drive that never answered confirmed the stop: episode ${rec}[stop_episode], block ${rec}[stop_confirm_block]
    Should Be Equal As Integers    ${rec}[disable_confirm_us]    0
    ${repeated}=    Motion Record    disables_repeated
    Should Be True    ${repeated} >= 5    the disable was not repeated (${repeated})
    Zlac Value Should Be    BrakeReleased    0
    ${before}=    Zlac Value    RpdoNonZeroFrames
    Host Bump    ${HOST_ENABLE_AT}
    Host Run    0.5
    Motion Record Should Be    sup_state    ${SUP_DISABLING}
    Motion Record Should Be    enables_accepted    1
    ${reject}=    Motion Record    last_reject
    Should Be Equal As Integers    ${reject}    ${reject_bit}
    Zlac Value Should Be    RpdoNonZeroFrames    ${before}

Zlac Value Should Be
    [Arguments]    ${name}    ${expected}
    ${value}=    Zlac Value    ${name}
    Should Be Equal As Integers    ${value}    ${expected}    zlac ${name}

A Missing Condition Refuses The Enable
    [Documentation]    Everything is true but one thing: the enable request is refused with that reason in the record, nothing is sent to the drive, and when the missing
    ...    thing comes back the request does not wait: the drive stays disabled until a new request.
    [Arguments]    ${missing}    ${reject_bit}
    Create Board
    Boot To Motion Ready
    ${hb}=    Evaluate    '${missing}' != 'host_heartbeat'
    ${cmd}=    Evaluate    '${missing}' != 'command'
    IF    '${missing}' == 'host_heartbeat'
        Host Run    0.7    heartbeat=${False}
    ELSE IF    '${missing}' == 'command'
        Host Run    0.4    command=${False}
    ELSE IF    '${missing}' == 'y32'
        Drive Y32 Contacts    open
        Host Run    0.1
    END
    Host Bump    ${HOST_ENABLE_AT}
    Host Run    0.2    heartbeat=${hb}    command=${cmd}
    Motion Record Should Be    sup_state    ${SUP_DISABLED}
    Motion Record Should Be    enables_rejected    1
    Motion Record Should Be    enables_accepted    0
    ${reject}=    Motion Record    last_reject
    Should Be True    (${reject} & ${reject_bit}) == ${reject_bit}    refused for ${reject}, not for ${reject_bit}
    Motion Record Should Be    controlwords_sent    0
    Zlac Value Should Be    ControlwordWrites    0
    IF    '${missing}' == 'y32'
        Drive Y32 Contacts    closed
    END
    Host Run    1.0
    Motion Record Should Be    sup_state    ${SUP_DISABLED}
    Motion Record Should Be    enables_accepted    0
    Zlac Value Should Be    ControlwordWrites    0
    Zlac Value Should Be    RpdoNonZeroFrames    0

Expected Rpm Should Be Sent
    [Arguments]    ${linear}    ${angular}
    ${left}    ${right}=    Wheel Rpm For    ${linear}    ${angular}
    ${got_left}=    Zlac Signed Speed    TargetLeft
    ${got_right}=    Zlac Signed Speed    TargetRight
    Should Be True    abs(${got_left} - ${left}) <= 1.0    left: the drive got ${got_left} r/min, expected ${left}
    Should Be True    abs(${got_right} - ${right}) <= 1.0    right: the drive got ${got_right} r/min, expected ${right}

Odometry From The Drive Counts
    [Documentation]    The pose that the firmware reports against the pose that the position counters of the model give (6064h, the mounting signs undone), with the wheel
    ...    radius, the track and the counts per revolution of the build. Both are read when the drive has stopped, so the sample age does not matter.
    ${radius}=    Evaluate    ${BOARD['wheel_radius_um']} * 1e-6
    ${track}=    Evaluate    ${BOARD['track_um']} * 1e-6
    ${counts}=    Set Variable    ${BOARD['encoder_counts_per_rev']}
    ${l}=    Zlac Signed Object    0x6064    1
    ${r}=    Zlac Signed Object    0x6064    2
    ${dl}=    Evaluate    ${l} * ${BOARD['wheel_left_sign']} * 2 * math.pi * ${radius} / ${counts}    modules=math
    ${dr}=    Evaluate    ${r} * ${BOARD['wheel_right_sign']} * 2 * math.pi * ${radius} / ${counts}    modules=math
    RETURN    ${dl}    ${dr}

Zlac Signed Object
    [Arguments]    ${index}    ${sub}
    ${raw}=    Zlac Object    ${index}    ${sub}
    ${value}=    Evaluate    ${raw} - (1 << 32) if ${raw} >= (1 << 31) else ${raw}
    RETURN    ${value}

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

Only FDCAN1, The BMS Query And The Lift Link Are Active At Boot
    [Documentation]    A hub on each of the three FDCAN buses, a monitor on each hub. FDCAN3 (the lift bus, Phase 3) is started and carries only the
    ...    frames of the lift link (the node model of CTL-017 silenced: heartbeat 0x701 and permit 0x410, never a lift command or an SDO). FDCAN2 is the Daly BMS bus: the only frame the firmware sends
    ...    on it is the query 0x0400FF80 (the model of the BMS counts every frame it receives, and every one is that query), and every frame
    ...    the firmware sent is on the bus (the monitor count equals the firmware's own transmit counter). FDCAN1 is the ZLAC8015D bus: the
    ...    only frames on it are SDO upload requests (command 0x40) to node 1 (identifier 0x601), the boot read of the pinned objects, and
    ...    every frame the firmware sent is on the bus. A frame sent by another node is counted (control), so silence is not a monitor that
    ...    sees nothing. The ZLAC and BMS models are silenced here: this test is about what the firmware sends.
    Execute Command    zlac Silence true
    Execute Command    daly Silence true
    Execute Command    ctl017 Silence true
    Run To Main Loop
    Run For    1.0
    ${sent2}=    Can2 Stat    tx_ok
    ${seen2}=    Monitor Number    can2mon FrameCount
    ${queries}=    Daly Value    QueriesReceived
    Should Be True    ${sent2} >= 1    FDCAN2 sent nothing: the BMS poll did not start
    Should Be Equal As Integers    ${seen2}    ${sent2}    the monitor and the firmware disagree on the frames of FDCAN2
    Should Be Equal As Integers    ${queries}    ${sent2}    a frame of FDCAN2 was not the query
    Daly Value Should Be    OtherFramesReceived    0
    Daly Value Should Be    MalformedQueries    0
    Lift Bus Carries Only The Link Frames    ${False}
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
    Lift Bus Carries Only The Link Frames    ${False}    # the frame sent on bus 2 did not reach bus 3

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
    ...    controlword and no store (2010h) was ever attempted, and the enable is refused for the reasons of the record (rulings
    ...    open in an image built without them approved, not configured, a fault). The ZLAC model is silenced (a drive that is off).
    Execute Command    zlac Silence true
    Run To Main Loop
    Run Until Drive State    ${STATE_FAULT}    10.0
    Drive Record Should Be    fault    ${FAULT_SDO_TIMEOUT}
    Drive Record Should Be    fault_first    ${FAULT_SDO_TIMEOUT}
    ${bad}=    Drive Record    first_bad
    Should Be True    ${bad} != 0    the fault names no object
    Drive Record Should Be    enable_refused    ${{ (0 if ${BOARD['zlac_rulings_approved']} else 1) | 0x06 }}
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
    ...    drive stays in CiA 402 "switch on disabled"; FDCAN2 carries only the BMS query and its replies and FDCAN3 only the lift link's frames.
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
    # Configured and no fault: the only reason left is that the rulings are open (bit 0), in an image that was not built with them approved.
    Drive Record Should Be    enable_refused    ${{ 0 if ${BOARD['zlac_rulings_approved']} else 1 }}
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
    FOR    ${counter}    IN    Writes2010    ControlwordWrites    RpdoNonZeroFrames    SdoAborts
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
    Daly Value Should Be    OtherFramesReceived    0
    Daly Value Should Be    MalformedQueries    0
    ${queries}=    Daly Value    QueriesReceived
    ${replies}=    Daly Value    FramesSent
    ${seen2}=    Monitor Number    can2mon FrameCount
    Should Be Equal As Integers    ${seen2}    ${{ ${queries} + ${replies} }}    FDCAN2 carries frames that are neither the query nor a reply of the BMS
    Lift Bus Carries Only The Link Frames    ${True}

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
    ...    receives about 200 read requests, never more than 100 per second, and the boot still reaches configured. The window is TWO FIRMWARE SECONDS: on the 25 MHz image Renode ignores
    ...    FRACN and a firmware second lasts 1.024 virtual seconds (Time Scale Of The Model), so the window is 2.048 virtual seconds there; counted over 2.0 virtual seconds the same
    ...    poll gave 189 to 195 and the lower bound of 190 was hit by the phase of the window (the same correction as the bus-load test, independent firmware audit, 19 Dec spot-check).
    Boot To Configured
    Run For    0.5
    ${scale}=    Time Scale Of The Model
    ${window}=    Evaluate    2.0 * ${scale}
    ${before}=    Zlac Value    SdoReads
    Run For    ${window}
    ${after}=    Zlac Value    SdoReads
    ${reads}=    Evaluate    ${after} - ${before}
    Log To Console    read-back requests in 2 firmware s (${window} virtual s): ${reads}
    Should Be True    190 <= ${reads} <= 202    ${reads} read requests in 2 firmware s (${window} virtual s)
    Drive Record Should Be    fault    0
    Drive Record Should Be    readback    2

The Bus Load Of The Whole Drive Path Is Counted
    [Documentation]    Every frame on CAN1 in two seconds of virtual time after the boot, by kind: the read-back requests and their answers (paced at 10 ms), the velocity frame of the drive
    ...    control (zero targets here, every 20 ms), the three feedback PDOs and the heartbeat. The load is computed with the length of each frame at 500 kbit/s without stuffing (47 + 8n bits) and
    ...    with the worst-case stuffing (47 + 8n + floor((34 + 8n - 1) / 4), Davis et al., Real-Time Systems 35, 2007); the monitor's own count must equal the sum of the kinds.
    Boot To Configured
    Run For    0.5
    # The window is TWO FIRMWARE SECONDS (independent firmware audit, 19 Dec spot-check): on the 25 MHz image Renode ignores FRACN, so that is 2.048 virtual seconds there and 2.0 everywhere else.
    ${scale}=    Time Scale Of The Model
    ${window}=    Evaluate    2.0 * ${scale}
    # TODO(Evans): the agreed control deadline for the velocity frame. None is written down in the repository (the period of 20 ms is a setting, OAMR_CONTROL_PERIOD_MS; the drive's own communication-loss
    # watchdog, object 2000h, is 200 to 300 ms). The default here is TWO control periods: one late tick is tolerated, two missed ones are not.
    ${CONTROL_DEADLINE_MS}=    Evaluate    2 * ${BOARD['control_period_ms']}
    Execute Command    zlac ClearMasterLog
    ${t_start}=    Virtual Time
    ${reads0}=    Zlac Value    SdoReads
    ${writes0}=    Zlac Value    SdoWrites
    ${recv0}=    Zlac Value    FramesReceived
    ${tpdo0}=    Zlac Value    TpdoFrames
    ${hb0}=    Zlac Value    HeartbeatsSent
    ${sent0}=    Zlac Value    FramesSent
    ${mon0}=    Monitor Number    can1mon FrameCount
    Run For    ${window}
    ${t_end}=    Virtual Time
    ${reads}=    Zlac Value    SdoReads
    ${writes}=    Zlac Value    SdoWrites
    ${recv}=    Zlac Value    FramesReceived
    ${tpdo}=    Zlac Value    TpdoFrames
    ${hb}=    Zlac Value    HeartbeatsSent
    ${sent}=    Zlac Value    FramesSent
    ${mon}=    Monitor Number    can1mon FrameCount
    ${n_read}=    Evaluate    ${reads} - ${reads0}
    ${n_write}=    Evaluate    ${writes} - ${writes0}
    # The velocity frames in the log of the master (the model's own record of every frame it received): the count that the load and the assertions use is this DIRECT one (independent firmware audit,
    # 19 Dec round-4 spot-check, "Bus-load test precision"). What the model received minus its SDO count is kept as a second figure of the same thing, to be reported, not asserted.
    ${frames}=    Master Frames
    ${stamps}=    Evaluate    [t for t, i, d in $frames if i == 0x301]
    ${n_rpdo}=    Evaluate    len($stamps)
    ${n_rpdo_inferred}=    Evaluate    (${recv} - ${recv0}) - ${n_read} - ${n_write}
    ${n_tpdo}=    Evaluate    ${tpdo} - ${tpdo0}
    ${n_hb}=    Evaluate    ${hb} - ${hb0}
    ${n_all}=    Evaluate    ${mon} - ${mon0}
    ${lo}=    Evaluate    (${n_read} * 2 + ${n_rpdo}) * 111 + ${n_tpdo} * (111 * 2 + 63) / 3 + ${n_hb} * 55
    ${hi}=    Evaluate    (${n_read} * 2 + ${n_rpdo}) * 135 + ${n_tpdo} * (135 * 2 + 75) / 3 + ${n_hb} * 65
    ${lo_pct}=    Evaluate    ${lo} / ${window} / 500000 * 100
    ${hi_pct}=    Evaluate    ${hi} / ${window} / 500000 * 100
    ${gaps_ms}=    Evaluate    [(b - a) / 1000.0 / ${scale} for a, b in zip($stamps, $stamps[1:])]
    ${gap_max}=    Evaluate    max($gaps_ms + [0.0])
    Log To Console    CAN1 in ${window} virtual s (2 firmware s): ${n_read} reads with answers, ${n_rpdo} velocity frames (the model's received count minus SDO: ${n_rpdo_inferred}), ${n_tpdo} feedback PDOs, ${n_hb} heartbeats, ${n_write} SDO writes, ${n_all} frames in all: ${lo_pct} to ${hi_pct} percent of 500 kbit/s
    Should Be True    ${hi_pct} <= 11.0    the bus load is ${hi_pct} percent
    # The monitor reconciliation (every frame the monitor counted is one of the kinds) uses the model's own received count; the direct log can hold one frame fewer or more than that count at the edges
    # of the window (X3 image, CI run of 20 Dec: 99 in the log, 100 by the counter; the cause is not established), so the assertions on the velocity frames use the log and the reconciliation the counter.
    # The checks that are not arithmetic of this test are in tools/renode/busload_check.py (with its own unit tests): 95 to 105 velocity frames on the direct log, no SDO write in this steady-state row,
    # at least 90 frames logged, and every gap against the control deadline INCLUDING the two edges of the window (the first frame against the start, the last against the end).
    Evaluate    sys.path.insert(0, r'${REPO}/tools/renode')    modules=sys
    ${start_us}=    Evaluate    int(round(${t_start} * 1000000))
    ${end_us}=    Evaluate    int(round(${t_end} * 1000000))
    ${problems}=    Evaluate    __import__('busload_check').check_velocity_frames($stamps, ${start_us}, ${end_us}, ${scale}, ${CONTROL_DEADLINE_MS}, ${n_write}) + __import__('busload_check').reconcile(${n_all}, ${n_read}, ${n_rpdo_inferred}, ${n_tpdo}, ${n_hb}, ${n_write})
    Log To Console    velocity frames: ${n_rpdo} in the log, the longest gap ${gap_max} firmware ms (control deadline ${CONTROL_DEADLINE_MS} ms), window ${start_us} to ${end_us} us: problems ${problems}
    Should Be Empty    ${problems}    the velocity frames of the window: ${problems}

The ZLAC Model Follows CiA 402 And The Velocity PDO
    [Documentation]    A check of the model itself (part B depends on it), with the firmware's own traffic going on: the controlword steps of CiA 402
    ...    (shutdown 06h, switch on 07h, enable operation 0Fh) give "ready to switch on", "switched on" and "operation enabled" (statusword 0x37); the velocity RPDO
    ...    (0x301, left 100 and right -100 r/min, as mapped by the boot) ramps the feedback to the target at the model's ramp; quick stop brings it to 0; a drive fault
    ...    stops it and only a fault reset (80h) clears it. Nothing here is the firmware's doing: the velocity frames that the firmware sends (zero targets, every
    ...    20 ms) are not applied by the model in this test, and the controlwords are written to it directly; the firmware's supervisor is not enabled (no host).
    Boot To Configured
    Execute Command    zlac IgnoreMasterRpdo true
    ${rpdo_before}=    Zlac Value    Rpdo1Frames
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
    Should Be Equal As Integers    ${rpdo}    ${{ ${rpdo_before} + 1 }}    only the frame of the test is applied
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

The Motion Supervisor Starts Disabled And A Live Host Does Not Enable It
    [Documentation]    From boot the drive is disabled: no controlword (6040h) of any kind reaches the model, no non-zero velocity target, the brake output of the
    ...    drive (J3) is off, the CiA 402 state is "switch on disabled", the supervisor's cause is "boot". A host that is fully alive (heartbeat, fresh /cmd_vel,
    ...    Y32 closed) for two seconds changes nothing: the enable is an edge of the request counter, never a level.
    Drive Y32 Contacts    closed
    Boot To Configured
    Host Set Twist    0.2    0.0
    Host Run    2.0
    Motion Record Should Be    sup_state    ${SUP_DISABLED}
    Motion Record Should Be    stop_cause    ${STOP_BOOT}
    Motion Record Should Be    controlwords_sent    0
    Motion Record Should Be    enables_accepted    0
    Motion Record Should Be    enables_rejected    0
    Motion Record Should Be    permit    0
    Zlac Value Should Be    ControlwordWrites    0
    Zlac Value Should Be    RpdoNonZeroFrames    0
    Zlac Value Should Be    BrakeReleased    0
    Zlac Value Should Be    Cia402State    1
    ${frames}=    Master Frames
    ${words}=    Controlwords Sent    ${frames}
    Should Be Empty    ${words}
    ${zero_rpdo}=    Evaluate    len([f for f in $frames if f[1] == 0x301])
    Should Be True    ${zero_rpdo} > 50    the zero-target frames of the disabled drive path did not flow (${zero_rpdo})

The Enable Request Runs The CiA 402 Sequence
    [Documentation]    One request, all conditions true: the controlwords 0x06, 0x07 and 0x0F go out one after the other, each when the drive's statusword shows the state
    ...    the previous one gave (the model goes ready to switch on, switched on, operation enabled: statusword 0x37), the brake output of the drive is released
    ...    only then, and the first non-zero velocity frame comes after the last controlword. Nothing else is written to 6040h.
    Boot To Motion Ready
    Host Set Twist    0.1    0.0
    Execute Command    zlac ClearMasterLog
    Host Bump    ${HOST_ENABLE_AT}
    ${used}=    Host Run Until    sup_state    ${SUP_ENABLED}    1.0
    Log To Console    enabled ${used} s after the request
    Host Run    0.5
    Motion Record Should Be    enables_accepted    1
    Motion Record Should Be    enables_rejected    0
    Motion Record Should Be    stop_cause    0
    Zlac Value Should Be    Cia402State    4
    Zlac Value Should Be    Statusword    ${0x37}
    Zlac Value Should Be    BrakeReleased    1
    ${frames}=    Master Frames
    ${words}=    Controlwords Sent    ${frames}
    Should Be Equal    ${words}    ${{ [0x06, 0x07, 0x0F] }}
    ${last}=    Evaluate    max(n for n, f in enumerate($frames) if f[1] == 0x601 and f[2][:8] == '2B406000')
    ${moving}=    Evaluate    [n for n, f in enumerate($frames) if f[1] == 0x301 and f[2] != '0000000000000000']
    Should Not Be Empty    ${moving}    no velocity target was sent
    Should Be True    min(${moving}) > ${last}    a non-zero velocity frame came before the enable sequence was complete
    Expected Rpm Should Be Sent    0.1    0.0

A Command Gives The Velocity Frame And Is Clamped At The Ceiling
    [Documentation]    The velocity targets that the drive receives (60FFh:01 and :02, r/min) are the ones of the body twist with the build's wheel radius, track and mounting signs: straight,
    ...    a turn on the spot, and both together. A command above the speed ceiling (the setting, 0.3 m/s; the core's own constant is 0.5) gives the ceiling, and the record counts the clamp.
    ${used}=    Enable The Drive
    Host Set Twist    0.2    0.0
    Host Run    1.5
    Expected Rpm Should Be Sent    0.2    0.0
    Host Set Twist    0.0    0.5
    Host Run    1.5
    Expected Rpm Should Be Sent    0.0    0.5
    Host Set Twist    0.15    0.3
    Host Run    1.5
    Expected Rpm Should Be Sent    0.15    0.3
    ${clamped}=    Motion Record    clamped
    Host Set Twist    0.5    0.0
    Host Run    2.0
    ${ceiling}=    Evaluate    ${BOARD['max_linear_mmps']} / 1000.0
    Expected Rpm Should Be Sent    ${ceiling}    0.0
    ${after}=    Motion Record    clamped
    Should Be True    ${after} > ${clamped}    the clamp was not counted

The Deceleration Ramp Respects The Limit
    [Documentation]    From the ceiling to a stop at the deceleration setting (1.5 m/s2): the targets that the drive receives (r/min, so within the quantisation of one r/min per wheel)
    ...    fall by no more than the limit over any 0.1 s, and the ramp from 0.3 m/s takes about 0.2 s, never less. The speed is read from the model's targets every 20 ms.
    ${used}=    Enable The Drive
    ${ceiling}=    Evaluate    ${BOARD['max_linear_mmps']} / 1000.0
    ${decel}=    Evaluate    ${BOARD['linear_decel_mmps2']} / 1000.0
    Host Set Twist    ${ceiling}    0.0
    Host Run    2.0
    ${v0}=    Body Speed From Targets
    Should Be True    abs(${v0} - ${ceiling}) < 0.012    the drive is not at the ceiling: ${v0} m/s
    Host Set Twist    0.0    0.0
    ${speeds}=    Create List    ${v0}
    FOR    ${step}    IN RANGE    40
        Host Run    ${HOST_STEP}
        ${v}=    Body Speed From Targets
        Append To List    ${speeds}    ${v}
    END
    ${quantum}=    Evaluate    2 * 2 * math.pi / 60 * ${BOARD['wheel_radius_um']} * 1e-6    modules=math
    ${worst}=    Evaluate    (lambda sp, dt: max((sp[k] - sp[k + 5]) / (5 * dt) for k in range(len(sp) - 5)))($speeds, ${HOST_STEP})
    ${allowed}=    Evaluate    ${decel} * (5 * ${HOST_STEP} + ${HOST_STEP}) / (5 * ${HOST_STEP}) + ${quantum} / (5 * ${HOST_STEP})
    Log To Console    deceleration: worst 0.1 s window ${worst} m/s2, allowed ${allowed} (limit ${decel}, quantisation ${quantum} m/s)
    Should Be True    ${worst} <= ${allowed}    the targets fell faster than the limit: ${worst} m/s2
    ${stopped}=    Evaluate    (lambda sp, q, dt: min(k for k, v in enumerate(sp) if abs(v) < q) * dt)($speeds, ${quantum}, ${HOST_STEP})
    ${minimum}=    Evaluate    (${v0} - ${quantum}) / ${decel} - ${HOST_STEP}
    Log To Console    ramp from ${v0} m/s to a stop: ${stopped} s (at least ${minimum} s by the limit)
    Should Be True    ${stopped} >= ${minimum}    the ramp was shorter than the limit allows
    Should Be True    ${stopped} <= ${minimum} + 0.2    the ramp is much longer than the limit
    Motion Record Should Be    sup_state    ${SUP_ENABLED}

Straight Odometry Follows The Drive Feedback
    [Documentation]    The drive drives straight at 0.2 m/s for 2 s and stops: the pose of the firmware (x, y, yaw, distance, from the velocity and position feedback of the drive with the build's wheel
    ...    radius, track and counts per revolution) is the pose that the position counters of the model give, within two counts, and the distance is what the speed and the time say.
    ${used}=    Enable The Drive
    Host Set Twist    0.2    0.0
    Host Run    2.0
    Host Set Twist    0.0    0.0
    Host Run    1.0
    ${dl}    ${dr}=    Odometry From The Drive Counts
    ${count_m}=    Evaluate    2 * math.pi * ${BOARD['wheel_radius_um']} * 1e-6 / ${BOARD['encoder_counts_per_rev']}    modules=math
    ${x}=    Motion Signed    pose_x_um
    ${y}=    Motion Signed    pose_y_um
    ${yaw}=    Motion Signed    pose_yaw_urad
    ${dist}=    Motion Signed    distance_um
    Motion Record Should Be    odom_valid    1
    ${want_x}=    Evaluate    (${dl} + ${dr}) / 2 * 1e6
    Log To Console    straight: pose x ${x} um, y ${y} um, yaw ${yaw} urad, distance ${dist} um; counts give x ${want_x} um
    Should Be True    abs(${x} - ${want_x}) <= 2 * ${count_m} * 1e6    x differs from the counts by more than two counts
    Should Be True    abs(${y}) <= 2 * ${count_m} * 1e6
    Should Be True    abs(${yaw}) <= 3 * ${count_m} / (${BOARD['track_um']} * 1e-6) * 1e6
    Should Be True    abs(${dist} - ${x}) <= 2 * ${count_m} * 1e6
    ${plausible}=    Evaluate    0.2 * 2.0 * 1e6
    Should Be True    0.8 * ${plausible} < ${x} < 1.2 * ${plausible}    the distance (${x} um) is not what 0.2 m/s for 2 s gives

Turning Odometry Follows The Drive Feedback
    [Documentation]    A turn on the spot at 0.5 rad/s for 2 s: the yaw of the firmware is the yaw that the position counters of the model give ((right - left) / track), within three counts of the track
    ...    radius, and the position does not move.
    ${used}=    Enable The Drive
    Host Set Twist    0.0    0.5
    Host Run    2.0
    Host Set Twist    0.0    0.0
    Host Run    1.0
    ${dl}    ${dr}=    Odometry From The Drive Counts
    ${track}=    Evaluate    ${BOARD['track_um']} * 1e-6
    ${count_m}=    Evaluate    2 * math.pi * ${BOARD['wheel_radius_um']} * 1e-6 / ${BOARD['encoder_counts_per_rev']}    modules=math
    ${x}=    Motion Signed    pose_x_um
    ${y}=    Motion Signed    pose_y_um
    ${yaw}=    Motion Signed    pose_yaw_urad
    ${want_yaw}=    Evaluate    (${dr} - ${dl}) / ${track} * 1e6
    Log To Console    turn: yaw ${yaw} urad, counts give ${want_yaw} urad, position ${x}, ${y} um
    Should Be True    abs(${yaw} - ${want_yaw}) <= 3 * ${count_m} / ${track} * 1e6    the yaw differs from the counts
    Should Be True    0.8 * 1.0e6 < ${yaw} < 1.2 * 1.0e6    the yaw (${yaw} urad) is not what 0.5 rad/s for 2 s gives
    Should Be True    abs(${x}) <= 3 * ${count_m} * 1e6
    Should Be True    abs(${y}) <= 3 * ${count_m} * 1e6

Every Cause Of A Stop Stops The Drive And Nothing Re-Enables It
    [Documentation]    Y32, the ZLAC heartbeat, a drive fault, a read-back failure and a drive power loss stop at once (the disable controlword is the first frame, no non-zero target follows);
    ...    a stale /cmd_vel (200 ms), a lost host heartbeat (500 ms), a denied permit and the low-battery rule FW-6 stop with a QUICK STOP (owner, 18 Dec: the controlword 0x0002 is the
    ...    first frame, the drive brakes at its own deceleration, and at the standstill the disable voltage follows). After every one the drive stays disabled while the
    ...    host goes on, whatever the counters do; a new request enables again where the cause has gone, and is refused with its reason where it has not.
    [Template]    A Stop Stays A Stop
    y32               ${STOP_Y32}               immediate     ${True}     ${REJECT_Y32}    50
    zlac_heartbeat    ${STOP_ZLAC_HEARTBEAT}    immediate     ${True}     ${REJECT_ZLAC_HEARTBEAT}    330
    drive_fault       ${STOP_DRIVE_FAULT}       immediate     ${False}    ${REJECT_DRIVE_STATE}    60
    readback          ${STOP_READBACK}          immediate     ${True}     ${REJECT_READBACK}    800
    power_loss        ${STOP_ZLAC_HEARTBEAT}    unconfirmed   ${False}    ${REJECT_STOP_UNCONFIRMED}    400
    cmd_vel_stale     ${STOP_CMD_VEL_STALE}     controlled    ${True}     ${REJECT_NO_COMMAND}    500
    host_heartbeat    ${STOP_HOST_HEARTBEAT}    controlled    ${True}     ${REJECT_HOST_HEARTBEAT}    800
    permit_denied     ${STOP_PERMIT_DENIED}     controlled    ${True}     ${REJECT_PERMIT}    100
    battery           ${STOP_BATTERY}           controlled    ${True}     ${REJECT_BATTERY}    1500

An Enable Request Without Its Conditions Is Refused And Consumed
    [Template]    A Missing Condition Refuses The Enable
    host_heartbeat    ${REJECT_HOST_HEARTBEAT}
    command           ${REJECT_NO_COMMAND}
    y32               ${REJECT_Y32}

Y32 Open Gives The First Stop Frame Within The Budget
    [Documentation]    The measured time from the change of PC8 to the first frame of the stop sequence on CAN1, in the virtual time of the machine, debounce included (the debounce time
    ...    itself is 10 ms): the disable controlword (6040h = 0x0000 as an SDO download) as the model receives it, against the 50 ms of the owner. The drive is enabled and moving at
    ...    0.2 m/s. The change of PC8 is repeated at ten different instants, 1 ms apart, so that every phase of the main-loop pass against the change is covered: the figures are the best and the
    ...    worst of the ten. The CPU of the model runs 20 million instructions a second (stm32h723.resc); the real CPU executes the same code much faster, so the part of the time that is
    ...    the loop is conservative here (docs/bringup/h723-phase2-2b-evidence.md has the numbers). No velocity target follows the first frame.
    ${used}=    Enable The Drive
    ${stable_ms}=    Evaluate    ${BOARD['y32_stable_us']} / 1000.0
    @{latencies}=    Create List
    FOR    ${offset_ms}    IN    0    1    2    3    4    5    6    7    8    9
        IF    ${offset_ms} > 0
            Drive Y32 Contacts    closed
            Host Run    0.1
            Host Bump    ${HOST_ENABLE_AT}
            Host Run Until    sup_state    ${SUP_ENABLED}    1.0
        END
        Host Set Twist    0.2    0.0
        Host Run    0.5
        Execute Command    zlac ClearMasterLog
        Run For    ${{ ${offset_ms} / 1000.0 }}
        Drive Y32 Contacts    open
        ${t0}=    Zlac Value    NowUs
        Host Run Until    sup_state    ${SUP_DISABLED}    1.0
        Motion Record Should Be    stop_cause    ${STOP_Y32}
        ${frames}=    Master Frames
        ${first}=    Evaluate    (lambda fr, t: next((f for f in fr if f[0] >= t and f[1] == 0x601 and f[2] == '2B40600000000000'), None))($frames, $t0)
        Should Not Be Equal    ${first}    ${None}    no disable controlword followed the change of PC8
        ${latency_ms}=    Evaluate    (${first}[0] - ${t0}) / 1000.0
        Append To List    ${latencies}    ${latency_ms}
        ${late}=    Evaluate    (lambda fr, t: [f for f in fr if f[0] > t and f[1] == 0x301 and f[2] != '0000000000000000'])($frames, $first[0])
        Should Be Empty    ${late}    a velocity target followed the first frame of the stop
        ${state}=    Zlac Value    Cia402State
        Should Be True    ${state} != 4
    END
    ${best}=    Evaluate    min(${latencies})
    ${worst}=    Evaluate    max(${latencies})
    Log To Console    Y32 open: first stop frame ${best} ms to ${worst} ms after the change of PC8 over ten phases (debounce ${stable_ms} ms, budget ${BOARD['y32_stop_budget_ms']} ms): ${latencies}
    Should Be True    ${best} >= ${stable_ms}    the stop came before the debounce time: it is not debounced
    Should Be True    ${worst} <= ${BOARD['y32_stop_budget_ms']}    the first stop frame came ${worst} ms after the change of PC8

A Y32 That Closes Again Does Not Enable The Drive
    [Documentation]    After a Y32 stop the contacts close again and stay closed with a live host: the drive stays disabled. Only a new request enables.
    ${used}=    Enable The Drive
    Host Set Twist    0.2    0.0
    Host Run    0.5
    Drive Y32 Contacts    open
    Host Run Until    sup_state    ${SUP_DISABLED}    1.0
    Drive Y32 Contacts    closed
    Host Run    2.0
    Motion Record Should Be    sup_state    ${SUP_DISABLED}
    Motion Record Should Be    enables_accepted    1
    Zlac Value Should Be    Cia402State    1

An Open Y32 During The Enable Sequence Ends Disabled
    [Documentation]    Y32 opens in the middle of the enable (before the supervisor is enabled): the request is not completed, the supervisor ends disabled with the cause Y32.
    Boot To Motion Ready
    Host Set Twist    0.1    0.0
    Drive Y32 Contacts    open
    Host Run    0.02
    Host Bump    ${HOST_ENABLE_AT}
    Host Run    0.1
    Motion Record Should Be    sup_state    ${SUP_DISABLED}
    Motion Record Should Be    enables_accepted    0
    Zlac Value Should Be    ControlwordWrites    0

Rulings Not Approved Keep The Enable Refused
    [Documentation]    An image without the owner's rulings (OAMR_ZLAC_RULINGS_APPROVED is 0, the default): with everything else true the enable request is refused, for the rulings and nothing else when the
    ...    test settings are in the image (the build with the settings but without the rulings), or for the rulings and the unset settings in the default build; nothing is sent to the drive.
    Skip If    ${BOARD['zlac_rulings_approved']} != 0    this image was built with the rulings approved
    Drive Y32 Contacts    closed
    Boot To Configured
    Host Set Twist    0.2    0.0
    Host Run    0.2
    Host Bump    ${HOST_ENABLE_AT}
    Host Run    0.5
    Motion Record Should Be    sup_state    ${SUP_DISABLED}
    Motion Record Should Be    enables_rejected    1
    Motion Record Should Be    enables_accepted    0
    ${reject}=    Motion Record    last_reject
    ${expect}=    Evaluate    ${REJECT_RULINGS} | (0 if ${BOARD['bringup_test_values']} else ${REJECT_CONFIG})
    Should Be Equal As Integers    ${reject}    ${expect}    the request was refused for ${reject}
    Motion Record Should Be    controlwords_sent    0
    Zlac Value Should Be    ControlwordWrites    0
    Zlac Value Should Be    RpdoNonZeroFrames    0
    Zlac Value Should Be    BrakeReleased    0
    Host Run    1.0
    Motion Record Should Be    sup_state    ${SUP_DISABLED}

The Transmit Tracker Sees Every Frame Transmitted And Never Starves The Targets
    [Documentation]    Finding H2: with the drive enabled and moving for two seconds the tracker has accepted every velocity target (the room kept for the stop does not starve normal traffic), refused none,
    ...    seen the controller transmit (nearly) every frame it accepted, and no element finished without a flag. The Renode controller transmits at once, so no cancellation can win or lose here: that is the host
    ...    test with a delayed bus (test_can_tx_tracker) and the first power-up item 52.
    Enable The Drive
    Host Set Twist    0.2    0.0
    Host Run    2.0
    ${targets}=    Can Tx Record    sent_target
    Should Be True    ${targets} >= 50    only ${targets} velocity targets were accepted in two seconds
    Can Tx Record Should Be    refused_reserved    0
    Can Tx Record Should Be    refused_full    0
    Can Tx Record Should Be    errors    0
    Can Tx Record Should Be    unknown_completions    0
    Can Tx Record Should Be    reserve_target    6    # OAMR_CAN1_TX_FIFO_ELEMENTS 8 less the 2 elements that targets may take (round 5)
    Can Tx Record Should Be    reserve_other    3    # OAMR_CAN1_TX_STOP_FRAMES: the quick stop, the zero targets and the disable voltage (round 5)
    ${zero}=    Can Tx Record    sent_zero
    ${stop_zero}=    Can Tx Record    sent_stop_zero
    ${control}=    Can Tx Record    sent_control
    ${other}=    Can Tx Record    sent_other
    ${command}=    Can Tx Record    sent_command
    ${coalesced}=    Can Tx Record    coalesced
    ${sent}=    Evaluate    ${targets} + ${zero} + ${stop_zero} + ${control} + ${other} + ${command}
    ${done}=    Can Tx Record    transmitted
    Log To Console    transmit tracker in two seconds: ${targets} targets, ${zero} routine zeros (${coalesced} coalesced), ${stop_zero} stop zeros, ${control} stop controlwords, ${command} other controlwords, ${other} others, ${done} seen transmitted
    Should Be True    ${done} >= ${sent} - 4    the tracker saw only ${done} of ${sent} frames transmitted

A Latched Drive Fault Is Reset Only By Its Own Request
    [Documentation]    Owner, 18 Dec: an enable NEVER resets a drive fault. The enabled drive faults (a stop with disable voltage, the fault latched); an enable request is refused with
    ...    that reason and the drive is not touched (no controlword is sent, the model still shows the fault); a request on the SEPARATE fault reset counter (offset 20 of the host struct) sends
    ...    the fault reset controlword 0x0080 (CiA 402 transition 15) and the drive comes back to "switch on disabled" without being enabled; the same counter held does nothing; a fresh
    ...    enable request then enables again.
    Enable The Drive
    Host Set Twist    0.2    0.0
    Host Run    0.5
    Execute Command    zlac InjectFault 0x4
    Host Run Until    sup_state    ${SUP_DISABLED}    1.0
    Motion Record Should Be    stop_cause    ${STOP_DRIVE_FAULT}
    Motion Record Should Be    stop_type    ${STOP_TYPE_DISABLE}
    Motion Record Should Be    fault_latched    1
    Zlac Value Should Be    Cia402State    ${CIA_FAULT}
    ${writes}=    Zlac Value    ControlwordWrites
    ${rejected}=    Motion Record    enables_rejected
    Host Bump    ${HOST_ENABLE_AT}
    Host Run    0.3
    Motion Record Should Be    sup_state    ${SUP_DISABLED}
    Motion Record Should Be    enables_rejected    ${{ ${rejected} + 1 }}
    ${reject}=    Motion Record    last_reject
    Should Be True    (${reject} & ${REJECT_FAULT_LATCHED}) == ${REJECT_FAULT_LATCHED}    the enable was refused for ${reject}, not for the latched fault
    Zlac Value Should Be    Cia402State    ${CIA_FAULT}
    Zlac Value Should Be    ControlwordWrites    ${writes}
    Motion Record Should Be    fault_resets_done    0
    Host Bump    ${HOST_FAULT_RESET_AT}
    Host Run    0.3
    Zlac Value Should Be    Cia402State    ${CIA_SWITCH_ON_DISABLED}
    Zlac Value Should Be    ControlwordWrites    ${{ ${writes} + 1 }}
    Zlac Value Should Be    LastControlword    ${0x80}
    Motion Record Should Be    fault_latched    0
    Motion Record Should Be    fault_resets_done    1
    Motion Record Should Be    sup_state    ${SUP_DISABLED}
    Motion Record Should Be    enables_accepted    1
    Host Run    1.0
    Motion Record Should Be    fault_reset_requests    1
    Zlac Value Should Be    ControlwordWrites    ${{ ${writes} + 1 }}
    Motion Record Should Be    sup_state    ${SUP_DISABLED}
    Host Bump    ${HOST_ENABLE_AT}
    Host Run Until    sup_state    ${SUP_ENABLED}    1.0
    Motion Record Should Be    enables_accepted    2

A Battery That Inhibits Refuses The Enable And Nothing Restarts After The Recovery
    [Documentation]    FW-6 (owner, 18 Dec): while board_bms_motion_inhibit() is true an enable request is refused with that reason and nothing is sent to the drive; when the battery has
    ...    recovered (BMS and A back at 25.6 V) the supervisor stays disabled however long the host goes on with its heartbeat, its commands and the same enable counter; only a fresh enable
    ...    request enables.
    Boot To Motion Ready
    Set Battery    22000
    Host Run Until    battery_inhibit    1    2.5
    ${writes}=    Zlac Value    ControlwordWrites
    Host Bump    ${HOST_ENABLE_AT}
    Host Run    0.3
    Motion Record Should Be    sup_state    ${SUP_DISABLED}
    Motion Record Should Be    enables_accepted    0
    Motion Record Should Be    enables_rejected    1
    ${reject}=    Motion Record    last_reject
    Should Be True    (${reject} & ${REJECT_BATTERY}) == ${REJECT_BATTERY}    the enable was refused for ${reject}, not for the battery
    Zlac Value Should Be    ControlwordWrites    ${writes}
    Set Battery Ok
    Host Run Until    battery_inhibit    0    3.0
    Host Run    2.0
    Motion Record Should Be    sup_state    ${SUP_DISABLED}
    Motion Record Should Be    enables_accepted    0
    Zlac Value Should Be    ControlwordWrites    ${writes}
    Host Bump    ${HOST_ENABLE_AT}
    Host Run Until    sup_state    ${SUP_ENABLED}    1.0
    Motion Record Should Be    enables_accepted    1

A Stale BMS With A Also Low Stops The Moving Robot Like A Low Battery
    [Documentation]    The BMS stops answering and the A input is low at the same time: the moving robot gets the quick stop (cause battery), then the drive is disabled; the enable is refused while the
    ...    BMS is silent and the battery low; with the BMS back and the battery at 25.6 V nothing moves until a fresh enable request.
    Enable The Drive
    Host Set Twist    0.2    0.0
    Host Run    1.0
    Zlac Value Should Be    Cia402State    ${CIA_OPERATION_ENABLED}
    Execute Command    daly Silence true
    Set Battery    22000
    Host Run Until    sup_state    ${SUP_STOPPING}    5.0
    Motion Record Should Be    stop_cause    ${STOP_BATTERY}
    Motion Record Should Be    stop_type    ${STOP_TYPE_QUICK}
    Host Run Until    sup_state    ${SUP_DISABLED}    3.0
    Host Run    4.0
    Motion Record Should Be    battery_inhibit    1
    ${writes}=    Zlac Value    ControlwordWrites
    Host Bump    ${HOST_ENABLE_AT}
    Host Run    0.3
    Motion Record Should Be    sup_state    ${SUP_DISABLED}
    ${reject}=    Motion Record    last_reject
    Should Be True    (${reject} & ${REJECT_BATTERY}) == ${REJECT_BATTERY}
    Execute Command    daly Silence false
    Set Battery Ok
    Host Run Until    battery_inhibit    0    4.0
    Host Run    1.0
    Motion Record Should Be    sup_state    ${SUP_DISABLED}
    Zlac Value Should Be    ControlwordWrites    ${writes}
    Host Bump    ${HOST_ENABLE_AT}
    Host Run Until    sup_state    ${SUP_ENABLED}    1.0

A Stale BMS With A Normal Quick Stops The Moving Robot And Nothing Restarts
    [Documentation]    Owner, 18 Dec: the BMS stops answering while the A input stays fresh and healthy (25.6 V). The stale fault is reported (alone: A is normal), the moving robot gets the quick
    ...    stop (cause battery) all the same, an enable request is refused while the fault remains, and with the BMS back nothing moves until a fresh enable request.
    Enable The Drive
    Host Set Twist    0.2    0.0
    Host Run    1.0
    Zlac Value Should Be    Cia402State    ${CIA_OPERATION_ENABLED}
    Execute Command    daly Silence true
    ${limit}=    Evaluate    (${BOARD['bms_stale_periods']} + 2) * ${BOARD['bms_poll_period_ms']} / 1000.0 + 1.0
    ${seen}=    Host Run Until    sup_state    ${SUP_STOPPING}    ${limit}
    Log To Console    stale BMS with A normal: quick stop ${seen} s after the BMS went silent
    Motion Record Should Be    stop_cause    ${STOP_BATTERY}
    Motion Record Should Be    stop_type    ${STOP_TYPE_QUICK}
    ${faults}=    Fw6 Faults
    Should Be Equal As Integers    ${faults}    2    only the stale fault (0x02) is expected while A is normal
    Host Run Until    sup_state    ${SUP_DISABLED}    3.0
    ${writes}=    Zlac Value    ControlwordWrites
    Host Bump    ${HOST_ENABLE_AT}
    Host Run    0.3
    Motion Record Should Be    sup_state    ${SUP_DISABLED}
    ${reject}=    Motion Record    last_reject
    Should Be True    (${reject} & ${REJECT_BATTERY}) == ${REJECT_BATTERY}    the enable was refused for ${reject}, not for the FW-6 fault
    Zlac Value Should Be    ControlwordWrites    ${writes}
    Execute Command    daly Silence false
    Host Run Until    battery_inhibit    0    5.0
    ${faults}=    Fw6 Faults
    Should Be Equal As Integers    ${faults}    0
    Host Run    2.0
    Motion Record Should Be    sup_state    ${SUP_DISABLED}
    Zlac Value Should Be    ControlwordWrites    ${writes}
    Host Bump    ${HOST_ENABLE_AT}
    Host Run Until    sup_state    ${SUP_ENABLED}    1.0

A Denied Permit Refuses The Enable
    [Documentation]    A permit input of the supervisor (board_motion_permit_deny_mask, bit 0 reserved for the lift permit of Phase 3) that is set refuses an enable request with that reason; nothing is
    ...    sent to the drive; when the permit is back the request does not wait; a fresh one enables.
    Boot To Motion Ready
    Execute Command    sysbus WriteDoubleWord ${BOARD['symbols']['board_motion_permit_deny_mask']['address']} 1
    Host Run    0.1
    ${writes}=    Zlac Value    ControlwordWrites
    Host Bump    ${HOST_ENABLE_AT}
    Host Run    0.3
    Motion Record Should Be    sup_state    ${SUP_DISABLED}
    ${reject}=    Motion Record    last_reject
    Should Be True    (${reject} & ${REJECT_PERMIT}) == ${REJECT_PERMIT}
    Zlac Value Should Be    ControlwordWrites    ${writes}
    Execute Command    sysbus WriteDoubleWord ${BOARD['symbols']['board_motion_permit_deny_mask']['address']} 0
    Host Run    1.0
    Motion Record Should Be    sup_state    ${SUP_DISABLED}
    Host Bump    ${HOST_ENABLE_AT}
    Host Run Until    sup_state    ${SUP_ENABLED}    1.0

The Status Content Is Filled At Ten And Five Hertz Whether Or Not A Host Is There
    [Documentation]    /base/status and /base/aux_status are filled every 100 ms and every 200 ms from what the firmware observes, with the sequence counting by one, a boot identity that is not
    ...    zero, and no host: the record shows the messages that the micro-ROS client publishes once it is connected. At boot, with the drive configured and Y32 closed: the controller is READY and
    ...    LOCKED, the Y32 diagnostic says OBS_YES, the fields it cannot know are UNKNOWN and the lift permit is the permit producer's (lane H): known after its first second, with an age bound that is not 0.
    Drive Y32 Contacts    closed
    Boot To Configured
    Run For    0.3
    ${boot_id}=    Base Record    boot_id
    Should Be True    ${boot_id} != 0    the boot identity is 0 (unknown)
    ${s0}=    Base Record    status_seq
    ${a0}=    Base Record    aux_seq
    Run For    2.0
    ${s1}=    Base Record    status_seq
    ${a1}=    Base Record    aux_seq
    ${n_status}=    Evaluate    (${s1} - ${s0}) & 0xFFFFFFFF
    ${n_aux}=    Evaluate    (${a1} - ${a0}) & 0xFFFFFFFF
    Log To Console    in 2 s: ${n_status} /base/status messages (10 Hz), ${n_aux} /base/aux_status messages (5 Hz)
    Should Be True    19 <= ${n_status} <= 21    status messages in 2 s: ${n_status}
    Should Be True    9 <= ${n_aux} <= 11    aux messages in 2 s: ${n_aux}
    Base Record Should Be    boot_id    ${boot_id}
    Base Record Should Be    state    2
    Base Record Should Be    operating_state    1
    Base Record Should Be    n_faults    0
    Base Record Should Be    reason_mask    0
    Base Record Should Be    safety_ok    2
    Lift Permit Of The Aux Record Is The Producers
    Base Record Should Be    status_pending    1
    Base Record Should Be    status_published    0

A Status Message Is Never Skipped By The Pacing
    [Documentation]    The pacing keeps the cadence while the loop keeps up: over five seconds of the running firmware the status sequence advances by 50 (within one), the aux sequence by 25, and nothing is
    ...    counted as overwritten before a client could have taken it only because the loop was slow (here nobody takes it: the overwritten count equals the fills minus one).
    Drive Y32 Contacts    closed
    Boot To Configured
    ${s0}=    Base Record    status_seq
    ${a0}=    Base Record    aux_seq
    Run For    5.0
    ${s1}=    Base Record    status_seq
    ${a1}=    Base Record    aux_seq
    Should Be True    49 <= ${s1} - ${s0} <= 51    status: ${{ ${s1} - ${s0} }}
    Should Be True    24 <= ${a1} - ${a0} <= 26    aux: ${{ ${a1} - ${a0} }}

The Base Stopped Evidence Needs Half A Second Below One Rpm
    [Documentation]    base_stopped (PROVISIONAL pending B5): at boot with both wheels at 0 r/min it becomes true 0.5 s after the feedback is valid; while the drive moves at 0.2 m/s it is false; after the stop it
    ...    becomes true again only when both wheels have been below 1 r/min for 0.5 s (the settings are OAMR_BASE_STOPPED_RPM_X100 and OAMR_BASE_STOPPED_HOLD_MS).
    ${used}=    Enable The Drive
    Host Set Twist    0.2    0.0
    Host Run    1.5
    Base Record Should Be    stopped    0
    Host Set Twist    0.0    0.0
    FOR    ${step}    IN RANGE    60
        Host Run    ${HOST_STEP}
        ${rpm_l}=    Zlac Signed Speed    SpeedLeftTenth
        ${rpm_r}=    Zlac Signed Speed    SpeedRightTenth
        ${below}=    Evaluate    abs(${rpm_l}) < 10 and abs(${rpm_r}) < 10
        IF    ${below}
            BREAK
        END
    END
    Should Be True    ${below}    the wheels did not come below 1 r/min
    ${stopped_now}=    Base Record    stopped
    Should Be Equal As Integers    ${stopped_now}    0    stopped before the half second
    Host Run    0.3
    Base Record Should Be    stopped    0
    Host Run    0.4
    Base Record Should Be    stopped    1
    Host Set Twist    0.2    0.0
    Host Run    0.4
    Base Record Should Be    stopped    0

A Y32 Open Is A Fault Of The Status And Closing It Again Clears It
    [Documentation]    The Y32 diagnostic of the status follows the debounced contacts (OBS_NO, the fault PNOZ_DIAGNOSTIC_NOT_ENABLED 18012, state FAULTED, the reason bit) and goes back to OBS_YES, no fault, READY
    ...    when they close. It is diagnostic only: it is not the stop (that is the supervisor), and not proof of the hardwired chain.
    Drive Y32 Contacts    closed
    Boot To Configured
    Run For    0.3
    Base Record Should Be    safety_ok    2
    Drive Y32 Contacts    open
    Run For    0.3
    Base Record Should Be    safety_ok    1
    Base Record Should Be    state    4
    Base Record Should Be    n_faults    1
    Base Record Should Be    reason_mask    1
    Drive Y32 Contacts    closed
    Run For    0.3
    Base Record Should Be    safety_ok    2
    Base Record Should Be    n_faults    0
    Base Record Should Be    state    2
    # The first reason of the episode stays: the contacts were unknown before the debounce time at boot (18010), and the episode ends only when the drive runs.
    Base Record Should Be    first_reason    18010

The Agent Connects And The Status Topics Arrive At Their Rates In Order
    [Documentation]    A real micro-ROS agent on the PTY of the UART and a ROS 2 node (Jazzy): the client creates its session, /base/status and /base/aux_status arrive with the sequence counting by one, the rates of
    ...    the contract (10 Hz and 5 Hz measured on the controller's own time base, monotonic_us), no gap longer than the stale limits (0.5 s and 0.6 s), the same boot_id as the record, the fields
    ...    the firmware knows and the placeholders it does not; the lift permit is the permit producer's (YES or NO with its reason, an age bound of 400 ms: CTL-017's stale time and one period).
    [Tags]    uros
    [Teardown]    Uros Test Teardown
    Uros Test Setup
    Run To Main Loop
    Uros Run    14.0
    ${status}=    Probe Records    status
    ${aux}=    Probe Records    aux
    Log To Console    micro-ROS: ${{ len($status) }} status and ${{ len($aux) }} aux messages
    Should Be True    len($status) >= 40    only ${{ len($status) }} /base/status messages arrived
    Should Be True    len($aux) >= 20    only ${{ len($aux) }} /base/aux_status messages arrived
    ${boot}=    Base Record    boot_id
    ${ids}=    Evaluate    sorted({r['boot_id'] for r in $status + $aux})
    Should Be Equal    ${ids}    ${{ [${boot}] }}    the messages carry another boot_id than the controller's
    ${gaps_status}=    Evaluate    [(a['seq'], b['seq']) for a, b in zip($status, $status[1:]) if (b['seq'] - a['seq']) & 0xFFFFFFFF not in (0, 1)]
    ${gaps_aux}=    Evaluate    [(a['seq'], b['seq']) for a, b in zip($aux, $aux[1:]) if (b['seq'] - a['seq']) & 0xFFFFFFFF not in (0, 1)]
    Should Be Empty    ${gaps_status}    gaps in the /base/status sequence: ${gaps_status}
    Should Be Empty    ${gaps_aux}    gaps in the /base/aux_status sequence: ${gaps_aux}
    ${rate_status}=    Evaluate    (len($status) - 1) / (($status[-1]['mono_us'] - $status[0]['mono_us']) / 1e6)
    ${rate_aux}=    Evaluate    (len($aux) - 1) / (($aux[-1]['mono_us'] - $aux[0]['mono_us']) / 1e6)
    ${silence_status}=    Evaluate    max((b['mono_us'] - a['mono_us']) / 1000.0 for a, b in zip($status, $status[1:]))
    ${silence_aux}=    Evaluate    max((b['mono_us'] - a['mono_us']) / 1000.0 for a, b in zip($aux, $aux[1:]))
    Log To Console    /base/status ${rate_status} Hz (longest gap ${silence_status} ms), /base/aux_status ${rate_aux} Hz (longest gap ${silence_aux} ms)
    Should Be True    9.0 <= ${rate_status} <= 11.0
    Should Be True    4.5 <= ${rate_aux} <= 5.5
    Should Be True    ${silence_status} < ${BOARD['base_status_stale_ms']}    /base/status was silent for ${silence_status} ms
    Should Be True    ${silence_aux} < ${BOARD['base_aux_stale_ms']}    /base/aux_status was silent for ${silence_aux} ms
    ${last}=    Evaluate    $status[-1]
    Should Be Equal As Integers    ${last}[contract_version]    1
    Should Be Equal    ${last}[controller_id]    stm32h723_gate_b
    Should Not Be Empty    ${last}[firmware_version]
    Should Be Equal As Integers    ${last}[state]    2
    Should Be Equal As Integers    ${last}[operating_state]    1
    Should Be Equal As Integers    ${last}[safety_ok]    2
    ${last_aux}=    Evaluate    $aux[-1]
    Should Be True    ${last_aux}[lift_permit] in (1, 2)    the lift permit is still UNKNOWN after 14 s: ${last_aux}[lift_permit]
    Should Be Equal As Integers    ${last_aux}[lift_permit_max_age_ms]    ${BOARD['lift_aux_max_age_ms']}
    Should Be True    (${last_aux}[lift_permit] == 2 and ${last_aux}[lift_permit_reason_code] == 0) or (${last_aux}[lift_permit] == 1 and ${last_aux}[lift_permit_reason_code] >= 1)
    Uros Record Should Be    sessions    1
    Uros Record Should Be    create_failures    0
    ${errors}=    Uros Record    publish_errors
    ${sent}=    Uros Record    status_published
    Should Be True    ${errors} <= 10 and ${errors} * 20 < ${sent}    ${errors} publishes of ${sent} were not confirmed in time (each one is kept and sent again, so none is lost: the sequence test above)
    Uros Record Should Be    write_timeouts    0
    Uros Record Should Be    tx_refused    0

A Command Over ROS Reaches The CAN Frames
    [Documentation]    The probe publishes /base/host_heartbeat, /cmd_vel and /base/enable_request: the client fills the host struct, the supervisor enables the drive, and the velocity targets that the drive
    ...    model receives are the ones of the twist. The same enable counter published again and again (2 Hz) is one request, not many; a stopped heartbeat stops the drive.
    [Tags]    uros
    [Teardown]    Uros Test Teardown
    Require Motion Image
    Uros Test Setup
    Run To Main Loop
    Uros Run    6.0
    Uros Record Should Be    sessions    1
    Probe Control    cmd_vel=[0.2, 0.0]    heartbeat=true    enable=null
    Uros Run    2.0
    Motion Record Should Be    sup_state    ${SUP_DISABLED}
    Probe Control    cmd_vel=[0.2, 0.0]    heartbeat=true    enable=1    fault_reset=1
    Uros Run    4.0
    Motion Record Should Be    sup_state    ${SUP_ENABLED}
    Motion Record Should Be    enables_accepted    1
    Expected Rpm Should Be Sent    0.2    0.0
    Uros Run    3.0
    Motion Record Should Be    enables_accepted    1
    Motion Record Should Be    enables_rejected    0
    ${cmd_rx}=    Uros Record    cmd_vel_rx
    ${hb_rx}=    Uros Record    heartbeat_rx
    ${en_rx}=    Uros Record    enable_rx
    Log To Console    received: ${cmd_rx} /cmd_vel, ${hb_rx} heartbeats, ${en_rx} enable messages
    Should Be True    ${cmd_rx} > 100
    Should Be True    ${en_rx} >= 3
    ${fr_rx}=    Uros Record    fault_reset_rx
    Should Be True    ${fr_rx} >= 3    the fault reset counter was published at 2 Hz and only ${fr_rx} messages arrived
    ${fr_seq}=    Read Word    ${{ ${BOARD['symbols']['board_host_if']['address']} + ${HOST_FAULT_RESET_AT} }}
    Should Be Equal As Integers    ${fr_seq}    1    the counter of the fault reset request is not in the host struct at offset 20
    Motion Record Should Be    fault_reset_requests    1
    Motion Record Should Be    fault_resets_done    0
    ${status}=    Probe Records    status
    ${running}=    Evaluate    [r for r in $status if r['operating_state'] == 2]
    Should Not Be Empty    ${running}    the status never said RUN
    Probe Control    cmd_vel=[0.2, 0.0]    heartbeat=false    enable=1    fault_reset=1
    Uros Run    4.0
    Motion Record Should Be    sup_state    ${SUP_DISABLED}
    Motion Record Should Be    stop_cause    ${STOP_HOST_HEARTBEAT}
    Motion Record Should Be    stop_type    ${STOP_TYPE_QUICK}

The Real Agent Sees The Lift Permit Change
    [Documentation]    The permit that /base/aux_status carries is the permit producer's, seen by a real micro-ROS agent and a ROS 2 node (Jazzy): with the drive configured, the base standing still, a live host heartbeat and fresh
    ...    STOWED arms the report is YES with reason NONE and an age bound of 400 ms (CTL-017's stale time 200 ms plus one aux period 200 ms); when the arms stop (the ArmStatus goes stale) it
    ...    becomes NO with the reason ARM_STATUS_STALE (5) within the freshness of the arm evidence and two aux periods; when the arms are back it is YES again.
    [Tags]    uros
    [Teardown]    Uros Test Teardown
    Require Motion Image
    Uros Test Setup
    # A live host is the eighth cause of the lift permit (the host heartbeat observer): the ROS 2 node of the probe is the host and publishes the heartbeat.
    Probe Control    heartbeat=true
    Run To Main Loop
    Uros Run    10.0
    Uros Record Should Be    sessions    1
    ${aux}=    Probe Records    aux
    Should Not Be Empty    ${aux}    no /base/aux_status message arrived
    ${last}=    Evaluate    $aux[-1]
    Should Be Equal As Integers    ${last}[lift_permit]    2    the permit is not YES after 10 s: reason ${last}[lift_permit_reason_code]
    Should Be Equal As Integers    ${last}[lift_permit_reason_code]    0
    Should Be Equal As Integers    ${last}[lift_permit_max_age_ms]    ${BOARD['lift_aux_max_age_ms']}
    Should Be Equal As Integers    ${last}[lift_permit_max_age_ms]    400
    Execute Command    arms Stop
    Uros Run    2.0
    ${aux}=    Probe Records    aux
    ${last}=    Evaluate    $aux[-1]
    Should Be Equal As Integers    ${last}[lift_permit]    1    the agent still sees YES two seconds after the arms stopped
    Should Be Equal As Integers    ${last}[lift_permit_reason_code]    5    ARM_STATUS_STALE
    Should Be Equal As Integers    ${last}[lift_permit_max_age_ms]    400
    ${changes}=    Evaluate    [(a['seq'], b['seq']) for a, b in zip($aux, $aux[1:]) if a['lift_permit'] != b['lift_permit']]
    Should Not Be Empty    ${changes}    the agent never saw the permit change
    ${arms}=    Symbol Address    arm_status_if
    Execute Command    arms Start ${arms} 50
    Uros Run    3.0
    ${aux}=    Probe Records    aux
    ${last}=    Evaluate    $aux[-1]
    Should Be Equal As Integers    ${last}[lift_permit]    2    the permit did not come back with the arms
    Should Be Equal As Integers    ${last}[lift_permit_reason_code]    0

A Restarted Agent Is Reconnected
    [Documentation]    The agent is killed while the client is connected and a new one is started: the client sees the pings fail, drops the session, finds the new agent and creates the session again; the status goes on
    ...    with the same boot_id and the sequence still counting by one; the main loop never stops meanwhile (the watchdog is not reset).
    [Tags]    uros
    [Teardown]    Uros Test Teardown
    Uros Test Setup
    Run To Main Loop
    Uros Run    6.0
    Uros Record Should Be    sessions    1
    ${tick_before}=    Read Word    ${BOARD['symbols']['uwTick']['address']}
    Stop Uros Agent
    Uros Run    5.0
    ${losses}=    Uros Record    agent_losses
    Should Be True    ${losses} >= 1    the client did not notice that the agent was gone
    Uros Record Should Be    state    1
    Start Uros Agent    agent2
    Uros Run    8.0
    Uros Record Should Be    state    2
    ${sessions}=    Uros Record    sessions
    Should Be True    ${sessions} >= 2    no second session
    ${tick_after}=    Read Word    ${BOARD['symbols']['uwTick']['address']}
    Should Be True    ${tick_after} > ${tick_before}    the controller was reset
    ${status}=    Probe Records    status
    ${last}=    Evaluate    $status[-1]
    ${boot}=    Base Record    boot_id
    Should Be Equal As Integers    ${last}[boot_id]    ${boot}
    ${after}=    Evaluate    [r for r in $status if r['t'] > $status[-1]['t'] - 3.0]
    ${gaps}=    Evaluate    [(a['seq'], b['seq']) for a, b in zip($after, $after[1:]) if (b['seq'] - a['seq']) & 0xFFFFFFFF not in (0, 1)]
    Should Be Empty    ${gaps}    gaps in the sequence after the reconnection: ${gaps}

The Session Is Created In Parts With The Loop Serviced Between Them
    [Documentation]    The creation of the session (finding H5 of the independent firmware audit, 18 Dec) in parts, each timed on the controller's own clock: the ping that finds the agent, the session, the entities
    ...    (board_uros_record handshake_us, support_init_us, entities_us). It is one attempt without a failure, the stage word is back to 0, and the longest time between two passes of the main loop during the creation
    ...    (create_max_gap_us) is inside the watchdog window. The entity timeout that the library was built with is the one the firmware says (the build checks it; the dump of the board numbers carries it).
    [Tags]    uros
    [Teardown]    Uros Test Teardown
    Uros Test Setup    with_probe=${False}
    Run To Main Loop
    Uros Run    8.0
    Uros Record Should Be    sessions    1
    Uros Record Should Be    create_failures    0
    Uros Record Should Be    attempts    1
    Uros Record Should Be    create_stage_now    0
    Uros Record Should Be    stages_created    511    all nine stages of the creation existed (session, node, two publishers, four subscriptions, executor)
    Uros Record Should Be    teardowns    0    a creation that succeeded is not torn down
    ${handshake}=    Uros Record    handshake_us
    ${support}=    Uros Record    support_init_us
    ${entities}=    Uros Record    entities_us
    ${total}=    Uros Record    create_us_max
    ${gap}=    Uros Record    create_max_gap_us
    ${timeout_us}=    Evaluate    ${BOARD['microros_entity_creation_timeout_ms']} * 1000
    Log To Console    micro-ROS creation: ping ${handshake} us, session ${support} us, entities ${entities} us (together ${total} us), longest time between two passes of the main loop ${gap} us, entity timeout ${timeout_us} us
    Should Be True    ${handshake} > 0 and ${support} > 0 and ${entities} > 0    a part of the creation was not timed
    Should Be Equal As Integers    ${{ ${support} + ${entities} }}    ${total}    the two parts are the whole creation
    Should Be True    ${support} < ${timeout_us}    the session took longer than the entity timeout of the library
    Should Be True    ${total} < 5000000    the creation took ${total} us
    # The design budget of a stall of the main loop is 45 ms (h723-phase1-baseline, the run watchdog of 95.2 ms at the fastest LSI less the margin). The first CI runs measured 5 to 18 ms with an agent that answers and one loaded runner 22 ms: 45 ms is kept with that margin.
    Should Be True    ${gap} < 45000    the main loop was not serviced for ${gap} us during the creation (the design budget of a stall is 45 ms)

A Delayed Creation Is Bounded By The Entity Timeout And The Loop Goes On
    [Documentation]    The agent is stopped (SIGSTOP to its process group) while the client waits for it in the middle of the creation of the entities (a stage after the session). The wait for that one entity ends at the
    ...    entity timeout of the library (1000 ms as the build says, not 200), the creation fails once and is counted, the main loop was serviced throughout (the tick goes on, the longest time between
    ...    two passes stays inside the watchdog window, the supervisor is untouched), and a new agent is found and the session created.
    [Tags]    uros
    [Teardown]    Uros Test Teardown
    Uros Test Setup    with_probe=${False}
    Run To Main Loop
    ${stage}=    Set Variable    ${0}
    FOR    ${i}    IN RANGE    1500
        Run For    0.01
        Sleep    0.02
        ${stage}=    Uros Record    create_stage_now
        ${sessions}=    Uros Record    sessions
        Exit For Loop If    ${stage} in (3, 4, 5, 6, 7, 12) or ${sessions} > 0
    END
    Should Be True    ${stage} in (3, 4, 5, 6, 7, 12)    the client was never seen waiting for the agent inside the creation of an entity (stage ${stage}, sessions ${sessions})
    Send Signal To Process    SIGSTOP    agent    group=${True}
    ${tick_before}=    Read Word    ${BOARD['symbols']['uwTick']['address']}
    Uros Run    4.0
    ${failures}=    Uros Record    create_failures
    ${last_stage}=    Uros Record    last_stage
    ${total}=    Uros Record    create_us_max
    ${gap}=    Uros Record    create_max_gap_us
    ${timeout_us}=    Evaluate    ${BOARD['microros_entity_creation_timeout_ms']} * 1000
    Log To Console    micro-ROS delayed creation: stopped in stage ${stage}, failed in stage ${last_stage}, creation ${total} us (entity timeout ${timeout_us} us), longest time between two passes of the main loop ${gap} us
    Should Be True    ${failures} >= 1    the creation did not fail with the agent stopped
    # A partial creation: the stages before the one that failed existed, were torn down in the reverse order and nothing else was released (a finaliser called on an entity that was never created would count as a destroy error).
    ${made}=    Evaluate    {1: 0, 2: 1, 3: 2, 4: 3, 5: 4, 6: 5, 7: 6, 12: 7}[${last_stage}]
    ${created}=    Uros Record    stages_created
    ${teardowns}=    Uros Record    teardowns
    ${destroy_errors}=    Uros Record    destroy_errors
    Log To Console    micro-ROS partial creation: failed in stage ${last_stage}, stages that existed 0x${{ '%X' % ${created} }}, teardowns ${teardowns}, destroy errors ${destroy_errors}
    Should Be Equal As Integers    ${created}    ${{ (1 << ${made}) - 1 }}    the stages that existed when the creation failed in stage ${last_stage}
    Should Be True    ${teardowns} >= 1    the stages that were created were not torn down
    Uros Record Should Be    sessions    0
    Uros Record Should Be    create_stage_now    0
    Uros Record Should Be    state    1
    Should Be True    ${total} >= ${timeout_us} * 0.9    the creation ended after ${total} us, before the entity timeout
    Should Be True    ${total} <= ${timeout_us} + 3000000    the creation took ${total} us: more than one entity timeout and the stages before it
    Should Be True    ${gap} < 45000    the main loop was not serviced for ${gap} us during the creation (the design budget of a stall is 45 ms)
    ${tick_after}=    Read Word    ${BOARD['symbols']['uwTick']['address']}
    Should Be True    ${tick_after} > ${tick_before} + 3000    the controller was reset or the loop stopped (uwTick ${tick_before} to ${tick_after})
    Motion Record Should Be    sup_state    ${SUP_DISABLED}
    Stop Uros Agent
    Start Uros Agent    agent2
    Uros Run    10.0
    Uros Record Should Be    state    2
    Uros Record Should Be    sessions    1

The Link Load Is Measured
    [Documentation]    The bytes that the UART sent and received in ten seconds of virtual time with both topics at their rates and the three subscriptions fed (a heartbeat and /cmd_vel at 20 Hz, the enable counter at
    ...    2 Hz), against the line rate of the build (OAMR_MICROROS_UART_BAUD, 10 bits a byte). The figure decides whether 115200 is enough; the transmit ring never overflows and no write times out.
    [Tags]    uros
    [Teardown]    Uros Test Teardown
    Uros Test Setup
    Run To Main Loop
    Uros Run    6.0
    Probe Control    cmd_vel=[0.0, 0.0]    heartbeat=true    enable=null
    Uros Run    2.0
    ${tx0}=    Uros Record    tx_bytes
    ${rx0}=    Uros Record    rx_bytes
    ${t0}=    Virtual Time
    Uros Run    10.0
    ${tx1}=    Uros Record    tx_bytes
    ${rx1}=    Uros Record    rx_bytes
    ${t1}=    Virtual Time
    ${dt}=    Evaluate    ${t1} - ${t0}
    ${baud}=    Set Variable    ${BOARD['microros_baud']}
    ${tx_rate}=    Evaluate    (${tx1} - ${tx0}) / ${dt}
    ${rx_rate}=    Evaluate    (${rx1} - ${rx0}) / ${dt}
    ${tx_pct}=    Evaluate    ${tx_rate} * 10 / ${baud} * 100
    ${rx_pct}=    Evaluate    ${rx_rate} * 10 / ${baud} * 100
    Log To Console    link load at ${baud} baud: the controller sends ${tx_rate} B/s (${tx_pct} % of the line), receives ${rx_rate} B/s (${rx_pct} %)
    Should Be True    ${tx_pct} < 100    the transmit side needs more than the line
    Should Be True    ${rx_pct} < 100
    Uros Record Should Be    tx_refused    0
    Uros Record Should Be    write_timeouts    0
    ${status}=    Probe Records    status
    ${gaps}=    Evaluate    [(a['seq'], b['seq']) for a, b in zip($status, $status[1:]) if (b['seq'] - a['seq']) & 0xFFFFFFFF not in (0, 1)]
    Should Be Empty    ${gaps}    gaps in the /base/status sequence at this load: ${gaps}

A Hang Of The Main Loop Resets The Controller Into The Safe State
    [Documentation]    The Debug image only (board_debug_stall_request makes a pass stall, see board_debug.h): with the client connected, a hang of the loop is not recovered by anything but the independent
    ...    watchdog: about 100 ms after the last refresh the machine resets, the reserved outputs never go high, the image boots again with the supervisor disabled, and the client connects again.
    [Tags]    uros    uros-hang
    [Teardown]    Uros Test Teardown
    Uros Test Setup    with_probe=${False}
    Run To Main Loop
    Uros Run    6.0
    Uros Record Should Be    state    2
    ${tick_address}=    Set Variable    ${BOARD['symbols']['uwTick']['address']}
    ${before}=    Read Word    ${tick_address}
    Should Be True    ${before} > 3000
    Execute Command    sysbus WriteDoubleWord ${BOARD['symbols']['board_debug_stall_request']['address']} 1
    Run For    0.4
    ${after}=    Read Word    ${tick_address}
    Should Be True    ${after} < 400    uwTick is ${after} 0.4 s after the hang: the watchdog did not reset the controller
    Reserved Outputs Never Went High
    Motion Record Should Be    sup_state    ${SUP_DISABLED}
    Uros Run    10.0
    Uros Record Should Be    state    2
    Motion Record Should Be    sup_state    ${SUP_DISABLED}
    Zlac Value Should Be    BrakeReleased    0
