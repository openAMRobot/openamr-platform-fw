*** Settings ***
Documentation     Tests of the Daly BMS on FDCAN2 and of the FW-6 low-battery rule (step 2.3) in the Release image of the STM32H723 base controller, in Renode 1.17.1.
...               The ELF is the one that is flashed (OAMR_ELF); nothing in it is specific to Renode. The Daly BMS is a model (tests/renode/models/OamrDalyModel.cs)
...               that answers only when it is queried; the battery voltage at the A input is set on the model ADC. The tests read the firmware's own record
...               (symbol board_bms_record, layout from App/Inc/board_bms.h through board.json). See docs/guides/renode-h723.md and
...               docs/hardware/stm32h723/daly-bms-can.md for what these tests prove and what they do not.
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
${MICROROS_UART}         %{OAMR_MICROROS_UART=}
${MICROROS_BAUD}         %{OAMR_MICROROS_UART_BAUD=}
${OUT}                   %{OAMR_RENODE_OUT=${REPO}/build/renode}
# The whole-number CMake cache variables of the build under test, NAME=VALUE separated by spaces (here OAMR_BMS_BOARD_NUMBER,
# OAMR_BMS_POLL_PERIOD_MS, OAMR_BMS_STALE_PERIODS, OAMR_FW6_LOW_BATTERY_MV, OAMR_FW6_HYSTERESIS_MV); empty = the defaults of
# Config/oamr_bms_config.h. The same variable as in oamr_boot.robot.
${BUILD_DEFS}            %{OAMR_BUILD_DEFS=}
${BOOT_LIMIT}            0.3
# board_sense_t (App/Inc/board_sense.h), symbol latest: time_us (64 bit) at 8.
${SENSE_TIME_AT}         8
# board_can_stats_t (App/Inc/board_can.h) in the symbols can1_stats and can2_stats.
&{CAN_AT}                started=0    rx_frames=4    rx_queued=8    rx_dropped=12    rx_rejected=16    tx_ok=20    tx_full=24    tx_error=28
...                      bus_off=32    error_passive=36    tx_error_counter=40    rx_error_counter=44
${CAN_STATS_SIZE}        52
# board_drive_record_t (App/Inc/board_drive.h): state at 32, fault at 36; CONFIGURED_DISABLED is 2.
${DRIVE_STATE_AT}        32
${DRIVE_FAULT_AT}        36
${DRIVE_CONFIGURED}      2
# oamr_bms_health_t, oamr_fw6_source_t and the fault bits of oamr/battery_fw6.h.
${HEALTH_WAITING}        0
${HEALTH_FRESH}          1
${HEALTH_STALE}          2
${SOURCE_NONE}           0
${SOURCE_BMS}            1
${SOURCE_A}              2
${FAULT_LOW}             1
${FAULT_STALE}           2
${FAULT_DISAGREE}        4
${FAULT_NO_VOLTAGE}      8
# One loop pass takes up to about 10 ms of virtual time at the rate of the script; the A reading is taken every 20 ms.
${SLACK}                 0.06

*** Keywords ***
Prepare Board
    Setup
    File Should Exist    ${ELF}
    ${define_args}=    Evaluate    [a for d in $BUILD_DEFS.split() for a in ('--define', d)]
    ${result}=    Run Process    python3    ${REPO}/tools/renode/gen_board_vars.py    --repo    ${REPO}
    ...    --hse-source    ${HSE_SOURCE}    --microros-uart    ${MICROROS_UART}    --microros-baud    ${MICROROS_BAUD}
    ...    --elf    ${ELF}    --out    ${OUT}    @{define_args}
    Log    ${result.stdout}
    Should Be Equal As Integers    ${result.rc}    0    ${result.stderr}
    ${json}=    Get File    ${OUT}/board.json
    ${board}=    Evaluate    json.loads($json)    modules=json
    Set Suite Variable    ${BOARD}    ${board}
    ${sha}=    Evaluate    hashlib.sha256(open($ELF, 'rb').read()).hexdigest()    modules=hashlib
    Log To Console    \nELF ${ELF}\nSHA-256 ${sha}\nBMS board ${board['bms_board_number']}, poll ${board['bms_poll_period_ms']} ms, FW-6 threshold ${board['fw6_low_battery_mv']} mV
    Set Suite Metadata    ELF SHA-256    ${sha}
    Should Be Equal As Integers    ${board['symbols']['board_bms_record']['size']}    ${board['bms_record_size']}
    ...    msg=board_bms_record_t has changed size: the tests read its fields by the offsets of the firmware's own header
    Should Be Equal As Integers    ${board['symbols']['can2_stats']['size']}    ${CAN_STATS_SIZE}
    ...    msg=board_can_stats_t has changed size: the tests read its fields by offset
    ${period}=    Evaluate    ${board['bms_poll_period_ms']} / 1000.0
    Set Suite Variable    ${P}    ${period}
    ${scale}=    Time Scale Of The Model
    Set Suite Variable    ${SCALE}    ${scale}

Time Scale Of The Model
    [Documentation]    Virtual milliseconds per millisecond of the firmware's own 64-bit clock. 1 for every image whose PLL has no fractional part. For the
    ...    25 MHz image Renode's RCC model ignores FRACN (see oamr_boot.robot, Clock Tolerance Percent): the timers run at the model's 187.5 MHz while the
    ...    firmware computed its 1 MHz clock for 191.999816 MHz, so its time runs slow by that ratio (2.4 %). The tests that compare the firmware's
    ...    time with virtual time use this factor; the tests that compare two readings of the firmware's own clock do not need it.
    ${pll}=    Set Variable    ${BOARD['pll1']}
    IF    ${pll['fracn']} == 0    RETURN    ${1.0}
    ${model_hz}=    Evaluate    ${BOARD['hse_hz']} / ${pll['divm']} * ${pll['divn']} / ${pll['divp']}
    RETURN    ${{ ${BOARD['sysclk_actual_hz']} / ${model_hz} }}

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

Monitor Number
    [Arguments]    ${command}
    ${out}=    Execute Command    ${command}
    ${value}=    Evaluate    int($out.strip(), 16)
    RETURN    ${value}

Run For
    [Arguments]    ${seconds}
    Execute Command    emulation RunFor "${seconds}"

Last Sample Microseconds
    ${base}=    Symbol Address    latest
    ${low}=    Read Word    ${{ ${base} + ${SENSE_TIME_AT} }}
    ${high}=    Read Word    ${{ ${base} + ${SENSE_TIME_AT} + 4 }}
    RETURN    ${{ ${high} * 4294967296 + ${low} }}

Run To Main Loop
    [Documentation]    Runs in 1 ms steps of virtual time until the first pass of the main loop has stamped a time into the A reading.
    FOR    ${step}    IN RANGE    1    ${{ int(${BOOT_LIMIT} * 1000) + 1 }}
        Run For    0.001
        ${sampled}=    Last Sample Microseconds
        IF    ${sampled} > 0    BREAK
    END
    Should Be True    ${sampled} > 0    the main loop did not start within ${BOOT_LIMIT} s of virtual time

Set Battery Voltage
    [Documentation]    Sets the voltage at the battery input (millivolts) through the divider onto the model ADC channel of A.
    [Arguments]    ${input_mv}
    ${sense}=    Set Variable    ${BOARD['sense']}
    ${pin_uv}=    Evaluate    round(${input_mv} * 1000 * ${sense['r_bottom']} / (${sense['r_top']} + ${sense['r_bottom']}))
    Execute Command    sysbus.adc1 SetVoltage ${pin_uv} ${BOARD['adc'][0]['channel']}

Bms Field
    [Documentation]    A field of the firmware's BMS record (symbol board_bms_record), offset from the firmware's own header (board.json).
    [Arguments]    ${name}
    ${base}=    Symbol Address    board_bms_record
    ${value}=    Read Word    ${{ ${base} + $BOARD['bms_record'][$name] }}
    RETURN    ${value}

Bms Field Should Be
    [Arguments]    ${name}    ${expected}
    ${value}=    Bms Field    ${name}
    Should Be Equal As Integers    ${value}    ${expected}    board_bms_record.${name}

Bms Signed
    [Arguments]    ${name}
    ${value}=    Bms Field    ${name}
    ${signed}=    Evaluate    $value - 2 ** 32 if $value >= 2 ** 31 else $value
    RETURN    ${signed}

Bms Time
    [Arguments]    ${name}
    ${low}=    Bms Field    ${name}_lo
    ${high}=    Bms Field    ${name}_hi
    RETURN    ${{ ${high} * 4294967296 + ${low} }}

Can Stat
    [Documentation]    A counter of a CAN port (symbol can1_stats or can2_stats).
    [Arguments]    ${symbol}    ${field}
    ${base}=    Symbol Address    ${symbol}
    ${value}=    Read Word    ${{ ${base} + ${CAN_AT}[${field}] }}
    RETURN    ${value}

Daly Value
    [Arguments]    ${name}
    ${value}=    Monitor Number    daly ${name}
    RETURN    ${value}

Daly Value Should Be
    [Arguments]    ${name}    ${expected}
    ${value}=    Daly Value    ${name}
    Should Be Equal As Integers    ${value}    ${expected}    daly ${name}

Start Rig
    [Documentation]    The battery at the voltage given on both the BMS and the A input, the main loop running, the BMS answering: waits until the BMS is fresh.
    [Arguments]    ${mv}=25600
    Set Battery Voltage    ${mv}
    Execute Command    daly SetPackMillivolts ${mv}
    Run To Main Loop
    Run Until Bms Field Is    health    ${HEALTH_FRESH}    ${{ 2.0 * ${P} + 0.2 }}
    Run For    0.1

Run Until Bms Field Is
    [Documentation]    Runs in 10 ms steps of virtual time until the record field has the value, at most the limit in seconds.
    [Arguments]    ${name}    ${expected}    ${limit}
    ${steps}=    Evaluate    int(${limit} / 0.01) + 1
    FOR    ${step}    IN RANGE    0    ${steps}
        ${value}=    Bms Field    ${name}
        IF    ${value} == ${expected}    RETURN
        Run For    0.01
    END
    ${value}=    Bms Field    ${name}
    ${faults}=    Bms Field    fw6_faults
    Fail    board_bms_record.${name} is ${value}, not ${expected}, after ${limit} s (FW-6 faults ${faults})

Set Pack Voltage
    [Documentation]    Sets the battery on both sources (millivolts; the BMS shows it in 0.1 V, so use multiples of 100).
    [Arguments]    ${mv}
    Set Battery Voltage    ${mv}
    Execute Command    daly SetPackMillivolts ${mv}

Run Until Quiet Port
    [Documentation]    Runs in 5 ms steps until the receive counter of FDCAN2 has not moved for 50 ms (the end of a reply of the model), at most one period.
    ${last}=    Can Stat    can2_stats    rx_frames
    ${quiet}=    Set Variable    ${0}
    FOR    ${step}    IN RANGE    0    ${{ int(${P} / 0.005) + 1 }}
        Run For    0.005
        ${now}=    Can Stat    can2_stats    rx_frames
        ${quiet}=    Evaluate    ${quiet} + 1 if ${now} == ${last} else 0
        ${last}=    Set Variable    ${now}
        IF    ${quiet} >= 10    RETURN
    END
    Fail    the receive port of FDCAN2 never went quiet

*** Test Cases ***
The Record Holds The Settings In Use
    [Documentation]    The record of the BMS module (board_bms_record, readable by symbol) shows the settings the image was built with: the board number,
    ...    the poll period, the stale periods, the FW-6 threshold, band and disagreement limit. The expected numbers are the ones of the build's own header
    ...    (board.json), so a CMake setting that does not reach the image fails here.
    Run To Main Loop
    Bms Field Should Be    magic    ${0x424D5331}
    Bms Field Should Be    version    1
    Bms Field Should Be    size_bytes    ${BOARD['bms_record_size']}
    Bms Field Should Be    init_fault    0
    Bms Field Should Be    board_number    ${BOARD['bms_board_number']}
    Bms Field Should Be    poll_period_ms    ${BOARD['bms_poll_period_ms']}
    Bms Field Should Be    stale_periods    ${BOARD['bms_stale_periods']}
    Bms Field Should Be    require_life    ${BOARD['bms_require_life']}
    Bms Field Should Be    pack_max_dv    ${BOARD['bms_pack_max_dv']}
    Bms Field Should Be    fw6_low_battery_mv    ${BOARD['fw6_low_battery_mv']}
    Bms Field Should Be    fw6_hysteresis_mv    ${BOARD['fw6_hysteresis_mv']}
    Bms Field Should Be    fw6_disagree_mv    ${BOARD['fw6_disagree_mv']}
    Bms Field Should Be    fw6_disagree_hysteresis_mv    ${BOARD['fw6_disagree_hysteresis_mv']}
    Should Be True    ${BOARD['fw6_low_battery_mv']} >= 22400    the FW-6 threshold of the image is below 22.4 V
    Should Be Equal As Integers    ${BOARD['bms_filter_id']}    ${{ (0x04 << 24) | (0x80 << 8) | ${BOARD['bms_board_number']} }}
    Should Be Equal As Integers    ${BOARD['bms_filter_mask']}    ${0x1F00FFFF}
    ${defs}=    Evaluate    dict(d.split('=') for d in $BUILD_DEFS.split())
    FOR    ${name}    ${field}    IN
    ...    OAMR_BMS_BOARD_NUMBER    board_number
    ...    OAMR_BMS_POLL_PERIOD_MS    poll_period_ms
    ...    OAMR_BMS_STALE_PERIODS    stale_periods
    ...    OAMR_FW6_LOW_BATTERY_MV    fw6_low_battery_mv
    ...    OAMR_FW6_HYSTERESIS_MV    fw6_hysteresis_mv
    ...    OAMR_BMS_REQUIRE_LIFE_PROGRESS    require_life
        IF    '${name}' in $defs
            Bms Field Should Be    ${field}    ${defs}[${name}]
        END
    END
    ${started2}=    Can Stat    can2_stats    started
    Should Be Equal As Integers    ${started2}    1
    ${started1}=    Can Stat    can1_stats    started
    Should Be Equal As Integers    ${started1}    1

The Query Goes Out Every Poll Period
    [Documentation]    The query 0x0400FF80 (the model checks it: extended, eight zero bytes) goes out at the start and then once per poll period of the build,
    ...    without drift: the receive time of the k-th query (virtual milliseconds, recorded by the model) is within 40 ms of the first plus k periods, for
    ...    six queries. Every frame the firmware sent on FDCAN2 is one of these queries (its own transmit counter equals the model's count), no other frame is
    ...    sent, and none is refused.
    Start Rig
    Run For    ${{ 5.5 * ${P} }}
    ${text}=    Execute Command    daly QueryTimesMs
    ${times}=    Evaluate    [int(t) for t in re.findall(r'\\d+', $text)]    modules=re
    Log    ${times}
    ${count}=    Evaluate    len($times)
    Should Be True    ${count} >= 6    only ${count} queries in six poll periods
    ${first}=    Set Variable    ${times}[0]
    Should Be True    ${first} < 100    the first query came at ${first} ms
    ${period_ms}=    Evaluate    ${BOARD['bms_poll_period_ms']} * ${SCALE}
    FOR    ${k}    ${t}    IN ENUMERATE    @{times}
        Should Be True    abs(${t} - ${first} - ${k} * ${period_ms}) <= 40 * ${SCALE}    query ${k} at ${t} ms, the first at ${first} ms, the period ${period_ms} ms (virtual)
    END
    ${sent}=    Can Stat    can2_stats    tx_ok
    ${queries}=    Daly Value    QueriesReceived
    Should Be Equal As Integers    ${sent}    ${queries}    the firmware's transmit counter and the BMS's query count differ
    Daly Value Should Be    MalformedQueries    0
    Daly Value Should Be    OtherFramesReceived    0
    ${full}=    Can Stat    can2_stats    tx_full
    ${failed}=    Can Stat    can2_stats    tx_error
    Should Be Equal As Integers    ${full}    0
    Should Be Equal As Integers    ${failed}    0
    Bms Field Should Be    queries_sent    ${queries}
    Bms Field Should Be    query_failed    0
    Bms Field Should Be    queries_skipped    0

Replies Are Decoded As The Sheet Defines Them
    [Documentation]    The model answers with values set through its commands (pack voltage 25.6 V, current -15.0 A, SOC 87.5 %, eight cells, three sensors, MOS,
    ...    status, both fault frames). After two periods the firmware's record holds exactly these numbers, every data ID of the reply set has been seen, none of
    ...    the IDs outside it, and no frame was refused. The decoder is host-tested against frames built by hand from the sheet's layouts; this proves the same
    ...    path through the real FDCAN2 receive chain (extended identifier, hardware filter, interrupt, queue).
    Start Rig
    Execute Command    daly SetCurrentDeciAmps -150
    Execute Command    daly SetSocDeci 875
    Execute Command    daly SetCells "3321 3300 3280 3275 3290 3305 3312 3296"
    Execute Command    daly SetTemperatures "31 24 28"
    Execute Command    daly SetMos 1 1 0 2 0
    Execute Command    daly SetStatus1 2 0 1 5 9
    Execute Command    daly SetStatus2 8 3 50000 123
    Execute Command    daly SetFaults09 "10 20 04 08 00 40 00 03"
    Execute Command    daly SetFaultPage 1 "6B 11 00 00 20 00 00"
    Execute Command    daly SetFaultPage 2 "10 00 00 00 00 00 80"
    Run For    ${{ 2.3 * ${P} }}
    Bms Field Should Be    total0_valid    1
    Bms Field Should Be    pack_dv    256
    ${current}=    Bms Signed    current_da
    Should Be Equal As Integers    ${current}    -150
    Bms Field Should Be    soc_dpct    875
    ${life}=    Bms Field    life
    ${model_life}=    Daly Value    Life
    Should Be True    ${life} >= 2    the Life counter did not move
    Should Be True    0 <= ${model_life} - ${life} <= 1    the firmware's Life ${life} and the model's ${model_life} differ
    Bms Field Should Be    cell_stats_valid    1
    Bms Field Should Be    cell_max_mv    3321
    Bms Field Should Be    cell_max_no    1
    Bms Field Should Be    cell_min_mv    3275
    Bms Field Should Be    cell_min_no    4
    Bms Field Should Be    cell_diff_mv    46
    Bms Field Should Be    temp_stats_valid    1
    Bms Field Should Be    temp_max_c    31
    Bms Field Should Be    temp_max_no    1
    Bms Field Should Be    temp_min_c    24
    Bms Field Should Be    temp_min_no    2
    Bms Field Should Be    temp_diff_c    7
    Bms Field Should Be    mos_valid    1
    Bms Field Should Be    mos_charge    1
    Bms Field Should Be    mos_discharge    1
    Bms Field Should Be    mos_precharge    0
    Bms Field Should Be    mos_heater    2
    Bms Field Should Be    mos_fan    0
    Bms Field Should Be    status1_valid    1
    Bms Field Should Be    bat_state    2
    Bms Field Should Be    charger    0
    Bms Field Should Be    load    1
    Bms Field Should Be    do_state    5
    Bms Field Should Be    di_state    9
    Bms Field Should Be    status2_valid    1
    Bms Field Should Be    cell_count    8
    Bms Field Should Be    ntc_count    3
    Bms Field Should Be    remaining_mah    50000
    Bms Field Should Be    cycles    123
    Bms Field Should Be    faults_hw_valid    1
    Bms Field Should Be    faults_hw_0_3    ${0x08042010}
    Bms Field Should Be    faults_hw_4_7    ${0x03004000}
    Bms Field Should Be    fault_pages_seen    3
    Bms Field Should Be    fault_page1_0_3    ${0x0000116B}
    Bms Field Should Be    fault_page1_4_6    ${0x00000020}
    Bms Field Should Be    fault_page2_0_3    ${0x00000010}
    Bms Field Should Be    fault_page2_4_6    ${0x00800000}
    FOR    ${id}    IN    id00    id01    id02    id04    id05    id06    id07    id08    id09    id0e
        ${count}=    Bms Field    ${id}
        Should Be True    ${count} >= 2    no frame of data ID ${id} arrived twice
    END
    FOR    ${id}    IN    id03    id0a    id0b    id0c    id0d
        Bms Field Should Be    ${id}    0
    END
    FOR    ${counter}    IN    rx_not_bms    rx_other_board    rx_unknown_id    rx_known_not_decoded    rx_malformed_length    rx_malformed_range    rx_error_flagged    rx_time_regressed    life_repeats
        Bms Field Should Be    ${counter}    0
    END
    Bms Field Should Be    health    ${HEALTH_FRESH}
    Bms Field Should Be    fw6_faults    0
    Bms Field Should Be    fw6_inhibit    0
    Bms Field Should Be    fw6_source    ${SOURCE_BMS}
    Bms Field Should Be    fw6_voltage_mv    25600
    ${rx_dropped}=    Can Stat    can2_stats    rx_dropped
    Should Be Equal As Integers    ${rx_dropped}    0
    ${rx_rejected}=    Can Stat    can2_stats    rx_rejected
    Should Be Equal As Integers    ${rx_rejected}    0

Bad Frames Are Counted And Never Stored, Foreign Ones Never Arrive
    [Documentation]    Frames that the model injects as if the BMS had sent them: an unknown data ID (0x0A), a pack-voltage frame with six data bytes, one with SOC 100.1 %
    ...    are counted, each in its own counter, and change nothing in the stored pack voltage or SOC. Frames that are not of the BMS (another board number, the older
    ...    Daly layout 0x18..., a standard identifier) are rejected by the hardware filter of FDCAN2: the receive counter of the port does not move for them.
    Start Rig
    Run For    0.1
    ${before_unknown}=    Bms Field    rx_unknown_id
    ${before_length}=    Bms Field    rx_malformed_length
    ${before_range}=    Bms Field    rx_malformed_range
    ${before_pack}=    Bms Field    pack_dv
    ${before_rx}=    Can Stat    can2_stats    rx_frames
    ${board}=    Set Variable    ${BOARD['bms_board_number']}
    ${unknown_id}=    Evaluate    0x040A8000 | ${board}
    ${total0_id}=    Evaluate    0x04028000 | ${board}
    Execute Command    daly Inject ${unknown_id} "00 01 02 03 04 05 06 07" true
    Execute Command    daly Inject ${total0_id} "01 00 74 9A 03 6B" true
    Execute Command    daly Inject ${total0_id} "01 00 74 9A 03 E9 07 00" true
    Run For    0.05
    ${rx}=    Can Stat    can2_stats    rx_frames
    Should Be True    ${rx} - ${before_rx} >= 3    the three frames of the BMS did not arrive
    Bms Field Should Be    rx_unknown_id    ${{ ${before_unknown} + 1 }}
    Bms Field Should Be    rx_malformed_length    ${{ ${before_length} + 1 }}
    Bms Field Should Be    rx_malformed_range    ${{ ${before_range} + 1 }}
    Bms Field Should Be    pack_dv    ${before_pack}
    ${soc}=    Bms Field    soc_dpct
    Should Be True    ${soc} != 1001    a frame with SOC 100.1 percent was stored
    ${other_board}=    Evaluate    0x04028000 | (${board} % 127 + 1)
    Run Until Quiet Port
    ${before_rx}=    Can Stat    can2_stats    rx_frames
    Execute Command    daly Inject ${other_board} "01 00 74 9A 03 6B 07 00" true
    Execute Command    daly Inject 0x18900140 "01 00 74 9A 03 6B 07 00" true
    Execute Command    daly Inject 0x281 "01 00 74 9A 03 6B 07 00" false
    Run For    0.05
    ${rx}=    Can Stat    can2_stats    rx_frames
    Should Be Equal As Integers    ${rx}    ${before_rx}    a frame that is not of this BMS passed the hardware filter
    Bms Field Should Be    rx_other_board    0
    Bms Field Should Be    rx_not_bms    0

A Stale BMS After Three Missed Periods Is A Fault
    [Documentation]    The BMS is fresh and answering; the model then stops answering (queries are still counted). The fault bit BMS stale of FW-6 is set exactly when the age of the
    ...    last sign of life, as the firmware itself publishes it in the same pass (now minus the time of the last progress), is above stale periods times the poll period (3 x 1 s
    ...    by default): it is never set before and always set after, at every 10 ms sample. Between stale periods minus one and plus three queries went unanswered. The motion inhibit request is up, the source of the
    ...    voltage is the A input, and the fault clears once the BMS answers again.
    Start Rig
    Bms Field Should Be    fw6_faults    0
    ${queries0}=    Daly Value    QueriesReceived
    Execute Command    daly Silence true
    ${limit_us}=    Evaluate    ${BOARD['bms_stale_periods']} * ${BOARD['bms_poll_period_ms']} * 1000
    ${steps}=    Evaluate    int((${BOARD['bms_stale_periods']} + 2) * ${P} / 0.01)
    ${seen_at}=    Set Variable    ${-1}
    FOR    ${step}    IN RANGE    0    ${steps}
        Run For    0.01
        ${now}=    Bms Time    now_us
        ${progress}=    Bms Time    progress_us
        ${faults}=    Bms Field    fw6_faults
        ${stale}=    Evaluate    (${faults} & ${FAULT_STALE}) != 0
        ${age}=    Evaluate    ${now} - ${progress}
        ${expected}=    Evaluate    ${age} > ${limit_us}
        Should Be Equal    ${stale}    ${expected}    the stale fault is ${stale} at age ${age} us (limit ${limit_us} us)
        IF    ${stale} and ${seen_at} < 0
            ${seen_at}=    Set Variable    ${age}
        END
    END
    Should Be True    ${seen_at} > ${limit_us}    the stale fault never appeared
    Should Be True    ${seen_at} <= ${limit_us} + ${SLACK} * 1000000    the stale fault came late, at age ${seen_at} us
    ${queries1}=    Daly Value    QueriesReceived
    ${missed}=    Evaluate    ${queries1} - ${queries0}
    ${stale_periods}=    Set Variable    ${BOARD['bms_stale_periods']}
    Should Be True    ${stale_periods} - 1 <= ${missed} <= ${stale_periods} + 3    ${missed} queries went unanswered
    Bms Field Should Be    health    ${HEALTH_STALE}
    Bms Field Should Be    fw6_inhibit    1
    Bms Field Should Be    fw6_faults    ${FAULT_STALE}
    Bms Field Should Be    fw6_source    ${SOURCE_A}
    ${voltage}=    Bms Field    fw6_voltage_mv
    Should Be True    abs(${voltage} - 25600) <= 60    A reads ${voltage} mV for 25600
    Bms Field Should Be    fw6_stale_events    1
    Bms Field Should Be    queries_skipped    0
    Execute Command    daly Silence false
    Run Until Bms Field Is    fw6_faults    0    ${{ 2.5 * ${P} }}
    Bms Field Should Be    fw6_inhibit    0
    Bms Field Should Be    fw6_source    ${SOURCE_BMS}

A Frozen Life Counter Counts As Not Fresh
    [Documentation]    The BMS keeps answering every query but its Life counter stops: the replies arrive (the accepted counter grows, the repeats are counted), the pack voltage is
    ...    decoded, and the BMS is still stale after the stale limit with the fault and the inhibit request, and fresh again as soon as the counter moves. The rule is OFF in
    ...    the default build (owner, 18 Dec: until Evans has checked on the real Daly that Life rolls on every frame); this test runs on the image built with
    ...    OAMR_BMS_REQUIRE_LIFE_PROGRESS=1, the next one on the others.
    Skip If    ${BOARD['bms_require_life']} == 0    this image was built with the Life-counter rule off (the default)
    Start Rig
    Execute Command    daly FreezeLife true
    ${accepted0}=    Bms Field    id02
    Run Until Bms Field Is    fw6_faults    ${FAULT_STALE}    ${{ (${BOARD['bms_stale_periods']} + 2) * ${P} }}
    ${accepted1}=    Bms Field    id02
    Should Be True    ${accepted1} >= ${accepted0} + 2    the frozen replies did not keep arriving
    ${repeats}=    Bms Field    life_repeats
    Should Be True    ${repeats} >= 2    only ${repeats} repeats of the Life counter counted
    Bms Field Should Be    health    ${HEALTH_STALE}
    Bms Field Should Be    fw6_inhibit    1
    Bms Field Should Be    pack_dv    256
    Execute Command    daly FreezeLife false
    Run Until Bms Field Is    fw6_faults    0    ${{ 2.5 * ${P} }}
    Bms Field Should Be    health    ${HEALTH_FRESH}

A Frozen Life Counter Is Not A Fault While The Rule Is Off
    [Documentation]    The default build has the Life-counter rule off: the BMS keeps answering every query with a frozen Life counter, and for longer than the stale limit the BMS stays
    ...    fresh, no fault is raised and no inhibit is asked; the replies keep arriving and the pack voltage is decoded. (The rule itself is tested on the image that switches it on.)
    Skip If    ${BOARD['bms_require_life']} != 0    this image was built with the Life-counter rule on
    Start Rig
    Execute Command    daly FreezeLife true
    ${accepted0}=    Bms Field    id02
    Run For    ${{ (${BOARD['bms_stale_periods']} + 2) * ${P} }}
    ${accepted1}=    Bms Field    id02
    Should Be True    ${accepted1} >= ${accepted0} + 2    the frozen replies did not keep arriving
    Bms Field Should Be    health    ${HEALTH_FRESH}
    Bms Field Should Be    fw6_faults    0
    Bms Field Should Be    fw6_inhibit    0
    Bms Field Should Be    pack_dv    256
    Execute Command    daly FreezeLife false

Low Battery At Or Below The Threshold Raises The Fault And Recovers With The Hysteresis
    [Documentation]    BMS and A agree. One step above the threshold nothing happens. At the threshold of the build (22.4 V by default) the low-battery fault and the motion inhibit
    ...    request are up, from the BMS voltage; below it they stay; inside the recovery band (threshold plus the hysteresis) they stay; at threshold plus hysteresis they clear. The event
    ...    counter shows one event for the whole episode.
    ${low}=    Set Variable    ${BOARD['fw6_low_battery_mv']}
    ${hyst}=    Set Variable    ${BOARD['fw6_hysteresis_mv']}
    Start Rig    ${{ ${low} + 500 }}
    Bms Field Should Be    fw6_faults    0
    Set Pack Voltage    ${{ ${low} + 100 }}
    Run For    ${{ 1.6 * ${P} }}
    Bms Field Should Be    fw6_faults    0
    Bms Field Should Be    fw6_inhibit    0
    Set Pack Voltage    ${low}
    Run Until Bms Field Is    fw6_faults    ${FAULT_LOW}    ${{ 2.0 * ${P} }}
    Bms Field Should Be    fw6_inhibit    1
    Bms Field Should Be    fw6_source    ${SOURCE_BMS}
    Bms Field Should Be    fw6_voltage_mv    ${low}
    Bms Field Should Be    fw6_low_events    1
    Set Pack Voltage    ${{ ${low} - 100 }}
    Run For    ${{ 1.6 * ${P} }}
    Bms Field Should Be    fw6_faults    ${FAULT_LOW}
    Set Pack Voltage    ${{ ${low} + ${hyst} - 100 }}
    Run For    ${{ 1.6 * ${P} }}
    Bms Field Should Be    fw6_faults    ${FAULT_LOW}
    Bms Field Should Be    fw6_inhibit    1
    Set Pack Voltage    ${{ ${low} + ${hyst} }}
    Run Until Bms Field Is    fw6_faults    0    ${{ 2.0 * ${P} }}
    Bms Field Should Be    fw6_inhibit    0
    Bms Field Should Be    fw6_low_events    1

The A Input Backs Up A Stale BMS
    [Documentation]    The BMS stops answering: the stale fault is up and the voltage comes from the A input (source A). A at or below the threshold then gives the low-battery fault
    ...    too, and A above threshold plus hysteresis clears it again while the stale fault stays. With no A reading to trust the battery state is unknown: no source, the no-voltage fault and
    ...    the inhibit request (checked with the A input saturated: the model ADC at 45 V, above the full scale of 43.07 V).
    ${low}=    Set Variable    ${BOARD['fw6_low_battery_mv']}
    ${hyst}=    Set Variable    ${BOARD['fw6_hysteresis_mv']}
    Start Rig    25600
    Execute Command    daly Silence true
    Run Until Bms Field Is    fw6_faults    ${FAULT_STALE}    ${{ (${BOARD['bms_stale_periods']} + 2) * ${P} }}
    Bms Field Should Be    fw6_source    ${SOURCE_A}
    Set Battery Voltage    ${{ ${low} - 100 }}
    Run Until Bms Field Is    fw6_faults    ${{ ${FAULT_STALE} | ${FAULT_LOW} }}    1.0
    Bms Field Should Be    fw6_source    ${SOURCE_A}
    Bms Field Should Be    fw6_inhibit    1
    ${voltage}=    Bms Field    fw6_voltage_mv
    Should Be True    abs(${voltage} - (${low} - 100)) <= 60    A reads ${voltage} mV
    Set Battery Voltage    ${{ ${low} + ${hyst} + 100 }}
    Run Until Bms Field Is    fw6_faults    ${FAULT_STALE}    1.0
    Bms Field Should Be    fw6_inhibit    1
    Set Battery Voltage    45000
    Run Until Bms Field Is    a_valid    0    1.0
    Bms Field Should Be    fw6_source    ${SOURCE_NONE}
    ${faults}=    Bms Field    fw6_faults
    Should Be Equal As Integers    ${{ ${faults} & ${FAULT_NO_VOLTAGE} }}    ${FAULT_NO_VOLTAGE}
    Bms Field Should Be    fw6_inhibit    1

BMS And A That Disagree By More Than The Limit Are A Fault
    [Documentation]    BMS 25.6 V and A one limit plus 100 mV above it: the disagreement fault and the inhibit request, the voltage still from the BMS; back in agreement it clears.
    ${limit}=    Set Variable    ${BOARD['fw6_disagree_mv']}
    Start Rig    25600
    Set Battery Voltage    ${{ 25600 + ${limit} + 100 }}
    Run Until Bms Field Is    fw6_faults    ${FAULT_DISAGREE}    1.0
    Bms Field Should Be    fw6_inhibit    1
    Bms Field Should Be    fw6_source    ${SOURCE_BMS}
    ${difference}=    Bms Field    fw6_difference_mv
    Should Be True    abs(${difference} - (${limit} + 100)) <= 60    the difference is ${difference} mV
    Set Battery Voltage    25600
    Run Until Bms Field Is    fw6_faults    0    1.0
    Bms Field Should Be    fw6_inhibit    0
    Bms Field Should Be    fw6_disagree_events    1

FDCAN1 Is Not Disturbed By The BMS Traffic And FDCAN3 Carries Only The Lift Link
    [Documentation]    With the BMS polled and answering on FDCAN2 and the ZLAC model on FDCAN1: the drive path boots to "configured, disabled" with no fault, every frame on FDCAN1 is
    ...    either the firmware's (its transmit counter) or the drive's (the model's counter), nothing was dropped or refused on either port, FDCAN2 carries only the query and the BMS
    ...    replies, and FDCAN3 (the lift bus, Phase 3) carries only the frames of the lift link: the heartbeat 0x701, the permit 0x410, the NMT start 0x000 and the frames of the CTL-017
    ...    model (0x710, 0x190, 0x290, 0x090), never a lift command (0x210, 0x310) or an SDO.
    Start Rig
    FOR    ${step}    IN RANGE    0    1000
        ${base}=    Symbol Address    board_drive_record
        ${state}=    Read Word    ${{ ${base} + ${DRIVE_STATE_AT} }}
        IF    ${state} == ${DRIVE_CONFIGURED}    BREAK
        Run For    0.02
    END
    Should Be Equal As Integers    ${state}    ${DRIVE_CONFIGURED}    the drive path did not reach configured
    Run For    3.0
    ${base}=    Symbol Address    board_drive_record
    ${fault}=    Read Word    ${{ ${base} + ${DRIVE_FAULT_AT} }}
    Should Be Equal As Integers    ${fault}    0
    ${sent1}=    Can Stat    can1_stats    tx_ok
    ${drive_sent}=    Monitor Number    zlac FramesSent
    ${seen1}=    Monitor Number    can1mon FrameCount
    Should Be Equal As Integers    ${seen1}    ${{ ${sent1} + ${drive_sent} }}
    FOR    ${symbol}    IN    can1_stats    can2_stats
        FOR    ${field}    IN    rx_dropped    rx_rejected    tx_full    tx_error    bus_off
            ${value}=    Can Stat    ${symbol}    ${field}
            Should Be Equal As Integers    ${value}    0    ${symbol}.${field}
        END
    END
    ${sent2}=    Can Stat    can2_stats    tx_ok
    ${queries}=    Daly Value    QueriesReceived
    ${replies}=    Daly Value    FramesSent
    ${seen2}=    Monitor Number    can2mon FrameCount
    Should Be Equal As Integers    ${sent2}    ${queries}
    Should Be Equal As Integers    ${seen2}    ${{ ${queries} + ${replies} }}
    Daly Value Should Be    OtherFramesReceived    0
    ${ids}=    Execute Command    can3mon IdCounts
    ${seen3}=    Evaluate    {int(i): int(c) for i, c in re.findall(r'([0-9]+):([0-9]+);', $ids)}    modules=re
    ${others}=    Evaluate    {i: c for i, c in $seen3.items() if i not in (0x000, 0x701, 0x410, 0x710, 0x190, 0x290, 0x090)}
    Should Be Empty    ${others}    frames on the lift bus that are not the lift link's: ${others}
    Should Be True    ${seen3}.get(0x701, 0) >= 1 and ${seen3}.get(0x410, 0) >= 1    the lift link did not run (heartbeat and permit): ${seen3}
    Bms Field Should Be    health    ${HEALTH_FRESH}
