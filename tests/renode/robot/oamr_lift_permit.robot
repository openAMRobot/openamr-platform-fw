*** Settings ***
Documentation     The lift permit, the CTL-017 link and the base motion interlock of the STM32H723 base controller (lane H, Phase 3) in Renode 1.17.1.
...               The ELF is the one that is flashed (OAMR_ELF); nothing in it is specific to Renode. The node on the lift bus is the model of CTL-017
...               (tests/renode/models/OamrCtl017Model.cs, after the contract of openamr-upperbody-fw docs/ctl017_permit_contract.md); the ArmStatus comes from the
...               feeder (OamrArmFeeder.cs) that stands in for the micro-ROS adapter. Needs two human approvals, one of them Evans: nothing is powered with it
...               before. See docs/safety/h723-lift-permit.md for what these tests prove and what they do not.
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
${ZLAC_COMM_LOSS}        %{OAMR_ZLAC_COMM_LOSS_MS=}
${ZLAC_REGEN_3}          %{OAMR_ZLAC_REGEN_3_DV=}
${ZLAC_REGEN_4}          %{OAMR_ZLAC_REGEN_4_DV=}
# The whole-number CMake cache variables of the image under test (NAME=VALUE, space separated), for the numbers of the firmware's own headers.
${BUILD_DEFS}            %{OAMR_BUILD_DEFS=}
${OUT}                   %{OAMR_RENODE_OUT=${REPO}/build/renode}
${BOOT_LIMIT}            0.3
# board_drive_record: state at byte 32 (board_drive_state_t: 2 = configured, disabled).
${DRIVE_STATE_AT}        32
${STATE_CONFIGURED}      2
# The host interface (board_host_if, oamr_host_if_t, 24 bytes since 18 Dec): twist at 0 and 4, cmd_seq at 8, host_hb_seq at 12, enable_seq at 16, fault_reset_seq at 20 (not used here); the supervisor state is word 2
# of board_motion_record (board_motion.h) and 2 is "enabled".
${HOST_IF_SIZE}          24
${HOST_CMD_AT}           8
${HOST_HB_AT}            12
${HOST_ENABLE_AT}        16
${HOST_FAULT_RESET_AT}   20
# OAMR_LIFT_BLOCK_* of oamr/lift_blocking.h: the bits of board_lift_record.blocking_mask.
${BLOCK_DRIVE_RECORD}    1
${BLOCK_Y32}             2
${BLOCK_BUS_OFF}         4
${BLOCK_FW6}             8
${BLOCK_SUPERVISOR}      16
${BLOCK_DRIVE_FAULT}     32
${BLOCK_MOTION_VIEW}     64
${BLOCK_HOST}            128
${MOTION_SUP_STATE_AT}   8
${SUP_ENABLED}           2
${HOST_STEP}             0.02
# board_sense_t (the symbol latest): time_us at byte 8, 32 bytes.
${SENSE_STRUCT_SIZE}     32
${SENSE_TIME_AT}         8
# The lift permit's reason codes on the wire (I8 Lift Permit design v0, the contract section 4.6).
${R_NONE}                0
# BaseAuxStatus.lift_permit (OBS_*, firmware/base_status) and oamr_base_stop_evidence_t (firmware/safety/include/oamr/base_permit.h)
${OBS_UNKNOWN}           0
${OBS_NO}                1
${OBS_YES}               2
${EVIDENCE_MOVING}       1
${EVIDENCE_STOPPED}      3
${R_UNKNOWN}             1
${R_BASE_MOVING}         2
${R_FEEDBACK_INVALID}    3
${R_ARM_MISSING}         4
${R_ARM_STALE}           5
${R_ARM_POSE}            6
${R_ARM_MOTION}          7
${R_ARM_FAULT}           8
${R_BASE_FAULT}          9
${R_LINK_LOST}           10
# oamr_interlock_decision_t
${IL_ALLOW}              0
${IL_ALLOW_BENCH}        1
${IL_DENY_MISSING}       3
${IL_DENY_STALE}         4
${IL_DENY_POSE}          5
${IL_DENY_MOTION}        6
${IL_DENY_FAULT}         7
# The unknown-report window of the image (OAMR_LIFT_UNKNOWN_HOLD_MS, 1000 ms) and the stale time of the arm evidence (200 ms) come from board.json.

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
    Log To Console    ELF ${ELF} SHA-256 ${sha} bench profile ${board['lift_bench_no_arms']} deploy profile ${board['lift_deploy_profile']}
    Set Suite Metadata    ELF SHA-256    ${sha}
    Set Suite Metadata    Bench profile (no arms fitted)    ${board['lift_bench_no_arms']}
    Set Suite Metadata    Deploy profile    ${board['lift_deploy_profile']}
    # The record layout: the field names of board_lift_record_t in the header, in order, 32 bits each (an array counts its elements).
    ${header}=    Get File    ${REPO}/boards/stm32/OpenAMRobot/App/Inc/board_lift.h
    ${offsets}=    Evaluate    (lambda fields: {n: 4 * sum(1 if not c else int(c) for _, c in fields[:i]) for i, (n, c) in enumerate(fields)})(re.findall(r'^ *uint32_t ([a-z0-9_]+)(?:[[]([0-9]+)[]])?;', re.search(r'typedef struct [{](.*?)[}] board_lift_record_t;', $header, re.S).group(1), re.M))    modules=re
    Set Suite Variable    ${LIFT_AT}    ${offsets}
    # The status record (board_base_record, BOARD_BASE_REC_* of board_base_status.h): the state that /base/status and /base/aux_status are filled from.
    ${base_header}=    Get File    ${REPO}/boards/stm32/OpenAMRobot/App/Inc/board_base_status.h
    ${base_at}=    Evaluate    {m.group(1).lower(): int(m.group(2)) for m in re.finditer(r'BOARD_BASE_REC_([A-Z0-9_]+) = ([0-9]+)', $base_header)}    modules=re
    Set Suite Variable    ${BASE_AT}    ${base_at}
    ${words}=    Evaluate    sum(1 if not c else int(c) for _, c in re.findall(r'^ *uint32_t ([a-z0-9_]+)(?:[[]([0-9]+)[]])?;', re.search(r'typedef struct [{](.*?)[}] board_lift_record_t;', $header, re.S).group(1), re.M))    modules=re
    Should Be Equal As Integers    ${board['symbols']['board_lift_record']['size']}    ${{ 4 * ${words} }}    msg=board_lift_record_t has another size than its header says
    Should Be Equal As Integers    ${board['symbols']['arm_status_if']['size']}    68    msg=oamr_arm_status_if_t has changed size: the feeder writes 17 words
    Should Be Equal As Integers    ${board['symbols']['board_host_if']['size']}    ${HOST_IF_SIZE}    msg=oamr_host_if_t has changed size

Create Board
    Create Board Without Battery
    Set Battery Ok

Create Board Without Battery
    [Documentation]    The machine as the script builds it, with a live host (the host heartbeat of the base controller every 100 ms) and with the battery sources of FW-6 not set: FW-6 has no
    ...    valid state and inhibits motion (board_bms_motion_inhibit()), which since the 19 Dec spot-check also withdraws the lift permit.
    Create Machine
    Start Host Beat

Create Board Without Host Beat
    [Documentation]    The machine with a healthy battery and NO host: the host heartbeat has never been seen (the observer of the host interface), which is the eighth cause that blocks the lift permit.
    Create Machine
    Set Battery Ok

Start Host Beat
    [Documentation]    The host of step 2.4, as a test instrument: a new host_hb_seq every 100 ms of virtual time (the observer of the firmware wants a changed counter within 500 ms).
    ${address}=    Symbol Address    board_host_if
    Execute Command    arms HostBeatStart ${address} 100

Stop Host Beat
    Execute Command    arms HostBeatStop

Create Machine
    Reset Emulation
    Execute Command    $repo=@${REPO}
    Execute Command    $elf=@${ELF}
    Execute Command    $board=@${OUT}/oamr_h723_board.repl
    Execute Script     ${REPO}/tests/renode/stm32h723.resc

Set Battery
    [Documentation]    The battery at the voltage given (millivolts) on both sources of FW-6: the model ADC channel of A through its divider, and the Daly BMS model (which shows 0.1 V).
    [Arguments]    ${mv}
    ${sense}=    Set Variable    ${BOARD['sense']}
    ${pin_uv}=    Evaluate    round(${mv} * 1000 * ${sense['r_bottom']} / (${sense['r_top']} + ${sense['r_bottom']}))
    Execute Command    sysbus.adc1 SetVoltage ${pin_uv} ${BOARD['adc'][0]['channel']}
    Execute Command    daly SetPackMillivolts ${mv}

Set Battery Ok
    [Documentation]    Every board starts with a healthy battery (25.6 V) on both sources of FW-6: without it FW-6 has no state yet and inhibits motion (board_bms_motion_inhibit()), and the permit tests that move the base could not enable the drive.
    Set Battery    25600

Symbol Address
    [Documentation]    The address of a symbol of the ELF, from board.json (the monitor forgets the symbols of the ELF after a reset of the machine).
    [Arguments]    ${name}
    RETURN    ${BOARD['symbols']['${name}']['address']}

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

Virtual Time
    ${out}=    Execute Command    machine GetTimeSourceInfo
    ${seconds}=    Evaluate    (lambda m: int(m.group(1)) * 3600 + int(m.group(2)) * 60 + int(m.group(3)) + float('0.' + m.group(4)))(re.search(r'Elapsed Virtual Time: ([0-9]+):([0-9]+):([0-9]+)[.]([0-9]+)', $out))    modules=re
    RETURN    ${seconds}

Last Sample Microseconds
    ${base}=    Symbol Address    latest
    ${low}=    Read Word    ${{ ${base} + ${SENSE_TIME_AT} }}
    ${high}=    Read Word    ${{ ${base} + ${SENSE_TIME_AT} + 4 }}
    RETURN    ${{ ${high} * 4294967296 + ${low} }}

Run To Main Loop
    [Documentation]    Runs in 1 ms steps of virtual time until the first pass of the main loop has stamped a time into the A reading (as oamr_boot.robot does).
    FOR    ${step}    IN RANGE    1    ${{ int(${BOOT_LIMIT} * 1000) + 1 }}
        Run For    0.001
        ${sampled}=    Last Sample Microseconds
        IF    ${sampled} > 0    BREAK
    END
    Should Be True    ${sampled} > 0    the main loop did not start within ${BOOT_LIMIT} s of virtual time

Drive State
    ${base}=    Symbol Address    board_drive_record
    ${value}=    Read Word    ${{ ${base} + ${DRIVE_STATE_AT} }}
    RETURN    ${value}

Boot To Configured
    [Documentation]    Boot, then until the ZLAC path is configured and disabled (the drive started, its feedback running). Fails after 5 s.
    Run To Main Loop
    FOR    ${step}    IN RANGE    250
        ${state}=    Drive State
        IF    ${state} == ${STATE_CONFIGURED}    RETURN
        Run For    0.02
    END
    ${state}=    Drive State
    Should Be Equal As Integers    ${state}    ${STATE_CONFIGURED}    the drive path did not reach "configured" within 5 s

Lift Record
    [Documentation]    A word of board_lift_record (board_lift.h); the field is the name of the member.
    [Arguments]    ${field}
    ${base}=    Set Variable    ${BOARD['symbols']['board_lift_record']['address']}
    ${value}=    Read Word    ${{ ${base} + $LIFT_AT[$field] }}
    RETURN    ${value}

Lift Record Should Be
    [Arguments]    ${field}    ${expected}
    ${value}=    Lift Record    ${field}
    Should Be Equal As Integers    ${value}    ${expected}    board_lift_record.${field}

Ctl
    [Documentation]    A getter of the CTL-017 model (printed in hex by Renode).
    [Arguments]    ${name}
    ${value}=    Monitor Number    ctl017 ${name}
    RETURN    ${value}

Base Boot Id
    [Documentation]    The I8 boot_id of /base/status (word 2 of board_base_record, BOARD_BASE_REC_BOOT_ID of board_base_status.h): the permit frame carries its low 16 bits.
    ${base}=    Set Variable    ${BOARD['symbols']['board_base_record']['address']}
    ${value}=    Read Word    ${{ ${base} + 8 }}
    RETURN    ${value}

Zlac Value
    [Arguments]    ${name}
    ${value}=    Monitor Number    zlac ${name}
    RETURN    ${value}

Board Input
    [Arguments]    ${name}
    FOR    ${input}    IN    @{BOARD['inputs']}
        IF    '${input['name']}' == '${name}'    RETURN    ${input}
    END
    Fail    no input ${name} in the board table

Drive Y32 Contacts
    [Documentation]    PC8 to the level of "closed" or "open" contacts (board.json y32_closed_level, from the header).
    [Arguments]    ${contacts}
    ${high}=    Evaluate    bool(${BOARD['y32_closed_level']}) == ($contacts == 'closed')
    ${input}=    Board Input    Y32_IN
    Execute Command    sysbus.gpioPort${input['port']} OnGPIO ${input['pin']} ${high}

Arms Start
    [Documentation]    The feeder writes a fresh ArmStatus message (both arms STOWED, idle, healthy, session 7) every 50 ms from now on.
    ${address}=    Symbol Address    arm_status_if
    Execute Command    arms Start ${address} 50

Base Record
    [Documentation]    A word of board_base_record (board_base_status.h, BOARD_BASE_REC_* in lower case).
    [Arguments]    ${field}
    ${base}=    Set Variable    ${BOARD['symbols']['board_base_record']['address']}
    ${value}=    Read Word    ${{ ${base} + 4 * ${BASE_AT}[${field}] }}
    RETURN    ${value}

Base Record Should Be
    [Arguments]    ${field}    ${expected}
    ${value}=    Base Record    ${field}
    Should Be Equal As Integers    ${value}    ${expected}    board_base_record.${field}

Step Until Lift Record
    [Documentation]    Runs in steps (10 ms by default) until a word of board_lift_record has the value; fails after the limit. Returns the virtual seconds used. The emulation is paused
    ...    BETWEEN INSTRUCTIONS, which can be inside the firmware's update of the record (the words are written one after the other in one pass): when the word has the value, the
    ...    emulation runs 2 ms more (a few passes), so that the pass that wrote it is complete and the other words of the record belong to the same pass (a counter read right after
    ...    the state word was seen to be one pass old once: "withdrawals" 0 after "permit" 0).
    [Arguments]    ${field}    ${value}    ${limit}    ${step}=0.01
    ${steps}=    Evaluate    int(round(${limit} / ${step}))
    FOR    ${i}    IN RANGE    ${steps}
        ${now}=    Lift Record    ${field}
        IF    ${now} == ${value}
            Run For    0.002
            RETURN    ${{ ${i} * ${step} }}
        END
        Run For    ${step}
    END
    ${now}=    Lift Record    ${field}
    Should Be Equal As Integers    ${now}    ${value}    board_lift_record.${field} did not reach ${value} within ${limit} s
    RETURN    ${limit}

Step Until Ctl
    [Arguments]    ${name}    ${value}    ${limit}    ${step}=0.005
    ${steps}=    Evaluate    int(round(${limit} / ${step}))
    FOR    ${i}    IN RANGE    ${steps}
        ${now}=    Ctl    ${name}
        IF    ${now} == ${value}    RETURN    ${{ ${i} * ${step} }}
        Run For    ${step}
    END
    ${now}=    Ctl    ${name}
    Should Be Equal As Integers    ${now}    ${value}    the CTL-017 model's ${name} did not reach ${value} within ${limit} s
    RETURN    ${limit}

Granted Base
    [Documentation]    Y32 closed, the drive configured, fresh STOWED arms, the CTL-017 model on the bus: runs until the firmware's permit flag is 1 and the model
    ...    of CTL-017 holds a valid permit. Returns nothing; fails after 8 s.
    Drive Y32 Contacts    closed
    Boot To Configured
    Arms Start
    Step Until Lift Record    permit    1    8.0
    Step Until Ctl    PermitValid    1    1.0
    Lift Record Should Be    reason_wire    ${R_NONE}

Require Deploy Image
    Skip If    ${BOARD['lift_bench_no_arms']} == 1    this image is the bench image ("no arms fitted")

Require Bench Image
    Skip If    ${BOARD['lift_bench_no_arms']} == 0    this image is a deploy image

Require Motion Image
    Skip If    ${BOARD['zlac_rulings_approved']} == 0 or ${BOARD['bringup_test_values']} == 0    this image was not built with the motion test settings and the rulings approved

Can3 Ids
    [Documentation]    The identifiers the monitor of the lift bus has seen, with their counts (the whole run).
    ${ids}=    Execute Command    can3mon IdCounts
    ${seen}=    Evaluate    {int(i): int(c) for i, c in re.findall(r'([0-9]+):([0-9]+);', $ids)}    modules=re
    RETURN    ${seen}

The Base Sent No Lift Command
    [Documentation]    Of everything the base controller put on the lift bus, nothing is a lift command: no RPDO1 (0x210), no RPDO2 (0x310), no SDO (0x600 to 0x67F), and no
    ...    NMT command but the start of node 0x10: the identifiers seen are the link's own (0x701 heartbeat, 0x410 permit, 0x000 NMT start) and the node's (0x710, 0x190, 0x290,
    ...    0x090). The model itself never started a lift move.
    ${seen}=    Can3 Ids
    ${others}=    Evaluate    {i: c for i, c in $seen.items() if i not in (0x000, 0x701, 0x410, 0x710, 0x190, 0x290, 0x090)}
    Should Be Empty    ${others}    frames on the lift bus that are not the lift link's or the node's: ${others}
    ${moves}=    Ctl    Moves
    Should Be Equal As Integers    ${moves}    0    the lift model started a move
    ${cmd}=    Ctl    CmdResult
    Should Be Equal As Integers    ${cmd}    255    the lift model saw a command (cmd_result is not "none since start-up")

Blocking Cause Should Be Set
    [Arguments]    ${bit}
    ${mask}=    Lift Record    blocking_mask
    Should Be True    ${mask} & ${bit}    blocking_mask is ${mask}: the cause ${bit} is not set

Blocking Cause Should Be Clear
    [Arguments]    ${bit}
    ${mask}=    Lift Record    blocking_mask
    Should Be Equal As Integers    ${{ ${mask} & ${bit} }}    0    blocking_mask is ${mask}: the cause ${bit} is set

Host Write
    [Arguments]    ${offset}    ${value}
    Execute Command    sysbus WriteDoubleWord ${{ ${BOARD['symbols']['board_host_if']['address']} + ${offset} }} ${value}

Host Bump
    [Arguments]    ${offset}
    ${address}=    Evaluate    ${BOARD['symbols']['board_host_if']['address']} + ${offset}
    ${value}=    Read Word    ${address}
    Execute Command    sysbus WriteDoubleWord ${address} ${{ (${value} + 1) & 0xFFFFFFFF }}

Host Set Twist
    [Arguments]    ${linear}    ${angular}
    ${words}=    Evaluate    list(struct.unpack('<II', struct.pack('<ff', ${linear}, ${angular})))    modules=struct
    Host Write    0    ${words}[0]
    Host Write    4    ${words}[1]

Host Run
    [Documentation]    Virtual time in steps of HOST_STEP; at each step the host bumps its heartbeat and /cmd_vel counters (the host of step 2.4 does the same).
    [Arguments]    ${seconds}
    ${steps}=    Evaluate    int(round(${seconds} / ${HOST_STEP}))
    FOR    ${step}    IN RANGE    ${steps}
        Host Bump    ${HOST_HB_AT}
        Host Bump    ${HOST_CMD_AT}
        Run For    ${HOST_STEP}
    END

Motion Record Word
    [Documentation]    A word of board_motion_record by its index (BOARD_MOTION_REC_* of board_motion.h).
    [Arguments]    ${index}
    ${base}=    Set Variable    ${BOARD['symbols']['board_motion_record']['address']}
    ${value}=    Read Word    ${{ ${base} + 4 * ${index} }}
    RETURN    ${value}

Supervisor State
    ${base}=    Set Variable    ${BOARD['symbols']['board_motion_record']['address']}
    ${value}=    Read Word    ${{ ${base} + ${MOTION_SUP_STATE_AT} }}
    RETURN    ${value}

Enable The Drive
    [Documentation]    The host is alive (a zero /cmd_vel), one enable request, then until the supervisor is enabled (what the host of step 2.4 will do). The drive is configured.
    Host Set Twist    0.0    0.0
    Host Run    0.1
    Host Bump    ${HOST_ENABLE_AT}
    FOR    ${step}    IN RANGE    50
        ${state}=    Supervisor State
        IF    ${state} == ${SUP_ENABLED}    RETURN
        Host Run    ${HOST_STEP}
    END
    ${state}=    Supervisor State
    ${base}=    Set Variable    ${BOARD['symbols']['board_motion_record']['address']}
    ${why}=    Create List
    ${bms}=    Set Variable    ${BOARD['symbols']['board_bms_record']['address']}
    FOR    ${name}    IN    fw6_faults    fw6_source    fw6_voltage_mv    fw6_inhibit    bms_valid    bms_mv    a_valid    a_mv    polls
        ${value}=    Read Word    ${{ ${bms} + ${BOARD['bms_record']}[${name}] }}
        Append To List    ${why}    bms.${name}=${value}
    END
    FOR    ${name}    ${index}    IN
    ...    last_reject    4
    ...    enables_rejected    6
    ...    enables_ignored    7
    ...    y32    14
    ...    host_alive    15
    ...    cmd_fresh    16
    ...    enable_requests_seen    19
    ...    fault_latched    54
    ...    permit_deny_mask    60
    ...    battery_inhibit    61
    ...    standstill    62
        ${value}=    Read Word    ${{ ${base} + 4 * ${index} }}
        Append To List    ${why}    ${name}=${value}
    END
    Should Be Equal As Integers    ${state}    ${SUP_ENABLED}    the supervisor did not enable the drive within 1 s: ${why}

A Missing Condition Denies
    [Arguments]    ${missing}    ${reason}    ${stopped}
    Require Deploy Image
    Create Board
    IF    '${missing}' != 'y32'
        Drive Y32 Contacts    closed
    ELSE
        Drive Y32 Contacts    open
    END
    IF    '${missing}' == 'link'
        Execute Command    ctl017 Silence true
    END
    IF    '${missing}' == 'wheels'
        Execute Command    zlac Silence true
    END
    IF    '${missing}' != 'arms'
        Arms Start
    END
    IF    '${missing}' == 'wheels'
        Run To Main Loop
        Run For    4.0
    ELSE
        Boot To Configured
        Run For    3.0
    END
    Lift Record Should Be    permit    0
    Lift Record Should Be    reason_wire    ${reason}
    Lift Record Should Be    base_stopped    ${stopped}
    Lift Record Should Be    grants    0

A Loss Withdraws
    [Arguments]    ${name}    ${trigger}    ${reason}    ${within}
    Require Deploy Image
    Create Board
    Log To Console    loss: ${name}
    Granted Base
    ${withdrawals}=    Lift Record    withdrawals
    ${seq_before}=    Lift Record    permit_seq
    IF    '${trigger}' == 'Y32 open'
        Drive Y32 Contacts    open
    ELSE
        Execute Command    ${trigger}
    END
    Step Until Lift Record    permit    0    ${within}    0.002
    Lift Record Should Be    reason_wire    ${reason}
    ${after}=    Lift Record    withdrawals
    Should Be Equal As Integers    ${after}    ${{ ${withdrawals} + 1 }}
    Run For    0.02
    ${frames}=    Lift Record    permit_withdraw_frames
    Should Be True    ${frames} >= 1    no withdrawal frame was sent
    # Accepted is not delivered (finding H3, 19 Dec spot-check): the controller reports the transmission of every deny that was accepted, and none was lost or cancelled.
    Step Until Lift Record    permit_withdraw_transmitted    ${frames}    0.1    0.005
    Lift Record Should Be    permit_withdraw_lost    0
    Lift Record Should Be    deny_inflight    0
    ${flag}=    Ctl    LastFlag
    IF    '${name}' not in ('link_silent', 'link_node_restart', 'link_not_operational')
        Should Be Equal As Integers    ${flag}    0    the last permit frame the node saw still has the flag set
    END
    IF    '${name}' != 'link_silent'
        Step Until Ctl    PermitValid    0    0.1
    END
    The Base Sent No Lift Command

A Loss Blocks The Targets
    [Arguments]    ${loss}    ${decision}    ${restore}    ${settle}
    Execute Command    ${loss}
    Host Run    ${settle}
    Lift Record Should Be    interlock    ${decision}
    ${n1}=    Zlac Value    RpdoNonZeroFrames
    Host Run    0.5
    ${n2}=    Zlac Value    RpdoNonZeroFrames
    Should Be Equal As Integers    ${n2}    ${n1}    velocity targets reached the drive while "${loss}" held
    IF    '${restore}' == 'arms Start'
        Arms Start
    ELSE
        Execute Command    ${restore}
    END
    Host Run    0.5
    ${n3}=    Zlac Value    RpdoNonZeroFrames
    Should Be True    ${n3} > ${n2}    the targets did not flow again after "${restore}"
    Lift Record Should Be    interlock    ${IL_ALLOW}

*** Test Cases ***
Boot Denies The Permit With UNKNOWN And Sends A Frame Every 50 Ms
    [Documentation]    From the first pass the base controller sends the permit frame on RPDO3 of node 0x10 (0x410): flag 0 and reason UNKNOWN while it knows nothing
    ...    (no arms, the first second), the boot identity of the record in every frame, the sequence counting up by one per frame, one frame every 50 ms (the loop passes
    ...    take up to a few milliseconds of the model's time, so each interval is allowed 10 ms either way and the mean must be 50 ms within 1 ms). The record holds the
    ...    settings of the build's own header. The node model sees only OPERATIONAL frames: the base starts it with NMT start after it has heard its pre-operational heartbeat.
    Require Deploy Image
    Run To Main Loop
    Run For    0.05
    Lift Record Should Be    magic    ${0x4C494654}
    Lift Record Should Be    version    2
    Lift Record Should Be    node_id    ${BOARD['lift_node_id']}
    Lift Record Should Be    permit_cob_id    ${BOARD['lift_permit_cob_id']}
    Lift Record Should Be    permit_period_ms    ${BOARD['lift_permit_period_ms']}
    Lift Record Should Be    permit_stale_ms    ${BOARD['lift_permit_stale_ms']}
    Lift Record Should Be    hb_consumer_ms    ${BOARD['lift_hb_consumer_ms']}
    Lift Record Should Be    hb_producer_ms    ${BOARD['lift_hb_producer_ms']}
    Lift Record Should Be    status_timeout_ms    ${BOARD['lift_status_timeout_ms']}
    Lift Record Should Be    arm_stale_ms    ${BOARD['lift_arm_stale_ms']}
    Lift Record Should Be    unknown_hold_ms    ${BOARD['lift_unknown_hold_ms']}
    Lift Record Should Be    bench_no_arms    ${BOARD['lift_bench_no_arms']}
    Lift Record Should Be    deploy_profile    ${BOARD['lift_deploy_profile']}
    Lift Record Should Be    can_started    1
    Lift Record Should Be    init_fault    0
    Lift Record Should Be    permit    0
    Lift Record Should Be    reason_wire    ${R_UNKNOWN}
    Should Be Equal As Integers    ${BOARD['lift_permit_period_ms']}    50
    Run For    0.8
    Lift Record Should Be    permit    0
    Lift Record Should Be    reason_wire    ${R_UNKNOWN}
    ${boot_id}=    Lift Record    boot_id
    ${base_boot}=    Base Boot Id
    Should Be Equal As Integers    ${boot_id}    ${base_boot}    the boot identity of the permit is not the boot_id of /base/status
    ${log}=    Execute Command    ctl017 PermitLog
    ${frames}=    Evaluate    [tuple(int(x) for x in f) for f in re.findall(r'([0-9]+):([0-9]+):([0-9]+):([0-9]+):([0-9]+):([0-9]+);', $log)]    modules=re
    ${count}=    Evaluate    len($frames)
    Should Be True    ${count} >= 8    the model of CTL-017 logged only ${count} permit frames in 0.85 s
    FOR    ${frame}    IN    @{frames}
        Should Be Equal As Integers    ${frame}[1]    0    a frame with the flag set before any evidence
        Should Be Equal As Integers    ${frame}[4]    ${R_UNKNOWN}    the reason of a boot frame
        Should Be Equal As Integers    ${frame}[2]    ${{ ${boot_id} & 0xFFFF }}    the boot identity of the frame is not the record's
    END
    ${steps}=    Evaluate    [(b[3] - a[3]) for a, b in zip($frames, $frames[1:])]
    ${gaps}=    Evaluate    [(b[0] - a[0]) for a, b in zip($frames, $frames[1:])]
    Should Be True    all(s == 1 for s in ${steps})    the sequence does not count up by one: ${steps}
    Should Be True    all(40 <= g <= 60 for g in ${gaps})    a permit frame period outside 40 to 60 ms: ${gaps}
    ${mean}=    Evaluate    sum($gaps) / len($gaps)
    Should Be True    49.0 <= ${mean} <= 51.0    the mean period of the permit frames is ${mean} ms
    # Every frame the firmware sent is on the bus and none was refused.
    ${seen}=    Can3 Ids
    ${sent}=    Lift Record    permit_frames
    Should Be Equal As Integers    ${seen}[${1040}]    ${sent}    the monitor and the firmware disagree on the permit frames
    Lift Record Should Be    permit_tx_failed    0
    Should Be True    ${sent} >= ${count}
    The Base Sent No Lift Command

The Permit Is Denied Whenever One Condition Is Missing
    [Documentation]    From boot, with everything else in order (Y32 closed, the drive configured, arms STOWED and fresh, the node alive): remove one condition and the permit is
    ...    never granted, with the reason of that condition once the first second has passed (the unknown window reports UNKNOWN before it). The base is stopped for
    ...    longer than the hold in every case that has wheel feedback (base_stopped).
    [Template]    A Missing Condition Denies
    arms      ${R_ARM_MISSING}     1
    link      ${R_LINK_LOST}       1
    wheels    ${R_FEEDBACK_INVALID}    0
    y32       ${R_BASE_FAULT}      1

Grant Needs The Hold Time And Fresh STOWED Idle Arms
    [Documentation]    The base is stopped from the start. Without ArmStatus the permit is denied (ARM_STATUS_MISSING) while base_stopped is already 1. The first ArmStatus message
    ...    grants it within one message period, the frame carries flag 1 and reason NONE, and the node model holds a valid permit; its reason copy is 0. Before the grant
    ...    the base was stopped for at least the hold time (E-01 rev 5, 500 ms).
    Require Deploy Image
    Drive Y32 Contacts    closed
    Boot To Configured
    ${t_start}=    Virtual Time
    Run For    1.5
    Lift Record Should Be    permit    0
    Lift Record Should Be    reason_wire    ${R_ARM_MISSING}
    Lift Record Should Be    base_stopped    1
    Lift Record Should Be    link_alive    1
    Lift Record Should Be    arm_messages    0
    Arms Start
    ${used}=    Step Until Lift Record    permit    1    0.5    0.005
    Should Be True    ${used} <= 0.12    the first ArmStatus message did not grant the permit within 120 ms (${used} s)
    Step Until Ctl    PermitValid    1    0.3
    Lift Record Should Be    reason_wire    ${R_NONE}
    ${flag}=    Ctl    LastFlag
    Should Be Equal As Integers    ${flag}    1
    ${reason}=    Ctl    ReasonCopy
    Should Be Equal As Integers    ${reason}    0
    ${now}=    Virtual Time
    Should Be True    ${now} - ${t_start} >= 1.5    the grant came before the evidence could have been complete
    The Base Sent No Lift Command

Each Loss Withdraws The Permit At Once With Its Reason
    [Documentation]    From a granted permit (and the node model holding it), one loss at a time. The firmware's flag goes to 0 with the reason of the loss within the stated time, a
    ...    withdrawal frame is sent at once, and the node model drops the permit on that frame. ArmStatus that is merely stale (the feeder stops) is withdrawn 200 ms after its
    ...    last message (the arm freshness limit); the others when the next message or heartbeat shows the loss.
    [Template]    A Loss Withdraws
    arm_stale             arms Stop                       ${R_ARM_STALE}      0.30
    arm_pose_left_carry   arms LeftPose 2                 ${R_ARM_POSE}       0.12
    arm_pose_right_other  arms RightPose 3                ${R_ARM_POSE}       0.12
    arm_pose_unknown      arms LeftPose 0                 ${R_ARM_POSE}       0.12
    arm_bimanual          arms Bimanual 2                 ${R_ARM_POSE}       0.12
    arm_motion_left       arms LeftMotion 1               ${R_ARM_MOTION}     0.12
    arm_motion_right      arms RightMotion 3              ${R_ARM_MOTION}     0.12
    arm_fault_left        arms LeftHealth 1               ${R_ARM_FAULT}      0.12
    arm_invalid           arms Validity 0                 ${R_ARM_MISSING}    0.12
    arm_wrong_session     arms ReportSession 6            ${R_ARM_MISSING}    0.12
    arm_no_session        arms Session 0                  ${R_ARM_MISSING}    0.12
    link_silent           ctl017 Silence true             ${R_LINK_LOST}      0.45
    link_no_status        ctl017 StopAnswering true       ${R_LINK_LOST}      0.45
    link_node_restart     ctl017 PowerCycle               ${R_LINK_LOST}      0.12
    link_not_operational  ctl017 InjectFrame 0x000 "80 10"    ${R_LINK_LOST}    0.12
    base_fault_y32        Y32 open                        ${R_BASE_FAULT}     0.12
    base_fault_drive_hb   zlac HeartbeatOff true          ${R_BASE_FAULT}     0.60

The Permit Comes Back With The Evidence And Replays Nothing
    [Documentation]    An arm leaves STOWED and comes back: the permit goes at once and returns when the arm reports STOWED again (tools/spec/model.py has no latch; the
    ...    contract's "never restored automatically" is about the lift's motion, section 3.5 of its lift-motion document). The node model counts a new grant (generation) and
    ...    saw no command; the base never sent one: no RPDO1 or RPDO2 on the lift bus, ever.
    Require Deploy Image
    Granted Base
    ${generation}=    Ctl    PermitGeneration
    Execute Command    arms LeftPose 2
    Step Until Lift Record    permit    0    0.2    0.005
    Step Until Ctl    PermitValid    0    0.1
    Run For    0.5
    Lift Record Should Be    permit    0
    Execute Command    arms LeftPose 1
    Step Until Lift Record    permit    1    0.3    0.005
    Step Until Ctl    PermitValid    1    0.3
    ${after}=    Ctl    PermitGeneration
    Should Be Equal As Integers    ${after}    ${{ ${generation} + 1 }}    the node model did not count a new grant
    Run For    1.0
    The Base Sent No Lift Command

Wheel Motion Withdraws The Permit And The Hold Starts Again
    [Documentation]    With a granted permit the host enables the drive and commands 0.2 m/s: as soon as a wheel measures 1 rpm or more the permit is withdrawn (BASE_MOVING),
    ...    and after the command stops and both wheels are below 1 rpm it comes back only after the base has stood still for 500 ms (E-01 rev 5), not before. The motion
    ...    path moves the wheels here only because the arms are fresh and STOWED (the interlock).
    Require Deploy Image
    Require Motion Image
    Granted Base
    Enable The Drive
    Lift Record Should Be    permit    1
    Host Set Twist    0.2    0.0
    FOR    ${step}    IN RANGE    100
        ${left}=    Zlac Value    SpeedLeftTenth
        ${moving}=    Evaluate    abs(${left} - (1 << 32 if ${left} >= (1 << 31) else 0)) >= 15
        IF    ${moving}    BREAK
        Host Run    ${HOST_STEP}
    END
    Should Be True    ${moving}    the wheels did not turn within 2 s
    Host Run    0.1
    Lift Record Should Be    permit    0
    Lift Record Should Be    reason_wire    ${R_BASE_MOVING}
    Lift Record Should Be    base_stopped    0
    Lift Record Should Be    stop_evidence    ${EVIDENCE_MOVING}
    Base Record Should Be    stopped    0
    Step Until Ctl    PermitValid    0    0.1
    Host Set Twist    0.0    0.0
    FOR    ${step}    IN RANGE    200
        ${left}=    Zlac Value    SpeedLeftTenth
        ${right}=    Zlac Value    SpeedRightTenth
        ${stopped}=    Evaluate    (${left} if ${left} < (1 << 31) else (1 << 32) - ${left}) < 5 and (${right} if ${right} < (1 << 31) else (1 << 32) - ${right}) < 5
        IF    ${stopped}    BREAK
        Host Run    ${HOST_STEP}
    END
    Should Be True    ${stopped}    the wheels did not stop within 4 s
    Host Run    0.3
    Lift Record Should Be    permit    0
    Lift Record Should Be    reason_wire    ${R_BASE_MOVING}
    Host Run    0.5
    Lift Record Should Be    permit    1
    Lift Record Should Be    base_stopped    1
    Base Record Should Be    stopped    1

The Permit Is Reported In The Aux Status Record
    [Documentation]    /base/aux_status is filled from the permit producer: NO with reason UNKNOWN in the first second (the window masks the reason of a denial; OBS_UNKNOWN is only for no producer; the age bound is never 0), then YES with reason NONE while
    ...    the permit is granted, NO with the reason of the loss when it is withdrawn (the arms stop: ARM_STATUS_STALE), YES again when the evidence is back. The age bound is the stale time
    ...    of CTL-017 (200 ms) plus one /base/aux_status period (200 ms). base_stopped of the record is the one shared rule: the same value as the permit's evidence.
    Require Deploy Image
    Drive Y32 Contacts    closed
    Run To Main Loop
    Run For    0.5
    Base Record Should Be    lift_permit    ${OBS_NO}
    Base Record Should Be    lift_reason    ${R_UNKNOWN}
    Base Record Should Be    lift_max_age    ${BOARD['lift_aux_max_age_ms']}
    Should Be True    ${BOARD['lift_aux_max_age_ms']} == ${BOARD['lift_permit_stale_ms']} + ${BOARD['base_aux_period_ms']}
    Boot To Configured
    Arms Start
    Step Until Lift Record    permit    1    8.0
    Step Until Ctl    PermitValid    1    1.0
    Run For    0.5
    Base Record Should Be    lift_permit    ${OBS_YES}
    Base Record Should Be    lift_reason    ${R_NONE}
    Base Record Should Be    lift_max_age    ${BOARD['lift_aux_max_age_ms']}
    Base Record Should Be    stopped    1
    Lift Record Should Be    base_stopped    1
    Lift Record Should Be    stop_evidence    ${EVIDENCE_STOPPED}
    Lift Record Should Be    aux_permit    ${OBS_YES}
    Lift Record Should Be    aux_reason_code    ${R_NONE}
    Lift Record Should Be    aux_max_age_ms    ${BOARD['lift_aux_max_age_ms']}
    Execute Command    arms Stop
    Run For    0.9
    Lift Record Should Be    permit    0
    Base Record Should Be    lift_permit    ${OBS_NO}
    Base Record Should Be    lift_reason    ${R_ARM_STALE}
    Base Record Should Be    lift_max_age    ${BOARD['lift_aux_max_age_ms']}
    Base Record Should Be    stopped    1
    Arms Start
    Step Until Lift Record    permit    1    4.0
    Run For    0.5
    Base Record Should Be    lift_permit    ${OBS_YES}
    Base Record Should Be    lift_reason    ${R_NONE}

A Writer Paused Between Words Does Not Refresh The Evidence
    [Documentation]    H8 of the independent firmware audit (18 Dec): the ArmStatus snapshot is 17 words written by a producer that is not synchronised with the main loop. The feeder is an independent bus
    ...    master that stops in the middle of a message: it makes the generation odd and writes the first 6 payload words (the new left pose, CARRY, is among them), then pauses. The firmware must not
    ...    take a mixed copy as a message: no new message is counted, the evidence ages out (ARM_STATUS_STALE), the unstable reads are counted. When the writer goes on the whole message is
    ...    accepted (it says CARRY: ARM_POSE_UNSAFE; the feeder's periodic messages go on after it), and with STOWED messages after it the permit comes back.
    Require Deploy Image
    Granted Base
    ${messages}=    Lift Record    arm_messages
    ${unstable_before}=    Lift Record    arm_unstable_reads
    Execute Command    arms LeftPose 2
    Execute Command    arms Tear 6
    Run For    0.6
    Lift Record Should Be    permit    0
    Lift Record Should Be    reason_wire    ${R_ARM_STALE}
    Lift Record Should Be    arm_messages    ${messages}
    ${unstable}=    Lift Record    arm_unstable_reads
    Should Be True    ${unstable} > ${unstable_before}    the firmware did not see the write in progress
    Execute Command    arms Complete
    Run For    0.12
    ${after}=    Lift Record    arm_messages
    Should Be True    ${after} >= ${messages} + 1    the completed message was not accepted
    Lift Record Should Be    permit    0
    Lift Record Should Be    reason_wire    ${R_ARM_POSE}
    Execute Command    arms LeftPose 1
    Step Until Lift Record    permit    1    4.0
    Lift Record Should Be    reason_wire    ${R_NONE}

The Model Of CTL-017 Sees Stale When The Frames Stop
    [Documentation]    The permit frames stop reaching the node (the model drops that one identifier: a bus fault, not a silent firmware): the node's permit is valid up to 199 ms
    ...    after the last frame that refreshed it and stale from 200 ms (lift-motion.md 4.2 rule 9, the 200 ms of 0x1402:05), counted as a timeout. The firmware goes on sending
    ...    and keeps its flag at 1. When the frames reach the node again a forward frame grants again as a new generation.
    Require Deploy Image
    Granted Base
    ${generation}=    Ctl    PermitGeneration
    Execute Command    ctl017 DropPermitFrames true
    FOR    ${i}    IN RANGE    300
        ${valid}=    Ctl    PermitValid
        IF    ${valid} == 0    BREAK
        Run For    0.001
    END
    Should Be Equal As Integers    ${valid}    0    the node never saw the permit go stale
    ${age}=    Ctl    PermitAgeMs
    Should Be True    200 <= ${age} <= 202    the permit went stale at an age of ${age} ms, not 200
    ${timeouts}=    Ctl    PermitTimeouts
    Should Be Equal As Integers    ${timeouts}    1
    Lift Record Should Be    permit    1
    Execute Command    ctl017 DropPermitFrames false
    Step Until Ctl    PermitValid    1    0.3
    ${after}=    Ctl    PermitGeneration
    Should Be Equal As Integers    ${after}    ${{ ${generation} + 1 }}

A Frame Of Another Boot Identity Is Not A Grant
    [Documentation]    A permit frame with the flag set and another boot identity than the producer's (a delayed frame of an old boot, a "wrong session") withdraws the node's permit at
    ...    once and starts a new session; the producer's own next frame is again another identity, so the node starts again, and the permit is valid after the baseline frame and one
    ...    forward frame (lift-motion.md 4.2 rules 1 and 7).
    Require Deploy Image
    Granted Base
    ${generation}=    Ctl    PermitGeneration
    Execute Command    ctl017 InjectWrongSessionPermit
    ${valid}=    Ctl    PermitValid
    Should Be Equal As Integers    ${valid}    0    a frame of another boot identity did not withdraw the permit
    ${changes}=    Ctl    PermitBootChanges
    Should Be Equal As Integers    ${changes}    1
    Step Until Ctl    PermitValid    1    0.4
    ${changes}=    Ctl    PermitBootChanges
    Should Be Equal As Integers    ${changes}    2    the producer's identity came back as another change
    ${after}=    Ctl    PermitGeneration
    Should Be Equal As Integers    ${after}    ${{ ${generation} + 1 }}

After A Watchdog Reset The Permit Is Denied Until Fresh Evidence
    [Documentation]    From a granted permit the CPU is stopped; the watchdog resets the machine after 100 ms (the whole machine, the models included, as a power cycle of the lift
    ...    node and the drive). The new boot's record is empty: the permit is 0 with UNKNOWN, the sequence restarts at 1, and it is never 1 in the first 0.5 s, nor before the
    ...    drive is configured again, the node is operational again and the hold has passed; then it is granted again from fresh evidence (the feeder keeps feeding: the
    ...    ArmStatus that was in RAM before the reset is not a message). The boot identity is the I8 boot_id of /base/status: it is another one after the reset (a
    ...    warm reset counts it up), the node sees the frame of another boot identity, drops its permit and starts a new session, and a baseline frame precedes the next grant.
    Require Deploy Image
    Granted Base
    ${boot_before}=    Lift Record    boot_id
    Execute Command    cpu IsHalted true
    Run For    0.12
    ${halted}=    Execute Command    cpu IsHalted
    Should Be Equal    ${halted.strip()}    False    the watchdog did not reset the machine
    Run For    0.06
    # The models are reset with the machine, the battery sources of FW-6 included (no voltage on either source is an inhibit, and it withdraws the permit): the battery is set again.
    Set Battery Ok
    Lift Record Should Be    magic    ${0x4C494654}
    Lift Record Should Be    permit    0
    Lift Record Should Be    reason_wire    ${R_UNKNOWN}
    ${boot_after}=    Lift Record    boot_id
    Should Be True    ${boot_after} != ${boot_before}    the boot identity did not change with the reset
    Should Be True    (${boot_after} & 0xFFFF) != (${boot_before} & 0xFFFF)    the low 16 bits (the ones in the frame) did not change with the reset
    ${base_boot}=    Base Boot Id
    Should Be Equal As Integers    ${boot_after}    ${base_boot}    the permit frame carries another boot_id than /base/status
    ${seq}=    Lift Record    permit_seq
    Should Be True    1 <= ${seq} <= 8    the sequence after the reset is ${seq}
    FOR    ${step}    IN RANGE    50
        Lift Record Should Be    permit    0
        Run For    0.01
    END
    Step Until Lift Record    permit    1    8.0
    Step Until Ctl    PermitValid    1    1.0
    ${changes}=    Ctl    PermitBootChanges
    Should Be True    ${changes} >= 1    the node did not see the new boot identity

Without ArmStatus After A Reset The Permit Stays Denied
    [Documentation]    The arms stop feeding, then the watchdog resets the machine: the ArmStatus in RAM from before the reset is not a message, the counter that is there at start is
    ...    stale RAM. With everything else in order the permit stays denied with ARM_STATUS_MISSING until a new message arrives, and then it is granted.
    Require Deploy Image
    Granted Base
    Execute Command    arms Stop
    Execute Command    cpu IsHalted true
    Run For    0.12
    Run To Main Loop
    Set Battery Ok    # the models are reset with the machine, the battery sources of FW-6 too: without them FW-6 inhibits and the permit is withdrawn with BASE_FAULT
    Boot To Configured
    Run For    3.0
    Lift Record Should Be    permit    0
    Lift Record Should Be    reason_wire    ${R_ARM_MISSING}
    Lift Record Should Be    arm_messages    0
    Lift Record Should Be    base_stopped    1
    Arms Start
    Step Until Lift Record    permit    1    0.3    0.005

The Motion Interlock Rejects Wheel Commands Without Fresh STOWED Idle Arms
    [Documentation]    The supervisor is enabled and the host commands 0.2 m/s the whole time. Without ArmStatus no velocity target reaches the drive (the supervisor's enable is not
    ...    refused: the interlock gates the targets). With fresh STOWED idle arms targets flow. Then each loss (stale, a pose that is not STOWED, an arm moving, a fault) stops the
    ...    targets within the arm freshness limit plus one control period, and the same condition restored lets them flow again. The interlock decision is in the record.
    Require Deploy Image
    Require Motion Image
    Drive Y32 Contacts    closed
    Boot To Configured
    Enable The Drive
    Host Set Twist    0.2    0.0
    Host Run    1.0
    ${n0}=    Zlac Value    RpdoNonZeroFrames
    Should Be Equal As Integers    ${n0}    0    a velocity target reached the drive without ArmStatus
    Lift Record Should Be    interlock    ${IL_DENY_MISSING}
    ${denied}=    Lift Record    interlock_denied
    Should Be True    ${denied} > 0
    Lift Record Should Be    interlock_allowed    0
    Arms Start
    Host Run    0.5
    ${n1}=    Zlac Value    RpdoNonZeroFrames
    Should Be True    ${n1} > 0    no velocity target reached the drive with fresh STOWED arms
    Lift Record Should Be    interlock    ${IL_ALLOW}
    A Loss Blocks The Targets    arms Stop    ${IL_DENY_STALE}    arms Start    0.5
    A Loss Blocks The Targets    arms LeftPose 2    ${IL_DENY_POSE}    arms LeftPose 1    0.3
    A Loss Blocks The Targets    arms RightMotion 3    ${IL_DENY_MOTION}    arms RightMotion 0    0.3
    A Loss Blocks The Targets    arms LeftHealth 1    ${IL_DENY_FAULT}    arms LeftHealth 0    0.3
    A Loss Blocks The Targets    arms Bimanual 3    ${IL_DENY_POSE}    arms Bimanual 1    0.3
    Lift Record Should Be    interlock_bench_skips    0

The Deploy Image Reports The Deploy Profile And The Bench Profile Is Off
    [Documentation]    The record of a release image says deploy profile 1 and bench profile 0 from the first pass, and these are the numbers of the header the image was built from
    ...    (a bench image cannot be built from a release preset: the CMake refusal is a step of the CI workflow, and the header refuses it for the compiler).
    Require Deploy Image
    Run To Main Loop
    Run For    0.01
    Lift Record Should Be    deploy_profile    1
    Lift Record Should Be    bench_no_arms    0
    Should Be Equal As Integers    ${BOARD['lift_deploy_profile']}    1

The Bench Profile Skips The Interlock Only And Is Reported
    [Documentation]    Bench image, "no arms fitted" (Stage 1): reported in the record from the first pass. With no ArmStatus at all the interlock allows (ALLOW_BENCH_NO_ARMS, every
    ...    skip counted) and wheel targets reach the drive, while the lift permit stays denied with ARM_STATUS_MISSING however long and whatever else is in order, and the
    ...    base is reported stopped. With fresh STOWED arms the permit is judged as always.
    Require Bench Image
    Require Motion Image
    Run To Main Loop
    Run For    0.01
    Lift Record Should Be    bench_no_arms    1
    Lift Record Should Be    deploy_profile    0
    Should Be Equal As Integers    ${BOARD['lift_bench_no_arms']}    1
    Drive Y32 Contacts    closed
    Boot To Configured
    Run For    3.0
    Lift Record Should Be    permit    0
    Lift Record Should Be    reason_wire    ${R_ARM_MISSING}
    Lift Record Should Be    base_stopped    1
    Lift Record Should Be    interlock    ${IL_ALLOW_BENCH}
    Enable The Drive
    Host Set Twist    0.2    0.0
    Host Run    1.0
    ${n}=    Zlac Value    RpdoNonZeroFrames
    Should Be True    ${n} > 0    the bench profile did not let wheel targets through
    ${skips}=    Lift Record    interlock_bench_skips
    Should Be True    ${skips} > 0    the bench profile skipped the interlock and did not count it
    Lift Record Should Be    permit    0
    Host Set Twist    0.0    0.0
    Host Run    3.0
    Lift Record Should Be    permit    0
    Lift Record Should Be    reason_wire    ${R_ARM_MISSING}
    Arms Start
    Step Until Lift Record    permit    1    1.0    0.005

A Fault Inhibit Of The Drive Withdraws The Permit And The Supervisor's Latch Holds It
    [Documentation]    The base is stopped, the arms are stowed, everything else grants. The drive shows a fault in its statusword (the model's fault, no EMCY): the current drive fault
    ...    evidence (the fault inhibit of the backend, which the status message's drive_fault omits) withdraws the permit with BASE_FAULT; the supervisor, disabled, latches the fault.
    ...    The drive then recovers by itself (the model's controlword 0x80): the live evidence is gone and the permit stays withdrawn, because the supervisor's latch is cleared
    ...    only by a fault reset request of the host. The base sent no lift command.
    Require Deploy Image
    Create Board
    Granted Base
    Lift Record Should Be    blocking_mask    0
    Execute Command    zlac InjectFault 0x4
    Step Until Lift Record    permit    0    0.3    0.002
    Lift Record Should Be    reason_wire    ${R_BASE_FAULT}
    Blocking Cause Should Be Set    ${BLOCK_DRIVE_FAULT}
    Run For    0.2
    Blocking Cause Should Be Set    ${BLOCK_SUPERVISOR}
    # The view of the lift permit says what the (committed) record of the motion path says: BOARD_MOTION_REC_FAULT_LATCHED, word 54.
    ${latched}=    Motion Record Word    54
    Should Be Equal As Integers    ${latched}    1
    Execute Command    zlac WriteObject 0x6040 0 0x80
    Run For    0.5
    Blocking Cause Should Be Clear    ${BLOCK_DRIVE_FAULT}
    Blocking Cause Should Be Set    ${BLOCK_SUPERVISOR}
    ${latched}=    Motion Record Word    54
    Should Be Equal As Integers    ${latched}    1
    Lift Record Should Be    permit    0
    Lift Record Should Be    reason_wire    ${R_BASE_FAULT}
    The Base Sent No Lift Command

An Emcy Of The Drive Withdraws The Permit While The Wheels Are Stopped
    [Documentation]    The drive sends an EMCY (the error code 0x2310) with the wheels stopped and the drive disabled: the EMCY of the drive is current drive fault evidence and withdraws the
    ...    permit with BASE_FAULT. It is not the node EMCY of the lift bus, which the link only counts: that counter stays 0.
    Require Deploy Image
    Create Board
    Granted Base
    Execute Command    zlac EmitEmcy 0x2310 0x02
    Step Until Lift Record    permit    0    0.3    0.002
    Lift Record Should Be    reason_wire    ${R_BASE_FAULT}
    Blocking Cause Should Be Set    ${BLOCK_DRIVE_FAULT}
    Lift Record Should Be    emcy_frames    0
    The Base Sent No Lift Command

FW-6 Without A Battery State Blocks The Permit Until The Battery Is Known
    [Documentation]    The battery sources of FW-6 are not set (no voltage on either source): FW-6 has no valid state and inhibits motion (board_bms_motion_inhibit()). Everything else grants (Y32
    ...    closed, the drive configured, fresh STOWED arms, the node on the bus) and the permit stays withdrawn with BASE_FAULT after the first second, with the cause FW-6 in blocking_mask.
    ...    When the battery is set (25.6 V) the cause clears and the permit is granted.
    Require Deploy Image
    Create Board Without Battery
    Drive Y32 Contacts    closed
    Boot To Configured
    Arms Start
    Run For    3.0
    Lift Record Should Be    permit    0
    Lift Record Should Be    reason_wire    ${R_BASE_FAULT}
    Blocking Cause Should Be Set    ${BLOCK_FW6}
    Set Battery Ok
    Step Until Lift Record    permit    1    8.0
    Lift Record Should Be    blocking_mask    0

A Low Battery Withdraws The Permit
    [Documentation]    From a granted permit the battery falls to 20 V on both sources of FW-6, below the threshold of the image: FW-6 inhibits motion and the permit is withdrawn with BASE_FAULT.
    Require Deploy Image
    Create Board
    Granted Base
    Lift Record Should Be    blocking_mask    0
    Set Battery    20000
    Step Until Lift Record    permit    0    6.0    0.01
    Lift Record Should Be    reason_wire    ${R_BASE_FAULT}
    Blocking Cause Should Be Set    ${BLOCK_FW6}

Loss Of The Host Heartbeat Withdraws The Permit And Its Return Grants It Again
    [Documentation]    The eighth cause that blocks the lift permit (independent firmware audit, 19 Dec round-4 spot-check; decided by Evans): the host heartbeat observer of the motion path (500 ms,
    ...    a CHANGED host_hb_seq: not the operator's UI heartbeat and not /cmd_vel). Everything else grants (Y32 closed, drive configured, STOWED arms, the node on the bus, a healthy battery, a live
    ...    host). The host stops: the permit is withdrawn with BASE_FAULT within the timeout and a pass, with the cause HOST in blocking_mask. The host comes back: the permit is granted again
    ...    from fresh complete evidence (the arms keep feeding), with the cause cleared and the reason NONE. The base sent no lift command.
    Require Deploy Image
    Create Board
    Granted Base
    Lift Record Should Be    blocking_mask    0
    Stop Host Beat
    Step Until Lift Record    permit    0    0.8    0.01
    Lift Record Should Be    reason_wire    ${R_BASE_FAULT}
    Blocking Cause Should Be Set    ${BLOCK_HOST}
    Run For    0.5
    Lift Record Should Be    permit    0
    Start Host Beat
    Step Until Lift Record    permit    1    3.0    0.01
    Lift Record Should Be    reason_wire    ${R_NONE}
    Lift Record Should Be    blocking_mask    0
    The Base Sent No Lift Command

A Host That Was Never Heard Keeps The Permit Withdrawn
    [Documentation]    The same grant conditions with a healthy battery and NO host from the start: the host heartbeat has never been seen, the permit is not granted (BASE_FAULT after the
    ...    first second, the cause HOST set) however long it waits; when the host appears the permit is granted.
    Require Deploy Image
    Create Board Without Host Beat
    Drive Y32 Contacts    closed
    Boot To Configured
    Arms Start
    Run For    3.0
    Lift Record Should Be    permit    0
    Lift Record Should Be    reason_wire    ${R_BASE_FAULT}
    Blocking Cause Should Be Set    ${BLOCK_HOST}
    Start Host Beat
    Step Until Lift Record    permit    1    3.0    0.01
    Lift Record Should Be    blocking_mask    0
