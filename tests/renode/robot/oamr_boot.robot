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
${OUT}                   %{OAMR_RENODE_OUT=${REPO}/build/renode}
# Virtual seconds. Init takes about 40000 instructions (2 ms at 20 MIPS); the boot watchdog period is 500 ms.
${BOOT_LIMIT}            0.3
# Renode 1.17.1's RCC model (STM32H7_RCC.cs) computes PLL1 P from DIVM, DIVN and DIVP only: PLL1FRACEN and FRACN1 are
# tags, they are written and read back as 0. For an image built for the 25 MHz crystal (fractional divider, FRACN 6554)
# the HAL therefore computes SystemCoreClock = 5 MHz * 76 / 2 = 190 MHz, the same 190 MHz that the model runs SysTick
# at (so the HAL tick stays exact), and not the 192.000122 MHz of the real PLL: -1.04 %. Only an image with FRACN not 0
# gets this tolerance, and only on the SystemCoreClock comparison of the clock test. The 8 MHz image keeps the exact
# check, and the tick-rate checks stay exact for both (they also catch the HSE of the platform being wrong).
${FRACN_MODEL_TOLERANCE_PERCENT}    1.1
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
# oamr_debounce_t (firmware/safety_io/include/oamr/debounce.h) as board_io.c holds it: debouncer[3], 48 bytes each.
# The tests read only fields whose place does not depend on the size the compiler gives the enum (the Arm
# bare-metal compiler packs it into one byte): stable_us at 0, max_gap_us at 4, the low byte of state at 8,
# last_sample_us at 24. Their places are checked against the configured stable times in the first test, and the
# object size against the ELF in the suite setup. oamr_debounce_state_t: UNKNOWN 0, LOW 1, HIGH 2.
${DEBOUNCE_UNKNOWN}      0
${DEBOUNCE_LOW}          1
${DEBOUNCE_HIGH}         2
${DEBOUNCER_STRIDE}      48
${DEBOUNCER_STABLE_AT}   0
${DEBOUNCER_GAP_AT}      4
${DEBOUNCER_STATE_AT}    8
${DEBOUNCER_LAST_SAMPLE_AT}    24

*** Keywords ***
Prepare Board
    Setup
    File Should Exist    ${ELF}
    ${result}=    Run Process    python3    ${REPO}/tools/renode/gen_board_vars.py    --repo    ${REPO}
    ...    --hse-source    ${HSE_SOURCE}    --elf    ${ELF}    --out    ${OUT}
    Log    ${result.stdout}
    Should Be Equal As Integers    ${result.rc}    0    ${result.stderr}
    ${json}=    Get File    ${OUT}/board.json
    ${board}=    Evaluate    json.loads($json)    modules=json
    Set Suite Variable    ${BOARD}    ${board}
    ${sha}=    Evaluate    hashlib.sha256(open($ELF, 'rb').read()).hexdigest()    modules=hashlib
    Log To Console    \nELF ${ELF}\nSHA-256 ${sha}\nHSE source ${board['hse_source']} (${board['hse_hz']} Hz)
    Set Suite Metadata    ELF SHA-256    ${sha}
    Set Suite Metadata    HSE source    ${board['hse_source']}
    Should Be Equal As Integers    ${board['symbols']['debouncer']['size']}    144
    ...    msg=debouncer is no longer three 48-byte objects: the tests read its state field by offset

Clock Tolerance Percent
    [Documentation]    0 for an image whose PLL has no fractional part; FRACN_MODEL_TOLERANCE_PERCENT otherwise, after
    ...    checking that the tolerance is just wide enough for what the model leaves out (the error of ignoring FRACN).
    ${fracn}=    Set Variable    ${BOARD['pll1']['fracn']}
    IF    ${fracn} == 0    RETURN    ${0}
    ${pll}=    Set Variable    ${BOARD['pll1']}
    ${model_error}=    Evaluate    abs(1 - (${pll['divn']}) / (${pll['divn']} + ${pll['fracn']} / 8192.0)) * 100
    Log    model ignores FRACN: SYSCLK off by ${model_error} %
    Should Be True    ${model_error} <= ${FRACN_MODEL_TOLERANCE_PERCENT} < ${model_error} + 0.1
    ...    the named tolerance is not the model error rounded up by at most 0.1 %
    RETURN    ${FRACN_MODEL_TOLERANCE_PERCENT}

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

Virtual Time
    ${out}=    Execute Command    machine GetTimeSourceInfo
    ${seconds}=    Evaluate    (lambda m: int(m.group(1)) * 3600 + int(m.group(2)) * 60 + int(m.group(3)) + float('0.' + m.group(4)))(re.search(r'Elapsed Virtual Time: (\\d+):(\\d+):(\\d+)\.(\\d+)', $out))    modules=re
    RETURN    ${seconds}

Run For
    [Arguments]    ${seconds}
    Execute Command    emulation RunFor "${seconds}"

Run To Main Loop
    [Documentation]    Runs in 1 ms steps of virtual time until the first pass of the main loop has stamped a
    ...    sample time into the debouncer of STOP_CH1_IN (oamr_debounce_t.last_sample_us, found by symbol in the
    ...    ELF; the clock never returns 0): that is board_loop_pass running with its TIM13 clock, and no hook in
    ...    the firmware. Fails if that takes longer than BOOT_LIMIT. Returns the virtual time in seconds.
    FOR    ${step}    IN RANGE    1    ${{ int(${BOOT_LIMIT} * 1000) + 1 }}
        Run For    0.001
        ${sampled}=    Last Sample Microseconds    0
        IF    ${sampled} > 0    BREAK
    END
    Should Be True    ${sampled} > 0    the main loop did not start within ${BOOT_LIMIT} s of virtual time
    ${now}=    Virtual Time
    RETURN    ${now}

Last Sample Microseconds
    [Arguments]    ${input_index}
    ${low}=    Debouncer Field    ${input_index}    ${DEBOUNCER_LAST_SAMPLE_AT}
    ${high}=    Debouncer Field    ${input_index}    ${{ ${DEBOUNCER_LAST_SAMPLE_AT} + 4 }}
    RETURN    ${{ ${high} * 4294967296 + ${low} }}

Debouncer Field
    [Arguments]    ${input_index}    ${offset}
    ${base}=    Symbol Address    debouncer
    ${word}=    Read Word    ${{ ${base} + ${offset} + ${input_index} * ${DEBOUNCER_STRIDE} }}
    RETURN    ${word}

Debounced State
    [Arguments]    ${input_index}
    ${word}=    Debouncer Field    ${input_index}    ${DEBOUNCER_STATE_AT}
    RETURN    ${{ ${word} & 0xFF }}

Debounced States Should Be
    [Arguments]    ${stop1}    ${stop2}    ${reset}
    ${s1}=    Debounced State    0
    ${s2}=    Debounced State    1
    ${s3}=    Debounced State    2
    Should Be Equal As Integers    ${s1}    ${stop1}    STOP_CH1_IN state
    Should Be Equal As Integers    ${s2}    ${stop2}    STOP_CH2_IN state
    Should Be Equal As Integers    ${s3}    ${reset}    RESET_DIAG_IN state

Board Input
    [Arguments]    ${name}
    FOR    ${input}    IN    @{BOARD['inputs']}
        IF    '${input['name']}' == '${name}'    RETURN    ${input}
    END
    Fail    no input ${name} in the board table

Set Contact
    [Arguments]    ${name}    ${level}
    ${input}=    Board Input    ${name}
    Execute Command    sysbus.gpioPort${input['port']} OnGPIO ${input['pin']} ${level}

Set Healthy Contacts
    [Documentation]    Renode applies no pull-ups, so the test sets every level itself. Healthy: both NC E-stops
    ...    released and wired (input low), RESET not pressed (NO contact, input pulled up: high).
    Set Contact    STOP_CH1_IN    false
    Set Contact    STOP_CH2_IN    false
    Set Contact    RESET_DIAG_IN    true

Cycle And Make Never Went High
    FOR    ${name}    IN    CYCLE_OUT    MAKE_OUT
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

*** Test Cases ***
Release Image Reaches The Main Loop At The Right Clock
    [Documentation]    Reset vector, init, and the first pass of board_loop_pass (found by its symbol in the ELF),
    ...    with SYSCLK 192 MHz and one HAL tick per virtual millisecond.
    ${t_loop}=    Run To Main Loop
    Should Be True    ${t_loop} < ${BOOT_LIMIT}
    ${clock_address}=    Symbol Address    SystemCoreClock
    ${core_clock}=    Read Word    ${clock_address}
    # SystemCoreClock is what the HAL computes from the PLL registers: exactly the header's SYSCLK in integer mode;
    # for an image with a fractional PLL, within the named tolerance (see FRACN_MODEL_TOLERANCE_PERCENT).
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
    # The loop keeps running: its own TIM13 microsecond clock (the last sample time of the debouncer) follows virtual time.
    ${last_us}=    Last Sample Microseconds    0
    ${now_us}=    Evaluate    round(${t1} * 1000000)
    Log    last sample ${last_us} us, virtual time ${now_us} us
    Should Be True    0 <= ${now_us} - ${last_us} <= 50000    the main loop is not sampling in step with virtual time
    # The debouncer layout the other tests rely on: the configured stable times sit where they are read.
    ${stop_stable}=    Debouncer Field    0    ${DEBOUNCER_STABLE_AT}
    ${stop2_stable}=    Debouncer Field    1    ${DEBOUNCER_STABLE_AT}
    ${reset_stable}=    Debouncer Field    2    ${DEBOUNCER_STABLE_AT}
    ${gap}=    Debouncer Field    0    ${DEBOUNCER_GAP_AT}
    Should Be Equal As Integers    ${stop_stable}    ${BOARD['stop_stable_us']}
    Should Be Equal As Integers    ${stop2_stable}    ${BOARD['stop_stable_us']}
    Should Be Equal As Integers    ${reset_stable}    ${BOARD['reset_stable_us']}
    Should Be True    ${gap} > ${reset_stable}

Outputs Stay Inactive From Reset Into The Main Loop
    [Documentation]    CYCLE (PG0) and MAKE (PG1) never go high from the first instruction, through init and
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
    ${cycle}=    Output Pin Name    CYCLE_OUT
    ${make}=    Output Pin Name    MAKE_OUT
    Should Be Equal    ${cycle}    PG0
    Should Be Equal    ${make}    PG1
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
    # relay outputs were never high, through the reset as well.
    Run For    0.05
    ${ticks}=    Read Word    ${tick_address}
    Should Be True    30 <= ${ticks} <= 55    uwTick is ${ticks} 50 ms after the watchdog reset: the image did not boot again
    Cycle And Make Never Went High

No FDCAN Frame Is Sent At Boot
    [Documentation]    A hub on each of the three FDCAN buses, a monitor on each hub: nothing is transmitted from
    ...    reset through init and one second of main loop. A frame sent by another node is counted
    ...    (control), so silence is not a monitor that sees nothing.
    Run To Main Loop
    Run For    1.0
    FOR    ${bus}    IN    can1mon    can2mon    can3mon
        ${frames}=    Monitor Number    ${bus} FrameCount
        Should Be Equal As Integers    ${frames}    0    ${bus} saw a frame at boot
    END
    Create CAN Tester    can1hub
    Send ISOTP Message    0x123    0x456    010203
    ${control}=    Monitor Number    can1mon FrameCount
    Should Be True    ${control} >= 1    the monitor did not see a frame that another node sent
    ${other}=    Monitor Number    can2mon FrameCount
    Should Be Equal As Integers    ${other}    0

Stop And Reset Inputs Are Unknown Then Debounced
    [Documentation]    The test sets every input level itself. Unknown at the start, then low (released) for the
    ...    NC E-stops and high (not pressed) for RESET; E-stop pressed and a broken wire both read as input high;
    ...    RESET pressed reads low; the stable time is respected; the EXTI edges are counted.
    Set Healthy Contacts
    Run To Main Loop
    Debounced States Should Be    ${DEBOUNCE_UNKNOWN}    ${DEBOUNCE_UNKNOWN}    ${DEBOUNCE_UNKNOWN}
    Run For    0.1
    Debounced States Should Be    ${DEBOUNCE_LOW}    ${DEBOUNCE_LOW}    ${DEBOUNCE_HIGH}
    Should Be Equal    ${BOARD['contact_sense']['stop1']}    NC
    Should Be Equal    ${BOARD['contact_sense']['stop2']}    NC
    Should Be Equal    ${BOARD['contact_sense']['reset']}    NO
    # E-stop 1 pressed: input high. Not accepted before the stable time, accepted after it.
    Set Contact    STOP_CH1_IN    true
    Run For    0.003
    Debounced States Should Be    ${DEBOUNCE_LOW}    ${DEBOUNCE_LOW}    ${DEBOUNCE_HIGH}
    Run For    0.1
    Debounced States Should Be    ${DEBOUNCE_HIGH}    ${DEBOUNCE_LOW}    ${DEBOUNCE_HIGH}
    # Released again; then a broken wire on E-stop 2 (input high with the button not pressed) reads the same as pressed.
    Set Contact    STOP_CH1_IN    false
    Set Contact    STOP_CH2_IN    true
    Run For    0.1
    Debounced States Should Be    ${DEBOUNCE_LOW}    ${DEBOUNCE_HIGH}    ${DEBOUNCE_HIGH}
    # Both channels at once, and RESET pressed (NO contact closes to ground: input low).
    Set Contact    STOP_CH1_IN    true
    Set Contact    RESET_DIAG_IN    false
    Run For    0.1
    Debounced States Should Be    ${DEBOUNCE_HIGH}    ${DEBOUNCE_HIGH}    ${DEBOUNCE_LOW}
    Set Healthy Contacts
    Run For    0.1
    Debounced States Should Be    ${DEBOUNCE_LOW}    ${DEBOUNCE_LOW}    ${DEBOUNCE_HIGH}
    # The EXTI lines reach the right NVIC inputs: edge_count[input] counts every edge after init.
    ${edges}=    Symbol Address    edge_count
    ${ch1}=    Read Word    ${edges}
    ${ch2}=    Read Word    ${{ ${edges} + 4 }}
    ${rst}=    Read Word    ${{ ${edges} + 8 }}
    Should Be Equal As Integers    ${ch1}    4
    Should Be Equal As Integers    ${ch2}    2
    Should Be Equal As Integers    ${rst}    2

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
