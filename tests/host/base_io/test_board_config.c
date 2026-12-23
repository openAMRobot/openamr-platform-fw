/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "oamr/adc_average.h"
#include "oamr/adc_divider.h"
#include "oamr/debounce.h"
#include "oamr/iwdg_timing.h"
#include "oamr/output_safe_state.h"
#include "oamr/tick_clock.h"
#include "board_y32.h"
#include "oamr_board_config.h"
#include "oamr_board_pins.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static void test_can_bit_timing(void)
{
    /* 48 MHz kernel clock; 16 time quanta per bit; sample point 14/16 = 87.5 %. */
    CHECK(OAMR_FDCAN_KERNEL_HZ == 48000000u);
    CHECK(OAMR_FDCAN_BITRATE(OAMR_FDCAN1_PRESCALER, OAMR_FDCAN1_SEG1, OAMR_FDCAN1_SEG2) == 500000u);
    CHECK(OAMR_FDCAN_BITRATE(OAMR_FDCAN2_PRESCALER, OAMR_FDCAN2_SEG1, OAMR_FDCAN2_SEG2) == 250000u);
    CHECK(OAMR_FDCAN_BITRATE(OAMR_FDCAN3_PRESCALER, OAMR_FDCAN3_SEG1, OAMR_FDCAN3_SEG2) == 500000u);
    CHECK(OAMR_FDCAN_TQ_PER_BIT(OAMR_FDCAN1_SEG1, OAMR_FDCAN1_SEG2) == 16u);
    CHECK(OAMR_FDCAN_SAMPLE_POINT_PERMILLE(OAMR_FDCAN1_SEG1, OAMR_FDCAN1_SEG2) == 875u);
    CHECK(OAMR_FDCAN_SAMPLE_POINT_PERMILLE(OAMR_FDCAN2_SEG1, OAMR_FDCAN2_SEG2) == 875u);
    CHECK(OAMR_FDCAN_SAMPLE_POINT_PERMILLE(OAMR_FDCAN3_SEG1, OAMR_FDCAN3_SEG2) == 875u);
    /* Time quantum: prescaler / kernel clock = 125 ns, 250 ns, 125 ns. */
    CHECK(((uint64_t)OAMR_FDCAN1_PRESCALER * 1000000000u) / OAMR_FDCAN_KERNEL_HZ == 125u);
    CHECK(((uint64_t)OAMR_FDCAN2_PRESCALER * 1000000000u) / OAMR_FDCAN_KERNEL_HZ == 250u);
    CHECK(((uint64_t)OAMR_FDCAN3_PRESCALER * 1000000000u) / OAMR_FDCAN_KERNEL_HZ == 125u);
    /* The three buses are not interchangeable: FDCAN2 must stay at half rate. */
    CHECK(OAMR_FDCAN2_BITRATE_BPS * 2u == OAMR_FDCAN1_BITRATE_BPS);
}

static void test_timebase_parameters(void)
{
    oamr_tick_clock_t clock;
    uint64_t now = 0u;

    CHECK(OAMR_TIM13_KERNEL_HZ == 96000000u);
    CHECK(OAMR_TIM13_PRESCALER == 95u);
    CHECK(OAMR_TIM13_TICK_HZ == 1000000u);
    /* One count is one microsecond: code that assumes a 1 MHz counter is right. */
    CHECK(OAMR_TIM13_TICK_HZ / 1000000u == 1u);
    /* 65536 counts at 1 MHz is 65.536 ms: the wrap period the clock must outrun. */
    CHECK((((uint64_t)1u << OAMR_TIM13_COUNTER_BITS) * 1000000u) / OAMR_TIM13_TICK_HZ == 65536u);
    CHECK(oamr_tick_clock_init(&clock, OAMR_TIM13_COUNTER_BITS, OAMR_TIM13_TICK_HZ,
                               OAMR_CLOCK_REFERENCE_TOLERANCE_MS));
    CHECK(oamr_tick_clock_update(&clock, 0u, 0u, &now) == OAMR_TICK_STARTED);
    /* One HAL tick is 1000 timer counts. */
    CHECK(oamr_tick_clock_update(&clock, 1000u, 1u, &now) == OAMR_TICK_OK);
    CHECK(now == 1000u);
}

static void test_watchdog_timeout(void)
{
    uint32_t reload = 0u;

    /* timeout = prescaler * (reload + 1) / f_LSI with the LSI limits of DS13313 Table 38. One prescaler (/8,
     * PR code 1) for both periods. */
    CHECK(OAMR_IWDG_PRESCALER_DIV == 8u);
    CHECK(OAMR_IWDG_PR_CODE == 1u);
    CHECK(oamr_iwdg_pr_code(OAMR_IWDG_PRESCALER_DIV) == OAMR_IWDG_PR_CODE);
    /* /8 is the smallest prescaler whose 4096 counts reach 1 s: room to lengthen a timeout later. */
    CHECK(oamr_iwdg_pick_div(1000u, OAMR_LSI_NOMINAL_HZ) == OAMR_IWDG_PRESCALER_DIV);

    /* Run period: 100 ms. */
    CHECK(OAMR_IWDG_RUN_TIMEOUT_MS == 100u);
    CHECK(OAMR_IWDG_RUN_RELOAD == 399u);
    CHECK(OAMR_IWDG_PRESCALER_DIV * (OAMR_IWDG_RUN_RELOAD + 1u) == 3200u);
    CHECK(OAMR_IWDG_RUN_TIMEOUT_NOMINAL_MS == 100u);
    CHECK(OAMR_IWDG_RUN_TIMEOUT_MIN_MS == 95u);  /* fastest LSI: 95.2 ms, the worst case for the refresh */
    CHECK(OAMR_IWDG_RUN_TIMEOUT_MAX_MS == 108u); /* slowest LSI: 108.8 ms */
    CHECK(oamr_iwdg_reload_for(OAMR_IWDG_RUN_TIMEOUT_MS, OAMR_IWDG_PRESCALER_DIV, OAMR_LSI_NOMINAL_HZ, &reload) == OAMR_STATUS_OK);
    CHECK(reload == OAMR_IWDG_RUN_RELOAD);
    CHECK(oamr_iwdg_timeout_us(OAMR_IWDG_PRESCALER_DIV, OAMR_IWDG_RUN_RELOAD, OAMR_LSI_MAX_HZ) == 95238u);
    CHECK(oamr_iwdg_timeout_us(OAMR_IWDG_PRESCALER_DIV, OAMR_IWDG_RUN_RELOAD, OAMR_LSI_MIN_HZ) == 108843u);

    /* Boot period: about 500 ms. */
    CHECK(OAMR_IWDG_BOOT_TIMEOUT_MS == 500u);
    CHECK(OAMR_IWDG_BOOT_RELOAD == 1999u);
    CHECK(OAMR_IWDG_BOOT_TIMEOUT_NOMINAL_MS == 500u);
    CHECK(OAMR_IWDG_BOOT_TIMEOUT_MIN_MS == 476u);
    CHECK(OAMR_IWDG_BOOT_TIMEOUT_MAX_MS == 544u);
    CHECK(oamr_iwdg_reload_for(OAMR_IWDG_BOOT_TIMEOUT_MS, OAMR_IWDG_PRESCALER_DIV, OAMR_LSI_NOMINAL_HZ, &reload) == OAMR_STATUS_OK);
    CHECK(reload == OAMR_IWDG_BOOT_RELOAD);
    CHECK(oamr_iwdg_timeout_us(OAMR_IWDG_PRESCALER_DIV, OAMR_IWDG_BOOT_RELOAD, OAMR_LSI_MAX_HZ) == 476190u);
    CHECK(OAMR_IWDG_BOOT_TIMEOUT_MS > OAMR_IWDG_RUN_TIMEOUT_MS);

    /* Even the shortest run timeout leaves at least twice the allowed main-loop stall. */
    CHECK(OAMR_MAIN_LOOP_STALL_BUDGET_MS == 45u);
    CHECK(OAMR_IWDG_RUN_TIMEOUT_MIN_MS >= 2u * OAMR_MAIN_LOOP_STALL_BUDGET_MS);
    /* The LSI limits themselves must bracket the nominal value. */
    CHECK(OAMR_LSI_MIN_HZ < OAMR_LSI_NOMINAL_HZ && OAMR_LSI_NOMINAL_HZ < OAMR_LSI_MAX_HZ);
    /* The 12-bit reload leaves room to lengthen a timeout to about 975 ms (fastest LSI) at this prescaler. */
    CHECK((OAMR_IWDG_PRESCALER_DIV * 4096u * 1000u) / OAMR_LSI_MAX_HZ == 975u);
    /* The reset value of the registers (/4, reload 4095) at the fastest LSI is 487.6 ms: the counter runs this
     * long from the start key until the boot period is written. */
    CHECK(oamr_iwdg_timeout_us(4u, 4095u, OAMR_LSI_MAX_HZ) == 487619u);
}

static void test_watchdog_boot_to_run_switch_is_bounded(void)
{
    /* Init time estimate (from the code) against the boot period: the 2 to 3 times rule holds for the estimate,
     * and the boot period is kept at 500 ms until the bench measures init. */
    CHECK(OAMR_INIT_TIME_ESTIMATE_MS == 5u);
    CHECK(OAMR_IWDG_BOOT_TIMEOUT_MIN_MS >= 3u * OAMR_INIT_TIME_ESTIMATE_MS);
    /* The update of PR/RLR takes up to five RC cycles: 5 / 29.4 kHz = 0.17 ms at the slowest LSI. */
    CHECK((5u * 1000000u) / OAMR_LSI_MIN_HZ == 170u);
    /* The bounded wait is at least one HAL tick, covers those five cycles and is far inside the boot period,
     * so it can never exceed it: even a wait that runs the whole bound leaves the rest of the period. */
    CHECK(OAMR_IWDG_UPDATE_WAIT_MAX_MS == 2u);
    CHECK(OAMR_IWDG_UPDATE_WAIT_MAX_MS * 1000u > (5u * 1000000u) / OAMR_LSI_MIN_HZ);
    CHECK(OAMR_IWDG_UPDATE_WAIT_MAX_MS < OAMR_IWDG_BOOT_TIMEOUT_MIN_MS);
    CHECK(OAMR_IWDG_UPDATE_WAIT_MAX_MS * 10u <= OAMR_IWDG_BOOT_TIMEOUT_MIN_MS);
    /* The estimated init plus two bounded waits (start and switch) plus the HAL tick granularity of one more
     * millisecond each still fit in the shortest boot period with a wide margin. */
    CHECK(OAMR_INIT_TIME_ESTIMATE_MS + 2u * (OAMR_IWDG_UPDATE_WAIT_MAX_MS + 1u) < OAMR_IWDG_BOOT_TIMEOUT_MIN_MS / 10u);
}

static void test_sense_divider(void)
{
    const oamr_adc_divider_t d = {OAMR_SENSE_R_TOP_OHM, OAMR_SENSE_R_BOTTOM_OHM, OAMR_ADC_VREF_MV,
                                  OAMR_ADC_RESOLUTION_BITS};
    uint32_t counts = 0u;
    uint32_t pin = 0u;

    CHECK(oamr_adc_divider_valid(&d));
    CHECK(oamr_adc_divider_full_scale_input_mv(&d) == 43069u);
    CHECK(oamr_adc_divider_source_ohm(&d) == 3601u);
    /* Everything the pack can do is inside the converter range. */
    CHECK(OAMR_SENSE_PACK_FULL_MV < oamr_adc_divider_full_scale_input_mv(&d));
    CHECK(OAMR_SENSE_PACK_EMPTY_MV < OAMR_SENSE_CHARGER_CV_MV);
    CHECK(OAMR_SENSE_CHARGER_CV_MV < OAMR_SENSE_PACK_FULL_MV);
    CHECK(oamr_adc_input_mv_to_counts(&d, OAMR_SENSE_CHARGER_CV_MV, &counts) == OAMR_STATUS_OK);
    CHECK(oamr_adc_counts_to_pin_mv(&d, counts, &pin) == OAMR_STATUS_OK);
    CHECK(pin == 2115u);
    CHECK(oamr_adc_input_mv_to_counts(&d, OAMR_SENSE_PACK_FULL_MV, &counts) == OAMR_STATUS_OK);
    CHECK(oamr_adc_counts_to_pin_mv(&d, counts, &pin) == OAMR_STATUS_OK);
    CHECK(pin < OAMR_ADC_VREF_MV);
    /* 32 V at the input is 2.452 V at the pin (12-bit code 3043): the ratio is 3.9 / 50.9. */
    CHECK(oamr_adc_input_mv_to_counts(&d, 32000u, &counts) == OAMR_STATUS_OK);
    CHECK(counts == 3043u);
    CHECK(oamr_adc_divider_full_scale_counts(&d) == 4095u);
    CHECK(oamr_adc_counts_to_pin_mv(&d, counts, &pin) == OAMR_STATUS_OK);
    CHECK(pin == 2452u);
    CHECK(((32000u * OAMR_SENSE_R_BOTTOM_OHM) / (OAMR_SENSE_R_TOP_OHM + OAMR_SENSE_R_BOTTOM_OHM)) == 2451u);
}

static void test_sampling_scheme(void)
{
    /* One ADC1 regular conversion of one channel (A), 24 MHz, 817 cycles per conversion at 12 bits. */
    CHECK(OAMR_SENSE_CHANNELS == 1u);
    CHECK(OAMR_ADC_CLOCK_HZ == 24000000u);
    CHECK(OAMR_ADC_CONVERSION_CYCLES == 810u + 7u);
    CHECK(OAMR_ADC_CONVERSION_NS == 34041u);
    /* All N conversions of one reading fit in 0.54 ms. */
    CHECK(OAMR_SENSE_AVG_SAMPLES == 16u);
    CHECK(OAMR_SENSE_AVG_SAMPLES <= OAMR_ADC_AVERAGE_MAX_SAMPLES);
    CHECK(OAMR_SENSE_WINDOW_US == 544u);
    CHECK(OAMR_SENSE_WINDOW_US * 1000u / (OAMR_SENSE_AVG_SAMPLES * OAMR_SENSE_CHANNELS) <= OAMR_ADC_CONVERSION_NS);
    CHECK(OAMR_SENSE_PERIOD_MS == 20u);
    CHECK(OAMR_SENSE_MAX_AGE_MS == 3u * OAMR_SENSE_PERIOD_MS);
    CHECK(OAMR_SENSE_MAX_AGE_MS < OAMR_IWDG_RUN_TIMEOUT_MIN_MS);
    /* The 100 nF capacitor at the pin: source 3.6 kohm x 100 nF = 0.36 ms, and the 4 pF sample capacitor
     * (DS13313 Table 80) moves the pin by at most 2.4 V x 4e-5 = 0.1 mV, which is 0.12 of a 0.81 mV code. */
    CHECK(((uint32_t)OAMR_SENSE_R_TOP_OHM * OAMR_SENSE_R_BOTTOM_OHM) / (OAMR_SENSE_R_TOP_OHM + OAMR_SENSE_R_BOTTOM_OHM) == 3601u);
    CHECK((3601u * 100u) / 1000u == 360u); /* tau in microseconds: 3601 ohm x 100 nF = 360 us */
    CHECK(OAMR_ADC_RESOLUTION_BITS == 12u);
    /* One 12-bit code at the input is 43069 / 4096 = 10.5 mV, fine for a diagnostic reading of a 20 to 29 V pack. */
    CHECK(43069u / 4096u == 10u);
    CHECK(43069u / 4096u < 100u);
}

static void test_input_and_loop_parameters(void)
{
    oamr_debounce_t d;

    /* The one debounced input is Y32; the stable time is a TODO(Evans) placeholder of 10 ms. */
    CHECK(OAMR_INPUT_MAX_SAMPLE_GAP_US == 50000u);
    CHECK(OAMR_Y32_STABLE_US == 10000u);
    CHECK(OAMR_Y32_STOP_BUDGET_MS == 50u);
    CHECK(OAMR_Y32_STABLE_US < OAMR_Y32_STOP_BUDGET_MS * 1000u);
    CHECK(oamr_debounce_init(&d, OAMR_Y32_STABLE_US, OAMR_INPUT_MAX_SAMPLE_GAP_US) == OAMR_STATUS_OK);
    /* A pass of the longest allowed length does not count as a sampling gap. */
    CHECK(OAMR_INPUT_MAX_SAMPLE_GAP_US > OAMR_MAIN_LOOP_STALL_BUDGET_MS * 1000u);
    /* PG0 and PG1 are reserved outputs, low at rest. */
    CHECK(OAMR_RESERVED_OUT_INACTIVE_LEVEL == 0u);
    /* The loop gate requires the clock, the inputs (Y32 sampled) and the sense check. */
    CHECK(OAMR_LOOP_REQUIRED_CHECKS == ((uint32_t)OAMR_LOOP_CHECK_CLOCK | (uint32_t)OAMR_LOOP_CHECK_INPUTS |
                                        (uint32_t)OAMR_LOOP_CHECK_SENSE));
}

static void test_transport_selection(void)
{
    /* One selection point; the default is the bench, USART3 through the ST-LINK VCP, and the robot build selects UART9
     * (this file is compiled for both: test_board_config_robot defines OAMR_TEST_EXPECT_ROBOT_UART and the macro).
     * UART only: no USB, no Ethernet. */
    CHECK(OAMR_MICROROS_UART_BENCH != OAMR_MICROROS_UART_ROBOT);
#ifdef OAMR_TEST_EXPECT_ROBOT_UART
    CHECK(OAMR_MICROROS_UART == OAMR_MICROROS_UART_ROBOT);
    CHECK(strcmp(OAMR_MICROROS_UART_LABEL, "ROBOT_UART9_PD14_PD15") == 0);
    CHECK(strcmp(OAMR_MICROROS_UART_INSTANCE_NAME, "UART9") == 0);
#else
    CHECK(OAMR_MICROROS_UART == OAMR_MICROROS_UART_BENCH);
    CHECK(strcmp(OAMR_MICROROS_UART_LABEL, "BENCH_USART3_VCP") == 0);
    CHECK(strcmp(OAMR_MICROROS_UART_INSTANCE_NAME, "USART3") == 0);
#endif
    CHECK(OAMR_MICROROS_UART_BAUD_DEFAULT == 115200u);
    CHECK(OAMR_MICROROS_UART_BAUD == 115200u); /* the host tests are built without the build setting */
    /* The receive ring is a power of two and holds at least four loop periods at 115200 baud (11520 bytes/s). */
    CHECK(OAMR_TRANSPORT_RX_RING_BYTES == 1024u);
    CHECK((OAMR_TRANSPORT_RX_RING_BYTES & (OAMR_TRANSPORT_RX_RING_BYTES - 1u)) == 0u);
    CHECK(OAMR_TRANSPORT_RX_RING_BYTES * 1000u / 11520u >= 4u * OAMR_SENSE_PERIOD_MS);
    /* A transmit call is bounded far below the watchdog period. */
    CHECK(OAMR_TRANSPORT_WRITE_TIMEOUT_MS == 8u);
    CHECK(OAMR_TRANSPORT_WRITE_TIMEOUT_MS * 2u < OAMR_IWDG_RUN_TIMEOUT_MIN_MS);
}

static const oamr_output_desc_t boot_outputs[] = {
#define OAMR_X_OUT(name, port, pin, level, pull, sig) {name, port, pin, level, pull},
    OAMR_BOARD_OUTPUT_TABLE(OAMR_X_OUT)
#undef OAMR_X_OUT
};

static void test_boot_output_table(void)
{
    size_t i;
    size_t n = sizeof(boot_outputs) / sizeof(boot_outputs[0]);

    CHECK(n == 8u);
    CHECK(oamr_outputs_validate(boot_outputs, n) == OAMR_STATUS_OK);
    for (i = 0u; i < n; i++) {
        if (strncmp(boot_outputs[i].name, "MB7060_TRIG_", 12u) == 0) {
            /* A trigger pulses high to range; between readings, and at boot, it is low. */
            CHECK(boot_outputs[i].inactive_level == 0u);
        }
        if (strcmp(boot_outputs[i].name, "IMU_CS_N") == 0) {
            /* Chip select is active low: inactive is high. */
            CHECK(boot_outputs[i].inactive_level == 1u);
        }
        if (strcmp(boot_outputs[i].name, "LD2_DEBUG_LED") == 0) {
            CHECK(boot_outputs[i].inactive_level == 0u);
        }
        if (strcmp(boot_outputs[i].name, "RESERVED_OUT_PG0") == 0 || strcmp(boot_outputs[i].name, "RESERVED_OUT_PG1") == 0) {
            /* Reserved, held low, with the internal pull-down on. */
            CHECK(boot_outputs[i].inactive_level == 0u);
            CHECK(boot_outputs[i].inactive_level == OAMR_RESERVED_OUT_INACTIVE_LEVEL);
            CHECK(boot_outputs[i].pull_down == 1u);
            CHECK(boot_outputs[i].port == 'G');
            CHECK(boot_outputs[i].pin <= 1u);
        } else {
            CHECK(boot_outputs[i].pull_down == 0u);
        }
    }
    /* The reserved outputs are PG0 and PG1. */
    CHECK(strcmp(boot_outputs[6].name, "RESERVED_OUT_PG0") == 0 && boot_outputs[6].pin == 0u);
    CHECK(strcmp(boot_outputs[7].name, "RESERVED_OUT_PG1") == 0 && boot_outputs[7].pin == 1u);
}

typedef struct {
    const char *name;
    char port;
    unsigned int pin;
    unsigned int pull;
    unsigned int exti;
    const char *signal;
} input_row_t;

static const input_row_t input_rows[] = {
#define OAMR_X_IN(name, port, pin, pull, exti, sig) {name, port, pin, pull, exti, sig},
    OAMR_BOARD_INPUT_TABLE(OAMR_X_IN)
#undef OAMR_X_IN
};

static void test_y32_contacts_mapping(void)
{
    /* The opto polarity (closed level 0): PC8 low = Y32 high = closed, PC8 high = open, unknown stays unknown. */
    CHECK(board_y32_contacts_from_level(OAMR_DEBOUNCE_LOW, 0u) == BOARD_Y32_CLOSED);
    CHECK(board_y32_contacts_from_level(OAMR_DEBOUNCE_HIGH, 0u) == BOARD_Y32_OPEN);
    CHECK(board_y32_contacts_from_level(OAMR_DEBOUNCE_UNKNOWN, 0u) == BOARD_Y32_UNKNOWN);
    /* The other polarity (a front end that is high when closed). */
    CHECK(board_y32_contacts_from_level(OAMR_DEBOUNCE_HIGH, 1u) == BOARD_Y32_CLOSED);
    CHECK(board_y32_contacts_from_level(OAMR_DEBOUNCE_LOW, 1u) == BOARD_Y32_OPEN);
    CHECK(board_y32_contacts_from_level(OAMR_DEBOUNCE_UNKNOWN, 1u) == BOARD_Y32_UNKNOWN);
    /* Unknown is never closed, and nothing but a stable level gives closed (the debouncer starts unknown). */
    CHECK(BOARD_Y32_UNKNOWN == 0);
    CHECK(board_y32_contacts_from_level((oamr_debounce_state_t)7, 0u) == BOARD_Y32_UNKNOWN);
}

static void test_input_table(void)
{
    size_t i;
    size_t j;
    size_t n = sizeof(input_rows) / sizeof(input_rows[0]);
    char expect[24];

    /* The IMU INT1 line and Y32; the E-stop and RESET inputs (PD14, PD15, PF3) are gone with Architecture E. */
    CHECK(n == 2u);
    CHECK(strcmp(input_rows[0].name, "IMU_INT1_IN") == 0 && input_rows[0].port == 'G' && input_rows[0].pin == 12u);
    CHECK(strcmp(input_rows[1].name, "Y32_IN") == 0 && input_rows[1].port == 'C' && input_rows[1].pin == 8u);
    /* IMU INT1 has the internal pull-up. Y32 is behind an optocoupler (the transistor pulls PC8 to ground, external 10 kohm
     * pull-up): PC8 low = contacts closed, and the internal pull-up is on as a backup so a missing pull-up reads "open". */
    CHECK(input_rows[0].pull == OAMR_PIN_PULL_UP);
    CHECK(OAMR_Y32_CONTACTS_CLOSED_LEVEL == 0);
    CHECK(OAMR_Y32_PULL == OAMR_PIN_PULL_UP);
    CHECK(input_rows[1].pull == OAMR_Y32_PULL);
    for (i = 0u; i < n; i++) {
        /* Both edges counted; the EXTI signal name carries the line number. */
        CHECK(input_rows[i].exti == OAMR_EXTI_RISING_FALLING);
        (void)snprintf(expect, sizeof(expect), "GPXTI%u", input_rows[i].pin);
        CHECK(strcmp(input_rows[i].signal, expect) == 0);
        /* One EXTI line per pin number: no two inputs share a line. */
        for (j = 0u; j < i; j++) {
            CHECK(input_rows[i].pin != input_rows[j].pin);
        }
    }
}

typedef struct {
    const char *name;
    char port;
    unsigned int pin;
    unsigned int rank;
    unsigned int channel;
    const char *signal;
} adc_row_t;

static const adc_row_t adc_rows[] = {
#define OAMR_X_ADC(name, port, pin, rank, ch, sig) {name, port, pin, rank, ch, sig},
    OAMR_BOARD_ADC_TABLE(OAMR_X_ADC)
#undef OAMR_X_ADC
};

static void test_adc_table(void)
{
    CHECK(sizeof(adc_rows) / sizeof(adc_rows[0]) == OAMR_SENSE_CHANNELS);
    /* Only A is converted: rank 1 on PA3 = INP15. PC0 (INP10, the M input) is gone with Architecture E. */
    CHECK(strcmp(adc_rows[0].name, "SENSE_A") == 0 && adc_rows[0].port == 'A' && adc_rows[0].pin == 3u);
    CHECK(adc_rows[0].rank == 1u && adc_rows[0].channel == 15u);
}

int main(void)
{
    RUN(test_can_bit_timing);
    RUN(test_timebase_parameters);
    RUN(test_watchdog_timeout);
    RUN(test_watchdog_boot_to_run_switch_is_bounded);
    RUN(test_sense_divider);
    RUN(test_sampling_scheme);
    RUN(test_input_and_loop_parameters);
    RUN(test_transport_selection);
    RUN(test_boot_output_table);
    RUN(test_input_table);
    RUN(test_y32_contacts_mapping);
    RUN(test_adc_table);
    return TEST_END();
}
