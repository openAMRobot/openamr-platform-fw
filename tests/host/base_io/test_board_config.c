/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "oamr/adc_divider.h"
#include "oamr/output_safe_state.h"
#include "oamr/tick_clock.h"
#include "oamr_board_config.h"
#include "oamr_board_pins.h"

#include <stddef.h>
#include <stdint.h>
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
    /* timeout = prescaler * (reload + 1) / f_LSI with the LSI limits of DS13313 Table 38. */
    CHECK(OAMR_IWDG_TIMEOUT_MS == 100u);
    CHECK(OAMR_IWDG_PRESCALER_DIV == 8u);
    CHECK(OAMR_IWDG_RELOAD == 399u);
    CHECK(OAMR_IWDG_PRESCALER_DIV * (OAMR_IWDG_RELOAD + 1u) == 3200u);
    CHECK(OAMR_IWDG_TIMEOUT_NOMINAL_MS == 100u);
    /* Worst case: fastest LSI 33.6 kHz gives 95.2 ms; slowest 29.4 kHz gives 108.8 ms. */
    CHECK(OAMR_IWDG_TIMEOUT_MIN_MS == 95u);
    CHECK(OAMR_IWDG_TIMEOUT_MAX_MS == 108u);
    CHECK((OAMR_IWDG_PRESCALER_DIV * (OAMR_IWDG_RELOAD + 1u) * 10000u) / OAMR_LSI_MAX_HZ == 952u);
    CHECK((OAMR_IWDG_PRESCALER_DIV * (OAMR_IWDG_RELOAD + 1u) * 10000u) / OAMR_LSI_MIN_HZ == 1088u);
    /* Even the shortest timeout leaves at least twice the allowed main-loop stall. */
    CHECK(OAMR_MAIN_LOOP_STALL_BUDGET_MS == 45u);
    CHECK(OAMR_IWDG_TIMEOUT_MIN_MS >= 2u * OAMR_MAIN_LOOP_STALL_BUDGET_MS);
    /* The LSI limits themselves must bracket the nominal value. */
    CHECK(OAMR_LSI_MIN_HZ < OAMR_LSI_NOMINAL_HZ && OAMR_LSI_NOMINAL_HZ < OAMR_LSI_MAX_HZ);
    /* The 12-bit reload leaves room to lengthen the timeout to about 975 ms (fastest LSI) at this prescaler. */
    CHECK((OAMR_IWDG_PRESCALER_DIV * 4096u * 1000u) / OAMR_LSI_MAX_HZ == 975u);
    /* A prescaler 4 / reload 799 pair would also give 100 ms; it is not the chosen one. */
    CHECK((4u * 800u * 1000u) / OAMR_LSI_NOMINAL_HZ == OAMR_IWDG_TIMEOUT_MS);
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
    /* The start and discharged thresholds convert to distinct, ordered codes. */
    {
        uint32_t a_min = 0u;
        uint32_t m_max = 0u;

        CHECK(oamr_adc_input_mv_to_counts(&d, OAMR_SENSE_A_START_MIN_MV, &a_min) == OAMR_STATUS_OK);
        CHECK(oamr_adc_input_mv_to_counts(&d, OAMR_SENSE_M_DISCHARGED_MAX_MV, &m_max) == OAMR_STATUS_OK);
        CHECK(a_min == 34997u);
        CHECK(m_max == 1522u);
        CHECK(m_max < a_min);
    }
}

static const oamr_output_desc_t boot_outputs[] = {
#define OAMR_X_OUT(name, port, pin, level, sig) {name, port, pin, level},
    OAMR_BOARD_OUTPUT_TABLE(OAMR_X_OUT)
#undef OAMR_X_OUT
};

static void test_boot_output_table(void)
{
    size_t i;
    size_t n = sizeof(boot_outputs) / sizeof(boot_outputs[0]);

    CHECK(n == 6u);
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
    }
}

int main(void)
{
    RUN(test_can_bit_timing);
    RUN(test_timebase_parameters);
    RUN(test_watchdog_timeout);
    RUN(test_sense_divider);
    RUN(test_boot_output_table);
    return TEST_END();
}
