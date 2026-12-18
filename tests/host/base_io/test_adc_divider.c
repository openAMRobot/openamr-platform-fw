/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "oamr/adc_divider.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>

/* 47 k / 3.9 k divider, 3.3 V reference, 16-bit converter (the 7.17-K A and M sense). */
static const oamr_adc_divider_t board = {47000u, 3900u, 3300u, 16u};
static const oamr_adc_divider_t board12 = {47000u, 3900u, 3300u, 12u};

static uint32_t golden_counts(const oamr_adc_divider_t *d, double volts)
{
    double pin = volts * (double)d->r_bottom_ohm / ((double)d->r_top_ohm + (double)d->r_bottom_ohm);
    double full = (double)((1u << d->adc_bits) - 1u);
    return (uint32_t)floor((pin / ((double)d->vref_mv / 1000.0)) * full + 0.5);
}

static void test_ratio_and_full_scale(void)
{
    /* 3.9 / 50.9 = 0.07662; full scale at 3.3 V is 3.3 * 50.9 / 3.9 = 43.069 V. */
    CHECK(oamr_adc_divider_valid(&board));
    CHECK(oamr_adc_divider_full_scale_counts(&board) == 65535u);
    CHECK(oamr_adc_divider_full_scale_counts(&board12) == 4095u);
    CHECK(oamr_adc_divider_full_scale_input_mv(&board) == 43069u);
    /* 47k || 3.9k = 3.6 kohm as seen by the converter input. */
    CHECK(oamr_adc_divider_source_ohm(&board) == 3601u);
}

static void test_pack_voltages(void)
{
    uint32_t counts = 0u;
    uint32_t pin = 0u;
    uint32_t back = 0u;

    /* 27.6 V is 2.115 V at the pin. */
    CHECK(oamr_adc_input_mv_to_counts(&board, 27600u, &counts) == OAMR_STATUS_OK);
    CHECK(counts == 41997u);
    CHECK(counts == golden_counts(&board, 27.6));
    CHECK(oamr_adc_counts_to_pin_mv(&board, counts, &pin) == OAMR_STATUS_OK);
    CHECK(pin == 2115u);
    CHECK(oamr_adc_counts_to_input_mv(&board, counts, &back) == OAMR_STATUS_OK);
    CHECK(back >= 27599u && back <= 27601u);

    /* 20.0 V (empty pack) and 29.2 V (8S full charge). */
    CHECK(oamr_adc_input_mv_to_counts(&board, 20000u, &counts) == OAMR_STATUS_OK);
    CHECK(oamr_adc_counts_to_pin_mv(&board, counts, &pin) == OAMR_STATUS_OK);
    CHECK(pin == 1532u);
    CHECK(oamr_adc_input_mv_to_counts(&board, 29200u, &counts) == OAMR_STATUS_OK);
    CHECK(oamr_adc_counts_to_pin_mv(&board, counts, &pin) == OAMR_STATUS_OK);
    CHECK(pin == 2237u);

    /* 12-bit converter. */
    CHECK(oamr_adc_input_mv_to_counts(&board12, 27600u, &counts) == OAMR_STATUS_OK);
    CHECK(counts == golden_counts(&board12, 27.6));
    CHECK(counts == 2624u);
}

static void test_edges(void)
{
    uint32_t value = 77u;

    CHECK(oamr_adc_counts_to_input_mv(&board, 0u, &value) == OAMR_STATUS_OK);
    CHECK(value == 0u);
    CHECK(oamr_adc_counts_to_input_mv(&board, 65535u, &value) == OAMR_STATUS_OK);
    CHECK(value == 43069u);
    CHECK(oamr_adc_counts_to_pin_mv(&board, 65535u, &value) == OAMR_STATUS_OK);
    CHECK(value == 3300u);
    /* Counts above full scale are not a reading. */
    CHECK(oamr_adc_counts_to_input_mv(&board, 65536u, &value) == OAMR_STATUS_INVALID);
    CHECK(value == 0u);
    CHECK(oamr_adc_counts_to_pin_mv(&board12, 4096u, &value) == OAMR_STATUS_INVALID);
    CHECK(value == 0u);
    /* Beyond the converter range: saturate and say so. */
    CHECK(oamr_adc_input_mv_to_counts(&board, 43069u, &value) == OAMR_STATUS_OK);
    CHECK(value == 65535u);
    /* 43.0692 V is exactly full scale: 43.070 V is already beyond it. */
    CHECK(oamr_adc_input_mv_to_counts(&board, 43070u, &value) == OAMR_STATUS_OVERFLOW);
    CHECK(value == 65535u);
    CHECK(oamr_adc_input_mv_to_counts(&board, 60000u, &value) == OAMR_STATUS_OVERFLOW);
    CHECK(value == 65535u);
    CHECK(oamr_adc_input_mv_to_counts(&board, UINT32_MAX, &value) == OAMR_STATUS_OVERFLOW);
    CHECK(value == 65535u);
    CHECK(oamr_adc_input_mv_to_counts(&board, 0u, &value) == OAMR_STATUS_OK);
    CHECK(value == 0u);
}

static void test_round_trip_and_monotonic(void)
{
    uint32_t counts;
    uint32_t previous = 0u;
    uint32_t input = 0u;
    uint32_t back = 0u;
    unsigned int worst = 0u;
    unsigned int decreasing = 0u;

    for (counts = 0u; counts <= 65535u; counts++) {
        unsigned int err;

        CHECK(oamr_adc_counts_to_input_mv(&board, counts, &input) == OAMR_STATUS_OK);
        if (input < previous) {
            decreasing++;
        }
        previous = input;
        CHECK(oamr_adc_input_mv_to_counts(&board, input, &back) == OAMR_STATUS_OK);
        err = back > counts ? back - counts : counts - back;
        if (err > worst) {
            worst = err;
        }
    }
    CHECK(decreasing == 0u);
    /* One millivolt is 1.5 converter steps, so the round trip may differ by one. */
    CHECK(worst <= 1u);
}

static void test_matches_double_reference(void)
{
    uint32_t mv;
    unsigned int bad = 0u;

    for (mv = 0u; mv <= 43069u; mv += 7u) {
        uint32_t counts = 0u;

        if (oamr_adc_input_mv_to_counts(&board, mv, &counts) != OAMR_STATUS_OK ||
            counts != golden_counts(&board, (double)mv / 1000.0)) {
            bad++;
        }
    }
    CHECK(bad == 0u);
}

static void test_invalid_dividers(void)
{
    oamr_adc_divider_t bad = board;
    uint32_t value = 5u;

    CHECK(!oamr_adc_divider_valid(NULL));
    bad.r_top_ohm = 0u;
    CHECK(!oamr_adc_divider_valid(&bad));
    bad = board;
    bad.r_bottom_ohm = 0u;
    CHECK(!oamr_adc_divider_valid(&bad));
    bad = board;
    bad.r_top_ohm = 10000001u;
    CHECK(!oamr_adc_divider_valid(&bad));
    bad = board;
    bad.vref_mv = 0u;
    CHECK(!oamr_adc_divider_valid(&bad));
    bad = board;
    bad.vref_mv = 5001u;
    CHECK(!oamr_adc_divider_valid(&bad));
    bad = board;
    bad.adc_bits = 7u;
    CHECK(!oamr_adc_divider_valid(&bad));
    bad.adc_bits = 17u;
    CHECK(!oamr_adc_divider_valid(&bad));
    /* Full-scale input that does not fit in 32 bits of millivolts. */
    bad = board;
    bad.r_top_ohm = 10000000u;
    bad.r_bottom_ohm = 1u;
    bad.vref_mv = 5000u;
    CHECK(!oamr_adc_divider_valid(&bad));

    bad.adc_bits = 7u;
    CHECK(oamr_adc_counts_to_input_mv(&bad, 1u, &value) == OAMR_STATUS_INVALID);
    CHECK(value == 0u);
    CHECK(oamr_adc_input_mv_to_counts(&bad, 1u, &value) == OAMR_STATUS_INVALID);
    CHECK(oamr_adc_divider_full_scale_counts(&bad) == 0u);
    CHECK(oamr_adc_divider_full_scale_input_mv(&bad) == 0u);
    CHECK(oamr_adc_divider_source_ohm(&bad) == 0u);
    CHECK(oamr_adc_counts_to_input_mv(&board, 1u, NULL) == OAMR_STATUS_INVALID);
    CHECK(oamr_adc_counts_to_pin_mv(&board, 1u, NULL) == OAMR_STATUS_INVALID);
    CHECK(oamr_adc_input_mv_to_counts(&board, 1u, NULL) == OAMR_STATUS_INVALID);
}

int main(void)
{
    RUN(test_ratio_and_full_scale);
    RUN(test_pack_voltages);
    RUN(test_edges);
    RUN(test_round_trip_and_monotonic);
    RUN(test_matches_double_reference);
    RUN(test_invalid_dividers);
    return TEST_END();
}
