/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "oamr/adc_average.h"

#include <stddef.h>
#include <stdint.h>

/* The 7.17-K sense input: 47 kohm / 3.9 kohm, 3.3 V reference, 16-bit converter. */
static const oamr_adc_divider_t board = {47000u, 3900u, 3300u, 16u};

static void test_plain_average_and_rounding(void)
{
    const uint16_t s[4] = {100u, 101u, 101u, 101u}; /* mean 100.75 */
    oamr_adc_average_t a;

    CHECK(oamr_adc_average(s, 4u, 1u, 65535u, &a) == OAMR_STATUS_OK);
    CHECK(a.mean_counts == 101u);
    CHECK(a.min_counts == 100u);
    CHECK(a.max_counts == 101u);
    CHECK(!a.saturated);
    {
        const uint16_t h[2] = {10u, 11u}; /* 10.5 rounds half up */
        CHECK(oamr_adc_average(h, 2u, 1u, 65535u, &a) == OAMR_STATUS_OK);
        CHECK(a.mean_counts == 11u);
    }
    {
        const uint16_t one[1] = {777u};
        CHECK(oamr_adc_average(one, 1u, 1u, 65535u, &a) == OAMR_STATUS_OK);
        CHECK(a.mean_counts == 777u);
    }
}

static void test_noise_averages_out(void)
{
    uint16_t s[16];
    oamr_adc_average_t a;
    unsigned int i;

    /* 16 samples of 41997 plus symmetric noise of +-8 counts. */
    for (i = 0u; i < 16u; i++) {
        s[i] = (uint16_t)(41997u + ((i % 2u) == 0u ? (i % 8u) : 0u) - ((i % 2u) == 1u ? (i % 8u) : 0u));
    }
    CHECK(oamr_adc_average(s, 16u, 1u, 65535u, &a) == OAMR_STATUS_OK);
    CHECK(a.mean_counts >= 41995u && a.mean_counts <= 41999u);
    CHECK(a.max_counts - a.min_counts <= 14u);
}

static void test_interleaved_channels(void)
{
    /* One regular sequence A, M, A, M ... as a DMA buffer would hold it. */
    uint16_t buf[32];
    oamr_adc_average_t a;
    oamr_adc_average_t m;
    unsigned int i;

    for (i = 0u; i < 16u; i++) {
        buf[2u * i] = (uint16_t)(40000u + i);  /* A */
        buf[2u * i + 1u] = (uint16_t)(1500u + i); /* M */
    }
    CHECK(oamr_adc_average(&buf[0], 16u, 2u, 65535u, &a) == OAMR_STATUS_OK);
    CHECK(oamr_adc_average(&buf[1], 16u, 2u, 65535u, &m) == OAMR_STATUS_OK);
    CHECK(a.mean_counts == 40008u); /* 40007.5 rounds up */
    CHECK(m.mean_counts == 1508u);  /* 1507.5 rounds up */
    CHECK(a.min_counts == 40000u && a.max_counts == 40015u);
    CHECK(m.min_counts == 1500u && m.max_counts == 1515u);
}

static void test_saturation_at_full_scale(void)
{
    const uint16_t s[4] = {65535u, 65535u, 65535u, 65535u};
    const uint16_t one[4] = {1000u, 65535u, 1000u, 1000u};
    oamr_adc_average_t a;
    uint32_t mv = 0u;
    bool sat = false;

    CHECK(oamr_adc_average(s, 4u, 1u, 65535u, &a) == OAMR_STATUS_OK);
    CHECK(a.mean_counts == 65535u && a.saturated && a.saturated_count == 4u);
    CHECK(oamr_adc_average(one, 4u, 1u, 65535u, &a) == OAMR_STATUS_OK);
    CHECK(a.saturated && a.saturated_count == 1u);
    /* Through the divider: full scale is 43.069 V and is flagged. */
    CHECK(oamr_adc_average_to_input_mv(&board, s, 4u, 1u, &mv, &sat) == OAMR_STATUS_OK);
    CHECK(mv == 43069u);
    CHECK(sat);
    /* A code above full scale is not a reading. */
    {
        const uint16_t bad[2] = {100u, 4096u};
        CHECK(oamr_adc_average(bad, 2u, 1u, 4095u, &a) == OAMR_STATUS_INVALID);
        CHECK(a.mean_counts == 0u && !a.saturated);
    }
}

static void test_reading_near_zero_volts(void)
{
    const uint16_t zero[16] = {0u};
    uint16_t small[16];
    oamr_adc_average_t a;
    uint32_t mv = 99u;
    bool sat = true;
    unsigned int i;

    CHECK(oamr_adc_average(zero, 16u, 1u, 65535u, &a) == OAMR_STATUS_OK);
    CHECK(a.mean_counts == 0u && !a.saturated);
    CHECK(oamr_adc_average_to_input_mv(&board, zero, 16u, 1u, &mv, &sat) == OAMR_STATUS_OK);
    CHECK(mv == 0u);
    CHECK(!sat);
    /* A few counts of offset or noise reads as a fraction of a volt: 1522 counts is 1 V. */
    for (i = 0u; i < 16u; i++) {
        small[i] = (uint16_t)(i % 3u);
    }
    CHECK(oamr_adc_average_to_input_mv(&board, small, 16u, 1u, &mv, &sat) == OAMR_STATUS_OK);
    CHECK(mv <= 3u);
    {
        uint16_t one_v[8];

        for (i = 0u; i < 8u; i++) {
            one_v[i] = 1522u;
        }
        CHECK(oamr_adc_average_to_input_mv(&board, one_v, 8u, 1u, &mv, &sat) == OAMR_STATUS_OK);
        CHECK(mv >= 999u && mv <= 1001u);
    }
}

static void test_scaling_through_divider(void)
{
    uint16_t s[16];
    uint32_t mv = 0u;
    bool sat = true;
    unsigned int i;

    /* 27.6 V is code 41997; 32 V is code 48692, 2.452 V at the pin. */
    for (i = 0u; i < 16u; i++) {
        s[i] = 41997u;
    }
    CHECK(oamr_adc_average_to_input_mv(&board, s, 16u, 1u, &mv, &sat) == OAMR_STATUS_OK);
    CHECK(mv >= 27599u && mv <= 27601u);
    CHECK(!sat);
    for (i = 0u; i < 16u; i++) {
        s[i] = 48692u;
    }
    CHECK(oamr_adc_average_to_input_mv(&board, s, 16u, 1u, &mv, &sat) == OAMR_STATUS_OK);
    CHECK(mv >= 31999u && mv <= 32001u);
    CHECK(!sat);
    {
        uint32_t pin = 0u;

        CHECK(oamr_adc_counts_to_pin_mv(&board, 48692u, &pin) == OAMR_STATUS_OK);
        CHECK(pin == 2452u); /* 32 V x 3.9 / 50.9 = 2.4519 V */
    }
}

static void test_argument_checks(void)
{
    const uint16_t s[4] = {1u, 2u, 3u, 4u};
    oamr_adc_average_t a;
    oamr_adc_divider_t bad = board;
    uint32_t mv = 5u;
    bool sat = true;
    static uint16_t big[OAMR_ADC_AVERAGE_MAX_SAMPLES + 1u];

    CHECK(oamr_adc_average(NULL, 4u, 1u, 65535u, &a) == OAMR_STATUS_INVALID);
    CHECK(oamr_adc_average(s, 0u, 1u, 65535u, &a) == OAMR_STATUS_INVALID);
    CHECK(oamr_adc_average(s, 4u, 0u, 65535u, &a) == OAMR_STATUS_INVALID);
    CHECK(oamr_adc_average(s, 4u, 1u, 0u, &a) == OAMR_STATUS_INVALID);
    CHECK(oamr_adc_average(s, 4u, 1u, 65536u, &a) == OAMR_STATUS_INVALID);
    CHECK(oamr_adc_average(s, 4u, 1u, 65535u, NULL) == OAMR_STATUS_INVALID);
    CHECK(oamr_adc_average(big, OAMR_ADC_AVERAGE_MAX_SAMPLES + 1u, 1u, 65535u, &a) == OAMR_STATUS_INVALID);
    CHECK(oamr_adc_average(big, OAMR_ADC_AVERAGE_MAX_SAMPLES, 1u, 65535u, &a) == OAMR_STATUS_OK);
    /* The largest sum, 4096 samples of 65535, does not overflow. */
    {
        unsigned int i;

        for (i = 0u; i < OAMR_ADC_AVERAGE_MAX_SAMPLES; i++) {
            big[i] = 65535u;
        }
        CHECK(oamr_adc_average(big, OAMR_ADC_AVERAGE_MAX_SAMPLES, 1u, 65535u, &a) == OAMR_STATUS_OK);
        CHECK(a.mean_counts == 65535u);
    }
    bad.adc_bits = 7u;
    CHECK(oamr_adc_average_to_input_mv(&bad, s, 4u, 1u, &mv, &sat) == OAMR_STATUS_INVALID);
    CHECK(mv == 0u && !sat);
    CHECK(oamr_adc_average_to_input_mv(&board, s, 4u, 1u, NULL, &sat) == OAMR_STATUS_INVALID);
    CHECK(oamr_adc_average_to_input_mv(&board, s, 4u, 1u, &mv, NULL) == OAMR_STATUS_INVALID);
}

/* The board's 12-bit setting: full-scale code 4095, one code 10.5 mV at the input. */
static const oamr_adc_divider_t board12 = {47000u, 3900u, 3300u, 12u};

static void test_12_bit_scaling_and_full_scale(void)
{
    uint16_t s[16];
    uint32_t mv = 0u;
    bool sat = true;
    oamr_adc_average_t a;
    unsigned int i;

    CHECK(oamr_adc_divider_full_scale_counts(&board12) == 4095u);
    /* 27.6 V (charger CV) is code 2624, 32 V is code 3043 (2.452 V at the pin). */
    for (i = 0u; i < 16u; i++) {
        s[i] = 2624u;
    }
    CHECK(oamr_adc_average_to_input_mv(&board12, s, 16u, 1u, &mv, &sat) == OAMR_STATUS_OK);
    CHECK(mv >= 27590u && mv <= 27610u && !sat);
    for (i = 0u; i < 16u; i++) {
        s[i] = 3043u;
    }
    CHECK(oamr_adc_average_to_input_mv(&board12, s, 16u, 1u, &mv, &sat) == OAMR_STATUS_OK);
    CHECK(mv >= 31995u && mv <= 32010u && !sat);
    /* Full scale: 4095 is valid, flags saturation and reads 43.069 V; 4096 is not a 12-bit code. */
    for (i = 0u; i < 16u; i++) {
        s[i] = 4095u;
    }
    CHECK(oamr_adc_average(s, 16u, 1u, 4095u, &a) == OAMR_STATUS_OK && a.saturated && a.saturated_count == 16u);
    CHECK(oamr_adc_average_to_input_mv(&board12, s, 16u, 1u, &mv, &sat) == OAMR_STATUS_OK);
    CHECK(mv == 43069u && sat);
    s[5] = 4096u;
    CHECK(oamr_adc_average_to_input_mv(&board12, s, 16u, 1u, &mv, &sat) == OAMR_STATUS_INVALID);
    CHECK(mv == 0u && !sat);
}

static void test_12_bit_near_zero_and_one_volt(void)
{
    uint16_t s[16];
    uint32_t mv = 99u;
    bool sat = true;
    unsigned int i;

    for (i = 0u; i < 16u; i++) {
        s[i] = 0u;
    }
    CHECK(oamr_adc_average_to_input_mv(&board12, s, 16u, 1u, &mv, &sat) == OAMR_STATUS_OK);
    CHECK(mv == 0u && !sat);
    /* One or two codes of offset or noise is at most 21 mV at the input. */
    for (i = 0u; i < 16u; i++) {
        s[i] = (uint16_t)(i % 3u);
    }
    CHECK(oamr_adc_average_to_input_mv(&board12, s, 16u, 1u, &mv, &sat) == OAMR_STATUS_OK);
    CHECK(mv <= 11u);
    /* The 1 V all-open threshold is code 95. */
    for (i = 0u; i < 16u; i++) {
        s[i] = 95u;
    }
    CHECK(oamr_adc_average_to_input_mv(&board12, s, 16u, 1u, &mv, &sat) == OAMR_STATUS_OK);
    CHECK(mv >= 995u && mv <= 1005u);
}

static void test_a_and_m_tied_together_read_alike(void)
{
    /* A and M wired to the same node: the interleaved buffer carries the same level plus a code or two
     * of independent noise on each channel; the two averages differ by far less than 0.1 V. */
    uint16_t buf[32];
    uint32_t a_mv = 0u;
    uint32_t m_mv = 0u;
    bool sat = false;
    unsigned int i;

    for (i = 0u; i < 16u; i++) {
        buf[2u * i] = (uint16_t)(2624u + (i % 3u) - 1u);       /* A: 2623 .. 2625 */
        buf[2u * i + 1u] = (uint16_t)(2624u + ((i + 1u) % 3u) - 1u); /* M, another phase */
    }
    CHECK(oamr_adc_average_to_input_mv(&board12, &buf[0], 16u, 2u, &a_mv, &sat) == OAMR_STATUS_OK);
    CHECK(oamr_adc_average_to_input_mv(&board12, &buf[1], 16u, 2u, &m_mv, &sat) == OAMR_STATUS_OK);
    CHECK(a_mv > 27000u && m_mv > 27000u);
    CHECK((a_mv > m_mv ? a_mv - m_mv : m_mv - a_mv) < 100u);
    /* Even a worst case of 3 codes between the two averages is 32 mV, under 0.1 V. */
    CHECK(3u * (43069u / 4096u + 1u) < 100u);
}

int main(void)
{
    RUN(test_plain_average_and_rounding);
    RUN(test_noise_averages_out);
    RUN(test_interleaved_channels);
    RUN(test_saturation_at_full_scale);
    RUN(test_reading_near_zero_volts);
    RUN(test_scaling_through_divider);
    RUN(test_argument_checks);
    RUN(test_12_bit_scaling_and_full_scale);
    RUN(test_12_bit_near_zero_and_one_volt);
    RUN(test_a_and_m_tied_together_read_alike);
    return TEST_END();
}
