/* SPDX-License-Identifier: MIT */
/*
 * Arithmetic of the clock source option (Config/oamr_clock_config.h): the numbers of the selected source, the
 * same numbers for both sources side by side, the legality rules of RM0468 and DS13313, and an exhaustive search
 * of the PLL1 settings that shows why the 25 MHz source needs a 1 MHz PLL input. The file is built twice (CMake):
 * once for the default source and once with OAMR_HSE_SOURCE_X3_25MHZ, so the compile-time asserts in the header
 * and the selected-source checks below run for both.
 */
#include "test_harness.h"

#include "oamr_board_config.h"
#include "oamr_clock_config.h"

#include <stdint.h>
#include <stdio.h>

typedef struct {
    const char *name;
    uint32_t hse_hz;
    uint32_t divm;
    uint32_t divn;
    uint32_t divp;
    uint32_t divq;
    uint32_t range_code;
} pll_setting_t;

/* The two sources, written out independently of the header's macros. */
static const pll_setting_t sources[] = {
    {"STLINK_MCO_8MHZ", 8000000u, 2u, 96u, 2u, 8u, 2u},
    {"X3_25MHZ", 25000000u, 25u, 384u, 2u, 8u, 0u},
};

static uint32_t range_min(uint32_t code)
{
    static const uint32_t v[4] = {1000000u, 2000000u, 4000000u, 8000000u};
    return v[code];
}

static uint32_t range_max(uint32_t code)
{
    static const uint32_t v[4] = {2000000u, 4000000u, 8000000u, 16000000u};
    return v[code];
}

/* RM0468 limits only: the setting can be programmed. */
static int rm_legal(uint32_t hse, uint32_t m, uint32_t n, uint32_t p, uint32_t code)
{
    uint64_t vci;
    uint64_t vco;

    if (m < 1u || m > 63u || n < 4u || n > 512u || code > 3u) {
        return 0;
    }
    if (p != 1u && (p < 2u || p > 128u || (p % 2u) != 0u)) {
        return 0;
    }
    vci = (uint64_t)hse / m;
    vco = vci * n;
    return vci >= range_min(code) && vci <= range_max(code) && vco >= 192000000u && vco <= 836000000u;
}

static int ds_input_ok(uint32_t hse, uint32_t m)
{
    return hse / m >= 2000000u && hse / m <= 16000000u;
}

static void test_selected_source_numbers(void)
{
#if OAMR_HSE_SOURCE == OAMR_HSE_SOURCE_X3_25MHZ
    const pll_setting_t *want = &sources[1];

    CHECK(OAMR_HSE_BYPASS == 0u);
    CHECK(OAMR_PLL1_VCI_HZ == 1000000u);
    CHECK(OAMR_PLL1_VCI_IN_DS_RANGE == 0); /* below DS13313 Table 39 minimum: TODO(Evans), see the header */
#else
    const pll_setting_t *want = &sources[0];

    CHECK(OAMR_HSE_BYPASS == 1u);
    CHECK(OAMR_PLL1_VCI_HZ == 4000000u);
    CHECK(OAMR_PLL1_VCI_IN_DS_RANGE == 1);
#endif
    CHECK(OAMR_HSE_HZ == want->hse_hz);
    CHECK(OAMR_PLL1_DIVM == want->divm);
    CHECK(OAMR_PLL1_DIVN == want->divn);
    CHECK(OAMR_PLL1_DIVP == want->divp);
    CHECK(OAMR_PLL1_DIVQ == want->divq);
    CHECK(OAMR_PLL1_VCI_RANGE_CODE == want->range_code);
    CHECK(OAMR_PLL1_VCI_IN_RM_RANGE == 1);
    CHECK(OAMR_PLL1_FRACN == 0u);
}

static void test_same_clocks_for_both_sources(void)
{
    unsigned int i;

    for (i = 0u; i < sizeof(sources) / sizeof(sources[0]); i++) {
        const pll_setting_t *s = &sources[i];
        const uint64_t vco = ((uint64_t)s->hse_hz / s->divm) * s->divn;

        CHECK(s->hse_hz % s->divm == 0u);
        CHECK(vco == 384000000u);
        CHECK(vco / s->divp == 192000000u);                 /* SYSCLK */
        CHECK(vco / s->divq == 48000000u);                  /* FDCAN kernel clock */
        CHECK(vco / s->divp / 2u == 96000000u);             /* HCLK */
        CHECK(vco / s->divp / 2u / 2u == 48000000u);        /* PCLK1 */
        CHECK(vco / s->divp / 2u / 96u == 1000000u);        /* TIM13 at 2 x PCLK1 with prescaler 95 */
        CHECK(vco / s->divp / 2u / 4u == 24000000u);        /* ADC kernel clock, AHB / 4 */
        CHECK(rm_legal(s->hse_hz, s->divm, s->divn, s->divp, s->range_code));
    }
    /* The downstream numbers of the selected source did not move. */
    CHECK(OAMR_FDCAN_KERNEL_HZ == 48000000u);
    CHECK(OAMR_TIM13_TICK_HZ == 1000000u);
    CHECK(OAMR_ADC_CLOCK_HZ == 24000000u);
    CHECK(OAMR_FDCAN_BITRATE(OAMR_FDCAN1_PRESCALER, OAMR_FDCAN1_SEG1, OAMR_FDCAN1_SEG2) == 500000u);
    CHECK(OAMR_FDCAN_BITRATE(OAMR_FDCAN2_PRESCALER, OAMR_FDCAN2_SEG1, OAMR_FDCAN2_SEG2) == 250000u);
}

static void test_legality_rules_reject_bad_settings(void)
{
    /* 25 MHz with the 8 MHz divider: VCI 12.5 MHz is outside the range code 2 and the VCO is 1200 MHz. */
    CHECK(!rm_legal(25000000u, 2u, 96u, 2u, 2u));
    /* Right VCI for the code but VCO below 192 MHz (4 MHz x 40 = 160 MHz). */
    CHECK(!rm_legal(8000000u, 2u, 40u, 2u, 2u));
    /* VCO above 836 MHz (4 MHz x 210 = 840 MHz). */
    CHECK(!rm_legal(8000000u, 2u, 210u, 2u, 2u));
    /* The range code must match the input: 4 MHz is not in 1 to 2 MHz. */
    CHECK(!rm_legal(8000000u, 2u, 96u, 2u, 0u));
    /* DIVP must be 1 or even; DIVN at least 4; DIVM 1 to 63. */
    CHECK(!rm_legal(8000000u, 2u, 96u, 3u, 2u));
    CHECK(!rm_legal(8000000u, 2u, 3u, 2u, 2u));
    CHECK(!rm_legal(8000000u, 0u, 96u, 2u, 2u));
    CHECK(!rm_legal(8000000u, 64u, 96u, 2u, 2u));
    /* The legal ones. */
    CHECK(rm_legal(8000000u, 2u, 96u, 2u, 2u));
    CHECK(rm_legal(25000000u, 25u, 384u, 2u, 0u));
}

typedef struct {
    unsigned int total;
    unsigned int with_m_25;
    unsigned int in_ds_range;
    unsigned int selected;
} search_result_t;

/* Every integer PLL1 setting that gives SYSCLK = 192 MHz and pll1_q = 48 MHz from the given HSE, with the RM0468
 * limits (range code chosen from the VCI, VCO 192 to 836 MHz). */
static search_result_t search(uint32_t hse)
{
    search_result_t r = {0u, 0u, 0u, 0u};
    uint32_t m;
    uint32_t n;
    uint32_t p;
    uint32_t q;
    uint32_t code;

    for (m = 1u; m <= 63u; m++) {
        for (n = 4u; n <= 512u; n++) {
            for (p = 1u; p <= 128u; p += (p == 1u) ? 1u : 2u) {
                const uint64_t vco = ((uint64_t)hse / m) * n;

                if ((uint64_t)hse % m != 0u || vco % p != 0u || vco / p != 192000000u) {
                    continue;
                }
                for (q = 1u; q <= 128u; q++) {
                    if (vco % q != 0u || vco / q != 48000000u) {
                        continue;
                    }
                    /* A setting counts once, if some PLL1RGE code makes it legal (the ranges share their ends). */
                    for (code = 0u; code <= 3u; code++) {
                        if (rm_legal(hse, m, n, p, code)) {
                            r.total++;
                            r.with_m_25 += (m == 25u) ? 1u : 0u;
                            r.in_ds_range += ds_input_ok(hse, m) ? 1u : 0u;
                            r.selected += (m == OAMR_PLL1_DIVM && n == OAMR_PLL1_DIVN && p == OAMR_PLL1_DIVP &&
                                           q == OAMR_PLL1_DIVQ && hse == OAMR_HSE_HZ) ? 1u : 0u;
                            break;
                        }
                    }
                }
            }
        }
    }
    return r;
}

static void test_search_of_integer_settings(void)
{
    const search_result_t a = search(8000000u);
    const search_result_t b = search(25000000u);

    /* 8 MHz: the board's setting is one of several, and one at least is inside the data sheet input range. */
    CHECK(a.total >= 1u);
    CHECK(a.in_ds_range >= 1u);
    /* 25 MHz: every solution needs DIVM 25, a PLL input of 1 MHz, which DS13313 Table 39 does not cover. */
    CHECK(b.total == 2u); /* (25, 384, 2, 8) and (25, 192, 1, 4) */
    CHECK(b.with_m_25 == b.total);
    CHECK(b.in_ds_range == 0u);
    /* The selected setting is found by the search. */
#if OAMR_HSE_SOURCE == OAMR_HSE_SOURCE_X3_25MHZ
    CHECK(b.selected == 1u);
#else
    CHECK(a.selected == 1u);
#endif
}

static void test_fractional_alternative_for_25_mhz(void)
{
    /* DIVM 3 puts 8.33 MHz at the PLL input (inside RM0468 range code 3 and DS13313 Table 39); the fractional
     * divider then reaches 192 MHz to within 1 ppm but not exactly (RCC_PLL1FRACR is FRACN / 8192). */
    const double vci = 25000000.0 / 3.0;
    const double vco = vci * (46.0 + 655.0 / 8192.0);
    const double sysclk = vco / 2.0;
    const double ppm = (sysclk - 192000000.0) / 192000000.0 * 1e6;

    CHECK(vci >= 8000000.0 && vci <= 16000000.0);
    CHECK(vco >= 192000000.0 && vco <= 836000000.0);
    CHECK(ppm < -0.9 && ppm > -1.0);
    CHECK(sysclk > 191999000.0 && sysclk < 192000000.0);
}

int main(void)
{
    RUN(test_selected_source_numbers);
    RUN(test_same_clocks_for_both_sources);
    RUN(test_legality_rules_reject_bad_settings);
    RUN(test_search_of_integer_settings);
    RUN(test_fractional_alternative_for_25_mhz);
    return TEST_END();
}
