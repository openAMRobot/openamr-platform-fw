/* SPDX-License-Identifier: MIT */
/*
 * Arithmetic of the clock source option (Config/oamr_clock_config.h): the numbers of the selected source, the
 * same nominal numbers for both sources side by side, the actual numbers that the PLL settings produce (the 25 MHz
 * source uses the fractional divider: DIVM 2, DIVN 30, FRACN 5898), the legality rules of RM0468 and DS13313,
 * and exhaustive searches of the PLL1 settings that show why the integer settings of the 25 MHz source need a
 * 1 MHz PLL input and which fractional settings stay within 1 ppm. The file is built twice (CMake): once for the
 * default source and once with OAMR_HSE_SOURCE_X3_25MHZ, so the compile-time asserts in the header and the
 * selected-source checks below run for both.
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
    uint32_t fracn;
    uint32_t divp;
    uint32_t divq;
    uint32_t range_code;
} pll_setting_t;

/* The two sources, written out independently of the header's macros. */
static const pll_setting_t sources[] = {
    {"STLINK_MCO_8MHZ", 8000000u, 2u, 96u, 0u, 2u, 8u, 2u},
    {"X3_25MHZ", 25000000u, 2u, 30u, 5898u, 2u, 8u, 3u},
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

/* RM0468 section 8.5.5: VCO = Fref1_ck x (DIVN1 + FRACN1 / 2^13), truncated to whole hertz. */
static uint64_t vco_hz(uint32_t hse, uint32_t m, uint32_t n, uint32_t fracn)
{
    const uint64_t vci = (uint64_t)hse / m;

    return vci * n + (vci * fracn) / 8192u;
}

static uint64_t error_ppb(uint64_t vco)
{
    const uint64_t d = vco > 384000000u ? vco - 384000000u : 384000000u - vco;

    return d * 1000000000u / 384000000u;
}

/* RM0468 limits only: the setting can be programmed. */
static int rm_legal(uint32_t hse, uint32_t m, uint32_t n, uint32_t fracn, uint32_t p, uint32_t code)
{
    uint64_t vci;
    uint64_t vco;

    if (m < 1u || m > 63u || n < 4u || n > 512u || fracn > 8191u || code > 3u) {
        return 0;
    }
    if (p != 1u && (p < 2u || p > 128u || (p % 2u) != 0u)) {
        return 0;
    }
    vci = (uint64_t)hse / m;
    vco = vco_hz(hse, m, n, fracn);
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
    CHECK(OAMR_PLL1_VCI_HZ == 12500000u);
    CHECK(OAMR_PLL1_VCI_HZ >= 8000000u); /* DS13313 Table 39: the sigma-delta lock time is given for 8 MHz and more */
    /* RM0468 section 8.5.5: 12.5 MHz x (30 + 5898 / 8192) = 383 999 633.79 Hz, truncated. */
    CHECK(OAMR_PLL1_VCO_ACTUAL_HZ == 383999633u);
    CHECK(OAMR_SYSCLK_ACTUAL_HZ == 191999816u);
    CHECK(OAMR_PLL1_Q_ACTUAL_HZ == 47999954u);
    CHECK(OAMR_HCLK_ACTUAL_HZ == 95999908u);
    CHECK(OAMR_PCLK1_ACTUAL_HZ == 47999954u);
    CHECK(OAMR_PLL1_VCO_ERROR_PPB == 955u); /* -0.96 ppm */
#else
    const pll_setting_t *want = &sources[0];

    CHECK(OAMR_HSE_BYPASS == 1u);
    CHECK(OAMR_PLL1_VCI_HZ == 4000000u);
    /* Integer mode: the actual clocks are the design values. */
    CHECK(OAMR_PLL1_VCO_ACTUAL_HZ == OAMR_PLL1_VCO_HZ);
    CHECK(OAMR_SYSCLK_ACTUAL_HZ == OAMR_SYSCLK_HZ);
    CHECK(OAMR_PLL1_Q_ACTUAL_HZ == OAMR_PLL1_Q_HZ);
    CHECK(OAMR_HCLK_ACTUAL_HZ == OAMR_HCLK_HZ);
    CHECK(OAMR_PCLK1_ACTUAL_HZ == OAMR_PCLK1_HZ);
    CHECK(OAMR_PLL1_VCO_ERROR_PPB == 0u);
#endif
    CHECK(OAMR_PLL1_VCI_IN_DS_RANGE == 1); /* DS13313 Rev 5 Table 39: PLL input 2 to 16 MHz, both sources */
    CHECK(OAMR_HSE_HZ == want->hse_hz);
    CHECK(OAMR_PLL1_DIVM == want->divm);
    CHECK(OAMR_PLL1_DIVN == want->divn);
    CHECK(OAMR_PLL1_FRACN == want->fracn);
    CHECK(OAMR_PLL1_DIVP == want->divp);
    CHECK(OAMR_PLL1_DIVQ == want->divq);
    CHECK(OAMR_PLL1_VCI_RANGE_CODE == want->range_code);
    CHECK(OAMR_PLL1_VCI_IN_RM_RANGE == 1);
    CHECK(OAMR_PLL1_VCO_ERROR_PPB <= OAMR_CLOCK_MAX_ERROR_PPB);
    CHECK(OAMR_CLOCK_MAX_ERROR_PPB == 1000u);
}

static void test_same_nominal_clocks_for_both_sources(void)
{
    unsigned int i;

    for (i = 0u; i < sizeof(sources) / sizeof(sources[0]); i++) {
        const pll_setting_t *s = &sources[i];
        const uint64_t vco = vco_hz(s->hse_hz, s->divm, s->divn, s->fracn);

        CHECK(s->hse_hz % s->divm == 0u);
        /* The integer source is exactly on the design value, the fractional one within 1 ppm. */
        if (s->fracn == 0u) {
            CHECK(vco == 384000000u);
        } else {
            CHECK(error_ppb(vco) <= 1000u);
        }
        CHECK(vco / s->divp >= 192000000u - 200u && vco / s->divp <= 192000000u + 200u);
        CHECK(rm_legal(s->hse_hz, s->divm, s->divn, s->fracn, s->divp, s->range_code));
        CHECK(ds_input_ok(s->hse_hz, s->divm));
    }
    /* The design values that every timing parameter is derived from did not move. */
    CHECK(OAMR_SYSCLK_HZ == 192000000u);
    CHECK(OAMR_PLL1_Q_HZ == 48000000u);
    CHECK(OAMR_HCLK_HZ == 96000000u);
    CHECK(OAMR_PCLK1_HZ == 48000000u);
    CHECK(OAMR_HCLK_HZ / 96u == 1000000u);        /* TIM13 at 2 x PCLK1 with prescaler 95 */
    CHECK(OAMR_HCLK_HZ / 4u == 24000000u);        /* ADC kernel clock, AHB / 4 */
    CHECK(OAMR_FDCAN_KERNEL_HZ == 48000000u);
    CHECK(OAMR_TIM13_TICK_HZ == 1000000u);
    CHECK(OAMR_ADC_CLOCK_HZ == 24000000u);
    CHECK(OAMR_FDCAN_BITRATE(OAMR_FDCAN1_PRESCALER, OAMR_FDCAN1_SEG1, OAMR_FDCAN1_SEG2) == 500000u);
    CHECK(OAMR_FDCAN_BITRATE(OAMR_FDCAN2_PRESCALER, OAMR_FDCAN2_SEG1, OAMR_FDCAN2_SEG2) == 250000u);
}

static void test_legality_rules_reject_bad_settings(void)
{
    /* 25 MHz with the 8 MHz divider: VCI 12.5 MHz is outside the range code 2 and the VCO is 1200 MHz. */
    CHECK(!rm_legal(25000000u, 2u, 96u, 0u, 2u, 2u));
    /* Right VCI for the code but VCO below 192 MHz (4 MHz x 40 = 160 MHz). */
    CHECK(!rm_legal(8000000u, 2u, 40u, 0u, 2u, 2u));
    /* VCO above 836 MHz (4 MHz x 210 = 840 MHz). */
    CHECK(!rm_legal(8000000u, 2u, 210u, 0u, 2u, 2u));
    /* The range code must match the input: 4 MHz is not in 1 to 2 MHz. */
    CHECK(!rm_legal(8000000u, 2u, 96u, 0u, 2u, 0u));
    /* DIVP must be 1 or even; DIVN at least 4; DIVM 1 to 63. */
    CHECK(!rm_legal(8000000u, 2u, 96u, 0u, 3u, 2u));
    CHECK(!rm_legal(8000000u, 2u, 3u, 0u, 2u, 2u));
    CHECK(!rm_legal(8000000u, 0u, 96u, 0u, 2u, 2u));
    CHECK(!rm_legal(8000000u, 64u, 96u, 0u, 2u, 2u));
    /* FRACN is 13 bits. */
    CHECK(!rm_legal(25000000u, 5u, 76u, 8192u, 2u, 2u));
    /* The legal ones. */
    CHECK(rm_legal(8000000u, 2u, 96u, 0u, 2u, 2u));
    CHECK(rm_legal(25000000u, 25u, 384u, 0u, 2u, 0u));
    CHECK(rm_legal(25000000u, 2u, 30u, 5898u, 2u, 3u));
    CHECK(rm_legal(25000000u, 2u, 30u, 8191u, 2u, 3u));
    CHECK(!rm_legal(25000000u, 2u, 30u, 5898u, 2u, 2u)); /* 12.5 MHz is not in the range of code 2 */
    CHECK(rm_legal(25000000u, 5u, 76u, 6554u, 2u, 2u));  /* the setting first proposed: legal for RM0468, below 8 MHz */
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
                        if (rm_legal(hse, m, n, 0u, p, code)) {
                            r.total++;
                            r.with_m_25 += (m == 25u) ? 1u : 0u;
                            r.in_ds_range += ds_input_ok(hse, m) ? 1u : 0u;
                            r.selected += (m == OAMR_PLL1_DIVM && n == OAMR_PLL1_DIVN && p == OAMR_PLL1_DIVP &&
                                           q == OAMR_PLL1_DIVQ && hse == OAMR_HSE_HZ && OAMR_PLL1_FRACN == 0u) ? 1u : 0u;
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
    /* 25 MHz: every integer solution needs DIVM 25, a PLL input of 1 MHz, which DS13313 Table 39 does not cover. */
    CHECK(b.total == 2u); /* (25, 384, 2, 8) and (25, 192, 1, 4) */
    CHECK(b.with_m_25 == b.total);
    CHECK(b.in_ds_range == 0u);
    /* The default source's setting is found by the search; the 25 MHz source is fractional and is not an integer solution. */
#if OAMR_HSE_SOURCE == OAMR_HSE_SOURCE_X3_25MHZ
    CHECK(b.selected == 0u);
    CHECK(OAMR_PLL1_FRACN != 0u);
#else
    CHECK(a.selected == 1u);
#endif
}

typedef struct {
    unsigned int within_1_ppm;
    unsigned int selected_found;
    unsigned int in_lock_condition;
    unsigned int alt_found;
} frac_search_t;

/* Every fractional setting for a 25 MHz crystal with a whole-hertz PLL input of 2 to 16 MHz (DS13313 Table 39), the
 * ideal FRACN rounded to the nearest integer, that puts the VCO within 1 ppm of 384 MHz. */
static frac_search_t search_fractional(uint32_t hse)
{
    frac_search_t r = {0u, 0u, 0u, 0u};
    uint32_t m;
    uint32_t n;

    for (m = 1u; m <= 63u; m++) {
        const uint64_t vci = hse % m == 0u ? hse / m : 0u;

        if (vci < 2000000u || vci > 16000000u) {
            continue;
        }
        for (n = 4u; n <= 512u; n++) {
            /* ideal FRACN = (384e6 / vci - n) x 8192, rounded: all in integers */
            const int64_t num = ((int64_t)384000000 * 8192) - ((int64_t)vci * n * 8192);
            int64_t f;
            uint64_t vco;

            if (num < 0) {
                continue;
            }
            f = (2 * num + (int64_t)vci) / (2 * (int64_t)vci);
            if (f > 8191) {
                continue;
            }
            vco = vco_hz(hse, m, n, (uint32_t)f);
            if (vco < 192000000u || vco > 836000000u || error_ppb(vco) > 1000u) {
                continue;
            }
            r.within_1_ppm++;
            r.selected_found += (m == 2u && n == 30u && f == 5898) ? 1u : 0u;
            r.alt_found += (m == 5u && n == 76u && f == 6554) ? 1u : 0u;
            r.in_lock_condition += (vci >= 8000000u) ? 1u : 0u;
        }
    }
    return r;
}

static void test_search_of_fractional_settings_for_25_mhz(void)
{
    const frac_search_t r = search_fractional(25000000u);

    /* Exactly five settings with a whole-hertz input of 2 to 16 MHz reach the VCO within 1 ppm: DIVM 2, 4, 5, 8
     * and 10. DIVM 2, DIVN 30, FRACN 5898 (12.5 MHz input) is one of them, and the only one with an input of 8 MHz or
     * more (DS13313 Table 39: the sigma-delta lock time is specified from 8 MHz). */
    CHECK(r.within_1_ppm == 5u);
    CHECK(r.selected_found == 1u);
    CHECK(r.alt_found == 1u);
    CHECK(r.in_lock_condition == 1u);
    /* FRACN 5898 is the best of its neighbours: 5897 and 5899 are further from 384 MHz. */
    CHECK(error_ppb(vco_hz(25000000u, 2u, 30u, 5898u)) == 955u);
    CHECK(error_ppb(vco_hz(25000000u, 2u, 30u, 5897u)) > 955u);
    CHECK(error_ppb(vco_hz(25000000u, 2u, 30u, 5899u)) > 955u);
    CHECK(vco_hz(25000000u, 2u, 30u, 5898u) < 384000000u);
    /* The ideal fraction is (384 / 12.5 - 30) x 8192 = 5898.24: 25 x FRACN is 147450 at 5898, against 147456 x 25 / 25. */
    CHECK(25u * 5898u + 6u == 5898u * 25u + 6u && 5898u * 25u == 147450u && 147456u / 25u == 5898u);
    /* The setting first proposed in platform-fw issue 67 (DIVM 5, DIVN 76, FRACN 6554, a 5 MHz input) is within 1 ppm
     * too (+0.64 ppm) but is outside the 8 MHz condition. */
    CHECK(error_ppb(vco_hz(25000000u, 5u, 76u, 6554u)) == 635u);
    CHECK(vco_hz(25000000u, 5u, 76u, 6554u) > 384000000u);
}

static void test_fractional_alternative_with_divm_3(void)
{
    /* DIVM 3 puts 8.33 MHz at the PLL input (inside RM0468 range code 3 and DS13313 Table 39); the fractional
     * divider then reaches 192 MHz to within 1 ppm but not exactly (RCC_PLL1FRACR is FRACN / 8192). The input is
     * not a whole number of hertz, so the header (which needs DIVM to divide the HSE exactly) does not take it. */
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
    RUN(test_same_nominal_clocks_for_both_sources);
    RUN(test_legality_rules_reject_bad_settings);
    RUN(test_search_of_integer_settings);
    RUN(test_search_of_fractional_settings_for_25_mhz);
    RUN(test_fractional_alternative_with_divm_3);
    return TEST_END();
}
