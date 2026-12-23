/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "oamr/iwdg_timing.h"

#include <stddef.h>

/* DS13313 Rev 5 Table 38: 32 kHz typical, 29.4 to 33.6 kHz over temperature and supply. */
#define LSI_NOM 32000u
#define LSI_MIN 29400u
#define LSI_MAX 33600u

static void test_pr_codes(void)
{
    CHECK(oamr_iwdg_pr_code(4u) == 0u);
    CHECK(oamr_iwdg_pr_code(8u) == 1u);
    CHECK(oamr_iwdg_pr_code(16u) == 2u);
    CHECK(oamr_iwdg_pr_code(32u) == 3u);
    CHECK(oamr_iwdg_pr_code(64u) == 4u);
    CHECK(oamr_iwdg_pr_code(128u) == 5u);
    CHECK(oamr_iwdg_pr_code(256u) == 6u);
    CHECK(oamr_iwdg_pr_code(0u) == UINT32_MAX);
    CHECK(oamr_iwdg_pr_code(2u) == UINT32_MAX);
    CHECK(oamr_iwdg_pr_code(12u) == UINT32_MAX);
    CHECK(oamr_iwdg_pr_code(512u) == UINT32_MAX);
}

static void test_pick_div_by_reach(void)
{
    /* 4096 counts at 32 kHz: /4 reaches 512 ms, /8 reaches 1.024 s, /16 reaches 2.048 s. */
    CHECK(oamr_iwdg_pick_div(100u, LSI_NOM) == 4u);
    CHECK(oamr_iwdg_pick_div(512u, LSI_NOM) == 4u);
    CHECK(oamr_iwdg_pick_div(513u, LSI_NOM) == 8u);
    CHECK(oamr_iwdg_pick_div(1000u, LSI_NOM) == 8u);
    CHECK(oamr_iwdg_pick_div(1025u, LSI_NOM) == 16u);
    CHECK(oamr_iwdg_pick_div(32768u, LSI_NOM) == 256u);
    CHECK(oamr_iwdg_pick_div(32769u, LSI_NOM) == 0u);
    CHECK(oamr_iwdg_pick_div(0u, LSI_NOM) == 0u);
    CHECK(oamr_iwdg_pick_div(100u, 0u) == 0u);
}

static void test_reload_for_run_and_boot_timeouts(void)
{
    uint32_t reload = 7777u;

    /* The run timeout: 100 ms at /8 is 400 counts. At /4 it would be 800. */
    CHECK(oamr_iwdg_reload_for(100u, 8u, LSI_NOM, &reload) == OAMR_STATUS_OK && reload == 399u);
    CHECK(oamr_iwdg_reload_for(100u, 4u, LSI_NOM, &reload) == OAMR_STATUS_OK && reload == 799u);
    /* The boot timeout: 500 ms at /8 is 2000 counts. */
    CHECK(oamr_iwdg_reload_for(500u, 8u, LSI_NOM, &reload) == OAMR_STATUS_OK && reload == 1999u);
    /* The same 500 ms at /32 is 500 counts (the earlier run setting). */
    CHECK(oamr_iwdg_reload_for(500u, 32u, LSI_NOM, &reload) == OAMR_STATUS_OK && reload == 499u);
    /* Limits: one count and 4096 counts. */
    CHECK(oamr_iwdg_reload_for(1u, 32u, LSI_NOM, &reload) == OAMR_STATUS_OK && reload == 0u);
    CHECK(oamr_iwdg_reload_for(1024u, 8u, LSI_NOM, &reload) == OAMR_STATUS_OK && reload == 4095u);
}

static void test_reload_for_rejects_bad_input_and_leaves_output(void)
{
    uint32_t reload = 7777u;

    CHECK(oamr_iwdg_reload_for(1025u, 8u, LSI_NOM, &reload) == OAMR_STATUS_INVALID); /* 4100 counts */
    CHECK(oamr_iwdg_reload_for(0u, 8u, LSI_NOM, &reload) == OAMR_STATUS_INVALID);
    CHECK(oamr_iwdg_reload_for(100u, 5u, LSI_NOM, &reload) == OAMR_STATUS_INVALID);
    CHECK(oamr_iwdg_reload_for(100u, 8u, 0u, &reload) == OAMR_STATUS_INVALID);
    CHECK(oamr_iwdg_reload_for(100u, 8u, LSI_NOM, NULL) == OAMR_STATUS_INVALID);
    /* Too short for one count: 0.1 ms at /32 is 0.1 count, which rounds to 0. */
    CHECK(oamr_iwdg_reload_for(1u, 256u, LSI_NOM, &reload) == OAMR_STATUS_INVALID);
    CHECK(reload == 7777u);
}

static void test_timeout_across_the_lsi_range(void)
{
    /* Run: /8, reload 399. Shortest at the fastest LSI, longest at the slowest. */
    CHECK(oamr_iwdg_timeout_us(8u, 399u, LSI_NOM) == 100000u);
    CHECK(oamr_iwdg_timeout_us(8u, 399u, LSI_MAX) == 95238u);
    CHECK(oamr_iwdg_timeout_us(8u, 399u, LSI_MIN) == 108843u);
    /* Boot: /8, reload 1999. */
    CHECK(oamr_iwdg_timeout_us(8u, 1999u, LSI_NOM) == 500000u);
    CHECK(oamr_iwdg_timeout_us(8u, 1999u, LSI_MAX) == 476190u);
    CHECK(oamr_iwdg_timeout_us(8u, 1999u, LSI_MIN) == 544217u);
    /* The reset value of the registers (/4, reload 4095) at the fastest LSI. */
    CHECK(oamr_iwdg_timeout_us(4u, 4095u, LSI_MAX) == 487619u);
    CHECK(oamr_iwdg_timeout_us(4u, 4096u, LSI_MAX) == 0u);
    CHECK(oamr_iwdg_timeout_us(3u, 10u, LSI_MAX) == 0u);
    CHECK(oamr_iwdg_timeout_us(8u, 10u, 0u) == 0u);
}

int main(void)
{
    RUN(test_pr_codes);
    RUN(test_pick_div_by_reach);
    RUN(test_reload_for_run_and_boot_timeouts);
    RUN(test_reload_for_rejects_bad_input_and_leaves_output);
    RUN(test_timeout_across_the_lsi_range);
    return TEST_END();
}
