/* SPDX-License-Identifier: MIT */
/* The settings of Config/oamr_lift_config.h: the defaults, which are the decisions of Evans (15 and 17 Dec) and the contract's numbers. */
#include "test_harness.h"

#include "oamr_lift_config.h"

static void test_the_frame_decision_of_15_dec(void)
{
    CHECK(OAMR_LIFT_NODE_ID == 0x10u);
    CHECK(OAMR_LIFT_BASE_NODE_ID == 0x01u);
    CHECK(OAMR_LIFT_PERMIT_COB_ID == 0x410u); /* RPDO3 of node 0x10 */
    CHECK(OAMR_LIFT_PERMIT_PERIOD_MS == 50u);
    CHECK(OAMR_LIFT_PERMIT_STALE_MS == 200u);
}

static void test_the_contract_and_e01_numbers(void)
{
    CHECK(OAMR_LIFT_HB_CONSUMER_TIMEOUT_MS == 300u); /* D15 */
    CHECK(OAMR_LIFT_TPDO1_GAP_LIMIT == 3u);          /* D15 */
    CHECK(OAMR_LIFT_TPDO1_RESYNC_FRAMES == 3u);      /* D15 */
    CHECK(OAMR_LIFT_STOP_HOLD_MS == 500u);           /* E-01 rev 5 */
    CHECK(OAMR_LIFT_STOP_WHEEL_MRPM == 1000u);       /* E-01 rev 5: 1 rpm */
}

static void test_the_default_profile_is_neither_bench_nor_deploy(void)
{
    /* The host build defines neither; the release presets define the deploy profile, the Bench-NoArms preset the bench profile. */
    CHECK(!OAMR_BENCH_NO_ARMS_ON);
    CHECK(!OAMR_DEPLOY_PROFILE_ON);
}

static void test_the_timeouts_are_separate_settings(void)
{
    /* Nothing derives one from another: each has its own macro and its own build variable. */
    CHECK(OAMR_LIFT_PERMIT_PERIOD_MS != OAMR_LIFT_HB_PRODUCER_MS);
    CHECK(OAMR_LIFT_PERMIT_STALE_MS != OAMR_LIFT_HB_CONSUMER_TIMEOUT_MS);
}

int main(void)
{
    RUN(test_the_frame_decision_of_15_dec);
    RUN(test_the_contract_and_e01_numbers);
    RUN(test_the_default_profile_is_neither_bench_nor_deploy);
    RUN(test_the_timeouts_are_separate_settings);
    return TEST_END();
}
