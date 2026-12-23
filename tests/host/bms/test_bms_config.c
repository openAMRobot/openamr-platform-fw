/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "oamr_bms_config.h"

#include "oamr/bms_daly.h"
#include "oamr/can_frame.h"

#include <stddef.h>

/* The acceptance filter of FDCAN2 as the hardware applies it: a classic mask filter, (id & mask) == (filter id & mask). */
static int filter_accepts(uint32_t id)
{
    return (id & OAMR_CAN2_FILTER_MASK) == (OAMR_CAN2_FILTER_ID & OAMR_CAN2_FILTER_MASK);
}

static void test_defaults_are_the_documented_ones(void)
{
    CHECK(OAMR_BMS_BOARD_NUMBER == 1u);
    CHECK(OAMR_BMS_POLL_PERIOD_MS == 1000u);
    CHECK(OAMR_BMS_STALE_PERIODS == 3u);
    CHECK(OAMR_BMS_REQUIRE_LIFE_PROGRESS == 0); /* off until checked on the real Daly (owner, 18 Dec) */
    CHECK(OAMR_FW6_LOW_BATTERY_MV == 22400u);
    CHECK(OAMR_FW6_HYSTERESIS_MV == 500u);
    CHECK(OAMR_FW6_DISAGREE_MV == 1000u);
    CHECK(OAMR_FW6_DISAGREE_HYSTERESIS_MV == 200u);
    CHECK(OAMR_BMS_PACK_MAX_DV == 400u);
    CHECK(OAMR_BMS_CURRENT_ABS_MAX_DA == 0u);
    CHECK(OAMR_FW6_THRESHOLD_FLOOR_MV == 22400u);
    CHECK(OAMR_FW6_LOW_BATTERY_MV >= OAMR_FW6_THRESHOLD_FLOOR_MV);
}

static void test_the_bus_is_250_kbit_per_second(void)
{
    CHECK(OAMR_FDCAN2_BITRATE_BPS == 250000u);
    CHECK(OAMR_FDCAN_BITRATE(OAMR_FDCAN2_PRESCALER, OAMR_FDCAN2_SEG1, OAMR_FDCAN2_SEG2) == 250000u);
    CHECK(OAMR_FDCAN_KERNEL_HZ == 48000000u);
    CHECK(OAMR_FDCAN2_PRESCALER == 12u);
}

static void test_the_filter_passes_every_reply_of_the_board_and_nothing_else(void)
{
    unsigned data_id;
    unsigned other;

    CHECK(OAMR_CAN2_FILTER_ID == UINT32_C(0x04008001));
    CHECK(OAMR_CAN2_FILTER_MASK == UINT32_C(0x1F00FFFF));
    for (data_id = 0u; data_id <= 0xFFu; ++data_id) {
        CHECK(filter_accepts(oamr_bms_daly_reply_id((uint8_t)data_id, OAMR_BMS_BOARD_NUMBER)));
    }
    /* the query goes the other way and is not received (it would not be: a node does not receive its own frames) */
    CHECK(!filter_accepts(OAMR_BMS_DALY_QUERY_ID));
    /* another board, every other source address */
    for (other = 0u; other <= 0xFFu; ++other) {
        if (other != OAMR_BMS_BOARD_NUMBER) {
            CHECK(!filter_accepts(oamr_bms_daly_reply_id(0x02u, (uint8_t)other)));
        }
    }
    /* another destination, another priority, the older Daly V1.0 layout (0x18 | 0x90 | dest | src, host 0x40) */
    CHECK(!filter_accepts(UINT32_C(0x04027F01)));
    CHECK(!filter_accepts(UINT32_C(0x08028001)));
    CHECK(!filter_accepts(UINT32_C(0x18900140)));
    CHECK(!filter_accepts(UINT32_C(0x18904001)));
    CHECK((OAMR_CAN2_FILTER_ID & ~UINT32_C(0x1FFFFFFF)) == 0u);
}

int main(void)
{
    RUN(test_defaults_are_the_documented_ones);
    RUN(test_the_bus_is_250_kbit_per_second);
    RUN(test_the_filter_passes_every_reply_of_the_board_and_nothing_else);
    return TEST_END();
}
