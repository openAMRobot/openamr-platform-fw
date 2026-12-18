/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "bms_test_frames.h"
#include "oamr/bms_daly.h"

#include <stddef.h>

static oamr_bms_daly_t make(void)
{
    oamr_bms_daly_t bms;
    oamr_bms_daly_config_t c = bms_test_config();

    CHECK(oamr_bms_daly_init(&bms, &c, 1000u) == OAMR_STATUS_OK);
    return bms;
}

static void test_identifiers_and_the_query(void)
{
    oamr_can_frame_t q;
    unsigned i;

    CHECK(OAMR_BMS_DALY_QUERY_ID == UINT32_C(0x0400FF80));
    CHECK(oamr_bms_daly_reply_id(0x02u, 1u) == UINT32_C(0x04028001));
    CHECK(oamr_bms_daly_reply_id(0x0Eu, 1u) == UINT32_C(0x040E8001));
    CHECK(oamr_bms_daly_reply_id(0x00u, 0x7Fu) == UINT32_C(0x0400807F));
    oamr_bms_daly_query_frame(&q);
    CHECK(q.id == UINT32_C(0x0400FF80));
    CHECK(q.id_type == OAMR_CAN_ID_EXTENDED);
    CHECK(q.dlc == 8u);
    for (i = 0u; i < 8u; ++i) {
        CHECK(q.data[i] == 0u);
    }
    CHECK(oamr_can_frame_is_valid(&q));
    oamr_bms_daly_query_frame(NULL);
}

static void test_init_validation(void)
{
    oamr_bms_daly_t bms;
    oamr_bms_daly_config_t c = bms_test_config();

    CHECK(oamr_bms_daly_init(NULL, &c, 0u) == OAMR_STATUS_INVALID);
    CHECK(oamr_bms_daly_init(&bms, NULL, 0u) == OAMR_STATUS_INVALID);
    c.board = 0u;
    CHECK(oamr_bms_daly_init(&bms, &c, 0u) == OAMR_STATUS_INVALID);
    c.board = 0x80u;
    CHECK(oamr_bms_daly_init(&bms, &c, 0u) == OAMR_STATUS_INVALID);
    c.board = 0xFFu;
    CHECK(oamr_bms_daly_init(&bms, &c, 0u) == OAMR_STATUS_INVALID);
    c = bms_test_config();
    c.poll_period_us = 0u;
    CHECK(oamr_bms_daly_init(&bms, &c, 0u) == OAMR_STATUS_INVALID);
    c = bms_test_config();
    c.stale_periods = 0u;
    CHECK(oamr_bms_daly_init(&bms, &c, 0u) == OAMR_STATUS_INVALID);
    c.stale_periods = 101u;
    CHECK(oamr_bms_daly_init(&bms, &c, 0u) == OAMR_STATUS_INVALID);
    c = bms_test_config();
    c.board = 0x7Fu;
    CHECK(oamr_bms_daly_init(&bms, &c, 0u) == OAMR_STATUS_OK);
}

static void test_total0_pack_voltage_current_soc_life(void)
{
    oamr_bms_daly_t bms = make();
    /* 25.6 V, -15.0 A (raw 29850 = 0x749A), 87.5 % (0x036B), Life 7 */
    const uint8_t b[8] = {0x01, 0x00, 0x74, 0x9A, 0x03, 0x6B, 0x07, 0x00};
    oamr_can_frame_t f = bms_test_frame(0x02u, 1u, b, 8u);
    uint32_t mv = 0u;

    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_ACCEPTED);
    CHECK(bms.total0.valid);
    CHECK(bms.total0.pack_dv == 256u);
    CHECK(bms.total0.current_da == -150);
    CHECK(bms.total0.soc_dpct == 875u);
    CHECK(bms.total0.life == 7u);
    CHECK(bms.total0.rx_us == 2000u);
    CHECK(oamr_bms_daly_pack_mv(&bms, 2000u, &mv));
    CHECK(mv == 25600u);
    /* +12.3 A is raw 30123 = 0x75AB; exactly 30000 is 0 A */
    {
        const uint8_t c[8] = {0x01, 0x00, 0x75, 0xAB, 0x03, 0x6B, 0x08, 0x00};
        const uint8_t z[8] = {0x01, 0x00, 0x75, 0x30, 0x03, 0x6B, 0x09, 0x00};

        f = bms_test_frame(0x02u, 1u, c, 8u);
        CHECK(oamr_bms_daly_on_frame(&bms, &f, 3000u) == OAMR_BMS_FRAME_ACCEPTED);
        CHECK(bms.total0.current_da == 123);
        f = bms_test_frame(0x02u, 1u, z, 8u);
        CHECK(oamr_bms_daly_on_frame(&bms, &f, 4000u) == OAMR_BMS_FRAME_ACCEPTED);
        CHECK(bms.total0.current_da == 0);
    }
    /* seven data bytes are enough (Life is Data6) */
    f = bms_test_frame(0x02u, 1u, b, 7u);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 5000u) == OAMR_BMS_FRAME_ACCEPTED);
    CHECK(bms.stats.per_id[2] == 4u);
}

static void test_total0_extremes_of_the_encoding(void)
{
    oamr_bms_daly_t bms = make();
    /* raw current 0 is -3000.0 A, 0xFFFF is +3553.5 A, SOC 100.0 % is the largest */
    const uint8_t lo[8] = {0x00, 0x00, 0x00, 0x00, 0x03, 0xE8, 0x00, 0x00};
    const uint8_t hi[8] = {0x01, 0x90, 0xFF, 0xFF, 0x00, 0x00, 0x01, 0x00};
    oamr_can_frame_t f = bms_test_frame(0x02u, 1u, lo, 8u);

    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_ACCEPTED);
    CHECK(bms.total0.current_da == -30000);
    CHECK(bms.total0.soc_dpct == 1000u);
    f = bms_test_frame(0x02u, 1u, hi, 8u);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 3000u) == OAMR_BMS_FRAME_ACCEPTED);
    CHECK(bms.total0.current_da == 35535);
    CHECK(bms.total0.pack_dv == 400u); /* the ceiling itself is allowed */
}

static void test_cell_voltage_statistics(void)
{
    oamr_bms_daly_t bms = make();
    /* max 3321 mV (0x0CF9) cell 3, min 3275 mV (0x0CCB) cell 5, diff 46 mV */
    const uint8_t b[8] = {0x0C, 0xF9, 0x03, 0x0C, 0xCB, 0x05, 0x00, 0x2E};
    oamr_can_frame_t f = bms_test_frame(0x04u, 1u, b, 8u);

    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_ACCEPTED);
    CHECK(bms.cell_stats.valid);
    CHECK(bms.cell_stats.max_mv == 3321u && bms.cell_stats.max_cell == 3u);
    CHECK(bms.cell_stats.min_mv == 3275u && bms.cell_stats.min_cell == 5u);
    CHECK(bms.cell_stats.diff_mv == 46u);
}

static void test_temperature_statistics_with_the_offset(void)
{
    oamr_bms_daly_t bms = make();
    /* max raw 71 = 31 C sensor 2, min raw 64 = 24 C sensor 6, diff 7 C; five data bytes are the whole frame */
    const uint8_t b[5] = {0x47, 0x02, 0x40, 0x06, 0x07};
    oamr_can_frame_t f = bms_test_frame(0x05u, 1u, b, 5u);

    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_ACCEPTED);
    CHECK(bms.temperature_stats.max_c == 31 && bms.temperature_stats.max_sensor == 2u);
    CHECK(bms.temperature_stats.min_c == 24 && bms.temperature_stats.min_sensor == 6u);
    CHECK(bms.temperature_stats.diff_c == 7u);
    /* below zero: raw 30 is -10 C, raw 0 is -40 C */
    {
        const uint8_t cold[5] = {0x1E, 0x01, 0x00, 0x02, 0x1E};

        f = bms_test_frame(0x05u, 1u, cold, 5u);
        CHECK(oamr_bms_daly_on_frame(&bms, &f, 3000u) == OAMR_BMS_FRAME_ACCEPTED);
        CHECK(bms.temperature_stats.max_c == -10 && bms.temperature_stats.min_c == -40);
    }
}

static void test_mos_states_are_raw_bytes(void)
{
    oamr_bms_daly_t bms = make();
    const uint8_t b[5] = {0x01, 0x01, 0x00, 0x02, 0x7F};
    oamr_can_frame_t f = bms_test_frame(0x06u, 1u, b, 5u);

    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_ACCEPTED);
    CHECK(bms.mos.valid);
    CHECK(bms.mos.charge_mos == 1u && bms.mos.discharge_mos == 1u && bms.mos.precharge_mos == 0u);
    CHECK(bms.mos.heater_mos == 2u && bms.mos.fan_mos == 0x7Fu); /* the sheet gives no coding: nothing is rejected */
}

static void test_status1_and_status2(void)
{
    oamr_bms_daly_t bms = make();
    /* discharging (2), no charger, load connected, DO1 and DO3, power key and DI1 */
    const uint8_t s1[5] = {0x02, 0x00, 0x01, 0x05, 0x09};
    /* 8 cells, 3 NTC, 50000 mAh (0xC350), 123 cycles (0x7B) */
    const uint8_t s2[8] = {0x08, 0x03, 0x00, 0x00, 0xC3, 0x50, 0x00, 0x7B};
    oamr_can_frame_t f = bms_test_frame(0x07u, 1u, s1, 5u);

    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_ACCEPTED);
    CHECK(bms.status1.battery_state == 2u && bms.status1.charger_detected == 0u && bms.status1.load_detected == 1u);
    CHECK(bms.status1.do_state == 0x05u && bms.status1.di_state == 0x09u);
    f = bms_test_frame(0x08u, 1u, s2, 8u);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_ACCEPTED);
    CHECK(bms.status2.cell_count == 8u && bms.status2.ntc_count == 3u);
    CHECK(bms.status2.remaining_mah == 50000u && bms.status2.cycles == 123u);
}

static void test_both_fault_frames_are_decoded(void)
{
    oamr_bms_daly_t bms = make();
    const uint8_t hw[8] = {0x10, 0x20, 0x04, 0x08, 0x00, 0x40, 0x00, 0x03};
    /* data ID 0x0E page 1: Data1 = charger connected (bit 6), cell under-voltage level 5 (bits 5:3), cell over-voltage level 3
     * (bits 2:0); Data5 = total under-voltage level 4 (bits 5:3). Page 2: Data1 = thermal runaway level 2 (bits 5:3). */
    const uint8_t p1[8] = {0x01, 0x6B, 0x11, 0x00, 0x00, 0x20, 0x00, 0x00};
    const uint8_t p2[8] = {0x02, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80};
    oamr_can_frame_t f = bms_test_frame(0x09u, 1u, hw, 8u);

    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_ACCEPTED);
    CHECK(bms.faults_hw.valid);
    CHECK(memcmp(bms.faults_hw.flags, hw, 8u) == 0);
    f = bms_test_frame(0x0Eu, 1u, p1, 8u);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2100u) == OAMR_BMS_FRAME_ACCEPTED);
    f = bms_test_frame(0x0Eu, 1u, p2, 8u);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2200u) == OAMR_BMS_FRAME_ACCEPTED);
    CHECK(bms.faults_paged.pages_seen == 0x03u);
    CHECK(oamr_bms_daly_alarm_level(bms.faults_paged.bytes[0][0], 0u) == 3u);
    CHECK(oamr_bms_daly_alarm_level(bms.faults_paged.bytes[0][0], 3u) == 5u);
    CHECK((bms.faults_paged.bytes[0][0] & 0x40u) != 0u);
    CHECK(oamr_bms_daly_alarm_level(bms.faults_paged.bytes[0][4], 3u) == 4u);
    CHECK(oamr_bms_daly_alarm_level(bms.faults_paged.bytes[1][0], 3u) == 2u);
    CHECK(bms.faults_paged.bytes[1][6] == 0x80u);
    CHECK(bms.faults_paged.rx_us[0] == 2100u && bms.faults_paged.rx_us[1] == 2200u);
    CHECK(bms.stats.per_id[0x09] == 1u && bms.stats.per_id[0x0E] == 2u);
}

static void test_multi_frame_cell_voltages_and_temperatures(void)
{
    oamr_bms_daly_t bms = make();
    const uint8_t v1[7] = {0x01, 0x0C, 0xF9, 0x0C, 0xE4, 0x0C, 0xD0};
    const uint8_t v2[7] = {0x02, 0x0C, 0xCB, 0x0C, 0xDA, 0x0C, 0xE9};
    const uint8_t v3[7] = {0x03, 0x0C, 0xF0, 0x0C, 0xE0, 0x00, 0x00};
    /* raw 71..65 are 31..25 C; frame 2 starts at sensor 8 (the sheet's label for its second byte skips "Temper9") */
    const uint8_t t1[8] = {0x01, 0x47, 0x46, 0x45, 0x44, 0x43, 0x42, 0x41};
    const uint8_t t2[8] = {0x02, 0x40, 0x3F, 0x3E, 0x3D, 0x3C, 0x3B, 0x3A};
    oamr_can_frame_t f = bms_test_frame(0x00u, 1u, v1, 7u);

    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_ACCEPTED);
    f = bms_test_frame(0x00u, 1u, v2, 7u);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2001u) == OAMR_BMS_FRAME_ACCEPTED);
    f = bms_test_frame(0x00u, 1u, v3, 7u);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2002u) == OAMR_BMS_FRAME_ACCEPTED);
    CHECK(bms.cell_mv[0] == 3321u && bms.cell_mv[1] == 3300u && bms.cell_mv[2] == 3280u);
    CHECK(bms.cell_mv[3] == 3275u && bms.cell_mv[4] == 3290u && bms.cell_mv[5] == 3305u);
    CHECK(bms.cell_mv[6] == 3312u && bms.cell_mv[7] == 3296u && bms.cell_mv[8] == 0u);
    CHECK(bms.cell_frames == 0x0007u);
    f = bms_test_frame(0x01u, 1u, t1, 8u);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2003u) == OAMR_BMS_FRAME_ACCEPTED);
    f = bms_test_frame(0x01u, 1u, t2, 8u);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2004u) == OAMR_BMS_FRAME_ACCEPTED);
    CHECK(bms.temperature_c[0] == 31 && bms.temperature_c[6] == 25);
    CHECK(bms.temperature_c[7] == 24 && bms.temperature_c[13] == 18);
    CHECK(bms.temperature_frames == 0x03u);
    /* frame numbers out of range are refused */
    {
        const uint8_t bad_v0[7] = {0x00, 0x0C, 0xF9, 0x0C, 0xE4, 0x0C, 0xD0};
        const uint8_t bad_v12[7] = {0x0C, 0x0C, 0xF9, 0x0C, 0xE4, 0x0C, 0xD0};
        const uint8_t bad_t5[8] = {0x05, 0x47, 0x46, 0x45, 0x44, 0x43, 0x42, 0x41};

        f = bms_test_frame(0x00u, 1u, bad_v0, 7u);
        CHECK(oamr_bms_daly_on_frame(&bms, &f, 2100u) == OAMR_BMS_FRAME_MALFORMED_RANGE);
        f = bms_test_frame(0x00u, 1u, bad_v12, 7u);
        CHECK(oamr_bms_daly_on_frame(&bms, &f, 2100u) == OAMR_BMS_FRAME_MALFORMED_RANGE);
        f = bms_test_frame(0x01u, 1u, bad_t5, 8u);
        CHECK(oamr_bms_daly_on_frame(&bms, &f, 2100u) == OAMR_BMS_FRAME_MALFORMED_RANGE);
        CHECK(bms.stats.malformed_range == 3u);
    }
}

static void test_foreign_and_unknown_frames_are_counted_and_not_stored(void)
{
    oamr_bms_daly_t bms = make();
    const uint8_t b[8] = {0x01, 0x00, 0x74, 0x9A, 0x03, 0x6B, 0x07, 0x00};
    oamr_can_frame_t f = bms_test_frame(0x02u, 1u, b, 8u);
    unsigned id;

    /* the older Daly V1.0 layout (0x18 | 0x90 | dest | src) is not this protocol */
    f.id = UINT32_C(0x18900140);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_NOT_BMS);
    /* the query itself and a frame to another destination */
    f.id = OAMR_BMS_DALY_QUERY_ID;
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_NOT_BMS);
    f.id = UINT32_C(0x04027F01);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_NOT_BMS);
    /* a standard frame with the same low bits */
    f.id = UINT32_C(0x281);
    f.id_type = OAMR_CAN_ID_STANDARD;
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_NOT_BMS);
    /* a length above 8 and a NULL frame */
    f = bms_test_frame(0x02u, 1u, b, 8u);
    f.dlc = 9u;
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_NOT_BMS);
    CHECK(oamr_bms_daly_on_frame(&bms, NULL, 2000u) == OAMR_BMS_FRAME_NOT_BMS);
    CHECK(bms.stats.not_bms == 6u);
    /* another board */
    f = bms_test_frame(0x02u, 2u, b, 8u);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_OTHER_BOARD);
    CHECK(bms.stats.other_board == 1u);
    /* data IDs that the sheet does not define: 0x0A, 0x0C and everything from 0x0F */
    CHECK(OAMR_BMS_DALY_ID_COUNT == 15u);
    for (id = 0x0Au; id <= 0x0Cu; id += 2u) {
        f = bms_test_frame((uint8_t)id, 1u, b, 8u);
        CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_UNKNOWN_ID);
    }
    for (id = 0x0Fu; id <= 0xFFu; id += 0x10u) {
        f = bms_test_frame((uint8_t)id, 1u, b, 8u);
        CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_UNKNOWN_ID);
    }
    CHECK(bms.stats.unknown_id == 2u + 16u);
    /* data IDs of the sheet that the decoder does not use */
    f = bms_test_frame(0x03u, 1u, b, 8u);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_NOT_DECODED);
    f = bms_test_frame(0x0Bu, 1u, b, 8u);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_NOT_DECODED);
    f = bms_test_frame(0x0Du, 1u, b, 8u);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_NOT_DECODED);
    CHECK(bms.stats.known_not_decoded == 3u);
    /* error flags */
    f = bms_test_frame(0x02u, 1u, b, 8u);
    f.error_flags = OAMR_CAN_ERROR_CRC;
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_ERROR_FLAGGED);
    CHECK(bms.stats.error_flagged == 1u);
    /* nothing was stored and nothing counted as accepted */
    CHECK(!bms.total0.valid);
    CHECK(bms.stats.accepted == 0u);
    CHECK(!bms.have_progress);
    CHECK(bms.stats.frames == 6u + 1u + 18u + 3u + 1u);
}

static void test_short_frames_are_refused_and_change_nothing(void)
{
    oamr_bms_daly_t bms = make();
    const uint8_t b[8] = {0x01, 0x00, 0x74, 0x9A, 0x03, 0x6B, 0x07, 0x00};
    const uint8_t length[10] = {7u, 8u, 5u, 5u, 5u, 8u, 8u, 8u, 7u, 8u};
    unsigned i;
    oamr_can_frame_t f = bms_test_frame(0x02u, 1u, b, 8u);

    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_ACCEPTED);
    {
        const uint8_t ids[10] = {0x02, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0E, 0x00, 0x01};

        for (i = 0u; i < 10u; ++i) {
            uint32_t before = bms.stats.malformed_length;

            f = bms_test_frame(ids[i], 1u, b, (uint8_t)(length[i] - 1u));
            CHECK(oamr_bms_daly_on_frame(&bms, &f, 3000u) == OAMR_BMS_FRAME_MALFORMED_LENGTH);
            CHECK(bms.stats.malformed_length == before + 1u);
            f = bms_test_frame(ids[i], 1u, b, 0u);
            CHECK(oamr_bms_daly_on_frame(&bms, &f, 3000u) == OAMR_BMS_FRAME_MALFORMED_LENGTH);
        }
    }
    CHECK(bms.stats.accepted == 1u);
    CHECK(bms.total0.rx_us == 2000u);
    CHECK(!bms.cell_stats.valid && !bms.temperature_stats.valid && !bms.mos.valid && !bms.status1.valid && !bms.status2.valid &&
          !bms.faults_hw.valid);
}

static void test_out_of_range_fields_are_refused(void)
{
    oamr_bms_daly_t bms;
    oamr_bms_daly_config_t c = bms_test_config();
    oamr_can_frame_t f;

    c.current_abs_max_da = 1000u;
    CHECK(oamr_bms_daly_init(&bms, &c, 1000u) == OAMR_STATUS_OK);
    /* SOC 100.1 % */
    f = bms_test_total0(256u, 30000u, 1001u, 1u);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_MALFORMED_RANGE);
    /* 40.1 V against the ceiling of 40.0 V */
    f = bms_test_total0(401u, 30000u, 500u, 1u);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_MALFORMED_RANGE);
    /* the largest raw value, a marker of "no value" in many devices, is far above the ceiling */
    f = bms_test_total0(0xFFFFu, 30000u, 500u, 1u);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_MALFORMED_RANGE);
    /* current limit: +100.1 A and -100.1 A are refused, +-100.0 A are not */
    f = bms_test_total0(256u, 31001u, 500u, 1u);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_MALFORMED_RANGE);
    f = bms_test_total0(256u, 28999u, 500u, 1u);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_MALFORMED_RANGE);
    CHECK(!bms.total0.valid && !bms.have_progress);
    f = bms_test_total0(256u, 31000u, 500u, 1u);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2000u) == OAMR_BMS_FRAME_ACCEPTED);
    f = bms_test_total0(256u, 29000u, 500u, 2u);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 2001u) == OAMR_BMS_FRAME_ACCEPTED);
    CHECK(bms.stats.malformed_range == 5u);
    {
        const uint8_t s1_bad_state[5] = {0x03, 0x00, 0x00, 0x00, 0x00};
        const uint8_t s1_bad_chg[5] = {0x00, 0x02, 0x00, 0x00, 0x00};
        const uint8_t s1_bad_load[5] = {0x00, 0x00, 0x02, 0x00, 0x00};
        const uint8_t s2_cells[8] = {34u, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        const uint8_t s2_ntc[8] = {8u, 29u, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        const uint8_t stat_order[8] = {0x0C, 0xCB, 0x03, 0x0C, 0xF9, 0x05, 0x00, 0x2E};
        const uint8_t stat_diff[8] = {0x0C, 0xF9, 0x03, 0x0C, 0xCB, 0x05, 0x0D, 0x00};
        const uint8_t stat_cell[8] = {0x0C, 0xF9, 34u, 0x0C, 0xCB, 0x05, 0x00, 0x2E};
        const uint8_t t_order[5] = {0x40, 0x02, 0x47, 0x06, 0x07};
        const uint8_t t_sensor[5] = {0x47, 29u, 0x40, 0x06, 0x07};
        const uint8_t page0[8] = {0x00, 1, 2, 3, 4, 5, 6, 7};
        const uint8_t page5[8] = {0x05, 1, 2, 3, 4, 5, 6, 7};

        f = bms_test_frame(0x07u, 1u, s1_bad_state, 5u);
        CHECK(oamr_bms_daly_on_frame(&bms, &f, 3000u) == OAMR_BMS_FRAME_MALFORMED_RANGE);
        f = bms_test_frame(0x07u, 1u, s1_bad_chg, 5u);
        CHECK(oamr_bms_daly_on_frame(&bms, &f, 3000u) == OAMR_BMS_FRAME_MALFORMED_RANGE);
        f = bms_test_frame(0x07u, 1u, s1_bad_load, 5u);
        CHECK(oamr_bms_daly_on_frame(&bms, &f, 3000u) == OAMR_BMS_FRAME_MALFORMED_RANGE);
        f = bms_test_frame(0x08u, 1u, s2_cells, 8u);
        CHECK(oamr_bms_daly_on_frame(&bms, &f, 3000u) == OAMR_BMS_FRAME_MALFORMED_RANGE);
        f = bms_test_frame(0x08u, 1u, s2_ntc, 8u);
        CHECK(oamr_bms_daly_on_frame(&bms, &f, 3000u) == OAMR_BMS_FRAME_MALFORMED_RANGE);
        f = bms_test_frame(0x04u, 1u, stat_order, 8u);
        CHECK(oamr_bms_daly_on_frame(&bms, &f, 3000u) == OAMR_BMS_FRAME_MALFORMED_RANGE);
        f = bms_test_frame(0x04u, 1u, stat_diff, 8u);
        CHECK(oamr_bms_daly_on_frame(&bms, &f, 3000u) == OAMR_BMS_FRAME_MALFORMED_RANGE);
        f = bms_test_frame(0x04u, 1u, stat_cell, 8u);
        CHECK(oamr_bms_daly_on_frame(&bms, &f, 3000u) == OAMR_BMS_FRAME_MALFORMED_RANGE);
        f = bms_test_frame(0x05u, 1u, t_order, 5u);
        CHECK(oamr_bms_daly_on_frame(&bms, &f, 3000u) == OAMR_BMS_FRAME_MALFORMED_RANGE);
        f = bms_test_frame(0x05u, 1u, t_sensor, 5u);
        CHECK(oamr_bms_daly_on_frame(&bms, &f, 3000u) == OAMR_BMS_FRAME_MALFORMED_RANGE);
        f = bms_test_frame(0x0Eu, 1u, page0, 8u);
        CHECK(oamr_bms_daly_on_frame(&bms, &f, 3000u) == OAMR_BMS_FRAME_MALFORMED_RANGE);
        f = bms_test_frame(0x0Eu, 1u, page5, 8u);
        CHECK(oamr_bms_daly_on_frame(&bms, &f, 3000u) == OAMR_BMS_FRAME_MALFORMED_RANGE);
        CHECK(bms.stats.malformed_range == 5u + 12u);
        CHECK(!bms.status1.valid && !bms.status2.valid && !bms.cell_stats.valid && !bms.temperature_stats.valid);
        CHECK(bms.faults_paged.pages_seen == 0u);
    }
}

static void test_time_going_back_is_refused(void)
{
    oamr_bms_daly_t bms = make();
    const uint8_t b[5] = {0x47, 0x02, 0x40, 0x06, 0x07};
    oamr_can_frame_t f = bms_test_frame(0x05u, 1u, b, 5u);

    CHECK(oamr_bms_daly_on_frame(&bms, &f, 5000u) == OAMR_BMS_FRAME_ACCEPTED);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 4999u) == OAMR_BMS_FRAME_TIME_REGRESSED);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 5000u) == OAMR_BMS_FRAME_ACCEPTED);
    CHECK(bms.stats.time_regressed == 1u);
    f = bms_test_total0(256u, 30000u, 500u, 1u);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 6000u) == OAMR_BMS_FRAME_ACCEPTED);
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 5900u) == OAMR_BMS_FRAME_TIME_REGRESSED);
    CHECK(bms.total0.rx_us == 6000u);
}

static void test_id_fresh_per_data_id(void)
{
    oamr_bms_daly_t bms = make();
    const uint8_t b[5] = {0x47, 0x02, 0x40, 0x06, 0x07};
    oamr_can_frame_t f = bms_test_frame(0x05u, 1u, b, 5u);

    CHECK(!oamr_bms_daly_id_fresh(&bms, 0x05u, 5000u, 1000000u));
    CHECK(oamr_bms_daly_on_frame(&bms, &f, 5000u) == OAMR_BMS_FRAME_ACCEPTED);
    CHECK(oamr_bms_daly_id_fresh(&bms, 0x05u, 5000u, 0u));
    CHECK(oamr_bms_daly_id_fresh(&bms, 0x05u, 105000u, 100000u));
    CHECK(!oamr_bms_daly_id_fresh(&bms, 0x05u, 105001u, 100000u));
    CHECK(!oamr_bms_daly_id_fresh(&bms, 0x05u, 4999u, 100000u)); /* a clock that went back */
    CHECK(!oamr_bms_daly_id_fresh(&bms, 0x04u, 5000u, 100000u)); /* another ID has no frame */
    CHECK(!oamr_bms_daly_id_fresh(&bms, 0x0Fu, 5000u, 100000u)); /* an ID outside the table */
    CHECK(!oamr_bms_daly_id_fresh(NULL, 0x05u, 5000u, 100000u));
}

int main(void)
{
    RUN(test_identifiers_and_the_query);
    RUN(test_init_validation);
    RUN(test_total0_pack_voltage_current_soc_life);
    RUN(test_total0_extremes_of_the_encoding);
    RUN(test_cell_voltage_statistics);
    RUN(test_temperature_statistics_with_the_offset);
    RUN(test_mos_states_are_raw_bytes);
    RUN(test_status1_and_status2);
    RUN(test_both_fault_frames_are_decoded);
    RUN(test_multi_frame_cell_voltages_and_temperatures);
    RUN(test_foreign_and_unknown_frames_are_counted_and_not_stored);
    RUN(test_short_frames_are_refused_and_change_nothing);
    RUN(test_out_of_range_fields_are_refused);
    RUN(test_time_going_back_is_refused);
    RUN(test_id_fresh_per_data_id);
    return TEST_END();
}
