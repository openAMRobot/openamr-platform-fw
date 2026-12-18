/* SPDX-License-Identifier: MIT */
#ifndef OAMR_BMS_TEST_FRAMES_H
#define OAMR_BMS_TEST_FRAMES_H

#include "oamr/bms_daly.h"

#include <string.h>

/*
 * Frames built by hand from the layouts of the Daly sheet "KVMS internal network CAN protocol, customer version 2026"
 * (real-time information): the identifier is 0x04 | data ID | 0x80 | board, the bytes are the sheet's Data0 to Data7 in order,
 * multi-byte fields big-endian. The test does not use the decoder to build them.
 */

static inline oamr_can_frame_t bms_test_frame(uint8_t data_id, uint8_t board, const uint8_t *bytes, uint8_t dlc)
{
    oamr_can_frame_t f;

    (void)memset(&f, 0, sizeof(f));
    f.id = ((uint32_t)0x04u << 24) | ((uint32_t)data_id << 16) | ((uint32_t)0x80u << 8) | (uint32_t)board;
    f.id_type = OAMR_CAN_ID_EXTENDED;
    f.dlc = dlc;
    (void)memcpy(f.data, bytes, dlc > 8u ? 8u : dlc);
    return f;
}

/* Data ID 0x02: SumV 0.1 V, Curr (raw = 30000 + 0.1 A), SOC 0.1 %, Life. */
static inline oamr_can_frame_t bms_test_total0(uint16_t pack_dv, uint16_t current_raw, uint16_t soc_dpct, uint8_t life)
{
    uint8_t b[8] = {(uint8_t)(pack_dv >> 8), (uint8_t)pack_dv, (uint8_t)(current_raw >> 8), (uint8_t)current_raw,
                    (uint8_t)(soc_dpct >> 8), (uint8_t)soc_dpct, life, 0u};

    return bms_test_frame(OAMR_BMS_DALY_ID_TOTAL0, 1u, b, 8u);
}

static inline oamr_bms_daly_config_t bms_test_config(void)
{
    oamr_bms_daly_config_t c;

    (void)memset(&c, 0, sizeof(c));
    c.board = 1u;
    c.poll_period_us = 1000000u;
    c.stale_periods = 3u;
    c.require_life_progress = true;
    c.pack_max_dv = 400u;
    c.current_abs_max_da = 0u;
    return c;
}

#endif /* OAMR_BMS_TEST_FRAMES_H */
