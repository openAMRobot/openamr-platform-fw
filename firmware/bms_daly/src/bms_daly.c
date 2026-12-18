/* SPDX-License-Identifier: MIT */
#include "oamr/bms_daly.h"

#include <string.h>

#define PLAUSIBLE_SOC_MAX_DPCT 1000u /* 100.0 % in 0.1 % */
#define STALE_PERIODS_MAX 100u

static uint16_t be16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

static uint32_t be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static int16_t temperature_from_raw(uint8_t raw)
{
    return (int16_t)((int16_t)raw - (int16_t)OAMR_BMS_DALY_TEMPERATURE_OFFSET_C);
}

static void clear_baselines(oamr_bms_daly_t *bms, uint64_t now_us)
{
    bms->start_us = now_us;
    bms->last_progress_us = 0u;
    bms->have_progress = false;
    bms->have_life = false;
    bms->last_life = 0u;
}

oamr_status_t oamr_bms_daly_init(oamr_bms_daly_t *bms, const oamr_bms_daly_config_t *config, uint64_t now_us)
{
    if (bms == NULL || config == NULL) {
        return OAMR_STATUS_INVALID;
    }
    if (config->board < OAMR_BMS_DALY_BOARD_MIN || config->board > OAMR_BMS_DALY_BOARD_MAX || config->poll_period_us == 0u ||
        config->stale_periods == 0u || config->stale_periods > STALE_PERIODS_MAX) {
        return OAMR_STATUS_INVALID;
    }
    (void)memset(bms, 0, sizeof(*bms));
    bms->config = *config;
    clear_baselines(bms, now_us);
    return OAMR_STATUS_OK;
}

void oamr_bms_daly_restart(oamr_bms_daly_t *bms, uint64_t now_us)
{
    if (bms == NULL) {
        return;
    }
    clear_baselines(bms, now_us);
    (void)memset(bms->last_rx_us, 0, sizeof(bms->last_rx_us));
}

void oamr_bms_daly_query_frame(oamr_can_frame_t *frame)
{
    if (frame == NULL) {
        return;
    }
    (void)memset(frame, 0, sizeof(*frame));
    frame->id = OAMR_BMS_DALY_QUERY_ID;
    frame->id_type = OAMR_CAN_ID_EXTENDED;
    frame->dlc = OAMR_CAN_MAX_DLC;
}

static oamr_bms_frame_result_t reject(oamr_bms_daly_t *bms, uint32_t *counter, oamr_bms_frame_result_t result)
{
    (*counter)++;
    (void)bms;
    return result;
}

static uint8_t abs_cell_limit(void)
{
    return (uint8_t)OAMR_BMS_DALY_MAX_CELLS;
}

/* Minimum number of data bytes of each data ID the decoder stores. */
static uint8_t min_length(uint8_t data_id)
{
    switch (data_id) {
    case OAMR_BMS_DALY_ID_CELL_VOLTAGES:
        return 7u;
    case OAMR_BMS_DALY_ID_CELL_TEMPERATURES:
        return 8u;
    case OAMR_BMS_DALY_ID_TOTAL0:
        return 7u;
    case OAMR_BMS_DALY_ID_CELL_STATS:
        return 8u;
    case OAMR_BMS_DALY_ID_TEMPERATURE_STATS:
    case OAMR_BMS_DALY_ID_MOS_STATES:
    case OAMR_BMS_DALY_ID_STATUS1:
        return 5u;
    case OAMR_BMS_DALY_ID_STATUS2:
    case OAMR_BMS_DALY_ID_FAULTS_HW:
    case OAMR_BMS_DALY_ID_FAULTS_PAGED:
        return 8u;
    default:
        return 0u;
    }
}

oamr_bms_frame_result_t oamr_bms_daly_on_frame(oamr_bms_daly_t *bms, const oamr_can_frame_t *frame, uint64_t rx_us)
{
    const uint8_t *d;
    uint32_t id;
    uint8_t data_id;
    uint8_t n;
    uint8_t k;

    if (bms == NULL) {
        return OAMR_BMS_FRAME_NOT_BMS;
    }
    bms->stats.frames++;
    if (frame == NULL || frame->dlc > OAMR_CAN_MAX_DLC || frame->id_type != OAMR_CAN_ID_EXTENDED || !oamr_can_frame_is_valid(frame)) {
        return reject(bms, &bms->stats.not_bms, OAMR_BMS_FRAME_NOT_BMS);
    }
    if (frame->error_flags != OAMR_CAN_ERROR_NONE) {
        return reject(bms, &bms->stats.error_flagged, OAMR_BMS_FRAME_ERROR_FLAGGED);
    }
    id = frame->id;
    if ((id >> 24) != (uint32_t)OAMR_BMS_DALY_PRIORITY || ((id >> 8) & 0xFFu) != (uint32_t)OAMR_BMS_DALY_HOST_ADDRESS) {
        return reject(bms, &bms->stats.not_bms, OAMR_BMS_FRAME_NOT_BMS);
    }
    if ((id & 0xFFu) != (uint32_t)bms->config.board) {
        return reject(bms, &bms->stats.other_board, OAMR_BMS_FRAME_OTHER_BOARD);
    }
    data_id = (uint8_t)((id >> 16) & 0xFFu);
    d = frame->data;

    switch (data_id) {
    case OAMR_BMS_DALY_ID_TOTAL1:
    case OAMR_BMS_DALY_ID_CHARGE_INFO:
    case OAMR_BMS_DALY_ID_CURRENT_LIMIT:
        return reject(bms, &bms->stats.known_not_decoded, OAMR_BMS_FRAME_NOT_DECODED);
    case OAMR_BMS_DALY_ID_CELL_VOLTAGES:
    case OAMR_BMS_DALY_ID_CELL_TEMPERATURES:
    case OAMR_BMS_DALY_ID_TOTAL0:
    case OAMR_BMS_DALY_ID_CELL_STATS:
    case OAMR_BMS_DALY_ID_TEMPERATURE_STATS:
    case OAMR_BMS_DALY_ID_MOS_STATES:
    case OAMR_BMS_DALY_ID_STATUS1:
    case OAMR_BMS_DALY_ID_STATUS2:
    case OAMR_BMS_DALY_ID_FAULTS_HW:
    case OAMR_BMS_DALY_ID_FAULTS_PAGED:
        break;
    default:
        return reject(bms, &bms->stats.unknown_id, OAMR_BMS_FRAME_UNKNOWN_ID);
    }
    if (frame->dlc < min_length(data_id)) {
        return reject(bms, &bms->stats.malformed_length, OAMR_BMS_FRAME_MALFORMED_LENGTH);
    }
    if (rx_us < bms->last_rx_us[data_id] || (data_id == OAMR_BMS_DALY_ID_TOTAL0 && bms->have_progress && rx_us < bms->last_progress_us)) {
        return reject(bms, &bms->stats.time_regressed, OAMR_BMS_FRAME_TIME_REGRESSED);
    }

    switch (data_id) {
    case OAMR_BMS_DALY_ID_CELL_VOLTAGES:
        n = d[0];
        if (n < 1u || n > OAMR_BMS_DALY_MAX_CELL_FRAMES) {
            return reject(bms, &bms->stats.malformed_range, OAMR_BMS_FRAME_MALFORMED_RANGE);
        }
        for (k = 0u; k < 3u; ++k) {
            bms->cell_mv[((uint32_t)(n - 1u) * 3u) + k] = be16(&d[1u + (2u * k)]);
        }
        bms->cell_frames = (uint16_t)(bms->cell_frames | (uint16_t)(1u << (n - 1u)));
        break;
    case OAMR_BMS_DALY_ID_CELL_TEMPERATURES:
        n = d[0];
        if (n < 1u || n > OAMR_BMS_DALY_MAX_TEMP_FRAMES) {
            return reject(bms, &bms->stats.malformed_range, OAMR_BMS_FRAME_MALFORMED_RANGE);
        }
        for (k = 0u; k < 7u; ++k) {
            bms->temperature_c[((uint32_t)(n - 1u) * 7u) + k] = temperature_from_raw(d[1u + k]);
        }
        bms->temperature_frames = (uint8_t)(bms->temperature_frames | (uint8_t)(1u << (n - 1u)));
        break;
    case OAMR_BMS_DALY_ID_TOTAL0: {
        uint16_t pack_dv = be16(&d[0]);
        int32_t current_da = (int32_t)be16(&d[2]) - OAMR_BMS_DALY_CURRENT_OFFSET_DA;
        uint16_t soc = be16(&d[4]);
        bool progress;

        if ((bms->config.pack_max_dv != 0u && pack_dv > bms->config.pack_max_dv) || soc > PLAUSIBLE_SOC_MAX_DPCT ||
            (bms->config.current_abs_max_da != 0u && (current_da > (int32_t)bms->config.current_abs_max_da ||
                                                      current_da < -(int32_t)bms->config.current_abs_max_da))) {
            return reject(bms, &bms->stats.malformed_range, OAMR_BMS_FRAME_MALFORMED_RANGE);
        }
        progress = !bms->config.require_life_progress || !bms->have_life || d[6] != bms->last_life;
        if (progress) {
            bms->last_progress_us = rx_us;
            bms->have_progress = true;
        } else {
            bms->stats.life_repeats++;
        }
        bms->last_life = d[6];
        bms->have_life = true;
        bms->total0.valid = true;
        bms->total0.rx_us = rx_us;
        bms->total0.pack_dv = pack_dv;
        bms->total0.current_da = current_da;
        bms->total0.soc_dpct = soc;
        bms->total0.life = d[6];
        break;
    }
    case OAMR_BMS_DALY_ID_CELL_STATS: {
        uint16_t max_mv = be16(&d[0]);
        uint16_t min_mv = be16(&d[3]);
        uint16_t diff_mv = be16(&d[6]);

        if (max_mv < min_mv || diff_mv > max_mv || d[2] > abs_cell_limit() || d[5] > abs_cell_limit()) {
            return reject(bms, &bms->stats.malformed_range, OAMR_BMS_FRAME_MALFORMED_RANGE);
        }
        bms->cell_stats.valid = true;
        bms->cell_stats.rx_us = rx_us;
        bms->cell_stats.max_mv = max_mv;
        bms->cell_stats.max_cell = d[2];
        bms->cell_stats.min_mv = min_mv;
        bms->cell_stats.min_cell = d[5];
        bms->cell_stats.diff_mv = diff_mv;
        break;
    }
    case OAMR_BMS_DALY_ID_TEMPERATURE_STATS:
        if (d[0] < d[2] || d[1] > OAMR_BMS_DALY_MAX_TEMPS || d[3] > OAMR_BMS_DALY_MAX_TEMPS) {
            return reject(bms, &bms->stats.malformed_range, OAMR_BMS_FRAME_MALFORMED_RANGE);
        }
        bms->temperature_stats.valid = true;
        bms->temperature_stats.rx_us = rx_us;
        bms->temperature_stats.max_c = temperature_from_raw(d[0]);
        bms->temperature_stats.max_sensor = d[1];
        bms->temperature_stats.min_c = temperature_from_raw(d[2]);
        bms->temperature_stats.min_sensor = d[3];
        bms->temperature_stats.diff_c = d[4];
        break;
    case OAMR_BMS_DALY_ID_MOS_STATES:
        bms->mos.valid = true;
        bms->mos.rx_us = rx_us;
        bms->mos.charge_mos = d[0];
        bms->mos.discharge_mos = d[1];
        bms->mos.precharge_mos = d[2];
        bms->mos.heater_mos = d[3];
        bms->mos.fan_mos = d[4];
        break;
    case OAMR_BMS_DALY_ID_STATUS1:
        if (d[0] > 2u || d[1] > 1u || d[2] > 1u) {
            return reject(bms, &bms->stats.malformed_range, OAMR_BMS_FRAME_MALFORMED_RANGE);
        }
        bms->status1.valid = true;
        bms->status1.rx_us = rx_us;
        bms->status1.battery_state = d[0];
        bms->status1.charger_detected = d[1];
        bms->status1.load_detected = d[2];
        bms->status1.do_state = d[3];
        bms->status1.di_state = d[4];
        break;
    case OAMR_BMS_DALY_ID_STATUS2:
        if (d[0] > OAMR_BMS_DALY_MAX_CELLS || d[1] > OAMR_BMS_DALY_MAX_TEMPS) {
            return reject(bms, &bms->stats.malformed_range, OAMR_BMS_FRAME_MALFORMED_RANGE);
        }
        bms->status2.valid = true;
        bms->status2.rx_us = rx_us;
        bms->status2.cell_count = d[0];
        bms->status2.ntc_count = d[1];
        bms->status2.remaining_mah = be32(&d[2]);
        bms->status2.cycles = be16(&d[6]);
        break;
    case OAMR_BMS_DALY_ID_FAULTS_HW:
        bms->faults_hw.valid = true;
        bms->faults_hw.rx_us = rx_us;
        (void)memcpy(bms->faults_hw.flags, d, sizeof(bms->faults_hw.flags));
        break;
    case OAMR_BMS_DALY_ID_FAULTS_PAGED:
        n = d[0];
        if (n < 1u || n > OAMR_BMS_DALY_FAULT_PAGES) {
            return reject(bms, &bms->stats.malformed_range, OAMR_BMS_FRAME_MALFORMED_RANGE);
        }
        (void)memcpy(bms->faults_paged.bytes[n - 1u], &d[1], sizeof(bms->faults_paged.bytes[0]));
        bms->faults_paged.rx_us[n - 1u] = rx_us;
        bms->faults_paged.pages_seen = (uint8_t)(bms->faults_paged.pages_seen | (uint8_t)(1u << (n - 1u)));
        break;
    default:
        break;
    }
    bms->last_rx_us[data_id] = rx_us;
    bms->stats.per_id[data_id]++;
    bms->stats.accepted++;
    return OAMR_BMS_FRAME_ACCEPTED;
}

uint64_t oamr_bms_daly_stale_limit_us(const oamr_bms_daly_t *bms)
{
    if (bms == NULL) {
        return 0u;
    }
    return (uint64_t)bms->config.stale_periods * (uint64_t)bms->config.poll_period_us;
}

oamr_bms_health_t oamr_bms_daly_health(const oamr_bms_daly_t *bms, uint64_t now_us)
{
    uint64_t base;

    if (bms == NULL) {
        return OAMR_BMS_HEALTH_STALE;
    }
    base = bms->have_progress ? bms->last_progress_us : bms->start_us;
    if (now_us < base || (now_us - base) > oamr_bms_daly_stale_limit_us(bms)) {
        return OAMR_BMS_HEALTH_STALE;
    }
    return bms->have_progress ? OAMR_BMS_HEALTH_FRESH : OAMR_BMS_HEALTH_WAITING;
}

bool oamr_bms_daly_id_fresh(const oamr_bms_daly_t *bms, uint8_t data_id, uint64_t now_us, uint64_t max_age_us)
{
    if (bms == NULL || data_id >= OAMR_BMS_DALY_ID_COUNT || bms->stats.per_id[data_id] == 0u || bms->last_rx_us[data_id] == 0u) {
        return false;
    }
    return now_us >= bms->last_rx_us[data_id] && (now_us - bms->last_rx_us[data_id]) <= max_age_us;
}

bool oamr_bms_daly_pack_mv(const oamr_bms_daly_t *bms, uint64_t now_us, uint32_t *pack_mv)
{
    if (pack_mv == NULL) {
        return false;
    }
    *pack_mv = 0u;
    if (bms == NULL || !bms->total0.valid || oamr_bms_daly_health(bms, now_us) != OAMR_BMS_HEALTH_FRESH) {
        return false;
    }
    *pack_mv = (uint32_t)bms->total0.pack_dv * 100u;
    return true;
}

oamr_status_t oamr_bms_poll_init(oamr_bms_poll_t *poll, uint32_t period_us)
{
    if (poll == NULL || period_us == 0u) {
        return OAMR_STATUS_INVALID;
    }
    (void)memset(poll, 0, sizeof(*poll));
    poll->period_us = period_us;
    return OAMR_STATUS_OK;
}

void oamr_bms_poll_restart(oamr_bms_poll_t *poll)
{
    if (poll != NULL) {
        poll->started = false;
        poll->next_due_us = 0u;
    }
}

bool oamr_bms_poll_due(oamr_bms_poll_t *poll, uint64_t now_us, bool bus_healthy, bool tx_idle)
{
    if (poll == NULL || (poll->started && now_us < poll->next_due_us)) {
        return false;
    }
    if (!bus_healthy || !tx_idle) {
        if (!poll->skipping) {
            poll->skipping = true;
            poll->skipped_unhealthy++;
        }
        return false;
    }
    return true;
}

void oamr_bms_poll_sent(oamr_bms_poll_t *poll, uint64_t now_us)
{
    if (poll == NULL) {
        return;
    }
    poll->sent++;
    poll->skipping = false;
    if (!poll->started) {
        poll->started = true;
        poll->next_due_us = now_us + poll->period_us;
        return;
    }
    poll->next_due_us += poll->period_us;
    if (poll->next_due_us <= now_us) {
        poll->next_due_us = now_us + poll->period_us;
    }
}
