/* SPDX-License-Identifier: MIT */
#include "board_bms.h"

#include "board_can2.h"
#include "board_clock.h"
#include "board_sense.h"
#include "oamr/bms_daly.h"
#include "oamr_bms_config.h"

#include <string.h>

#define BOARD_BMS_FIELD_COUNT(name) +1U
_Static_assert(sizeof(board_bms_record_t) == (0U BOARD_BMS_RECORD_FIELDS(BOARD_BMS_FIELD_COUNT)) * 4U, "the record is all 32-bit words");

board_bms_record_t board_bms_record;

static oamr_bms_daly_t bms;
static oamr_bms_poll_t poll;
static oamr_fw6_t fw6;
static bool bms_ready;
static bool fw6_ready;
static uint32_t last_epoch;

static uint32_t lo(uint64_t v)
{
  return (uint32_t)(v & 0xFFFFFFFFU);
}

static uint32_t hi(uint64_t v)
{
  return (uint32_t)(v >> 32);
}

static uint32_t pack_bytes(const uint8_t *p, uint32_t n)
{
  uint32_t v = 0U;
  uint32_t i;

  for (i = 0U; i < n; ++i)
  {
    v |= (uint32_t)p[i] << (8U * i);
  }
  return v;
}

void board_bms_init(void)
{
  const oamr_bms_daly_config_t bms_cfg = {
      .board = OAMR_BMS_BOARD_NUMBER,
      .poll_period_us = OAMR_BMS_POLL_PERIOD_MS * UINT32_C(1000),
      .stale_periods = OAMR_BMS_STALE_PERIODS,
      .require_life_progress = (OAMR_BMS_REQUIRE_LIFE_PROGRESS != 0),
      .pack_max_dv = OAMR_BMS_PACK_MAX_DV,
      .current_abs_max_da = OAMR_BMS_CURRENT_ABS_MAX_DA,
  };
  const oamr_fw6_config_t fw6_cfg = {
      .low_battery_mv = OAMR_FW6_LOW_BATTERY_MV,
      .hysteresis_mv = OAMR_FW6_HYSTERESIS_MV,
      .disagree_mv = OAMR_FW6_DISAGREE_MV,
      .disagree_hysteresis_mv = OAMR_FW6_DISAGREE_HYSTERESIS_MV,
  };
  board_bms_record_t *r = &board_bms_record;
  uint64_t now_us = 0U;

  (void)board_clock_now_us(&now_us);
  (void)memset(r, 0, sizeof(*r));
  r->magic = BOARD_BMS_RECORD_MAGIC;
  r->version = BOARD_BMS_RECORD_VERSION;
  r->size_bytes = (uint32_t)sizeof(*r);
  r->board_number = OAMR_BMS_BOARD_NUMBER;
  r->poll_period_ms = OAMR_BMS_POLL_PERIOD_MS;
  r->stale_periods = OAMR_BMS_STALE_PERIODS;
  r->require_life = (uint32_t)OAMR_BMS_REQUIRE_LIFE_PROGRESS;
  r->pack_max_dv = OAMR_BMS_PACK_MAX_DV;
  r->current_abs_max_da = OAMR_BMS_CURRENT_ABS_MAX_DA;
  r->fw6_low_battery_mv = OAMR_FW6_LOW_BATTERY_MV;
  r->fw6_hysteresis_mv = OAMR_FW6_HYSTERESIS_MV;
  r->fw6_disagree_mv = OAMR_FW6_DISAGREE_MV;
  r->fw6_disagree_hysteresis_mv = OAMR_FW6_DISAGREE_HYSTERESIS_MV;

  bms_ready = (oamr_bms_daly_init(&bms, &bms_cfg, now_us) == OAMR_STATUS_OK) &&
              (oamr_bms_poll_init(&poll, OAMR_BMS_POLL_PERIOD_MS * UINT32_C(1000)) == OAMR_STATUS_OK);
  fw6_ready = (oamr_fw6_init(&fw6, &fw6_cfg) == OAMR_STATUS_OK);
  if (!bms_ready)
  {
    r->init_fault = 1U;
  }
  else if (!fw6_ready)
  {
    r->init_fault = 2U;
  }
  else if (!board_can2_start())
  {
    /* The decoder and FW-6 keep running: the BMS is never heard, so it goes stale and motion is inhibited. */
    r->init_fault = 3U;
  }
  last_epoch = board_clock_epoch();
}

static void publish(uint64_t now_us, const oamr_fw6_input_t *in)
{
  board_bms_record_t *r = &board_bms_record;
  const oamr_bms_daly_stats_t *st = &bms.stats;

  r->rx_accepted = st->accepted;
  r->rx_not_bms = st->not_bms;
  r->rx_other_board = st->other_board;
  r->rx_unknown_id = st->unknown_id;
  r->rx_known_not_decoded = st->known_not_decoded;
  r->rx_malformed_length = st->malformed_length;
  r->rx_malformed_range = st->malformed_range;
  r->rx_error_flagged = st->error_flagged;
  r->rx_time_regressed = st->time_regressed;
  r->life_repeats = st->life_repeats;
  r->health = bms_ready ? (uint32_t)oamr_bms_daly_health(&bms, now_us) : (uint32_t)OAMR_BMS_HEALTH_STALE;
  r->total0_valid = bms.total0.valid ? 1U : 0U;
  r->pack_dv = bms.total0.pack_dv;
  r->current_da = (uint32_t)bms.total0.current_da;
  r->soc_dpct = bms.total0.soc_dpct;
  r->life = bms.total0.life;
  r->total0_rx_us_lo = lo(bms.total0.rx_us);
  r->total0_rx_us_hi = hi(bms.total0.rx_us);
  r->progress_us_lo = lo(bms.last_progress_us);
  r->progress_us_hi = hi(bms.last_progress_us);
  r->now_us_lo = lo(now_us);
  r->now_us_hi = hi(now_us);
  r->cell_stats_valid = bms.cell_stats.valid ? 1U : 0U;
  r->cell_max_mv = bms.cell_stats.max_mv;
  r->cell_min_mv = bms.cell_stats.min_mv;
  r->cell_diff_mv = bms.cell_stats.diff_mv;
  r->cell_max_no = bms.cell_stats.max_cell;
  r->cell_min_no = bms.cell_stats.min_cell;
  r->temp_stats_valid = bms.temperature_stats.valid ? 1U : 0U;
  r->temp_max_c = (uint32_t)(int32_t)bms.temperature_stats.max_c;
  r->temp_min_c = (uint32_t)(int32_t)bms.temperature_stats.min_c;
  r->temp_diff_c = bms.temperature_stats.diff_c;
  r->temp_max_no = bms.temperature_stats.max_sensor;
  r->temp_min_no = bms.temperature_stats.min_sensor;
  r->mos_valid = bms.mos.valid ? 1U : 0U;
  r->mos_charge = bms.mos.charge_mos;
  r->mos_discharge = bms.mos.discharge_mos;
  r->mos_precharge = bms.mos.precharge_mos;
  r->mos_heater = bms.mos.heater_mos;
  r->mos_fan = bms.mos.fan_mos;
  r->status1_valid = bms.status1.valid ? 1U : 0U;
  r->bat_state = bms.status1.battery_state;
  r->charger = bms.status1.charger_detected;
  r->load = bms.status1.load_detected;
  r->do_state = bms.status1.do_state;
  r->di_state = bms.status1.di_state;
  r->status2_valid = bms.status2.valid ? 1U : 0U;
  r->cell_count = bms.status2.cell_count;
  r->ntc_count = bms.status2.ntc_count;
  r->remaining_mah = bms.status2.remaining_mah;
  r->cycles = bms.status2.cycles;
  r->faults_hw_valid = bms.faults_hw.valid ? 1U : 0U;
  r->faults_hw_0_3 = pack_bytes(&bms.faults_hw.flags[0], 4U);
  r->faults_hw_4_7 = pack_bytes(&bms.faults_hw.flags[4], 4U);
  r->fault_pages_seen = bms.faults_paged.pages_seen;
  r->fault_page1_0_3 = pack_bytes(&bms.faults_paged.bytes[0][0], 4U);
  r->fault_page1_4_6 = pack_bytes(&bms.faults_paged.bytes[0][4], 3U);
  r->fault_page2_0_3 = pack_bytes(&bms.faults_paged.bytes[1][0], 4U);
  r->fault_page2_4_6 = pack_bytes(&bms.faults_paged.bytes[1][4], 3U);
  r->id00 = st->per_id[0x00];
  r->id01 = st->per_id[0x01];
  r->id02 = st->per_id[0x02];
  r->id03 = st->per_id[0x03];
  r->id04 = st->per_id[0x04];
  r->id05 = st->per_id[0x05];
  r->id06 = st->per_id[0x06];
  r->id07 = st->per_id[0x07];
  r->id08 = st->per_id[0x08];
  r->id09 = st->per_id[0x09];
  r->id0a = st->per_id[0x0A];
  r->id0b = st->per_id[0x0B];
  r->id0c = st->per_id[0x0C];
  r->id0d = st->per_id[0x0D];
  r->id0e = st->per_id[0x0E];
  r->fw6_faults = fw6.state.faults;
  r->fw6_source = (uint32_t)fw6.state.source;
  r->fw6_voltage_mv = fw6.state.voltage_mv;
  r->fw6_inhibit = board_bms_motion_inhibit() ? 1U : 0U;
  r->bms_valid = in->bms_valid ? 1U : 0U;
  r->bms_mv = in->bms_mv;
  r->a_valid = in->a_valid ? 1U : 0U;
  r->a_mv = in->a_mv;
  r->fw6_low_events = fw6.low_battery_events;
  r->fw6_stale_events = fw6.bms_stale_events;
  r->fw6_disagree_events = fw6.disagree_events;
  r->fw6_no_voltage_events = fw6.no_voltage_events;
  r->fw6_source_changes = fw6.source_changes;
  r->fw6_difference_mv = fw6.last_difference_mv;
}

void board_bms_poll(uint64_t now_us)
{
  board_bms_record_t *r = &board_bms_record;
  const board_sense_t *sense = board_sense_latest();
  oamr_can_frame_t frame;
  uint64_t rx_us = 0U;
  oamr_fw6_input_t in;
  uint32_t mv = 0U;

  r->polls++;
  if (board_clock_epoch() != last_epoch)
  {
    /* The clock had a discontinuity: the times kept so far prove nothing. */
    last_epoch = board_clock_epoch();
    if (bms_ready)
    {
      oamr_bms_daly_restart(&bms, now_us);
      oamr_bms_poll_restart(&poll);
    }
    r->epoch_resets++;
  }
  board_can2_poll_state();
  while (board_can2_pop(&frame, &rx_us))
  {
    if (bms_ready)
    {
      (void)oamr_bms_daly_on_frame(&bms, &frame, (rx_us > now_us) ? now_us : rx_us);
    }
  }
  if (bms_ready && oamr_bms_poll_due(&poll, now_us, board_can2_healthy(), board_can2_tx_idle()))
  {
    oamr_can_frame_t query;

    oamr_bms_daly_query_frame(&query);
    if (board_can2_send(&query))
    {
      oamr_bms_poll_sent(&poll, now_us);
      r->queries_sent++;
    }
    else
    {
      r->query_failed++;
    }
  }
  r->queries_skipped = poll.skipped_unhealthy;

  in.bms_valid = bms_ready && oamr_bms_daly_pack_mv(&bms, now_us, &mv);
  in.bms_mv = mv;
  in.bms_stale = !bms_ready || (oamr_bms_daly_health(&bms, now_us) == OAMR_BMS_HEALTH_STALE);
  in.a_valid = sense->valid && board_sense_fresh(now_us) && !sense->a_saturated;
  in.a_mv = in.a_valid ? sense->a_mv : 0U;
  if (fw6_ready)
  {
    (void)oamr_fw6_update(&fw6, &in);
  }
  publish(now_us, &in);
}

const oamr_fw6_state_t *board_bms_fw6_state(void)
{
  return &fw6.state;
}

bool board_bms_motion_inhibit(void)
{
  return !fw6_ready || fw6.state.motion_inhibit;
}
