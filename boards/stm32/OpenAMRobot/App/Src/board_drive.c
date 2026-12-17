/* SPDX-License-Identifier: MIT */
#include "board_drive.h"

#include "board_can.h"
#include "board_clock.h"
#include "board_drive_cfg.h"
#include "board_motion.h"
#include "main.h"
#include "oamr_drive_config.h"

#include <string.h>

board_drive_record_t board_drive_record;
board_drive_readback_t board_drive_readback[BOARD_DRIVE_READBACK_MAX];
uint32_t board_drive_readback_count;

static oamr_zlac_backend_t zlac;
static struct
{
  uint32_t base_timeouts;
  uint32_t base_retries;
  uint32_t base_cycles;
  uint32_t last_timeouts;
  uint32_t last_retries;
  uint32_t last_cycles;
} carried;
static oamr_zlac_config_t zcfg;
static oamr_drive_control_t *control;
static bool started;
static bool configured_once; /* the sequence has reached OPERATIONAL once */
static uint32_t init_fault;

static uint64_t submission_us(void *ctx)
{
  uint64_t t = 0U;

  (void)ctx;
  (void)board_clock_now_us(&t);
  return t;
}

/* The drive has been started (NMT operational): from then on the velocity RPDO (zero targets while disabled) is sent every control tick. */
static bool drive_started(void)
{
  return started && zlac.cfgseq.phase == OAMR_ZLAC_CFG_OPERATIONAL;
}

/* Every frame the backend wants to send passes the guard first (board_drive_cfg.h). */
static bool send_guarded(void *ctx, const oamr_co_frame_t *frame)
{
  if (frame->id == (0x300U + (uint32_t)OAMR_ZLAC_NODE_ID) && !drive_started())
  {
    /* Before the drive is started (its PDOs are not mapped, it is pre-operational) the boot is SDO uploads, SDO downloads and NMT, nothing
     * else: the velocity frame is not sent; the backend is told that it was (it is a zero-target frame, there is nothing to repeat). */
    board_motion_note_held_rpdo();
    return true;
  }
  switch (board_drive_frame_class(frame, zlac.pins, zlac.n_pins, OAMR_ZLAC_NODE_ID, board_motion_targets_permitted()))
  {
  case BOARD_DRIVE_FRAME_ALLOWED:
    return board_can1_send(ctx, frame);
  case BOARD_DRIVE_FRAME_BLOCKED_STORE_2010H:
    board_drive_record.tx_store_2010h++;
    break;
  case BOARD_DRIVE_FRAME_BLOCKED_CONTROLWORD:
    board_drive_record.tx_controlword++;
    break;
  case BOARD_DRIVE_FRAME_BLOCKED:
  default:
    if (frame->id == (0x300U + (uint32_t)OAMR_ZLAC_NODE_ID))
    {
      board_motion_note_blocked_targets(); /* a velocity target that the supervisor has not granted */
    }
    break;
  }
  board_drive_record.tx_blocked++;
  return false;
}

bool board_drive_configured(void)
{
  return started && configured_once && zlac.cfgseq.phase == OAMR_ZLAC_CFG_OPERATIONAL && board_drive_record.fault == 0U &&
         board_drive_record.state == (uint32_t)BOARD_DRIVE_STATE_CONFIGURED_DISABLED;
}

uint32_t board_drive_fault(void)
{
  return board_drive_record.fault;
}

void board_drive_init(void)
{
  uint64_t now_us = 0U;
  oamr_drive_backend_t backend;

  (void)board_clock_now_us(&now_us);
  (void)memset(&board_drive_record, 0, sizeof(board_drive_record));
  board_drive_record.magic = BOARD_DRIVE_RECORD_MAGIC;
  board_drive_record.version = BOARD_DRIVE_RECORD_VERSION;
  board_drive_record.node_id = OAMR_ZLAC_NODE_ID;
  board_drive_record.comm_loss_ms = OAMR_ZLAC_COMM_LOSS_MS;
  board_drive_record.heartbeat_period_ms = OAMR_ZLAC_HEARTBEAT_PERIOD_MS;
  board_drive_record.regen_3_dv = OAMR_ZLAC_REGEN_3_DV;
  board_drive_record.regen_4_dv = OAMR_ZLAC_REGEN_4_DV;
  board_drive_record.rulings_approved = (uint32_t)OAMR_ZLAC_RULINGS_APPROVED;
  board_drive_record.state = (uint32_t)BOARD_DRIVE_STATE_STARTING;
  board_drive_record.nmt_state = 0xFFU;

  board_drive_cfg_fill(&zcfg, send_guarded, NULL, submission_us, board_can1_tx_ready);
  backend.ops = &oamr_zlac_backend_ops;
  backend.ctx = &zlac;
  if (!board_can1_start())
  {
    init_fault = (uint32_t)BOARD_DRIVE_FAULT_CAN_START;
  }
  /* The drive control of #95 starts the backend (its init and the boot configuration) and keeps it. */
  control = board_motion_init(now_us, backend, &zcfg);
  if (!zlac.configured)
  {
    init_fault = (init_fault != 0U) ? init_fault : (uint32_t)BOARD_DRIVE_FAULT_BACKEND_INIT;
  }
  else if (init_fault == 0U)
  {
    started = true;
  }
}

static void update_readback_table(void)
{
  uint8_t i;
  uint8_t n = started ? zlac.n_pins : 0U;

  if (n > BOARD_DRIVE_READBACK_MAX)
  {
    n = (uint8_t)BOARD_DRIVE_READBACK_MAX;
  }
  for (i = 0U; i < n; ++i)
  {
    const oamr_zlac_pin_report_t *rep = &zlac.pin_reports[i];

    board_drive_readback[i].key = ((uint32_t)zlac.pins[i].index << 8) | (uint32_t)zlac.pins[i].subindex;
    board_drive_readback[i].expected = (zlac.pins[i].kind == OAMR_ZLAC_PIN_COMPARE) ? zlac.pins[i].expected : 0U;
    board_drive_readback[i].value = rep->read_valid ? rep->value : 0U;
    board_drive_readback[i].size = rep->read_valid ? (uint32_t)rep->size : 0U;
    board_drive_readback[i].result = (uint32_t)rep->result;
    board_drive_readback[i].abort_code = rep->abort_code;
  }
  board_drive_readback_count = n;
}

static void update_record(uint64_t now_us)
{
  board_drive_record_t *r = &board_drive_record;
  oamr_drive_backend_state_t st;
  uint32_t fault;
  uint16_t bad_index = 0U;
  uint8_t bad_sub = 0U;
  uint32_t abort_code = 0U;
  uint32_t first_bad = r->first_bad; /* the record is written once: a reader that stops the emulation inside this function must not see a half-made value */

  r->polls++;
  if (started && oamr_zlac_backend_ops.read_state(&zlac, now_us, &st) == OAMR_STATUS_OK)
  {
    r->readback = (uint32_t)st.readback;
    r->heartbeat_class = (uint32_t)st.heartbeat_class;
    r->nmt_state = st.nmt_state;
    first_bad = ((uint32_t)st.readback_first_index << 8) | (uint32_t)st.readback_first_subindex;
  }
  r->cfg_phase = (uint32_t)zlac.cfgseq.phase;
  r->fail_reason = zlac.cfgseq.fail_reason;
  r->fail_read_value = zlac.cfgseq.fail_read_value;
  fault = (init_fault != 0U) ? init_fault
                             : (uint32_t)board_drive_classify_fault(&zlac, configured_once, can1_stats.bus_off != 0U, r->tx_blocked,
                                                                    &bad_index, &bad_sub, &abort_code);
  if (fault == (uint32_t)BOARD_DRIVE_FAULT_READBACK_MISMATCH || fault == (uint32_t)BOARD_DRIVE_FAULT_SIZE_MISMATCH)
  {
    /* The object that is named is the one the board cannot correct: the one with another data size, else the first with no owner value. Whatever path of the
     * classification gave the fault, the read-back's own first mismatch (a PDO map entry that the board is about to write) is not what it is about. */
    uint8_t k;
    bool found = false;

    for (k = 0U; k < zlac.n_pins && !found; ++k)
    {
      if (zlac.pin_reports[k].result == OAMR_ZLAC_PIN_RESULT_SIZE_MISMATCH)
      {
        bad_index = zlac.pins[k].index;
        bad_sub = zlac.pins[k].subindex;
        found = true;
      }
    }
    for (k = 0U; k < zlac.n_pins && !found; ++k)
    {
      if (!zlac.pins[k].write && zlac.pin_reports[k].result == OAMR_ZLAC_PIN_RESULT_MISMATCH)
      {
        bad_index = zlac.pins[k].index;
        bad_sub = zlac.pins[k].subindex;
        found = true;
      }
    }
  }
  if (fault != 0U && (bad_index != 0U || bad_sub != 0U))
  {
    first_bad = ((uint32_t)bad_index << 8) | (uint32_t)bad_sub;
    r->fail_abort_code = abort_code;
  }
  else if (fault != 0U && fault == r->fault_first && r->fault_first_object != 0U)
  {
    /* The fault goes on and the classification names no object this pass: the object of the first report stays named (the read-back's own first mismatch is another
     * object and would replace it). */
    first_bad = r->fault_first_object;
  }
  r->first_bad = first_bad;
  r->sdo_requests = zlac.sdo_requests_sent;
  r->downloads_sent = zlac.cfgseq.downloads_sent;
  r->downloads_ok = zlac.cfgseq.downloads_ok;
  r->verify_ok = zlac.cfgseq.verify_ok;
  r->nmt_start_sent = zlac.cfgseq.nmt_start_sent;
  r->nmt_preop_sent = zlac.cfgseq.nmt_preop_sent;
  r->frames_sent = zlac.frames_sent;
  r->fault_events = (control != NULL) ? oamr_drive_control_status(control)->faults_reported : 0U;

  update_readback_table();
  {
    /* The counters of the read-back scheduler start again at every restart of the read-back (after the writes, after a drive restart): they are
     * carried over, so that the record counts since boot. */
    uint32_t timeouts = 0U;
    uint32_t retries = 0U;
    uint8_t k;

    for (k = 0U; k < zlac.n_pins; ++k)
    {
      const oamr_co_upl_counters_t *cn = oamr_co_upl_counters(&zlac.sched, k);

      if (cn != NULL)
      {
        timeouts += cn->timeouts;
        retries += cn->retries;
      }
    }
    if (timeouts < carried.last_timeouts || retries < carried.last_retries || zlac.sched.cycles < carried.last_cycles)
    {
      carried.base_timeouts += carried.last_timeouts;
      carried.base_retries += carried.last_retries;
      carried.base_cycles += carried.last_cycles;
    }
    carried.last_timeouts = timeouts;
    carried.last_retries = retries;
    carried.last_cycles = zlac.sched.cycles;
    r->sdo_timeouts = carried.base_timeouts + timeouts;
    r->sdo_retries = carried.base_retries + retries;
    r->readback_cycles = carried.base_cycles + zlac.sched.cycles;
  }
  if (fault != 0U && r->fault == 0U)
  {
    r->fault_count++;
  }
  r->fault = fault;
  if (fault != 0U && r->fault_first == 0U)
  {
    r->fault_first = fault;
    r->fault_first_object = r->first_bad;
    r->fault_first_abort = r->fail_abort_code;
  }
  if (fault != 0U)
  {
    r->state = (uint32_t)BOARD_DRIVE_STATE_FAULT;
  }
  else if (started && zlac.cfgseq.phase == OAMR_ZLAC_CFG_OPERATIONAL && zlac.readback == OAMR_DRIVE_READBACK_MATCH &&
           zlac.hb_class == OAMR_CO_HB_ALIVE)
  {
    r->state = (uint32_t)BOARD_DRIVE_STATE_CONFIGURED_DISABLED;
  }
  else
  {
    r->state = started ? (uint32_t)BOARD_DRIVE_STATE_CONFIGURING : (uint32_t)BOARD_DRIVE_STATE_STARTING;
  }
  r->enable_refused = 0U;
  if (r->rulings_approved == 0U)
  {
    r->enable_refused |= BOARD_DRIVE_REFUSED_RULINGS_OPEN;
  }
  if (r->state != (uint32_t)BOARD_DRIVE_STATE_CONFIGURED_DISABLED)
  {
    r->enable_refused |= BOARD_DRIVE_REFUSED_NOT_CONFIGURED;
  }
  if (fault != 0U)
  {
    r->enable_refused |= BOARD_DRIVE_REFUSED_FAULT;
  }
}

void board_drive_poll(uint64_t now_us)
{
  if (started)
  {
    oamr_co_frame_t frame;
    uint64_t rx_us = 0U;

    board_can1_poll_state();
    while (board_can1_pop(&frame, &rx_us))
    {
      if (board_motion_consume_frame(&frame))
      {
        continue; /* the answer to a controlword of the supervisor */
      }
      (void)oamr_zlac_backend_on_frame(&zlac, &frame, (rx_us > now_us) ? now_us : rx_us);
    }
    oamr_zlac_backend_set_bus_off(&zlac, can1_stats.bus_off != 0U, now_us);
    oamr_zlac_backend_set_transport_health(&zlac, false, can1_stats.error_passive != 0U, false);
    (void)oamr_zlac_backend_ops.poll(&zlac, now_us);
    if (zlac.cfgseq.phase == OAMR_ZLAC_CFG_OPERATIONAL)
    {
      configured_once = true;
    }
    else if (zlac.cfgseq.phase == OAMR_ZLAC_CFG_HELD && !configured_once)
    {
      /* The drive restarted (boot-up message) before the first configuration was complete: it was powered after the
       * controller, or reset by it; nothing had been enabled. Start the sequence again. After the first configuration a
       * restart is a fault that stays until a deliberate reconfigure. */
      (void)oamr_zlac_backend_reconfigure(&zlac, now_us);
    }
    {
      /* The backend's poll above may have submitted a frame stamped with the live clock (the NMT start, an SDO request) after now_us was read at the start of
       * the pass. The drive control polls the backend again: with the older now_us the core's "now - submitted" would wrap and fail a wait that has just begun
       * (the NMT start confirmation). The control gets the clock as it is now, never earlier than the pass time. */
      uint64_t fresh_us = 0U;

      (void)board_clock_now_us(&fresh_us);
      if (fresh_us > now_us)
      {
        now_us = fresh_us;
      }
    }
    board_motion_poll(now_us); /* the supervisor and the drive control; the faults of the backend are taken by the drive control tick */
  }
  update_record(now_us);
}

bool board_drive_wheel_feedback(uint64_t now_us, oamr_drive_wheel_feedback_t *left, oamr_drive_wheel_feedback_t *right)
{
  oamr_drive_backend_state_t st;

  if (!started || oamr_zlac_backend_ops.read_state(&zlac, now_us, &st) != OAMR_STATUS_OK)
  {
    return false;
  }
  *left = st.left;
  *right = st.right;
  return true;
}
