/* SPDX-License-Identifier: MIT */
#include "board_lift.h"

#include "board_base_status.h"
#include "board_bms.h"
#include "board_can3.h"
#include "board_clock.h"
#include "board_drive.h"
#include "board_io.h"
#include "board_loop.h"
#include "board_motion.h"
#include "main.h"
#include "oamr/lift_blocking.h"
#include "oamr_base_config.h"
#include "oamr_lift_config.h"

#include <string.h>

board_lift_record_t board_lift_record;
oamr_arm_status_if_t arm_status_if;

static oamr_lift_link_t lift;
static oamr_lift_permit_t permit;
static bool ready;

_Static_assert(sizeof(oamr_arm_status_if_t) == 17U * sizeof(uint32_t), "ArmStatus host interface: 17 words, the generation last");

/* The snapshot of the host interface is read with the odd / even generation protocol of oamr/lift_permit.h (finding H8 of the independent firmware audit,
 * 18 Dec): a copy is taken only between two reads of the same even generation, so a producer that is not synchronised with this loop (the micro-ROS adapter,
 * a debugger, a test) can never give a mixed message. A failed read is counted, and the evidence is simply not refreshed. */
/* Limit (independent firmware audit, 19 Dec spot-check, finding H8): this reads a plain struct through a volatile word pointer, which is right for a producer that is
 * stopped or interleaved at word boundaries (the model's writer, the host tests) and is not a memory model for a concurrent C producer: fences do not make racing
 * accesses to the payload atomic. Before an asynchronous subscriber is wired, give the interface serialised ownership or real atomic words with ordered publication at
 * both ends (docs/safety/h723-lift-permit.md section 5). */
static uint32_t arm_word(void *ctx, unsigned index)
{
  (void)ctx;
  return ((const volatile uint32_t *)(const volatile void *)&arm_status_if)[index];
}

static bool read_arm_status(oamr_arm_status_if_t *out)
{
  return oamr_arm_status_read(arm_word, NULL, out, 4U);
}

static void permit_init(uint64_t now_us)
{
  oamr_lift_permit_cfg_t pc;

  (void)memset(&pc, 0, sizeof(pc));
  pc.permit.configured = true;
  pc.permit.arm_stale_us = OAMR_LIFT_ARM_STALE_MS * 1000U;
  pc.unknown_hold_us = OAMR_LIFT_UNKNOWN_HOLD_MS * 1000U;
  pc.bench_no_arms = OAMR_BENCH_NO_ARMS_ON;
  oamr_lift_permit_init(&permit, &pc, now_us);
}

void board_lift_clock_reset(uint64_t now_us)
{
  /* A clock discontinuity: the times of the evidence prove nothing. The permit starts again (denied until fresh evidence); the link keeps its
   * sequence, so that CTL-017 never sees it go backwards. */
  permit_init(now_us);
}

void board_lift_init(void)
{
  oamr_lift_link_cfg_t lc;
  board_lift_record_t *r = &board_lift_record;
  uint64_t now_us = 0U;
  uint32_t boot_id;

  (void)board_clock_now_us(&now_us);
  boot_id = board_base_boot_id(); /* the I8 boot_id of /base/status (step 2.4): changes on every boot; board_base_status_init() has run */

  (void)memset(r, 0, sizeof(*r));
  r->magic = BOARD_LIFT_RECORD_MAGIC;
  r->version = BOARD_LIFT_RECORD_VERSION;
  r->node_id = OAMR_LIFT_NODE_ID;
  r->permit_cob_id = OAMR_LIFT_PERMIT_COB_ID;
  r->permit_period_ms = OAMR_LIFT_PERMIT_PERIOD_MS;
  r->permit_stale_ms = OAMR_LIFT_PERMIT_STALE_MS;
  r->hb_consumer_ms = OAMR_LIFT_HB_CONSUMER_TIMEOUT_MS;
  r->hb_producer_ms = OAMR_LIFT_HB_PRODUCER_MS;
  r->status_timeout_ms = OAMR_LIFT_STATUS_TIMEOUT_MS;
  r->arm_stale_ms = OAMR_LIFT_ARM_STALE_MS;
  r->unknown_hold_ms = OAMR_LIFT_UNKNOWN_HOLD_MS;
  r->bench_no_arms = OAMR_BENCH_NO_ARMS_ON ? 1U : 0U;
  r->deploy_profile = OAMR_DEPLOY_PROFILE_ON ? 1U : 0U;
  r->boot_id = boot_id;
  r->reason_wire = (uint32_t)OAMR_LIFT_REASON_UNKNOWN;
  r->reason_internal = (uint32_t)OAMR_PERMIT_BOOT;
  r->node_nmt_state = 0xFFU;
  r->last_cmd_result = 0xFFU;

  permit_init(now_us);
  (void)memset(&lc, 0, sizeof(lc));
  lc.node_id = OAMR_LIFT_NODE_ID;
  lc.base_node_id = OAMR_LIFT_BASE_NODE_ID;
  lc.permit_cob_id = OAMR_LIFT_PERMIT_COB_ID;
  lc.permit_period_us = (uint64_t)OAMR_LIFT_PERMIT_PERIOD_MS * 1000U;
  lc.hb_consumer_timeout_us = (uint64_t)OAMR_LIFT_HB_CONSUMER_TIMEOUT_MS * 1000U;
  lc.hb_producer_period_us = (uint64_t)OAMR_LIFT_HB_PRODUCER_MS * 1000U;
  lc.status_timeout_us = (uint64_t)OAMR_LIFT_STATUS_TIMEOUT_MS * 1000U;
  lc.nmt_retry_us = (uint64_t)OAMR_LIFT_NMT_RETRY_MS * 1000U;
  lc.tpdo1_gap_limit = OAMR_LIFT_TPDO1_GAP_LIMIT;
  lc.tpdo1_resync_frames = OAMR_LIFT_TPDO1_RESYNC_FRAMES;
  lc.boot_id = (uint16_t)(boot_id & 0xFFFFU);
  lc.send = NULL;
  lc.send_class = board_can3_send_class; /* acceptance is not delivery: the deny of a withdrawal is delivered when the controller reports its transmission */
  lc.tx_status = board_can3_tx_status;
  lc.send_ctx = NULL;
  if (!oamr_lift_link_init(&lift, &lc, now_us))
  {
    r->init_fault = 1U;
  }
  else if (!board_can3_start())
  {
    r->init_fault = 2U;
  }
  else
  {
    ready = true;
    r->can_started = 1U;
  }
}

static void update_record(uint64_t now_us, bool blocking, const oamr_drive_wheel_feedback_t *wl, const oamr_drive_wheel_feedback_t *wr, bool link_alive,
                          oamr_base_stop_evidence_t in_stop)
{
  board_lift_record_t *r = &board_lift_record;

  r->permit = permit.permit ? 1U : 0U;
  r->reason_wire = (uint32_t)permit.wire_reason;
  r->reason_internal = (uint32_t)permit.reason;
  r->base_stopped = permit.base_stopped ? 1U : 0U;
  r->stop_evidence = (uint32_t)in_stop;
  r->link_alive = link_alive ? 1U : 0U;
  r->link_class = (uint32_t)lift.hb.last_class;
  r->node_nmt_state = lift.hb.seen ? (uint32_t)lift.hb.last_state : 0xFFU;
  r->interlock = (uint32_t)permit.interlock_state;
  r->interlock_checks = permit.interlock.checks;
  r->interlock_allowed = permit.interlock.allowed;
  r->interlock_denied = permit.interlock.denied;
  r->interlock_bench_skips = permit.interlock.bench_skips;
  r->permit_seq = lift.seq;
  r->permit_frames = lift.permit_frames;
  r->permit_withdraw_frames = lift.permit_withdraw_frames;
  r->permit_tx_failed = lift.permit_tx_failed;
  r->permit_withdraw_transmitted = lift.permit_withdraw_transmitted;
  r->permit_withdraw_lost = lift.permit_withdraw_lost;
  r->permit_grants_withheld = lift.permit_grants_withheld;
  r->deny_inflight = lift.deny_inflight ? 1U : 0U;
  r->tx_grants_cancelled = board_can3_tx()->targets_cancelled;
  r->tx_cancel_lost_race = board_can3_tx()->cancel_lost_race;
  r->tx_refused_reserved = board_can3_tx()->refused_reserved;
  r->tx_refused_full = board_can3_tx()->refused_full;
  r->tx_unknown_completions = board_can3_tx()->unknown_completions;
  r->hb_frames_rx = lift.hb_frames;
  r->nmt_starts = lift.nmt_starts;
  r->tpdo1_frames = lift.tpdo1_frames;
  r->tpdo1_in_sync = lift.in_sync ? 1U : 0U;
  r->tpdo1_gaps = lift.tpdo1_gaps;
  r->tpdo1_losses = lift.tpdo1_losses;
  r->last_cmd_result = lift.status.cmd_result;
  r->emcy_frames = lift.emcy_frames;
  r->grants = lift.grants;
  r->withdrawals = lift.withdrawals;
  r->arm_messages = permit.arm_messages;
  r->arm_rejected = permit.arm_rejected;
  r->session_changes = permit.session_changes;
  r->wheel_left_valid = wl->valid ? 1U : 0U;
  r->wheel_right_valid = wr->valid ? 1U : 0U;
  r->blocking_fault = blocking ? 1U : 0U;
  r->polls++;
  (void)now_us;
}

void board_lift_poll(uint64_t now_us, bool health_ok)
{
  oamr_co_frame_t frame;
  uint64_t rx_us = 0U;
  oamr_arm_status_if_t arms;
  oamr_lift_inputs_t in;
  oamr_drive_wheel_feedback_t wl;
  oamr_drive_wheel_feedback_t wr;
  bool arms_ok;
  bool blocking;
  uint32_t causes;
  oamr_lift_blocking_in_t bi;
  board_motion_lift_view_t mv;

  if (!ready || !board_loop_time_valid())
  {
    return; /* no retry, no heartbeat and no permit frame goes out on a time that cannot be trusted (board_loop calls this only on a trusted pass; this keeps it so): CTL-017's own 200 ms stale rule withdraws the permit on the silence */
  }
  board_can3_poll_state();
  while (board_can3_pop(&frame, &rx_us))
  {
    oamr_lift_link_on_frame(&lift, &frame, (rx_us > now_us) ? now_us : rx_us);
  }

  (void)memset(&wl, 0, sizeof(wl));
  (void)memset(&wr, 0, sizeof(wr));
  wl.age_us = UINT64_MAX;
  wr.age_us = UINT64_MAX;
  (void)board_drive_wheel_feedback(now_us, &wl, &wr);
  arms_ok = read_arm_status(&arms);
  if (!arms_ok)
  {
    board_lift_record.arm_unstable_reads++;
  }

  /* The faults and inhibits that block the permit (oamr/lift_blocking.h, docs/safety/h723-lift-permit.md section 11), all read in this pass: the drive path's fault record,
   * the safety chain not confirmed closed (Y32 open or unknown), a lift bus that is bus-off, FW-6 (including "no state yet"), the motion supervisor's fault latch or a fault
   * reset in progress, and the current drive fault evidence (the statusword included). The motion path's answer comes through board_motion_lift_view(), which is "invalid" (and
   * blocks) when the state read failed or the last pass of the motion path is older than one permit period. */
  board_motion_lift_view(now_us, (uint64_t)OAMR_LIFT_PERMIT_PERIOD_MS * 1000U, &mv);
  bi.drive_record_fault = board_drive_record.fault != 0U;
  bi.y32_not_closed = board_io_y32_contacts() != BOARD_Y32_CLOSED;
  bi.lift_bus_off = can3_stats.bus_off != 0U;
  bi.fw6_inhibit = board_bms_motion_inhibit();
  bi.supervisor_latched = mv.supervisor_fault_latched;
  bi.drive_fault = mv.drive_fault;
  bi.motion_view_valid = mv.valid;
  bi.host_lost = !mv.host_alive;
  causes = oamr_lift_blocking_causes(&bi);
  blocking = causes != 0U;
  board_lift_record.blocking_mask = causes;

  (void)memset(&in, 0, sizeof(in));
  in.now_us = now_us;
  /* "The base is stopped" is the one shared rule (board_base_stopped(), updated earlier in this pass); the permit takes its result and the validity of the feedback
   * that rule worked from (the drive backend refuses a sample that is stale or implausible). */
  in.base_stop = oamr_lift_stop_evidence(board_motion_obs()->feedback_valid, board_base_stopped_below(), board_base_stopped());
  in.arms = arms_ok ? &arms : NULL;
  in.base_health_ok = health_ok;
  in.blocking_fault = blocking;
  in.link_alive = oamr_lift_link_alive(&lift, now_us);
  oamr_lift_permit_update(&permit, &in);
  oamr_lift_link_set_permit(&lift, permit.permit, permit.wire_reason);
  oamr_lift_link_poll(&lift, now_us);
  update_record(now_us, blocking, &wl, &wr, in.link_alive, in.base_stop);
}

bool board_lift_wheel_command_allowed(uint64_t now_us)
{
  return oamr_lift_permit_wheel_command_allowed(&permit, now_us);
}

bool board_lift_aux(oamr_lift_aux_t *out)
{
  if (!ready)
  {
    return false;
  }
  oamr_lift_permit_aux(&permit, OAMR_LIFT_PERMIT_STALE_MS, OAMR_BASE_AUX_PERIOD_MS, out);
  board_lift_record.aux_reason_code = out->reason_code;
  board_lift_record.aux_max_age_ms = out->max_age_ms;
  board_lift_record.aux_permit = out->permit ? 2U : 1U; /* OBS_YES / OBS_NO */
  return true;
}
