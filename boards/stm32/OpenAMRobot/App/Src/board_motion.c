/* SPDX-License-Identifier: MIT */
#include "board_clock.h"
#include "board_motion.h"

#include "board_base_status.h"
#include "board_bms.h"
#include "board_can.h"
#include "board_drive.h"
#include "board_drive_cfg.h"
#include "board_host_if.h"
#include "board_io.h"
#include "board_lift.h"
#include "oamr/drive_safety_hooks.h"
#include "oamr/lift_blocking.h"
#include "main.h"
#include "oamr_drive_config.h"

#include <math.h>
#include <string.h>

volatile uint32_t board_motion_record[BOARD_MOTION_REC_WORDS];
volatile uint32_t board_motion_permit_deny_mask;

void board_motion_permit_deny(uint32_t source_bits, bool deny)
{
  if (deny)
  {
    board_motion_permit_deny_mask |= source_bits;
  }
  else
  {
    board_motion_permit_deny_mask &= ~source_bits;
  }
}

static oamr_drive_control_t control;
static oamr_motion_t sup;

/* The view for the lift permit, written at the end of the supervisor's tick of each pass (board_motion_lift_view). */
static struct
{
  bool read_ok;
  bool latched;
  bool drive_fault;
  bool host_alive;
  bool seen;
  uint64_t at_us;
} lift_view;

_Static_assert(OAMR_LIFT_DRIVE_FAULT_INHIBIT_BIT == OAMR_DRIVE_INHIBIT_FAULT, "oamr/lift_blocking.h names the fault inhibit bit of the drive safety hooks");
static oamr_host_observer_t observer;
static oamr_host_if_t last_snapshot;
static uint64_t last_control_us;
static oamr_motion_state_t last_state;
static uint32_t last_epoch;
static uint32_t last_cw_request; /* the identity of the request that the last accepted controlword created */
static oamr_stop_cause_t first_cause;
static uint32_t request_state_calls;
static uint32_t fault_reports;
static uint32_t cw_refused;
static uint32_t targets_blocked;
static uint32_t zero_sent;
static uint32_t rpdo_held;
static uint64_t current_us;

static const oamr_twist_t zero_twist = {0.0f, 0.0f};
static oamr_base_obs_t last_obs;

/* ---- the hooks of the drive path (lane H): the supervisor decides, the drive control asks --------------------------------------------- */

static oamr_drive_permit_t hook_permit(void *ctx, const oamr_drive_safety_view_t *view)
{
  (void)ctx;
  /* Lane H, Phase 3, the base motion interlock: a wheel command also needs fresh ArmStatus that says both arms are STOWED and idle (missing or stale
   * denies; the bench profile "no arms fitted" skips this check only). The supervisor is asked first: the interlock is checked, and counted, only when
   * the supervisor would pass targets. A denial here zeroes the targets of this tick; it is not a stop of the supervisor (docs/safety/h723-lift-permit.md). */
  return (oamr_motion_permit(&sup) && board_lift_wheel_command_allowed(view->now_us)) ? OAMR_DRIVE_PERMIT_GRANTED : OAMR_DRIVE_PERMIT_DENIED;
}

static bool hook_command_fresh(void *ctx, uint64_t command_us, uint64_t now_us)
{
  (void)ctx;
  if (oamr_motion_force_zero_command(&sup))
  {
    return true; /* the controlled stop feeds its own zero command */
  }
  return oamr_host_command_fresh(&observer, command_us, now_us);
}

static void hook_report_fault(void *ctx, const oamr_drive_fault_report_t *report)
{
  oamr_stop_cause_t cause;

  (void)ctx;
  fault_reports++;
  switch (report->kind)
  {
  case OAMR_DRIVE_FAULT_HEARTBEAT_LOST:
    cause = OAMR_STOP_ZLAC_HEARTBEAT;
    break;
  case OAMR_DRIVE_FAULT_BUS_OFF:
  case OAMR_DRIVE_FAULT_BUS_RECOVERED:
    cause = OAMR_STOP_BUS;
    break;
  case OAMR_DRIVE_FAULT_READBACK:
    cause = OAMR_STOP_READBACK;
    break;
  case OAMR_DRIVE_FAULT_FEEDBACK_LOST:
    cause = OAMR_STOP_FEEDBACK;
    break;
  case OAMR_DRIVE_FAULT_EMCY:
  case OAMR_DRIVE_FAULT_STATUSWORD:
  case OAMR_DRIVE_FAULT_DRIVE_RESTART:
  default:
    cause = OAMR_STOP_DRIVE_FAULT;
    break;
  }
  oamr_motion_report(&sup, cause);
}

static void hook_request_state(void *ctx, oamr_drive_state_request_t request)
{
  (void)ctx;
  (void)request;
  request_state_calls++; /* the supervisor owns the controlword: this is a counter, not an action */
}

static const oamr_drive_safety_hooks_t hooks = {NULL, hook_permit, hook_command_fresh, hook_report_fault, hook_request_state};

/* ---- the supervisor's ops ------------------------------------------------------------------------------------------------------------ */

static bool ops_send_controlword(void *ctx, uint16_t controlword)
{
  oamr_co_frame_t frame;

  (void)ctx;
  if (!board_drive_controlword_frame(&frame, OAMR_ZLAC_NODE_ID, controlword))
  {
    cw_refused++;
    return false;
  }
  return board_can1_send_ex(&frame, &last_cw_request);
}

static uint32_t ops_last_controlword_request(void *ctx)
{
  (void)ctx;
  return last_cw_request;
}

static oamr_motion_tx_t ops_controlword_tx(void *ctx, uint32_t request, uint64_t *tx_us)
{
  (void)ctx;
  switch (board_can1_tx_outcome(request, tx_us))
  {
  case BOARD_CAN1_TX_DONE:
    return OAMR_MOTION_TX_DONE;
  case BOARD_CAN1_TX_PENDING:
    return OAMR_MOTION_TX_PENDING;
  case BOARD_CAN1_TX_LOST:
  default:
    return OAMR_MOTION_TX_LOST;
  }
}

static uint64_t ops_last_accept_us(void *ctx)
{
  (void)ctx;
  return board_can1_last_accept_us();
}

static bool ops_send_zero_targets(void *ctx)
{
  const oamr_wheel_speeds_t zero = {0.0f, 0.0f};
  bool accepted;

  (void)ctx;
  board_can1_mark_stop_zero(true); /* the frame that the backend sends now is the zero of a stop */
  accepted = (control.backend.ops->set_wheel_velocities(control.backend.ctx, &zero, current_us) == OAMR_STATUS_OK);
  board_can1_mark_stop_zero(false);
  if (accepted)
  {
    zero_sent++;
  }
  return accepted;
}

/* ---- configuration -------------------------------------------------------------------------------------------------------------------- */

static void build_control_config(oamr_drive_control_config_t *c)
{
  (void)memset(c, 0, sizeof(*c));
  c->configured_profile = OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN;
  c->geometry.wheel_radius_m = (float)OAMR_WHEEL_RADIUS_UM_VALUE * 1.0e-6f;
  c->geometry.track_m = (float)OAMR_TRACK_UM_VALUE * 1.0e-6f;
  c->limits.max_linear_mps = (float)OAMR_MAX_LINEAR_MMPS_VALUE * 1.0e-3f;
  c->limits.max_angular_rps = (float)OAMR_MAX_ANGULAR_MRPS_VALUE * 1.0e-3f;
  c->limits.max_wheel_rim_mps = c->limits.max_linear_mps; /* the rim of a wheel never goes faster than the body is allowed to */
  c->limits.linear_accel_mps2 = (float)OAMR_LINEAR_ACCEL_MMPS2_VALUE * 1.0e-3f;
  c->limits.linear_decel_mps2 = (float)OAMR_LINEAR_DECEL_MMPS2_VALUE * 1.0e-3f;
  c->limits.angular_accel_rps2 = (float)OAMR_ANGULAR_ACCEL_MRPS2_VALUE * 1.0e-3f;
  c->limits.angular_decel_rps2 = (float)OAMR_ANGULAR_DECEL_MRPS2_VALUE * 1.0e-3f;
  c->odometry.geometry = c->geometry;
  c->odometry.counts_per_rev = (float)OAMR_ENCODER_COUNTS_PER_REV;
  /* A jump between two samples of the position counters is rejected: more than a quarter of a revolution in one feedback period (20 ms) is a
   * speed of 12.5 revolutions a second, 25 times the highest wheel speed. */
  c->odometry.max_delta_counts = OAMR_ENCODER_COUNTS_PER_REV / 4u;
}

oamr_drive_control_t *board_motion_init(uint64_t now_us, oamr_drive_backend_t backend, const void *backend_config)
{
  oamr_drive_control_config_t ccfg;
  oamr_host_observer_config_t ocfg;
  oamr_motion_config_t mcfg;
  oamr_motion_ops_t mops;
  oamr_host_if_t snap;

  build_control_config(&ccfg);
  ocfg.cmd_timeout_us = (uint64_t)OAMR_CMD_VEL_TIMEOUT_MS_VALUE * UINT64_C(1000);
  ocfg.host_hb_timeout_us = (uint64_t)OAMR_HOST_HB_TIMEOUT_MS_VALUE * UINT64_C(1000);
  (void)board_host_if_snapshot(&snap);
  last_snapshot = snap;
  (void)oamr_host_observer_init(&observer, &ocfg, &snap);

  mcfg.enable_step_timeout_us = (uint64_t)OAMR_ENABLE_STEP_TIMEOUT_MS_VALUE * UINT64_C(1000);
  mcfg.ramp_max_us = (uint64_t)OAMR_RAMP_MAX_MS_VALUE * UINT64_C(1000);
  mcfg.disable_retry_us = (uint64_t)OAMR_DISABLE_RETRY_MS_VALUE * UINT64_C(1000);
  mops.send_controlword = ops_send_controlword;
  mops.send_zero_targets = ops_send_zero_targets;
  mops.ctx = NULL;
  mops.last_controlword_request = ops_last_controlword_request;
  mops.controlword_tx = ops_controlword_tx;
  oamr_motion_init(&sup, &mcfg, &mops);
  oamr_motion_set_accept_clock(&sup, ops_last_accept_us); /* the enqueue of a stop frame is the acceptance boundary of the controller */
  first_cause = OAMR_STOP_NONE;
  last_state = OAMR_MOTION_DISABLED;

  current_us = now_us;
  (void)oamr_drive_control_init(&control, OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN, &ccfg, backend, backend_config, &hooks, now_us);
  last_control_us = now_us;
  board_motion_record[BOARD_MOTION_REC_MAGIC] = BOARD_MOTION_RECORD_MAGIC;
  board_motion_record[BOARD_MOTION_REC_VERSION] = BOARD_MOTION_RECORD_VERSION;
  return &control;
}

/* ---- per pass ------------------------------------------------------------------------------------------------------------------------- */

static uint32_t lo(uint64_t v)
{
  return (uint32_t)(v & 0xFFFFFFFFu);
}

static uint32_t hi(uint64_t v)
{
  return (uint32_t)(v >> 32);
}

static uint32_t scaled(double v, double scale)
{
  double x = v * scale;

  if (!(x == x))
  {
    x = 0.0;
  }
  if (x > 2147483000.0)
  {
    x = 2147483000.0;
  }
  if (x < -2147483000.0)
  {
    x = -2147483000.0;
  }
  return (uint32_t)(int32_t)x;
}

static oamr_motion_y32_t y32_from_board(board_y32_contacts_t c)
{
  switch (c)
  {
  case BOARD_Y32_CLOSED:
    return OAMR_Y32_STATE_CLOSED;
  case BOARD_Y32_OPEN:
    return OAMR_Y32_STATE_OPEN;
  case BOARD_Y32_UNKNOWN:
  default:
    return OAMR_Y32_STATE_UNKNOWN;
  }
}

bool board_motion_consume_frame(const oamr_co_frame_t *frame)
{
  /* An SDO answer for 6040h:00: the answer to a controlword of the supervisor (the read-back never reads or writes 6040h). */
  if (frame->id == (0x580u + (uint32_t)OAMR_ZLAC_NODE_ID) && frame->dlc == 8u && frame->data[1] == 0x40u && frame->data[2] == 0x60u &&
      frame->data[3] == 0x00u)
  {
    oamr_motion_on_controlword_response(&sup, frame->data[0] == 0x60u);
    return true;
  }
  return false;
}

bool board_motion_targets_permitted(void)
{
  return oamr_motion_permit(&sup);
}

void board_motion_note_blocked_targets(void)
{
  targets_blocked++;
}

void board_motion_note_held_rpdo(void)
{
  rpdo_held++;
}

static void write_record(uint64_t now_us, const oamr_drive_backend_state_t *st, bool host_alive, bool cmd_fresh, oamr_motion_y32_t y32)
{
  volatile uint32_t *r = board_motion_record;
  const oamr_drive_status_t *cs = oamr_drive_control_status(&control);
  oamr_drive_counts_t counts;

  (void)now_us;
  (void)st;
  r[BOARD_MOTION_REC_GENERATION] = r[BOARD_MOTION_REC_GENERATION] + 1U; /* odd: the record is being written, a reader that finds it odd (or changed) takes the words again */
  __DMB();
  r[BOARD_MOTION_REC_SUP_STATE] = (uint32_t)sup.state;
  r[BOARD_MOTION_REC_STOP_CAUSE] = (uint32_t)sup.cause;
  r[BOARD_MOTION_REC_LAST_REJECT] = sup.last_reject;
  r[BOARD_MOTION_REC_ENABLES_ACCEPTED] = sup.enables_accepted;
  r[BOARD_MOTION_REC_ENABLES_REJECTED] = sup.enables_rejected;
  r[BOARD_MOTION_REC_ENABLES_IGNORED] = sup.enables_ignored;
  r[BOARD_MOTION_REC_CONTROLWORDS_SENT] = sup.controlwords_sent;
  r[BOARD_MOTION_REC_LAST_CW] = sup.last_cw;
  r[BOARD_MOTION_REC_DISABLES_REPEATED] = sup.disables_unconfirmed;
  r[BOARD_MOTION_REC_CW_ACKS] = sup.cw_acks;
  r[BOARD_MOTION_REC_CW_ABORTS] = sup.cw_aborts;
  r[BOARD_MOTION_REC_CW_REFUSED] = cw_refused;
  r[BOARD_MOTION_REC_Y32] = (uint32_t)y32;
  r[BOARD_MOTION_REC_HOST_ALIVE] = host_alive ? 1U : 0U;
  r[BOARD_MOTION_REC_CMD_FRESH] = cmd_fresh ? 1U : 0U;
  r[BOARD_MOTION_REC_COMMANDS_SEEN] = observer.commands_seen;
  r[BOARD_MOTION_REC_HEARTBEATS_SEEN] = observer.heartbeats_seen;
  r[BOARD_MOTION_REC_ENABLE_REQUESTS_SEEN] = observer.enable_requests_seen;
  r[BOARD_MOTION_REC_STOP_US_LO] = lo(sup.stop_us);
  r[BOARD_MOTION_REC_STOP_US_HI] = hi(sup.stop_us);
  r[BOARD_MOTION_REC_FIRST_FRAME_US_LO] = lo(sup.first_frame_us);
  r[BOARD_MOTION_REC_FIRST_FRAME_US_HI] = hi(sup.first_frame_us);
  r[BOARD_MOTION_REC_ENABLED_US_LO] = lo(sup.enabled_us);
  r[BOARD_MOTION_REC_ENABLED_US_HI] = hi(sup.enabled_us);
  r[BOARD_MOTION_REC_CONTROL_TICKS] = cs->ticks;
  r[BOARD_MOTION_REC_DISABLED_TICKS] = cs->disabled_ticks;
  r[BOARD_MOTION_REC_INHIBIT] = cs->inhibit;
  r[BOARD_MOTION_REC_PERMIT] = (cs->permit == OAMR_DRIVE_PERMIT_GRANTED) ? 1U : 0U;
  r[BOARD_MOTION_REC_CLAMPED] = cs->clamped;
  r[BOARD_MOTION_REC_COMMANDS_REJECTED] = cs->commands_rejected;
  r[BOARD_MOTION_REC_REQUEST_STATE_CALLS] = request_state_calls;
  r[BOARD_MOTION_REC_FAULT_REPORTS] = fault_reports;
  r[BOARD_MOTION_REC_SENT_LEFT_URADS] = scaled((double)cs->sent.left_rad_s, 1.0e6);
  r[BOARD_MOTION_REC_SENT_RIGHT_URADS] = scaled((double)cs->sent.right_rad_s, 1.0e6);
  r[BOARD_MOTION_REC_MEASURED_V_UMPS] = scaled((double)cs->measured.linear_mps, 1.0e6);
  r[BOARD_MOTION_REC_MEASURED_W_URADPS] = scaled((double)cs->measured.angular_rps, 1.0e6);
  r[BOARD_MOTION_REC_ODOM_VALID] = cs->odometry_valid ? 1U : 0U;
  r[BOARD_MOTION_REC_POSE_X_UM] = scaled(cs->pose.x_m, 1.0e6);
  r[BOARD_MOTION_REC_POSE_Y_UM] = scaled(cs->pose.y_m, 1.0e6);
  r[BOARD_MOTION_REC_POSE_YAW_URAD] = scaled(cs->pose.yaw_rad, 1.0e6);
  r[BOARD_MOTION_REC_DISTANCE_UM] = scaled(cs->pose.distance_m, 1.0e6);
  r[BOARD_MOTION_REC_ODOM_JUMPS] = cs->odometry_jumps;
  if (control.backend.ops->read_odometry_counts(control.backend.ctx, &counts) == OAMR_STATUS_OK && counts.valid)
  {
    r[BOARD_MOTION_REC_LEFT_COUNTS] = (uint32_t)counts.left;
    r[BOARD_MOTION_REC_RIGHT_COUNTS] = (uint32_t)counts.right;
  }
  r[BOARD_MOTION_REC_CONFIG_MISMATCH] = (uint32_t)control.mismatch;
  r[BOARD_MOTION_REC_STOP_FIRST_CAUSE] = (uint32_t)first_cause;
  r[BOARD_MOTION_REC_LIMITED_V_UMPS] = scaled((double)cs->limited.linear_mps, 1.0e6);
  r[BOARD_MOTION_REC_LIMITED_W_URADPS] = scaled((double)cs->limited.angular_rps, 1.0e6);
  r[BOARD_MOTION_REC_RPDO_ZERO_SENT] = zero_sent;
  r[BOARD_MOTION_REC_TARGETS_BLOCKED] = targets_blocked;
  r[BOARD_MOTION_REC_RPDO_HELD] = rpdo_held;
  r[BOARD_MOTION_REC_STOP_TYPE] = (uint32_t)sup.stop_type;
  r[BOARD_MOTION_REC_FAULT_LATCHED] = (sup.fault_latched || sup.fr_pending) ? 1U : 0U;
  r[BOARD_MOTION_REC_FAULT_RESET_REQUESTS] = observer.fault_reset_requests_seen;
  r[BOARD_MOTION_REC_FAULT_RESETS_DONE] = sup.fault_resets_done;
  r[BOARD_MOTION_REC_FAULT_RESETS_REFUSED] = sup.fault_resets_refused;
  r[BOARD_MOTION_REC_LAST_FAULT_RESET_REJECT] = sup.last_fault_reset_reject;
  r[BOARD_MOTION_REC_QUICK_STOPS_SENT] = sup.quick_stops_sent;
  r[BOARD_MOTION_REC_PERMIT_DENY_MASK] = board_motion_permit_deny_mask;
  r[BOARD_MOTION_REC_BATTERY_INHIBIT] = board_bms_motion_inhibit() ? 1U : 0U;
  r[BOARD_MOTION_REC_STANDSTILL] = board_base_stopped() ? 1U : 0U;
  r[BOARD_MOTION_REC_FAULT_RESETS_FAILED] = sup.fault_resets_failed;
  /* The stop in four times, apart: the decision (stop_us), the enqueue (first_frame_us, stop_cw_us), the transmission of THAT request as the controller reported it (stop_tx_us) and the confirmation (the receipt time of the statusword). */
  r[BOARD_MOTION_REC_STOP_BUS_US_LO] = lo(sup.stop_tx_us);
  r[BOARD_MOTION_REC_STOP_BUS_US_HI] = hi(sup.stop_tx_us);
  r[BOARD_MOTION_REC_CONFIRM_US_LO] = lo(sup.confirm_us);
  r[BOARD_MOTION_REC_CONFIRM_US_HI] = hi(sup.confirm_us);
  r[BOARD_MOTION_REC_STOP_EPISODE] = sup.stop_episode;
  r[BOARD_MOTION_REC_STOP_CW_US_LO] = lo(sup.stop_cw_us);
  r[BOARD_MOTION_REC_STOP_CW_US_HI] = hi(sup.stop_cw_us);
  r[BOARD_MOTION_REC_DISABLE_CW_US_LO] = lo(sup.disable_cw_us);
  r[BOARD_MOTION_REC_DISABLE_CW_US_HI] = hi(sup.disable_cw_us);
  r[BOARD_MOTION_REC_DISABLE_BUS_US_LO] = lo(sup.disable_tx_us);
  r[BOARD_MOTION_REC_DISABLE_BUS_US_HI] = hi(sup.disable_tx_us);
  r[BOARD_MOTION_REC_DISABLE_CONFIRM_US_LO] = lo(sup.disable_confirm_us);
  r[BOARD_MOTION_REC_DISABLE_CONFIRM_US_HI] = hi(sup.disable_confirm_us);
  r[BOARD_MOTION_REC_STOP_CONFIRM_BLOCK] = (uint32_t)sup.confirm_block;
  r[BOARD_MOTION_REC_DISABLE_CONFIRM_BLOCK] = (uint32_t)sup.disable_block;
  __DMB();
  r[BOARD_MOTION_REC_GENERATION] = r[BOARD_MOTION_REC_GENERATION] + 1U; /* even: the record is committed */
}

const oamr_base_obs_t *board_motion_obs(void)
{
  return &last_obs;
}

static void observe(uint64_t now_us, const oamr_drive_backend_state_t *st, bool host_alive, bool cmd_fresh, oamr_motion_y32_t y32)
{
  const uint32_t fault = board_drive_fault();
  const bool both = st->left.valid && st->right.valid;
  oamr_base_obs_t *o = &last_obs;

  o->now_us = now_us;
  o->sup_state = sup.state;
  o->stop_cause = sup.cause;
  o->drive_configured = board_drive_configured();
  o->zlac_hb_alive = st->heartbeat_alive;
  o->bus_ok = (st->inhibit & OAMR_DRIVE_INHIBIT_BUS) == 0U;
  o->drive_fault = st->emcy_active || (st->drive_fault_code != 0U);
  o->config_fault = fault == (uint32_t)BOARD_DRIVE_FAULT_SDO_ABORT || fault == (uint32_t)BOARD_DRIVE_FAULT_READBACK_MISMATCH ||
                    fault == (uint32_t)BOARD_DRIVE_FAULT_VERIFY || fault == (uint32_t)BOARD_DRIVE_FAULT_NMT_CONFIRM ||
                    fault == (uint32_t)BOARD_DRIVE_FAULT_STEPS || fault == (uint32_t)BOARD_DRIVE_FAULT_HB_FALLBACK ||
                    fault == (uint32_t)BOARD_DRIVE_FAULT_IDENTITY || fault == (uint32_t)BOARD_DRIVE_FAULT_SIZE_MISMATCH ||
                    fault == (uint32_t)BOARD_DRIVE_FAULT_BACKEND_INIT;
  o->feedback_valid = both;
  o->feedback_age_ms = both ? (uint32_t)(((st->left.age_us > st->right.age_us) ? st->left.age_us : st->right.age_us) / UINT64_C(1000)) : 0U;
  o->left_rpm = st->left.rad_s * (60.0f / 6.2831853f);
  o->right_rpm = st->right.rad_s * (60.0f / 6.2831853f);
  o->host_alive = host_alive;
  o->cmd_fresh = cmd_fresh;
  o->y32 = (uint8_t)y32;
  o->applied_valid = oamr_motion_permit(&sup);
  o->applied_linear_mps = control.previous.linear_mps;
  o->applied_angular_rps = control.previous.angular_rps;
  o->speed_limit_mps = (float)OAMR_MAX_LINEAR_MMPS_VALUE * 1.0e-3f;
}

void board_motion_lift_view(uint64_t now_us, uint64_t max_age_us, board_motion_lift_view_t *out)
{
  const uint64_t age = (now_us > lift_view.at_us) ? (now_us - lift_view.at_us) : 0U; /* the pass may have taken a later clock reading than the caller's */

  out->supervisor_fault_latched = lift_view.latched;
  out->drive_fault = lift_view.drive_fault;
  out->host_alive = lift_view.host_alive;
  out->valid = lift_view.seen && lift_view.read_ok && age <= max_age_us;
}

void board_motion_poll(uint64_t now_us)
{
  oamr_host_if_t snap;
  oamr_host_events_t ev;
  oamr_drive_backend_state_t st;
  oamr_motion_inputs_t in;
  oamr_motion_y32_t y32;
  bool host_alive;
  bool cmd_fresh;
  oamr_status_t read_status;

  current_us = now_us;
  if (board_host_if_snapshot(&snap))
  {
    last_snapshot = snap;
  }
  if (board_clock_epoch() != last_epoch)
  {
    /* A discontinuity of the clock (a disagreement, a step back, the latched failure): the receipt times of the host's heartbeat and command, kept against the old time, prove nothing. */
    last_epoch = board_clock_epoch();
    oamr_host_observer_forget_times(&observer);
    oamr_drive_control_clear_command(&control);
  }
  oamr_host_observer_update(&observer, &last_snapshot, now_us, &ev);
  if (ev.new_command && !oamr_motion_force_zero_command(&sup))
  {
    const oamr_twist_t twist = {ev.linear_mps, ev.angular_rps};

    (void)oamr_drive_control_set_command(&control, &twist, ev.command_us);
  }

  (void)memset(&st, 0, sizeof(st));
  read_status = control.backend.ops->read_state(control.backend.ctx, now_us, &st);
  y32 = y32_from_board(board_io_y32_contacts());
  host_alive = oamr_host_heartbeat_alive(&observer, now_us);
  cmd_fresh = oamr_host_command_fresh(&observer, control.command_us, now_us) && control.have_command;

  (void)memset(&in, 0, sizeof(in));
  in.now_us = now_us;
  in.y32 = y32;
  in.host_alive = host_alive;
  in.cmd_fresh = cmd_fresh;
  in.enable_edge = ev.enable_edge;
  in.fault_reset_edge = ev.fault_reset_edge;
  in.permit_denied = (board_motion_permit_deny_mask != 0U);
  in.battery_inhibit = board_bms_motion_inhibit(); /* FW-6 and the state of the battery: a quick stop, an enable refusal, no restart by itself */
  in.readback_match = (st.readback == OAMR_DRIVE_READBACK_MATCH);
  in.rulings_approved = (OAMR_ZLAC_RULINGS_APPROVED != 0);
  in.zlac_hb_alive = st.heartbeat_alive;
  in.feedback_valid = st.left.valid && st.right.valid;
  in.statusword_valid = st.statusword_valid;
  in.statusword = st.statusword;
  in.statusword_us = st.statusword_us;
  in.drive_session = st.session_generation;
  in.drive_fault = st.emcy_active || (st.drive_fault_code != 0U);
  in.emcy_active = st.emcy_active;
  in.bus_ok = (st.inhibit & OAMR_DRIVE_INHIBIT_BUS) == 0U;
  in.config_ok = (control.config_inhibit == 0U);
  in.drive_configured = board_drive_configured();
  in.wheels_stopped = board_base_stopped(); /* the one base_stopped rule (firmware/base_status), the same value as the status record */
  oamr_motion_tick(&sup, &in);
  if (!oamr_motion_permit(&sup))
  {
    board_can1_cancel_obsolete_targets(); /* a target that was queued before the permit was withdrawn is obsolete: ask the controller to cancel it (finding H2) */
  }

  if (sup.state != last_state)
  {
    if (sup.state == OAMR_MOTION_DISABLING && last_state != OAMR_MOTION_DISABLING)
    {
      if (first_cause == OAMR_STOP_NONE)
      {
        first_cause = sup.cause;
      }
      if (!oamr_motion_force_zero_command(&sup))
      {
        oamr_drive_control_clear_command(&control); /* a command from before the stop is not used after the next enable */
      }
    }
    last_state = sup.state;
  }
  if (oamr_motion_force_zero_command(&sup))
  {
    (void)oamr_drive_control_set_command(&control, &zero_twist, now_us); /* the controlled stop: the rate limiter ramps down */
  }

  if (now_us - last_control_us >= (uint64_t)OAMR_CONTROL_PERIOD_MS_VALUE * UINT64_C(1000))
  {
    last_control_us = now_us;
    (void)oamr_drive_control_tick(&control, now_us);
  }
  observe(now_us, &st, host_alive, cmd_fresh, y32);
  write_record(now_us, &st, host_alive, cmd_fresh, y32);
  /* The view for the lift permit is published AFTER the record of this pass is committed (the generation word of the record, version 2), from the same state: the latch it
   * says is the word BOARD_MOTION_REC_FAULT_LATCHED of that record, and a reader of the view never sees a pass that the record does not show yet. */
  lift_view.read_ok = (read_status == OAMR_STATUS_OK);
  lift_view.latched = sup.fault_latched || sup.fr_pending;
  lift_view.drive_fault = oamr_lift_drive_fault_evidence(st.inhibit, (uint32_t)st.drive_fault_code);
  lift_view.host_alive = host_alive; /* the 500 ms host heartbeat observer of this pass (the same predicate as BOARD_MOTION_REC_HOST_ALIVE), not /cmd_vel and not the UI heartbeat */
  lift_view.at_us = now_us;
  lift_view.seen = true;
}
