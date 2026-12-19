/* SPDX-License-Identifier: MIT */
/*
 * The content of /base/status and /base/aux_status: 0 is UNKNOWN, nothing unset reads as healthy, every fault group 18001.. code is produced by its condition, the
 * pacing (10 Hz, 5 Hz) and the sequence (+1 per message, wrap), the stopped rule (both wheels below 1 r/min for 500 ms), the lift permit placeholders.
 */
#include "test_harness.h"

#include "oamr/base_status.h"

#include <string.h>

#define MS 1000u

static oamr_base_obs_t healthy(void) {
  oamr_base_obs_t o;
  (void)memset(&o, 0, sizeof(o));
  o.now_us = 5000u * MS;
  o.boot_id = 0x1234u;
  o.sup_state = OAMR_MOTION_DISABLED;
  o.stop_cause = OAMR_STOP_BOOT;
  o.drive_configured = true;
  o.zlac_hb_alive = true;
  o.bus_ok = true;
  o.feedback_valid = true;
  o.feedback_age_ms = 12u;
  o.host_alive = true;
  o.cmd_fresh = true;
  o.y32 = (uint8_t)OAMR_Y32_STATE_CLOSED;
  o.speed_limit_mps = 0.3f;
  o.reset_cause = 1u;
  o.reset_flags_raw = 0x00020000u;
  return o;
}

static int has_fault(const oamr_base_status_t *s, uint16_t code) {
  uint32_t i;
  for (i = 0u; i < s->n_faults; ++i) {
    if (s->faults[i].code == code) {
      return 1;
    }
  }
  return 0;
}

static void test_a_healthy_disabled_controller_is_ready_locked_and_unknown_where_it_does_not_know(void) {
  oamr_base_status_ctx_t ctx;
  oamr_base_status_t s;
  oamr_base_obs_t o = healthy();

  (void)memset(&s, 0, sizeof(s));
  s.sequence = 7u;
  oamr_base_status_ctx_init(&ctx);
  oamr_base_status_fill(&ctx, &o, &s);
  CHECK(s.contract_version == 1u && s.boot_id == 0x1234u && s.sequence == 7u && s.monotonic_us == 5000u * MS);
  CHECK(s.n_faults == 0u && !s.fault_list_overflow && s.reason_mask == 0u && s.first_reason == 0u);
  CHECK(s.state == OAMR_STATE_READY);
  CHECK(s.operating_state == OAMR_OPERATING_STATE_LOCKED);
  CHECK(s.command_acceptance == OAMR_COMMAND_ACCEPTANCE_REJECTING);
  CHECK(s.readiness == 0u && s.ui_stop_active == 0u && s.host_stop_active == 0u); /* E-01 latches: not implemented, UNKNOWN */
  CHECK(s.base_estop_pressed == 0u && s.reset_pressed == 0u && s.charger_fault == 0u && s.charge_inhibit_active == 0u);
  CHECK(s.recovery == 0u);
  CHECK(s.host_link == OAMR_HOST_LINK_OK);
  CHECK(s.safety_ok == OAMR_OBS_YES && s.safety_diagnosis == 0u);
  CHECK(s.applied_command_state == 0u && s.applied_linear_x_mps == 0.0f);
  CHECK(s.n_subsystems == 2u && s.subsystems[0].subsystem == OAMR_SUBSYSTEM_MOTOR_DRIVER && s.subsystems[0].state == OAMR_SUBSYSTEM_STATE_OK);
  CHECK(s.subsystems[1].subsystem == OAMR_SUBSYSTEM_ENCODERS && s.subsystems[1].state == OAMR_SUBSYSTEM_STATE_OK && s.subsystems[1].data_age_ms == 12u);
  CHECK(s.n_constraints == 1u && s.constraints[0].type == OAMR_CONSTRAINT_SPEED_LIMIT && s.constraints[0].value == 0.3f);
  CHECK(s.reset_cause == 1u && s.reset_flags_raw == 0x00020000u);
}

static void test_before_the_drive_is_configured_nothing_reads_ready(void) {
  oamr_base_status_ctx_t ctx;
  oamr_base_status_t s;
  oamr_base_obs_t o = healthy();

  (void)memset(&s, 0, sizeof(s));
  oamr_base_status_ctx_init(&ctx);
  o.drive_configured = false;
  o.zlac_hb_alive = false;
  o.feedback_valid = false;
  o.y32 = (uint8_t)OAMR_Y32_STATE_UNKNOWN;
  oamr_base_status_fill(&ctx, &o, &s);
  CHECK(s.state == OAMR_STATE_FAULTED); /* Y32 unknown is a fault of the input, never ready */
  CHECK(has_fault(&s, OAMR_FAULT_SAFETY_INPUT_UNKNOWN) && s.safety_ok == OAMR_OBS_UNKNOWN && s.safety_diagnosis == OAMR_FAULT_SAFETY_INPUT_UNKNOWN);
  CHECK(!has_fault(&s, OAMR_FAULT_DRIVER_COMM_LOST)); /* a drive that has not been configured yet is not a lost drive */
  CHECK(s.subsystems[0].state == 0u && s.subsystems[1].state == 0u);
  o.y32 = (uint8_t)OAMR_Y32_STATE_CLOSED;
  oamr_base_status_fill(&ctx, &o, &s);
  CHECK(s.state == OAMR_STATE_INITIALIZING && s.n_faults == 0u);
}

static void test_every_fault_has_its_code_reason_and_lifecycle(void) {
  oamr_base_status_ctx_t ctx;
  oamr_base_status_t s;
  oamr_base_obs_t o;

  oamr_base_status_ctx_init(&ctx);
  (void)memset(&s, 0, sizeof(s));

  o = healthy();
  o.y32 = (uint8_t)OAMR_Y32_STATE_OPEN;
  oamr_base_status_fill(&ctx, &o, &s);
  CHECK(has_fault(&s, OAMR_FAULT_PNOZ_DIAGNOSTIC_NOT_ENABLED) && (s.reason_mask & OAMR_REASON_PNOZ_DIAGNOSTIC_NOT_ENABLED) != 0u);
  CHECK(s.safety_ok == OAMR_OBS_NO && s.safety_diagnosis == OAMR_FAULT_PNOZ_DIAGNOSTIC_NOT_ENABLED);
  CHECK(s.faults[0].severity == OAMR_SEVERITY_FAULT && s.faults[0].lifecycle == OAMR_LIFECYCLE_ACTIVE && s.faults[0].inhibits_motion);

  o = healthy();
  o.drive_fault = true;
  oamr_base_status_fill(&ctx, &o, &s);
  CHECK(has_fault(&s, OAMR_FAULT_DRIVER_FAULT) && (s.reason_mask & OAMR_REASON_DRIVE_FAULT) != 0u && s.state == OAMR_STATE_FAULTED);
  CHECK(s.faults[0].lifecycle == OAMR_LIFECYCLE_LATCHED && s.faults[0].recovery_required == OAMR_OBS_YES);
  CHECK(s.subsystems[0].state == OAMR_SUBSYSTEM_STATE_DEGRADED && s.subsystems[0].fault_code == OAMR_FAULT_DRIVER_FAULT);

  o = healthy();
  o.config_fault = true;
  oamr_base_status_fill(&ctx, &o, &s);
  CHECK(has_fault(&s, OAMR_FAULT_DRIVE_CONFIG_MISMATCH) && (s.reason_mask & OAMR_REASON_DRIVE_CONFIG) != 0u);

  o = healthy();
  o.zlac_hb_alive = false;
  oamr_base_status_fill(&ctx, &o, &s);
  CHECK(has_fault(&s, OAMR_FAULT_DRIVER_COMM_LOST) && (s.reason_mask & OAMR_REASON_DRIVE_COMMS) != 0u && s.subsystems[0].state == OAMR_SUBSYSTEM_STATE_STALE);

  o = healthy();
  o.feedback_valid = false;
  oamr_base_status_fill(&ctx, &o, &s);
  CHECK(has_fault(&s, OAMR_FAULT_DRIVER_FEEDBACK_INVALID) && s.subsystems[1].state == OAMR_SUBSYSTEM_STATE_STALE && s.subsystems[1].data_age_ms == 0u);

  o = healthy();
  o.host_alive = false;
  o.stop_cause = OAMR_STOP_HOST_HEARTBEAT;
  oamr_base_status_fill(&ctx, &o, &s);
  CHECK(has_fault(&s, OAMR_FAULT_BASE_HOST_LINK_LOST) && s.host_link == OAMR_HOST_LINK_LOST && (s.reason_mask & OAMR_REASON_COMMS_LOST) != 0u);
  CHECK(s.state == OAMR_STATE_DEGRADED);

  o = healthy();
  o.cmd_fresh = false;
  o.stop_cause = OAMR_STOP_CMD_VEL_STALE;
  oamr_base_status_fill(&ctx, &o, &s);
  CHECK(has_fault(&s, OAMR_FAULT_BASE_COMMAND_TIMEOUT) && s.faults[0].lifecycle == OAMR_LIFECYCLE_ACTIVE && s.faults[0].recovery_required == OAMR_OBS_NO);
  o.cmd_fresh = true; /* non-latching: the next fresh command clears it */
  oamr_base_status_fill(&ctx, &o, &s);
  CHECK(!has_fault(&s, OAMR_FAULT_BASE_COMMAND_TIMEOUT));
}

static void test_the_lists_are_bounded_by_the_message(void) {
  oamr_base_status_t s;

  CHECK(OAMR_BASE_FAULT_MAX == 16u && OAMR_BASE_SUBSYSTEM_MAX == 16u && OAMR_BASE_CONSTRAINT_MAX == 8u);
  CHECK(sizeof(s.faults) / sizeof(s.faults[0]) == OAMR_BASE_FAULT_MAX);
  CHECK(sizeof(s.subsystems) / sizeof(s.subsystems[0]) == OAMR_BASE_SUBSYSTEM_MAX);
  CHECK(sizeof(s.constraints) / sizeof(s.constraints[0]) == OAMR_BASE_CONSTRAINT_MAX);
}

static void test_the_state_follows_the_supervisor_and_the_applied_command(void) {
  oamr_base_status_ctx_t ctx;
  oamr_base_status_t s;
  oamr_base_obs_t o = healthy();

  oamr_base_status_ctx_init(&ctx);
  (void)memset(&s, 0, sizeof(s));
  o.sup_state = OAMR_MOTION_ENABLED;
  o.stop_cause = OAMR_STOP_NONE;
  o.applied_valid = true;
  o.applied_linear_mps = 0.2f;
  o.applied_angular_rps = -0.1f;
  oamr_base_status_fill(&ctx, &o, &s);
  CHECK(s.operating_state == OAMR_OPERATING_STATE_RUN && s.command_acceptance == OAMR_COMMAND_ACCEPTANCE_ACCEPTING && s.recovery == OAMR_RECOVERY_NOT_REQUIRED);
  CHECK(s.applied_command_state == OAMR_APPLIED_COMMAND_OK && s.applied_linear_x_mps == 0.2f && s.applied_angular_z_radps == -0.1f);
  o.cmd_fresh = false;
  oamr_base_status_fill(&ctx, &o, &s);
  CHECK(s.applied_command_state == OAMR_APPLIED_COMMAND_TIMEOUT);
  o.sup_state = OAMR_MOTION_STOPPING;
  o.stop_cause = OAMR_STOP_CMD_VEL_STALE;
  oamr_base_status_fill(&ctx, &o, &s);
  CHECK(s.operating_state == OAMR_OPERATING_STATE_LOCKED && s.applied_command_state == OAMR_APPLIED_COMMAND_TIMEOUT);
  o.sup_state = OAMR_MOTION_DISABLED;
  o.stop_cause = OAMR_STOP_Y32;
  oamr_base_status_fill(&ctx, &o, &s);
  CHECK(s.applied_command_state == OAMR_APPLIED_COMMAND_INHIBITED && s.applied_linear_x_mps == 0.0f && s.recovery == OAMR_RECOVERY_REQUIRED);
  CHECK(s.command_acceptance == OAMR_COMMAND_ACCEPTANCE_REJECTING);
}

static void test_the_first_reason_is_kept_until_the_drive_runs_again(void) {
  oamr_base_status_ctx_t ctx;
  oamr_base_status_t s;
  oamr_base_obs_t o = healthy();

  oamr_base_status_ctx_init(&ctx);
  (void)memset(&s, 0, sizeof(s));
  o.drive_fault = true;
  oamr_base_status_fill(&ctx, &o, &s);
  CHECK(s.first_reason == OAMR_FAULT_DRIVER_FAULT);
  o.y32 = (uint8_t)OAMR_Y32_STATE_OPEN; /* a second fault does not replace the first reason */
  oamr_base_status_fill(&ctx, &o, &s);
  CHECK(s.first_reason == OAMR_FAULT_DRIVER_FAULT && s.n_faults == 2u);
  o = healthy();
  oamr_base_status_fill(&ctx, &o, &s);
  CHECK(s.first_reason == OAMR_FAULT_DRIVER_FAULT); /* the cause is gone, the episode is not over until RUN */
  o.sup_state = OAMR_MOTION_ENABLED;
  oamr_base_status_fill(&ctx, &o, &s);
  CHECK(s.first_reason == 0u);
}

static void test_the_aux_status_has_the_lift_permit_as_unknown_placeholders(void) {
  oamr_base_aux_t a;
  oamr_base_obs_t o = healthy();

  (void)memset(&a, 0, sizeof(a));
  a.sequence = 3u;
  oamr_base_aux_fill(&o, &a);
  CHECK(a.contract_version == 1u && a.boot_id == 0x1234u && a.sequence == 3u && a.monotonic_us == 5000u * MS);
  CHECK(a.lift_permit == OAMR_OBS_UNKNOWN && a.lift_permit_reason_code == 1u && a.lift_permit_max_age_ms == 0u);
}

/* Lane H (integration step 2): with a permit producer (a max age that is not 0) the aux status carries its report; the contract's invalid 0 age is never
 * published with a producer, and the placeholder stays when there is none. */
static void test_the_aux_status_carries_the_permit_producers_report(void) {
  oamr_base_aux_t a;
  oamr_base_obs_t o = healthy();

  (void)memset(&a, 0, sizeof(a));
  o.lift_permit = OAMR_OBS_YES;
  o.lift_permit_reason_code = 0u;
  o.lift_permit_max_age_ms = 400u;
  oamr_base_aux_fill(&o, &a);
  CHECK(a.lift_permit == OAMR_OBS_YES && a.lift_permit_reason_code == 0u && a.lift_permit_max_age_ms == 400u);
  o.lift_permit = OAMR_OBS_NO;
  o.lift_permit_reason_code = 5u;
  oamr_base_aux_fill(&o, &a);
  CHECK(a.lift_permit == OAMR_OBS_NO && a.lift_permit_reason_code == 5u && a.lift_permit_max_age_ms == 400u);
  o.lift_permit = OAMR_OBS_UNKNOWN; /* a producer that does not know yet: UNKNOWN with its reason, and an age bound that is not 0 */
  o.lift_permit_reason_code = 1u;
  oamr_base_aux_fill(&o, &a);
  CHECK(a.lift_permit == OAMR_OBS_UNKNOWN && a.lift_permit_reason_code == 1u && a.lift_permit_max_age_ms == 400u);
  o.lift_permit_max_age_ms = 0u; /* no producer: the placeholder, whatever else the observation says */
  o.lift_permit = OAMR_OBS_YES;
  o.lift_permit_reason_code = 0u;
  oamr_base_aux_fill(&o, &a);
  CHECK(a.lift_permit == OAMR_OBS_UNKNOWN && a.lift_permit_reason_code == 1u && a.lift_permit_max_age_ms == 0u);
}

static void test_the_pacer_gives_10_hz_and_5_hz_with_a_sequence_that_counts_by_one(void) {
  oamr_base_pacer_t status;
  oamr_base_pacer_t aux;
  uint32_t seq = 0u;
  uint32_t n_status = 0u;
  uint32_t n_aux = 0u;
  uint64_t t;

  oamr_base_pacer_init(&status, 100u * MS);
  oamr_base_pacer_init(&aux, 200u * MS);
  for (t = 1000u; t <= 3000u * MS; t += 500u) { /* a pass every 0.5 ms for 3 s */
    if (oamr_base_pacer_due(&status, t, &seq)) {
      n_status++;
      CHECK(seq == n_status);
    }
    if (oamr_base_pacer_due(&aux, t, &seq)) {
      n_aux++;
      CHECK(seq == n_aux);
    }
  }
  CHECK(n_status >= 29u && n_status <= 31u);
  CHECK(n_aux >= 14u && n_aux <= 16u);
}

static void test_the_pacer_survives_a_long_gap_a_wrap_and_a_clock_that_goes_back(void) {
  oamr_base_pacer_t p;
  uint32_t seq = 0u;

  oamr_base_pacer_init(&p, 100u * MS);
  CHECK(oamr_base_pacer_due(&p, 1000u * MS, &seq) && seq == 1u);
  CHECK(!oamr_base_pacer_due(&p, 1050u * MS, &seq));
  CHECK(oamr_base_pacer_due(&p, 1100u * MS, &seq) && seq == 2u);
  CHECK(oamr_base_pacer_due(&p, 5000u * MS, &seq) && seq == 3u); /* a gap of 4 s: one message, no burst of 40 */
  CHECK(!oamr_base_pacer_due(&p, 5010u * MS, &seq));
  CHECK(oamr_base_pacer_due(&p, 100u * MS, &seq) && seq == 4u); /* the clock went back: start again, still +1 */
  p.sequence = 0xFFFFFFFFu;
  CHECK(oamr_base_pacer_due(&p, 300u * MS, &seq) && seq == 0u); /* wraps */
  CHECK(!oamr_base_pacer_due(NULL, 0u, &seq));
}

static void test_the_first_sample_at_time_zero_starts_the_hold(void) {
  oamr_base_stopped_t s;

  oamr_base_stopped_init(&s, 1.0f, 500u * MS);
  CHECK(oamr_base_stopped_obs(&s) == OAMR_OBS_UNKNOWN); /* boot */
  CHECK(!oamr_base_stopped_update(&s, 0u, true, 0.0f, 0.0f)); /* the first valid sample at now_us == 0 starts the hold, it does not satisfy it */
  CHECK(oamr_base_stopped_obs(&s) == OAMR_OBS_NO);
  CHECK(!oamr_base_stopped_update(&s, 1u, true, 0.0f, 0.0f));
  CHECK(!oamr_base_stopped_update(&s, 499u * MS, true, 0.0f, 0.0f));
  CHECK(oamr_base_stopped_obs(&s) == OAMR_OBS_NO);
  CHECK(oamr_base_stopped_update(&s, 500u * MS, true, 0.0f, 0.0f)); /* exactly the hold since the start at zero */
  CHECK(oamr_base_stopped_obs(&s) == OAMR_OBS_YES);
  /* A start at 1 us (the old sentinel) gives the same answer one microsecond later. */
  oamr_base_stopped_init(&s, 1.0f, 500u * MS);
  CHECK(!oamr_base_stopped_update(&s, 1u, true, 0.0f, 0.0f));
  CHECK(!oamr_base_stopped_update(&s, 500u * MS, true, 0.0f, 0.0f));
  CHECK(oamr_base_stopped_update(&s, 500u * MS + 1u, true, 0.0f, 0.0f));
}

static void test_the_three_states_of_the_stopped_rule(void) {
  oamr_base_stopped_t s;

  oamr_base_stopped_init(&s, 1.0f, 500u * MS);
  CHECK(oamr_base_stopped_obs(&s) == OAMR_OBS_UNKNOWN);                  /* boot */
  (void)oamr_base_stopped_update(&s, 1000u * MS, false, 0.0f, 0.0f);
  CHECK(oamr_base_stopped_obs(&s) == OAMR_OBS_UNKNOWN);                  /* invalid or stale feedback */
  (void)oamr_base_stopped_update(&s, 1010u * MS, true, 5.0f, 0.0f);
  CHECK(oamr_base_stopped_obs(&s) == OAMR_OBS_NO);                       /* valid but moving */
  (void)oamr_base_stopped_update(&s, 1020u * MS, true, 0.0f, -0.5f);
  CHECK(oamr_base_stopped_obs(&s) == OAMR_OBS_NO);                       /* still qualifying */
  (void)oamr_base_stopped_update(&s, 1520u * MS, true, 0.0f, -0.5f);
  CHECK(oamr_base_stopped_obs(&s) == OAMR_OBS_YES);                      /* both absolute speeds below the threshold for the hold */
  (void)oamr_base_stopped_update(&s, 1530u * MS, true, -1.0f, 0.0f);
  CHECK(oamr_base_stopped_obs(&s) == OAMR_OBS_NO);                       /* the absolute value, and not strictly below */
  (void)oamr_base_stopped_update(&s, 1540u * MS, true, 0.0f, 0.0f);
  (void)oamr_base_stopped_update(&s, 1560u * MS, false, 0.0f, 0.0f);
  CHECK(oamr_base_stopped_obs(&s) == OAMR_OBS_UNKNOWN && !s.stopped);    /* the feedback is lost during the hold: the hold starts again */
  (void)oamr_base_stopped_update(&s, 1570u * MS, true, 0.0f, 0.0f);
  CHECK(!oamr_base_stopped_update(&s, 2060u * MS, true, 0.0f, 0.0f));    /* 490 ms since the new start */
  CHECK(oamr_base_stopped_update(&s, 2070u * MS, true, 0.0f, 0.0f));
  (void)oamr_base_stopped_update(&s, 10u * MS, true, 0.0f, 0.0f);        /* the clock went back */
  CHECK(oamr_base_stopped_obs(&s) == OAMR_OBS_UNKNOWN);
}

static void test_a_clock_discontinuity_makes_the_stopped_state_unknown(void) {
  oamr_base_stopped_t s;

  oamr_base_stopped_init(&s, 1.0f, 500u * MS);
  (void)oamr_base_stopped_update(&s, 1000u * MS, true, 0.0f, 0.0f);
  CHECK(oamr_base_stopped_update(&s, 1600u * MS, true, 0.0f, 0.0f));
  oamr_base_stopped_reset(&s);
  CHECK(oamr_base_stopped_obs(&s) == OAMR_OBS_UNKNOWN && !s.stopped);
  CHECK(!oamr_base_stopped_update(&s, 1610u * MS, true, 0.0f, 0.0f)); /* the hold starts again from the first sample after it */
  CHECK(!oamr_base_stopped_update(&s, 2100u * MS, true, 0.0f, 0.0f));
  CHECK(oamr_base_stopped_update(&s, 2110u * MS, true, 0.0f, 0.0f));
  oamr_base_stopped_reset(NULL);
}

static void test_stopped_needs_both_wheels_below_the_threshold_for_the_whole_time(void) {
  oamr_base_stopped_t s;

  oamr_base_stopped_init(&s, 1.0f, 500u * MS);
  CHECK(!oamr_base_stopped_update(&s, 1000u * MS, true, 0.2f, -0.3f)); /* just began */
  CHECK(!oamr_base_stopped_update(&s, 1499u * MS, true, 0.2f, -0.3f));
  CHECK(oamr_base_stopped_update(&s, 1500u * MS, true, 0.2f, -0.3f));
  CHECK(!oamr_base_stopped_update(&s, 1510u * MS, true, 1.0f, 0.0f)); /* 1 r/min is not below */
  CHECK(!oamr_base_stopped_update(&s, 2000u * MS, true, 0.0f, 0.0f)); /* the time starts again */
  CHECK(oamr_base_stopped_update(&s, 2500u * MS, true, 0.0f, 0.0f));
  CHECK(!oamr_base_stopped_update(&s, 2600u * MS, false, 0.0f, 0.0f)); /* invalid feedback is not stopped */
  CHECK(!oamr_base_stopped_update(&s, 3200u * MS, true, 0.0f, 5.0f)); /* one wheel moving */
  CHECK(!oamr_base_stopped_update(&s, 3300u * MS, true, 0.0f, 0.0f));
  CHECK(!oamr_base_stopped_update(&s, 100u * MS, true, 0.0f, 0.0f)); /* the clock went back */
  CHECK(!oamr_base_stopped_update(NULL, 0u, true, 0.0f, 0.0f));
  CHECK(oamr_base_stopped_obs(NULL) == OAMR_OBS_UNKNOWN);
}

static void test_the_boot_identity_is_a_hash_at_power_up_and_one_more_at_a_warm_reset(void) {
  oamr_boot_id_state_t st;
  const uint32_t ram[8] = {1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u};
  const uint32_t ram2[8] = {1u, 2u, 3u, 4u, 5u, 6u, 7u, 9u};
  const uint32_t uid[3] = {0x11111111u, 0x22222222u, 0x33333333u};
  uint32_t a;
  uint32_t b;
  uint32_t c;

  (void)memset(&st, 0, sizeof(st));
  a = oamr_boot_id_next(&st, ram, uid, 0x00020000u);
  CHECK(a != 0u);
  b = oamr_boot_id_next(&st, ram, uid, 0x00040000u); /* the state is valid: a warm reset, +1 whatever the rest says */
  CHECK(b == a + 1u);
  c = oamr_boot_id_next(&st, ram2, uid, 0u);
  CHECK(c == b + 1u);
  /* A power-up with other SRAM contents, the same device: another identity (probability); the same inputs: the same (a hash). */
  (void)memset(&st, 0, sizeof(st));
  CHECK(oamr_boot_id_next(&st, ram2, uid, 0x00020000u) != a);
  (void)memset(&st, 0, sizeof(st));
  CHECK(oamr_boot_id_next(&st, ram, uid, 0x00020000u) == a);
  /* A damaged state is a power-up, not a warm reset. */
  st.check = 0u;
  CHECK(oamr_boot_id_next(&st, ram, uid, 0x00020000u) == a);
  /* Never 0, also when the counter wraps. */
  st.magic = 0xB007ED01u;
  st.counter = 0xFFFFFFFFu;
  st.check = ~st.counter;
  CHECK(oamr_boot_id_next(&st, ram, uid, 0u) == 1u);
  CHECK(oamr_boot_id_next(NULL, ram, uid, 0u) == 0u);
}

int main(void) {
  RUN(test_a_healthy_disabled_controller_is_ready_locked_and_unknown_where_it_does_not_know);
  RUN(test_before_the_drive_is_configured_nothing_reads_ready);
  RUN(test_every_fault_has_its_code_reason_and_lifecycle);
  RUN(test_the_lists_are_bounded_by_the_message);
  RUN(test_the_state_follows_the_supervisor_and_the_applied_command);
  RUN(test_the_first_reason_is_kept_until_the_drive_runs_again);
  RUN(test_the_aux_status_has_the_lift_permit_as_unknown_placeholders);
  RUN(test_the_aux_status_carries_the_permit_producers_report);
  RUN(test_the_pacer_gives_10_hz_and_5_hz_with_a_sequence_that_counts_by_one);
  RUN(test_the_pacer_survives_a_long_gap_a_wrap_and_a_clock_that_goes_back);
  RUN(test_the_first_sample_at_time_zero_starts_the_hold);
  RUN(test_the_three_states_of_the_stopped_rule);
  RUN(test_a_clock_discontinuity_makes_the_stopped_state_unknown);
  RUN(test_stopped_needs_both_wheels_below_the_threshold_for_the_whole_time);
  RUN(test_the_boot_identity_is_a_hash_at_power_up_and_one_more_at_a_warm_reset);
  return TEST_END();
}
