/* SPDX-License-Identifier: MIT */
#ifndef OAMR_ZD_PWM_ENCODER_BACKEND_H
#define OAMR_ZD_PWM_ENCODER_BACKEND_H

/*
 * Option B drive backend (profile zd_pwm_encoder): two ZBLD.C20-120L2R
 * brushless drivers commanded by a speed input (PWM duty) and FWD/REV
 * direction inputs, two AS5040 encoders read as A/B quadrature through two
 * timers. The H723 closes the wheel-speed loop at 50 Hz; the ZBLD does the
 * commutation.
 *
 * Per control tick the drive core calls poll() (read both counters, update
 * position and measured speed), read_state(), then set_wheel_velocities()
 * (per-wheel controller, then the output adapter).
 *
 * What this backend does not decide (firmware owner):
 *   - whether outputs are enabled: the adapter starts disabled and stays so
 *     until oamr_zd_backend_enable_outputs(true) is called by the owner's
 *     permit provider (enable boundary, drive_safety_hooks.h);
 *   - the reaction to a stale command: the drive core asks
 *     hooks->command_fresh(); the 200 ms baseline of the legacy firmware is
 *     kept as config.command_timeout_us and reported, and
 *     oamr_zd_command_fresh() gives the exact boundary for a provider that
 *     chooses to use it;
 *   - braking: Option B has no spring-applied brake; zero command means
 *     zero duty and direction NONE (the ZBLD coasts), as in the legacy
 *     firmware. This is not a stop function.
 *
 * Not applicable to this profile and reported as such in read_state():
 * there are no drive configuration objects (readback MATCH with nothing
 * compared, readback_first_index 0) and no heartbeat (heartbeat_class 0,
 * heartbeat_alive false, nmt_state 0xFF).
 */

#include "oamr/drive_backend.h"
#include "oamr/zd_output.h"
#include "oamr/zd_quadrature.h"
#include "oamr/zd_wheel_ctrl.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Reads one wheel's timer counter. false = read failed (wheel feedback
 * invalid this tick). Real: TIM3/TIM23 CNT. Host and Renode: a fake. */
typedef bool (*oamr_zd_read_counter_fn)(void *ctx, uint8_t wheel, uint32_t *raw);

typedef struct {
    oamr_zd_quad_config_t quad[OAMR_ZD_WHEELS];
    oamr_zd_wheel_config_t wheel[OAMR_ZD_WHEELS];
    bool motor_invert[OAMR_ZD_WHEELS]; /* legacy MOTOR1_INV / MOTOR2_INV */
    float gear_ratio;          /* motor rev per wheel rev, diagnostics only */
    uint32_t pwm_period;       /* output timer compare range (ARR + 1) */
    uint64_t control_period_us; /* 20000 (50 Hz) */
    uint64_t command_timeout_us; /* legacy baseline 200000, reported only */
    /* Feedback plausibility: a wheel whose confirmed output is non-zero for
     * this long with no encoder edge is ENCODER_SUSPECT (standstill, jam or
     * disconnected cannot be told apart from a flat count). Development
     * parameter, > 0 and at least two control periods; no tuned value
     * exists (see OAMR_ZD_DEV_ENCODER_SUSPECT_WINDOW_US). */
    uint64_t encoder_suspect_window_us;
    oamr_zd_read_counter_fn read_counter;
    void *counter_ctx;
    oamr_zd_output_ops_t output;
} oamr_zd_backend_config_t;

/* Why a wheel's feedback is suspect (bit set, latched until rearm). */
#define OAMR_ZD_SUSPECT_NO_EDGE 0x01u      /* output driven, no edge for the window */
#define OAMR_ZD_SUSPECT_JUMP 0x02u         /* count jump above max_delta_counts */
#define OAMR_ZD_SUSPECT_WRAP_ANOMALY 0x04u /* raw counter beyond its width */

typedef struct {
    bool valid[OAMR_ZD_WHEELS];
    float measured_rpm[OAMR_ZD_WHEELS];
    float target_rpm[OAMR_ZD_WHEELS];
    float pwm[OAMR_ZD_WHEELS];
    int32_t position[OAMR_ZD_WHEELS];
    uint32_t counter_read_failures;
    uint32_t steps;
    uint32_t late_steps;     /* step interval above 1.5 x control period */
    uint64_t command_timeout_us;
    bool outputs_enabled;
    oamr_zd_output_state_t output_state; /* NOT_READY until the startup disable is
                                            confirmed; UNCERTAIN after a failure */
    uint32_t suspect[OAMR_ZD_WHEELS]; /* OAMR_ZD_SUSPECT_* causes, latched */
    uint32_t suspect_events;          /* entries into ENCODER_SUSPECT */
} oamr_zd_backend_status_t;

typedef struct {
    bool configured;
    oamr_zd_backend_config_t cfg;
    oamr_zd_quad_t quad[OAMR_ZD_WHEELS];
    oamr_zd_wheel_t wheel[OAMR_ZD_WHEELS];
    oamr_zd_output_t out;
    uint64_t sample_us;
    bool have_step;
    uint64_t last_step_us;
    uint32_t counts_seq;
    bool fault_pending[OAMR_ZD_WHEELS];
    uint64_t fault_at_us[OAMR_ZD_WHEELS];
    bool was_valid[OAMR_ZD_WHEELS];
    bool driven[OAMR_ZD_WHEELS];        /* confirmed output non-zero */
    uint64_t driven_since_us[OAMR_ZD_WHEELS];
    uint32_t seen_width_violations[OAMR_ZD_WHEELS];
    oamr_zd_backend_status_t st;
    uint32_t calls; /* every ops call, for tests */
} oamr_zd_pwm_encoder_backend_t;

extern const oamr_drive_backend_ops_t oamr_zd_pwm_encoder_ops;

bool oamr_zd_backend_config_valid(const oamr_zd_backend_config_t *config);

/* The enable boundary of the output adapter, for the owner's permit
 * provider. Default false. false forces every output inactive at once. */
void oamr_zd_backend_enable_outputs(oamr_zd_pwm_encoder_backend_t *backend, bool enabled,
                                    uint64_t now_us);

/* The existing authorised rearm path, for the same caller as
 * oamr_zd_backend_enable_outputs() (the owner's permit provider); no other
 * caller and no automatic call. Leaves the output latch (NOT_READY,
 * UNCERTAIN) only after the adapter confirms a disable of both wheels, and
 * clears the ENCODER_SUSPECT latches. Outputs stay disabled; enabling is a
 * separate call. OK when ready. */
oamr_status_t oamr_zd_backend_rearm_outputs(oamr_zd_pwm_encoder_backend_t *backend,
                                            uint64_t now_us);

/* Exact boundary for the legacy timeout baseline: fresh while
 * now - command < timeout. command_us == 0 (none) and a clock going back are
 * stale. */
bool oamr_zd_command_fresh(uint64_t timeout_us, uint64_t command_us, uint64_t now_us);

const oamr_zd_backend_status_t *oamr_zd_backend_status(
    const oamr_zd_pwm_encoder_backend_t *backend);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_ZD_PWM_ENCODER_BACKEND_H */
