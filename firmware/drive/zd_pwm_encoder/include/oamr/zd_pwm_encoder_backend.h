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
 *     hooks->command_fresh(); the command watchdog is 200 ms in
 *     config.command_timeout_us, and oamr_zd_command_fresh() gives the exact
 *     boundary for a provider that chooses to use it;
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
/* Callback type is defined with C linkage in zd_output.h for C++ adapters. */

typedef struct {
    oamr_zd_quad_config_t quad[OAMR_ZD_WHEELS];
    oamr_zd_wheel_config_t wheel[OAMR_ZD_WHEELS];
    bool motor_invert[OAMR_ZD_WHEELS]; /* legacy MOTOR1_INV / MOTOR2_INV */
    float gear_ratio;          /* motor rev per wheel rev, diagnostics only */
    uint32_t pwm_period;       /* output timer compare range (ARR + 1) */
    uint64_t control_period_us; /* 20000 (50 Hz) */
    uint64_t command_timeout_us; /* command watchdog: 200000 us (CMD-VEL-TIMEOUT) */
    /* Feedback plausibility: a wheel whose confirmed output is non-zero for
     * this long with no encoder edge is ENCODER_SUSPECT (standstill, jam or
     * disconnected cannot be told apart from a flat count). Development
     * parameter, > 0 and at least two control periods; no tuned value
     * exists (see OAMR_ZD_DEV_ENCODER_SUSPECT_WINDOW_US). */
    uint64_t encoder_suspect_window_us;
    /* No-feedback supervisor (fix3.4). From the first non-zero output of a
     * motion request, a wheel must show stall_progress_counts of signed
     * progress in the commanded direction within stall_window_us, else both
     * outputs are disabled and STALL latches until rearm. The window is not
     * restarted by dither zeros, repeated commands, rocking or wrong-sign
     * counts; a sample step above stall_burst_counts is not progress, and
     * progress first sampled after the window has run out cannot renew it. A
     * target at or below stall_deadband_rpm is zero demand: never driven,
     * never supervised. Values and their basis: zd_lab_config.h. */
    uint64_t stall_window_us;
    float stall_deadband_rpm;
    uint32_t stall_progress_counts;
    uint32_t stall_burst_counts;
    oamr_zd_read_counter_fn read_counter;
    void *counter_ctx;
    oamr_zd_output_ops_t output;
} oamr_zd_backend_config_t;

/* Why a wheel's feedback is suspect (bit set, latched until rearm). */
#define OAMR_ZD_SUSPECT_NO_EDGE 0x01u      /* output driven, no edge for the window */
#define OAMR_ZD_SUSPECT_JUMP 0x02u         /* count jump above max_delta_counts */
#define OAMR_ZD_SUSPECT_WRAP_ANOMALY 0x04u /* raw counter beyond its width */
#define OAMR_ZD_SUSPECT_STALL 0x08u        /* motion request, no progress for stall_window_us */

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
    bool stall_latched;               /* both outputs held disabled until rearm */
    uint32_t stalls;                  /* stall supervisor trips */
    uint32_t stall_bursts[OAMR_ZD_WHEELS]; /* sample steps above stall_burst_counts */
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
    bool stall_timing[OAMR_ZD_WHEELS];     /* window running */
    int8_t stall_dir[OAMR_ZD_WHEELS];      /* sign of the supervised request */
    uint64_t stall_since_us[OAMR_ZD_WHEELS]; /* first drive or last progress */
    int32_t stall_ref[OAMR_ZD_WHEELS];     /* position at stall_since_us, less bursts */
    oamr_zd_backend_status_t st;
    uint32_t calls; /* every ops call, for tests */
} oamr_zd_pwm_encoder_backend_t;

extern const oamr_drive_backend_ops_t oamr_zd_pwm_encoder_ops;

bool oamr_zd_backend_config_valid(const oamr_zd_backend_config_t *config);

/* The enable boundary of the output adapter, for the owner's permit
 * provider. Default false. false forces every output inactive at once. true
 * is refused while the stall latch is set (fix3.4). */
void oamr_zd_backend_enable_outputs(oamr_zd_pwm_encoder_backend_t *backend, bool enabled,
                                    uint64_t now_us);

/* The existing authorised rearm path, for the same caller as
 * oamr_zd_backend_enable_outputs() (the owner's permit provider); no other
 * caller and no automatic call. Leaves the output latch (NOT_READY,
 * UNCERTAIN) only after the adapter confirms a disable of both wheels, and
 * clears the ENCODER_SUSPECT latches and the stall latch. Outputs stay
 * disabled; enabling is a separate call. OK when ready. */
oamr_status_t oamr_zd_backend_rearm_outputs(oamr_zd_pwm_encoder_backend_t *backend,
                                            uint64_t now_us);

/* Exact boundary for the H723 command watchdog: fresh while
 * now - command < timeout. command_us == 0 (none) and a clock going back are
 * stale. */
bool oamr_zd_command_fresh(uint64_t timeout_us, uint64_t command_us, uint64_t now_us);

const oamr_zd_backend_status_t *oamr_zd_backend_status(
    const oamr_zd_pwm_encoder_backend_t *backend);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_ZD_PWM_ENCODER_BACKEND_H */
