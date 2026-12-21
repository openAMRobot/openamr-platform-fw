/* SPDX-License-Identifier: MIT */
#ifndef OAMR_ZD_APP_H
#define OAMR_ZD_APP_H

/*
 * Option B application layer, shared by the board image, the host tests and
 * Renode: owns the drive core with the zd_pwm_encoder backend, validates the
 * host inputs (/cmd_vel, /debug/tune, /debug/enc_cal), records link and
 * command events in the output adapter log, and gives the telemetry the
 * micro-ROS layer publishes (/odom/unfiltered, /debug/left, /debug/right,
 * /debug/pwm).
 *
 * The safety hooks are the caller's. With hooks == NULL (every board image
 * until the firmware owner's provider is merged) the drive core inhibits
 * with NO_PROVIDER and every wheel target is zero.
 */

#include "oamr/drive_control.h"
#include "oamr/zd_lab_config.h"
#include "oamr/zd_pwm_encoder_backend.h"

#ifdef __cplusplus
extern "C" {
#endif

/* /cmd_vel plausibility bound: values beyond it are rejected (logged as
 * CMD_REJECTED), values between the drive ceiling and it are clamped by the
 * drive core. Four times the 0.5 m/s compile-time ceiling and ten times the
 * 1 rad/s yaw limit first proposed (the Stage 1 lab limits, 0.30 m/s and
 * 0.6 rad/s, are lower): no teleop or Nav2 output is expected that high. */
#define OAMR_ZD_CMD_MAX_ABS_LINEAR_MPS 2.0
#define OAMR_ZD_CMD_MAX_ABS_ANGULAR_RPS 10.0

typedef enum {
    OAMR_ZD_CMD_ACCEPTED = 0,
    OAMR_ZD_CMD_REJECTED_NONFINITE,
    OAMR_ZD_CMD_REJECTED_RANGE,
    OAMR_ZD_CMD_REJECTED_HOLONOMIC, /* linear.y, linear.z, angular.x/y non-zero */
    OAMR_ZD_CMD_REJECTED_CORE       /* the drive core refused the stamp */
} oamr_zd_cmd_result_t;

typedef struct {
    float target_rpm;   /* x of /debug/left, /debug/right */
    float measured_rpm; /* y */
    int32_t counts;     /* z: accumulated encoder counts */
} oamr_zd_debug_wheel_t;

/* Where the encoder counts come from. NONE (zero) until the board says. */
typedef enum {
    OAMR_ZD_ENC_SOURCE_NONE = 0, /* not declared: never counts as ready */
    OAMR_ZD_ENC_SOURCE_REAL = 1, /* TIM3 / TIM23 encoder mode */
    OAMR_ZD_ENC_SOURCE_FAKE = 2  /* host, SIL or Renode fake; never hardware evidence */
} oamr_zd_enc_source_t;

/* Readiness, reported in separate fields; nothing is folded into one flag.
 * Encoder readiness and output readiness are independent: encoders can be
 * ready (bench hand-turn test) while the output is the no-output adapter. */
typedef struct {
    bool app_init_ok;            /* oamr_zd_app_init returned OK */
    oamr_zd_enc_source_t encoder_source;
    bool encoder_source_ready;   /* board: timers configured (REAL) or fake attached */
    bool observation_fresh[OAMR_ZD_WHEELS]; /* a counter sample within
                                               OAMR_ZD_OBSERVATION_FRESH_PERIODS periods */
    uint64_t observation_age_us[OAMR_ZD_WHEELS]; /* UINT64_MAX: never sampled */
    uint32_t encoder_suspect[OAMR_ZD_WHEELS];    /* OAMR_ZD_SUSPECT_* causes */
    bool encoders_ready;         /* source ready, both fresh, none suspect */
    oamr_zd_output_state_t output_state;         /* NOT_READY / READY / UNCERTAIN */
    bool output_real;            /* false: no-output adapter (every image today) */
    bool outputs_enabled;        /* the enable boundary */
    bool permit_present;         /* a permit provider is registered (hooks != NULL) */
    bool permit_granted;         /* last tick's permit answer was GRANTED */
} oamr_zd_readiness_t;

/* A sample older than this many control periods is not fresh. Derived from
 * the 50 Hz loop (one missed sample tolerated), not a hardware value. */
#define OAMR_ZD_OBSERVATION_FRESH_PERIODS 2u

/* Extended host-session loss disables the drive until a deliberate
 * re-enable. This is separate from the 200 ms command watchdog. */
#define OAMR_ZD_HOST_SESSION_LOSS_US 2000000u

typedef struct {
    oamr_zd_debug_wheel_t wheel[OAMR_ZD_WHEELS];
    float pwm[OAMR_ZD_WHEELS]; /* /debug/pwm x, y (signed controller PWM) */
    oamr_zd_readiness_t ready; /* for a status or debug publisher */
} oamr_zd_debug_t;

typedef struct {
    bool valid;
    double x_m;
    double y_m;
    double yaw_rad;
    float linear_mps;
    float angular_rps;
    uint64_t stamp_us;
} oamr_zd_odom_t;

typedef struct {
    uint32_t cmd_accepted;
    uint32_t cmd_rejected;
    uint32_t cmd_stale_events;
    uint32_t tune_accepted;
    uint32_t tune_rejected;
    uint32_t cal_accepted;
    uint32_t cal_rejected;
    uint32_t host_ups;
    uint32_t host_downs;
    uint32_t ticks;
} oamr_zd_app_counters_t;

typedef struct {
    oamr_drive_control_t ctl;
    oamr_zd_pwm_encoder_backend_t backend;
    oamr_zd_backend_config_t backend_cfg;
    oamr_drive_control_config_t drive_cfg;
    oamr_zd_output_log_t log; /* the no-output adapter */
    bool real_output;         /* false: every request goes to the log only */
    bool host_up;
    uint64_t last_host_activity_us;
    bool host_loss_latched;
    uint64_t last_cmd_us;
    bool cmd_stale_reported;
    oamr_zd_app_counters_t n;
    bool initialised;            /* the app object is usable (telemetry, encoders) */
    oamr_status_t init_status;   /* what oamr_zd_app_init returned */
    bool have_hooks;
    oamr_zd_enc_source_t encoder_source;
    bool encoder_source_ready;
} oamr_zd_app_t;

/* real_output == NULL selects the no-output adapter (log). Otherwise the
 * real adapter is used and the log still records the notes.
 * Returns OK only when the drive core and the backend are configured and the
 * output adapter confirmed its startup disable (READY). ERROR: the app is
 * usable for telemetry and encoders but the output is NOT_READY (refuses
 * every request and enable until the authorised rearm). INVALID: unusable. */
/* Optional board configuration applied after lab defaults and before the
 * backend is initialised. NULL keeps the H723 defaults. */
typedef void (*oamr_zd_board_config_fn)(oamr_zd_backend_config_t *backend,
                                        oamr_drive_control_config_t *drive);
oamr_status_t oamr_zd_app_init_config(oamr_zd_app_t *app, oamr_zd_read_counter_fn read_counter,
                                      void *counter_ctx, const oamr_zd_output_ops_t *real_output,
                                      uint32_t pwm_period, const oamr_drive_safety_hooks_t *hooks,
                                      uint64_t now_us, oamr_zd_board_config_fn board_config);
oamr_status_t oamr_zd_app_init(oamr_zd_app_t *app, oamr_zd_read_counter_fn read_counter,
                               void *counter_ctx, const oamr_zd_output_ops_t *real_output,
                               uint32_t pwm_period, const oamr_drive_safety_hooks_t *hooks,
                               uint64_t now_us);

/* /cmd_vel (geometry_msgs/Twist, float64 fields). */
oamr_zd_cmd_result_t oamr_zd_app_cmd_vel(oamr_zd_app_t *app, double lin_x, double lin_y,
                                         double lin_z, double ang_x, double ang_y, double ang_z,
                                         uint64_t now_us);

/* /debug/tune, legacy mapping (geometry_msgs/Twist): linear x, y, z = kp,
 * ki, kd of both wheels; angular.x > 0 = right wheel output gain;
 * angular.y > 0 = kff; angular.z >= 0 = dither amplitude. Validated as a
 * whole (no field applied if any is bad). */
oamr_status_t oamr_zd_app_tune(oamr_zd_app_t *app, double lin_x, double lin_y, double lin_z,
                               double ang_x, double ang_y, double ang_z);

/* /debug/enc_cal (std_msgs/Float32MultiArray): 36 left then 36 right ratios,
 * each in [0.5, 2.0]. Fewer than 72 values, or any bad value: nothing changes.
 * Extra values beyond 72 are ignored (legacy). */
oamr_status_t oamr_zd_app_enc_cal(oamr_zd_app_t *app, const float *data, uint32_t n);

/* Host link session up or down (micro-ROS agent state machine edge). */
void oamr_zd_app_host_link(oamr_zd_app_t *app, bool up, uint64_t now_us);

/* A valid session message, ping reply or command refreshes host activity.
 * More than 2 s without it latches HOST_LOST and disables the drive. */
void oamr_zd_app_host_activity(oamr_zd_app_t *app, uint64_t now_us);

/* Deliberate local/operator re-enable after HOST_LOST. Communication and
 * fresh commands alone never clear that latch. */
bool oamr_zd_app_reenable(oamr_zd_app_t *app, uint64_t now_us);

bool oamr_zd_app_host_permitted(const oamr_zd_app_t *app, uint64_t now_us);

/* Revalidate the development session after the provider's deliberate
 * output rearm. Does not clear host_loss_latched. */
void oamr_zd_app_revalidate_session(oamr_zd_app_t *app, uint64_t now_us);

/* Declared by the board (or the test) after its encoder set-up. */
void oamr_zd_app_set_encoder_source(oamr_zd_app_t *app, oamr_zd_enc_source_t source,
                                    bool ready);

void oamr_zd_app_readiness(const oamr_zd_app_t *app, uint64_t now_us,
                           oamr_zd_readiness_t *ready);

/* One 50 Hz step. */
oamr_status_t oamr_zd_app_tick(oamr_zd_app_t *app, uint64_t now_us);

void oamr_zd_app_debug(const oamr_zd_app_t *app, oamr_zd_debug_t *debug);
void oamr_zd_app_odom(const oamr_zd_app_t *app, oamr_zd_odom_t *odom);

/* Test-only permit provider used by the host tests and SIL: grants when
 * view->inhibit == 0 and answers command_fresh() with the 200 ms watchdog.
 * It is NOT the firmware owner's provider and is never linked into a board
 * image (zd_test_provider.c is built by tests only). */
typedef struct {
    oamr_zd_app_t *app;
    uint64_t timeout_us;
    uint32_t permit_calls;
    uint32_t faults;
    bool enable_outputs; /* call the enable boundary on GRANTED */
    bool use_host_watchdog; /* test the 2 s host-session latch deliberately */
} oamr_zd_test_provider_t;

void oamr_zd_test_provider_hooks(oamr_zd_test_provider_t *provider,
                                 oamr_drive_safety_hooks_t *hooks);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_ZD_APP_H */
