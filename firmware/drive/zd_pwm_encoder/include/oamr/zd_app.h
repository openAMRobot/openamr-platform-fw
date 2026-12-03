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
 * drive core. Four times the 0.5 m/s ceiling and ten times the 1 rad/s
 * proposed yaw limit: no teleop or Nav2 output is expected that high. */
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

typedef struct {
    oamr_zd_debug_wheel_t wheel[OAMR_ZD_WHEELS];
    float pwm[OAMR_ZD_WHEELS]; /* /debug/pwm x, y (signed controller PWM) */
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
    uint64_t last_cmd_us;
    bool cmd_stale_reported;
    oamr_zd_app_counters_t n;
    bool initialised;
} oamr_zd_app_t;

/* real_output == NULL selects the no-output adapter (log). Otherwise the
 * real adapter is used and the log still records the notes. */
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

/* One 50 Hz step. */
oamr_status_t oamr_zd_app_tick(oamr_zd_app_t *app, uint64_t now_us);

void oamr_zd_app_debug(const oamr_zd_app_t *app, oamr_zd_debug_t *debug);
void oamr_zd_app_odom(const oamr_zd_app_t *app, oamr_zd_odom_t *odom);

/* Test-only permit provider used by the host tests and SIL: grants when
 * view->inhibit == 0 and answers command_fresh() with the 200 ms baseline.
 * It is NOT the firmware owner's provider and is never linked into a board
 * image (zd_test_provider.c is built by tests only). */
typedef struct {
    oamr_zd_app_t *app;
    uint64_t timeout_us;
    uint32_t permit_calls;
    uint32_t faults;
    bool enable_outputs; /* call the enable boundary on GRANTED */
} oamr_zd_test_provider_t;

void oamr_zd_test_provider_hooks(oamr_zd_test_provider_t *provider,
                                 oamr_drive_safety_hooks_t *hooks);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_ZD_APP_H */
