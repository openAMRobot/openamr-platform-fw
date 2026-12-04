/* SPDX-License-Identifier: MIT */
/*
 * micro-ROS application of the base controller, shared by the board image
 * (USART3 serial transport) and the host SIL node (UDP to a micro-ROS agent).
 *
 * Publishers (reliable, transient-local, depth 1 for the two I8 topics per
 * the I8 contract; best effort for the sensor streams):
 *   /base/status        openamr_base_msgs/BaseStatus     status_period_ms
 *   /base/aux_status    openamr_base_msgs/BaseAuxStatus  aux_period_ms
 *   /odom/unfiltered    nav_msgs/Odometry                odom_period_ms
 *   /imu/data_raw       sensor_msgs/Imu                  imu_period_ms
 *   /tof/front, /tof/rear, /ultrasonic/{front,rear}_{left,right}
 *                       sensor_msgs/Range                range_period_ms
 * Subscriber: /cmd_vel geometry_msgs/Twist. Each message is handed to the
 * caller's on_cmd_vel; this module never judges freshness or motion.
 *
 * The caller owns the clock and the snapshot. No dynamic memory outside the
 * static arena (oamr/uros_alloc.h).
 */
#ifndef OAMR_UROS_APP_H
#define OAMR_UROS_APP_H

#include "oamr/base_status.h"
#include "oamr/uros_sm.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OAMR_UROS_RANGE_COUNT 6u
/* Range index order: TF-Luna front, rear; MB sonar FL, FR, RL, RR. */
#define OAMR_UROS_RANGE_TOF_FRONT 0u
#define OAMR_UROS_RANGE_TOF_REAR 1u
#define OAMR_UROS_RANGE_US_FL 2u
#define OAMR_UROS_RANGE_US_FR 3u
#define OAMR_UROS_RANGE_US_RL 4u
#define OAMR_UROS_RANGE_US_RR 5u

typedef struct {
    bool framing; /* true for serial (HDLC framing), false for UDP */
    bool (*open)(void *ctx);
    bool (*close)(void *ctx);
    size_t (*write)(void *ctx, const uint8_t *buf, size_t len, uint8_t *err);
    size_t (*read)(void *ctx, uint8_t *buf, size_t len, int timeout_ms, uint8_t *err);
    void *ctx;
} oamr_uros_transport_t;

/* Range metadata. A sensor whose min/max are not set (max <= min) is still
 * published, but every reading is NaN (unknown), never free space. */
typedef struct {
    float min_range_m;
    float max_range_m;
    float field_of_view_rad;
    uint8_t radiation_type; /* sensor_msgs/Range ULTRASOUND=0, INFRARED=1 */
} oamr_uros_range_meta_t;

typedef struct {
    const char *node_name;
    const char *controller_id;
    const char *firmware_version;
    uint32_t status_period_ms;
    uint32_t aux_period_ms;
    uint32_t odom_period_ms; /* 0 disables the publisher */
    uint32_t imu_period_ms;  /* 0 disables the publisher */
    uint32_t range_period_ms;
    int ping_timeout_ms;
    uint64_t (*monotonic_us)(void); /* same clock as the snapshot and capture stamps */
    oamr_uros_range_meta_t range[OAMR_UROS_RANGE_COUNT];
    void (*on_cmd_vel)(float linear_x_mps, float angular_z_radps, void *ctx);
    void *cmd_ctx;
#ifdef OAMR_UROS_ZD
    /* Option B extension, present only when built with OAMR_UROS_ZD (needs
     * the libmicroros of tools/uros/colcon-zd.meta). */
    /* Whole /cmd_vel Twist (lin x, y, z, ang x, y, z), unfiltered: the
     * application validates it. When set it replaces on_cmd_vel. */
    void (*on_cmd_vel_full)(const double twist[6], void *ctx);
    /* /debug/tune Twist (lin x, y, z, ang x, y, z). */
    void (*on_tune)(const double twist[6], void *ctx);
    /* /debug/enc_cal Float32MultiArray data (at most OAMR_UROS_ENC_CAL_MAX). */
    void (*on_enc_cal)(const float *data, uint32_t n, void *ctx);
    uint32_t debug_period_ms; /* /debug/left, /debug/right, /debug/pwm; 0 = off */
    uint32_t mag_period_ms;   /* /imu/mag; 0 = off */
#endif
} oamr_uros_config_t;

#define OAMR_UROS_ENC_CAL_MAX 80u

typedef struct {
    double x;
    double y;
    double z;
} oamr_uros_vec3_t;

typedef struct {
    bool valid;
    uint64_t stamp_us;
    float field_t[3]; /* tesla */
} oamr_uros_mag_t;

typedef struct {
    bool valid;
    uint64_t stamp_us;
    float gyro_rad_s[3];
    float accel_m_s2[3];
} oamr_uros_imu_t;

typedef struct {
    bool valid;
    uint64_t stamp_us;
    double x_m;
    double y_m;
    double yaw_rad;
    bool twist_valid;
    float linear_mps;
    float angular_rps;
} oamr_uros_odom_t;

typedef struct {
    bool fresh;      /* false: published as NaN */
    float range_m;
    uint64_t stamp_us;
} oamr_uros_range_t;

typedef struct {
    uint64_t now_us;
    const oamr_bs_status_t *status; /* may be NULL: not published this period */
    const oamr_bs_aux_t *aux;       /* may be NULL */
    oamr_uros_imu_t imu;
    oamr_uros_odom_t odom;
    oamr_uros_range_t range[OAMR_UROS_RANGE_COUNT];
#ifdef OAMR_UROS_ZD
    oamr_uros_mag_t mag;
    bool debug_valid;
    oamr_uros_vec3_t debug_left;  /* x target rpm, y measured rpm, z counts */
    oamr_uros_vec3_t debug_right;
    oamr_uros_vec3_t debug_pwm;   /* x left PWM, y right PWM */
#endif
} oamr_uros_snapshot_t;

typedef struct {
    oamr_uros_state_t state;
    uint32_t sessions;
    uint32_t losses;
    uint32_t published;
    uint32_t publish_failures;
    uint32_t cmd_vel_received;
    uint32_t cmd_vel_rejected; /* NaN or infinite fields */
    uint32_t arena_high_water;
    uint32_t arena_failures;
} oamr_uros_report_t;

/* Install transport and allocator. Returns false if the config is invalid
 * or micro-ROS refuses the transport. */
bool oamr_uros_app_init(const oamr_uros_config_t *config, const oamr_uros_transport_t *transport);
/* One step of the connection state machine (call every 10 ms or so). When
 * connected: spins the subscriber for up to spin_timeout_ms and publishes
 * whatever is due according to now_us. */
void oamr_uros_app_step(const oamr_uros_snapshot_t *snapshot, uint32_t spin_timeout_ms);
/* True if /base/status should be refreshed this step (cheap pre-check so the
 * caller builds the status record only when needed). */
bool oamr_uros_app_status_due(uint64_t now_us);
bool oamr_uros_app_aux_due(uint64_t now_us);
oamr_uros_report_t oamr_uros_app_report(void);
/* True while a session with the agent is up. */
bool oamr_uros_app_connected(void);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_UROS_APP_H */
