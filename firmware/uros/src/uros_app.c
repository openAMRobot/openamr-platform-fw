/* SPDX-License-Identifier: MIT */
/*
 * micro-ROS application of the base controller (see oamr/uros_app.h).
 *
 * Connection handling follows oamr/uros_sm.h (from #55): ping the agent,
 * create the entities, run, tear down after three missed pings, retry.
 * Message memory is static; rcl's own allocations go to the arena.
 */
#if defined(__unix__) && !defined(_POSIX_C_SOURCE)
#define _POSIX_C_SOURCE 200809L
#endif
#include "oamr/uros_app.h"

#include "oamr/uros_alloc.h"
#include "oamr/uros_time.h"

#include <math.h>
#include <string.h>
#if defined(__unix__)
#include <time.h>
#endif

#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <openamr_base_msgs/msg/base_aux_status.h>
#include <openamr_base_msgs/msg/base_status.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rcutils/allocator.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/range.h>
#ifdef OAMR_UROS_ZD
#include <geometry_msgs/msg/vector3.h>
#include <sensor_msgs/msg/magnetic_field.h>
#include <std_msgs/msg/float32_multi_array.h>
#endif
#include <uxr/client/profile/transport/custom/custom_transport.h>

#ifndef OAMR_UROS_RELIABLE_ACK_MS
#define OAMR_UROS_RELIABLE_ACK_MS 10
#endif

#ifndef OAMR_UROS_ARENA_BYTES
#define OAMR_UROS_ARENA_BYTES 16384u
#endif

enum {
    PUB_STATUS = 0,
    PUB_AUX,
    PUB_ODOM,
    PUB_IMU,
    PUB_RANGE0,
#ifdef OAMR_UROS_ZD
    PUB_MAG = PUB_RANGE0 + OAMR_UROS_RANGE_COUNT,
    PUB_DBG_LEFT,
    PUB_DBG_RIGHT,
    PUB_DBG_PWM,
    PUB_N
#else
    PUB_N = PUB_RANGE0 + OAMR_UROS_RANGE_COUNT
#endif
};

#ifdef OAMR_UROS_ZD
/* Option B: /cmd_vel, /debug/tune, /debug/enc_cal. */
#define SUB_N 3u
#else
#define SUB_N 1u
#endif

static const char *const k_range_topic[OAMR_UROS_RANGE_COUNT] = {
    "tof/front",           "tof/rear",           "ultrasonic/front_left",
    "ultrasonic/front_right", "ultrasonic/rear_left", "ultrasonic/rear_right"};
static const char *const k_range_frame[OAMR_UROS_RANGE_COUNT] = {
    "tof_front_link",           "tof_rear_link",           "ultrasonic_front_left_link",
    "ultrasonic_front_right_link", "ultrasonic_rear_left_link", "ultrasonic_rear_right_link"};

static uint8_t s_arena_mem[OAMR_UROS_ARENA_BYTES] __attribute__((aligned(8)));
static oamr_arena_t s_arena;
static rcl_allocator_t s_alloc;

static oamr_uros_config_t s_cfg;
static oamr_uros_transport_t s_tr;
static oamr_uros_sm_t s_sm;
static oamr_uros_time_t s_time;
static uint64_t s_last_sample_us[PUB_N];

static bool s_ready;

static rclc_support_t s_support;
static rcl_node_t s_node;
static rcl_publisher_t s_pub[PUB_N];
static bool s_pub_ok[PUB_N];
static rcl_subscription_t s_sub;
static bool s_sub_ok;
#ifdef OAMR_UROS_ZD
static rcl_subscription_t s_sub_tune;
static bool s_sub_tune_ok;
static rcl_subscription_t s_sub_cal;
static bool s_sub_cal_ok;
static geometry_msgs__msg__Twist s_tune_msg;
static std_msgs__msg__Float32MultiArray s_cal_msg;
static float s_cal_buf[OAMR_UROS_ENC_CAL_MAX];
static sensor_msgs__msg__MagneticField s_mag_msg;
static geometry_msgs__msg__Vector3 s_dbg_msg[3];
#endif
static rclc_executor_t s_exec;
static bool s_exec_ok;
static bool s_support_ok;
static bool s_transport_open;
static bool s_node_ok;

static uint64_t s_due_us[PUB_N];
/* The state machine counts 100 ms periods (oamr/uros_sm.h). */
#define SM_PERIOD_US 100000u
static uint64_t s_sm_next_us;
static uint32_t s_cmd_rx;
static uint32_t s_cmd_bad;
static uint32_t s_fini_errors;

/* Static message storage. */
static openamr_base_msgs__msg__BaseStatus s_status_msg;
static openamr_base_msgs__msg__BaseFault s_fault_buf[OAMR_BS_MAX_FAULTS];
static openamr_base_msgs__msg__BaseSubsystemStatus s_sub_buf[OAMR_BS_MAX_SUBSYSTEMS];
static openamr_base_msgs__msg__BaseAuxStatus s_aux_msg;
static nav_msgs__msg__Odometry s_odom_msg;
static sensor_msgs__msg__Imu s_imu_msg;
static sensor_msgs__msg__Range s_range_msg[OAMR_UROS_RANGE_COUNT];
static geometry_msgs__msg__Twist s_twist_msg;
static char s_empty[1];

/* ---- allocator ---- */
static void *a_alloc(size_t size, void *state)
{
    (void)state;
    return oamr_arena_alloc(&s_arena, size);
}
static void a_free(void *p, void *state)
{
    (void)state;
    oamr_arena_free(&s_arena, p);
}
static void *a_realloc(void *p, size_t size, void *state)
{
    (void)state;
    return oamr_arena_realloc(&s_arena, p, size);
}
static void *a_zalloc(size_t n, size_t size, void *state)
{
    (void)state;
    return oamr_arena_zalloc(&s_arena, n, size);
}

/* ---- transport glue ---- */
static bool t_open(struct uxrCustomTransport *t)
{
    (void)t;
    s_transport_open = (s_tr.open == NULL) || s_tr.open(s_tr.ctx);
    return s_transport_open;
}
static bool t_close(struct uxrCustomTransport *t)
{
    (void)t;
    s_transport_open = false;
    return (s_tr.close == NULL) || s_tr.close(s_tr.ctx);
}
static size_t t_write(struct uxrCustomTransport *t, const uint8_t *buf, size_t len, uint8_t *err)
{
    (void)t;
    return s_tr.write(s_tr.ctx, buf, len, err);
}
static size_t t_read(struct uxrCustomTransport *t, uint8_t *buf, size_t len, int timeout,
                     uint8_t *err)
{
    (void)t;
    return s_tr.read(s_tr.ctx, buf, len, timeout, err);
}

/* ---- helpers ---- */
static void set_str(rosidl_runtime_c__String *s, const char *text)
{
    /* Points at caller-owned constant text; never freed (no __fini call on
     * these messages). */
    if (text == NULL) {
        text = s_empty;
    }
    s->data = (char *)(uintptr_t)text;
    s->size = strlen(text);
    s->capacity = s->size + 1u;
}

#if defined(__unix__)
/* The existing host SIL callers use POSIX monotonic capture timestamps. */
static uint64_t host_monotonic_us(void)
{
    struct timespec time;
    if (clock_gettime(CLOCK_MONOTONIC, &time) != 0) {
        return 0u;
    }
    return (uint64_t)time.tv_sec * 1000000u + (uint64_t)time.tv_nsec / 1000u;
}
#endif

static void sync_time(void)
{
    if (rmw_uros_sync_session(s_cfg.ping_timeout_ms) == RMW_RET_OK &&
        rmw_uros_epoch_synchronized()) {
        int64_t epoch_ns = rmw_uros_epoch_nanos();
        if (epoch_ns > 0 && oamr_uros_time_sync(&s_time, s_cfg.monotonic_us(),
                                               (uint64_t)epoch_ns / 1000u)) {
            return;
        }
    }
    s_time = (oamr_uros_time_t){0};
}

static void stamp(builtin_interfaces__msg__Time *t, uint64_t us)
{
    t->sec = (int32_t)(us / 1000000u);
    t->nanosec = (uint32_t)((us % 1000000u) * 1000u);
}

static void duration(builtin_interfaces__msg__Duration *d, uint64_t us)
{
    uint64_t sec = us / 1000000u;
    if (sec > (uint64_t)INT32_MAX) {
        d->sec = INT32_MAX;
        d->nanosec = 999999999u;
        return;
    }
    d->sec = (int32_t)sec;
    d->nanosec = (uint32_t)((us % 1000000u) * 1000u);
}

static void messages_init(void)
{
    uint32_t i;
    (void)memset(&s_status_msg, 0, sizeof(s_status_msg));
    (void)memset(&s_aux_msg, 0, sizeof(s_aux_msg));
    (void)memset(&s_odom_msg, 0, sizeof(s_odom_msg));
    (void)memset(&s_imu_msg, 0, sizeof(s_imu_msg));
    (void)memset(s_range_msg, 0, sizeof(s_range_msg));
#ifdef OAMR_UROS_ZD
    (void)memset(&s_mag_msg, 0, sizeof(s_mag_msg));
    (void)memset(s_dbg_msg, 0, sizeof(s_dbg_msg));
    (void)memset(&s_tune_msg, 0, sizeof(s_tune_msg));
    (void)memset(&s_cal_msg, 0, sizeof(s_cal_msg));
    set_str(&s_mag_msg.header.frame_id, "imu_link");
    /* Covariance unknown: element 0 = -1 (REP 145 convention). */
    s_mag_msg.magnetic_field_covariance[0] = -1.0;
    s_cal_msg.data.data = s_cal_buf;
    s_cal_msg.data.capacity = OAMR_UROS_ENC_CAL_MAX;
    s_cal_msg.data.size = 0u;
#endif
    set_str(&s_status_msg.header.frame_id, "base_link");
    set_str(&s_status_msg.controller_id, s_cfg.controller_id);
    set_str(&s_status_msg.firmware_version, s_cfg.firmware_version);
    s_status_msg.faults.data = s_fault_buf;
    s_status_msg.faults.capacity = OAMR_BS_MAX_FAULTS;
    s_status_msg.subsystems.data = s_sub_buf;
    s_status_msg.subsystems.capacity = OAMR_BS_MAX_SUBSYSTEMS;
    set_str(&s_aux_msg.header.frame_id, "base_link");
    set_str(&s_odom_msg.header.frame_id, "odom");
    set_str(&s_odom_msg.child_frame_id, "base_link");
    set_str(&s_imu_msg.header.frame_id, "imu_link");
    /* Orientation not estimated: covariance[0] = -1 (REP 145). Other
     * covariances unknown: 0 per sensor_msgs/Imu. */
    s_imu_msg.orientation_covariance[0] = -1.0;
    for (i = 0u; i < OAMR_UROS_RANGE_COUNT; ++i) {
        set_str(&s_range_msg[i].header.frame_id, k_range_frame[i]);
        s_range_msg[i].radiation_type = s_cfg.range[i].radiation_type;
        s_range_msg[i].field_of_view = s_cfg.range[i].field_of_view_rad;
        s_range_msg[i].min_range = s_cfg.range[i].min_range_m;
        s_range_msg[i].max_range = s_cfg.range[i].max_range_m;
    }
}

#ifdef OAMR_UROS_ZD
static void twist6(const geometry_msgs__msg__Twist *t, double v[6]);
#endif

static void on_twist(const void *msgin)
{
    const geometry_msgs__msg__Twist *t = (const geometry_msgs__msg__Twist *)msgin;
    if (t == NULL) {
        return;
    }
#ifdef OAMR_UROS_ZD
    if (s_cfg.on_cmd_vel_full != NULL) {
        double v[6];
        twist6(t, v);
        s_cfg.on_cmd_vel_full(v, s_cfg.cmd_ctx);
    }
#endif
    if (!isfinite(t->linear.x) || !isfinite(t->angular.z)) {
        s_cmd_bad++;
        return;
    }
    s_cmd_rx++;
#ifdef OAMR_UROS_ZD
    if (s_cfg.on_cmd_vel_full != NULL) {
        return; /* already handed over above */
    }
#endif
    if (s_cfg.on_cmd_vel != NULL) {
        s_cfg.on_cmd_vel((float)t->linear.x, (float)t->angular.z, s_cfg.cmd_ctx);
    }
}

#ifdef OAMR_UROS_ZD
static void twist6(const geometry_msgs__msg__Twist *t, double v[6])
{
    v[0] = t->linear.x;
    v[1] = t->linear.y;
    v[2] = t->linear.z;
    v[3] = t->angular.x;
    v[4] = t->angular.y;
    v[5] = t->angular.z;
}

static void on_tune(const void *msgin)
{
    double v[6];
    if ((msgin != NULL) && (s_cfg.on_tune != NULL)) {
        twist6((const geometry_msgs__msg__Twist *)msgin, v);
        s_cfg.on_tune(v, s_cfg.cmd_ctx);
    }
}

static void on_enc_cal(const void *msgin)
{
    const std_msgs__msg__Float32MultiArray *m = (const std_msgs__msg__Float32MultiArray *)msgin;
    if ((m != NULL) && (s_cfg.on_enc_cal != NULL)) {
        uint32_t n = (m->data.size > OAMR_UROS_ENC_CAL_MAX) ? OAMR_UROS_ENC_CAL_MAX
                                                             : (uint32_t)m->data.size;
        s_cfg.on_enc_cal(m->data.data, n, s_cfg.cmd_ctx);
    }
}
#endif

/* ---- entities ---- */
static void destroy_entities(void)
{
    s_time = (oamr_uros_time_t){0};
    uint32_t i;
    if (s_support_ok) {
        /* The agent may be gone: do not wait for destroy acknowledgements. */
        (void)rmw_uros_set_context_entity_destroy_session_timeout(
            rcl_context_get_rmw_context(&s_support.context), 0);
    }
    if (s_exec_ok) {
        if (rclc_executor_fini(&s_exec) != RCL_RET_OK) {
            s_fini_errors++;
        }
        s_exec_ok = false;
    }
    if (s_sub_ok) {
        if (rcl_subscription_fini(&s_sub, &s_node) != RCL_RET_OK) {
            s_fini_errors++;
        }
        s_sub_ok = false;
    }
#ifdef OAMR_UROS_ZD
    if (s_sub_tune_ok) {
        if (rcl_subscription_fini(&s_sub_tune, &s_node) != RCL_RET_OK) {
            s_fini_errors++;
        }
        s_sub_tune_ok = false;
    }
    if (s_sub_cal_ok) {
        if (rcl_subscription_fini(&s_sub_cal, &s_node) != RCL_RET_OK) {
            s_fini_errors++;
        }
        s_sub_cal_ok = false;
    }
#endif
    for (i = 0u; i < (uint32_t)PUB_N; ++i) {
        if (s_pub_ok[i]) {
            if (rcl_publisher_fini(&s_pub[i], &s_node) != RCL_RET_OK) {
                s_fini_errors++;
            }
            s_pub_ok[i] = false;
        }
    }
    if (s_node_ok) {
        if (rcl_node_fini(&s_node) != RCL_RET_OK) {
            s_fini_errors++;
        }
        s_node_ok = false;
    }
    if (s_support_ok) {
        if (rclc_support_fini(&s_support) != RCL_RET_OK) {
            s_fini_errors++;
        }
        s_support_ok = false;
    }
    if (s_transport_open) {
        (void)t_close(NULL);
    }
    oamr_arena_reset(&s_arena);
}

static bool pub_init(uint32_t idx, const rosidl_message_type_support_t *ts, const char *topic,
                     bool status_qos)
{
    rmw_qos_profile_t qos = rmw_qos_profile_default;
    s_pub[idx] = rcl_get_zero_initialized_publisher();
    if (status_qos) {
        /* I8 contract: reliable, transient-local, depth 1. */
        qos.reliability = RMW_QOS_POLICY_RELIABILITY_RELIABLE;
        qos.durability = RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
        qos.history = RMW_QOS_POLICY_HISTORY_KEEP_LAST;
        qos.depth = 1u;
    } else {
        qos = rmw_qos_profile_sensor_data;
    }
    if (rclc_publisher_init(&s_pub[idx], &s_node, ts, topic, &qos) != RCL_RET_OK) {
        return false;
    }
    s_pub_ok[idx] = true;
    if (status_qos) {
        /* Bound the wait for the agent's ack (default 1000 ms would stall the
         * loop when the agent is gone). A miss is counted as a publish
         * failure; the XRCE reliable stream still retransmits. */
        (void)rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&s_pub[idx]),
                                                     OAMR_UROS_RELIABLE_ACK_MS);
    }
    return true;
}

static bool create_entities(void)
{
    uint32_t i;
    /* rclc keeps the allocator pointer (executor): it must outlive the call. */
    static rcl_allocator_t alloc;
    alloc = rcl_get_default_allocator();
    if (rclc_support_init(&s_support, 0, NULL, &alloc) != RCL_RET_OK) {
        /* The pinned rclc can fail after rcl_init, during clock setup. */
        s_support_ok = rcl_context_is_valid(&s_support.context);
        return false;
    }
    s_support_ok = true;
    s_node = rcl_get_zero_initialized_node();
    if (rclc_node_init_default(&s_node, s_cfg.node_name, "", &s_support) != RCL_RET_OK) {
        return false;
    }
    s_node_ok = true;
    if (!pub_init(PUB_STATUS, ROSIDL_GET_MSG_TYPE_SUPPORT(openamr_base_msgs, msg, BaseStatus),
                  "base/status", true) ||
        !pub_init(PUB_AUX, ROSIDL_GET_MSG_TYPE_SUPPORT(openamr_base_msgs, msg, BaseAuxStatus),
                  "base/aux_status", true)) {
        return false;
    }
    if ((s_cfg.odom_period_ms != 0u) &&
        !pub_init(PUB_ODOM, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
                  "odom/unfiltered", false)) {
        return false;
    }
    if ((s_cfg.imu_period_ms != 0u) &&
        !pub_init(PUB_IMU, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "imu/data_raw",
                  false)) {
        return false;
    }
    if (s_cfg.range_period_ms != 0u) {
        for (i = 0u; i < OAMR_UROS_RANGE_COUNT; ++i) {
            if (!pub_init(PUB_RANGE0 + i, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range),
                          k_range_topic[i], false)) {
                return false;
            }
        }
    }
    s_sub = rcl_get_zero_initialized_subscription();
    if (rclc_subscription_init_default(&s_sub, &s_node,
                                       ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
                                       "cmd_vel") != RCL_RET_OK) {
        return false;
    }
    s_sub_ok = true;
#ifdef OAMR_UROS_ZD
    /* /imu/mag exists for compatibility with the legacy topic set; it is
     * published only while the snapshot holds real data (none on this
     * board: H5, no magnetometer). The debug topics are best effort, as in
     * the legacy firmware. */
    if ((s_cfg.mag_period_ms != 0u) &&
        !pub_init(PUB_MAG, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, MagneticField),
                  "imu/mag", false)) {
        return false;
    }
    if (s_cfg.debug_period_ms != 0u) {
        static const char *const dbg_topic[3] = {"debug/left", "debug/right", "debug/pwm"};
        for (i = 0u; i < 3u; ++i) {
            if (!pub_init(PUB_DBG_LEFT + i, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3),
                          dbg_topic[i], false)) {
                return false;
            }
        }
    }
    s_sub_tune = rcl_get_zero_initialized_subscription();
    if (rclc_subscription_init_default(&s_sub_tune, &s_node,
                                       ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
                                       "debug/tune") != RCL_RET_OK) {
        return false;
    }
    s_sub_tune_ok = true;
    s_sub_cal = rcl_get_zero_initialized_subscription();
    if (rclc_subscription_init_default(
            &s_sub_cal, &s_node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
            "debug/enc_cal") != RCL_RET_OK) {
        return false;
    }
    s_sub_cal_ok = true;
#endif
    s_exec = rclc_executor_get_zero_initialized_executor();
    if (rclc_executor_init(&s_exec, &s_support.context, SUB_N, &alloc) != RCL_RET_OK) {
        return false;
    }
    s_exec_ok = true;
    if (rclc_executor_add_subscription(&s_exec, &s_sub, &s_twist_msg, on_twist, ON_NEW_DATA) !=
        RCL_RET_OK) {
        return false;
    }
#ifdef OAMR_UROS_ZD
    if ((rclc_executor_add_subscription(&s_exec, &s_sub_tune, &s_tune_msg, on_tune,
                                        ON_NEW_DATA) != RCL_RET_OK) ||
        (rclc_executor_add_subscription(&s_exec, &s_sub_cal, &s_cal_msg, on_enc_cal,
                                        ON_NEW_DATA) != RCL_RET_OK)) {
        return false;
    }
#endif
    (void)memset(s_due_us, 0, sizeof(s_due_us));
    return true;
}

/* ---- publishing ---- */
static bool due(uint32_t idx, uint64_t now_us, uint32_t period_ms)
{
    if ((period_ms == 0u) || !s_pub_ok[idx]) {
        return false;
    }
    if (now_us < s_due_us[idx]) {
        return false;
    }
    s_due_us[idx] = now_us + ((uint64_t)period_ms * 1000u);
    return true;
}

static void fill_status(const oamr_bs_status_t *s, uint64_t now_us)
{
    openamr_base_msgs__msg__BaseStatus *m = &s_status_msg;
    uint8_t i;
    stamp(&m->header.stamp, now_us);
    m->contract_version = s->contract_version;
    m->boot_id = s->boot_id;
    m->sequence = s->sequence;
    m->monotonic_us = s->monotonic_us;
    m->powered_debug = s->powered_debug;
    m->state = s->state;
    m->operating_state = s->operating_state;
    m->readiness = s->readiness;
    m->ui_stop_active = s->ui_stop_active;
    m->host_stop_active = s->host_stop_active;
    m->command_acceptance = s->command_acceptance;
    m->recovery = s->recovery;
    m->first_reason = s->first_reason;
    m->reason_mask = s->reason_mask;
    m->session_epoch_counter = 0u;
    m->reboot_request_pending = false;
    m->host_link = s->host_link;
    m->applied_command_state = s->applied_command_state;
    m->applied_linear_x_mps = s->applied_linear_x_mps;
    m->applied_angular_z_radps = s->applied_angular_z_radps;
    duration(&m->applied_command_age, s->applied_command_age_us);
    m->safety_ok = s->safety_ok;
    m->base_estop_pressed = s->base_estop_pressed;
    m->reset_pressed = s->reset_pressed;
    m->reset_required = s->reset_required;
    m->charge_inhibit_active = s->charge_inhibit_active;
    m->charger_fault = s->charger_fault;
    m->safety_diagnosis = 0u;
    m->faults.size = s->fault_count;
    for (i = 0u; i < s->fault_count; ++i) {
        s_fault_buf[i].code = s->faults[i].code;
        s_fault_buf[i].severity = s->faults[i].severity;
        s_fault_buf[i].source = s->faults[i].source;
        s_fault_buf[i].lifecycle = s->faults[i].lifecycle;
        s_fault_buf[i].condition_active = s->faults[i].condition_active;
        s_fault_buf[i].recovery_required = s->faults[i].recovery_required;
        s_fault_buf[i].inhibits_motion = s->faults[i].inhibits_motion;
    }
    m->fault_list_overflow = s->fault_list_overflow;
    m->subsystems.size = s->subsystem_count;
    for (i = 0u; i < s->subsystem_count; ++i) {
        s_sub_buf[i].subsystem = s->subsystems[i].subsystem;
        s_sub_buf[i].state = s->subsystems[i].state;
        duration(&s_sub_buf[i].data_age, s->subsystems[i].data_age_us);
        s_sub_buf[i].fault_code = s->subsystems[i].fault_code;
    }
    m->constraints.size = 0u;
    m->reset_cause = s->reset_cause;
    m->reset_flags_raw = s->reset_flags_raw;
}

static void fill_aux(const oamr_bs_aux_t *a, uint64_t now_us)
{
    openamr_base_msgs__msg__BaseAuxStatus *m = &s_aux_msg;
    stamp(&m->header.stamp, now_us);
    m->contract_version = a->contract_version;
    m->boot_id = a->boot_id;
    m->sequence = a->sequence;
    m->monotonic_us = a->monotonic_us;
    m->lift_permit = a->lift_permit;
    m->lift_permit_reason_code = a->lift_permit_reason_code;
    /* 0 is invalid by contract; no producer in this build, so the field
     * carries the I8 rev 4 proposal only when a permit exists. */
    m->lift_permit_max_age_ms = 0u;
    m->lift_link = a->lift_link;
    m->lift_measured_position_m = 0.0f;
    m->lift_measured_position_valid = a->lift_measured_position_valid;
    m->lift_declared_position_m = a->lift_declared_position_m;
    m->lift_declared_position_valid = a->lift_declared_position_valid;
    m->lift_homing_state = a->lift_homing_state;
    m->lift_motion = a->lift_motion;
    m->lift_motor_current_a = a->lift_motor_current_a;
    m->lift_target_stop = a->lift_target_stop;
    m->lift_at_stop = a->lift_at_stop;
    m->lift_stop_sensor_l1000 = a->lift_stop_sensor[0];
    m->lift_stop_sensor_l1175 = a->lift_stop_sensor[1];
    m->lift_stop_sensor_l1350 = a->lift_stop_sensor[2];
    m->lift_raw_device_fault_code = a->lift_raw_device_fault_code;
    m->lift_fault_code = 0u;
    m->head_light_state = a->head_light_state;
    m->head_light_dim_percent = 0u;
    m->head_light_fault_code = 0u;
    m->getac_power_good = a->getac_power_good;
    m->second_estop = a->second_estop;
    m->reserved_inputs.size = 0u;
}

static void fill_odom(const oamr_uros_odom_t *o, uint64_t epoch_us)
{
    nav_msgs__msg__Odometry *m = &s_odom_msg;
    double half = o->yaw_rad * 0.5;
    stamp(&m->header.stamp, epoch_us);
    m->pose.pose.position.x = o->x_m;
    m->pose.pose.position.y = o->y_m;
    m->pose.pose.position.z = 0.0;
    m->pose.pose.orientation.x = 0.0;
    m->pose.pose.orientation.y = 0.0;
    m->pose.pose.orientation.z = sin(half);
    m->pose.pose.orientation.w = cos(half);
    m->twist.twist.linear.x = o->twist_valid ? (double)o->linear_mps : NAN;
    m->twist.twist.angular.z = o->twist_valid ? (double)o->angular_rps : NAN;
}

static void fill_imu(const oamr_uros_imu_t *imu, uint64_t epoch_us)
{
    sensor_msgs__msg__Imu *m = &s_imu_msg;
    stamp(&m->header.stamp, epoch_us);
    m->angular_velocity.x = (double)imu->gyro_rad_s[0];
    m->angular_velocity.y = (double)imu->gyro_rad_s[1];
    m->angular_velocity.z = (double)imu->gyro_rad_s[2];
    m->linear_acceleration.x = (double)imu->accel_m_s2[0];
    m->linear_acceleration.y = (double)imu->accel_m_s2[1];
    m->linear_acceleration.z = (double)imu->accel_m_s2[2];
}

static uint32_t s_pub_ok_acc;
static uint32_t s_pub_fail_acc;

static void publish_due(const oamr_uros_snapshot_t *snap, bool report)
{
    uint32_t ok = 0u;
    uint32_t failed = 0u;
    uint32_t i;
    const uint64_t now = snap->now_us;
    uint64_t epoch_now;
    uint64_t epoch_sample;
    if (!oamr_uros_time_stamp(&s_time, now, now, &epoch_now)) {
        return;
    }

#define PUB(idx, msg) ((rcl_publish(&s_pub[idx], (msg), NULL) == RCL_RET_OK) ? ok++ : failed++)
    if ((snap->status != NULL) && due(PUB_STATUS, now, s_cfg.status_period_ms)) {
        fill_status(snap->status, epoch_now);
        (void)PUB(PUB_STATUS, &s_status_msg);
    }
    if ((snap->aux != NULL) && due(PUB_AUX, now, s_cfg.aux_period_ms)) {
        fill_aux(snap->aux, epoch_now);
        (void)PUB(PUB_AUX, &s_aux_msg);
    }
    /* Odometry and IMU are published only while valid: no message is better
     * than a stale one (the consumers judge age from the stamp). */
    if (snap->odom.valid && due(PUB_ODOM, now, s_cfg.odom_period_ms) &&
        oamr_uros_time_sample(&s_time, true, snap->odom.stamp_us, now,
                             &s_last_sample_us[PUB_ODOM], &epoch_sample)) {
        fill_odom(&snap->odom, epoch_sample);
        (void)PUB(PUB_ODOM, &s_odom_msg);
    }
    if (snap->imu.valid && due(PUB_IMU, now, s_cfg.imu_period_ms) &&
        oamr_uros_time_sample(&s_time, true, snap->imu.stamp_us, now,
                             &s_last_sample_us[PUB_IMU], &epoch_sample)) {
        fill_imu(&snap->imu, epoch_sample);
        (void)PUB(PUB_IMU, &s_imu_msg);
    }
    if (due(PUB_RANGE0, now, s_cfg.range_period_ms)) {
        for (i = 0u; i < OAMR_UROS_RANGE_COUNT; ++i) {
            sensor_msgs__msg__Range *r = &s_range_msg[i];
            const oamr_uros_range_meta_t *meta = &s_cfg.range[i];
            bool known = snap->range[i].fresh && (meta->max_range_m > meta->min_range_m) &&
                         isfinite(snap->range[i].range_m);
            epoch_sample = epoch_now;
            if (known &&
                !oamr_uros_time_sample(&s_time, true, snap->range[i].stamp_us, now,
                                      &s_last_sample_us[PUB_RANGE0 + i], &epoch_sample)) {
                continue;
            }
            stamp(&r->header.stamp, epoch_sample);
            /* Unknown is NaN, never +Inf (free space). */
            r->range = known ? snap->range[i].range_m : NAN;
            (void)PUB(PUB_RANGE0 + i, r);
        }
    }
#ifdef OAMR_UROS_ZD
    if (snap->mag.valid && due(PUB_MAG, now, s_cfg.mag_period_ms) &&
        oamr_uros_time_sample(&s_time, true, snap->mag.stamp_us, now,
                             &s_last_sample_us[PUB_MAG], &epoch_sample)) {
        stamp(&s_mag_msg.header.stamp, epoch_sample);
        s_mag_msg.magnetic_field.x = (double)snap->mag.field_t[0];
        s_mag_msg.magnetic_field.y = (double)snap->mag.field_t[1];
        s_mag_msg.magnetic_field.z = (double)snap->mag.field_t[2];
        (void)PUB(PUB_MAG, &s_mag_msg);
    }
    if (snap->debug_valid && due(PUB_DBG_LEFT, now, s_cfg.debug_period_ms)) {
        const oamr_uros_vec3_t *v[3] = {&snap->debug_left, &snap->debug_right, &snap->debug_pwm};
        for (i = 0u; i < 3u; ++i) {
            s_dbg_msg[i].x = v[i]->x;
            s_dbg_msg[i].y = v[i]->y;
            s_dbg_msg[i].z = v[i]->z;
            (void)PUB(PUB_DBG_LEFT + i, &s_dbg_msg[i]);
        }
    }
#endif
#undef PUB
    s_pub_ok_acc += ok;
    s_pub_fail_acc += failed;
    if (report) {
        /* One report per period: the state machine counts failures per period. */
        oamr_uros_sm_published(&s_sm, s_pub_ok_acc, s_pub_fail_acc);
        s_pub_ok_acc = 0u;
        s_pub_fail_acc = 0u;
    }
}

/* ---- public ---- */
bool oamr_uros_app_init(const oamr_uros_config_t *config, const oamr_uros_transport_t *transport)
{
    s_ready = false;
    s_time = (oamr_uros_time_t){0};
    (void)memset(s_last_sample_us, 0, sizeof(s_last_sample_us));
    if ((config == NULL) || (transport == NULL) || (transport->write == NULL) ||
        (transport->read == NULL) || (config->node_name == NULL) ||
        (config->status_period_ms == 0u) || (config->aux_period_ms == 0u)) {
        return false;
    }
    s_cfg = *config;
#if defined(__unix__)
    if (s_cfg.monotonic_us == NULL) {
        s_cfg.monotonic_us = host_monotonic_us;
    }
#endif
    if (s_cfg.monotonic_us == NULL) {
        return false;
    }
#if defined(OAMR_UROS_ZD) && defined(OAMR_UROS_LAB_SERIAL_BUDGET)
    /* Limit the optional legacy debug topics on STM32 USART3. A zero
     * period still disables them. Other transports keep their settings. */
    if (s_cfg.debug_period_ms != 0u && s_cfg.debug_period_ms < 500u) {
        s_cfg.debug_period_ms = 500u;
    }
#endif
    s_tr = *transport;
    oamr_arena_init(&s_arena, s_arena_mem, sizeof(s_arena_mem));
    s_alloc.allocate = a_alloc;
    s_alloc.deallocate = a_free;
    s_alloc.reallocate = a_realloc;
    s_alloc.zero_allocate = a_zalloc;
    s_alloc.state = NULL;
    if (!rcutils_set_default_allocator(&s_alloc)) {
        return false;
    }
    messages_init();
    if (rmw_uros_set_custom_transport(s_tr.framing, NULL, t_open, t_close, t_write, t_read) !=
        RMW_RET_OK) {
        return false;
    }
    oamr_uros_sm_init(&s_sm);
    s_ready = true;
    return true;
}

bool oamr_uros_app_status_due(uint64_t now_us)
{
    return s_ready && (s_sm.state == OAMR_UROS_RUN) && s_pub_ok[PUB_STATUS] &&
           (now_us >= s_due_us[PUB_STATUS]);
}

bool oamr_uros_app_aux_due(uint64_t now_us)
{
    return s_ready && (s_sm.state == OAMR_UROS_RUN) && s_pub_ok[PUB_AUX] &&
           (now_us >= s_due_us[PUB_AUX]);
}

void oamr_uros_app_step(const oamr_uros_snapshot_t *snapshot, uint32_t spin_timeout_ms)
{
    bool period;
    oamr_uros_action_t action;
    if (!s_ready || (snapshot == NULL)) {
        return;
    }
    period = snapshot->now_us >= s_sm_next_us;
    if (!period) {
        /* Between periods: in RUN, serve the subscriber and the publishers
         * that are due; everything else waits for the next period. */
        if (s_sm.state == OAMR_UROS_RUN) {
            (void)rclc_executor_spin_some(&s_exec, RCL_MS_TO_NS(spin_timeout_ms));
            publish_due(snapshot, false);
        }
        return;
    }
    s_sm_next_us = snapshot->now_us + SM_PERIOD_US;
    action = oamr_uros_sm_step(&s_sm);
    switch (action) {
    case OAMR_UROS_DO_PING:
        oamr_uros_sm_ping(&s_sm, rmw_uros_ping_agent(s_cfg.ping_timeout_ms, 1u) == RMW_RET_OK);
        break;
    case OAMR_UROS_DO_CREATE:
        oamr_uros_sm_created(&s_sm, create_entities());
        if (s_sm.state == OAMR_UROS_DESTROY) {
            destroy_entities();
            oamr_uros_sm_destroyed(&s_sm);
        } else {
            sync_time();
        }
        break;
    case OAMR_UROS_DO_PUBLISH:
    case OAMR_UROS_DO_PUBLISH_PING:
        (void)rclc_executor_spin_some(&s_exec, RCL_MS_TO_NS(spin_timeout_ms));
        publish_due(snapshot, true);
        if (action == OAMR_UROS_DO_PUBLISH_PING) {
            bool answered = rmw_uros_ping_agent(s_cfg.ping_timeout_ms, 1u) == RMW_RET_OK;
            oamr_uros_sm_ping(&s_sm, answered);
            if (answered) {
                sync_time();
            } else if (s_sm.state == OAMR_UROS_DESTROY) {
                s_time = (oamr_uros_time_t){0};
            }
        }
        break;
    case OAMR_UROS_DO_DESTROY:
        destroy_entities();
        oamr_uros_sm_destroyed(&s_sm);
        break;
    case OAMR_UROS_DO_NOTHING:
    default:
        break;
    }
}

bool oamr_uros_app_connected(void)
{
    return s_ready && (s_sm.state == OAMR_UROS_RUN);
}

oamr_uros_report_t oamr_uros_app_report(void)
{
    oamr_uros_report_t r;
    r.state = s_sm.state;
    r.sessions = s_sm.sessions;
    r.losses = s_sm.losses;
    r.published = s_sm.published;
    r.publish_failures = s_sm.publish_failures;
    r.cmd_vel_received = s_cmd_rx;
    r.cmd_vel_rejected = s_cmd_bad;
    r.arena_high_water = (uint32_t)s_arena.high_water;
    r.arena_failures = s_arena.failures;
    return r;
}
