// Copyright (c) 2021 Juan Miguel Jimeno
// SPDX-License-Identifier: Apache-2.0
// Derived from linorobot2 firmware; substantially modified by OpenAMRobot in
// 2026 to use the portable C drive controller and real Teensy board adapter.
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif
#include <Arduino.h>
#include <micro_ros_platformio.h>
#include <stdio.h>
#include <time.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <micro_ros_utilities/string_utilities.h>
#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/magnetic_field.h>
#include <geometry_msgs/msg/twist.h>
#include <geometry_msgs/msg/vector3.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/float32_multi_array.h>

#include "config.h"
#include "syslog.h"
#include "imu.h"
#include "mag.h"
#include "lidar.h"
#include "wifis.h"
#include "ota.h"
#include "teensy_zd_board.h"
#include "teensy_zd_command.h"
#include "teensy_zd_budget.h"
#include "teensy_zd_imu_health.h"
#include <uxr/client/profile/transport/custom/custom_transport.h>

#ifndef NODE_NAME
#define NODE_NAME "linorobot_base_node"
#endif
#ifndef RCCHECK
#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if ((temp_rc != RCL_RET_OK)) { rclErrorLoop(); } }
#endif
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if ((temp_rc != RCL_RET_OK)) { ++teensy_zd.publish_errors; } }
#define EXECUTE_EVERY_N_MS(MS, X) do { \
  static volatile int64_t init = -1; \
  if (init == -1) { init = uxr_millis(); } \
  if (uxr_millis() - init > MS) { X; init = uxr_millis(); } \
} while (0)

static rcl_publisher_t odom_publisher;
static rcl_publisher_t imu_publisher;
static rcl_publisher_t mag_publisher;
static rcl_publisher_t debug_left_publisher;
static rcl_publisher_t debug_right_publisher;
static rcl_publisher_t debug_pwm_publisher;
static rcl_subscription_t twist_subscriber;
static rcl_subscription_t tune_subscriber;
static rcl_subscription_t enc_cal_subscriber;
static rcl_subscription_t enable_subscriber;
static rclc_executor_t executor;
static rclc_support_t support;
static rcl_allocator_t allocator;
static rcl_node_t node;

static nav_msgs__msg__Odometry odom_msg;
static sensor_msgs__msg__Imu imu_msg;
static sensor_msgs__msg__MagneticField mag_msg;
static geometry_msgs__msg__Twist twist_msg;
static geometry_msgs__msg__Twist tune_msg;
static geometry_msgs__msg__Vector3 debug_left_msg;
static geometry_msgs__msg__Vector3 debug_right_msg;
static geometry_msgs__msg__Vector3 debug_pwm_msg;
static std_msgs__msg__Float32MultiArray enc_cal_msg;
static std_msgs__msg__Bool enable_msg;
static float enc_cal_recv[2 * OAMR_ZD_CAL_BINS];
/* The pinned driver's calibrateGyro() adds onto the previous offset; this
 * subclass restarts it from zero for each attempt and exposes the result. */
class OamrImu : public IMU {
public:
    void recalibrate(double bias[3])
    {
        gyro_cal_.x = 0.0;
        gyro_cal_.y = 0.0;
        gyro_cal_.z = 0.0;
        calibrateGyro();
        bias[0] = gyro_cal_.x;
        bias[1] = gyro_cal_.y;
        bias[2] = gyro_cal_.z;
    }
};
static OamrImu imu;
static MAG mag;
static uint32_t next_control_us;
static bool publish_due;
static uint32_t last_publish_ms;
static uint32_t entities_ready;
static oamr_tlm_queue_t tlm;
static uint32_t last_ping_ms;
static uint32_t ping_misses;
static oamr_imu_backoff_t imu_backoff;
static oamr_imu_health_t imu_health;
static oamr_io_bound_t io_bound;

/* Telemetry in publication order; costs are worst-case bounds (T3). */
enum { TLM_ODOM, TLM_IMU, TLM_MAG, TLM_LEFT, TLM_RIGHT, TLM_PWM, TLM_COUNT };
static const uint32_t tlm_cost_us[TLM_COUNT] = {
    OAMR_COST_RELIABLE_2FRAG_US, OAMR_COST_RELIABLE_US, OAMR_COST_RELIABLE_US,
    OAMR_COST_BEST_EFFORT_US, OAMR_COST_BEST_EFFORT_US, OAMR_COST_BEST_EFFORT_US,
};

enum {
    ENTITY_SUPPORT = 1u << 0,
    ENTITY_NODE = 1u << 1,
    ENTITY_ODOM = 1u << 2,
    ENTITY_LEFT = 1u << 3,
    ENTITY_RIGHT = 1u << 4,
    ENTITY_PWM = 1u << 5,
    ENTITY_IMU = 1u << 6,
    ENTITY_MAG = 1u << 7,
    ENTITY_TWIST = 1u << 8,
    ENTITY_TUNE = 1u << 9,
    ENTITY_CAL = 1u << 10,
    ENTITY_ENABLE = 1u << 11,
    ENTITY_EXECUTOR = 1u << 12,
};
#define ENTITY_STEP(bit, fn) do { \
    rcl_ret_t rc_ = (fn); \
    if (rc_ != RCL_RET_OK) { teensy_zd_host_link(false); return false; } \
    entities_ready |= (bit); \
} while (0)

enum states { WAITING_AGENT, AGENT_AVAILABLE, AGENT_CONNECTED, AGENT_DISCONNECTED } state;

static double twist6(const geometry_msgs__msg__Twist *m, uint8_t i)
{
    static const double zero[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    if (m == NULL || i >= 6u) return zero[0];
    switch (i) {
    case 0: return m->linear.x;
    case 1: return m->linear.y;
    case 2: return m->linear.z;
    case 3: return m->angular.x;
    case 4: return m->angular.y;
    default: return m->angular.z;
    }
}

void twistCallback(const void *msgin)
{
    const geometry_msgs__msg__Twist *m = (const geometry_msgs__msg__Twist *)msgin;
    double t[6];
    for (uint8_t i = 0; i < 6; ++i) t[i] = twist6(m, i);
    /* Invalid twists are not valid session activity and never refresh the
     * command or host watchdog. A successful agent ping is handled separately. */
    teensy_zd_command_received(t);
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
}

void tuneCallback(const void *msgin)
{
    const geometry_msgs__msg__Twist *m = (const geometry_msgs__msg__Twist *)msgin;
    double t[6];
    for (uint8_t i = 0; i < 6; ++i) t[i] = twist6(m, i);
    teensy_zd_tune(t);
}

void encCalCallback(const void *msgin)
{
    const std_msgs__msg__Float32MultiArray *m =
        (const std_msgs__msg__Float32MultiArray *)msgin;
    if (m != NULL) teensy_zd_enc_cal(m->data.data, (uint32_t)m->data.size);
}

void enableCallback(const void *msgin)
{
    const std_msgs__msg__Bool *m = (const std_msgs__msg__Bool *)msgin;
    /* false is always accepted and acknowledges the latches so far. true is a
     * deliberate operator request; it does not itself issue a motor command
     * or bypass feedback checks. After any latch it is accepted only 200 ms or
     * more after such a false; while armed it is ignored (fix3.4). */
    teensy_zd_set_enabled(m != NULL && m->data);
}

#ifndef MICRO_ROS_TRANSPORT_ARDUINO_WIFI
/* Serial transport with whole-call deadlines (T3). The library version calls
 * Stream::readBytes(), whose timeout restarts for every byte, and a blocking
 * write that can wait 120 ms for a stalled host. Here a read returns what has
 * arrived, or nothing once the caller's timeout has elapsed since entry; a
 * write sends what fits within OAMR_UROS_WRITE_DEADLINE_US. In connected mode
 * every call also stops at the shared deadline io_bound (next control tick
 * minus the margin), so one XRCE operation of many calls cannot overrun the
 * tick (teensy_zd_budget.h). Partial transfers are handled by the XRCE
 * framing layer. */
static int stream_room(void *ctx) { return ((Stream *)ctx)->availableForWrite(); }
static size_t stream_write(void *ctx, const uint8_t *buf, size_t len)
{
    return ((Stream *)ctx)->write(buf, len);
}
static int stream_read_byte(void *ctx)
{
    Stream *stream = (Stream *)ctx;
    return stream->available() > 0 ? stream->read() : -1;
}
static uint32_t stream_now_us(void *ctx)
{
    (void)ctx;
    return micros();
}
static oamr_io_port_t stream_port(Stream *stream)
{
    oamr_io_port_t p;
    p.ctx = stream;
    p.room = stream_room;
    p.write = stream_write;
    p.read_byte = stream_read_byte;
    p.now_us = stream_now_us;
    return p;
}

static bool oamr_transport_open(struct uxrCustomTransport *transport)
{
    (void)transport;
    return true;
}

static bool oamr_transport_close(struct uxrCustomTransport *transport)
{
    (void)transport;
    return true;
}

static size_t oamr_transport_write(struct uxrCustomTransport *transport, const uint8_t *buf,
                                   size_t len, uint8_t *errcode)
{
    const oamr_io_port_t port = stream_port((Stream *)transport->args);
    return oamr_io_write(&port, &io_bound, buf, len, OAMR_UROS_WRITE_DEADLINE_US, errcode);
}

static size_t oamr_transport_read(struct uxrCustomTransport *transport, uint8_t *buf, size_t len,
                                  int timeout, uint8_t *errcode)
{
    const oamr_io_port_t port = stream_port((Stream *)transport->args);
    const uint32_t wait_us = timeout > 0 ? (uint32_t)timeout * 1000u : 0u;
    return oamr_io_read(&port, &io_bound, buf, len, wait_us, errcode);
}
#endif

/* micro-ROS reads the board clock through clock_gettime() (micro_ros_platformio's
 * micros() implementation); the firmware must not override or call it. Stamps
 * are the agent epoch once the session is synchronised, otherwise zero. */
static struct timespec getTime(void)
{
    struct timespec tp = {0};
    if (rmw_uros_epoch_synchronized()) {
        int64_t ns = rmw_uros_epoch_nanos();
        tp.tv_sec = (time_t)(ns / 1000000000LL);
        tp.tv_nsec = (long)(ns % 1000000000LL);
    }
    return tp;
}

/* Epoch stamp of a board sample taken age_us ago (zero when unsynchronised). */
static struct timespec sampleTime(uint64_t age_us)
{
    struct timespec tp = {0};
    if (rmw_uros_epoch_synchronized()) {
        int64_t ns = rmw_uros_epoch_nanos() - (int64_t)age_us * 1000LL;
        if (ns < 0) ns = 0;
        tp.tv_sec = (time_t)(ns / 1000000000LL);
        tp.tv_nsec = (long)(ns % 1000000000LL);
    }
    return tp;
}

/* Reads the sensors and fills one telemetry cycle; published by telemetryStep(). */
static void prepareTelemetry(void)
{
    oamr_zd_debug_t debug;
    oamr_zd_odom_t odom;
    uint64_t odom_age_us = 0u;
    struct timespec stamp = getTime();
    struct timespec odom_stamp;
    bool odom_fresh;
    bool imu_ok = false;
    teensy_zd_debug(&debug);
    odom_fresh = teensy_zd_odom_take(&odom, &odom_age_us);
    odom_stamp = sampleTime(odom_age_us);

    /* T7: publish an IMU sample only if every I2C read behind it returned
     * its full length. T3: the read runs in the foreground, which can no
     * longer delay the control tick; one read slower than 2 ms (Wire
     * timeouts are > 50 ms on a bus fault) suspends IMU reads for 1 s. */
    if (!oamr_imu_backoff_blocks(&imu_backoff, millis())) {
        const uint32_t mark = oamr_i2c_mark(&teensy_zd_i2c);
        const uint32_t t0 = micros();
        bool read_ok;
        imu_msg = imu.getData();
        read_ok = oamr_i2c_clean_since(&teensy_zd_i2c, mark);
        if (micros() - t0 > OAMR_COST_SENSOR_READ_US) {
            oamr_imu_backoff_start(&imu_backoff, millis());
            read_ok = false;
        }
        {
            /* Item 7: per-axis stale, range, warm-up and calibration checks. */
            const double v[6] = {
                imu_msg.angular_velocity.x, imu_msg.angular_velocity.y,
                imu_msg.angular_velocity.z, imu_msg.linear_acceleration.x,
                imu_msg.linear_acceleration.y, imu_msg.linear_acceleration.z,
            };
            imu_ok = oamr_imu_health_sample(&imu_health, v, read_ok);
        }
    }
    /* REP 145: this message carries no orientation estimate. */
    imu_msg.orientation_covariance[0] = -1.0;
    if (oamr_imu_recovery_due(&imu_health, millis()) &&
        oamr_budget_allows(micros(), next_control_us, OAMR_COST_IMU_RECOVERY_US)) {
        /* Bounded recovery: bus and sensor restart, calibration kept. */
        oamr_imu_recovery_done(&imu_health, millis(), imu.startSensor());
        teensy_zd_wire_restarted(); /* fix3.3: safe levels again unless driving */
    }
    mag_msg = mag.getData();
    imu_msg.header.stamp.sec = stamp.tv_sec;
    imu_msg.header.stamp.nanosec = stamp.tv_nsec;
    mag_msg.header.stamp.sec = stamp.tv_sec;
    mag_msg.header.stamp.nanosec = stamp.tv_nsec;

    (void)memset(&odom_msg, 0, sizeof(odom_msg));
    odom_msg.header.stamp.sec = odom_stamp.tv_sec;
    odom_msg.header.stamp.nanosec = odom_stamp.tv_nsec;
    odom_msg.header.frame_id.data = (char *)"odom";
    odom_msg.header.frame_id.size = strlen("odom");
    odom_msg.header.frame_id.capacity = odom_msg.header.frame_id.size + 1;
    odom_msg.child_frame_id.data = (char *)"base_footprint";
    odom_msg.child_frame_id.size = strlen("base_footprint");
    odom_msg.child_frame_id.capacity = odom_msg.child_frame_id.size + 1;
    odom_msg.pose.pose.position.x = odom.x_m;
    odom_msg.pose.pose.position.y = odom.y_m;
    odom_msg.pose.pose.orientation.z = sin(odom.yaw_rad * 0.5);
    odom_msg.pose.pose.orientation.w = cos(odom.yaw_rad * 0.5);
    odom_msg.twist.twist.linear.x = odom.linear_mps;
    odom_msg.twist.twist.angular.z = odom.angular_rps;

    debug_left_msg.x = debug.wheel[0].target_rpm;
    debug_left_msg.y = debug.wheel[0].measured_rpm;
    debug_left_msg.z = debug.wheel[0].counts;
    debug_right_msg.x = debug.wheel[1].target_rpm;
    debug_right_msg.y = debug.wheel[1].measured_rpm;
    debug_right_msg.z = debug.wheel[1].counts;
    debug_pwm_msg.x = debug.pwm[0];
    debug_pwm_msg.y = debug.pwm[1];
    debug_pwm_msg.z = teensy_zd_outputs_enabled() ? 1.0 : 0.0;
    {
        /* Only a new valid sample is published; a cached pose is never restamped. */
        uint32_t mask = (1u << TLM_LEFT) | (1u << TLM_RIGHT) | (1u << TLM_PWM);
#ifndef USE_FAKE_MAG
        mask |= 1u << TLM_MAG;
#endif
        if (imu_ok) mask |= 1u << TLM_IMU;
        if (odom_fresh) mask |= 1u << TLM_ODOM;
        oamr_tlm_load(&tlm, mask);
    }
}

/* Publishes at most one pending message, only if its worst-case bound ends
 * before the next control tick. */
static void telemetryStep(void)
{
    switch (oamr_tlm_next(&tlm, micros(), next_control_us, tlm_cost_us, TLM_COUNT)) {
    case TLM_ODOM: RCSOFTCHECK(rcl_publish(&odom_publisher, &odom_msg, NULL)); break;
    case TLM_IMU: RCSOFTCHECK(rcl_publish(&imu_publisher, &imu_msg, NULL)); break;
#ifndef USE_FAKE_MAG
    case TLM_MAG: RCSOFTCHECK(rcl_publish(&mag_publisher, &mag_msg, NULL)); break;
#endif
    case TLM_LEFT: RCSOFTCHECK(rcl_publish(&debug_left_publisher, &debug_left_msg, NULL)); break;
    case TLM_RIGHT: RCSOFTCHECK(rcl_publish(&debug_right_publisher, &debug_right_msg, NULL)); break;
    case TLM_PWM: RCSOFTCHECK(rcl_publish(&debug_pwm_publisher, &debug_pwm_msg, NULL)); break;
    default: break;
    }
}

static bool createEntities(void)
{
    rcl_ret_t rc;
    entities_ready = 0u;
    syslog(LOG_INFO, "%s %lu", __FUNCTION__, millis());
    allocator = rcl_get_default_allocator();
    ENTITY_STEP(ENTITY_SUPPORT, rclc_support_init(&support, 0, NULL, &allocator));
    ENTITY_STEP(ENTITY_NODE, rclc_node_init_default(&node, NODE_NAME, "", &support));
    ENTITY_STEP(ENTITY_ODOM, rclc_publisher_init_default(&odom_publisher, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom/unfiltered"));
    ENTITY_STEP(ENTITY_LEFT, rclc_publisher_init_best_effort(&debug_left_publisher, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3), "debug/left"));
    ENTITY_STEP(ENTITY_RIGHT, rclc_publisher_init_best_effort(&debug_right_publisher, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3), "debug/right"));
    ENTITY_STEP(ENTITY_PWM, rclc_publisher_init_best_effort(&debug_pwm_publisher, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3), "debug/pwm"));
    ENTITY_STEP(ENTITY_IMU, rclc_publisher_init_default(&imu_publisher, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "imu/data_raw"));
#ifndef USE_FAKE_MAG
    ENTITY_STEP(ENTITY_MAG, rclc_publisher_init_default(&mag_publisher, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, MagneticField), "imu/mag"));
#endif
    ENTITY_STEP(ENTITY_TWIST, rclc_subscription_init_default(&twist_subscriber, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));
    ENTITY_STEP(ENTITY_TUNE, rclc_subscription_init_default(&tune_subscriber, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "debug/tune"));
    ENTITY_STEP(ENTITY_CAL, rclc_subscription_init_default(&enc_cal_subscriber, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "debug/enc_cal"));
    ENTITY_STEP(ENTITY_ENABLE, rclc_subscription_init_default(&enable_subscriber, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "debug/enable"));
    enc_cal_msg.data.data = enc_cal_recv;
    enc_cal_msg.data.capacity = 2 * OAMR_ZD_CAL_BINS;
    enc_cal_msg.data.size = 0;
    enc_cal_msg.layout.dim.data = NULL;
    enc_cal_msg.layout.dim.capacity = 0;
    enc_cal_msg.layout.dim.size = 0;
    executor = rclc_executor_get_zero_initialized_executor();
    ENTITY_STEP(ENTITY_EXECUTOR, rclc_executor_init(&executor, &support.context, 4, &allocator));
    ENTITY_STEP(0u, rclc_executor_add_subscription(&executor, &twist_subscriber, &twist_msg,
        twistCallback, ON_NEW_DATA));
    ENTITY_STEP(0u, rclc_executor_add_subscription(&executor, &tune_subscriber, &tune_msg,
        tuneCallback, ON_NEW_DATA));
    ENTITY_STEP(0u, rclc_executor_add_subscription(&executor, &enc_cal_subscriber, &enc_cal_msg,
        encCalCallback, ON_NEW_DATA));
    ENTITY_STEP(0u, rclc_executor_add_subscription(&executor, &enable_subscriber, &enable_msg,
        enableCallback, ON_NEW_DATA));
    /* Bound each reliable publication's delivery-confirmation wait (default
     * 1 s). QoS and topics are unchanged; an unconfirmed sample is counted in
     * publish_errors and the reliable stream keeps retransmitting it. */
    ENTITY_STEP(0u, rmw_uros_set_publisher_session_timeout(
        rcl_publisher_get_rmw_handle(&odom_publisher), OAMR_UROS_PUBLISH_TIMEOUT_MS));
    ENTITY_STEP(0u, rmw_uros_set_publisher_session_timeout(
        rcl_publisher_get_rmw_handle(&imu_publisher), OAMR_UROS_PUBLISH_TIMEOUT_MS));
#ifndef USE_FAKE_MAG
    ENTITY_STEP(0u, rmw_uros_set_publisher_session_timeout(
        rcl_publisher_get_rmw_handle(&mag_publisher), OAMR_UROS_PUBLISH_TIMEOUT_MS));
#endif
    oamr_tlm_load(&tlm, 0u);
    last_ping_ms = millis();
    ping_misses = 0u;
    rc = rmw_uros_sync_session(1000);
    if (rc != RCL_RET_OK || !rmw_uros_epoch_synchronized()) {
        teensy_zd_host_link(false);
        return false;
    }
    digitalWrite(LED_PIN, HIGH);
    return true;
}

static void destroyEntities(void)
{
    /* Safe after a partial create: only successfully initialised entities. */
    teensy_zd_host_link(false);
    if ((entities_ready & ENTITY_SUPPORT) != 0u) {
        rmw_context_t *context = rcl_context_get_rmw_context(&support.context);
        (void)rmw_uros_set_context_entity_destroy_session_timeout(context, 0);
    }
    if ((entities_ready & ENTITY_EXECUTOR) != 0u) RCSOFTCHECK(rclc_executor_fini(&executor));
    if ((entities_ready & ENTITY_ENABLE) != 0u)
        RCSOFTCHECK(rcl_subscription_fini(&enable_subscriber, &node));
    if ((entities_ready & ENTITY_CAL) != 0u)
        RCSOFTCHECK(rcl_subscription_fini(&enc_cal_subscriber, &node));
    if ((entities_ready & ENTITY_TUNE) != 0u)
        RCSOFTCHECK(rcl_subscription_fini(&tune_subscriber, &node));
    if ((entities_ready & ENTITY_TWIST) != 0u)
        RCSOFTCHECK(rcl_subscription_fini(&twist_subscriber, &node));
#ifndef USE_FAKE_MAG
    if ((entities_ready & ENTITY_MAG) != 0u) RCSOFTCHECK(rcl_publisher_fini(&mag_publisher, &node));
#endif
    if ((entities_ready & ENTITY_IMU) != 0u) RCSOFTCHECK(rcl_publisher_fini(&imu_publisher, &node));
    if ((entities_ready & ENTITY_PWM) != 0u) RCSOFTCHECK(rcl_publisher_fini(&debug_pwm_publisher, &node));
    if ((entities_ready & ENTITY_RIGHT) != 0u)
        RCSOFTCHECK(rcl_publisher_fini(&debug_right_publisher, &node));
    if ((entities_ready & ENTITY_LEFT) != 0u)
        RCSOFTCHECK(rcl_publisher_fini(&debug_left_publisher, &node));
    if ((entities_ready & ENTITY_ODOM) != 0u) RCSOFTCHECK(rcl_publisher_fini(&odom_publisher, &node));
    if ((entities_ready & ENTITY_NODE) != 0u) RCSOFTCHECK(rcl_node_fini(&node));
    if ((entities_ready & ENTITY_SUPPORT) != 0u) RCSOFTCHECK(rclc_support_fini(&support));
    entities_ready = 0u;
    digitalWrite(LED_PIN, HIGH);
}

void setup(void)
{
    /* Motor pins inactive and the fault kill installed before any other setup work. */
    teensy_zd_board_safe_start();
    pinMode(LED_PIN, OUTPUT);
    /* Motor outputs are made inactive before any IMU, transport or agent work. */
    teensy_zd_board_setup();
    Serial.begin(BAUDRATE);
#ifdef ESP32
    Serial.setRxBufferSize(1024);
#endif
#ifdef BOARD_INIT
    BOARD_INIT
#else
    Wire.begin();
#endif
    initWifis();
    initOta();
    /* Sensor start without the driver's own (accumulating) calibration, then
     * up to three pairs of clean 40-sample calibrations: accepted only with no
     * short I2C read, |bias| <= 0.15 rad/s and both results within 0.01 rad/s
     * (teensy_zd_imu_health.h). Otherwise no IMU sample is ever published. */
    const bool imu_up = imu.startSensor();
    bool cal_ok = false;
    for (uint32_t attempt = 0; imu_up && !cal_ok && attempt < 3u; ++attempt) {
        double b1[3];
        double b2[3];
        const uint32_t cal_mark = oamr_i2c_mark(&teensy_zd_i2c);
        imu.recalibrate(b1);
        imu.recalibrate(b2);
        cal_ok = oamr_imu_cal_accept(b1, b2, teensy_zd_i2c.short_reads - cal_mark);
    }
    oamr_imu_health_init(&imu_health, cal_ok);
    if (!imu_up) {
        Serial.println("IMU init failed");
        syslog(LOG_INFO, "%s IMU init failed %lu", __FUNCTION__, millis());
        while (true) { flashLED(3); runWifis(); runOta(); }
    }
    if (!mag.init()) {
        Serial.println("MAG init failed");
        syslog(LOG_INFO, "%s MAG init failed %lu", __FUNCTION__, millis());
        while (true) { flashLED(4); runWifis(); runOta(); }
    }
    initLidar();
#ifdef MICRO_ROS_TRANSPORT_ARDUINO_WIFI
    static struct micro_ros_agent_locator locator;
    locator.address = AGENT_IP;
    locator.port = AGENT_PORT;
    rmw_uros_set_custom_transport(false, (void *)&locator, platformio_transport_open,
        platformio_transport_close, platformio_transport_write, platformio_transport_read);
#else
    rmw_uros_set_custom_transport(true, (void *)static_cast<Stream *>(&Serial), oamr_transport_open,
        oamr_transport_close, oamr_transport_write, oamr_transport_read);
#endif
#ifdef BOARD_INIT_LATE
    BOARD_INIT_LATE
#endif
    next_control_us = micros();
    syslog(LOG_INFO, "%s Ready %lu", __FUNCTION__, millis());
}

void loop(void)
{
    /* The control tick runs in its own interrupt (teensy_zd_board.cpp, T3);
     * nothing here can delay it. next_control_us is only the 20 ms frame that
     * paces telemetry and bounds each connected pass's transport I/O. Once
     * enabled, a loop silent for 100 ms is latched neutral by the safety PIT
     * (cause bit 8). */
    teensy_zd_foreground_alive();
    {
        static uint32_t frame_start_us;
        const uint32_t pass_us = micros();
        if ((uint32_t)(pass_us - frame_start_us) >= OAMR_ZD_LAB_CONTROL_PERIOD_US) {
            frame_start_us = pass_us;
            next_control_us = pass_us + OAMR_ZD_LAB_CONTROL_PERIOD_US;
        }
    }
    if (state == AGENT_CONNECTED && (uint32_t)(millis() - last_publish_ms) >= 20u) {
        last_publish_ms = millis();
        publish_due = true;
    }

    switch (state) {
    case WAITING_AGENT:
        EXECUTE_EVERY_N_MS(500,
            state = (RMW_RET_OK == rmw_uros_ping_agent(100, 1)) ? AGENT_AVAILABLE : WAITING_AGENT;);
        break;
    case AGENT_AVAILABLE:
        syslog(LOG_INFO, "%s agent available %lu", __FUNCTION__, millis());
        state = createEntities() ? AGENT_CONNECTED : WAITING_AGENT;
        if (state == WAITING_AGENT) destroyEntities();
        else teensy_zd_host_link(true);
        break;
    case AGENT_CONNECTED:
        /* Each blocking step runs only if its estimate ends before the next
         * 20 ms telemetry frame; otherwise it waits for a later pass. Every
         * transport call also stops at the frame deadline. The control tick
         * itself runs in its own IRQ and does not wait for any of this (T3). */
        oamr_io_bound_to_tick(&io_bound, next_control_us);
#ifndef USE_STAY_CONNECTED
        if ((uint32_t)(millis() - last_ping_ms) > 200u &&
            oamr_budget_allows(micros(), next_control_us, OAMR_COST_PING_US)) {
            bool ping_ok = RMW_RET_OK == rmw_uros_ping_agent(OAMR_UROS_PING_TIMEOUT_MS, 1);
            last_ping_ms = millis();
            if (ping_ok) teensy_zd_host_activity();
            if (oamr_ping_lost(&ping_misses, ping_ok)) state = AGENT_DISCONNECTED;
        }
#endif
        if (state == AGENT_CONNECTED &&
            oamr_budget_allows(micros(), next_control_us, OAMR_COST_SPIN_US)) {
            rcl_ret_t spin_rc = rclc_executor_spin_some(&executor, RCL_MS_TO_NS(1));
            if (spin_rc != RCL_RET_OK && spin_rc != RCL_RET_TIMEOUT) {
                state = AGENT_DISCONNECTED;
                teensy_zd_host_link(false);
            } else {
                if (publish_due &&
                    oamr_budget_allows(micros(), next_control_us, OAMR_COST_SENSOR_READ_US)) {
                    publish_due = false;
                    prepareTelemetry();
                }
                telemetryStep();
            }
        }
        oamr_io_unbound(&io_bound);
        break;
    case AGENT_DISCONNECTED:
        syslog(LOG_INFO, "%s agent disconnected %lu", __FUNCTION__, millis());
        teensy_zd_host_link(false);
        destroyEntities();
        state = WAITING_AGENT;
        break;
    default:
        break;
    }
    runWifis();
    runOta();
#ifdef BOARD_LOOP
    BOARD_LOOP
#endif
}

void rclErrorLoop(void)
{
    teensy_zd_host_link(false);
    while (true) flashLED(2); /* the control IRQ keeps sampling; outputs disarmed */
}

void flashLED(int n_times)
{
    for (int i = 0; i < n_times; ++i) {
        digitalWrite(LED_PIN, HIGH);
        delay(150);
        digitalWrite(LED_PIN, LOW);
        delay(150);
    }
    delay(1000);
}
