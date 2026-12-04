/* SPDX-License-Identifier: MIT */
/* Standalone host fixture, using the pinned message builders and serializers. */
#include "../../firmware/uros/src/uros_app.c"

#include "oamr/uros_h723_serial.h"

#include <assert.h>
#include <stdio.h>
#include <rosidl_typesupport_microxrcedds_c/message_type_support.h>
#include "stream_framing_protocol.h"

#define TYPESUPPORT(pkg, type) \
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_microxrcedds_c, pkg, msg, type)

const rosidl_message_type_support_t *TYPESUPPORT(openamr_base_msgs, BaseStatus)(void);
const rosidl_message_type_support_t *TYPESUPPORT(openamr_base_msgs, BaseAuxStatus)(void);
const rosidl_message_type_support_t *TYPESUPPORT(nav_msgs, Odometry)(void);
const rosidl_message_type_support_t *TYPESUPPORT(sensor_msgs, Imu)(void);
const rosidl_message_type_support_t *TYPESUPPORT(sensor_msgs, Range)(void);
const rosidl_message_type_support_t *TYPESUPPORT(geometry_msgs, Vector3)(void);
const rosidl_message_type_support_t *TYPESUPPORT(geometry_msgs, Twist)(void);

static size_t count_bytes(void *arg, const uint8_t *buffer, size_t size, uint8_t *error)
{
    size_t *count = arg;
    (void)buffer;
    (void)error;
    *count += size;
    return size;
}

typedef struct {
    size_t actual;
    size_t maximum;
    size_t coincident;
} wire_total_t;

static void measure(wire_total_t *total, const char *name, const void *message,
                    const rosidl_message_type_support_t *type, unsigned hz)
{
    uint8_t frame[1024] = {0x81u, 0x80u, 0x19u, 0u, 0u, 1u, 2u, 3u, 7u, 0u, 0u, 0u};
    const size_t xrce_overhead = 12u;
    ucdrBuffer buffer;
    const message_type_support_callbacks_t *cb = type->data;
    ucdr_init_buffer(&buffer, frame + xrce_overhead, sizeof(frame) - xrce_overhead);
    assert(cb->cdr_serialize(message, &buffer));
    size_t cdr_size = ucdr_buffer_length(&buffer);
    assert(cdr_size <= cb->get_serialized_size(message));
    size_t payload_size = xrce_overhead + cdr_size;
    frame[10] = (uint8_t)(cdr_size & 0xFFu);
    frame[11] = (uint8_t)(cdr_size >> 8u);
    size_t wire_size = 0u;
    uint8_t error = 0u;
    uxrFramingIO framing;
    uxr_init_framing_io(&framing, 0u);
    assert(uxr_write_framed_msg(&framing, count_bytes, &wire_size, frame, payload_size, 0u, &error)
           == payload_size);
    /* One start flag, four address/length bytes, two CRC bytes. Each byte
     * other than the start flag may need an escape byte. */
    size_t worst = 1u + 2u * (payload_size + 6u);
    printf("%-13s %3u Hz %4zu CDR %4zu wire %4zu worst\n", name, hz, cdr_size, wire_size, worst);
    total->actual += wire_size * hz;
    total->maximum += worst * hz;
    total->coincident += worst;
}

int main(int argc, char **argv)
{
    bool option_b = argc == 2 && strcmp(argv[1], "B") == 0;
    s_cfg.controller_id = option_b ? "stm32h723_base_zd" : "stm32h723_base";
    s_cfg.firmware_version = "0123456789ab";
    messages_init();
    const uint64_t epoch = UINT64_C(1700000000000000);
    oamr_bs_status_t status = {.fault_count = OAMR_BS_MAX_FAULTS,
                               .subsystem_count = OAMR_BS_MAX_SUBSYSTEMS};
    for (unsigned i = 0u; i < OAMR_BS_MAX_FAULTS; ++i) {
        status.faults[i].code = (uint16_t)(i + 1u);
        status.faults[i].condition_active = true;
        status.faults[i].inhibits_motion = true;
    }
    const oamr_bs_aux_t aux = {0};
    const oamr_uros_odom_t odom = {.x_m = 0.12, .yaw_rad = 0.04, .twist_valid = true};
    const oamr_uros_imu_t imu = {.valid = true, .accel_m_s2 = {0.01F, -0.02F, 9.81F},
                                .gyro_rad_s = {0.01F, 0.02F, -0.03F}};
    const geometry_msgs__msg__Vector3 debug = {.x = 35.2, .y = 34.8, .z = 1024.0};
    geometry_msgs__msg__Twist command = {.linear = {.x = 0.20}, .angular = {.z = 0.10}};

    fill_status(&status, epoch);
    fill_aux(&aux, epoch);
    fill_odom(&odom, epoch);
    fill_imu(&imu, epoch);
    wire_total_t tx = {0}, rx = {0};
    measure(&tx, "base/status", &s_status_msg, TYPESUPPORT(openamr_base_msgs, BaseStatus)(),
            1000u / OAMR_H723_STATUS_PERIOD_MS);
    measure(&tx, "base/aux", &s_aux_msg, TYPESUPPORT(openamr_base_msgs, BaseAuxStatus)(),
            1000u / OAMR_H723_AUX_PERIOD_MS);
    measure(&tx, "odom", &s_odom_msg, TYPESUPPORT(nav_msgs, Odometry)(),
            1000u / OAMR_H723_ODOM_PERIOD_MS);
    measure(&tx, "imu", &s_imu_msg, TYPESUPPORT(sensor_msgs, Imu)(),
            1000u / OAMR_H723_IMU_PERIOD_MS);
    for (unsigned i = 0u; i < OAMR_UROS_RANGE_COUNT; ++i) {
        stamp(&s_range_msg[i].header.stamp, epoch);
        s_range_msg[i].range = NAN;
        measure(&tx, k_range_frame[i], &s_range_msg[i], TYPESUPPORT(sensor_msgs, Range)(),
            1000u / OAMR_H723_RANGE_PERIOD_MS);
    }
    if (option_b) {
        for (unsigned i = 0u; i < 3u; ++i) {
            measure(&tx, "B debug", &debug, TYPESUPPORT(geometry_msgs, Vector3)(),
            1000u / OAMR_H723_DEBUG_PERIOD_MS);
        }
    }
    measure(&rx, "cmd_vel", &command, TYPESUPPORT(geometry_msgs, Twist)(), 50u);
    printf("TX %zu B/s, worst %zu B/s, coincident %zu bytes; RX %zu B/s, worst %zu B/s\n",
           tx.actual, tx.maximum, tx.coincident, rx.actual, rx.maximum);
    return tx.maximum > 8064u || rx.maximum > 8064u;
}
