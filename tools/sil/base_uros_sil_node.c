/* SPDX-License-Identifier: MIT */
/*
 * Host SIL node for the base controller I/O path: the real drive core and
 * ZLAC backend on vcan (drive bus), the CTL-017 lift link on a second vcan
 * (lift bus), the I8 base status builder and the micro-ROS application
 * (firmware/uros/src/uros_app.c) over UDP to a micro-ROS agent.
 *
 * PR 1 exactly: no permit provider, so the drive stays disabled whatever
 * /cmd_vel says. Sensors that this node cannot see (IMU, ranges) are fed
 * from stdin so the tests can make them fresh, stale or absent.
 *
 * Usage: base_uros_sil_node [--drive-if vcan0] [--lift-if vcan1]
 *                           [--agent 127.0.0.1] [--port 8888]
 * stdin, one command per line:
 *   imu <gx> <gy> <gz> <ax> <ay> <az>   fresh IMU sample, stamped now
 *   range <idx> <metres>                fresh range sample, stamped now
 *   quit
 * stdout: one JSON line per second with link and drive counters.
 */
#define _GNU_SOURCE
#include "oamr/base_status.h"
#include "oamr/drive_control.h"
#include "oamr/lift_link.h"
#include "oamr/uros_app.h"
#include "oamr/zlac_backend.h"

#include <arpa/inet.h>
#include <errno.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <math.h>
#include <net/if.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#define IMU_FRESH_US 20000u   /* firmware owner decision: IMU 20 ms */
#define RANGE_FRESH_US 150000u /* firmware owner decision: range 150 ms */
#define CMD_TIMEOUT_MS 200u    /* label only; the decision is lane H */

static int drive_fd = -1;
static int lift_fd = -1;
static int udp_fd = -1;
static struct sockaddr_in agent_addr;
static unsigned long drive_tx;
static oamr_drive_control_t control;
static unsigned long cmd_vel_rc[8];

static uint64_t mono_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u + 1u;
}

static int open_can(const char *ifname)
{
    struct sockaddr_can addr;
    struct ifreq ifr;
    int fd;
    if (strncmp(ifname, "vcan", 4) != 0) {
        fprintf(stderr, "vcan interfaces only\n");
        return -1;
    }
    fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd < 0) {
        return -1;
    }
    memset(&ifr, 0, sizeof(ifr));
    strncpy(ifr.ifr_name, ifname, IFNAMSIZ - 1);
    if (ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
        close(fd);
        return -1;
    }
    memset(&addr, 0, sizeof(addr));
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        close(fd);
        return -1;
    }
    return fd;
}

static bool drive_send(void *ctx, const oamr_co_frame_t *f)
{
    struct can_frame cf;
    (void)ctx;
    memset(&cf, 0, sizeof(cf));
    cf.can_id = f->id;
    cf.can_dlc = f->dlc;
    memcpy(cf.data, f->data, f->dlc);
    if (write(drive_fd, &cf, sizeof(cf)) != (ssize_t)sizeof(cf)) {
        return false;
    }
    drive_tx++;
    return true;
}

/* ---- UDP transport for micro-ROS ---- */
static bool u_open(void *ctx)
{
    (void)ctx;
    udp_fd = socket(AF_INET, SOCK_DGRAM, 0);
    return udp_fd >= 0;
}
static bool u_close(void *ctx)
{
    (void)ctx;
    if (udp_fd >= 0) {
        close(udp_fd);
    }
    udp_fd = -1;
    return true;
}
static size_t u_write(void *ctx, const uint8_t *buf, size_t len, uint8_t *err)
{
    ssize_t n;
    (void)ctx;
    n = sendto(udp_fd, buf, len, 0, (const struct sockaddr *)&agent_addr, sizeof(agent_addr));
    if (n < 0) {
        *err = 1u;
        return 0u;
    }
    return (size_t)n;
}
static size_t u_read(void *ctx, uint8_t *buf, size_t len, int timeout_ms, uint8_t *err)
{
    struct pollfd p = {udp_fd, POLLIN, 0};
    ssize_t n;
    (void)ctx;
    if (poll(&p, 1, timeout_ms < 0 ? 0 : timeout_ms) <= 0) {
        return 0u;
    }
    n = recv(udp_fd, buf, len, 0);
    if (n < 0) {
        *err = 1u;
        return 0u;
    }
    return (size_t)n;
}

static void on_cmd_vel(float v, float w, void *ctx)
{
    oamr_twist_t t = {v, w};
    int rc;
    (void)ctx;
    rc = (int)oamr_drive_control_set_command(&control, &t, mono_us());
    cmd_vel_rc[(rc >= 0 && rc < 8) ? rc : 7]++;
    printf("{\"cmd_vel\":[%.4f,%.4f],\"rc\":%d}\n", (double)v, (double)w, rc);
}

static void read_can(int fd, oamr_zlac_backend_t *backend, oamr_lift_link_t *lift)
{
    struct can_frame cf;
    if (read(fd, &cf, sizeof(cf)) != (ssize_t)sizeof(cf) || (cf.can_id & CAN_RTR_FLAG) != 0u) {
        return;
    }
    if (backend != NULL) {
        oamr_co_frame_t f;
        memset(&f, 0, sizeof(f));
        f.extended = (cf.can_id & CAN_EFF_FLAG) != 0u;
        f.id = cf.can_id & (f.extended ? CAN_EFF_MASK : CAN_SFF_MASK);
        f.dlc = cf.can_dlc;
        memcpy(f.data, cf.data, cf.can_dlc <= 8 ? cf.can_dlc : 8);
        (void)oamr_zlac_backend_on_frame(backend, &f, mono_us());
    }
    if (lift != NULL) {
        oamr_can_frame_t f;
        memset(&f, 0, sizeof(f));
        f.id_type = (cf.can_id & CAN_EFF_FLAG) != 0u ? OAMR_CAN_ID_EXTENDED : OAMR_CAN_ID_STANDARD;
        f.id = cf.can_id & ((cf.can_id & CAN_EFF_FLAG) != 0u ? CAN_EFF_MASK : CAN_SFF_MASK);
        f.dlc = cf.can_dlc <= 8 ? cf.can_dlc : 8;
        memcpy(f.data, cf.data, f.dlc);
        (void)oamr_lift_link_rx(lift, &f, mono_us());
    }
}

static void sensor_input(oamr_bs_sensor_t *s, uint64_t stamp, uint64_t now, uint64_t limit)
{
    if (stamp == 0u) {
        s->state = OAMR_BS_INPUT_NO_DATA;
        s->age_us = 0u;
        return;
    }
    s->age_us = now - stamp;
    s->state = s->age_us <= limit ? OAMR_BS_INPUT_FRESH : OAMR_BS_INPUT_STALE;
}

int main(int argc, char **argv)
{
    const char *drive_if = "vcan0";
    const char *lift_if = "vcan1";
    const char *agent = "127.0.0.1";
    int port = 8888;
    oamr_zlac_backend_t backend;
    oamr_drive_control_config_t cfg;
    oamr_zlac_config_t z;
    oamr_drive_backend_t be = {&oamr_zlac_backend_ops, &backend};
    oamr_lift_link_t lift;
    const oamr_lift_link_config_t lift_cfg = {300u, 3u, 3u};
    oamr_bs_builder_t builder;
    oamr_bs_status_t status;
    oamr_bs_aux_t aux;
    oamr_uros_config_t ucfg;
    oamr_uros_transport_t tr = {false, u_open, u_close, u_write, u_read, NULL};
    oamr_uros_snapshot_t snap;
    uint64_t imu_stamp = 0u;
    uint64_t range_stamp[OAMR_UROS_RANGE_COUNT] = {0};
    float range_val[OAMR_UROS_RANGE_COUNT] = {0};
    float imu_val[6] = {0};
    uint64_t next_tick;
    uint64_t next_report;
    char line[256];
    int i;

    for (i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--drive-if") == 0 && i + 1 < argc) {
            drive_if = argv[++i];
        } else if (strcmp(argv[i], "--lift-if") == 0 && i + 1 < argc) {
            lift_if = argv[++i];
        } else if (strcmp(argv[i], "--agent") == 0 && i + 1 < argc) {
            agent = argv[++i];
        } else if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
            port = atoi(argv[++i]);
        }
    }
    drive_fd = open_can(drive_if);
    lift_fd = open_can(lift_if);
    if (drive_fd < 0 || lift_fd < 0) {
        perror("can");
        return 2;
    }
    memset(&agent_addr, 0, sizeof(agent_addr));
    agent_addr.sin_family = AF_INET;
    agent_addr.sin_port = htons((uint16_t)port);
    if (inet_pton(AF_INET, agent, &agent_addr.sin_addr) != 1) {
        return 2;
    }
    setvbuf(stdout, NULL, _IOLBF, 0);

    /* Same drive configuration as App/Src/app_drive.c and drive_sil_node. */
    memset(&cfg, 0, sizeof(cfg));
    cfg.configured_profile = OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN;
    cfg.geometry.wheel_radius_m = 0.098f;
    cfg.geometry.track_m = 0.400f;
    cfg.limits.max_linear_mps = OAMR_LINEAR_CEILING_MPS;
    cfg.limits.max_angular_rps = 1.0f;
    cfg.limits.max_wheel_rim_mps = OAMR_LINEAR_CEILING_MPS;
    cfg.limits.linear_accel_mps2 = 0.5f;
    cfg.limits.linear_decel_mps2 = 1.5f;
    cfg.limits.angular_accel_rps2 = 2.0f;
    cfg.limits.angular_decel_rps2 = 3.0f;
    cfg.odometry.geometry = cfg.geometry;
    cfg.odometry.counts_per_rev = 16384.0f;
    cfg.odometry.max_delta_counts = 16384u;
    memset(&z, 0, sizeof(z));
    z.node_id = 1u;
    z.left_sign = 1;
    z.right_sign = -1;
    z.units.target_divisor = 1u;
    z.units.feedback_divisor = 10u;
    z.units.max_target_rpm = 1000.0f;
    z.sdo_timeout_us = 50000u;
    z.readback_max_age_us = 5000000u;
    z.heartbeat_timeout_us = 300000u;
    z.feedback_max_age_us = 60000u;
    z.max_feedback_rpm = 1100.0f;
    z.send = drive_send;
    if (oamr_drive_control_init(&control, OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN, &cfg, be, &z, NULL,
                                mono_us()) != OAMR_STATUS_OK) {
        return 2;
    }
    if (!oamr_lift_link_init(&lift, &lift_cfg)) {
        return 2;
    }
    oamr_bs_builder_init(&builder, (uint32_t)(mono_us() & 0xFFFFFFFFu) | 1u);

    memset(&ucfg, 0, sizeof(ucfg));
    ucfg.node_name = "base_controller";
    ucfg.controller_id = "stm32h723_sil";
    ucfg.firmware_version = "sil";
    ucfg.status_period_ms = 100u;
    ucfg.aux_period_ms = 200u;
    ucfg.odom_period_ms = 20u;
    ucfg.imu_period_ms = 10u;
    ucfg.range_period_ms = 100u;
    ucfg.ping_timeout_ms = 50;
    /* TF-Luna minimum 0.2 m (evidence in docs); maximum and FOV are
     * TODO(Evans) parameters: left unset here, so those readings are NaN.
     * The SIL sets them to test values to exercise the path. */
    for (i = 0; i < (int)OAMR_UROS_RANGE_COUNT; ++i) {
        ucfg.range[i].min_range_m = 0.2f;
        ucfg.range[i].max_range_m = 5.0f;
        ucfg.range[i].field_of_view_rad = 0.05f;
        ucfg.range[i].radiation_type = i < 2 ? 1u : 0u;
    }
    ucfg.on_cmd_vel = on_cmd_vel;
    ucfg.monotonic_us = mono_us;
    if (!oamr_uros_app_init(&ucfg, &tr)) {
        fprintf(stderr, "uros init failed\n");
        return 2;
    }

    next_tick = mono_us() + 20000u;
    next_report = mono_us() + 1000000u;
    for (;;) {
        struct pollfd pfd[3] = {{drive_fd, POLLIN, 0}, {lift_fd, POLLIN, 0}, {0, POLLIN, 0}};
        uint64_t now = mono_us();
        int timeout_ms = now >= next_tick ? 0 : (int)((next_tick - now) / 1000u) + 1;
        if (poll(pfd, 3, timeout_ms > 5 ? 5 : timeout_ms) < 0 && errno != EINTR) {
            return 2;
        }
        if (pfd[0].revents & POLLIN) {
            read_can(drive_fd, &backend, NULL);
        }
        if (pfd[1].revents & POLLIN) {
            read_can(lift_fd, NULL, &lift);
        }
        if (pfd[2].revents & (POLLIN | POLLHUP)) {
            int idx;
            float r;
            if (fgets(line, sizeof(line), stdin) == NULL || strncmp(line, "quit", 4) == 0) {
                break;
            }
            if (sscanf(line, "imu %f %f %f %f %f %f", &imu_val[0], &imu_val[1], &imu_val[2],
                       &imu_val[3], &imu_val[4], &imu_val[5]) == 6) {
                imu_stamp = mono_us();
            } else if (sscanf(line, "range %d %f", &idx, &r) == 2 && idx >= 0 &&
                       idx < (int)OAMR_UROS_RANGE_COUNT) {
                range_val[idx] = r;
                range_stamp[idx] = mono_us();
            }
        }
        now = mono_us();
        if (now >= next_tick) {
            next_tick += 20000u;
            if (next_tick < now) {
                next_tick = now + 20000u;
            }
            (void)oamr_drive_control_tick(&control, now);
            oamr_lift_link_poll(&lift, now);
        }
        {
            const oamr_drive_status_t *st = oamr_drive_control_status(&control);
            oamr_bs_inputs_t in;
            memset(&in, 0, sizeof(in));
            memset(&snap, 0, sizeof(snap));
            now = mono_us();
            snap.now_us = now;
            if (oamr_uros_app_status_due(now)) {
                in.now_us = now;
                in.drive = st;
                in.lift = &lift;
                in.command_timeout_ms = CMD_TIMEOUT_MS;
                in.host.host_link_known = true;
                in.host.host_link_ok = oamr_uros_app_connected();
                sensor_input(&in.imu, imu_stamp, now, IMU_FRESH_US);
                for (i = 0; i < 4; ++i) {
                    sensor_input(&in.range[i], range_stamp[2 + i], now, RANGE_FRESH_US);
                }
                for (i = 0; i < 2; ++i) {
                    sensor_input(&in.cliff[i], range_stamp[i], now, RANGE_FRESH_US);
                }
                oamr_bs_build_status(&builder, &in, &status);
                snap.status = &status;
            }
            if (oamr_uros_app_aux_due(now)) {
                oamr_bs_build_aux(&builder, &lift, now, &aux);
                snap.aux = &aux;
            }
            snap.odom.valid = st->odometry_valid;
            snap.odom.stamp_us = now;
            snap.odom.x_m = st->pose.x_m;
            snap.odom.y_m = st->pose.y_m;
            snap.odom.yaw_rad = st->pose.yaw_rad;
            snap.odom.twist_valid = st->measured_valid;
            snap.odom.linear_mps = st->measured.linear_mps;
            snap.odom.angular_rps = st->measured.angular_rps;
            snap.imu.valid = imu_stamp != 0u && now - imu_stamp <= IMU_FRESH_US;
            snap.imu.stamp_us = imu_stamp;
            for (i = 0; i < 3; ++i) {
                snap.imu.gyro_rad_s[i] = imu_val[i];
                snap.imu.accel_m_s2[i] = imu_val[3 + i];
            }
            for (i = 0; i < (int)OAMR_UROS_RANGE_COUNT; ++i) {
                snap.range[i].fresh =
                    range_stamp[i] != 0u && now - range_stamp[i] <= RANGE_FRESH_US;
                snap.range[i].range_m = range_val[i];
                snap.range[i].stamp_us = range_stamp[i];
            }
            oamr_uros_app_step(&snap, 0u);
        }
        if (mono_us() >= next_report) {
            const oamr_drive_status_t *st = oamr_drive_control_status(&control);
            oamr_uros_report_t r = oamr_uros_app_report();
            next_report += 1000000u;
            printf("{\"uros_state\":\"%s\",\"sessions\":%u,\"losses\":%u,\"published\":%u,"
                   "\"pub_fail\":%u,\"cmd_rx\":%u,\"cmd_bad\":%u,\"arena_hw\":%u,"
                   "\"arena_fail\":%u,\"drive_state\":%d,\"lim_v\":%.4f,\"lim_w\":%.4f,"
                   "\"cmp_l\":%.4f,\"sent_l\":%.4f,\"drive_tx\":%lu,\"lift_link\":%d}\n",
                   oamr_uros_state_name(r.state), r.sessions, r.losses, r.published,
                   r.publish_failures, r.cmd_vel_received, r.cmd_vel_rejected, r.arena_high_water,
                   r.arena_failures, (int)st->state, (double)st->limited.linear_mps,
                   (double)st->limited.angular_rps, (double)st->computed.left_rad_s,
                   (double)st->sent.left_rad_s, drive_tx, (int)lift.link);
        }
    }
    return 0;
}
