/* SPDX-License-Identifier: MIT */
/*
 * Option B SIL node: firmware/uros/src/uros_app.c (built with OAMR_UROS_ZD)
 * + the zd_pwm_encoder app (drive core, backend, controller, no-output
 * adapter) + a test wheel plant that turns the logged outputs into encoder
 * counts. UDP to a micro-ROS agent. Real monotonic clock.
 *
 * The permit provider is the TEST provider (zd_test_provider.c), which also
 * calls the enable boundary, so the plant moves. It is not the firmware
 * owner's provider and is never in a board image.
 *
 * stdin: "quit" | "freeze 0|1" (plant stops, encoders show no edge) |
 *        "linkdrop" (close the UDP socket once: forces a session loss)
 * stdout: one JSON line per second.
 */
#define _GNU_SOURCE
#include "oamr/uros_app.h"
#include "oamr/zd_app.h"

#include <arpa/inet.h>
#include <errno.h>
#include <math.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

static int udp_fd = -1;
static struct sockaddr_in agent_addr;
static oamr_zd_app_t app;
static oamr_zd_test_provider_t prov;
static oamr_drive_safety_hooks_t hooks;
static double wheel_rpm[2];
static double wheel_pos[2] = {4321.0, 98765.0};
static int frozen;
static int drop_link;

static uint64_t mono_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u + 1u;
}

/* ---- UDP transport ---- */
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
    if (drop_link > 0) {
        *err = 1u;
        return 0u;
    }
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
    if (drop_link > 0) {
        return 0u;
    }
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

/* ---- plant (test model, same as tests/host/drive/test_zd_backend.c) ---- */
static bool read_counter(void *ctx, uint8_t w, uint32_t *raw)
{
    int64_t p = (int64_t)floor(wheel_pos[w]);
    (void)ctx;
    if (w == 0u) {
        p = -p; /* left encoder mounted inverted */
    }
    *raw = (w == 0u) ? (uint32_t)((uint64_t)p & 0xFFFFu) : (uint32_t)(uint64_t)p;
    return true;
}

static void plant_step(double dt)
{
    int w;
    for (w = 0; w < 2; ++w) {
        const oamr_zd_wheel_out_t *o = &app.log.state[w];
        double sign = o->dir == OAMR_ZD_DIR_FWD ? 1.0 : (o->dir == OAMR_ZD_DIR_REV ? -1.0 : 0.0);
        double target;
        if (w == 1) {
            sign = -sign; /* right motor mirrored */
        }
        target = sign * ((double)o->compare / (double)app.backend.out.period) * 1023.0 / 9.3;
        if (fabs(target) < 2.0 || frozen) {
            target = 0.0;
        }
        wheel_rpm[w] += (target - wheel_rpm[w]) * 0.3;
        wheel_pos[w] += wheel_rpm[w] / 60.0 * 1024.0 * dt;
    }
}

/* ---- callbacks ---- */
static void on_cmd_full(const double t[6], void *ctx)
{
    int r;
    (void)ctx;
    r = (int)oamr_zd_app_cmd_vel(&app, t[0], t[1], t[2], t[3], t[4], t[5], mono_us());
    printf("{\"cmd_vel\":[%.4f,%.4f,%.4f,%.4f,%.4f,%.4f],\"result\":%d}\n", t[0], t[1], t[2],
           t[3], t[4], t[5], r);
}
static void on_cmd_unused(float v, float w, void *ctx)
{
    (void)v;
    (void)w;
    (void)ctx;
}
static void on_tune(const double t[6], void *ctx)
{
    int r;
    (void)ctx;
    r = (int)oamr_zd_app_tune(&app, t[0], t[1], t[2], t[3], t[4], t[5]);
    printf("{\"tune\":[%.4f,%.4f,%.4f,%.4f,%.4f,%.4f],\"rc\":%d,\"kp\":%.4f,\"gain_r\":%.4f}\n",
           t[0], t[1], t[2], t[3], t[4], t[5], r, (double)app.backend.wheel[0].pid.kp,
           (double)app.backend.wheel[1].cfg.tuning.output_gain);
}
static void on_cal(const float *d, uint32_t n, void *ctx)
{
    int r;
    (void)ctx;
    r = (int)oamr_zd_app_enc_cal(&app, d, n);
    printf("{\"enc_cal\":%u,\"rc\":%d,\"loaded\":%d}\n", n, r,
           app.backend.wheel[0].cal.loaded ? 1 : 0);
}

int main(int argc, char **argv)
{
    const char *agent = argc > 1 ? argv[1] : "127.0.0.1";
    int port = argc > 2 ? atoi(argv[2]) : 8888;
    oamr_uros_config_t ucfg;
    oamr_uros_transport_t tr = {false, u_open, u_close, u_write, u_read, NULL};
    oamr_uros_snapshot_t snap;
    uint64_t next_tick;
    uint64_t next_report;
    uint64_t last_plant;
    char line[128];

    setvbuf(stdout, NULL, _IOLBF, 0);
    memset(&agent_addr, 0, sizeof(agent_addr));
    agent_addr.sin_family = AF_INET;
    agent_addr.sin_port = htons((uint16_t)port);
    if (inet_pton(AF_INET, agent, &agent_addr.sin_addr) != 1) {
        return 2;
    }
    prov.app = &app;
    prov.timeout_us = OAMR_ZD_LAB_COMMAND_TIMEOUT_US;
    prov.enable_outputs = true;
    oamr_zd_test_provider_hooks(&prov, &hooks);
    if (oamr_zd_app_init(&app, read_counter, NULL, NULL, 40000u, &hooks, mono_us()) !=
        OAMR_STATUS_OK) {
        fprintf(stderr, "zd app init failed\n");
        return 2;
    }
    memset(&ucfg, 0, sizeof(ucfg));
    ucfg.node_name = "base_controller";
    ucfg.controller_id = "stm32h723_base_zd_sil";
    ucfg.firmware_version = "sil";
    ucfg.status_period_ms = 100u;
    ucfg.aux_period_ms = 200u;
    ucfg.odom_period_ms = 20u;
    ucfg.imu_period_ms = 20u;
    ucfg.range_period_ms = 0u;
    ucfg.ping_timeout_ms = 50;
    ucfg.on_cmd_vel = on_cmd_unused;
    ucfg.on_cmd_vel_full = on_cmd_full;
    ucfg.on_tune = on_tune;
    ucfg.on_enc_cal = on_cal;
    ucfg.debug_period_ms = 20u;
    ucfg.mag_period_ms = 20u;
    if (!oamr_uros_app_init(&ucfg, &tr)) {
        fprintf(stderr, "uros init failed\n");
        return 2;
    }
    next_tick = mono_us() + 20000u;
    next_report = mono_us() + 1000000u;
    last_plant = mono_us();
    for (;;) {
        struct pollfd pfd = {0, POLLIN, 0};
        uint64_t now = mono_us();
        int timeout_ms = now >= next_tick ? 0 : (int)((next_tick - now) / 1000u) + 1;
        if (poll(&pfd, 1, timeout_ms > 5 ? 5 : timeout_ms) < 0 && errno != EINTR) {
            return 2;
        }
        if (pfd.revents & (POLLIN | POLLHUP)) {
            int v;
            if (fgets(line, sizeof(line), stdin) == NULL || strncmp(line, "quit", 4) == 0) {
                break;
            }
            if (sscanf(line, "freeze %d", &v) == 1) {
                frozen = v;
            } else if (strncmp(line, "linkdrop", 8) == 0) {
                drop_link = 150; /* about 3 s of 20 ms loops without I/O */
            }
        }
        now = mono_us();
        if (now >= next_tick) {
            next_tick += 20000u;
            if (next_tick < now) {
                next_tick = now + 20000u;
            }
            plant_step((double)(now - last_plant) * 1e-6);
            last_plant = now;
            (void)oamr_zd_app_tick(&app, now);
            if (drop_link > 0) {
                drop_link--;
            }
        }
        {
            oamr_zd_debug_t d;
            oamr_zd_odom_t o;
            memset(&snap, 0, sizeof(snap));
            now = mono_us();
            snap.now_us = now;
            oamr_zd_app_odom(&app, &o);
            snap.odom.valid = o.valid;
            snap.odom.stamp_us = o.stamp_us != 0u ? o.stamp_us : now;
            snap.odom.x_m = o.x_m;
            snap.odom.y_m = o.y_m;
            snap.odom.yaw_rad = o.yaw_rad;
            snap.odom.twist_valid = o.valid;
            snap.odom.linear_mps = o.linear_mps;
            snap.odom.angular_rps = o.angular_rps;
            oamr_zd_app_debug(&app, &d);
            snap.debug_valid = true;
            snap.debug_left.x = d.wheel[0].target_rpm;
            snap.debug_left.y = d.wheel[0].measured_rpm;
            snap.debug_left.z = d.wheel[0].counts;
            snap.debug_right.x = d.wheel[1].target_rpm;
            snap.debug_right.y = d.wheel[1].measured_rpm;
            snap.debug_right.z = d.wheel[1].counts;
            snap.debug_pwm.x = d.pwm[0];
            snap.debug_pwm.y = d.pwm[1];
            /* imu and mag stay invalid: no data on this board (H5). */
            oamr_uros_app_step(&snap, 0u);
            oamr_zd_app_host_link(&app, oamr_uros_app_connected(), mono_us());
        }
        if (mono_us() >= next_report) {
            const oamr_drive_status_t *st = oamr_drive_control_status(&app.ctl);
            oamr_uros_report_t r = oamr_uros_app_report();
            next_report += 1000000u;
            printf("{\"uros_state\":\"%s\",\"sessions\":%u,\"losses\":%u,\"published\":%u,"
                   "\"pub_fail\":%u,\"arena_hw\":%u,\"arena_fail\":%u,\"drive_state\":%d,"
                   "\"inhibit\":%u,\"x\":%.4f,\"yaw\":%.4f,\"rpm_l\":%.3f,\"rpm_r\":%.3f,"
                   "\"pwm_l\":%.2f,\"host_up\":%u,\"host_down\":%u,\"cmd_ok\":%u,"
                   "\"cmd_bad\":%u,\"stale\":%u,\"log_total\":%u,\"both_dirs\":%u,"
                   "\"enabled\":%d}\n",
                   oamr_uros_state_name(r.state), r.sessions, r.losses, r.published,
                   r.publish_failures, r.arena_high_water, r.arena_failures, (int)st->state,
                   st->inhibit, st->pose.x_m, st->pose.yaw_rad, wheel_rpm[0], wheel_rpm[1],
                   (double)app.backend.st.pwm[0], app.n.host_ups, app.n.host_downs,
                   app.n.cmd_accepted, app.n.cmd_rejected, app.n.cmd_stale_events,
                   app.log.total, app.log.both_dirs_seen, app.backend.out.enabled ? 1 : 0);
        }
    }
    return 0;
}
