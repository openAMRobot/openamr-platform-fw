/* SPDX-License-Identifier: MIT */
/*
 * Host SIL node: the real drive core and ZLAC backend on a SocketCAN
 * interface (vcan only). Same config as boards/.../App/Src/app_drive.c.
 *
 * Hook profiles (--hooks):
 *   none         PR 1 exactly: no permit provider (default)
 *   deny-fresh   test double: permit always DENIED, command_fresh with a
 *                100 ms limit, faults logged. Shows the stale-command path
 *                through the hook contract. Never grants.
 *
 * stdin, one command per line:
 *   cmd <linear_mps> <angular_rps>   new command, stamped now
 *   busoff <0|1>                     board bus-off flag for the backend
 *   quit
 * stdout: one JSON status line per control tick (20 ms), plus "fault" lines.
 */
#define _GNU_SOURCE
#include "oamr/drive_control.h"
#include "oamr/zlac_backend.h"
#include "oamr/zlac_profile_geometry.h"

#include <errno.h>
#include <stdbool.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

static int can_fd = -1;
static unsigned long tx_count;
static unsigned long tx_fail;

static uint64_t mono_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u + 1u;
}

static bool sil_send(void *ctx, const oamr_co_frame_t *f)
{
    struct can_frame cf;
    (void)ctx;
    memset(&cf, 0, sizeof(cf));
    cf.can_id = f->id;
    cf.can_dlc = f->dlc;
    memcpy(cf.data, f->data, f->dlc);
    if (write(can_fd, &cf, sizeof(cf)) != (ssize_t)sizeof(cf)) {
        tx_fail++;
        return false;
    }
    tx_count++;
    return true;
}

static oamr_drive_permit_t t_permit(void *ctx, const oamr_drive_safety_view_t *v)
{
    (void)ctx;
    (void)v;
    return OAMR_DRIVE_PERMIT_DENIED;
}

static bool t_fresh(void *ctx, uint64_t c, uint64_t n)
{
    (void)ctx;
    return c != 0u && n >= c && n - c <= 100000u;
}

static void t_fault(void *ctx, const oamr_drive_fault_report_t *r)
{
    (void)ctx;
    printf("{\"fault\":%d,\"detail\":%u}\n", (int)r->kind, (unsigned)r->detail);
}

static const oamr_drive_safety_hooks_t deny_fresh_hooks = {NULL, t_permit, t_fresh, t_fault,
                                                           NULL};

/* TEST ONLY. Grants whenever asked; drive_control still forces zero targets
 * while any inhibit bit is set. request_state only reports what the core
 * asks for: the CiA 402 enable (controlword) belongs to the owner's provider
 * (#84) and is not sent here. Selected with --hooks test-grant; never built
 * into a board image. */
static oamr_drive_permit_t t_permit_grant(void *ctx, const oamr_drive_safety_view_t *v)
{
    (void)ctx;
    (void)v;
    return OAMR_DRIVE_PERMIT_GRANTED;
}

static void t_request_state(void *ctx, oamr_drive_state_request_t req)
{
    (void)ctx;
    printf("{\"request_state\":%d}\n", (int)req);
}

static const oamr_drive_safety_hooks_t test_grant_hooks = {NULL, t_permit_grant, t_fresh,
                                                           t_fault, t_request_state};

static int open_can(const char *ifname)
{
    struct sockaddr_can addr;
    struct ifreq ifr;
    int fd;
    if (strncmp(ifname, "vcan", 4) != 0) {
        fprintf(stderr, "drive_sil_node runs on vcan interfaces only\n");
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

int main(int argc, char **argv)
{
    const char *ifname = "vcan0";
    oamr_zlac_backend_t backend;
    oamr_drive_control_t control;
    oamr_drive_control_config_t cfg;
    oamr_zlac_config_t z;
    oamr_drive_backend_t be = {&oamr_zlac_backend_ops, &backend};
    uint64_t next_tick;
    char line[256];
    int i;
    const oamr_drive_safety_hooks_t *hooks = NULL;
    bool configure = false;
    bool start_nmt = false;
    bool test_rulings = false;
    bool bad_2000 = false; /* SIL: a 2000h value the emulator aborts (> 32767) */

    for (i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--if") == 0 && i + 1 < argc) {
            ifname = argv[++i];
        } else if (strcmp(argv[i], "--hooks") == 0 && i + 1 < argc) {
            ++i;
            if (strcmp(argv[i], "deny-fresh") == 0) {
                hooks = &deny_fresh_hooks;
            } else if (strcmp(argv[i], "test-grant") == 0) {
                hooks = &test_grant_hooks;
            } else if (strcmp(argv[i], "none") != 0) {
                fprintf(stderr, "unknown hooks profile %s\n", argv[i]);
                return 2;
            }
        } else if (strcmp(argv[i], "--configure") == 0) {
            configure = true;
        } else if (strcmp(argv[i], "--start-nmt") == 0) {
            start_nmt = true;
        } else if (strcmp(argv[i], "--test-rulings") == 0) {
            test_rulings = true;
        } else if (strcmp(argv[i], "--bad-2000") == 0) {
            bad_2000 = true;
        }
    }
    can_fd = open_can(ifname);
    if (can_fd < 0) {
        perror("can");
        return 2;
    }
    setvbuf(stdout, NULL, _IOLBF, 0);

    memset(&cfg, 0, sizeof(cfg));
    cfg.configured_profile = OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN;
    cfg.geometry.wheel_radius_m = OAMR_ZLAC_WHEEL_LOADED_RADIUS_M;
    cfg.geometry.track_m = OAMR_ZLAC_TRACK_M;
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
    z.send = sil_send;
    z.configure_drive = configure;
    z.start_drive_nmt = start_nmt;
    if (test_rulings) {
        /* SIL TEST VALUES, not owner rulings (all TODO(Evans) in the pinned
         * table). 2000h 500 ms so the emulator's link-loss timer runs. */
        z.rulings.comm_loss_ms = (oamr_zlac_ruled_value_t){true, 2u, 500u};
        z.rulings.heartbeat_ms = (oamr_zlac_ruled_value_t){true, 2u, 100u};
        z.rulings.x0_stop_reaction = (oamr_zlac_ruled_value_t){true, 2u, 0u};
        z.rulings.x0_function = (oamr_zlac_ruled_value_t){true, 2u, 0u};
        z.rulings.statusword_size = 2u;
        z.rulings.speed_resolution_subindex = 5u;
        z.rulings.speed_resolution_size = 2u;
        z.rulings.speed_resolution_value = 1u;
        if (bad_2000) {
            z.rulings.comm_loss_ms.value = 40000u;
        }
    }

    if (oamr_drive_control_init(&control, OAMR_DRIVE_PROFILE_ZLTECH_CANOPEN, &cfg, be, &z,
                                hooks,
                                mono_us()) != OAMR_STATUS_OK) {
        return 2;
    }
    next_tick = mono_us() + 20000u;
    for (;;) {
        struct pollfd pfd[2] = {{can_fd, POLLIN, 0}, {0, POLLIN, 0}};
        uint64_t now = mono_us();
        int timeout_ms = now >= next_tick ? 0 : (int)((next_tick - now) / 1000u) + 1;
        if (poll(pfd, 2, timeout_ms) < 0 && errno != EINTR) {
            return 2;
        }
        if (pfd[0].revents & POLLIN) {
            struct can_frame cf;
            if (read(can_fd, &cf, sizeof(cf)) == (ssize_t)sizeof(cf)) {
                oamr_co_frame_t f;
                memset(&f, 0, sizeof(f));
                f.extended = (cf.can_id & CAN_EFF_FLAG) != 0u;
                f.id = cf.can_id & (f.extended ? CAN_EFF_MASK : CAN_SFF_MASK);
                f.dlc = cf.can_dlc;
                memcpy(f.data, cf.data, cf.can_dlc <= 8 ? cf.can_dlc : 8);
                if ((cf.can_id & CAN_RTR_FLAG) == 0u) {
                    (void)oamr_zlac_backend_on_frame(&backend, &f, mono_us());
                }
            }
        }
        if (pfd[1].revents & (POLLIN | POLLHUP)) {
            float v;
            float w;
            int b;
            if (fgets(line, sizeof(line), stdin) == NULL || strncmp(line, "quit", 4) == 0) {
                break;
            }
            if (sscanf(line, "cmd %f %f", &v, &w) == 2) {
                oamr_twist_t t = {v, w};
                int rc = (int)oamr_drive_control_set_command(&control, &t, mono_us());
                printf("{\"cmd_rc\":%d}\n", rc);
            } else if (sscanf(line, "busoff %d", &b) == 1) {
                oamr_zlac_backend_set_bus_off(&backend, b != 0, mono_us());
            } else if (strncmp(line, "reconfigure", 11) == 0) {
                printf("{\"reconfigure\":%d}\n",
                       (int)oamr_zlac_backend_reconfigure(&backend, mono_us()));
            }
        }
        now = mono_us();
        if (now >= next_tick) {
            const oamr_drive_status_t *st;
            uint64_t t0 = mono_us();
            next_tick += 20000u;
            if (next_tick < now) {
                next_tick = now + 20000u;
            }
            (void)oamr_drive_control_tick(&control, now);
            st = oamr_drive_control_status(&control);
            printf("{\"t\":%.3f,\"state\":%d,\"inhibit\":%u,\"permit\":%u,\"mismatch\":%d,"
                   "\"readback\":%d,\"rb_index\":%u,\"rb_sub\":%u,\"rb_result\":%u,"
                   "\"hb_alive\":%d,\"nmt\":%u,\"bus_off\":%d,\"sw_valid\":%d,\"sw\":%u,"
                   "\"emcy\":%d,\"lv\":%d,\"rv\":%d,\"l_rad_s\":%.5f,\"r_rad_s\":%.5f,"
                   "\"cmp_l\":%.5f,\"cmp_r\":%.5f,\"sent_l\":%.5f,\"sent_r\":%.5f,"
                   "\"lim_v\":%.5f,\"lim_w\":%.5f,\"meas_valid\":%d,\"meas_v\":%.5f,"
                   "\"meas_w\":%.5f,\"x\":%.6f,\"y\":%.6f,\"yaw\":%.6f,\"odo_valid\":%d,"
                   "\"clamped\":%u,\"rejected\":%u,\"rx_rejected\":%u,\"tx\":%lu,"
                   "\"tx_fail\":%lu,\"raw_l\":%d,\"raw_r\":%d,\"cfg\":%d,\"cfg_fail\":%u,"
                   "\"cfg_fail_index\":%u,\"dl_ok\":%lu,\"verify_ok\":%lu,\"nmt_start\":%lu,"
                   "\"tick_us\":%llu}\n",
                   (double)now / 1e6, (int)st->state, (unsigned)st->inhibit,
                   (unsigned)st->permit, (int)st->mismatch, (int)st->backend.readback,
                   (unsigned)st->backend.readback_first_index,
                   (unsigned)st->backend.readback_first_subindex,
                   (unsigned)st->backend.readback_first_result, (int)st->backend.heartbeat_alive,
                   (unsigned)st->backend.nmt_state, (int)st->backend.bus_off,
                   (int)st->backend.statusword_valid, (unsigned)st->backend.statusword,
                   (int)st->backend.emcy_active, (int)st->backend.left.valid,
                   (int)st->backend.right.valid, (double)st->backend.left.rad_s,
                   (double)st->backend.right.rad_s, (double)st->computed.left_rad_s,
                   (double)st->computed.right_rad_s, (double)st->sent.left_rad_s,
                   (double)st->sent.right_rad_s, (double)st->limited.linear_mps,
                   (double)st->limited.angular_rps, (int)st->measured_valid,
                   (double)st->measured.linear_mps, (double)st->measured.angular_rps,
                   st->pose.x_m, st->pose.y_m, st->pose.yaw_rad, (int)st->odometry_valid,
                   (unsigned)st->clamped, (unsigned)st->commands_rejected,
                   (unsigned)st->backend.rx_rejected, tx_count, tx_fail,
                   (int)backend.last_target_raw[0], (int)backend.last_target_raw[1],
                   (int)backend.cfgseq.phase, (unsigned)backend.cfgseq.fail_reason,
                   (unsigned)backend.cfgseq.fail_index,
                   (unsigned long)backend.cfgseq.downloads_ok,
                   (unsigned long)backend.cfgseq.verify_ok,
                   (unsigned long)backend.cfgseq.nmt_start_sent,
                   (unsigned long long)(mono_us() - t0));
        }
    }
    close(can_fd);
    return 0;
}
