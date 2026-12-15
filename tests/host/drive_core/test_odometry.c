/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "oamr/diff_odometry.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#define PI_D 3.141592653589793

static oamr_odometry_config_t cfg(void)
{
    oamr_odometry_config_t c;
    c.geometry.wheel_radius_m = 0.098f;
    c.geometry.track_m = 0.400f;
    c.counts_per_rev = 4096.0f; /* test value; the real one is TODO(Evans) */
    c.max_delta_counts = 20000u;
    return c;
}

static bool near(double a, double b, double tol)
{
    return fabs(a - b) <= tol;
}

static void first_sample_sets_reference_only(void)
{
    oamr_odometry_t o;
    oamr_odometry_config_t c = cfg();
    CHECK(oamr_odometry_init(&o, &c) == OAMR_STATUS_OK);
    CHECK(oamr_odometry_update(&o, 123456, -98765, NULL) == OAMR_STATUS_OK);
    CHECK(o.pose.x_m == 0.0 && o.pose.y_m == 0.0 && o.pose.yaw_rad == 0.0);
    CHECK(o.updates == 0u);
}

static void straight_one_revolution(void)
{
    oamr_odometry_t o;
    oamr_odometry_config_t c = cfg();
    int i;
    CHECK(oamr_odometry_init(&o, &c) == OAMR_STATUS_OK);
    CHECK(oamr_odometry_update(&o, 0, 0, NULL) == OAMR_STATUS_OK);
    for (i = 1; i <= 16; ++i) {
        CHECK(oamr_odometry_update(&o, i * 256, i * 256, NULL) == OAMR_STATUS_OK);
    }
    CHECK(near(o.pose.x_m, 2.0 * PI_D * 0.098, 1e-6));
    CHECK(near(o.pose.y_m, 0.0, 1e-9));
    CHECK(near(o.pose.yaw_rad, 0.0, 1e-9));
    CHECK(near(o.pose.distance_m, 2.0 * PI_D * 0.098, 1e-6));
}

static void turn_in_place_full_circle(void)
{
    /* One full turn: each wheel travels pi * track. */
    oamr_odometry_t o;
    oamr_odometry_config_t c = cfg();
    double counts_per_m = 4096.0 / (2.0 * PI_D * 0.098);
    int32_t total = (int32_t)lround(PI_D * 0.4 * counts_per_m);
    int i;
    CHECK(oamr_odometry_init(&o, &c) == OAMR_STATUS_OK);
    CHECK(oamr_odometry_update(&o, 0, 0, NULL) == OAMR_STATUS_OK);
    for (i = 1; i <= 100; ++i) {
        int32_t step = (int32_t)((int64_t)total * i / 100);
        CHECK(oamr_odometry_update(&o, -step, step, NULL) == OAMR_STATUS_OK);
    }
    CHECK(near(o.pose.x_m, 0.0, 1e-6));
    CHECK(near(o.pose.y_m, 0.0, 1e-6));
    CHECK(fabs(o.pose.yaw_rad) < 2e-3); /* back to zero within one count */
}

static void arc_matches_closed_form(void)
{
    /* Quarter circle of radius 1 m (left turn): end at (1, 1), yaw pi/2. */
    oamr_odometry_t o;
    oamr_odometry_config_t c = cfg();
    double counts_per_m = 4096.0 / (2.0 * PI_D * 0.098);
    double arc = PI_D / 2.0;
    double sl = arc * (1.0 - 0.2);
    double sr = arc * (1.0 + 0.2);
    int i;
    CHECK(oamr_odometry_init(&o, &c) == OAMR_STATUS_OK);
    CHECK(oamr_odometry_update(&o, 0, 0, NULL) == OAMR_STATUS_OK);
    for (i = 1; i <= 50; ++i) {
        int32_t l = (int32_t)lround(sl * counts_per_m * i / 50.0);
        int32_t r = (int32_t)lround(sr * counts_per_m * i / 50.0);
        CHECK(oamr_odometry_update(&o, l, r, NULL) == OAMR_STATUS_OK);
    }
    CHECK(near(o.pose.x_m, 1.0, 2e-3));
    CHECK(near(o.pose.y_m, 1.0, 2e-3));
    CHECK(near(o.pose.yaw_rad, PI_D / 2.0, 2e-3));
}

static void counter_wrap_is_a_small_step(void)
{
    oamr_odometry_t o;
    oamr_odometry_config_t c = cfg();
    oamr_twist_t d;
    CHECK(oamr_odometry_init(&o, &c) == OAMR_STATUS_OK);
    CHECK(oamr_odometry_update(&o, INT32_MAX - 99, INT32_MIN + 50, NULL) == OAMR_STATUS_OK);
    CHECK(oamr_odometry_update(&o, INT32_MIN + 100, INT32_MIN + 250, &d) == OAMR_STATUS_OK);
    /* left: +200 counts across the wrap; right: +200 counts. */
    CHECK(near(o.pose.x_m, 200.0 * 2.0 * PI_D * 0.098 / 4096.0, 1e-9));
    CHECK(near(o.pose.yaw_rad, 0.0, 1e-12));
    CHECK(d.linear_mps > 0.0f);
    /* Backwards across the wrap. */
    CHECK(oamr_odometry_update(&o, INT32_MAX - 99, INT32_MIN + 50, NULL) == OAMR_STATUS_OK);
    CHECK(near(o.pose.x_m, 0.0, 1e-9));
}

static void jump_is_rejected_and_rebased(void)
{
    oamr_odometry_t o;
    oamr_odometry_config_t c = cfg();
    CHECK(oamr_odometry_init(&o, &c) == OAMR_STATUS_OK);
    CHECK(oamr_odometry_update(&o, 0, 0, NULL) == OAMR_STATUS_OK);
    CHECK(oamr_odometry_update(&o, 1000000, 10, NULL) == OAMR_STATUS_ERROR);
    CHECK(o.jumps_rejected == 1u);
    CHECK(o.pose.x_m == 0.0 && o.pose.yaw_rad == 0.0);
    CHECK(oamr_odometry_update(&o, 1000100, 110, NULL) == OAMR_STATUS_OK);
    CHECK(o.pose.x_m > 0.0);
    /* Duplicate sample: zero motion, still OK. */
    CHECK(oamr_odometry_update(&o, 1000100, 110, NULL) == OAMR_STATUS_OK);
}

static void reset_reference_keeps_pose(void)
{
    oamr_odometry_t o;
    oamr_odometry_config_t c = cfg();
    double x;
    CHECK(oamr_odometry_init(&o, &c) == OAMR_STATUS_OK);
    CHECK(oamr_odometry_update(&o, 0, 0, NULL) == OAMR_STATUS_OK);
    CHECK(oamr_odometry_update(&o, 500, 500, NULL) == OAMR_STATUS_OK);
    x = o.pose.x_m;
    oamr_odometry_reset_reference(&o);
    /* Drive restarted: counters start again near 0. No backwards jump. */
    CHECK(oamr_odometry_update(&o, 3, 3, NULL) == OAMR_STATUS_OK);
    CHECK(o.pose.x_m == x);
}

static void bad_config_rejected(void)
{
    oamr_odometry_t o;
    oamr_odometry_config_t c = cfg();
    c.counts_per_rev = 0.0f;
    CHECK(oamr_odometry_init(&o, &c) == OAMR_STATUS_INVALID);
    CHECK(oamr_odometry_update(&o, 1, 1, NULL) == OAMR_STATUS_INVALID);
    c = cfg();
    c.max_delta_counts = 0u;
    CHECK(oamr_odometry_init(&o, &c) == OAMR_STATUS_INVALID);
    c = cfg();
    c.geometry.track_m = -0.4f;
    CHECK(oamr_odometry_init(&o, &c) == OAMR_STATUS_INVALID);
    CHECK(oamr_odometry_init(&o, NULL) == OAMR_STATUS_INVALID);
    CHECK(oamr_odometry_init(NULL, &c) == OAMR_STATUS_INVALID);
}

static void yaw_wraps(void)
{
    oamr_odometry_t o;
    oamr_odometry_config_t c = cfg();
    double counts_per_m = 4096.0 / (2.0 * PI_D * 0.098);
    int32_t half = (int32_t)lround(PI_D * 0.4 * counts_per_m * 1.5); /* 1.5 turns */
    int i;
    CHECK(oamr_odometry_init(&o, &c) == OAMR_STATUS_OK);
    CHECK(oamr_odometry_update(&o, 0, 0, NULL) == OAMR_STATUS_OK);
    for (i = 1; i <= 100; ++i) {
        int32_t s = (int32_t)((int64_t)half * i / 100);
        CHECK(oamr_odometry_update(&o, -s, s, NULL) == OAMR_STATUS_OK);
        CHECK(o.pose.yaw_rad > -PI_D - 1e-9 && o.pose.yaw_rad <= PI_D + 1e-9);
    }
    CHECK(near(fabs(o.pose.yaw_rad), PI_D, 3e-3));
}

int main(void)
{
    RUN(first_sample_sets_reference_only);
    RUN(straight_one_revolution);
    RUN(turn_in_place_full_circle);
    RUN(arc_matches_closed_form);
    RUN(counter_wrap_is_a_small_step);
    RUN(jump_is_rejected_and_rebased);
    RUN(reset_reference_keeps_pose);
    RUN(bad_config_rejected);
    RUN(yaw_wraps);
    return TEST_END();
}
