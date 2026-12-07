/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "oamr/diff_drive.h"
#include "oamr/drive_units.h"
#include "oamr/motion_limits.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

/* Test geometry: radius from the loaded-radius decision (0.098 m), track the
 * 0.400 m placeholder of the platform model. Both are parameters in firmware. */
static const oamr_diff_geometry_t geo = {0.098f, 0.400f};

static oamr_motion_limits_t limits(void)
{
    oamr_motion_limits_t l;
    l.max_linear_mps = 0.5f;
    l.max_angular_rps = 1.0f;
    l.max_wheel_rim_mps = 0.5f;
    l.linear_accel_mps2 = 0.5f;
    l.linear_decel_mps2 = 1.5f;
    l.angular_accel_rps2 = 2.0f;
    l.angular_decel_rps2 = 3.0f;
    return l;
}

static bool near(float a, float b, float tol)
{
    return fabsf(a - b) <= tol;
}

static void inverse_forward_straight(void)
{
    oamr_twist_t t = {0.3f, 0.0f};
    oamr_wheel_speeds_t w;
    oamr_twist_t back;
    CHECK(oamr_diff_inverse(&geo, &t, &w) == OAMR_STATUS_OK);
    CHECK(near(w.left_rad_s, 0.3f / 0.098f, 1e-5f));
    CHECK(near(w.right_rad_s, 0.3f / 0.098f, 1e-5f));
    CHECK(oamr_diff_forward(&geo, &w, &back) == OAMR_STATUS_OK);
    CHECK(near(back.linear_mps, 0.3f, 1e-6f));
    CHECK(near(back.angular_rps, 0.0f, 1e-6f));
}

static void inverse_turn_in_place_rep103(void)
{
    /* Positive yaw (counter-clockwise): left wheel back, right wheel forward. */
    oamr_twist_t t = {0.0f, 1.0f};
    oamr_wheel_speeds_t w;
    oamr_twist_t back;
    CHECK(oamr_diff_inverse(&geo, &t, &w) == OAMR_STATUS_OK);
    CHECK(w.left_rad_s < 0.0f && w.right_rad_s > 0.0f);
    CHECK(near(w.right_rad_s, 0.2f / 0.098f, 1e-5f));
    CHECK(near(w.left_rad_s, -w.right_rad_s, 1e-6f));
    CHECK(oamr_diff_forward(&geo, &w, &back) == OAMR_STATUS_OK);
    CHECK(near(back.angular_rps, 1.0f, 1e-5f));
    CHECK(near(back.linear_mps, 0.0f, 1e-6f));
}

static void inverse_arc_roundtrip(void)
{
    oamr_twist_t t = {0.25f, -0.4f};
    oamr_wheel_speeds_t w;
    oamr_twist_t back;
    CHECK(oamr_diff_inverse(&geo, &t, &w) == OAMR_STATUS_OK);
    CHECK(w.left_rad_s > w.right_rad_s);
    CHECK(oamr_diff_forward(&geo, &w, &back) == OAMR_STATUS_OK);
    CHECK(near(back.linear_mps, 0.25f, 1e-5f));
    CHECK(near(back.angular_rps, -0.4f, 1e-5f));
}

static void kinematics_reject_bad_input(void)
{
    oamr_diff_geometry_t bad = {0.0f, 0.4f};
    oamr_diff_geometry_t nan_geo = {NAN, 0.4f};
    oamr_twist_t t = {0.1f, 0.0f};
    oamr_twist_t tn = {INFINITY, 0.0f};
    oamr_wheel_speeds_t w = {9.0f, 9.0f};
    oamr_wheel_speeds_t wn = {NAN, 1.0f};
    oamr_twist_t out = {9.0f, 9.0f};
    CHECK(oamr_diff_inverse(&bad, &t, &w) == OAMR_STATUS_INVALID);
    CHECK(w.left_rad_s == 0.0f && w.right_rad_s == 0.0f);
    CHECK(oamr_diff_inverse(&nan_geo, &t, &w) == OAMR_STATUS_INVALID);
    CHECK(oamr_diff_inverse(&geo, &tn, &w) == OAMR_STATUS_INVALID);
    CHECK(oamr_diff_inverse(&geo, NULL, &w) == OAMR_STATUS_INVALID);
    CHECK(oamr_diff_inverse(&geo, &t, NULL) == OAMR_STATUS_INVALID);
    CHECK(oamr_diff_forward(&geo, &wn, &out) == OAMR_STATUS_INVALID);
    CHECK(out.linear_mps == 0.0f && out.angular_rps == 0.0f);
    CHECK(!oamr_diff_geometry_valid(NULL));
}

static void ceiling_is_compile_time_and_0_6_gives_0_5(void)
{
    oamr_motion_limits_t l = limits();
    oamr_twist_t in = {0.6f, 0.0f};
    oamr_twist_t out;
    bool clamped = false;
    CHECK(OAMR_LINEAR_CEILING_MPS == 0.5f);
    CHECK(oamr_motion_clamp_twist(&l, &in, &out, &clamped) == OAMR_STATUS_OK);
    CHECK(clamped);
    CHECK(out.linear_mps == 0.5f);
    in.linear_mps = -0.6f;
    CHECK(oamr_motion_clamp_twist(&l, &in, &out, &clamped) == OAMR_STATUS_OK);
    CHECK(out.linear_mps == -0.5f);
    in.linear_mps = 0.2f;
    in.angular_rps = 5.0f;
    CHECK(oamr_motion_clamp_twist(&l, &in, &out, &clamped) == OAMR_STATUS_OK);
    CHECK(clamped && out.angular_rps == 1.0f && out.linear_mps == 0.2f);
}

static void config_cannot_raise_the_ceiling(void)
{
    oamr_motion_limits_t l = limits();
    oamr_twist_t in = {0.6f, 0.0f};
    oamr_twist_t out = {1.0f, 1.0f};
    l.max_linear_mps = 0.6f;
    CHECK(!oamr_motion_limits_valid(&l));
    CHECK(oamr_motion_clamp_twist(&l, &in, &out, NULL) == OAMR_STATUS_INVALID);
    CHECK(out.linear_mps == 0.0f);
    l = limits();
    l.max_wheel_rim_mps = 0.51f;
    CHECK(!oamr_motion_limits_valid(&l));
    l = limits();
    l.max_linear_mps = 0.3f; /* lowering is allowed */
    CHECK(oamr_motion_limits_valid(&l));
    l = limits();
    l.linear_decel_mps2 = NAN;
    CHECK(!oamr_motion_limits_valid(&l));
    l = limits();
    l.angular_accel_rps2 = 0.0f;
    CHECK(!oamr_motion_limits_valid(&l));
}

static void rate_limit_accel_and_decel(void)
{
    oamr_motion_limits_t l = limits();
    oamr_twist_t prev = {0.0f, 0.0f};
    oamr_twist_t target = {0.5f, 0.0f};
    oamr_twist_t out;
    int i;
    /* 0.5 m/s2 from 0 to 0.5 m/s takes 1 s = 50 ticks of 20 ms. */
    for (i = 0; i < 49; ++i) {
        CHECK(oamr_motion_rate_limit(&l, &prev, &target, 0.02f, &out) == OAMR_STATUS_OK);
        prev = out;
    }
    CHECK(prev.linear_mps < 0.5f);
    CHECK(near(prev.linear_mps, 0.49f, 1e-4f));
    CHECK(oamr_motion_rate_limit(&l, &prev, &target, 0.02f, &out) == OAMR_STATUS_OK);
    CHECK(near(out.linear_mps, 0.5f, 1e-5f));
    prev = out;
    /* Stop: 1.5 m/s2 decel, 0.5 m/s -> 0 in 1/3 s, never below zero. */
    target.linear_mps = 0.0f;
    CHECK(oamr_motion_rate_limit(&l, &prev, &target, 0.1f, &out) == OAMR_STATUS_OK);
    CHECK(near(out.linear_mps, 0.35f, 1e-5f));
    prev = out;
    CHECK(oamr_motion_rate_limit(&l, &prev, &target, 1.0f, &out) == OAMR_STATUS_OK);
    CHECK(out.linear_mps == 0.0f);
}

static void rate_limit_sign_change_passes_zero_with_decel(void)
{
    oamr_motion_limits_t l = limits();
    oamr_twist_t prev = {0.3f, 0.0f};
    oamr_twist_t target = {-0.3f, 0.0f};
    oamr_twist_t out;
    CHECK(oamr_motion_rate_limit(&l, &prev, &target, 0.1f, &out) == OAMR_STATUS_OK);
    CHECK(near(out.linear_mps, 0.15f, 1e-5f));
    prev = out;
    CHECK(oamr_motion_rate_limit(&l, &prev, &target, 0.2f, &out) == OAMR_STATUS_OK);
    CHECK(out.linear_mps == 0.0f); /* stops at zero in this step */
    prev = out;
    CHECK(oamr_motion_rate_limit(&l, &prev, &target, 0.1f, &out) == OAMR_STATUS_OK);
    CHECK(near(out.linear_mps, -0.05f, 1e-5f)); /* then accelerates */
    /* Angular uses its own limits. */
    prev.linear_mps = 0.0f;
    prev.angular_rps = 0.0f;
    target.linear_mps = 0.0f;
    target.angular_rps = 1.0f;
    CHECK(oamr_motion_rate_limit(&l, &prev, &target, 0.1f, &out) == OAMR_STATUS_OK);
    CHECK(near(out.angular_rps, 0.2f, 1e-5f));
}

static void rate_limit_rejects_bad_dt(void)
{
    oamr_motion_limits_t l = limits();
    oamr_twist_t prev = {0.2f, 0.1f};
    oamr_twist_t target = {0.5f, 0.0f};
    oamr_twist_t out;
    CHECK(oamr_motion_rate_limit(&l, &prev, &target, -0.01f, &out) == OAMR_STATUS_INVALID);
    CHECK(out.linear_mps == 0.2f && out.angular_rps == 0.1f);
    CHECK(oamr_motion_rate_limit(&l, &prev, &target, NAN, &out) == OAMR_STATUS_INVALID);
    CHECK(oamr_motion_rate_limit(&l, &prev, &target, 0.0f, &out) == OAMR_STATUS_OK);
    CHECK(out.linear_mps == 0.2f);
    prev.linear_mps = NAN;
    CHECK(oamr_motion_rate_limit(&l, &prev, &target, 0.02f, &out) == OAMR_STATUS_INVALID);
    CHECK(out.linear_mps == 0.0f);
}

static void wheel_rim_limit_keeps_turn_radius(void)
{
    oamr_motion_limits_t l = limits();
    oamr_twist_t t = {0.5f, 1.0f};
    oamr_wheel_speeds_t w;
    bool scaled = false;
    float ratio_before;
    CHECK(oamr_diff_inverse(&geo, &t, &w) == OAMR_STATUS_OK);
    ratio_before = w.left_rad_s / w.right_rad_s;
    CHECK(oamr_motion_limit_wheels(&l, &geo, &w, &scaled) == OAMR_STATUS_OK);
    CHECK(scaled);
    CHECK(near(w.right_rad_s * 0.098f, 0.5f, 1e-5f));
    CHECK(near(w.left_rad_s / w.right_rad_s, ratio_before, 1e-5f));
    w.left_rad_s = 1.0f;
    w.right_rad_s = 1.0f;
    CHECK(oamr_motion_limit_wheels(&l, &geo, &w, &scaled) == OAMR_STATUS_OK);
    CHECK(!scaled && w.left_rad_s == 1.0f);
    w.left_rad_s = NAN;
    CHECK(oamr_motion_limit_wheels(&l, &geo, &w, &scaled) == OAMR_STATUS_INVALID);
    CHECK(w.left_rad_s == 0.0f && w.right_rad_s == 0.0f);
}

static void units_rpm_and_resolution(void)
{
    oamr_drive_units_t u = {1u, 10u, 1000.0f};
    int32_t raw = 0;
    float rad = 0.0f;
    /* 0.5 m/s at r = 0.098: 5.102 rad/s = 48.72 r/min. */
    CHECK(oamr_drive_units_rad_s_to_target(&u, 0.5f / 0.098f, &raw) == OAMR_STATUS_OK);
    CHECK(raw == 49);
    u.target_divisor = 10u; /* 2026h value 10: 0.1 r/min */
    CHECK(oamr_drive_units_rad_s_to_target(&u, 0.5f / 0.098f, &raw) == OAMR_STATUS_OK);
    CHECK(raw == 487);
    CHECK(oamr_drive_units_rad_s_to_target(&u, -0.5f / 0.098f, &raw) == OAMR_STATUS_OK);
    CHECK(raw == -487);
    CHECK(oamr_drive_units_feedback_to_rad_s(&u, 487, &rad) == OAMR_STATUS_OK);
    CHECK(near(rad, 48.7f * OAMR_RAD_S_PER_RPM, 1e-4f));
    CHECK(oamr_drive_units_rad_s_to_target(&u, 1.0e6f, &raw) == OAMR_STATUS_OVERFLOW);
    CHECK(raw == 10000);
    CHECK(oamr_drive_units_rad_s_to_target(&u, -1.0e6f, &raw) == OAMR_STATUS_OVERFLOW);
    CHECK(raw == -10000);
    CHECK(oamr_drive_units_rad_s_to_target(&u, NAN, &raw) == OAMR_STATUS_INVALID);
    CHECK(raw == 0);
    u.target_divisor = 0u;
    CHECK(oamr_drive_units_rad_s_to_target(&u, 1.0f, &raw) == OAMR_STATUS_INVALID);
    CHECK(oamr_drive_units_feedback_to_rad_s(&u, 5, &rad) == OAMR_STATUS_INVALID);
    CHECK(rad == 0.0f);
}

int main(void)
{
    RUN(inverse_forward_straight);
    RUN(inverse_turn_in_place_rep103);
    RUN(inverse_arc_roundtrip);
    RUN(kinematics_reject_bad_input);
    RUN(ceiling_is_compile_time_and_0_6_gives_0_5);
    RUN(config_cannot_raise_the_ceiling);
    RUN(rate_limit_accel_and_decel);
    RUN(rate_limit_sign_change_passes_zero_with_decel);
    RUN(rate_limit_rejects_bad_dt);
    RUN(wheel_rim_limit_keeps_turn_radius);
    RUN(units_rpm_and_resolution);
    return TEST_END();
}
