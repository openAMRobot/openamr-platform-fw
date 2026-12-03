/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "oamr/swerve4.h"

#include <math.h>
#include <stdbool.h>

#define PI_F 3.14159265f

/* Test geometry: 0.6 m x 0.5 m rectangle (illustrative, no robot has it). */
static oamr_swerve4_geometry_t geo(void)
{
    oamr_swerve4_geometry_t g;
    g.module[0].x_m = 0.3f;  /* front left */
    g.module[0].y_m = 0.25f;
    g.module[1].x_m = 0.3f;  /* front right */
    g.module[1].y_m = -0.25f;
    g.module[2].x_m = -0.3f; /* rear left */
    g.module[2].y_m = 0.25f;
    g.module[3].x_m = -0.3f; /* rear right */
    g.module[3].y_m = -0.25f;
    g.max_wheel_mps = 0.5f;
    return g;
}

static bool near(float a, float b, float tol)
{
    return fabsf(a - b) <= tol;
}

static void straight_and_sideways(void)
{
    oamr_swerve4_geometry_t g = geo();
    oamr_swerve4_twist_t t = {0.3f, 0.0f, 0.0f};
    oamr_swerve4_module_state_t m[4];
    unsigned i;
    CHECK(oamr_swerve4_inverse(&g, &t, NULL, m, NULL) == OAMR_STATUS_OK);
    for (i = 0; i < 4; ++i) {
        CHECK(near(m[i].angle_rad, 0.0f, 1e-6f) && near(m[i].speed_mps, 0.3f, 1e-6f));
    }
    t.vx_mps = 0.0f;
    t.vy_mps = 0.2f;
    CHECK(oamr_swerve4_inverse(&g, &t, NULL, m, NULL) == OAMR_STATUS_OK);
    for (i = 0; i < 4; ++i) {
        CHECK(near(m[i].angle_rad, PI_F / 2.0f, 1e-6f) && near(m[i].speed_mps, 0.2f, 1e-6f));
    }
}

static void spin_in_place_tangent(void)
{
    oamr_swerve4_geometry_t g = geo();
    oamr_swerve4_twist_t t = {0.0f, 0.0f, 1.0f};
    oamr_swerve4_module_state_t m[4];
    float r = sqrtf(0.3f * 0.3f + 0.25f * 0.25f);
    unsigned i;
    CHECK(oamr_swerve4_inverse(&g, &t, NULL, m, NULL) == OAMR_STATUS_OK);
    for (i = 0; i < 4; ++i) {
        float radial = atan2f(g.module[i].y_m, g.module[i].x_m);
        CHECK(near(m[i].speed_mps, r, 1e-5f));
        CHECK(near(oamr_swerve4_wrap_angle(m[i].angle_rad - radial), PI_F / 2.0f, 1e-5f));
    }
}

static void normalisation_keeps_ratio(void)
{
    oamr_swerve4_geometry_t g = geo();
    oamr_swerve4_twist_t t = {0.5f, 0.0f, 1.0f};
    oamr_swerve4_module_state_t m[4];
    oamr_swerve4_module_state_t raw[4];
    bool scaled = false;
    unsigned i;
    float largest = 0.0f;
    g.max_wheel_mps = 100.0f;
    CHECK(oamr_swerve4_inverse(&g, &t, NULL, raw, &scaled) == OAMR_STATUS_OK);
    CHECK(!scaled);
    g.max_wheel_mps = 0.5f;
    CHECK(oamr_swerve4_inverse(&g, &t, NULL, m, &scaled) == OAMR_STATUS_OK);
    CHECK(scaled);
    for (i = 0; i < 4; ++i) {
        largest = fmaxf(largest, fabsf(m[i].speed_mps));
        CHECK(near(m[i].angle_rad, raw[i].angle_rad, 1e-6f));
        CHECK(near(m[i].speed_mps / raw[i].speed_mps, m[0].speed_mps / raw[0].speed_mps, 1e-5f));
    }
    CHECK(near(largest, 0.5f, 1e-6f));
}

static void flip_180(void)
{
    oamr_swerve4_module_state_t target = {PI_F * 0.9f, 0.4f};
    oamr_swerve4_module_state_t o = oamr_swerve4_optimise(target, 0.0f);
    CHECK(near(o.angle_rad, -PI_F * 0.1f, 1e-5f));
    CHECK(near(o.speed_mps, -0.4f, 1e-6f));
    o = oamr_swerve4_optimise(target, PI_F * 0.8f); /* close already: no flip */
    CHECK(near(o.angle_rad, PI_F * 0.9f, 1e-5f) && o.speed_mps == 0.4f);
    target.angle_rad = -PI_F * 0.95f; /* across the +-pi seam: 0.1 pi away, no flip */
    o = oamr_swerve4_optimise(target, PI_F * 0.95f);
    CHECK(near(o.angle_rad, -PI_F * 0.95f, 1e-5f) && o.speed_mps == 0.4f);
    target.angle_rad = PI_F / 2.0f + 0.01f; /* just over 90 degrees */
    o = oamr_swerve4_optimise(target, 0.0f);
    CHECK(o.speed_mps < 0.0f);
    CHECK(fabsf(oamr_swerve4_wrap_angle(o.angle_rad)) <= PI_F / 2.0f);
}

static void zero_speed_keeps_previous_angle(void)
{
    oamr_swerve4_geometry_t g = geo();
    oamr_swerve4_twist_t t = {0.0f, 0.0f, 0.0f};
    oamr_swerve4_module_state_t prev[4] = {{0.7f, 0.f}, {-0.3f, 0.f}, {1.2f, 0.f}, {0.f, 0.f}};
    oamr_swerve4_module_state_t m[4];
    CHECK(oamr_swerve4_inverse(&g, &t, prev, m, NULL) == OAMR_STATUS_OK);
    CHECK(m[0].angle_rad == 0.7f && m[2].angle_rad == 1.2f && m[1].speed_mps == 0.0f);
}

static void forward_roundtrip(void)
{
    oamr_swerve4_geometry_t g = geo();
    oamr_swerve4_twist_t cases[3] = {{0.2f, -0.1f, 0.4f}, {0.0f, 0.0f, -0.8f}, {0.3f, 0.2f, 0.0f}};
    unsigned c;
    g.max_wheel_mps = 10.0f;
    for (c = 0; c < 3; ++c) {
        oamr_swerve4_module_state_t m[4];
        oamr_swerve4_twist_t back;
        unsigned i;
        CHECK(oamr_swerve4_inverse(&g, &cases[c], NULL, m, NULL) == OAMR_STATUS_OK);
        for (i = 0; i < 4; ++i) {
            m[i] = oamr_swerve4_optimise(m[i], 0.0f); /* flips must not change the result */
        }
        CHECK(oamr_swerve4_forward(&g, m, &back) == OAMR_STATUS_OK);
        CHECK(near(back.vx_mps, cases[c].vx_mps, 1e-5f));
        CHECK(near(back.vy_mps, cases[c].vy_mps, 1e-5f));
        CHECK(near(back.wz_rps, cases[c].wz_rps, 1e-5f));
    }
}

static void forward_offset_geometry(void)
{
    /* Modules not centred on base_link: forward must still recover the twist. */
    oamr_swerve4_geometry_t g = geo();
    oamr_swerve4_twist_t t = {0.1f, 0.05f, 0.6f};
    oamr_swerve4_module_state_t m[4];
    oamr_swerve4_twist_t back;
    unsigned i;
    for (i = 0; i < 4; ++i) {
        g.module[i].x_m += 0.2f;
    }
    g.max_wheel_mps = 10.0f;
    CHECK(oamr_swerve4_inverse(&g, &t, NULL, m, NULL) == OAMR_STATUS_OK);
    CHECK(oamr_swerve4_forward(&g, m, &back) == OAMR_STATUS_OK);
    CHECK(near(back.vx_mps, 0.1f, 1e-5f) && near(back.vy_mps, 0.05f, 1e-5f));
    CHECK(near(back.wz_rps, 0.6f, 1e-5f));
}

static void invalid_inputs(void)
{
    oamr_swerve4_geometry_t g = geo();
    oamr_swerve4_twist_t t = {NAN, 0.0f, 0.0f};
    oamr_swerve4_module_state_t m[4];
    oamr_swerve4_twist_t back = {1.0f, 1.0f, 1.0f};
    CHECK(oamr_swerve4_inverse(&g, &t, NULL, m, NULL) == OAMR_STATUS_INVALID);
    CHECK(m[0].speed_mps == 0.0f);
    g.module[1] = g.module[0];
    t.vx_mps = 0.1f;
    CHECK(oamr_swerve4_inverse(&g, &t, NULL, m, NULL) == OAMR_STATUS_INVALID);
    g = geo();
    g.max_wheel_mps = 0.0f;
    CHECK(!oamr_swerve4_geometry_valid(&g));
    g = geo();
    m[0].angle_rad = INFINITY;
    CHECK(oamr_swerve4_forward(&g, m, &back) == OAMR_STATUS_INVALID);
    CHECK(back.vx_mps == 0.0f);
    CHECK(oamr_swerve4_wrap_angle(3.0f * PI_F) > 0.0f);
    CHECK(oamr_swerve4_wrap_angle(NAN) == 0.0f);
}

int main(void)
{
    RUN(straight_and_sideways);
    RUN(spin_in_place_tangent);
    RUN(normalisation_keeps_ratio);
    RUN(flip_180);
    RUN(zero_speed_keeps_previous_angle);
    RUN(forward_roundtrip);
    RUN(forward_offset_geometry);
    RUN(invalid_inputs);
    return TEST_END();
}
