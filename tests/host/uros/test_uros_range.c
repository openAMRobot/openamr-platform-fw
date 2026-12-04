/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "oamr/uros_range.h"

#include <math.h>
#include <string.h>

static oamr_uros_range_meta_t meta[OAMR_UROS_RANGE_COUNT];

static void frames_are_host_urdf_links(void)
{
    static const char *const expected[OAMR_UROS_RANGE_COUNT] = {
        "tof_front", "tof_rear", "us_front_left", "us_front_right", "us_rear_left", "us_rear_right"};
    static const char *const k_table[OAMR_UROS_RANGE_COUNT] = OAMR_UROS_RANGE_FRAMES;
    unsigned int i;

    for (i = 0u; i < OAMR_UROS_RANGE_COUNT; ++i) {
        CHECK(strcmp(oamr_uros_range_frame(i), expected[i]) == 0);
        CHECK(strcmp(k_table[i], expected[i]) == 0);
    }
    CHECK(strcmp(oamr_uros_range_frame(OAMR_UROS_RANGE_US_FL), "us_front_left") == 0);
    CHECK(strcmp(oamr_uros_range_frame(OAMR_UROS_RANGE_US_RR), "us_rear_right") == 0);
    CHECK(oamr_uros_range_frame(OAMR_UROS_RANGE_COUNT) == NULL);
}

static void every_sensor_has_datasheet_limits(void)
{
    unsigned int i;

    memset(meta, 0, sizeof(meta));
    oamr_uros_range_meta_defaults(meta);
    for (i = 0u; i < OAMR_UROS_RANGE_COUNT; ++i) {
        CHECK(meta[i].min_range_m > 0.0f);
        CHECK(meta[i].max_range_m > meta[i].min_range_m);
        CHECK(isfinite(meta[i].max_range_m));
    }
    /* TF-Luna, PD-TF-Luna-Datasheet-A05 p.1: 0.2 m to 8 m; FOV 2 degrees. */
    CHECK(meta[OAMR_UROS_RANGE_TOF_FRONT].min_range_m == 0.2f);
    CHECK(meta[OAMR_UROS_RANGE_TOF_FRONT].max_range_m == 8.0f);
    CHECK(meta[OAMR_UROS_RANGE_TOF_REAR].max_range_m == 8.0f);
    CHECK(fabsf(meta[OAMR_UROS_RANGE_TOF_REAR].field_of_view_rad - 0.0349066f) < 1e-6f);
    CHECK(meta[OAMR_UROS_RANGE_TOF_FRONT].radiation_type == OAMR_UROS_RANGE_RADIATION_INFRARED);
    /* MB1240, PD11840l p.1 and p.2: 20 cm to 765 cm. */
    for (i = OAMR_UROS_RANGE_US_FL; i <= OAMR_UROS_RANGE_US_RR; ++i) {
        CHECK(meta[i].min_range_m == 0.20f);
        CHECK(meta[i].max_range_m == 7.65f);
        CHECK(meta[i].radiation_type == OAMR_UROS_RANGE_RADIATION_ULTRASOUND);
    }
}

static void fresh_valid_sample_publishes_finite_range(void)
{
    unsigned int i;

    oamr_uros_range_meta_defaults(meta);
    for (i = 0u; i < OAMR_UROS_RANGE_COUNT; ++i) {
        oamr_uros_range_t s = {true, 1.23f, 1000u};
        CHECK(oamr_uros_range_known(&meta[i], &s));
        CHECK(isfinite(oamr_uros_range_value(&meta[i], &s)));
        CHECK(oamr_uros_range_value(&meta[i], &s) == 1.23f);
    }
}

static void stale_or_invalid_sample_is_nan_never_inf(void)
{
    oamr_uros_range_t stale = {false, 1.0f, 1000u};
    oamr_uros_range_t inf = {true, INFINITY, 1000u};
    oamr_uros_range_meta_t unset = {0.0f, 0.0f, 0.0f, 0u};
    oamr_uros_range_t fresh = {true, 1.0f, 1000u};

    oamr_uros_range_meta_defaults(meta);
    CHECK(isnan(oamr_uros_range_value(&meta[OAMR_UROS_RANGE_US_FL], &stale)));
    CHECK(isnan(oamr_uros_range_value(&meta[OAMR_UROS_RANGE_US_FL], &inf)));
    /* The old defect: limits left at zero made every Range NaN. */
    CHECK(isnan(oamr_uros_range_value(&unset, &fresh)));
}

int main(void)
{
    RUN(frames_are_host_urdf_links);
    RUN(every_sensor_has_datasheet_limits);
    RUN(fresh_valid_sample_publishes_finite_range);
    RUN(stale_or_invalid_sample_is_nan_never_inf);
    return TEST_END();
}
