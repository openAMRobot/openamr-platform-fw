/* SPDX-License-Identifier: MIT */
/*
 * Range sensor metadata, frame names and the published value rule for the
 * six sensor_msgs/Range topics of the base controller. Header only and free
 * of micro-ROS types so the host tests check exactly what the board and the
 * SIL node publish.
 *
 * Frame names are the host URDF link names (openamr-platform-sw
 * openamrobot_description config/sensor_frames.yaml and sensors.xacro, as in
 * platform-sw #215): tof_front, tof_rear, us_front_left, us_front_right,
 * us_rear_left, us_rear_right.
 *
 * Limits, from the vendor datasheets (document, page):
 * - Benewake TF-Luna, PD-TF-Luna-Datasheet-A05, page 1 "Operating range":
 *   0.2 m to 8 m (90 % reflectivity; 0.2 m to 2.5 m at 10 %). Page 2: FOV 2
 *   degrees. Range message radiation type INFRARED.
 * - MaxBotix MB1240 (XL-MaxSonar-EZ4), datasheet PD11840l, page 1: range
 *   information from 20 cm out to 765 cm; page 2 (pin 5 TX): serial range
 *   "up to a maximum of 765cm". The 25 cm minimum of the release notes on
 *   page 2 applies to MB1200, MB1210, MB1260 and MB1261, not to MB1240.
 *   The datasheet gives beam patterns, not one angle: the field of view is a
 *   TODO(Evans) parameter (0 until measured or ruled).
 */
#ifndef OAMR_UROS_RANGE_H
#define OAMR_UROS_RANGE_H

#include "oamr/uros_app.h"

#include <math.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OAMR_TFLUNA_MIN_RANGE_M 0.2f     /* PD-TF-Luna-Datasheet-A05 p.1 */
#define OAMR_TFLUNA_MAX_RANGE_M 8.0f     /* PD-TF-Luna-Datasheet-A05 p.1 */
#define OAMR_TFLUNA_FOV_RAD 0.034906585f /* 2 degrees, A05 p.2 */
#define OAMR_MB1240_MIN_RANGE_M 0.20f    /* PD11840l p.1 */
#define OAMR_MB1240_MAX_RANGE_M 7.65f    /* PD11840l p.1, p.2 */
#ifndef OAMR_MB1240_FOV_RAD
#define OAMR_MB1240_FOV_RAD 0.0f /* TODO(Evans): beam width not one number in PD11840l */
#endif

#define OAMR_UROS_RANGE_RADIATION_ULTRASOUND 0u
#define OAMR_UROS_RANGE_RADIATION_INFRARED 1u

/* Frame ids in OAMR_UROS_RANGE_* order: the host URDF link names. */
#define OAMR_UROS_RANGE_FRAMES                                                   \
    {"tof_front",      "tof_rear",     "us_front_left",                         \
     "us_front_right", "us_rear_left", "us_rear_right"}

/* Frame id of Range index i (OAMR_UROS_RANGE_*), NULL when out of range. */
static inline const char *oamr_uros_range_frame(unsigned int i)
{
    static const char *const k_frames[OAMR_UROS_RANGE_COUNT] = OAMR_UROS_RANGE_FRAMES;
    return (i < OAMR_UROS_RANGE_COUNT) ? k_frames[i] : (const char *)0;
}

/* Datasheet metadata of the fitted sensors: two TF-Luna, four MB1240. */
static inline void oamr_uros_range_meta_defaults(oamr_uros_range_meta_t meta[OAMR_UROS_RANGE_COUNT])
{
    unsigned int i;
    for (i = 0u; i < OAMR_UROS_RANGE_COUNT; ++i) {
        bool tof = (i == OAMR_UROS_RANGE_TOF_FRONT) || (i == OAMR_UROS_RANGE_TOF_REAR);
        meta[i].min_range_m = tof ? OAMR_TFLUNA_MIN_RANGE_M : OAMR_MB1240_MIN_RANGE_M;
        meta[i].max_range_m = tof ? OAMR_TFLUNA_MAX_RANGE_M : OAMR_MB1240_MAX_RANGE_M;
        meta[i].field_of_view_rad = tof ? OAMR_TFLUNA_FOV_RAD : OAMR_MB1240_FOV_RAD;
        meta[i].radiation_type = (uint8_t)(tof ? OAMR_UROS_RANGE_RADIATION_INFRARED
                                               : OAMR_UROS_RANGE_RADIATION_ULTRASOUND);
    }
}

/* Known when the sample is fresh, finite and the sensor's limits are set.
 * An unknown reading publishes NaN, never +Inf (free space). */
static inline bool oamr_uros_range_known(const oamr_uros_range_meta_t *meta,
                                         const oamr_uros_range_t *sample)
{
    return sample->fresh && (meta->max_range_m > meta->min_range_m) && isfinite(sample->range_m);
}

static inline float oamr_uros_range_value(const oamr_uros_range_meta_t *meta,
                                          const oamr_uros_range_t *sample)
{
    return oamr_uros_range_known(meta, sample) ? sample->range_m : NAN;
}

#ifdef __cplusplus
}
#endif

#endif /* OAMR_UROS_RANGE_H */
