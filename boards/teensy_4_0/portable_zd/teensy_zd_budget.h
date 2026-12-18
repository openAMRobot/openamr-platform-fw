/* SPDX-License-Identifier: MIT */
#ifndef TEENSY_ZD_BUDGET_H
#define TEENSY_ZD_BUDGET_H
/* Foreground I/O budget against the 20 ms control schedule. Every blocking
 * micro-ROS or Wire step has a worst-case bound and runs only if it can end
 * OAMR_BUDGET_MARGIN_US before the next scheduled control tick; otherwise it
 * is deferred to a later loop pass. The safety cutoff itself is unchanged. */
#include <stdbool.h>
#include <stdint.h>

#define OAMR_UROS_WRITE_DEADLINE_US 2000u /* whole serial write call */
#define OAMR_UROS_PUBLISH_TIMEOUT_MS 5    /* reliable delivery confirmation wait */
#define OAMR_UROS_PING_TIMEOUT_MS 10      /* connected-mode agent ping */
#define OAMR_UROS_PING_MISSES 3u          /* consecutive misses before disconnect */
#define OAMR_BUDGET_MARGIN_US 1000u

/* Worst-case bounds of the foreground steps (microseconds). */
#define OAMR_COST_RELIABLE_US (OAMR_UROS_PUBLISH_TIMEOUT_MS * 1000u + OAMR_UROS_WRITE_DEADLINE_US)
#define OAMR_COST_RELIABLE_2FRAG_US (2u * OAMR_COST_RELIABLE_US) /* Odometry > one MTU */
#define OAMR_COST_BEST_EFFORT_US OAMR_UROS_WRITE_DEADLINE_US
#define OAMR_COST_PING_US (OAMR_UROS_PING_TIMEOUT_MS * 1000u + OAMR_UROS_WRITE_DEADLINE_US)
#define OAMR_COST_SPIN_US (1000u + OAMR_UROS_WRITE_DEADLINE_US) /* spin_some(1 ms) */
#define OAMR_COST_SENSOR_READ_US 2000u /* IMU + magnetometer over Wire (estimate) */

#ifdef __cplusplus
extern "C" {
#endif

/* Time left before the next control tick; zero once it is due (wrap-safe). */
static inline uint32_t oamr_budget_remaining_us(uint32_t now_us, uint32_t next_control_us)
{
    int32_t left = (int32_t)(next_control_us - now_us);
    return left > 0 ? (uint32_t)left : 0u;
}

static inline bool oamr_budget_allows(uint32_t now_us, uint32_t next_control_us, uint32_t cost_us)
{
    return oamr_budget_remaining_us(now_us, next_control_us) >= cost_us + OAMR_BUDGET_MARGIN_US;
}

/* Telemetry messages pending for publication, in priority order (bit 0
 * first). A new telemetry cycle replaces whatever is still pending. */
typedef struct {
    uint32_t pending;
    uint32_t deferred; /* passes on which the next message did not fit */
    uint32_t replaced; /* cycles that superseded unpublished messages */
} oamr_tlm_queue_t;

static inline void oamr_tlm_load(oamr_tlm_queue_t *q, uint32_t mask)
{
    if (q->pending != 0u) ++q->replaced;
    q->pending = mask;
}

/* Index of the message to publish now, or -1. The first pending message
 * either fits the budget or blocks this pass; order is never skipped. */
static inline int oamr_tlm_next(oamr_tlm_queue_t *q, uint32_t now_us, uint32_t next_control_us,
                                const uint32_t *cost_us, unsigned count)
{
    unsigned i;
    for (i = 0u; i < count && i < 32u; ++i) {
        uint32_t bit = 1u << i;
        if ((q->pending & bit) == 0u) continue;
        if (!oamr_budget_allows(now_us, next_control_us, cost_us[i])) {
            ++q->deferred;
            return -1;
        }
        q->pending &= ~bit;
        return (int)i;
    }
    return -1;
}

/* Connected-mode ping outcome; true when the agent is to be treated as lost. */
static inline bool oamr_ping_lost(uint32_t *misses, bool ok)
{
    if (ok) {
        *misses = 0u;
        return false;
    }
    if (*misses < OAMR_UROS_PING_MISSES) ++*misses;
    return *misses >= OAMR_UROS_PING_MISSES;
}

#ifdef __cplusplus
}
#endif

#endif
