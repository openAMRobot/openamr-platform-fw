/* SPDX-License-Identifier: MIT */
#ifndef TEENSY_ZD_BUDGET_H
#define TEENSY_ZD_BUDGET_H
/* Foreground I/O budget against the 20 ms control schedule. Every blocking
 * micro-ROS or Wire step has a worst-case bound and runs only if it can end
 * OAMR_BUDGET_MARGIN_US before the next scheduled control tick; otherwise it
 * is deferred to a later loop pass. The safety cutoff itself is unchanged. */
#include <stdbool.h>
#include <stddef.h>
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
#define OAMR_COST_IMU_RECOVERY_US 5000u /* Wire.begin + MPU restart (estimate; item 7) */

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

/* ---- Whole-operation I/O bound (T3) ----
 * One XRCE operation (ping, executor spin, publish with its confirmation
 * wait, a multi-fragment flush) calls the transport many times. Each call has
 * its own limit, and in connected mode every call also stops at one shared
 * absolute deadline: the next control tick minus the margin. An operation that
 * overruns its estimate therefore fails instead of delaying the tick. The
 * deadline is checked after every chunk, not only when no progress is made. */
typedef struct {
    void *ctx;
    int (*room)(void *ctx);                                   /* bytes writable now, <= 0: none */
    size_t (*write)(void *ctx, const uint8_t *buf, size_t len); /* bytes accepted */
    int (*read_byte)(void *ctx);                              /* next byte, < 0: none waiting */
    uint32_t (*now_us)(void *ctx);
} oamr_io_port_t;

typedef struct {
    bool bounded;         /* connected mode: the shared deadline applies */
    uint32_t deadline_us; /* absolute, micros() clock */
    uint32_t cut_writes;  /* write calls stopped by the deadline */
    uint32_t cut_reads;   /* read calls stopped by the deadline */
} oamr_io_bound_t;

static inline void oamr_io_bound_to_tick(oamr_io_bound_t *b, uint32_t next_control_us)
{
    b->bounded = true;
    b->deadline_us = next_control_us - OAMR_BUDGET_MARGIN_US;
}

static inline void oamr_io_unbound(oamr_io_bound_t *b)
{
    b->bounded = false;
}

static inline bool oamr_io_expired(const oamr_io_bound_t *b, uint32_t now_us)
{
    return b->bounded && (int32_t)(now_us - b->deadline_us) >= 0;
}

/* Sends what fits before call_limit_us from entry or the shared deadline.
 * *errcode is 1 when the deadline cut a write short, else 0. */
static inline size_t oamr_io_write(const oamr_io_port_t *p, oamr_io_bound_t *b,
                                   const uint8_t *buf, size_t len, uint32_t call_limit_us,
                                   uint8_t *errcode)
{
    const uint32_t start_us = p->now_us(p->ctx);
    size_t sent = 0u;
    if (errcode != NULL) *errcode = 0u;
    while (sent < len) {
        const uint32_t now_us = p->now_us(p->ctx);
        int room;
        if (oamr_io_expired(b, now_us)) {
            ++b->cut_writes;
            if (errcode != NULL) *errcode = 1u;
            break;
        }
        if ((uint32_t)(now_us - start_us) >= call_limit_us) break;
        room = p->room(p->ctx);
        if (room > 0) {
            size_t chunk = len - sent;
            if (chunk > (size_t)room) chunk = (size_t)room;
            sent += p->write(p->ctx, buf + sent, chunk);
        }
    }
    return sent;
}

/* Receive bytes copied between two deadline checks (fix3.1: queued bytes
 * are no longer drained past the deadline). */
#define OAMR_IO_RX_CHECK_BYTES 16u

/* Returns what has arrived, waiting at most wait_us for the first byte and
 * never past the shared deadline, also while draining queued bytes. An empty
 * read is not a transport fault. */
static inline size_t oamr_io_read(const oamr_io_port_t *p, oamr_io_bound_t *b, uint8_t *buf,
                                  size_t len, uint32_t wait_us, uint8_t *errcode)
{
    const uint32_t start_us = p->now_us(p->ctx);
    size_t got = 0u;
    if (errcode != NULL) *errcode = 0u;
    for (;;) {
        uint32_t now_us;
        bool cut = false;
        while (got < len) {
            int c = p->read_byte(p->ctx);
            if (c < 0) break;
            buf[got++] = (uint8_t)c;
            if (got % OAMR_IO_RX_CHECK_BYTES == 0u && oamr_io_expired(b, p->now_us(p->ctx))) {
                cut = true;
                break;
            }
        }
        now_us = p->now_us(p->ctx);
        if (cut || (got == 0u && oamr_io_expired(b, now_us))) {
            ++b->cut_reads;
            break;
        }
        if (got != 0u || (uint32_t)(now_us - start_us) >= wait_us) break;
    }
    return got;
}

#ifdef __cplusplus
}
#endif

#endif
