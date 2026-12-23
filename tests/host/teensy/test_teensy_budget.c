/* Foreground I/O budget and telemetry deferral used by the Teensy sketch. */
#include <string.h>

#include "teensy_zd_budget.h"
#include "teensy_zd_i2c_guard.h"
#include "teensy_zd_imu_health.h"
#include "test_harness.h"

static void remaining_is_wrap_safe(void)
{
    CHECK(oamr_budget_remaining_us(1000u, 21000u) == 20000u);
    CHECK(oamr_budget_remaining_us(0xFFFFF000u, 0x00000800u) == 0x1800u);
    CHECK(oamr_budget_remaining_us(21000u, 21000u) == 0u);
    CHECK(oamr_budget_remaining_us(21001u, 21000u) == 0u); /* late: nothing fits */
    CHECK(oamr_budget_remaining_us(0x00000100u, 0xFFFFFF00u) == 0u);
}

static void allows_includes_margin(void)
{
    const uint32_t cost = OAMR_COST_RELIABLE_US;
    CHECK(oamr_budget_allows(0u, cost + OAMR_BUDGET_MARGIN_US, cost));
    CHECK(!oamr_budget_allows(1u, cost + OAMR_BUDGET_MARGIN_US, cost));
    CHECK(!oamr_budget_allows(0xFFFFFFF0u, 0x10u, 1u));
    /* The worst single step still fits a full 20 ms control period. */
    CHECK(OAMR_COST_RELIABLE_2FRAG_US + OAMR_BUDGET_MARGIN_US < 20000u);
    CHECK(OAMR_COST_PING_US + OAMR_BUDGET_MARGIN_US < 20000u);
}

static void deferral_keeps_order_and_pending(void)
{
    const uint32_t cost[3] = {14000u, 7000u, 2000u};
    oamr_tlm_queue_t q = {0u, 0u, 0u};
    oamr_tlm_load(&q, 0x7u);
    /* 10 ms left: message 0 does not fit and blocks the cheaper ones. */
    CHECK(oamr_tlm_next(&q, 10000u, 20000u, cost, 3u) == -1);
    CHECK(q.pending == 0x7u && q.deferred == 1u);
    CHECK(oamr_tlm_next(&q, 0u, 20000u, cost, 3u) == 0);
    CHECK(oamr_tlm_next(&q, 0u, 20000u, cost, 3u) == 1);
    CHECK(oamr_tlm_next(&q, 17500u, 20000u, cost, 3u) == -1); /* 2.5 ms < 3 ms */
    CHECK(oamr_tlm_next(&q, 17000u, 20000u, cost, 3u) == 2);
    CHECK(q.pending == 0u);
    CHECK(oamr_tlm_next(&q, 0u, 20000u, cost, 3u) == -1);
    CHECK(q.deferred == 2u);
}

static void new_cycle_replaces_unpublished(void)
{
    const uint32_t cost[2] = {1000u, 1000u};
    oamr_tlm_queue_t q = {0u, 0u, 0u};
    oamr_tlm_load(&q, 0x3u);
    CHECK(oamr_tlm_next(&q, 0u, 20000u, cost, 2u) == 0);
    oamr_tlm_load(&q, 0x1u); /* odometry not fresh this cycle: no bit 1 */
    CHECK(q.replaced == 1u && q.pending == 0x1u);
    CHECK(oamr_tlm_next(&q, 0u, 20000u, cost, 2u) == 0);
    CHECK(oamr_tlm_next(&q, 0u, 20000u, cost, 2u) == -1);
    oamr_tlm_load(&q, 0x2u);
    CHECK(q.replaced == 1u);
}

static void ping_needs_consecutive_misses(void)
{
    uint32_t misses = 0u;
    CHECK(!oamr_ping_lost(&misses, false));
    CHECK(!oamr_ping_lost(&misses, false));
    CHECK(!oamr_ping_lost(&misses, true));
    CHECK(misses == 0u);
    CHECK(!oamr_ping_lost(&misses, false));
    CHECK(!oamr_ping_lost(&misses, false));
    CHECK(oamr_ping_lost(&misses, false));
    CHECK(oamr_ping_lost(&misses, false));
}

/* A USB CDC double: every write call accepts up to 42 bytes and costs
 * write_cost_us; bytes arrive in the receive queue as configured. */
typedef struct {
    uint32_t now_us;
    uint32_t write_cost_us;
    int room;
    size_t written;
    unsigned writes;
    int rx_left;
    uint32_t rx_cost_us;
} fake_port_t;

static int fake_room(void *ctx) { return ((fake_port_t *)ctx)->room; }
static size_t fake_write(void *ctx, const uint8_t *buf, size_t len)
{
    fake_port_t *f = (fake_port_t *)ctx;
    (void)buf;
    if (len > 42u) len = 42u;
    f->now_us += f->write_cost_us;
    f->written += len;
    ++f->writes;
    return len;
}
static int fake_read_byte(void *ctx)
{
    fake_port_t *f = (fake_port_t *)ctx;
    f->now_us += f->rx_cost_us;
    if (f->rx_left <= 0) return -1;
    --f->rx_left;
    return 0x7e;
}
static uint32_t fake_now(void *ctx) { return ((fake_port_t *)ctx)->now_us; }

static oamr_io_port_t port_of(fake_port_t *f)
{
    oamr_io_port_t p;
    p.ctx = f;
    p.room = fake_room;
    p.write = fake_write;
    p.read_byte = fake_read_byte;
    p.now_us = fake_now;
    return p;
}

/* T3: a write that keeps making progress still stops at the shared
 * deadline (the old loop checked the clock only when nothing was written). */
static void write_progress_stops_at_shared_deadline(void)
{
    static const uint8_t frame[512] = {0};
    fake_port_t f = {0u, 300u, 64, 0u, 0u, 0, 0u};
    oamr_io_port_t p = port_of(&f);
    oamr_io_bound_t b = {false, 0u, 0u, 0u};
    uint8_t err = 7u;
    size_t n;
    f.now_us = 0xFFFFFF00u;                       /* the deadline lies past the 32-bit wrap */
    oamr_io_bound_to_tick(&b, 0xFFFFFF00u + 2000u); /* deadline 1 ms ahead */
    n = oamr_io_write(&p, &b, frame, sizeof(frame), OAMR_UROS_WRITE_DEADLINE_US, &err);
    CHECK(n < sizeof(frame));
    CHECK(err == 1u && b.cut_writes == 1u);
    CHECK(f.now_us < 0x1000u); /* it did wrap */
    CHECK((uint32_t)(f.now_us - 0xFFFFFF00u) <= 1000u + f.write_cost_us);
    /* Unbounded (session setup): the per-call limit applies, also on progress. */
    oamr_io_unbound(&b);
    f.writes = 0u; f.written = 0u;
    n = oamr_io_write(&p, &b, frame, sizeof(frame), 1000u, &err);
    CHECK(err == 0u && n < sizeof(frame) && f.writes <= 4u);
    /* Plenty of time: everything is written in chunks, no error. */
    f.write_cost_us = 10u; f.written = 0u;
    oamr_io_bound_to_tick(&b, f.now_us + 20000u);
    n = oamr_io_write(&p, &b, frame, sizeof(frame), OAMR_UROS_WRITE_DEADLINE_US, &err);
    CHECK(n == sizeof(frame) && f.written == sizeof(frame) && err == 0u);
}

static void read_never_waits_past_shared_deadline(void)
{
    uint8_t buf[64];
    fake_port_t f = {1000u, 0u, 0, 0u, 0u, 0, 1u};
    oamr_io_port_t p = port_of(&f);
    oamr_io_bound_t b = {false, 0u, 0u, 0u};
    uint8_t err = 7u;
    oamr_io_bound_to_tick(&b, 1000u + 3000u); /* 2 ms to the deadline */
    CHECK(oamr_io_read(&p, &b, buf, sizeof(buf), 10000u, &err) == 0u);
    CHECK(err == 0u && b.cut_reads == 1u);   /* an empty read is not a fault */
    CHECK(f.now_us - 1000u <= 2000u + 2u);
    /* Bytes already waiting are returned at once. */
    f.rx_left = 5;
    CHECK(oamr_io_read(&p, &b, buf, sizeof(buf), 10000u, &err) == 5u);
    /* Unbounded: waits the caller's timeout only. */
    oamr_io_unbound(&b);
    f.now_us = 0u;
    CHECK(oamr_io_read(&p, &b, buf, sizeof(buf), 500u, &err) == 0u);
    CHECK(f.now_us >= 500u && f.now_us <= 502u);
}

/* T7: a short or failed I2C read between two good ones invalidates exactly
 * the sample it belongs to. */
static int8_t fake_read_bytes(oamr_i2c_stats_t *s, int8_t result, uint8_t want)
{
    return oamr_i2c_note(s, result, want);
}

static bool take_sample(oamr_i2c_stats_t *s, int8_t gyro, int8_t accel)
{
    const uint32_t mark = oamr_i2c_mark(s);
    (void)fake_read_bytes(s, gyro, 6u);
    (void)fake_read_bytes(s, accel, 6u);
    return oamr_i2c_clean_since(s, mark);
}

static void short_i2c_read_invalidates_only_its_sample(void)
{
    oamr_i2c_stats_t s = {0u, 0u};
    unsigned published = 0u;
    CHECK(take_sample(&s, 6, 6));
    published += 1u;
    CHECK(!take_sample(&s, 2, 6));  /* short gyro read */
    CHECK(!take_sample(&s, 6, -1)); /* NACK on the accelerometer */
    CHECK(!take_sample(&s, 0, 6));  /* nothing returned */
    CHECK(take_sample(&s, 6, 6));
    published += 1u;
    CHECK(published == 2u && s.reads == 10u && s.short_reads == 3u);
}

/* Item 7 / fix3.1: per-axis stale detection (Astra fix3 review: a constant
 * gyro z of 2.278 rad/s with ordinary accelerometer noise passed 100/100). */
static double noise(unsigned i, unsigned k)
{
    /* deterministic, never repeats on consecutive samples */
    return 0.0006 * (double)((i * 7u + k * 13u) % 11u) - 0.003;
}

static void sample_of(double v[6], unsigned i, double gz)
{
    v[0] = 0.0; v[1] = 0.0; v[2] = gz;
    v[3] = 0.12 + noise(i, 1u); v[4] = -0.31 + noise(i, 2u); v[5] = 9.79 + noise(i, 3u);
}

static void stuck_yaw_with_accel_noise_is_rejected_100_of_100(void)
{
    oamr_imu_health_t h;
    unsigned published = 0u;
    unsigned i;
    oamr_imu_health_init(&h, true);
    for (i = 0u; i < 100u; ++i) {
        double v[6];
        sample_of(v, i, 2.278);
        if (oamr_imu_health_sample(&h, v, true)) ++published;
    }
    CHECK(published == 0u);
    CHECK((h.stale_axes & 0x4u) != 0u && (h.stale_axes & 0x38u) == 0u);
    CHECK(oamr_imu_recovery_due(&h, 0u));
}

static void yaw_freezing_mid_run_leaks_at_most_two_samples(void)
{
    oamr_imu_health_t h;
    unsigned published_frozen = 0u;
    unsigned i;
    oamr_imu_health_init(&h, true);
    for (i = 0u; i < 50u; ++i) { /* turning: z changes every sample */
        double v[6];
        sample_of(v, i, 0.5 + 0.0002 * (double)(i % 7u) + 0.00001 * (double)i);
        (void)oamr_imu_health_sample(&h, v, true);
    }
    CHECK(h.eligible == 48u); /* only the warm-up was withheld */
    for (i = 50u; i < 150u; ++i) {
        double v[6];
        sample_of(v, i, 0.75);
        if (oamr_imu_health_sample(&h, v, true)) ++published_frozen;
    }
    CHECK(published_frozen <= OAMR_IMU_GYRO_REPEAT - 1u);
    /* Release only after OAMR_IMU_RELEASE changing samples on that axis. */
    for (i = 150u; i < 150u + OAMR_IMU_RELEASE - 1u; ++i) {
        double v[6];
        sample_of(v, i, 0.6 + 0.001 * (double)(i - 150u));
        CHECK(!oamr_imu_health_sample(&h, v, true));
    }
    {
        double v[6];
        sample_of(v, 999u, 0.9);
        CHECK(oamr_imu_health_sample(&h, v, true));
    }
}

static void legitimate_rest_is_published(void)
{
    oamr_imu_health_t h;
    unsigned i;
    oamr_imu_health_init(&h, true);
    for (i = 0u; i < 500u; ++i) {
        double v[6];
        sample_of(v, i, 0.0); /* deadband: gyro exactly zero, accel noise */
        (void)oamr_imu_health_sample(&h, v, true);
    }
    CHECK(h.eligible == 500u - OAMR_IMU_WARMUP && h.stale_events == 0u);
}

/* fix3.2 item 4 (Astra fix3.1 re-check 2): three equal codes 80 LSB above
 * the bias trip the yaw axis; back at rest (deadband zero, accel noise) the
 * axis is released after OAMR_IMU_RELEASE samples, also after a restart. */
static void false_trip_at_rest_is_released_in_the_deadband(void)
{
    oamr_imu_health_t h;
    const double lsb80 = 80.0 * 250.0 / 32768.0 * 3.14159265358979 / 180.0; /* 0.0107 rad/s */
    unsigned i;
    unsigned before;
    unsigned published = 0u;
    oamr_imu_health_init(&h, true);
    for (i = 0u; i < 10u; ++i) {
        double v[6];
        sample_of(v, i, 0.0);
        (void)oamr_imu_health_sample(&h, v, true);
    }
    for (i = 10u; i < 13u; ++i) {
        double v[6];
        sample_of(v, i, lsb80);
        (void)oamr_imu_health_sample(&h, v, true);
    }
    CHECK((h.stale_axes & 0x4u) != 0u && h.stale_events == 1u);
    oamr_imu_recovery_done(&h, 0u, true); /* restart reported OK, stale bit kept */
    before = h.eligible;
    for (i = 13u; i < 113u; ++i) {
        double v[6];
        sample_of(v, i, 0.0);
        if (oamr_imu_health_sample(&h, v, true)) ++published;
    }
    CHECK(h.stale_axes == 0u);
    CHECK(published == 100u - (OAMR_IMU_RELEASE - 1u) && h.eligible - before == published);
}

static void frozen_sensor_at_rest_is_rejected(void)
{
    oamr_imu_health_t h;
    const double v[6] = {0.0, 0.0, 0.0, 0.12, -0.31, 9.79};
    unsigned i;
    oamr_imu_health_init(&h, true);
    for (i = 0u; i < 100u; ++i) (void)oamr_imu_health_sample(&h, v, true);
    CHECK(h.eligible <= OAMR_IMU_ACCEL_REPEAT - 1u - OAMR_IMU_WARMUP);
    CHECK((h.stale_axes & 0x38u) == 0x38u);
}

static void out_of_range_gyro_is_rejected(void)
{
    oamr_imu_health_t h;
    unsigned i;
    unsigned published = 0u;
    oamr_imu_health_init(&h, true);
    for (i = 0u; i < 20u; ++i) {
        double v[6];
        sample_of(v, i, 4.36 + 0.001 * (double)i); /* at full scale */
        if (oamr_imu_health_sample(&h, v, true)) ++published;
    }
    CHECK(published == 0u && (h.last_reason & OAMR_IMU_WITHHELD_RANGE) != 0u);
}

static void rejected_calibration_withholds_everything(void)
{
    oamr_imu_health_t h;
    const double ok1[3] = {0.02, -0.03, 0.01}, ok2[3] = {0.021, -0.035, 0.012};
    const double moved[3] = {0.02, -0.03, 0.06}; /* turned during calibration */
    const double big[3] = {0.2, 0.0, 0.0};
    unsigned i;
    CHECK(oamr_imu_cal_accept(ok1, ok2, 0u));
    CHECK(!oamr_imu_cal_accept(ok1, ok2, 1u));
    CHECK(!oamr_imu_cal_accept(ok1, moved, 0u));
    CHECK(!oamr_imu_cal_accept(big, big, 0u));
    oamr_imu_health_init(&h, false);
    for (i = 0u; i < 50u; ++i) {
        double v[6];
        sample_of(v, i, 0.0);
        CHECK(!oamr_imu_health_sample(&h, v, true));
    }
    CHECK((h.last_reason & OAMR_IMU_WITHHELD_CAL) != 0u);
}

static void failing_reads_request_bounded_recovery(void)
{
    oamr_imu_health_t h;
    const double v[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 9.81};
    unsigned i;
    oamr_imu_health_init(&h, true);
    for (i = 0u; i < OAMR_IMU_FAIL_LIMIT - 1u; ++i) CHECK(!oamr_imu_health_sample(&h, v, false));
    CHECK(!oamr_imu_recovery_due(&h, 0u));
    CHECK(!oamr_imu_health_sample(&h, v, false));
    CHECK(oamr_imu_recovery_due(&h, 0u));
    for (i = 0u; i < 20u; ++i) {
        uint32_t now = i * OAMR_IMU_RECOVERY_PERIOD_MS;
        unsigned k;
        for (k = 0u; k < OAMR_IMU_FAIL_LIMIT; ++k) (void)oamr_imu_health_sample(&h, v, false);
        if (oamr_imu_recovery_due(&h, now)) oamr_imu_recovery_done(&h, now, false);
    }
    CHECK(h.recoveries == OAMR_IMU_RECOVERY_MAX);
    CHECK(!oamr_imu_health_sample(&h, v, true)); /* warm-up after the restart */
}

/* Item 3: the slow-read backoff across the 2^31 and 2^32 millis() boundaries. */
static void backoff_is_correct_across_uptime_boundaries(void)
{
    static const uint32_t starts[4] = {0u, 0x7FFFFE00u, 0x7FFFFFFFu, 0xFFFFFF00u};
    oamr_imu_backoff_t b = {false, 0u};
    unsigned i;
    /* Never started: never blocks, at any uptime. */
    CHECK(!oamr_imu_backoff_blocks(&b, 0x80000000u));
    CHECK(!oamr_imu_backoff_blocks(&b, 0xFFFFFFFFu));
    for (i = 0u; i < 4u; ++i) {
        oamr_imu_backoff_start(&b, starts[i]);
        CHECK(oamr_imu_backoff_blocks(&b, starts[i]));
        CHECK(oamr_imu_backoff_blocks(&b, starts[i] + OAMR_IMU_BACKOFF_MS - 1u));
        CHECK(!oamr_imu_backoff_blocks(&b, starts[i] + OAMR_IMU_BACKOFF_MS));
        /* Retired: a later time half a range away does not block again. */
        CHECK(!oamr_imu_backoff_blocks(&b, starts[i] + 0x80000000u));
    }
}

/* T3 fix3.1: bytes already queued are not drained past the deadline. */
static void read_stops_draining_at_deadline(void)
{
    uint8_t buf[64];
    fake_port_t f = {0u, 0u, 0, 0u, 0u, 42, 10u};
    oamr_io_port_t p = port_of(&f);
    oamr_io_bound_t b = {false, 0u, 0u, 0u};
    uint8_t err = 7u;
    size_t n;
    f.now_us = 1001u;
    oamr_io_bound_to_tick(&b, 2000u); /* deadline 1000: already 1 us past */
    n = oamr_io_read(&p, &b, buf, sizeof(buf), 10000u, &err);
    CHECK(n <= OAMR_IO_RX_CHECK_BYTES && b.cut_reads == 1u);
    CHECK(f.now_us - 1001u <= 10u * (OAMR_IO_RX_CHECK_BYTES + 1u));
    /* Unbounded (session setup): the queued bytes are returned. */
    oamr_io_unbound(&b);
    n = oamr_io_read(&p, &b, buf, sizeof(buf), 10000u, &err);
    CHECK(n == 42u - OAMR_IO_RX_CHECK_BYTES);
}

int main(void)
{
    RUN(remaining_is_wrap_safe);
    RUN(allows_includes_margin);
    RUN(deferral_keeps_order_and_pending);
    RUN(new_cycle_replaces_unpublished);
    RUN(ping_needs_consecutive_misses);
    RUN(write_progress_stops_at_shared_deadline);
    RUN(read_never_waits_past_shared_deadline);
    RUN(short_i2c_read_invalidates_only_its_sample);
    RUN(stuck_yaw_with_accel_noise_is_rejected_100_of_100);
    RUN(yaw_freezing_mid_run_leaks_at_most_two_samples);
    RUN(legitimate_rest_is_published);
    RUN(false_trip_at_rest_is_released_in_the_deadband);
    RUN(frozen_sensor_at_rest_is_rejected);
    RUN(out_of_range_gyro_is_rejected);
    RUN(rejected_calibration_withholds_everything);
    RUN(failing_reads_request_bounded_recovery);
    RUN(backoff_is_correct_across_uptime_boundaries);
    RUN(read_stops_draining_at_deadline);
    return TEST_END();
}
