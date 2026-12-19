/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "oamr/byte_ring.h"

#include <pthread.h>
#include <stdint.h>
#include <string.h>

_Static_assert(OAMR_BYTE_RING_SIZE_VALID(2u), "2 is a valid size");
_Static_assert(OAMR_BYTE_RING_SIZE_VALID(1024u), "1024 is a valid size");
_Static_assert(OAMR_BYTE_RING_SIZE_VALID(0x80000000u), "2^31 is the largest valid size");
_Static_assert(!OAMR_BYTE_RING_SIZE_VALID(0u), "0 is not valid");
_Static_assert(!OAMR_BYTE_RING_SIZE_VALID(1u), "1 is not valid");
_Static_assert(!OAMR_BYTE_RING_SIZE_VALID(3u), "3 is not valid");
_Static_assert(!OAMR_BYTE_RING_SIZE_VALID(1000u), "1000 is not valid");

static void test_init_requires_a_power_of_two(void)
{
    oamr_byte_ring_t r;
    uint8_t mem[16];
    static const uint32_t bad[] = {0u, 1u, 3u, 5u, 6u, 7u, 12u, 1000u, 0x80000001u, 0xFFFFFFFFu};
    unsigned int i;

    CHECK(!oamr_byte_ring_init(NULL, mem, 8u));
    CHECK(!oamr_byte_ring_init(&r, NULL, 8u));
    for (i = 0u; i < sizeof(bad) / sizeof(bad[0]); i++) {
        CHECK(!oamr_byte_ring_init(&r, mem, bad[i]));
        /* a ring that failed to init holds and gives nothing */
        CHECK(!oamr_byte_ring_put(&r, 1u));
        CHECK(oamr_byte_ring_capacity(&r) == 0u);
    }
    CHECK(oamr_byte_ring_init(&r, mem, 2u));
    CHECK(oamr_byte_ring_capacity(&r) == 2u);
    CHECK(oamr_byte_ring_init(&r, mem, 16u));
    CHECK(oamr_byte_ring_capacity(&r) == 16u);
    /* The largest size is accepted without touching the storage (no byte is stored here). */
    CHECK(oamr_byte_ring_init(&r, mem, 0x80000000u));
    CHECK(oamr_byte_ring_capacity(&r) == 0x80000000u);
}

static void test_empty_ring(void)
{
    oamr_byte_ring_t r;
    uint8_t mem[8];
    uint8_t b = 0xEEu;
    uint8_t buf[4];

    CHECK(oamr_byte_ring_init(&r, mem, sizeof(mem)));
    CHECK(oamr_byte_ring_count(&r) == 0u);
    CHECK(oamr_byte_ring_free(&r) == 8u);
    CHECK(!oamr_byte_ring_get(&r, &b));
    CHECK(b == 0xEEu);
    CHECK(oamr_byte_ring_read(&r, buf, sizeof(buf)) == 0u);
    CHECK(oamr_byte_ring_overflow(&r) == 0u);
}

static void test_full_ring_never_overwrites_unread_data(void)
{
    oamr_byte_ring_t r;
    uint8_t mem[8];
    uint8_t i;
    uint8_t b;

    CHECK(oamr_byte_ring_init(&r, mem, sizeof(mem)));
    for (i = 0u; i < 8u; i++) {
        CHECK(oamr_byte_ring_put(&r, (uint8_t)(0x10u + i)));
    }
    CHECK(oamr_byte_ring_count(&r) == 8u);
    CHECK(oamr_byte_ring_free(&r) == 0u);
    CHECK(oamr_byte_ring_overflow(&r) == 0u);
    /* the ninth and tenth byte are dropped and counted */
    CHECK(!oamr_byte_ring_put(&r, 0x99u));
    CHECK(!oamr_byte_ring_put(&r, 0x98u));
    CHECK(oamr_byte_ring_overflow(&r) == 2u);
    CHECK(oamr_byte_ring_count(&r) == 8u);
    for (i = 0u; i < 8u; i++) {
        CHECK(oamr_byte_ring_get(&r, &b));
        CHECK(b == (uint8_t)(0x10u + i));
    }
    CHECK(!oamr_byte_ring_get(&r, &b));
    /* reading one byte makes room for exactly one */
    CHECK(oamr_byte_ring_put(&r, 1u));
    CHECK(oamr_byte_ring_overflow(&r) == 2u);
}

static void test_wrap_of_the_storage(void)
{
    oamr_byte_ring_t r;
    uint8_t mem[8];
    uint32_t n;
    uint8_t b;
    uint8_t want = 0u;

    CHECK(oamr_byte_ring_init(&r, mem, sizeof(mem)));
    /* 5 in, 3 out, repeatedly: the slots wrap many times */
    for (n = 0u; n < 200u; n++) {
        uint8_t v = (uint8_t)n;
        uint32_t k;

        if (oamr_byte_ring_free(&r) > 0u) {
            CHECK(oamr_byte_ring_put(&r, v));
        } else {
            v = 0u;
        }
        if ((n % 5u) < 3u) {
            for (k = 0u; k < 2u && oamr_byte_ring_get(&r, &b); k++) {
                CHECK(b == want);
                want++;
            }
        }
    }
    while (oamr_byte_ring_get(&r, &b)) {
        CHECK(b == want);
        want++;
    }
    CHECK(oamr_byte_ring_overflow(&r) == 0u);
}

static void test_32_bit_index_wrap(void)
{
    oamr_byte_ring_t r;
    uint8_t mem[8];
    uint32_t i;
    uint8_t b;
    uint8_t want = 0u;

    CHECK(oamr_byte_ring_init(&r, mem, sizeof(mem)));
    /* start 5 counts before the 2^32 wrap, empty */
    atomic_store(&r.head, 0xFFFFFFFBu);
    atomic_store(&r.tail, 0xFFFFFFFBu);
    CHECK(oamr_byte_ring_count(&r) == 0u);
    for (i = 0u; i < 8u; i++) {
        CHECK(oamr_byte_ring_put(&r, (uint8_t)i));
    }
    /* head is now 3 (wrapped), tail is 0xFFFFFFFB: full, and the count is still right */
    CHECK(atomic_load(&r.head) == 3u);
    CHECK(oamr_byte_ring_count(&r) == 8u);
    CHECK(oamr_byte_ring_free(&r) == 0u);
    CHECK(!oamr_byte_ring_put(&r, 0xAAu));
    CHECK(oamr_byte_ring_overflow(&r) == 1u);
    for (i = 0u; i < 4u; i++) {
        CHECK(oamr_byte_ring_get(&r, &b));
        CHECK(b == want);
        want++;
    }
    CHECK(oamr_byte_ring_count(&r) == 4u);
    for (i = 0u; i < 4u; i++) {
        CHECK(oamr_byte_ring_put(&r, (uint8_t)(8u + i)));
    }
    CHECK(oamr_byte_ring_count(&r) == 8u);
    while (oamr_byte_ring_get(&r, &b)) {
        CHECK(b == want);
        want++;
    }
    CHECK(want == 12u);
    CHECK(atomic_load(&r.tail) == atomic_load(&r.head));
}

static void test_bulk_write_and_read(void)
{
    oamr_byte_ring_t r;
    uint8_t mem[8];
    uint8_t in[20];
    uint8_t out[20];
    uint32_t i;

    for (i = 0u; i < sizeof(in); i++) {
        in[i] = (uint8_t)(0x40u + i);
    }
    CHECK(oamr_byte_ring_init(&r, mem, sizeof(mem)));
    /* 20 bytes into 8: 8 are stored, the other 12 are counted */
    CHECK(oamr_byte_ring_write(&r, in, sizeof(in)) == 8u);
    CHECK(oamr_byte_ring_overflow(&r) == 12u);
    CHECK(oamr_byte_ring_read(&r, out, 3u) == 3u);
    CHECK(memcmp(out, in, 3u) == 0);
    CHECK(oamr_byte_ring_count(&r) == 5u);
    CHECK(oamr_byte_ring_read(&r, out, sizeof(out)) == 5u);
    CHECK(memcmp(out, in + 3, 5u) == 0);
    CHECK(oamr_byte_ring_write(&r, NULL, 4u) == 0u);
    CHECK(oamr_byte_ring_read(&r, NULL, 4u) == 0u);
}

#define STRESS_ATTEMPTS 2000000u

static oamr_byte_ring_t stress_ring;
static uint8_t stress_mem[64];
static volatile uint32_t stress_done;
static uint32_t stress_stored;

static void *stress_producer(void *arg)
{
    uint32_t attempts;
    uint8_t next = 0u;

    (void)arg;
    for (attempts = 0u; attempts < STRESS_ATTEMPTS; attempts++) {
        if (oamr_byte_ring_put(&stress_ring, next)) {
            next++;
            stress_stored++;
        }
    }
    atomic_thread_fence(memory_order_seq_cst);
    stress_done = 1u;
    return NULL;
}

/* One producer thread and this thread as the consumer: every stored byte comes out once, in order, none invented. */
static void test_one_producer_one_consumer_threads(void)
{
    pthread_t thread;
    uint32_t got = 0u;
    uint8_t want = 0u;
    uint8_t b;
    int ordered = 1;

    CHECK(oamr_byte_ring_init(&stress_ring, stress_mem, sizeof(stress_mem)));
    stress_done = 0u;
    stress_stored = 0u;
    CHECK(pthread_create(&thread, NULL, stress_producer, NULL) == 0);
    for (;;) {
        if (oamr_byte_ring_get(&stress_ring, &b)) {
            if (b != want) {
                ordered = 0;
            }
            want++;
            got++;
        } else if (stress_done != 0u && oamr_byte_ring_count(&stress_ring) == 0u) {
            break;
        }
    }
    CHECK(pthread_join(thread, NULL) == 0);
    CHECK(ordered);
    CHECK(got == stress_stored);
    CHECK(got + oamr_byte_ring_overflow(&stress_ring) == STRESS_ATTEMPTS);
}

int main(void)
{
    RUN(test_init_requires_a_power_of_two);
    RUN(test_empty_ring);
    RUN(test_full_ring_never_overwrites_unread_data);
    RUN(test_wrap_of_the_storage);
    RUN(test_32_bit_index_wrap);
    RUN(test_bulk_write_and_read);
    RUN(test_one_producer_one_consumer_threads);
    return TEST_END();
}
