/* SPDX-License-Identifier: MIT */
/* The ArmStatus snapshot protocol (firmware/lift_link/src/lift_permit.c, finding H8 of the independent firmware audit, 18 Dec): an odd / even generation.
 * A writer is paused at every word boundary, and a writer runs while the reader copies; every snapshot that is accepted must be one complete message. */
#include "test_harness.h"

#include "oamr/lift_permit.h"

#include <string.h>

#define WORDS OAMR_ARM_STATUS_WORDS

/* The shared memory: 17 words, and a log of the stores that publish() would make, replayed one at a time to pause the writer anywhere. */
typedef struct {
    uint32_t mem[WORDS];
    unsigned planned_n;
    unsigned planned_index[WORDS + 1u];
    uint32_t planned_value[WORDS + 1u];
    unsigned applied;         /* stores of the plan that have reached the memory */
    unsigned loads;           /* loads done by the reader */
    unsigned loads_per_store; /* the writer runs one store every this many loads (0: never during a read) */
} shared_t;

static void record_store(void *ctx, unsigned index, uint32_t value)
{
    shared_t *s = (shared_t *)ctx;

    s->planned_index[s->planned_n] = index;
    s->planned_value[s->planned_n] = value;
    s->planned_n++;
}

static void apply_next(shared_t *s)
{
    if (s->applied < s->planned_n) {
        s->mem[s->planned_index[s->applied]] = s->planned_value[s->applied];
        s->applied++;
    }
}

static uint32_t load_word(void *ctx, unsigned index)
{
    shared_t *s = (shared_t *)ctx;
    uint32_t v = s->mem[index];

    s->loads++;
    if (s->loads_per_store != 0u && (s->loads % s->loads_per_store) == 0u) {
        apply_next(s); /* the writer makes progress while the reader copies */
    }
    return v;
}

static void message(oamr_arm_status_if_t *m, uint32_t tag)
{
    uint32_t *w = (uint32_t *)m;
    unsigned i;

    memset(m, 0, sizeof(*m));
    for (i = 0u; i < OAMR_ARM_COUNTER_INDEX; i++) {
        w[i] = tag * 1000u + i; /* every word says which message it belongs to */
    }
}

static bool same_payload(const oamr_arm_status_if_t *a, const oamr_arm_status_if_t *b)
{
    return memcmp(a, b, OAMR_ARM_COUNTER_INDEX * sizeof(uint32_t)) == 0;
}

/* Memory holds the complete message 1 (generation 2) and the writer will publish message 2 (generation 4). */
static void setup(shared_t *s, oamr_arm_status_if_t *m1, oamr_arm_status_if_t *m2)
{
    uint32_t gen = 0u;
    unsigned i;

    memset(s, 0, sizeof(*s));
    message(m1, 1u);
    message(m2, 2u);
    oamr_arm_status_publish(record_store, s, m1, &gen);
    for (i = 0u; i < s->planned_n; i++) {
        apply_next(s);
    }
    CHECK(gen == 2u && s->mem[OAMR_ARM_COUNTER_INDEX] == 2u);
    s->planned_n = 0u;
    s->applied = 0u;
    oamr_arm_status_publish(record_store, s, m2, &gen);
    CHECK(gen == 4u && s->planned_n == WORDS + 1u); /* odd generation, 16 payload words, even generation */
    CHECK(s->planned_index[0] == OAMR_ARM_COUNTER_INDEX && s->planned_value[0] == 3u);
    CHECK(s->planned_index[WORDS] == OAMR_ARM_COUNTER_INDEX && s->planned_value[WORDS] == 4u);
}

/* A writer paused at EVERY word boundary: the reader gets the old complete message before the first store, nothing while the generation is odd, and the new
 * complete message after the last. */
static void test_a_writer_paused_at_every_word_boundary_never_gives_a_mixed_snapshot(void)
{
    unsigned stop;

    for (stop = 0u; stop <= WORDS + 1u; stop++) {
        shared_t s;
        oamr_arm_status_if_t m1;
        oamr_arm_status_if_t m2;
        oamr_arm_status_if_t out;
        unsigned k;
        bool ok;

        setup(&s, &m1, &m2);
        for (k = 0u; k < stop; k++) {
            apply_next(&s);
        }
        memset(&out, 0xA5, sizeof(out));
        ok = oamr_arm_status_read(load_word, &s, &out, 4u);
        if (stop == 0u) {
            CHECK(ok && same_payload(&out, &m1) && out.update_counter == 2u); /* the old, complete message */
        } else if (stop <= WORDS) {
            CHECK(!ok); /* the generation is odd: a write in progress is not a message, whatever words have been written */
        } else {
            CHECK(ok && same_payload(&out, &m2) && out.update_counter == 4u); /* the new, complete message */
        }
    }
}

/* A writer that runs while the reader copies: one store every n loads, from every starting point. Whatever the reader returns is the old or the new message, whole. */
static void test_a_writer_running_during_the_copy_is_never_accepted_half_done(void)
{
    unsigned n;
    unsigned start;
    unsigned accepted = 0u;
    unsigned refused = 0u;

    for (n = 1u; n <= 40u; n++) {
        for (start = 0u; start <= WORDS + 1u; start++) {
            shared_t s;
            oamr_arm_status_if_t m1;
            oamr_arm_status_if_t m2;
            oamr_arm_status_if_t out;
            unsigned k;

            setup(&s, &m1, &m2);
            for (k = 0u; k < start; k++) {
                apply_next(&s);
            }
            s.loads_per_store = n;
            if (oamr_arm_status_read(load_word, &s, &out, 1u)) {
                accepted++;
                CHECK(same_payload(&out, &m1) || same_payload(&out, &m2));
                CHECK((same_payload(&out, &m1) && out.update_counter == 2u) || (same_payload(&out, &m2) && out.update_counter == 4u));
            } else {
                refused++;
            }
        }
    }
    CHECK(accepted > 0u && refused > 0u); /* the sweep covers both outcomes: it is not vacuous */
}

/* Retries: a read that meets a write in progress tries again and takes the complete message once the writer is done. */
static void test_the_reader_retries_and_gives_up(void)
{
    shared_t s;
    oamr_arm_status_if_t m1;
    oamr_arm_status_if_t m2;
    oamr_arm_status_if_t out;
    unsigned k;

    setup(&s, &m1, &m2);
    apply_next(&s); /* odd */
    CHECK(!oamr_arm_status_read(load_word, &s, &out, 4u)); /* the writer never finishes: the read gives up, it does not return the mixed memory */
    for (k = 1u; k < WORDS + 1u; k++) {
        apply_next(&s);
    }
    CHECK(oamr_arm_status_read(load_word, &s, &out, 1u) && same_payload(&out, &m2));
    CHECK(!oamr_arm_status_read(load_word, &s, &out, 0u)); /* no attempt, no snapshot */
    CHECK(!oamr_arm_status_read(NULL, &s, &out, 4u) && !oamr_arm_status_read(load_word, &s, NULL, 4u));
}

/* The producer's helper itself: the odd generation first, the payload, the even generation last; the counter inside the message is ignored. */
static void test_publish_writes_an_odd_generation_first_and_an_even_one_last(void)
{
    shared_t s;
    oamr_arm_status_if_t m;
    uint32_t gen = 10u;

    memset(&s, 0, sizeof(s));
    message(&m, 3u);
    m.update_counter = 999u; /* ignored */
    oamr_arm_status_publish(record_store, &s, &m, &gen);
    CHECK(gen == 12u && s.planned_n == WORDS + 1u);
    CHECK(s.planned_index[0] == 16u && s.planned_value[0] == 11u && s.planned_index[17] == 16u && s.planned_value[17] == 12u);
    CHECK(s.planned_index[1] == 0u && s.planned_value[1] == 3000u && s.planned_index[16] == 15u && s.planned_value[16] == 3015u);
    oamr_arm_status_publish(NULL, &s, &m, &gen);
    oamr_arm_status_publish(record_store, &s, NULL, &gen);
    oamr_arm_status_publish(record_store, &s, &m, NULL);
    CHECK(gen == 12u && s.planned_n == WORDS + 1u);
}

int main(void)
{
    RUN(test_a_writer_paused_at_every_word_boundary_never_gives_a_mixed_snapshot);
    RUN(test_a_writer_running_during_the_copy_is_never_accepted_half_done);
    RUN(test_the_reader_retries_and_gives_up);
    RUN(test_publish_writes_an_odd_generation_first_and_an_even_one_last);
    return TEST_END();
}
