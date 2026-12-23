/* SPDX-License-Identifier: MIT */
#ifndef OAMR_STAGE_SEQ_H
#define OAMR_STAGE_SEQ_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * A creation in stages that is undone in the reverse order, and only for the stages that exist (independent firmware audit, 18 Dec, additional item to finding H5).
 *
 * The micro-ROS client creates its session, node, publishers, subscriptions and executor one after the other; any call can fail (an agent that stops answering, a slot that is
 * not there). The teardown must release what was created and nothing else: calling the finaliser of an entity that was never initialised is an error at best. The sequence is
 * the record of which stages exist: a stage is marked when its creation succeeded (stages are created in order, the next one only), and the teardown releases the existing
 * stages from the highest to the lowest, each exactly once, a failing release counted and the teardown going on with the rest.
 * Pure C, no HAL, no allocation.
 */
#define OAMR_STAGE_SEQ_MAX 32u

typedef struct {
    uint32_t created; /* bit i: stage i exists */
    uint32_t count;   /* the number of stages of the creation */
} oamr_stage_seq_t;

/* The release of one stage; false = the release reported a failure. */
typedef bool (*oamr_stage_release_fn)(void *ctx, uint32_t stage);

/* An empty sequence of count stages (1 to OAMR_STAGE_SEQ_MAX; any other count makes a sequence in which no stage can be created). */
void oamr_stage_seq_init(oamr_stage_seq_t *s, uint32_t count);

/* The stage was created: only the next stage in order is accepted (false for a stage out of range, one that exists already or one that skips a stage). */
bool oamr_stage_seq_created(oamr_stage_seq_t *s, uint32_t stage);

bool oamr_stage_seq_any(const oamr_stage_seq_t *s);
uint32_t oamr_stage_seq_mask(const oamr_stage_seq_t *s);

/* Releases every existing stage, highest first, once each, and leaves the sequence empty. Returns the number of releases that reported a failure. */
uint32_t oamr_stage_seq_teardown(oamr_stage_seq_t *s, oamr_stage_release_fn release, void *ctx);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_STAGE_SEQ_H */
