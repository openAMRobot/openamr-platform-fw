/* SPDX-License-Identifier: MIT */
#include "oamr/stage_seq.h"

#include <stddef.h>

void oamr_stage_seq_init(oamr_stage_seq_t *s, uint32_t count)
{
    if (s == NULL) {
        return;
    }
    s->created = 0u;
    s->count = (count >= 1u && count <= OAMR_STAGE_SEQ_MAX) ? count : 0u;
}

bool oamr_stage_seq_created(oamr_stage_seq_t *s, uint32_t stage)
{
    uint32_t below;

    if (s == NULL || stage >= s->count) {
        return false;
    }
    below = (stage == 0u) ? 0u : (UINT32_MAX >> (32u - stage)); /* the bits of the stages before this one */
    if (s->created != below) {
        return false; /* a stage that exists already, or one that would skip a stage */
    }
    s->created |= (UINT32_C(1) << stage);
    return true;
}

bool oamr_stage_seq_any(const oamr_stage_seq_t *s)
{
    return s != NULL && s->created != 0u;
}

uint32_t oamr_stage_seq_mask(const oamr_stage_seq_t *s)
{
    return (s != NULL) ? s->created : 0u;
}

uint32_t oamr_stage_seq_teardown(oamr_stage_seq_t *s, oamr_stage_release_fn release, void *ctx)
{
    uint32_t failed = 0u;
    uint32_t stage;

    if (s == NULL) {
        return 0u;
    }
    for (stage = s->count; stage > 0u; stage--) {
        const uint32_t bit = UINT32_C(1) << (stage - 1u);

        if ((s->created & bit) != 0u) {
            s->created &= ~bit; /* the stage is gone from the record before its release: a release is never repeated */
            if (release != NULL && !release(ctx, stage - 1u)) {
                failed++;
            }
        }
    }
    return failed;
}
