/* SPDX-License-Identifier: MIT */
#include "oamr/uros_sm.h"

static void enter(oamr_uros_sm_t *m, oamr_uros_state_t s)
{
    m->state = s;
    m->period = 0u;
    m->ping_fail_row = 0u;
}

void oamr_uros_sm_init(oamr_uros_sm_t *m)
{
    *m = (oamr_uros_sm_t){0};
    enter(m, OAMR_UROS_WAIT_AGENT);
}

oamr_uros_action_t oamr_uros_sm_step(oamr_uros_sm_t *m)
{
    const uint32_t p = m->period++;
    switch (m->state)
    {
    case OAMR_UROS_WAIT_AGENT:
        return (p % OAMR_UROS_RETRY_PERIODS == 0u) ? OAMR_UROS_DO_PING : OAMR_UROS_DO_NOTHING;
    case OAMR_UROS_CREATE:
        return OAMR_UROS_DO_CREATE;
    case OAMR_UROS_RUN:
        return (p % OAMR_UROS_PING_PERIODS == OAMR_UROS_PING_PERIODS - 1u) ? OAMR_UROS_DO_PUBLISH_PING
                                                                         : OAMR_UROS_DO_PUBLISH;
    case OAMR_UROS_DESTROY:
    default:
        return OAMR_UROS_DO_DESTROY;
    }
}

void oamr_uros_sm_ping(oamr_uros_sm_t *m, bool answered)
{
    if (m->state == OAMR_UROS_WAIT_AGENT)
    {
        if (answered)
        {
            enter(m, OAMR_UROS_CREATE);
        }
        return;
    }
    if (m->state != OAMR_UROS_RUN)
    {
        return;
    }
    if (answered)
    {
        m->ping_fail_row = 0u;
        return;
    }
    if (++m->ping_fail_row >= OAMR_UROS_PING_LOSS)
    {
        m->losses++;
        enter(m, OAMR_UROS_DESTROY);
    }
}

void oamr_uros_sm_created(oamr_uros_sm_t *m, bool ok)
{
    if (m->state != OAMR_UROS_CREATE)
    {
        return;
    }
    if (ok)
    {
        m->sessions++;
        enter(m, OAMR_UROS_RUN);
    }
    else
    {
        m->create_failures++;
        enter(m, OAMR_UROS_DESTROY);
    }
}

void oamr_uros_sm_published(oamr_uros_sm_t *m, uint32_t ok, uint32_t failed)
{
    m->published += ok;
    m->publish_failures += failed;
}

void oamr_uros_sm_destroyed(oamr_uros_sm_t *m)
{
    if (m->state == OAMR_UROS_DESTROY)
    {
        enter(m, OAMR_UROS_WAIT_AGENT);
    }
}

const char *oamr_uros_state_name(oamr_uros_state_t s)
{
    switch (s)
    {
    case OAMR_UROS_WAIT_AGENT:
        return "wait_agent";
    case OAMR_UROS_CREATE:
        return "create";
    case OAMR_UROS_RUN:
        return "run";
    case OAMR_UROS_DESTROY:
    default:
        return "destroy";
    }
}
