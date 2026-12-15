/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "oamr/output_safe_state.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define MAX_EVENTS 64u

typedef enum { EV_WRITE, EV_ENABLE } event_kind_t;

typedef struct {
    event_kind_t kind;
    char port;
    uint8_t pin;
    uint8_t level;
} event_t;

typedef struct {
    event_t events[MAX_EVENTS];
    size_t count;
    /* 0 = high-impedance (reset state), 1 = driven. The latch is the output data register. */
    uint8_t driven[11][16];
    uint8_t latch[11][16];
    unsigned int active_while_driven;
    uint8_t active_level[11][16];
} fake_gpio_t;

static void fake_write(void *ctx, const oamr_output_desc_t *out, uint8_t level)
{
    fake_gpio_t *g = ctx;

    if (g->count < MAX_EVENTS) {
        g->events[g->count].kind = EV_WRITE;
        g->events[g->count].port = out->port;
        g->events[g->count].pin = out->pin;
        g->events[g->count].level = level;
        g->count++;
    }
    g->latch[out->port - 'A'][out->pin] = level;
    if (g->driven[out->port - 'A'][out->pin] != 0u && level == g->active_level[out->port - 'A'][out->pin]) {
        g->active_while_driven++;
    }
}

static void fake_enable(void *ctx, const oamr_output_desc_t *out)
{
    fake_gpio_t *g = ctx;

    if (g->count < MAX_EVENTS) {
        g->events[g->count].kind = EV_ENABLE;
        g->events[g->count].port = out->port;
        g->events[g->count].pin = out->pin;
        g->events[g->count].level = g->latch[out->port - 'A'][out->pin];
        g->count++;
    }
    g->driven[out->port - 'A'][out->pin] = 1u;
    if (g->latch[out->port - 'A'][out->pin] == g->active_level[out->port - 'A'][out->pin]) {
        g->active_while_driven++;
    }
}

static const oamr_output_desc_t table[] = {
    {"TRIG_A", 'E', 2u, 0u},
    {"TRIG_B", 'E', 3u, 0u},
    {"CS_N", 'E', 11u, 1u},
    {"TRIG_C", 'G', 2u, 0u},
};

static void fake_init(fake_gpio_t *g, const oamr_output_desc_t *t, size_t n)
{
    size_t i;

    memset(g, 0, sizeof(*g));
    for (i = 0u; i < n; i++) {
        g->active_level[t[i].port - 'A'][t[i].pin] = (uint8_t)(1u - t[i].inactive_level);
    }
}

static void test_apply_order_and_levels(void)
{
    fake_gpio_t g;
    oamr_output_port_t port = {fake_write, fake_enable, &g};
    size_t i;
    size_t n = sizeof(table) / sizeof(table[0]);

    fake_init(&g, table, n);
    CHECK(oamr_outputs_validate(table, n) == OAMR_STATUS_OK);
    CHECK(oamr_outputs_apply_inactive(table, n, &port) == OAMR_STATUS_OK);
    CHECK(g.count == 2u * n);
    /* Every level is written before any driver is enabled. */
    for (i = 0u; i < n; i++) {
        CHECK(g.events[i].kind == EV_WRITE);
        CHECK(g.events[i].level == table[i].inactive_level);
        CHECK(g.events[n + i].kind == EV_ENABLE);
        CHECK(g.events[n + i].pin == table[i].pin);
        /* The level latched when the driver comes on is the inactive one. */
        CHECK(g.events[n + i].level == table[i].inactive_level);
    }
    CHECK(g.active_while_driven == 0u);
    CHECK(g.latch['E' - 'A'][11] == 1u);
    CHECK(g.latch['E' - 'A'][2] == 0u);
    CHECK(g.driven['G' - 'A'][2] == 1u);
}

static void test_invalid_tables_do_nothing(void)
{
    fake_gpio_t g;
    oamr_output_port_t port = {fake_write, fake_enable, &g};
    oamr_output_desc_t t[3];
    oamr_output_port_t no_write = {NULL, fake_enable, &g};
    oamr_output_port_t no_enable = {fake_write, NULL, &g};

    memcpy(t, table, sizeof(t));
    fake_init(&g, table, 4u);
    CHECK(oamr_outputs_validate(NULL, 3u) == OAMR_STATUS_INVALID);
    CHECK(oamr_outputs_validate(t, 0u) == OAMR_STATUS_INVALID);
    t[2].pin = 16u;
    CHECK(oamr_outputs_validate(t, 3u) == OAMR_STATUS_INVALID);
    t[2].pin = 4u;
    t[2].port = 'L';
    CHECK(oamr_outputs_validate(t, 3u) == OAMR_STATUS_INVALID);
    t[2].port = '@';
    CHECK(oamr_outputs_validate(t, 3u) == OAMR_STATUS_INVALID);
    t[2].port = 'E';
    t[2].inactive_level = 2u;
    CHECK(oamr_outputs_validate(t, 3u) == OAMR_STATUS_INVALID);
    t[2].inactive_level = 0u;
    t[2].name = NULL;
    CHECK(oamr_outputs_validate(t, 3u) == OAMR_STATUS_INVALID);
    t[2].name = "";
    CHECK(oamr_outputs_validate(t, 3u) == OAMR_STATUS_INVALID);
    /* Two entries on the same pin. */
    t[2].name = "DUP";
    t[2].port = 'E';
    t[2].pin = 2u;
    CHECK(oamr_outputs_validate(t, 3u) == OAMR_STATUS_INVALID);
    CHECK(oamr_outputs_apply_inactive(t, 3u, &port) == OAMR_STATUS_INVALID);
    CHECK(oamr_outputs_apply_inactive(table, 4u, NULL) == OAMR_STATUS_INVALID);
    CHECK(oamr_outputs_apply_inactive(table, 4u, &no_write) == OAMR_STATUS_INVALID);
    CHECK(oamr_outputs_apply_inactive(table, 4u, &no_enable) == OAMR_STATUS_INVALID);
    /* Nothing was touched by any rejected call. */
    CHECK(g.count == 0u);
}

int main(void)
{
    RUN(test_apply_order_and_levels);
    RUN(test_invalid_tables_do_nothing);
    return TEST_END();
}
