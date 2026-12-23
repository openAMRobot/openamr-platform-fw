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
    {"TRIG_A", 'E', 2u, 0u, 0u},
    {"TRIG_B", 'E', 3u, 0u, 0u},
    {"CS_N", 'E', 11u, 1u, 0u},
    {"TRIG_C", 'G', 2u, 0u, 0u},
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
    oamr_output_port_t port = {fake_write, fake_enable, &g, NULL};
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
    oamr_output_port_t port = {fake_write, fake_enable, &g, NULL};
    oamr_output_desc_t t[3];
    oamr_output_port_t no_write = {NULL, fake_enable, &g, NULL};
    oamr_output_port_t no_enable = {fake_write, NULL, &g, NULL};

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

/* A second fake that also models the pull-down state and the input state. */
typedef struct {
    event_t events[MAX_EVENTS];
    size_t count;
    uint8_t is_input[11][16];
    uint8_t pulled_down[11][16];
    uint8_t latch[11][16];
    uint8_t driven[11][16];
    unsigned int floating_reads; /* a pin that was neither driven nor pulled when the check ran */
} pull_gpio_t;

#define EV_PREPARE ((event_kind_t)2)

static void pull_prepare(void *ctx, const oamr_output_desc_t *out)
{
    pull_gpio_t *g = ctx;

    if (g->count < MAX_EVENTS) {
        g->events[g->count].kind = EV_PREPARE;
        g->events[g->count].port = out->port;
        g->events[g->count].pin = out->pin;
        g->events[g->count].level = 0u;
        g->count++;
    }
    g->is_input[out->port - 'A'][out->pin] = 1u;
    g->pulled_down[out->port - 'A'][out->pin] = 1u;
}

static void pull_write(void *ctx, const oamr_output_desc_t *out, uint8_t level)
{
    pull_gpio_t *g = ctx;

    if (g->count < MAX_EVENTS) {
        g->events[g->count].kind = EV_WRITE;
        g->events[g->count].port = out->port;
        g->events[g->count].pin = out->pin;
        g->events[g->count].level = level;
        g->count++;
    }
    g->latch[out->port - 'A'][out->pin] = level;
}

static void pull_enable(void *ctx, const oamr_output_desc_t *out)
{
    pull_gpio_t *g = ctx;

    if (g->count < MAX_EVENTS) {
        g->events[g->count].kind = EV_ENABLE;
        g->events[g->count].port = out->port;
        g->events[g->count].pin = out->pin;
        g->events[g->count].level = g->latch[out->port - 'A'][out->pin];
        g->count++;
    }
    g->is_input[out->port - 'A'][out->pin] = 0u;
    g->driven[out->port - 'A'][out->pin] = 1u;
}

static const oamr_output_desc_t pull_table[] = {
    {"TRIG_A", 'E', 2u, 0u, 0u},
    {"CYCLE", 'G', 0u, 0u, 1u},
    {"CS_N", 'E', 11u, 1u, 0u},
    {"MAKE", 'G', 1u, 0u, 1u},
};

static void test_pull_down_comes_first_then_level_then_driver(void)
{
    pull_gpio_t g;
    oamr_output_port_t port = {pull_write, pull_enable, &g, pull_prepare};
    size_t n = sizeof(pull_table) / sizeof(pull_table[0]);
    size_t i;
    size_t first_write = n;
    size_t first_enable = n;

    memset(&g, 0, sizeof(g));
    CHECK(oamr_outputs_validate(pull_table, n) == OAMR_STATUS_OK);
    CHECK(oamr_outputs_apply_inactive(pull_table, n, &port) == OAMR_STATUS_OK);
    /* 2 prepares, 4 writes, 4 enables. */
    CHECK(g.count == 10u);
    for (i = 0u; i < g.count; i++) {
        if (g.events[i].kind == EV_WRITE && first_write == n) {
            first_write = i;
        }
        if (g.events[i].kind == EV_ENABLE && first_enable == n) {
            first_enable = i;
        }
    }
    /* Both pull-downs are on before the first level is written, which is before the first driver. */
    CHECK(g.events[0].kind == EV_PREPARE && g.events[1].kind == EV_PREPARE);
    CHECK(g.events[0].port == 'G' && g.events[0].pin == 0u);
    CHECK(g.events[1].port == 'G' && g.events[1].pin == 1u);
    CHECK(first_write == 2u);
    CHECK(first_enable == 6u);
    /* Only the pull_down entries were prepared, and they end up driven low with the pull-down still on. */
    CHECK(g.pulled_down['G' - 'A'][0] == 1u && g.pulled_down['G' - 'A'][1] == 1u);
    CHECK(g.pulled_down['E' - 'A'][2] == 0u && g.pulled_down['E' - 'A'][11] == 0u);
    CHECK(g.driven['G' - 'A'][0] == 1u && g.latch['G' - 'A'][0] == 0u);
    CHECK(g.driven['G' - 'A'][1] == 1u && g.latch['G' - 'A'][1] == 0u);
    CHECK(g.is_input['G' - 'A'][0] == 0u);
    /* The level latched when each driver comes on is the inactive one. */
    for (i = first_enable; i < g.count; i++) {
        size_t k;

        for (k = 0u; k < n; k++) {
            if (pull_table[k].port == g.events[i].port && pull_table[k].pin == g.events[i].pin) {
                CHECK(g.events[i].level == pull_table[k].inactive_level);
            }
        }
    }
}

static void test_pull_down_rules(void)
{
    pull_gpio_t g;
    oamr_output_port_t with_hook = {pull_write, pull_enable, &g, pull_prepare};
    oamr_output_port_t no_hook = {pull_write, pull_enable, &g, NULL};
    oamr_output_desc_t t[2];

    memset(&g, 0, sizeof(g));
    memcpy(t, pull_table, sizeof(t));
    /* A pull-down on an output that rests high would fight its own driver. */
    t[1].pull_down = 1u;
    t[1].inactive_level = 1u;
    CHECK(oamr_outputs_validate(t, 2u) == OAMR_STATUS_INVALID);
    t[1].inactive_level = 0u;
    t[1].pull_down = 2u;
    CHECK(oamr_outputs_validate(t, 2u) == OAMR_STATUS_INVALID);
    t[1].pull_down = 1u;
    CHECK(oamr_outputs_validate(t, 2u) == OAMR_STATUS_OK);
    /* A port without the hook cannot honour a pull-down: nothing is touched. */
    CHECK(oamr_outputs_apply_inactive(t, 2u, &no_hook) == OAMR_STATUS_INVALID);
    CHECK(g.count == 0u);
    /* The hook is not needed (and not called) when no entry asks for a pull-down. */
    t[1].pull_down = 0u;
    CHECK(oamr_outputs_apply_inactive(t, 2u, &no_hook) == OAMR_STATUS_OK);
    CHECK(g.count == 4u);
    memset(&g, 0, sizeof(g));
    CHECK(oamr_outputs_apply_inactive(t, 2u, &with_hook) == OAMR_STATUS_OK);
    CHECK(g.count == 4u);
}

int main(void)
{
    RUN(test_apply_order_and_levels);
    RUN(test_invalid_tables_do_nothing);
    RUN(test_pull_down_comes_first_then_level_then_driver);
    RUN(test_pull_down_rules);
    return TEST_END();
}
