/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "oamr/battery_fw6.h"

#include <stddef.h>

static oamr_fw6_config_t config(void)
{
    oamr_fw6_config_t c = {22400u, 500u, 1000u, 200u};

    return c;
}

static oamr_fw6_t make(void)
{
    oamr_fw6_t f;
    oamr_fw6_config_t c = config();

    CHECK(oamr_fw6_init(&f, &c) == OAMR_STATUS_OK);
    return f;
}

static oamr_fw6_input_t in_bms(uint32_t bms_mv)
{
    oamr_fw6_input_t i = {true, bms_mv, false, false, 0u};

    return i;
}

static oamr_fw6_input_t in_both(uint32_t bms_mv, uint32_t a_mv)
{
    oamr_fw6_input_t i = {true, bms_mv, false, true, a_mv};

    return i;
}

static oamr_fw6_input_t in_a_only(uint32_t a_mv, bool bms_stale)
{
    oamr_fw6_input_t i = {false, 0u, bms_stale, true, a_mv};

    return i;
}

static oamr_fw6_input_t in_none(bool bms_stale)
{
    oamr_fw6_input_t i = {false, 0u, bms_stale, false, 0u};

    return i;
}

static void test_init_refuses_a_threshold_below_22_4_v(void)
{
    oamr_fw6_t f;
    oamr_fw6_config_t c = config();

    CHECK(OAMR_FW6_THRESHOLD_FLOOR_MV == 22400u);
    CHECK(oamr_fw6_init(NULL, &c) == OAMR_STATUS_INVALID);
    CHECK(oamr_fw6_init(&f, NULL) == OAMR_STATUS_INVALID);
    c.low_battery_mv = 22399u;
    CHECK(oamr_fw6_init(&f, &c) == OAMR_STATUS_INVALID);
    c.low_battery_mv = 20000u;
    CHECK(oamr_fw6_init(&f, &c) == OAMR_STATUS_INVALID);
    c.low_battery_mv = 22400u;
    CHECK(oamr_fw6_init(&f, &c) == OAMR_STATUS_OK);
    c.low_battery_mv = 25000u; /* higher is allowed */
    CHECK(oamr_fw6_init(&f, &c) == OAMR_STATUS_OK);
    c = config();
    c.disagree_mv = 0u;
    CHECK(oamr_fw6_init(&f, &c) == OAMR_STATUS_INVALID);
    c = config();
    c.disagree_hysteresis_mv = c.disagree_mv;
    CHECK(oamr_fw6_init(&f, &c) == OAMR_STATUS_INVALID);
    c = config();
    c.hysteresis_mv = 200000u;
    CHECK(oamr_fw6_init(&f, &c) == OAMR_STATUS_INVALID);
    c = config();
    c.hysteresis_mv = 0u; /* no band is allowed */
    CHECK(oamr_fw6_init(&f, &c) == OAMR_STATUS_OK);
    CHECK(oamr_fw6_update(NULL, NULL) == NULL);
}

static void test_the_battery_is_unknown_until_a_voltage_arrives(void)
{
    oamr_fw6_t f = make();
    oamr_fw6_input_t i;
    const oamr_fw6_state_t *s;

    CHECK(f.state.motion_inhibit);
    CHECK(f.state.faults == OAMR_FW6_FAULT_NO_VOLTAGE);
    CHECK(f.state.source == OAMR_FW6_SOURCE_NONE);
    i = in_none(false);
    s = oamr_fw6_update(&f, &i);
    CHECK(s != NULL && s->motion_inhibit && s->faults == OAMR_FW6_FAULT_NO_VOLTAGE);
    i = in_bms(25600u);
    s = oamr_fw6_update(&f, &i);
    CHECK(!s->motion_inhibit && s->faults == 0u);
    CHECK(s->source == OAMR_FW6_SOURCE_BMS && s->voltage_mv == 25600u);
    CHECK(f.no_voltage_events == 0u);
}

static void test_low_battery_at_or_below_22_4_v_and_inhibit(void)
{
    oamr_fw6_t f = make();
    oamr_fw6_input_t i = in_bms(22401u);

    CHECK(!oamr_fw6_update(&f, &i)->motion_inhibit);
    i = in_bms(22400u); /* at the threshold: the fault */
    CHECK(oamr_fw6_update(&f, &i)->faults == OAMR_FW6_FAULT_LOW_BATTERY);
    CHECK(f.state.motion_inhibit);
    CHECK(f.low_battery_events == 1u);
    i = in_bms(21000u);
    CHECK(oamr_fw6_update(&f, &i)->faults == OAMR_FW6_FAULT_LOW_BATTERY);
    CHECK(f.low_battery_events == 1u); /* one event, not one per update */
    i = in_bms(20000u);
    CHECK(oamr_fw6_update(&f, &i)->motion_inhibit);
    /* the last voltage of the use range, 27.6 V, never trips it */
    f = make();
    i = in_bms(27600u);
    CHECK(!oamr_fw6_update(&f, &i)->motion_inhibit);
}

static void test_recovery_needs_the_hysteresis(void)
{
    oamr_fw6_t f = make();
    oamr_fw6_input_t i = in_bms(22400u);

    CHECK(oamr_fw6_update(&f, &i)->faults == OAMR_FW6_FAULT_LOW_BATTERY);
    i = in_bms(22899u); /* 22.4 V + 0.5 V is the recovery point */
    CHECK(oamr_fw6_update(&f, &i)->faults == OAMR_FW6_FAULT_LOW_BATTERY);
    i = in_bms(22400u + 400u);
    CHECK(oamr_fw6_update(&f, &i)->motion_inhibit);
    i = in_bms(22900u);
    CHECK(oamr_fw6_update(&f, &i)->faults == 0u);
    CHECK(!f.state.motion_inhibit);
    /* and trips again at the threshold, not at the recovery point */
    i = in_bms(22500u);
    CHECK(!oamr_fw6_update(&f, &i)->motion_inhibit);
    i = in_bms(22400u);
    CHECK(oamr_fw6_update(&f, &i)->motion_inhibit);
    CHECK(f.low_battery_events == 2u);
}

static void test_a_stale_bms_is_a_fault_and_a_takes_over(void)
{
    oamr_fw6_t f = make();
    oamr_fw6_input_t i = in_both(25600u, 25550u);

    CHECK(!oamr_fw6_update(&f, &i)->motion_inhibit);
    CHECK(f.state.source == OAMR_FW6_SOURCE_BMS);
    i = in_a_only(25550u, true);
    CHECK(oamr_fw6_update(&f, &i)->faults == OAMR_FW6_FAULT_BMS_STALE);
    CHECK(f.state.motion_inhibit);
    CHECK(f.state.source == OAMR_FW6_SOURCE_A && f.state.voltage_mv == 25550u);
    CHECK(f.bms_stale_events == 1u && f.source_changes >= 1u);
    /* the backup works: A at or below the threshold is the low-battery fault too */
    i = in_a_only(22400u, true);
    CHECK(oamr_fw6_update(&f, &i)->faults == (OAMR_FW6_FAULT_BMS_STALE | OAMR_FW6_FAULT_LOW_BATTERY));
    i = in_a_only(24000u, true);
    CHECK(oamr_fw6_update(&f, &i)->faults == OAMR_FW6_FAULT_BMS_STALE);
    /* the BMS answers again: the stale fault goes at once */
    i = in_both(24000u, 24020u);
    CHECK(oamr_fw6_update(&f, &i)->faults == 0u);
    CHECK(f.state.source == OAMR_FW6_SOURCE_BMS);
    CHECK(f.bms_stale_events == 1u);
}

static void test_a_bms_that_is_only_not_heard_yet_is_not_stale(void)
{
    oamr_fw6_t f = make();
    oamr_fw6_input_t i = in_a_only(25000u, false); /* the first periods after the boot */

    CHECK(oamr_fw6_update(&f, &i)->faults == 0u);
    CHECK(f.state.source == OAMR_FW6_SOURCE_A);
    CHECK(f.bms_stale_events == 0u);
}

static void test_no_source_at_all_inhibits_and_keeps_the_low_battery_state(void)
{
    oamr_fw6_t f = make();
    oamr_fw6_input_t i = in_bms(22000u);

    CHECK(oamr_fw6_update(&f, &i)->faults == OAMR_FW6_FAULT_LOW_BATTERY);
    i = in_none(true);
    CHECK(oamr_fw6_update(&f, &i)->faults ==
          (OAMR_FW6_FAULT_LOW_BATTERY | OAMR_FW6_FAULT_BMS_STALE | OAMR_FW6_FAULT_NO_VOLTAGE));
    CHECK(f.state.source == OAMR_FW6_SOURCE_NONE && f.state.voltage_mv == 0u && f.state.motion_inhibit);
    /* a source returns with a good voltage: the low-battery fault is cleared by the voltage, not by the outage */
    i = in_a_only(25000u, true);
    CHECK(oamr_fw6_update(&f, &i)->faults == OAMR_FW6_FAULT_BMS_STALE);
    CHECK(f.no_voltage_events == 1u);
}

static void test_disagreement_between_bms_and_a(void)
{
    oamr_fw6_t f = make();
    oamr_fw6_input_t i = in_both(25000u, 26000u); /* exactly the limit: no fault */

    CHECK(oamr_fw6_update(&f, &i)->faults == 0u);
    CHECK(f.last_difference_mv == 1000u);
    i = in_both(25000u, 26001u);
    CHECK(oamr_fw6_update(&f, &i)->faults == OAMR_FW6_FAULT_DISAGREE);
    CHECK(f.state.motion_inhibit && f.state.source == OAMR_FW6_SOURCE_BMS);
    i = in_both(25000u, 24000u); /* the other direction */
    CHECK(oamr_fw6_update(&f, &i)->faults == OAMR_FW6_FAULT_DISAGREE);
    /* it clears at limit - hysteresis (800 mV) or less */
    i = in_both(25000u, 25801u);
    CHECK(oamr_fw6_update(&f, &i)->faults == OAMR_FW6_FAULT_DISAGREE);
    i = in_both(25000u, 25800u);
    CHECK(oamr_fw6_update(&f, &i)->faults == 0u);
    CHECK(f.disagree_events == 1u);
    /* it holds while the two cannot be compared */
    i = in_both(25000u, 27000u);
    CHECK(oamr_fw6_update(&f, &i)->faults == OAMR_FW6_FAULT_DISAGREE);
    i = in_bms(25000u);
    CHECK(oamr_fw6_update(&f, &i)->faults == OAMR_FW6_FAULT_DISAGREE);
    i = in_a_only(25000u, true);
    CHECK(oamr_fw6_update(&f, &i)->faults == (OAMR_FW6_FAULT_DISAGREE | OAMR_FW6_FAULT_BMS_STALE));
    i = in_both(25000u, 25100u);
    CHECK(oamr_fw6_update(&f, &i)->faults == 0u);
    CHECK(f.disagree_events == 2u);
}

static void test_a_without_a_bms_fault_does_not_disagree(void)
{
    oamr_fw6_t f = make();
    oamr_fw6_input_t i = in_bms(25000u); /* A is not available: no comparison, no fault, no complaint */

    CHECK(oamr_fw6_update(&f, &i)->faults == 0u);
    CHECK(f.last_difference_mv == 0u);
}

static void test_the_use_range_20_to_27_6_v(void)
{
    uint32_t mv;

    for (mv = 20000u; mv <= 27600u; mv += 100u) {
        oamr_fw6_t f = make();
        oamr_fw6_input_t i = in_bms(mv);
        const oamr_fw6_state_t *s = oamr_fw6_update(&f, &i);

        CHECK(s->motion_inhibit == (mv <= 22400u));
    }
}

int main(void)
{
    RUN(test_init_refuses_a_threshold_below_22_4_v);
    RUN(test_the_battery_is_unknown_until_a_voltage_arrives);
    RUN(test_low_battery_at_or_below_22_4_v_and_inhibit);
    RUN(test_recovery_needs_the_hysteresis);
    RUN(test_a_stale_bms_is_a_fault_and_a_takes_over);
    RUN(test_a_bms_that_is_only_not_heard_yet_is_not_stale);
    RUN(test_no_source_at_all_inhibits_and_keeps_the_low_battery_state);
    RUN(test_disagreement_between_bms_and_a);
    RUN(test_a_without_a_bms_fault_does_not_disagree);
    RUN(test_the_use_range_20_to_27_6_v);
    return TEST_END();
}
