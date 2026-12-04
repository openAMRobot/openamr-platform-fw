/* SPDX-License-Identifier: MIT */
/*
 * I8 mapping checks. Constant values come from openamr_base_msgs at
 * interfaces 04981e82 (interfaces #38, I8 rev 4).
 */
#include "oamr/base_status.h"
#include "oamr/drive_safety_hooks.h"
#include "oamr/reset_cause.h"
#include "test_harness.h"

#include <string.h>

static oamr_drive_status_t healthy_drive(void)
{
    oamr_drive_status_t d;
    (void)memset(&d, 0, sizeof(d));
    d.mismatch = OAMR_DRIVE_MISMATCH_NONE;
    d.state = OAMR_DRIVE_STATE_DISABLED;
    d.inhibit = OAMR_DRIVE_INHIBIT_NO_PROVIDER;
    d.backend.heartbeat_alive = true;
    d.backend.heartbeat_age_us = 50000u;
    d.backend.readback = OAMR_DRIVE_READBACK_MATCH;
    d.backend.left.valid = true;
    d.backend.left.age_us = 10000u;
    d.backend.right.valid = true;
    d.backend.right.age_us = 12000u;
    return d;
}

static oamr_bs_inputs_t inputs(const oamr_drive_status_t *d)
{
    oamr_bs_inputs_t in;
    uint8_t i;
    (void)memset(&in, 0, sizeof(in));
    in.now_us = 1000000u;
    in.drive = d;
    in.command_timeout_ms = 200u;
    in.imu.state = OAMR_BS_INPUT_FRESH;
    in.imu.age_us = 3000u;
    for (i = 0u; i < 4u; ++i) {
        in.range[i].state = OAMR_BS_INPUT_FRESH;
        in.range[i].age_us = 60000u;
    }
    for (i = 0u; i < 2u; ++i) {
        in.cliff[i].state = OAMR_BS_INPUT_FRESH;
        in.cliff[i].age_us = 10000u;
    }
    return in;
}

static const oamr_bs_subsystem_t *find_sub(const oamr_bs_status_t *s, uint8_t id)
{
    uint8_t i;
    for (i = 0u; i < s->subsystem_count; ++i) {
        if (s->subsystems[i].subsystem == id) {
            return &s->subsystems[i];
        }
    }
    return NULL;
}

static bool has_fault(const oamr_bs_status_t *s, uint16_t code)
{
    uint8_t i;
    for (i = 0u; i < s->fault_count; ++i) {
        if (s->faults[i].code == code) {
            return true;
        }
    }
    return false;
}

static void identity_and_sequence(void)
{
    oamr_bs_builder_t b;
    oamr_drive_status_t d = healthy_drive();
    oamr_bs_inputs_t in = inputs(&d);
    oamr_bs_status_t s;
    oamr_bs_builder_init(&b, 0xA5A5u);
    oamr_bs_build_status(&b, &in, &s);
    CHECK(s.contract_version == 1u);
    CHECK(s.boot_id == 0xA5A5u);
    CHECK(s.sequence == 0u);
    CHECK(s.monotonic_us == 1000000u);
    oamr_bs_build_status(&b, &in, &s);
    CHECK(s.sequence == 1u);
    b.status_sequence = UINT32_MAX;
    oamr_bs_build_status(&b, &in, &s);
    CHECK(s.sequence == UINT32_MAX);
    oamr_bs_build_status(&b, &in, &s);
    CHECK(s.sequence == 0u);
}

static void pr1_is_locked_and_unknown(void)
{
    oamr_bs_builder_t b;
    oamr_drive_status_t d = healthy_drive();
    oamr_bs_inputs_t in = inputs(&d);
    oamr_bs_status_t s;
    oamr_bs_builder_init(&b, 1u);
    oamr_bs_build_status(&b, &in, &s);
    CHECK(s.operating_state == OAMR_BS_OPERATING_LOCKED);
    CHECK(s.command_acceptance == OAMR_BS_ACCEPTANCE_REJECTING);
    CHECK(s.safety_ok == OAMR_BS_OBS_UNKNOWN);
    CHECK(s.base_estop_pressed == OAMR_BS_OBS_UNKNOWN);
    CHECK(s.reset_pressed == OAMR_BS_OBS_UNKNOWN);
    CHECK(s.host_link == OAMR_BS_HOST_LINK_UNKNOWN);
    CHECK(s.applied_command_state == OAMR_BS_APPLIED_UNKNOWN);
    CHECK(s.applied_linear_x_mps == 0.0f);
    CHECK(s.state == OAMR_BS_STATE_READY);
    CHECK(s.fault_count == 0u);
    CHECK(find_sub(&s, OAMR_BS_SUB_BMS) != NULL &&
          find_sub(&s, OAMR_BS_SUB_BMS)->state == OAMR_BS_SUBSTATE_ABSENT);
    CHECK(find_sub(&s, OAMR_BS_SUB_MOTOR_DRIVER)->state == OAMR_BS_SUBSTATE_OK);
    CHECK(find_sub(&s, OAMR_BS_SUB_MOTOR_DRIVER)->fault_code == 0u);
    CHECK(find_sub(&s, OAMR_BS_SUB_ENCODERS)->data_age_us == 12000u);
    CHECK(s.subsystem_count == 11u);
    CHECK(find_sub(&s, OAMR_BS_SUB_LIFT_NODE_LINK)->state == OAMR_BS_SUBSTATE_ABSENT);
}

static void drive_not_built_is_absent(void)
{
    oamr_bs_builder_t b;
    oamr_bs_inputs_t in = inputs(NULL);
    oamr_bs_status_t s;
    oamr_bs_builder_init(&b, 1u);
    oamr_bs_build_status(&b, &in, &s);
    CHECK(find_sub(&s, OAMR_BS_SUB_MOTOR_DRIVER)->state == OAMR_BS_SUBSTATE_ABSENT);
    CHECK(s.state == OAMR_BS_STATE_INITIALIZING);
}

static void drive_comms_and_config(void)
{
    oamr_bs_builder_t b;
    oamr_drive_status_t d = healthy_drive();
    oamr_bs_inputs_t in = inputs(&d);
    oamr_bs_status_t s;
    oamr_bs_builder_init(&b, 1u);
    d.inhibit |= OAMR_DRIVE_INHIBIT_HEARTBEAT;
    d.backend.heartbeat_alive = false;
    d.backend.heartbeat_age_us = 400000u;
    oamr_bs_build_status(&b, &in, &s);
    CHECK((s.reason_mask & OAMR_BS_REASON_DRIVE_COMMS) != 0u);
    CHECK(s.first_reason == OAMR_BS_FAULT_DRIVER_COMM_LOST);
    CHECK(s.state == OAMR_BS_STATE_FAULTED);
    CHECK(find_sub(&s, OAMR_BS_SUB_MOTOR_DRIVER)->state == OAMR_BS_SUBSTATE_STALE);
    CHECK(find_sub(&s, OAMR_BS_SUB_MOTOR_DRIVER)->data_age_us == 400000u);

    d = healthy_drive();
    d.mismatch = OAMR_DRIVE_MISMATCH_PROFILE;
    d.inhibit |= OAMR_DRIVE_INHIBIT_PROFILE;
    oamr_bs_build_status(&b, &in, &s);
    CHECK(has_fault(&s, OAMR_BS_FAULT_DRIVE_CONFIG_MISMATCH));
    CHECK((s.reason_mask & OAMR_BS_REASON_DRIVE_CONFIG) != 0u);
    CHECK(find_sub(&s, OAMR_BS_SUB_MOTOR_DRIVER)->state == OAMR_BS_SUBSTATE_DEGRADED);

    d = healthy_drive();
    d.inhibit |= OAMR_DRIVE_INHIBIT_FAULT;
    d.backend.emcy_active = true;
    oamr_bs_build_status(&b, &in, &s);
    CHECK(has_fault(&s, OAMR_BS_FAULT_DRIVER_FAULT));
    CHECK((s.reason_mask & OAMR_BS_REASON_DRIVE_FAULT) != 0u);

    /* Silent drive at boot: readback still running, statusword unknown.
     * Only COMM_LOST, no config mismatch, no driver fault. */
    d = healthy_drive();
    d.inhibit |= OAMR_DRIVE_INHIBIT_HEARTBEAT | OAMR_DRIVE_INHIBIT_READBACK |
                 OAMR_DRIVE_INHIBIT_FAULT | OAMR_DRIVE_INHIBIT_FEEDBACK;
    d.backend.heartbeat_alive = false;
    d.backend.heartbeat_age_us = UINT64_MAX;
    d.backend.readback = OAMR_DRIVE_READBACK_RUNNING;
    d.backend.statusword_valid = false;
    oamr_bs_build_status(&b, &in, &s);
    CHECK(s.fault_count == 1u);
    CHECK(s.first_reason == OAMR_BS_FAULT_DRIVER_COMM_LOST);
    CHECK(s.reason_mask == OAMR_BS_REASON_DRIVE_COMMS);

    d = healthy_drive();
    d.backend.readback = OAMR_DRIVE_READBACK_MISMATCH;
    d.inhibit |= OAMR_DRIVE_INHIBIT_READBACK;
    oamr_bs_build_status(&b, &in, &s);
    CHECK(has_fault(&s, OAMR_BS_FAULT_DRIVE_CONFIG_MISMATCH));

    d = healthy_drive();
    d.backend.statusword_valid = true;
    d.backend.statusword = 0x0008u;
    oamr_bs_build_status(&b, &in, &s);
    CHECK(has_fault(&s, OAMR_BS_FAULT_DRIVER_FAULT));

    d = healthy_drive();
    d.backend.heartbeat_alive = false;
    d.backend.heartbeat_age_us = UINT64_MAX;
    d.backend.left.valid = false;
    d.backend.left.age_us = UINT64_MAX;
    oamr_bs_build_status(&b, &in, &s);
    CHECK(find_sub(&s, OAMR_BS_SUB_MOTOR_DRIVER)->state == OAMR_BS_SUBSTATE_UNKNOWN);
    CHECK(find_sub(&s, OAMR_BS_SUB_MOTOR_DRIVER)->data_age_us == 0u);
    CHECK(find_sub(&s, OAMR_BS_SUB_ENCODERS)->state == OAMR_BS_SUBSTATE_UNKNOWN);
}

static void applied_command(void)
{
    oamr_bs_builder_t b;
    oamr_drive_status_t d = healthy_drive();
    oamr_bs_inputs_t in = inputs(&d);
    oamr_bs_status_t s;
    oamr_bs_builder_init(&b, 1u);
    d.command_us = 900000u; /* 100 ms old */
    d.limited.linear_mps = 0.3f;
    oamr_bs_build_status(&b, &in, &s);
    CHECK(s.applied_command_state == OAMR_BS_APPLIED_INHIBITED);
    CHECK(s.applied_linear_x_mps == 0.0f);
    CHECK(s.applied_command_age_us == 100000u);
    d.command_us = 700000u; /* 300 ms old */
    oamr_bs_build_status(&b, &in, &s);
    CHECK(s.applied_command_state == OAMR_BS_APPLIED_TIMEOUT);
    CHECK(has_fault(&s, OAMR_BS_FAULT_COMMAND_TIMEOUT));
    d.command_us = 990000u;
    d.state = OAMR_DRIVE_STATE_TARGETS_PASSED;
    oamr_bs_build_status(&b, &in, &s);
    CHECK(s.applied_command_state == OAMR_BS_APPLIED_OK);
    CHECK(s.applied_linear_x_mps == 0.3f);
}

static void sensors_stale_and_absent(void)
{
    oamr_bs_builder_t b;
    oamr_drive_status_t d = healthy_drive();
    oamr_bs_inputs_t in = inputs(&d);
    oamr_bs_status_t s;
    oamr_bs_builder_init(&b, 1u);
    in.imu.state = OAMR_BS_INPUT_STALE;
    in.imu.age_us = 50000u;
    in.range[2].state = OAMR_BS_INPUT_ABSENT;
    in.range[2].age_us = 77u;
    in.cliff[1].state = OAMR_BS_INPUT_NO_DATA;
    in.cliff[0].state = OAMR_BS_INPUT_FAULT;
    oamr_bs_build_status(&b, &in, &s);
    CHECK(find_sub(&s, OAMR_BS_SUB_IMU)->state == OAMR_BS_SUBSTATE_STALE);
    CHECK(find_sub(&s, OAMR_BS_SUB_IMU)->fault_code == OAMR_BS_FAULT_IMU);
    CHECK(has_fault(&s, OAMR_BS_FAULT_IMU));
    CHECK(s.state == OAMR_BS_STATE_DEGRADED);
    CHECK(find_sub(&s, OAMR_BS_SUB_RANGE_REAR_LEFT)->state == OAMR_BS_SUBSTATE_ABSENT);
    CHECK(find_sub(&s, OAMR_BS_SUB_RANGE_REAR_LEFT)->data_age_us == 0u);
    CHECK(find_sub(&s, OAMR_BS_SUB_CLIFF_REAR)->state == OAMR_BS_SUBSTATE_UNKNOWN);
    CHECK(find_sub(&s, OAMR_BS_SUB_CLIFF_FRONT)->state == OAMR_BS_SUBSTATE_DEGRADED);
    CHECK(find_sub(&s, OAMR_BS_SUB_CLIFF_FRONT)->fault_code != 0u);
}

static void host_link(void)
{
    oamr_bs_builder_t b;
    oamr_drive_status_t d = healthy_drive();
    oamr_bs_inputs_t in = inputs(&d);
    oamr_bs_status_t s;
    oamr_bs_builder_init(&b, 1u);
    in.host.host_link_known = true;
    in.host.host_link_ok = false;
    oamr_bs_build_status(&b, &in, &s);
    CHECK(s.host_link == OAMR_BS_HOST_LINK_LOST);
    CHECK(has_fault(&s, OAMR_BS_FAULT_HOST_LINK_LOST));
    in.host.host_link_ok = true;
    oamr_bs_build_status(&b, &in, &s);
    CHECK(s.host_link == OAMR_BS_HOST_LINK_OK);
}

static void reset_cause_mapping(void)
{
    CHECK(oamr_bs_reset_cause(0u) == OAMR_BS_RESET_UNKNOWN);
    CHECK(oamr_bs_reset_cause(OAMR_RESET_CAUSE_POWER_ON | OAMR_RESET_CAUSE_PIN |
                              OAMR_RESET_CAUSE_BOR) == OAMR_BS_RESET_POWER_ON);
    CHECK(oamr_bs_reset_cause(OAMR_RESET_CAUSE_BOR | OAMR_RESET_CAUSE_PIN) ==
          OAMR_BS_RESET_BROWNOUT);
    CHECK(oamr_bs_reset_cause(OAMR_RESET_CAUSE_IWDG | OAMR_RESET_CAUSE_PIN) ==
          OAMR_BS_RESET_WATCHDOG);
    CHECK(oamr_bs_reset_cause(OAMR_RESET_CAUSE_SOFTWARE | OAMR_RESET_CAUSE_PIN) ==
          OAMR_BS_RESET_SOFTWARE);
    CHECK(oamr_bs_reset_cause(OAMR_RESET_CAUSE_PIN) == OAMR_BS_RESET_PIN);
}

static void aux_without_lift(void)
{
    oamr_bs_builder_t b;
    oamr_bs_aux_t a;
    oamr_lift_link_t l;
    oamr_bs_builder_init(&b, 7u);
    oamr_bs_build_aux(&b, NULL, 5u, &a);
    CHECK(a.contract_version == 1u && a.boot_id == 7u && a.sequence == 0u);
    CHECK(a.lift_link == OAMR_BS_LIFT_LINK_UNKNOWN);
    CHECK(a.lift_permit == OAMR_BS_OBS_NO);
    CHECK(a.lift_permit_reason_code != 0u);
    CHECK(a.second_estop == 0u);
    CHECK(a.head_light_state == OAMR_BS_HEAD_LIGHT_UNKNOWN);
    (void)oamr_lift_link_init(&l, NULL);
    oamr_bs_build_aux(&b, &l, 5u, &a);
    CHECK(a.sequence == 1u && a.lift_link == OAMR_BS_LIFT_LINK_UNKNOWN);
}

static oamr_can_frame_t frame(uint32_t id, uint8_t dlc, const uint8_t *d)
{
    oamr_can_frame_t f;
    (void)memset(&f, 0, sizeof(f));
    f.id = id;
    f.dlc = dlc;
    (void)memcpy(f.data, d, dlc);
    return f;
}

static void aux_from_lift(void)
{
    static const oamr_lift_link_config_t cfg = {300u, 3u, 3u};
    oamr_bs_builder_t b;
    oamr_bs_aux_t a;
    oamr_lift_link_t l;
    const uint8_t hb = OAMR_LIFT_NMT_OPERATIONAL;
    /* MOVING, position valid, 175.0 mm */
    const uint8_t st[8] = {4u, 0x45u, 0xD6u, 0x06u, 0xFFu, 3u, 0u, 0u};
    /* L1175 active + second E-stop closed, target L1350, 1.5 A, +20 mm/s, light on */
    const uint8_t st2[8] = {0x0Au, 2u, 0xDCu, 0x05u, 200u, 0u, 0u, 0x02u};
    oamr_can_frame_t f;
    oamr_bs_builder_init(&b, 1u);
    CHECK(oamr_lift_link_init(&l, &cfg));
    f = frame(0x710u, 1u, &hb);
    (void)oamr_lift_link_rx(&l, &f, 0u);
    f = frame(0x190u, 8u, st);
    (void)oamr_lift_link_rx(&l, &f, 1u);
    f = frame(0x290u, 8u, st2);
    (void)oamr_lift_link_rx(&l, &f, 2u);
    oamr_bs_build_aux(&b, &l, 3u, &a);
    CHECK(a.lift_link == OAMR_BS_LIFT_LINK_OK);
    CHECK(a.lift_declared_position_valid == OAMR_BS_OBS_YES);
    CHECK(a.lift_declared_position_m > 0.17499f && a.lift_declared_position_m < 0.17501f);
    CHECK(a.lift_measured_position_valid == OAMR_BS_OBS_UNKNOWN);
    CHECK(a.lift_motion == OAMR_BS_LIFT_MOTION_UP);
    CHECK(a.lift_target_stop == 4u);
    CHECK(a.lift_stop_sensor[0] == OAMR_BS_OBS_NO);
    CHECK(a.lift_stop_sensor[1] == OAMR_BS_OBS_YES);
    CHECK(a.second_estop == 2u);
    CHECK(a.head_light_state == OAMR_BS_HEAD_LIGHT_ON);

    /* A subsequent heartbeat cannot keep the earlier TPDO2 light report fresh. */
    oamr_can_frame_t heartbeat = frame(OAMR_LIFT_COB_HEARTBEAT, 1u, &hb);
    CHECK(oamr_lift_link_rx(&l, &heartbeat, 350000u) == OAMR_LIFT_RX_HEARTBEAT);
    oamr_bs_aux_t stale;
    oamr_bs_build_aux(&b, &l, 350000u, &stale);
    CHECK(stale.head_light_state == OAMR_BS_HEAD_LIGHT_UNKNOWN);
    CHECK(a.lift_motor_current_a > 1.4999f && a.lift_motor_current_a < 1.5001f);
    CHECK(a.getac_power_good == OAMR_BS_OBS_UNKNOWN);
    /* heartbeat lost: everything back to UNKNOWN, link LOST */
    oamr_lift_link_poll(&l, 700001u);
    oamr_bs_build_aux(&b, &l, 700001u, &a);
    CHECK(a.lift_link == OAMR_BS_LIFT_LINK_LOST);
    CHECK(a.second_estop == 0u);
    CHECK(a.lift_motion == OAMR_BS_LIFT_MOTION_UNKNOWN);
    CHECK(a.lift_declared_position_valid == OAMR_BS_OBS_UNKNOWN);
}

static void lift_subsystem(void)
{
    static const oamr_lift_link_config_t cfg = {300u, 3u, 3u};
    oamr_bs_builder_t b;
    oamr_drive_status_t d = healthy_drive();
    oamr_bs_inputs_t in = inputs(&d);
    oamr_bs_status_t s;
    oamr_lift_link_t l;
    const uint8_t hb = OAMR_LIFT_NMT_OPERATIONAL;
    const uint8_t st[8] = {3u, 0x01u, 0u, 0u, 0xFFu, 0u, 0xFFu, 0u};
    oamr_can_frame_t f;
    oamr_bs_builder_init(&b, 1u);
    CHECK(oamr_lift_link_init(&l, &cfg));
    in.lift = &l;
    oamr_bs_build_status(&b, &in, &s);
    CHECK(find_sub(&s, OAMR_BS_SUB_LIFT_NODE_LINK)->state == OAMR_BS_SUBSTATE_UNKNOWN);
    f = frame(0x710u, 1u, &hb);
    (void)oamr_lift_link_rx(&l, &f, 900000u);
    oamr_bs_build_status(&b, &in, &s);
    CHECK(find_sub(&s, OAMR_BS_SUB_LIFT_NODE_LINK)->state == OAMR_BS_SUBSTATE_DEGRADED);
    f = frame(0x190u, 8u, st);
    (void)oamr_lift_link_rx(&l, &f, 950000u);
    oamr_bs_build_status(&b, &in, &s);
    CHECK(find_sub(&s, OAMR_BS_SUB_LIFT_NODE_LINK)->state == OAMR_BS_SUBSTATE_OK);
    CHECK(find_sub(&s, OAMR_BS_SUB_LIFT_NODE_LINK)->data_age_us == 100000u);
    oamr_lift_link_poll(&l, 1300000u);
    in.now_us = 1300000u;
    oamr_bs_build_status(&b, &in, &s);
    CHECK(find_sub(&s, OAMR_BS_SUB_LIFT_NODE_LINK)->state == OAMR_BS_SUBSTATE_STALE);
}

int main(void)
{
    RUN(identity_and_sequence);
    RUN(pr1_is_locked_and_unknown);
    RUN(drive_not_built_is_absent);
    RUN(drive_comms_and_config);
    RUN(applied_command);
    RUN(sensors_stale_and_absent);
    RUN(host_link);
    RUN(reset_cause_mapping);
    RUN(aux_without_lift);
    RUN(aux_from_lift);
    RUN(lift_subsystem);
    return TEST_END();
}
