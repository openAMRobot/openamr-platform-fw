/* SPDX-License-Identifier: MIT */
/*
 * Golden frames from openamr-upperbody-fw docs/ctl017_object_dictionary.md
 * (8dc7236e): TPDO1 0x190, TPDO2 0x290, EMCY 0x090, heartbeat 0x710,
 * RPDO1 0x210 (seq, op, stop_id), RPDO2 0x310 (light, dim, Getac).
 */
#include "oamr/lift_link.h"
#include "test_harness.h"

#include <string.h>

static oamr_can_frame_t mk(uint32_t id, uint8_t dlc, const uint8_t *data)
{
    oamr_can_frame_t f;
    (void)memset(&f, 0, sizeof(f));
    f.id = id;
    f.id_type = OAMR_CAN_ID_STANDARD;
    f.dlc = dlc;
    if (data != NULL) {
        (void)memcpy(f.data, data, dlc);
    }
    return f;
}

static const oamr_lift_link_config_t k_cfg = {300u, 3u, 3u};

static void cob_ids(void)
{
    CHECK(OAMR_LIFT_COB_TPDO1 == 0x190u);
    CHECK(OAMR_LIFT_COB_TPDO2 == 0x290u);
    CHECK(OAMR_LIFT_COB_RPDO1 == 0x210u);
    CHECK(OAMR_LIFT_COB_RPDO2 == 0x310u);
    CHECK(OAMR_LIFT_COB_EMCY == 0x090u);
    CHECK(OAMR_LIFT_COB_HEARTBEAT == 0x710u);
}

static void config_required(void)
{
    oamr_lift_link_t l;
    oamr_lift_link_config_t bad = k_cfg;
    uint8_t hb = OAMR_LIFT_NMT_OPERATIONAL;
    oamr_can_frame_t f = mk(0x710u, 1u, &hb);
    bad.heartbeat_timeout_ms = 0u;
    CHECK(!oamr_lift_link_init(&l, &bad));
    CHECK(!oamr_lift_link_init(&l, NULL));
    CHECK(oamr_lift_link_rx(&l, &f, 0u) == OAMR_LIFT_RX_FOREIGN);
    CHECK(l.link == OAMR_LIFT_LINK_UNKNOWN);
    CHECK(!oamr_lift_link_status_usable(&l));
}

static void decode_status_golden(void)
{
    const uint8_t d[8] = {3u, 0x43u, 0x34u, 0x12u, 1u, 7u, 0u, 200u};
    const uint8_t bad_state[8] = {7u, 0u, 0u, 0u, 0xFFu, 0u, 0u, 0u};
    const uint8_t bad_stop[8] = {3u, 0u, 0u, 0u, 3u, 0u, 0u, 0u};
    oamr_lift_status_t s;
    CHECK(oamr_lift_decode_status(d, 8u, &s));
    CHECK(s.state == OAMR_LIFT_STATE_IDLE);
    CHECK(s.flags == (OAMR_LIFT_FLAG_POSITION_VALID | OAMR_LIFT_FLAG_AT_STOP |
                      OAMR_LIFT_FLAG_MOTOR_POWER));
    CHECK(s.position_raw == 0x1234u);
    CHECK(s.active_stop_id == 1u && s.last_seq == 7u && s.cmd_result == 0u);
    CHECK(s.status_counter == 200u);
    CHECK(!oamr_lift_decode_status(d, 7u, &s));
    CHECK(!oamr_lift_decode_status(bad_state, 8u, &s));
    CHECK(!oamr_lift_decode_status(bad_stop, 8u, &s));
}

static void decode_status2_golden(void)
{
    const uint8_t d[8] = {0x15u, 2u, 0xE8u, 0x03u, 0x9Cu, 0xFFu, 0x04u, 0x06u};
    const uint8_t bad_aux[8] = {0u, 0xFFu, 0u, 0u, 0u, 0u, 0u, 0x08u};
    oamr_lift_status2_t s;
    CHECK(oamr_lift_decode_status2(d, 8u, &s));
    CHECK(s.inputs == 0x15u && s.target_stop_id == 2u);
    CHECK(s.motor_current_ma == 1000u);
    CHECK(s.velocity_raw == -100);
    CHECK(s.faults_f01_f08 == 0x04u);
    CHECK(s.aux_flags == (OAMR_LIFT_AUX_HEAD_LIGHT_ON | OAMR_LIFT_AUX_GETAC_ON));
    CHECK(!oamr_lift_decode_status2(bad_aux, 8u, &s));
    CHECK(!oamr_lift_decode_status2(d, 3u, &s));
}

static void heartbeat_supervision(void)
{
    oamr_lift_link_t l;
    uint8_t hb = OAMR_LIFT_NMT_OPERATIONAL;
    uint8_t two[2] = {5u, 0u};
    uint8_t junk = 0x33u;
    oamr_can_frame_t f = mk(0x710u, 1u, &hb);
    oamr_can_frame_t f2 = mk(0x710u, 2u, two);
    oamr_can_frame_t fj = mk(0x710u, 1u, &junk);
    CHECK(oamr_lift_link_init(&l, &k_cfg));
    CHECK(l.link == OAMR_LIFT_LINK_UNKNOWN);
    oamr_lift_link_poll(&l, 10000000u);
    CHECK(l.link == OAMR_LIFT_LINK_UNKNOWN);
    CHECK(oamr_lift_link_rx(&l, &f, 1000u) == OAMR_LIFT_RX_HEARTBEAT);
    CHECK(l.link == OAMR_LIFT_LINK_OK);
    oamr_lift_link_poll(&l, 1000u + 300000u);
    CHECK(l.link == OAMR_LIFT_LINK_OK);
    /* malformed heartbeats do not refresh */
    CHECK(oamr_lift_link_rx(&l, &f2, 200000u) == OAMR_LIFT_RX_MALFORMED);
    CHECK(oamr_lift_link_rx(&l, &fj, 200000u) == OAMR_LIFT_RX_MALFORMED);
    oamr_lift_link_poll(&l, 1000u + 300001u);
    CHECK(l.link == OAMR_LIFT_LINK_LOST);
    CHECK(l.counters.heartbeat_losses == 1u);
    CHECK(l.counters.malformed_frames == 2u);
    CHECK(oamr_lift_link_rx(&l, &f, 400000u) == OAMR_LIFT_RX_HEARTBEAT);
    CHECK(l.link == OAMR_LIFT_LINK_OK);
}

static void status_counter_gap_and_resync(void)
{
    oamr_lift_link_t l;
    uint8_t hb = OAMR_LIFT_NMT_OPERATIONAL;
    uint8_t d[8] = {3u, 0u, 0xFFu, 0xFFu, 0xFFu, 0u, 0xFFu, 254u};
    oamr_can_frame_t fh = mk(0x710u, 1u, &hb);
    oamr_can_frame_t fs;
    CHECK(oamr_lift_link_init(&l, &k_cfg));
    (void)oamr_lift_link_rx(&l, &fh, 0u);
    fs = mk(0x190u, 8u, d);
    CHECK(oamr_lift_link_rx(&l, &fs, 1u) == OAMR_LIFT_RX_STATUS);
    CHECK(oamr_lift_link_status_usable(&l));
    fs.data[7] = 255u; /* +1 */
    (void)oamr_lift_link_rx(&l, &fs, 2u);
    fs.data[7] = 1u; /* wrap 255 -> 1: step 2, allowed */
    (void)oamr_lift_link_rx(&l, &fs, 3u);
    CHECK(oamr_lift_link_status_usable(&l));
    CHECK(l.counters.counter_gaps == 0u);
    fs.data[7] = 9u; /* step 8 > 3: gap */
    (void)oamr_lift_link_rx(&l, &fs, 4u);
    CHECK(l.counters.counter_gaps == 1u);
    CHECK(!oamr_lift_link_status_usable(&l));
    fs.data[7] = 10u;
    (void)oamr_lift_link_rx(&l, &fs, 5u);
    fs.data[7] = 11u;
    (void)oamr_lift_link_rx(&l, &fs, 6u);
    CHECK(!oamr_lift_link_status_usable(&l));
    fs.data[7] = 12u;
    (void)oamr_lift_link_rx(&l, &fs, 7u);
    CHECK(oamr_lift_link_status_usable(&l));
    /* a repeated counter is also a gap */
    (void)oamr_lift_link_rx(&l, &fs, 8u);
    CHECK(l.counters.counter_gaps == 2u);
}

static void bootup_and_loss_invalidate_status(void)
{
    oamr_lift_link_t l;
    uint8_t hb = OAMR_LIFT_NMT_OPERATIONAL;
    uint8_t boot = OAMR_LIFT_NMT_BOOTUP;
    uint8_t d[8] = {1u, 0x80u, 0xFFu, 0xFFu, 0xFFu, 0u, 0xFFu, 0u};
    oamr_can_frame_t fh = mk(0x710u, 1u, &hb);
    oamr_can_frame_t fb = mk(0x710u, 1u, &boot);
    oamr_can_frame_t fs = mk(0x190u, 8u, d);
    CHECK(oamr_lift_link_init(&l, &k_cfg));
    (void)oamr_lift_link_rx(&l, &fh, 0u);
    (void)oamr_lift_link_rx(&l, &fs, 1u);
    CHECK(oamr_lift_link_status_usable(&l));
    CHECK(oamr_lift_link_rx(&l, &fb, 2u) == OAMR_LIFT_RX_HEARTBEAT);
    CHECK(l.counters.bootups == 1u);
    CHECK(!oamr_lift_link_status_usable(&l));
    (void)oamr_lift_link_rx(&l, &fs, 3u);
    CHECK(oamr_lift_link_status_usable(&l));
    oamr_lift_link_poll(&l, 2u + 300001u);
    CHECK(!oamr_lift_link_status_usable(&l));
}

static void foreign_and_extended_ignored(void)
{
    oamr_lift_link_t l;
    uint8_t d[8] = {0};
    oamr_can_frame_t f = mk(0x191u, 8u, d);
    CHECK(oamr_lift_link_init(&l, &k_cfg));
    CHECK(oamr_lift_link_rx(&l, &f, 0u) == OAMR_LIFT_RX_FOREIGN);
    f = mk(0x190u, 8u, d);
    f.id_type = OAMR_CAN_ID_EXTENDED;
    CHECK(oamr_lift_link_rx(&l, &f, 0u) == OAMR_LIFT_RX_FOREIGN);
    CHECK(l.counters.status_frames == 0u && l.counters.malformed_frames == 0u);
}

static void emcy_decode(void)
{
    oamr_lift_link_t l;
    uint8_t d[8] = {0x30u, 0x81u, 0x10u, 1u, 2u, 3u, 4u, 5u};
    oamr_can_frame_t f = mk(0x090u, 8u, d);
    CHECK(oamr_lift_link_init(&l, &k_cfg));
    CHECK(oamr_lift_link_rx(&l, &f, 0u) == OAMR_LIFT_RX_EMCY);
    CHECK(l.last_emcy.code == 0x8130u && l.last_emcy.error_register == 0x10u);
    f.dlc = 4u;
    CHECK(oamr_lift_link_rx(&l, &f, 0u) == OAMR_LIFT_RX_MALFORMED);
}

static void encoders(void)
{
    oamr_can_frame_t f;
    CHECK(oamr_lift_encode_command(9u, OAMR_LIFT_OP_MOVE_TO_STOP, 2u, &f));
    CHECK(f.id == 0x210u && f.dlc == 3u && f.id_type == OAMR_CAN_ID_STANDARD);
    CHECK(f.data[0] == 9u && f.data[1] == 1u && f.data[2] == 2u);
    CHECK(!oamr_lift_encode_command(9u, OAMR_LIFT_OP_MOVE_TO_STOP, 3u, &f));
    CHECK(!oamr_lift_encode_command(9u, (oamr_lift_op_t)4, 0u, &f));
    CHECK(oamr_lift_encode_command(1u, OAMR_LIFT_OP_STOP, 0xFFu, &f));
    CHECK(oamr_lift_encode_aux(true, 40u, false, &f));
    CHECK(f.id == 0x310u && f.dlc == 3u);
    CHECK(f.data[0] == 1u && f.data[1] == 40u && f.data[2] == 0u);
    CHECK(!oamr_lift_encode_aux(true, 101u, true, &f));
    CHECK(!oamr_lift_encode_aux(true, 0u, true, NULL));
}

int main(void)
{
    RUN(cob_ids);
    RUN(config_required);
    RUN(decode_status_golden);
    RUN(decode_status2_golden);
    RUN(heartbeat_supervision);
    RUN(status_counter_gap_and_resync);
    RUN(bootup_and_loss_invalidate_status);
    RUN(foreign_and_extended_ignored);
    RUN(emcy_decode);
    RUN(encoders);
    return TEST_END();
}
