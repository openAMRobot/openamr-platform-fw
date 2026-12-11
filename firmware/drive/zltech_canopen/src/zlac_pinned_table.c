/* SPDX-License-Identifier: MIT */
#include "oamr/zlac_pinned_table.h"

/*
 * PDO map proposed by this package (lane A3, Evans approves the values):
 *   RPDO1 (COB 300h + node, 1401h/1601h): 60FFh:01 I32 left, 60FFh:02 I32
 *         right, one 8-byte frame per control tick. Routine p.9 shows this
 *         exact mapping; one frame keeps both wheels on the same instant
 *         (platform-fw #49 bus-load analysis: 1.35 % at 20 ms).
 *   TPDO0 (180h + node, 1800h/1A00h): 6064h:01, 6064h:02 I32 position counts.
 *   TPDO1 (280h + node, 1801h/1A01h): 606Ch:01, 606Ch:02 I32 0.1 r/min.
 *   TPDO2 (380h + node, 1802h/1A02h): 6041h:00 U16 statusword.
 *   TPDO transmission type FFh with event timer 20 ms (proposed).
 * Mapping word: index << 16 | subindex << 8 | bit length (routine p.7).
 * A factory drive has 1601h and 1A0xh unmapped (routine p.28 to p.30), so
 * the read-back reports MISMATCH until they are written: by the backend's
 * configuration sequence (option configure_drive, every entry marked true
 * at the end of its line) or by the bench procedure of #68.
 */
static const oamr_zlac_pin_t table[] = {
    /* Identity and mode. */
    {0x1018u, 0x01u, 4u, 0xFFFFFFFFu, 0x00000100u, OAMR_ZLAC_PIN_COMPARE, "vendor_id",
     "routine V1.07 p.27, 1018h:01 vendor ID 0x0100", false},
    {0x6060u, 0x00u, 1u, 0x000000FFu, 0x00000003u, OAMR_ZLAC_PIN_COMPARE, "mode_profile_velocity",
     "routine V1.07 p.18, 6060h = 3 profile velocity mode", true},
    /* RPDO1: wheel targets. */
    {0x1401u, 0x02u, 1u, 0x000000FFu, 0x000000FFu, OAMR_ZLAC_PIN_COMPARE, "rpdo1_type",
     "routine V1.07 p.28, 1401h:02 transmission type FFh", true},
    {0x1601u, 0x00u, 1u, 0x000000FFu, 0x00000002u, OAMR_ZLAC_PIN_COMPARE, "rpdo1_count",
     "routine V1.07 p.9, two entries in RPDO1", true},
    {0x1601u, 0x01u, 4u, 0xFFFFFFFFu, 0x60FF0120u, OAMR_ZLAC_PIN_COMPARE, "rpdo1_map1",
     "routine V1.07 p.9, 60FFh:01 32 bit", true},
    {0x1601u, 0x02u, 4u, 0xFFFFFFFFu, 0x60FF0220u, OAMR_ZLAC_PIN_COMPARE, "rpdo1_map2",
     "routine V1.07 p.9, 60FFh:02 32 bit", true},
    /* TPDO0: positions. */
    {0x1A00u, 0x00u, 1u, 0x000000FFu, 0x00000002u, OAMR_ZLAC_PIN_COMPARE, "tpdo0_count",
     "routine V1.07 p.7 and p.30, proposed map (A3)", true},
    {0x1A00u, 0x01u, 4u, 0xFFFFFFFFu, 0x60640120u, OAMR_ZLAC_PIN_COMPARE, "tpdo0_map1",
     "routine V1.07 p.42, 6064h:01 I32", true},
    {0x1A00u, 0x02u, 4u, 0xFFFFFFFFu, 0x60640220u, OAMR_ZLAC_PIN_COMPARE, "tpdo0_map2",
     "routine V1.07 p.42, 6064h:02 I32", true},
    {0x1800u, 0x05u, 2u, 0x0000FFFFu, 0x00000014u, OAMR_ZLAC_PIN_COMPARE, "tpdo0_timer",
     "routine V1.07 p.29, event timer 20 ms proposed (A3)", true},
    /* TPDO1: velocities. */
    {0x1A01u, 0x00u, 1u, 0x000000FFu, 0x00000002u, OAMR_ZLAC_PIN_COMPARE, "tpdo1_count",
     "routine V1.07 p.7 and p.30, proposed map (A3)", true},
    {0x1A01u, 0x01u, 4u, 0xFFFFFFFFu, 0x606C0120u, OAMR_ZLAC_PIN_COMPARE, "tpdo1_map1",
     "routine V1.07 p.42, 606Ch:01 I32 0.1 r/min", true},
    {0x1A01u, 0x02u, 4u, 0xFFFFFFFFu, 0x606C0220u, OAMR_ZLAC_PIN_COMPARE, "tpdo1_map2",
     "routine V1.07 p.42, 606Ch:02 I32 0.1 r/min", true},
    {0x1801u, 0x05u, 2u, 0x0000FFFFu, 0x00000014u, OAMR_ZLAC_PIN_COMPARE, "tpdo1_timer",
     "routine V1.07 p.29, event timer 20 ms proposed (A3)", true},
    /* TPDO2: statusword. */
    {0x1A02u, 0x00u, 1u, 0x000000FFu, 0x00000001u, OAMR_ZLAC_PIN_COMPARE, "tpdo2_count",
     "routine V1.07 p.7 and p.30, proposed map (A3)", true},
    {0x1A02u, 0x01u, 4u, 0xFFFFFFFFu, 0x60410010u, OAMR_ZLAC_PIN_COMPARE, "tpdo2_map1",
     "routine V1.07 p.41, 6041h U16", true},
    {0x1802u, 0x05u, 2u, 0x0000FFFFu, 0x00000014u, OAMR_ZLAC_PIN_COMPARE, "tpdo2_timer",
     "routine V1.07 p.29, event timer 20 ms proposed (A3)", true},
    /* Pending rulings: read and reported only. */
    {0x2000u, 0x00u, 0u, 0u, 0u, OAMR_ZLAC_PIN_PENDING, "comm_loss_ms",
     "ruling 2000h (proposed 250 ms, D-24), routine V1.07 p.30", false},
    {0x1017u, 0x00u, 0u, 0u, 0u, OAMR_ZLAC_PIN_PENDING, "heartbeat_ms",
     "ruling 1017h (proposed 100 ms, D-24), routine V1.07 p.27", false},
    {0x6041u, 0x00u, 0u, 0u, 0u, OAMR_ZLAC_PIN_PENDING, "statusword_width",
     "ruling 6041h width (U16 in routine V1.07 p.41, V4.2 unconfirmed)", false},
    {0x2026u, 0x05u, 0u, 0u, 0u, OAMR_ZLAC_PIN_PENDING, "speed_resolution_05",
     "ruling 2026h sub-index: p.36 table says :05, revision list says :06", false},
    {0x2026u, 0x06u, 0u, 0u, 0u, OAMR_ZLAC_PIN_PENDING, "speed_resolution_06",
     "ruling 2026h sub-index: p.36 table says :06 is velocity overshoot", false},
    {0x2026u, 0x03u, 0u, 0u, 0u, OAMR_ZLAC_PIN_PENDING, "x0_stop_reaction",
     "ruling X0 stop object: I/O emergency stop mode, routine V1.07 p.36", false},
    {0x2030u, 0x02u, 0u, 0u, 0u, OAMR_ZLAC_PIN_PENDING, "x0_function",
     "ruling X0 stop object: X0 function (9 = emergency stop), routine V1.07 p.38", false},
};

const oamr_zlac_pin_t *oamr_zlac_pinned_table(uint8_t *count)
{
    if (count != 0) {
        *count = (uint8_t)(sizeof(table) / sizeof(table[0]));
    }
    return table;
}
