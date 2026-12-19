/* SPDX-License-Identifier: MIT */
/* LANE H, needs two human approvals, one of them Evans. See lift_blocking.h. */
#include "oamr/lift_blocking.h"

#include <stddef.h>

uint32_t oamr_lift_blocking_causes(const oamr_lift_blocking_in_t *in)
{
    uint32_t causes = 0u;

    if (in == NULL) {
        return OAMR_LIFT_BLOCK_MOTION_VIEW; /* no input at all: blocked */
    }
    causes |= in->drive_record_fault ? OAMR_LIFT_BLOCK_DRIVE_RECORD : 0u;
    causes |= in->y32_not_closed ? OAMR_LIFT_BLOCK_Y32 : 0u;
    causes |= in->lift_bus_off ? OAMR_LIFT_BLOCK_LIFT_BUS_OFF : 0u;
    causes |= in->fw6_inhibit ? OAMR_LIFT_BLOCK_FW6 : 0u;
    causes |= in->supervisor_latched ? OAMR_LIFT_BLOCK_SUPERVISOR : 0u;
    causes |= in->drive_fault ? OAMR_LIFT_BLOCK_DRIVE_FAULT : 0u;
    causes |= in->motion_view_valid ? 0u : OAMR_LIFT_BLOCK_MOTION_VIEW;
    causes |= in->host_lost ? OAMR_LIFT_BLOCK_HOST : 0u;
    return causes;
}

bool oamr_lift_drive_fault_evidence(uint32_t inhibit, uint32_t drive_fault_code)
{
    return (inhibit & OAMR_LIFT_DRIVE_FAULT_INHIBIT_BIT) != 0u || drive_fault_code != 0u;
}
