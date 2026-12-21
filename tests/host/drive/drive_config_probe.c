/* SPDX-License-Identifier: MIT */
/* Compiled by the ctest cases of tests/host/drive/CMakeLists.txt with different -D settings: the header is the unit under test. */
#include "oamr_drive_config.h"

#include <stdint.h>

uint32_t oamr_drive_config_probe(void)
{
    return (uint32_t)OAMR_CMD_VEL_TIMEOUT_MS_VALUE + (uint32_t)OAMR_HOST_HB_TIMEOUT_MS_VALUE;
}
