/* SPDX-License-Identifier: MIT */
/* Compiled by the ctest cases of tests/host/safety/CMakeLists.txt with different -D settings: the header is the unit under test. */
#include "oamr_lift_config.h"

#include <stdint.h>

uint32_t oamr_lift_config_probe(void)
{
    return OAMR_LIFT_PERMIT_PERIOD_MS + (OAMR_BENCH_NO_ARMS_ON ? 1U : 0U) + (OAMR_DEPLOY_PROFILE_ON ? 2U : 0U);
}
