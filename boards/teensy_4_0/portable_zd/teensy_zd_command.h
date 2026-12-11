/* SPDX-License-Identifier: MIT */
#ifndef TEENSY_ZD_COMMAND_H
#define TEENSY_ZD_COMMAND_H

#include "teensy_zd_board.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Shared by the ROS twist callback and host tests. Only an accepted command
 * refreshes the valid host session; rejected values cannot keep it alive. */
static inline void teensy_zd_command_received(const double twist[6])
{
    if (teensy_zd_cmd_vel(twist)) teensy_zd_host_activity();
}

#ifdef __cplusplus
}
#endif

#endif
