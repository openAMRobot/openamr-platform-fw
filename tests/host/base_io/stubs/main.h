/* SPDX-License-Identifier: MIT */
#ifndef OAMR_HOST_STUB_MAIN_H
#define OAMR_HOST_STUB_MAIN_H

/* Host stand-in for the CubeMX main.h: board_loop.c includes it but needs nothing from it. board_base_status.c reads the unique id at UID_BASE: on the host a
 * test-owned array (tests/host/base_io/test_board_base_stopped.c defines it). */
#include <stdint.h>

extern uint32_t oamr_host_uid[3];
#define UID_BASE ((uintptr_t)oamr_host_uid)

#endif
