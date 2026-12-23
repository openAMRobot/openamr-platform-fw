/* SPDX-License-Identifier: MIT */
#ifndef BOARD_STDIO_H
#define BOARD_STDIO_H

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Sets errno to ENOSYS and returns -1. _read and _write (board_stdio.c) return this: the
 * board has no stdio device. Declared here so that a host test can call it without
 * defining the C library's own _read and _write.
 */
int board_stdio_unsupported(void);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_STDIO_H */
