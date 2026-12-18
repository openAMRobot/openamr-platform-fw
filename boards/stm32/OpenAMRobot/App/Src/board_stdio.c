/* SPDX-License-Identifier: MIT */
#include "board_stdio.h"

#include <errno.h>

/*
 * The C library's low-level I/O for a board that has no console (independent firmware
 * audit, 18 Dec, finding H7). The CubeMX-generated Core/Src/syscalls.c defines _read and
 * _write as weak functions that call __io_getchar and __io_putchar, which are declared
 * weak and which nothing in this project defines (the BSP ones are compiled only with
 * USE_COM_LOG). Where a library routine such as printf, puts or fgetc pulls the weak
 * versions in, the call to the missing hook is resolved to nothing: _write then reports
 * the whole buffer as written and _read reports the whole request as read, filling the
 * caller's buffer with whatever was left in a register. The strong definitions below replace them (the weak ones are
 * meant to be overridden and are not linked when these are present, and a CubeMX
 * regeneration does not touch this file): a transfer fails with -1 and errno = ENOSYS.
 *
 * Nothing here writes to a transport. A console, when one is wanted, is a separate
 * bounded sink that must not share a transport with the micro-ROS agent link.
 */

int board_stdio_unsupported(void)
{
  errno = ENOSYS;
  return -1;
}

int _write(int file, char *ptr, int len)
{
  (void)file;
  (void)ptr;
  (void)len;
  return board_stdio_unsupported();
}

int _read(int file, char *ptr, int len)
{
  (void)file;
  (void)ptr;
  (void)len;
  return board_stdio_unsupported();
}
