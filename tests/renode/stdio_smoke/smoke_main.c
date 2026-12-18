/* SPDX-License-Identifier: MIT */
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <unistd.h>

/* Target-libc smoke image for the board's stdio policy: calls the C library's read, write,
 * printf, fputs and fgetc and records what came back, in a block that the Renode check reads. */
typedef struct {
  uint32_t magic;
  int32_t write_ret;
  int32_t write_errno;
  int32_t read_ret;
  int32_t read_errno;
  int32_t read_byte_untouched;
  int32_t printf_ret;
  int32_t printf_errno;
  int32_t fputs_ret;
  int32_t fputs_errno;
  int32_t fflush_ret;
  int32_t fflush_errno;
  int32_t fgetc_ret;
  int32_t fgetc_errno;
  uint32_t done;
} smoke_result_t;

volatile smoke_result_t smoke_result;

/* The board linker script asserts that the Ethernet descriptor sections exist; they are empty here. */
__attribute__((section(".RxDescripSection"), aligned(32), used)) static uint8_t rx_descriptors[96];
__attribute__((section(".TxDescripSection"), aligned(32), used)) static uint8_t tx_descriptors[96];

int main(void)
{
  char c = 0x5A;
  volatile smoke_result_t *r = &smoke_result;

  r->magic = 0x534D4F4Bu;
  errno = 0;
  r->write_ret = write(1, "x", 1);
  r->write_errno = errno;
  errno = 0;
  r->read_ret = read(0, &c, 1);
  r->read_errno = errno;
  r->read_byte_untouched = (c == 0x5A) ? 1 : 0;
  errno = 0;
  r->printf_ret = printf("hello %d\n", 42);
  fflush(stdout);
  r->printf_errno = errno;
  errno = 0;
  r->fputs_ret = fputs("text", stdout);
  r->fputs_errno = errno;
  errno = 0;
  r->fflush_ret = fflush(stdout); /* fputs only buffers; the failed transfer shows here */
  r->fflush_errno = errno;
  errno = 0;
  r->fgetc_ret = fgetc(stdin);
  r->fgetc_errno = errno;
  r->done = 0xD0E5u;
  for (;;) {
  }
}
