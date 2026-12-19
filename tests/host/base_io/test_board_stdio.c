/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "board_stdio.h"

#include <errno.h>
#include <string.h>

/* The board's low-level I/O (board_stdio.c, independent firmware audit 18 Dec, finding H7).
 * The target-library behaviour of the same functions is checked in Renode
 * (tests/renode/stdio_smoke); here the contract of the functions themselves. */
int _write(int file, char *ptr, int len);
int _read(int file, char *ptr, int len);

static void test_unsupported_sets_enosys_and_fails(void)
{
    errno = 0;
    CHECK(board_stdio_unsupported() == -1);
    CHECK(errno == ENOSYS);
    errno = EINTR;
    CHECK(board_stdio_unsupported() == -1);
    CHECK(errno == ENOSYS);
}

static void test_write_fails_whatever_the_request(void)
{
    char data[8] = "payload";
    int file;

    for (file = 0; file < 4; file++) {
        errno = 0;
        CHECK(_write(file, data, (int)sizeof data) == -1);
        CHECK(errno == ENOSYS);
        errno = 0;
        CHECK(_write(file, data, 0) == -1);
        CHECK(errno == ENOSYS);
    }
    errno = 0;
    CHECK(_write(1, NULL, 5) == -1);
    CHECK(errno == ENOSYS);
    CHECK(strcmp(data, "payload") == 0);
}

static void test_read_fails_and_leaves_the_buffer_alone(void)
{
    char buf[8];
    int file;
    unsigned int i;
    unsigned int changed = 0u;

    memset(buf, 0x5A, sizeof buf);
    for (file = 0; file < 4; file++) {
        errno = 0;
        CHECK(_read(file, buf, (int)sizeof buf) == -1);
        CHECK(errno == ENOSYS);
        errno = 0;
        CHECK(_read(file, buf, 0) == -1);
        CHECK(errno == ENOSYS);
    }
    errno = 0;
    CHECK(_read(0, NULL, 5) == -1);
    CHECK(errno == ENOSYS);
    for (i = 0u; i < sizeof buf; i++) {
        if (buf[i] != 0x5A) {
            changed++;
        }
    }
    CHECK(changed == 0u);
}

int main(void)
{
    RUN(test_unsupported_sets_enosys_and_fails);
    RUN(test_write_fails_whatever_the_request);
    RUN(test_read_fails_and_leaves_the_buffer_alone);
    return TEST_END();
}
