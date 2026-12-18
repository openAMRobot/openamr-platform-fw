/* SPDX-License-Identifier: MIT */
#define _GNU_SOURCE
#include "test_harness.h"

#include "oamr/fdcan_rx.h"

#include <signal.h>
#include <stddef.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

/*
 * The decode of a receive element against GUARDED storage (independent firmware audit, 18 Dec, finding H6): the element sits at the very end of a mapped page followed by a
 * page that cannot be read, and the destination of a payload copy sits at the end of another such page. Any read past the configured element, or write past the
 * destination, is a fault, not a silent overrun. The element of a classic frame with a DLC of 9 to 15 (RM0468 section 61.4.18, Table 516: stored as received, 8 data bytes)
 * is the case that the vendor HAL turns into a copy of up to 64 bytes.
 */

#define ELEMENT_WORDS 4u /* FDCAN_DATA_BYTES_8: two header words and two data words */

static long page_size;

typedef struct {
    uint8_t *base;
    size_t map_len;
} guarded_t;

/* An area of n bytes whose last byte is the last readable byte of a page; the next page is PROT_NONE. */
static uint8_t *guarded_alloc(guarded_t *g, size_t n)
{
    size_t len = (size_t)page_size * 2u;

    g->map_len = len;
    g->base = mmap(NULL, len, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (g->base == MAP_FAILED) {
        g->base = NULL;
        return NULL;
    }
    CHECK(mprotect(g->base + page_size, (size_t)page_size, PROT_NONE) == 0);
    return g->base + page_size - n;
}

static void guarded_free(guarded_t *g)
{
    if (g->base != NULL) {
        (void)munmap(g->base, g->map_len);
    }
}

static uint32_t r1(uint32_t dlc, bool fdf)
{
    return (dlc << 16) | (fdf ? (UINT32_C(1) << 21) : 0u) | 0x1234u;
}

static uint32_t element_words = ELEMENT_WORDS;

/* Writes only the words that the element has (element_words), so that the fill itself stays inside the guarded area. */
static void fill(volatile uint32_t *e, uint32_t id11, uint32_t dlc, bool fdf)
{
    e[0] = id11 << 18;
    e[1] = r1(dlc, fdf);
    if (element_words > 2u) {
        e[2] = 0x44332211u;
    }
    if (element_words > 3u) {
        e[3] = 0x88776655u;
    }
}

static void test_a_good_classic_element_is_decoded(void)
{
    guarded_t g;
    volatile uint32_t *e;
    oamr_fdcan_rx_frame_t f;

    e = (volatile uint32_t *)(void *)guarded_alloc(&g, ELEMENT_WORDS * 4u);
    CHECK(e != NULL);
    fill(e, 0x581u, 8u, false);
    CHECK(oamr_fdcan_rx_decode(e, ELEMENT_WORDS, &f) == OAMR_FDCAN_RX_OK);
    CHECK(f.id == 0x581u && !f.extended && !f.remote && f.dlc == 8u);
    CHECK(f.data[0] == 0x11u && f.data[3] == 0x44u && f.data[4] == 0x55u && f.data[7] == 0x88u);
    fill(e, 0x701u, 3u, false);
    CHECK(oamr_fdcan_rx_decode(e, ELEMENT_WORDS, &f) == OAMR_FDCAN_RX_OK && f.dlc == 3u);
    CHECK(f.data[2] == 0x33u && f.data[3] == 0u && f.data[7] == 0u); /* only dlc bytes are copied */
    e[0] = (UINT32_C(1) << 30) | 0x18FF8001u; /* extended identifier */
    CHECK(oamr_fdcan_rx_decode(e, ELEMENT_WORDS, &f) == OAMR_FDCAN_RX_OK && f.extended && f.id == 0x18FF8001u);
    e[0] = (UINT32_C(1) << 29) | (0x123u << 18); /* remote frame */
    fill(e, 0x123u, 0u, false);
    e[0] |= (UINT32_C(1) << 29);
    CHECK(oamr_fdcan_rx_decode(e, ELEMENT_WORDS, &f) == OAMR_FDCAN_RX_OK && f.remote && f.dlc == 0u);
    guarded_free(&g);
}

static void test_a_classic_dlc_of_9_to_15_is_rejected_before_any_copy(void)
{
    guarded_t ge;
    guarded_t gd;
    volatile uint32_t *e;
    oamr_fdcan_rx_frame_t *f;
    uint32_t dlc;

    e = (volatile uint32_t *)(void *)guarded_alloc(&ge, ELEMENT_WORDS * 4u);
    f = (oamr_fdcan_rx_frame_t *)(void *)guarded_alloc(&gd, sizeof(*f)); /* the destination ends at the guard page too */
    CHECK(e != NULL && f != NULL);
    for (dlc = 9u; dlc <= 15u; ++dlc) {
        fill(e, 0x581u, dlc, false);
        CHECK(oamr_fdcan_rx_decode(e, ELEMENT_WORDS, f) == OAMR_FDCAN_RX_REJECT_LENGTH);
        CHECK(f->id == 0x581u && f->dlc == dlc); /* the header is reported, no payload byte */
        CHECK(f->data[0] == 0u && f->data[7] == 0u);
    }
    guarded_free(&ge);
    guarded_free(&gd);
}

static void test_an_fd_frame_is_rejected_by_its_format(void)
{
    guarded_t g;
    volatile uint32_t *e;
    oamr_fdcan_rx_frame_t f;
    uint32_t dlc;

    e = (volatile uint32_t *)(void *)guarded_alloc(&g, ELEMENT_WORDS * 4u);
    CHECK(e != NULL);
    for (dlc = 0u; dlc <= 15u; ++dlc) {
        fill(e, 0x100u, dlc, true);
        CHECK(oamr_fdcan_rx_decode(e, ELEMENT_WORDS, &f) == OAMR_FDCAN_RX_REJECT_FORMAT);
        CHECK(f.data[0] == 0u);
    }
    guarded_free(&g);
}

static void test_the_dlc_is_checked_against_the_configured_element(void)
{
    guarded_t g;
    volatile uint32_t *e;
    oamr_fdcan_rx_frame_t f;

    /* An element of three words (header and one data word) holds 4 data bytes: a DLC of 5 to 8 must not read the missing word (it would be the guard page). */
    element_words = 3u;
    e = (volatile uint32_t *)(void *)guarded_alloc(&g, 3u * 4u);
    CHECK(e != NULL);
    fill(e, 0x200u, 4u, false);
    CHECK(oamr_fdcan_rx_decode(e, 3u, &f) == OAMR_FDCAN_RX_OK && f.dlc == 4u && f.data[3] == 0x44u);
    fill(e, 0x200u, 5u, false);
    CHECK(oamr_fdcan_rx_decode(e, 3u, &f) == OAMR_FDCAN_RX_REJECT_LENGTH);
    fill(e, 0x200u, 8u, false);
    CHECK(oamr_fdcan_rx_decode(e, 3u, &f) == OAMR_FDCAN_RX_REJECT_LENGTH);
    guarded_free(&g);
    /* A header-only element has no data capacity. */
    element_words = 2u;
    e = (volatile uint32_t *)(void *)guarded_alloc(&g, 2u * 4u);
    CHECK(e != NULL);
    fill(e, 0x200u, 0u, false);
    CHECK(oamr_fdcan_rx_decode(e, 2u, &f) == OAMR_FDCAN_RX_OK && f.dlc == 0u);
    fill(e, 0x200u, 1u, false);
    CHECK(oamr_fdcan_rx_decode(e, 2u, &f) == OAMR_FDCAN_RX_REJECT_LENGTH);
    guarded_free(&g);
    /* Less than the header is no element; a bigger element does not raise the 8-byte destination. */
    element_words = 4u; /* the fill writes four words; the element given to the decoder is 18 words (its data area is not read for these DLCs beyond 8) */
    e = (volatile uint32_t *)(void *)guarded_alloc(&g, 18u * 4u);
    CHECK(e != NULL);
    fill(e, 0x200u, 8u, false);
    CHECK(oamr_fdcan_rx_decode(e, 1u, &f) == OAMR_FDCAN_RX_REJECT_ARGS);
    CHECK(oamr_fdcan_rx_decode(e, 18u, &f) == OAMR_FDCAN_RX_OK && f.dlc == 8u);
    fill(e, 0x200u, 12u, false);
    CHECK(oamr_fdcan_rx_decode(e, 18u, &f) == OAMR_FDCAN_RX_REJECT_LENGTH);
    CHECK(oamr_fdcan_rx_decode(NULL, 4u, &f) == OAMR_FDCAN_RX_REJECT_ARGS);
    CHECK(oamr_fdcan_rx_decode(e, 4u, NULL) == OAMR_FDCAN_RX_REJECT_ARGS);
    guarded_free(&g);
    element_words = ELEMENT_WORDS;
}

/* The vendor HAL's copy (HAL_FDCAN_GetRxMessage: DLCtoBytes[DLC] bytes, no capacity bound), as a control: on the same guarded storage it faults. */
static void hal_style_copy(const volatile uint32_t *element, uint8_t *dest)
{
    static const uint8_t dlc_to_bytes[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};
    const uint32_t dlc = (element[1] >> 16) & 0xFu;
    const volatile uint8_t *p = (const volatile uint8_t *)(const volatile void *)(element + 2);
    uint32_t i;

    for (i = 0u; i < dlc_to_bytes[dlc]; ++i) {
        dest[i] = p[i];
    }
}

static void test_the_guarded_storage_would_catch_the_hal_style_copy(void)
{
    pid_t pid = fork();

    if (pid == 0) {
        guarded_t ge;
        guarded_t gd;
        volatile uint32_t *e = (volatile uint32_t *)(void *)guarded_alloc(&ge, ELEMENT_WORDS * 4u);
        uint8_t *dest = guarded_alloc(&gd, 8u);

        signal(SIGSEGV, SIG_DFL);
        signal(SIGBUS, SIG_DFL);
        fill(e, 0x581u, 15u, false);
        hal_style_copy(e, dest); /* must fault: 64 bytes out of an element of 16 and into 8 */
        _exit(0);                /* reached only when the guard did not work */
    }
    CHECK(pid > 0);
    {
        int status = 0;

        CHECK(waitpid(pid, &status, 0) == pid);
        CHECK(!(WIFEXITED(status) && WEXITSTATUS(status) == 0)); /* the control copy faulted: the guard works, so the passes above mean something */
    }
}

int main(void)
{
    page_size = sysconf(_SC_PAGESIZE);
    RUN(test_a_good_classic_element_is_decoded);
    RUN(test_a_classic_dlc_of_9_to_15_is_rejected_before_any_copy);
    RUN(test_an_fd_frame_is_rejected_by_its_format);
    RUN(test_the_dlc_is_checked_against_the_configured_element);
    RUN(test_the_guarded_storage_would_catch_the_hal_style_copy);
    return TEST_END();
}
