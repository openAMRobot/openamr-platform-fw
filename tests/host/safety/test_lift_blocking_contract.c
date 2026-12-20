/* SPDX-License-Identifier: MIT */
/*
 * Source contract of the blocking set (lane H): the text that says which causes block the lift permit cannot name as EXCLUDED a cause that has a bit, and cannot leave a bit out of the
 * list. Class: a description of the set that is not derived from the set (finding of the round-5 closing check: after the eighth cause, the header still said "NOT in the set: the host
 * heartbeat"). The test reads the real header (oamr/lift_blocking.h) and section 11 of the design document, and compares them with the bits that the compiler sees.
 */
#include "test_harness.h"

#include "oamr/lift_blocking.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef LIFT_BLOCKING_HEADER
#error "LIFT_BLOCKING_HEADER (the path of oamr/lift_blocking.h) is defined by the CMake project"
#endif
#ifndef LIFT_PERMIT_DOC
#error "LIFT_PERMIT_DOC (the path of docs/safety/h723-lift-permit.md) is defined by the CMake project"
#endif

typedef struct {
    const char *name;        /* the suffix of OAMR_LIFT_BLOCK_<name> */
    uint32_t bit;
    const char *words[4];    /* how prose names this cause (lower case); NULL ends the list */
} cause_t;

/* One entry per bit. A new bit without an entry here fails test_every_bit_of_the_header_has_an_entry. */
static const cause_t causes[] = {
    {"DRIVE_RECORD", OAMR_LIFT_BLOCK_DRIVE_RECORD, {"drive record", "drive path's own fault", NULL, NULL}},
    {"Y32", OAMR_LIFT_BLOCK_Y32, {"y32", "safety chain contacts", NULL, NULL}},
    {"LIFT_BUS_OFF", OAMR_LIFT_BLOCK_LIFT_BUS_OFF, {"bus-off", "bus off", NULL, NULL}},
    {"FW6", OAMR_LIFT_BLOCK_FW6, {"fw-6", "battery inhibit", NULL, NULL}},
    {"SUPERVISOR", OAMR_LIFT_BLOCK_SUPERVISOR, {"fault latch", "fault reset", NULL, NULL}},
    {"DRIVE_FAULT", OAMR_LIFT_BLOCK_DRIVE_FAULT, {"drive fault", NULL, NULL, NULL}},
    {"MOTION_VIEW", OAMR_LIFT_BLOCK_MOTION_VIEW, {"motion view", "supervisor's view", NULL, NULL}},
    {"HOST", OAMR_LIFT_BLOCK_HOST, {"host heartbeat", "live host", "host is not alive", NULL}},
};
#define N_CAUSES (sizeof(causes) / sizeof(causes[0]))

static char *slurp_lower(const char *path, int strip_emphasis)
{
    FILE *f = fopen(path, "rb");
    long n;
    char *buf;
    size_t i;

    if (f == NULL) {
        return NULL;
    }
    (void)fseek(f, 0, SEEK_END);
    n = ftell(f);
    (void)fseek(f, 0, SEEK_SET);
    buf = (char *)malloc((size_t)n + 1u);
    if (buf == NULL || fread(buf, 1u, (size_t)n, f) != (size_t)n) {
        (void)fclose(f);
        free(buf);
        return NULL;
    }
    (void)fclose(f);
    buf[n] = '\0';
    for (i = 0u; i < (size_t)n; i++) {
        buf[i] = (char)tolower((unsigned char)buf[i]);
        if (buf[i] == '*' && strip_emphasis) {
            buf[i] = ' '; /* markdown emphasis does not hide a word */
        }
    }
    return buf;
}

static unsigned count_substr(const char *hay, const char *needle)
{
    unsigned n = 0u;
    const char *p = hay;

    while ((p = strstr(p, needle)) != NULL) {
        n++;
        p += strlen(needle);
    }
    return n;
}

/* The text of [from, to) of a buffer as a new string. */
static char *slice(const char *s, const char *to)
{
    size_t n = (size_t)(to - s);
    char *r = (char *)malloc(n + 1u);

    if (r != NULL) {
        (void)memcpy(r, s, n);
        r[n] = '\0';
    }
    return r;
}

static int names_a_cause(const char *text, const cause_t *c, const char **which)
{
    unsigned w;

    for (w = 0u; w < 4u && c->words[w] != NULL; w++) {
        if (strstr(text, c->words[w]) != NULL) {
            *which = c->words[w];
            return 1;
        }
    }
    return 0;
}

static void test_every_bit_of_the_header_has_an_entry(void)
{
    char *text = slurp_lower(LIFT_BLOCKING_HEADER, 0);
    unsigned i;
    uint32_t all = 0u;

    CHECK(text != NULL);
    if (text == NULL) {
        return;
    }
    CHECK(count_substr(text, "#define oamr_lift_block_") == N_CAUSES); /* a new #define needs an entry in the table of this test */
    for (i = 0u; i < N_CAUSES; i++) {
        CHECK(causes[i].bit != 0u && (causes[i].bit & (causes[i].bit - 1u)) == 0u); /* one bit each */
        CHECK((all & causes[i].bit) == 0u);
        all |= causes[i].bit;
    }
    CHECK(all == 0xFFu); /* the eight causes are the eight bits */
    free(text);
}

static void test_the_header_lists_every_cause_as_in_the_set(void)
{
    char *text = slurp_lower(LIFT_BLOCKING_HEADER, 0);
    const char *excl;
    unsigned i;

    CHECK(text != NULL);
    if (text == NULL) {
        return;
    }
    excl = strstr(text, "not in the set");
    CHECK(excl != NULL);
    for (i = 0u; excl != NULL && i < N_CAUSES; i++) {
        char key[40];
        char *low = slice(text, excl);
        char *p;
        size_t k;

        (void)snprintf(key, sizeof(key), " *   %s ", causes[i].name);
        for (k = 0u; key[k] != '\0'; k++) {
            key[k] = (char)tolower((unsigned char)key[k]);
        }
        p = strstr(low, key);
        if (p == NULL) {
            (void)printf("   the cause %s has no line in the set list of the header\n", causes[i].name);
        }
        CHECK(p != NULL);
        free(low);
    }
    free(text);
}

static void test_the_exclusion_list_of_the_header_names_no_cause_that_has_a_bit(void)
{
    char *text = slurp_lower(LIFT_BLOCKING_HEADER, 0);
    const char *excl;
    const char *end;
    char *list;
    unsigned i;

    CHECK(text != NULL);
    if (text == NULL) {
        return;
    }
    excl = strstr(text, "not in the set");
    end = excl != NULL ? strstr(excl, "*/") : NULL;
    CHECK(excl != NULL && end != NULL);
    if (excl == NULL || end == NULL) {
        free(text);
        return;
    }
    list = slice(excl, end);
    for (i = 0u; i < N_CAUSES; i++) {
        const char *which = NULL;
        int named = names_a_cause(list, &causes[i], &which);

        if (named) {
            (void)printf("   the exclusion list of lift_blocking.h names \"%s\", which is the cause %s (bit 0x%02X)\n", which, causes[i].name, (unsigned)causes[i].bit);
        }
        CHECK(!named);
    }
    free(list);
    free(text);
}

static void test_the_design_document_lists_every_bit_and_excludes_none(void)
{
    char *text = slurp_lower(LIFT_PERMIT_DOC, 1);
    const char *sec;
    const char *notin;
    const char *readit;
    unsigned i;

    CHECK(text != NULL);
    if (text == NULL) {
        return;
    }
    sec = strstr(text, "## 11. which base faults");
    notin = sec != NULL ? strstr(sec, "not in the set, on purpose") : NULL;
    readit = notin != NULL ? strstr(notin, "how to read it") : NULL;
    CHECK(sec != NULL && notin != NULL && readit != NULL);
    if (sec == NULL || notin == NULL || readit == NULL) {
        free(text);
        return;
    }
    for (i = 0u; i < N_CAUSES; i++) {
        char row[64];
        char *table = slice(sec, notin);
        char *rows;
        const char *p;
        const char *eol;
        char *first = NULL;
        size_t k;

        (void)snprintf(row, sizeof(row), "| 0x%02x %s |", (unsigned)causes[i].bit, causes[i].name);
        for (k = 0u; row[k] != '\0'; k++) {
            row[k] = (char)tolower((unsigned char)row[k]);
        }
        if (strstr(table, row) == NULL) {
            (void)printf("   section 11 has no row \"%s\"\n", row);
        }
        CHECK(strstr(table, row) != NULL);
        free(table);

        /* the first column of every row of the exclusion table: the candidate */
        rows = slice(notin, readit);
        for (p = strstr(rows, "\n| "); p != NULL; p = strstr(p + 1, "\n| ")) {
            const char *bar;

            p += 3;
            bar = strstr(p, " |");
            eol = strchr(p, '\n');
            if (bar == NULL || (eol != NULL && bar > eol)) {
                continue;
            }
            first = slice(p, bar);
            if (first != NULL) {
                const char *which = NULL;
                int named = names_a_cause(first, &causes[i], &which);

                if (named) {
                    (void)printf("   section 11 excludes \"%s\", which is the cause %s\n", first, causes[i].name);
                }
                CHECK(!named);
                free(first);
            }
        }
        free(rows);
    }
    free(text);
}

int main(void)
{
    RUN(test_every_bit_of_the_header_has_an_entry);
    RUN(test_the_header_lists_every_cause_as_in_the_set);
    RUN(test_the_exclusion_list_of_the_header_names_no_cause_that_has_a_bit);
    RUN(test_the_design_document_lists_every_bit_and_excludes_none);
    return TEST_END();
}
