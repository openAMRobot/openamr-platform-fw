/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "oamr/reset_cause.h"
#include "stm32h7_reset_flags.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

typedef struct {
    uint32_t flags;
    unsigned int reads;
} fake_rcc_t;

static uint32_t fake_read(void *ctx)
{
    fake_rcc_t *rcc = ctx;
    uint32_t value = rcc->flags;

    rcc->reads++;
    rcc->flags = 0u;
    return value;
}

static void test_record_captures_once(void)
{
    fake_rcc_t rcc = {OAMR_STM32H7_RSR_IWDG1RSTF | OAMR_STM32H7_RSR_PINRSTF, 0u};
    oamr_reset_source_t source = {fake_read, oamr_stm32h7_decode_rsr, &rcc};
    oamr_reset_record_t record;

    memset(&record, 0, sizeof(record));
    CHECK(!record.valid);
    CHECK(oamr_reset_record_capture(&record, &source));
    CHECK(record.valid);
    CHECK(record.cause == OAMR_RESET_WATCHDOG);
    CHECK(record.raw_flags == (OAMR_STM32H7_RSR_IWDG1RSTF | OAMR_STM32H7_RSR_PINRSTF));
    CHECK(rcc.reads == 1u);
    /* A second capture must not read the (now cleared) flags and overwrite the cause. */
    CHECK(!oamr_reset_record_capture(&record, &source));
    CHECK(rcc.reads == 1u);
    CHECK(record.cause == OAMR_RESET_WATCHDOG);
}

static void test_record_rejects_bad_arguments(void)
{
    fake_rcc_t rcc = {OAMR_STM32H7_RSR_PINRSTF, 0u};
    oamr_reset_source_t source = {fake_read, oamr_stm32h7_decode_rsr, &rcc};
    oamr_reset_source_t no_read = {NULL, oamr_stm32h7_decode_rsr, &rcc};
    oamr_reset_source_t no_decode = {fake_read, NULL, &rcc};
    oamr_reset_record_t record;

    memset(&record, 0, sizeof(record));
    CHECK(!oamr_reset_record_capture(NULL, &source));
    CHECK(!oamr_reset_record_capture(&record, NULL));
    CHECK(!oamr_reset_record_capture(&record, &no_read));
    CHECK(!oamr_reset_record_capture(&record, &no_decode));
    CHECK(rcc.reads == 0u);
    CHECK(!record.valid);
}

static void test_stm32h7_decode(void)
{
    const uint32_t pin = OAMR_STM32H7_RSR_PINRSTF;

    /* RM0468 Table 52 rows. A power-on reset sets POR, PIN and BOR (and the domain flags). */
    CHECK(oamr_stm32h7_decode_rsr(0x00FA0000u) == OAMR_RESET_POWER_ON); /* RCC_RSR reset value, Table 61 */
    CHECK(oamr_stm32h7_decode_rsr(OAMR_STM32H7_RSR_PORRSTF | OAMR_STM32H7_RSR_PINRSTF |
                                  OAMR_STM32H7_RSR_BORRSTF) == OAMR_RESET_POWER_ON);
    CHECK(oamr_stm32h7_decode_rsr(pin) == OAMR_RESET_PIN);
    CHECK(oamr_stm32h7_decode_rsr(pin | OAMR_STM32H7_RSR_CPURSTF) == OAMR_RESET_PIN);
    CHECK(oamr_stm32h7_decode_rsr(pin | OAMR_STM32H7_RSR_BORRSTF) == OAMR_RESET_BROWN_OUT);
    CHECK(oamr_stm32h7_decode_rsr(pin | OAMR_STM32H7_RSR_SFTRSTF) == OAMR_RESET_SOFTWARE);
    CHECK(oamr_stm32h7_decode_rsr(pin | OAMR_STM32H7_RSR_IWDG1RSTF) == OAMR_RESET_WATCHDOG);
    CHECK(oamr_stm32h7_decode_rsr(pin | OAMR_STM32H7_RSR_WWDG1RSTF) == OAMR_RESET_WINDOW_WATCHDOG);
    CHECK(oamr_stm32h7_decode_rsr(pin | OAMR_STM32H7_RSR_LPWRRSTF) == OAMR_RESET_LOW_POWER);
    CHECK(oamr_stm32h7_decode_rsr(0u) == OAMR_RESET_UNKNOWN);
    CHECK(oamr_stm32h7_decode_rsr(OAMR_STM32H7_RSR_RMVF) == OAMR_RESET_UNKNOWN);
    /* Uncleared older flags: the most specific cause wins. */
    CHECK(oamr_stm32h7_decode_rsr(0xFFFFFFFFu) == OAMR_RESET_WATCHDOG);
    CHECK(oamr_stm32h7_decode_rsr(OAMR_STM32H7_RSR_SFTRSTF | OAMR_STM32H7_RSR_PORRSTF) ==
          OAMR_RESET_SOFTWARE);
    CHECK(oamr_stm32h7_decode_rsr(OAMR_STM32H7_RSR_WWDG1RSTF | OAMR_STM32H7_RSR_SFTRSTF) ==
          OAMR_RESET_WINDOW_WATCHDOG);
}

static void test_names_and_unplanned(void)
{
    CHECK(strcmp(oamr_reset_cause_name(OAMR_RESET_WATCHDOG), "watchdog") == 0);
    CHECK(strcmp(oamr_reset_cause_name(OAMR_RESET_POWER_ON), "power-on") == 0);
    CHECK(strcmp(oamr_reset_cause_name(OAMR_RESET_PIN), "pin") == 0);
    CHECK(strcmp(oamr_reset_cause_name(OAMR_RESET_UNKNOWN), "unknown") == 0);
    CHECK(strcmp(oamr_reset_cause_name((oamr_reset_cause_t)99), "unknown") == 0);
    CHECK(oamr_reset_cause_is_unplanned(OAMR_RESET_WATCHDOG));
    CHECK(oamr_reset_cause_is_unplanned(OAMR_RESET_WINDOW_WATCHDOG));
    CHECK(oamr_reset_cause_is_unplanned(OAMR_RESET_BROWN_OUT));
    CHECK(oamr_reset_cause_is_unplanned(OAMR_RESET_LOW_POWER));
    CHECK(!oamr_reset_cause_is_unplanned(OAMR_RESET_POWER_ON));
    CHECK(!oamr_reset_cause_is_unplanned(OAMR_RESET_PIN));
    CHECK(!oamr_reset_cause_is_unplanned(OAMR_RESET_SOFTWARE));
    CHECK(!oamr_reset_cause_is_unplanned(OAMR_RESET_UNKNOWN));
}

int main(void)
{
    RUN(test_record_captures_once);
    RUN(test_record_rejects_bad_arguments);
    RUN(test_stm32h7_decode);
    RUN(test_names_and_unplanned);
    return TEST_END();
}
