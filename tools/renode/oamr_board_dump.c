/* SPDX-License-Identifier: MIT */
/*
 * Prints the board numbers that the Renode boot tests need, from the same headers the firmware is built from
 * (Config/oamr_clock_config.h, oamr_board_config.h, oamr_board_pins.h), one "key=value" per line. Host tool,
 * built and run by tools/renode/gen_board_vars.py; not part of the firmware image.
 */
#include "oamr_board_config.h"
#include "oamr_board_pins.h"

#include <stdio.h>

int main(void)
{
    (void)printf("hse_source=%s\n", OAMR_HSE_SOURCE_LABEL);
    (void)printf("hse_hz=%lu\n", (unsigned long)OAMR_HSE_HZ);
    (void)printf("hse_bypass=%lu\n", (unsigned long)OAMR_HSE_BYPASS);
    (void)printf("pll1=%lu,%lu,%lu,%lu,%lu,%lu\n", (unsigned long)OAMR_PLL1_DIVM, (unsigned long)OAMR_PLL1_DIVN,
                 (unsigned long)OAMR_PLL1_DIVP, (unsigned long)OAMR_PLL1_DIVQ, (unsigned long)OAMR_PLL1_DIVR,
                 (unsigned long)OAMR_PLL1_FRACN);
    (void)printf("pll1_vci_hz=%lu\n", (unsigned long)OAMR_PLL1_VCI_HZ);
    (void)printf("sysclk_actual_hz=%lu\n", (unsigned long)OAMR_SYSCLK_ACTUAL_HZ);
    (void)printf("sysclk_hz=%lu\n", (unsigned long)OAMR_SYSCLK_HZ);
    (void)printf("hclk_hz=%lu\n", (unsigned long)OAMR_HCLK_HZ);
    (void)printf("fdcan_kernel_hz=%lu\n", (unsigned long)OAMR_FDCAN_KERNEL_HZ);
    (void)printf("tim13_tick_hz=%lu\n", (unsigned long)OAMR_TIM13_TICK_HZ);
    (void)printf("iwdg_pr_code=%lu\n", (unsigned long)OAMR_IWDG_PR_CODE);
    (void)printf("iwdg_prescaler_div=%lu\n", (unsigned long)OAMR_IWDG_PRESCALER_DIV);
    (void)printf("iwdg_run_reload=%lu\n", (unsigned long)OAMR_IWDG_RUN_RELOAD);
    (void)printf("iwdg_boot_reload=%lu\n", (unsigned long)OAMR_IWDG_BOOT_RELOAD);
    (void)printf("iwdg_run_timeout_ms=%lu\n", (unsigned long)OAMR_IWDG_RUN_TIMEOUT_MS);
    (void)printf("iwdg_boot_timeout_ms=%lu\n", (unsigned long)OAMR_IWDG_BOOT_TIMEOUT_MS);
    (void)printf("lsi_nominal_hz=%lu\n", (unsigned long)OAMR_LSI_NOMINAL_HZ);
    (void)printf("stop_stable_us=%lu\n", (unsigned long)OAMR_STOP_INPUT_STABLE_US);
    (void)printf("reset_stable_us=%lu\n", (unsigned long)OAMR_RESET_INPUT_STABLE_US);
    (void)printf("stall_budget_ms=%lu\n", (unsigned long)OAMR_MAIN_LOOP_STALL_BUDGET_MS);
    (void)printf("contact_sense=stop1:%s,stop2:%s,reset:%s\n",
                 OAMR_STOP_CH1_CONTACT_SENSE == OAMR_CONTACT_SENSE_NC ? "NC" : "NO",
                 OAMR_STOP_CH2_CONTACT_SENSE == OAMR_CONTACT_SENSE_NC ? "NC" : "NO",
                 OAMR_RESET_CONTACT_SENSE == OAMR_CONTACT_SENSE_NC ? "NC" : "NO");
#define OAMR_X_OUT(name, port, pin, inactive, pull_down, sig) \
    (void)printf("output=%s,%c,%u,%u,%u\n", name, port, (unsigned)(pin), (unsigned)(inactive), (unsigned)(pull_down));
    OAMR_BOARD_OUTPUT_TABLE(OAMR_X_OUT)
#undef OAMR_X_OUT
#define OAMR_X_IN(name, port, pin, pull, exti, sig) \
    (void)printf("input=%s,%c,%u,%u,%u\n", name, port, (unsigned)(pin), (unsigned)(pull), (unsigned)(exti));
    OAMR_BOARD_INPUT_TABLE(OAMR_X_IN)
#undef OAMR_X_IN
    return 0;
}
