/* SPDX-License-Identifier: MIT */
#include "stm32h7_reset_flags.h"

oamr_reset_cause_t oamr_stm32h7_decode_rsr(uint32_t rsr)
{
    if ((rsr & OAMR_STM32H7_RSR_IWDG1RSTF) != 0u) {
        return OAMR_RESET_WATCHDOG;
    }
    if ((rsr & OAMR_STM32H7_RSR_WWDG1RSTF) != 0u) {
        return OAMR_RESET_WINDOW_WATCHDOG;
    }
    if ((rsr & OAMR_STM32H7_RSR_LPWRRSTF) != 0u) {
        return OAMR_RESET_LOW_POWER;
    }
    if ((rsr & OAMR_STM32H7_RSR_SFTRSTF) != 0u) {
        return OAMR_RESET_SOFTWARE;
    }
    if ((rsr & OAMR_STM32H7_RSR_PORRSTF) != 0u) {
        return OAMR_RESET_POWER_ON;
    }
    if ((rsr & OAMR_STM32H7_RSR_BORRSTF) != 0u) {
        return OAMR_RESET_BROWN_OUT;
    }
    if ((rsr & OAMR_STM32H7_RSR_PINRSTF) != 0u) {
        return OAMR_RESET_PIN;
    }
    return OAMR_RESET_UNKNOWN;
}
