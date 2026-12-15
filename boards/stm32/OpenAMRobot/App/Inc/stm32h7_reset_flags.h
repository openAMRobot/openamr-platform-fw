/* SPDX-License-Identifier: MIT */
#ifndef OAMR_STM32H7_RESET_FLAGS_H
#define OAMR_STM32H7_RESET_FLAGS_H

#include "oamr/reset_cause.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * RCC_RSR (offset 0x0D0) bit positions, RM0468 Rev 3 section 8.7.38
 * (pages 430-431). The flags are cumulative until RMVF is written and
 * RCC_RSR is reset by power-on reset only, so the boot code must read it once
 * and then set RMVF.
 */
#define OAMR_STM32H7_RSR_RMVF (UINT32_C(1) << 16)
#define OAMR_STM32H7_RSR_CPURSTF (UINT32_C(1) << 17)
#define OAMR_STM32H7_RSR_D1RSTF (UINT32_C(1) << 19)
#define OAMR_STM32H7_RSR_D2RSTF (UINT32_C(1) << 20)
#define OAMR_STM32H7_RSR_BORRSTF (UINT32_C(1) << 21)
#define OAMR_STM32H7_RSR_PINRSTF (UINT32_C(1) << 22)
#define OAMR_STM32H7_RSR_PORRSTF (UINT32_C(1) << 23)
#define OAMR_STM32H7_RSR_SFTRSTF (UINT32_C(1) << 24)
#define OAMR_STM32H7_RSR_IWDG1RSTF (UINT32_C(1) << 26)
#define OAMR_STM32H7_RSR_WWDG1RSTF (UINT32_C(1) << 28)
#define OAMR_STM32H7_RSR_LPWRRSTF (UINT32_C(1) << 30)

/*
 * One cause from the RCC_RSR flags. Several flags are set together by design
 * (RM0468 Table 52: an IWDG1 timeout also sets PINRSTF, a power-on reset also
 * sets PINRSTF and BORRSTF), so the most specific cause wins:
 * IWDG1 > WWDG1 > low-power security > software > power-on > brown-out > pin.
 * A value with none of those flags decodes to OAMR_RESET_UNKNOWN.
 */
oamr_reset_cause_t oamr_stm32h7_decode_rsr(uint32_t rsr);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_STM32H7_RESET_FLAGS_H */
