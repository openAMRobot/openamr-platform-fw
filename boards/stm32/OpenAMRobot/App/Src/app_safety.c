/* SPDX-License-Identifier: MIT */
/*
 * Board glue of the base safety path. Built only with -DOAMR_SAFETY_BASE=ON.
 *
 * LANE H DRAFT. Needs two human approvals, one of them Evans. Not to be
 * flashed on a robot before that approval.
 *
 * Ruling parameters live in app_safety_config() below, every one marked.
 * motion_enable is false unless the image is built with
 * -DOAMR_SAFETY_MOTION_ENABLE=ON; then the hooks are registered.
 */
#include "app_safety.h"

#include "app_drive_can.h"
#include "main.h"
#include "oamr/reset_cause.h"
#include "oamr/zlac_backend.h"

#include <string.h>

#if !defined(OAMR_SAFETY_BASE_BUILD)
#error "app_safety.c is built with -DOAMR_SAFETY_BASE=ON only"
#endif

/* IWDG1 timeout: about 4 control ticks of 20 ms. LSI 32 kHz, prescaler /32
 * (PR = 3) gives 1 ms per count; reload 80 = 80 ms. PROPOSED, TODO(Evans). */
#define APP_SAFETY_IWDG_PR 3U
#define APP_SAFETY_IWDG_RELOAD 80U

static oamr_base_safety_t safety;
static oamr_drive_safety_hooks_t hooks;
static bool initialised;

static void app_safety_config(oamr_base_safety_cfg_t *cfg)
{
    /* Every value is a ruling parameter. PROPOSED values, see
     * docs/safety/base-safety-path.md section 4. */
    oamr_base_safety_proposed_config(cfg);
#if defined(OAMR_SAFETY_MOTION_ENABLE_BUILD)
    cfg->motion_enable = true;
#else
    cfg->motion_enable = false;
#endif
}

static bool sdo_free(void *ctx)
{
    return oamr_zlac_backend_sdo_idle((const oamr_zlac_backend_t *)ctx);
}

static void sdo_hold(void *ctx, bool hold)
{
    oamr_zlac_backend_sdo_hold((oamr_zlac_backend_t *)ctx, hold);
}

/* Raw RCC->RSR as captured before the flags were cleared. The diagnostics
 * module captures it in main.c; the morning merge replaces this weak
 * default with a one-line accessor (PR_BODY.md). The default reads RSR now
 * (already cleared on this board), which decodes to POWER_ON: the cause with
 * the most conservative boot (row B1, all latches at boot values). */
__attribute__((weak)) uint32_t app_safety_reset_flags(void)
{
    return RCC->RSR;
}

static uint8_t boot_cause(void)
{
    const oamr_reset_flag_definitions_t definitions = {
        .power_on = RCC_RSR_PORRSTF,
        .pin = RCC_RSR_PINRSTF,
        .software = RCC_RSR_SFTRSTF,
        .iwdg = RCC_RSR_IWDG1RSTF,
        .wwdg = RCC_RSR_WWDG1RSTF,
        .low_power = RCC_RSR_LPWRRSTF,
        .bor = RCC_RSR_BORRSTF,
        .other = RCC_RSR_CPURSTF | RCC_RSR_D1RSTF | RCC_RSR_D2RSTF};
    oamr_reset_cause_t cause;
    if (oamr_reset_cause_decode(app_safety_reset_flags(), &definitions, &cause) != OAMR_STATUS_OK) {
        return OAMR_SM_CAUSE_POWER_ON;
    }
    if ((cause.causes & (OAMR_RESET_CAUSE_IWDG | OAMR_RESET_CAUSE_WWDG)) != 0U) {
        return OAMR_SM_CAUSE_WATCHDOG;
    }
    if ((cause.causes & OAMR_RESET_CAUSE_SOFTWARE) != 0U && (cause.causes & OAMR_RESET_CAUSE_POWER_ON) == 0U) {
        return OAMR_SM_CAUSE_SOFTWARE;
    }
    return OAMR_SM_CAUSE_POWER_ON;
}

static void iwdg_start(void)
{
    IWDG1->KR = 0xCCCCU; /* start */
    IWDG1->KR = 0x5555U; /* unlock PR and RLR */
    IWDG1->PR = APP_SAFETY_IWDG_PR;
    IWDG1->RLR = APP_SAFETY_IWDG_RELOAD;
    while (IWDG1->SR != 0U) {
    }
    IWDG1->KR = 0xAAAAU;
}

__attribute__((weak)) void app_safety_read_inputs(oamr_base_safety_inputs_t *in)
{
    /* No board read on this branch: every input invalid, motion denied. */
    (void)memset(in, 0, sizeof(*in));
}

const oamr_drive_safety_hooks_t *app_safety_init(oamr_zlac_backend_t *backend, uint64_t now_us)
{
    oamr_base_safety_cfg_t cfg;
    (void)now_us;
    app_safety_config(&cfg);
    (void)oamr_base_safety_init(&safety, &cfg, app_drive_can_send, NULL, sdo_free, sdo_hold, backend,
                                boot_cause());
    initialised = true;
#if defined(OAMR_SAFETY_IWDG_BUILD)
    iwdg_start();
#else
    (void)iwdg_start;
#endif
    return oamr_base_safety_hooks(&safety, &hooks);
}

bool app_safety_on_frame(const oamr_co_frame_t *frame, uint64_t now_us)
{
    return initialised && oamr_base_safety_on_frame(&safety, frame, now_us);
}

void app_safety_tick(uint64_t now_us)
{
    oamr_base_safety_inputs_t in;
    if (!initialised) {
        return;
    }
    app_safety_read_inputs(&in);
    oamr_base_safety_tick(&safety, &in, now_us);
}

void app_safety_tick_complete(void)
{
#if defined(OAMR_SAFETY_IWDG_BUILD)
    IWDG1->KR = 0xAAAAU; /* fed only here, after a complete control tick */
#endif
}

const oamr_base_safety_t *app_safety_state(void)
{
    return initialised ? &safety : NULL;
}
