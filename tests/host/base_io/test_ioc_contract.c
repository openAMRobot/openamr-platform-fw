/* SPDX-License-Identifier: MIT */
/*
 * Contract between OpenAMRobot.ioc (CubeMX text) and the board config headers.
 * It reads the .ioc as text; no CubeMX is needed. A pin, a clock value, a bit
 * timing or a timer setting that changes on one side only fails here.
 */
#include "test_harness.h"

#include "oamr_board_config.h"
#include "oamr_board_pins.h"

#include <ctype.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef OAMR_IOC_PATH
#error "OAMR_IOC_PATH must name OpenAMRobot.ioc"
#endif
#ifndef OAMR_MAIN_C_PATH
#error "OAMR_MAIN_C_PATH must name the generated main.c"
#endif
#ifndef OAMR_HAL_RCC_C_PATH
#error "OAMR_HAL_RCC_C_PATH must name the vendored stm32h7xx_hal_rcc.c"
#endif
#ifndef OAMR_BOARD_DIR
#error "OAMR_BOARD_DIR must name boards/stm32/OpenAMRobot with a trailing slash"
#endif

/* The .ioc holds the default clock source only (the 25 MHz option is a CubeMX item). */
#if OAMR_HSE_SOURCE != OAMR_HSE_SOURCE_STLINK_MCO_8MHZ
#error "test_ioc_contract compares the .ioc with the default clock source; build it without OAMR_HSE_SOURCE"
#endif

typedef struct {
    char port;
    unsigned int pin;
    const char *signal;
} pin_expect_t;

#define OAMR_X_PIN(port, pin, signal) {port, pin, signal},
static const pin_expect_t expected_pins[] = {OAMR_BOARD_IOC_PIN_TABLE(OAMR_X_PIN)};
#undef OAMR_X_PIN

typedef struct {
    char port;
    unsigned int pin;
    char signal[64];
} ioc_pin_t;

static char *main_text;
static char *ioc_text;
static size_t ioc_size;
static ioc_pin_t ioc_pins[128];
static size_t ioc_pin_count;

static char *read_file(const char *path)
{
    FILE *f = fopen(path, "rb");
    char *text;
    size_t got;

    if (f == NULL) {
        return NULL;
    }
    text = malloc(1u << 20);
    if (text == NULL) {
        (void)fclose(f);
        return NULL;
    }
    got = fread(text, 1u, (1u << 20) - 1u, f);
    (void)fclose(f);
    if (got == 0u) {
        free(text);
        return NULL;
    }
    text[got] = '\0';
    return text;
}

static int load_ioc(void)
{
    main_text = read_file(OAMR_MAIN_C_PATH);
    if (main_text == NULL) {
        return 0;
    }
    FILE *f = fopen(OAMR_IOC_PATH, "rb");
    size_t got;

    if (f == NULL) {
        return 0;
    }
    ioc_text = malloc(1u << 20);
    if (ioc_text == NULL) {
        (void)fclose(f);
        return 0;
    }
    got = fread(ioc_text, 1u, (1u << 20) - 1u, f);
    (void)fclose(f);
    ioc_text[got] = '\0';
    ioc_size = got;
    return got > 0u;
}

/* Value of "key=" at the start of a line; copies into out (without the newline). */
static int ioc_get(const char *key, char *out, size_t out_size)
{
    size_t key_len = strlen(key);
    const char *line = ioc_text;

    while (line != NULL && *line != '\0') {
        const char *end = strchr(line, '\n');
        size_t len = end != NULL ? (size_t)(end - line) : strlen(line);

        if (len > 0u && line[len - 1u] == '\r') {
            len--;
        }
        if (len > key_len && strncmp(line, key, key_len) == 0 && line[key_len] == '=') {
            size_t vlen = len - key_len - 1u;

            if (vlen >= out_size) {
                vlen = out_size - 1u;
            }
            memcpy(out, line + key_len + 1u, vlen);
            out[vlen] = '\0';
            return 1;
        }
        line = end != NULL ? end + 1 : NULL;
    }
    out[0] = '\0';
    return 0;
}

static unsigned long ioc_num(const char *key)
{
    char v[64];

    if (!ioc_get(key, v, sizeof(v))) {
        return 0xFFFFFFFFul;
    }
    return strtoul(v, NULL, 10);
}

static int ioc_is(const char *key, const char *want)
{
    char v[96];

    return ioc_get(key, v, sizeof(v)) && strcmp(v, want) == 0;
}

static void parse_pins(void)
{
    const char *line = ioc_text;

    ioc_pin_count = 0u;
    while (line != NULL && *line != '\0') {
        const char *end = strchr(line, '\n');
        size_t len = end != NULL ? (size_t)(end - line) : strlen(line);
        const char *sig = NULL;
        size_t i;

        for (i = 0u; i + 8u <= len; i++) {
            if (strncmp(line + i, ".Signal=", 8u) == 0) {
                sig = line + i;
                break;
            }
        }
        if (sig != NULL && len > 3u && line[0] == 'P' && line[1] >= 'A' && line[1] <= 'K' &&
            isdigit((unsigned char)line[2]) != 0) {
            const char *num = line + 2;
            char *num_end = NULL;
            unsigned long pin = strtoul(num, &num_end, 10);
            size_t vlen = len - (size_t)(sig + 8 - line);

            if (num_end <= sig && ioc_pin_count < sizeof(ioc_pins) / sizeof(ioc_pins[0])) {
                if (vlen > 0u && sig[8 + vlen - 1u] == '\r') {
                    vlen--;
                }
                if (vlen >= sizeof(ioc_pins[0].signal)) {
                    vlen = sizeof(ioc_pins[0].signal) - 1u;
                }
                ioc_pins[ioc_pin_count].port = line[1];
                ioc_pins[ioc_pin_count].pin = (unsigned int)pin;
                memcpy(ioc_pins[ioc_pin_count].signal, sig + 8, vlen);
                ioc_pins[ioc_pin_count].signal[vlen] = '\0';
                ioc_pin_count++;
            }
        }
        line = end != NULL ? end + 1 : NULL;
    }
}

static const ioc_pin_t *find_ioc_pin(char port, unsigned int pin)
{
    size_t i;

    for (i = 0u; i < ioc_pin_count; i++) {
        if (ioc_pins[i].port == port && ioc_pins[i].pin == pin) {
            return &ioc_pins[i];
        }
    }
    return NULL;
}

static void test_ioc_loads(void)
{
    CHECK(ioc_size > 1000u);
    CHECK(ioc_is("Mcu.Name", "STM32H723ZGTx"));
    CHECK(ioc_is("Mcu.Package", "LQFP144"));
    CHECK(ioc_pin_count >= 40u);
}

static void test_every_pin_matches_in_both_directions(void)
{
    size_t i;
    unsigned int missing = 0u;
    unsigned int wrong = 0u;
    unsigned int extra = 0u;

    for (i = 0u; i < sizeof(expected_pins) / sizeof(expected_pins[0]); i++) {
        const ioc_pin_t *p = find_ioc_pin(expected_pins[i].port, expected_pins[i].pin);

        if (p == NULL) {
            (void)fprintf(stderr, "header pin P%c%u (%s) is not in the .ioc\n", expected_pins[i].port,
                          expected_pins[i].pin, expected_pins[i].signal);
            missing++;
        } else if (strcmp(p->signal, expected_pins[i].signal) != 0) {
            (void)fprintf(stderr, "P%c%u: header %s, .ioc %s\n", expected_pins[i].port,
                          expected_pins[i].pin, expected_pins[i].signal, p->signal);
            wrong++;
        }
    }
    for (i = 0u; i < ioc_pin_count; i++) {
        size_t j;
        int found = 0;

        for (j = 0u; j < sizeof(expected_pins) / sizeof(expected_pins[0]); j++) {
            if (expected_pins[j].port == ioc_pins[i].port && expected_pins[j].pin == ioc_pins[i].pin) {
                found = 1;
            }
        }
        if (!found) {
            (void)fprintf(stderr, ".ioc pin P%c%u (%s) is not in the header\n", ioc_pins[i].port,
                          ioc_pins[i].pin, ioc_pins[i].signal);
            extra++;
        }
    }
    CHECK(missing == 0u);
    CHECK(wrong == 0u);
    CHECK(extra == 0u);
    CHECK(sizeof(expected_pins) / sizeof(expected_pins[0]) == ioc_pin_count);
}

static void test_outputs_match_ioc_and_boot_level(void)
{
    struct out {
        const char *name;
        char port;
        unsigned int pin;
        unsigned int inactive;
        unsigned int pull_down;
        const char *signal;
    };
#define OAMR_X_OUT(name, port, pin, level, pull, sig) {name, port, pin, level, pull, sig},
    static const struct out outs[] = {OAMR_BOARD_OUTPUT_TABLE(OAMR_X_OUT)};
#undef OAMR_X_OUT
    size_t i;

    for (i = 0u; i < sizeof(outs) / sizeof(outs[0]); i++) {
        const ioc_pin_t *p = find_ioc_pin(outs[i].port, outs[i].pin);
        char key[32];
        char state[32];

        CHECK(p != NULL);
        if (p == NULL) {
            continue;
        }
        CHECK(strcmp(p->signal, outs[i].signal) == 0);
        if (strcmp(outs[i].signal, "GPIO_Output") == 0) {
            /* The internal pull-down in the .ioc matches the table: on for the reserved outputs PG0 and PG1, never otherwise. */
            (void)snprintf(key, sizeof(key), "P%c%u.GPIO_PuPd", outs[i].port, outs[i].pin);
            if (outs[i].pull_down == 1u) {
                CHECK(ioc_get(key, state, sizeof(state)) && strcmp(state, "GPIO_PULLDOWN") == 0);
            } else {
                CHECK(!ioc_get(key, state, sizeof(state)) || strcmp(state, "GPIO_PULLDOWN") != 0);
            }
            (void)snprintf(key, sizeof(key), "P%c%u.PinState", outs[i].port, outs[i].pin);
            if (outs[i].inactive == 1u) {
                /* An output that rests high must be generated high. */
                CHECK(ioc_get(key, state, sizeof(state)) && strcmp(state, "GPIO_PIN_SET") == 0);
            } else {
                /* CubeMX writes no PinState for the default low level; a stored HIGH would be wrong. */
                CHECK(!ioc_get(key, state, sizeof(state)) || strcmp(state, "GPIO_PIN_RESET") == 0);
            }
        }
    }
}

static void test_clock_tree_matches_header(void)
{
    CHECK(ioc_num("RCC.HSE_VALUE") == OAMR_HSE_HZ);
    CHECK(ioc_is("RCC.PLLSourceVirtual", "RCC_PLLSOURCE_HSE"));
    CHECK(ioc_num("RCC.DIVM1") == OAMR_PLL1_DIVM);
    CHECK(ioc_num("RCC.DIVN1") == OAMR_PLL1_DIVN);
    CHECK(ioc_num("RCC.DIVQ1") == OAMR_PLL1_DIVQ);
    CHECK(ioc_num("RCC.PLLFRACN") == OAMR_PLL1_FRACN);
    CHECK(ioc_num("RCC.VCOInput1Freq_Value") == OAMR_PLL1_VCI_HZ);
    CHECK(ioc_num("RCC.VCO1OutputFreq_Value") == OAMR_PLL1_VCO_HZ);
    CHECK(ioc_num("RCC.DIVP1Freq_Value") == OAMR_SYSCLK_HZ);
    /* Source of the HSE: bypass (an external clock) for the default option, which is the 8 MHz ST-LINK MCO. */
    CHECK(OAMR_HSE_BYPASS == 1u);
    CHECK(ioc_is("PH0-OSC_IN.Mode", "HSE-External-Clock-Source"));
    CHECK(ioc_is("PH0-OSC_IN.Signal", "RCC_OSC_IN"));
    CHECK(ioc_is("RCC.SYSCLKSource", "RCC_SYSCLKSOURCE_PLLCLK"));
    CHECK(ioc_num("RCC.SYSCLKFreq_VALUE") == OAMR_SYSCLK_HZ);
    CHECK(ioc_is("RCC.HPRE", "RCC_HCLK_DIV2"));
    CHECK(ioc_num("RCC.HCLKFreq_Value") == OAMR_HCLK_HZ);
    CHECK(ioc_is("RCC.D2PPRE1", "RCC_APB1_DIV2"));
    CHECK(ioc_num("RCC.APB1Freq_Value") == OAMR_PCLK1_HZ);
    CHECK(ioc_num("RCC.FDCANFreq_Value") == OAMR_FDCAN_KERNEL_HZ);
    CHECK(ioc_num("RCC.DIVQ1Freq_Value") == OAMR_FDCAN_KERNEL_HZ);
}

/* The fractional PLL setting of the 25 MHz source (RM0468 section 8.5.5, "PLL initialization phase"): FRACEN cleared,
 * FRACN1 written, FRACEN set, and only then PLL1ON. The vendored HAL does it in that order for the PLL1 block of
 * HAL_RCC_OscConfig; main.c hands it OAMR_PLL1_FRACN. A HAL update that changed the order would fail here. */
static void test_pll_fraction_sequence(void)
{
    char *rcc = read_file(OAMR_HAL_RCC_C_PATH);
    const char *on = NULL;
    const char *dis = NULL;
    const char *cfg = NULL;
    const char *en = NULL;
    const char *pll_on = NULL;

    CHECK(rcc != NULL);
    if (rcc == NULL) {
        return;
    }
    on = strstr(rcc, "(RCC_OscInitStruct->PLL.PLLState) == RCC_PLL_ON");
    CHECK(on != NULL);
    if (on != NULL) {
        dis = strstr(on, "__HAL_RCC_PLLFRACN_DISABLE();");
        cfg = dis != NULL ? strstr(dis, "__HAL_RCC_PLLFRACN_CONFIG(RCC_OscInitStruct->PLL.PLLFRACN);") : NULL;
        en = cfg != NULL ? strstr(cfg, "__HAL_RCC_PLLFRACN_ENABLE();") : NULL;
        pll_on = en != NULL ? strstr(en, "__HAL_RCC_PLL_ENABLE();") : NULL;
    }
    CHECK(dis != NULL && cfg != NULL && en != NULL && pll_on != NULL);
    if (dis != NULL && pll_on != NULL) {
        CHECK(dis < cfg && cfg < en && en < pll_on);
        CHECK((size_t)(pll_on - dis) < 1500u);
    }
    CHECK(strstr(main_text, "RCC_OscInitStruct.PLL.PLLFRACN = OAMR_PLL1_FRACN;") != NULL);
    free(rcc);
}

static void check_can(unsigned int bus, unsigned long prescaler, unsigned long seg1,
                      unsigned long seg2, unsigned long bitrate)
{
    char key[48];

    (void)snprintf(key, sizeof(key), "FDCAN%u.NominalPrescaler", bus);
    CHECK(ioc_num(key) == prescaler);
    (void)snprintf(key, sizeof(key), "FDCAN%u.NominalTimeSeg1", bus);
    CHECK(ioc_num(key) == seg1);
    (void)snprintf(key, sizeof(key), "FDCAN%u.NominalTimeSeg2", bus);
    CHECK(ioc_num(key) == seg2);
    (void)snprintf(key, sizeof(key), "FDCAN%u.CalculateBaudRateNominal", bus);
    CHECK(ioc_num(key) == bitrate);
}

static void test_can_matches_header(void)
{
    check_can(1u, OAMR_FDCAN1_PRESCALER, OAMR_FDCAN1_SEG1, OAMR_FDCAN1_SEG2, OAMR_FDCAN1_BITRATE_BPS);
    check_can(2u, OAMR_FDCAN2_PRESCALER, OAMR_FDCAN2_SEG1, OAMR_FDCAN2_SEG2, OAMR_FDCAN2_BITRATE_BPS);
    check_can(3u, OAMR_FDCAN3_PRESCALER, OAMR_FDCAN3_SEG1, OAMR_FDCAN3_SEG2, OAMR_FDCAN3_BITRATE_BPS);
    /* FDCAN1 (ZLAC), FDCAN2 (BMS) and FDCAN3 (lift) are on PD0/PD1, PB12/PB6 and PD12/PD13. */
    CHECK(strcmp(find_ioc_pin('D', 0u)->signal, "FDCAN1_RX") == 0);
    CHECK(strcmp(find_ioc_pin('B', 12u)->signal, "FDCAN2_RX") == 0);
    CHECK(strcmp(find_ioc_pin('D', 12u)->signal, "FDCAN3_RX") == 0);
}

static int main_c_has(const char *fmt, unsigned long value)
{
    char needle[96];

    (void)snprintf(needle, sizeof(needle), fmt, value);
    return strstr(main_text, needle) != NULL;
}

static void test_watchdog_matches_header_and_init(void)
{
    char ip[32];
    char v[96];
    unsigned int i;
    int found = 0;

    for (i = 0u; i < 64u; i++) {
        (void)snprintf(ip, sizeof(ip), "Mcu.IP%u", i);
        if (ioc_get(ip, v, sizeof(v)) && strcmp(v, "IWDG1") == 0) {
            found = 1;
        }
    }
    CHECK(found);
    CHECK(OAMR_IWDG_PRESCALER_DIV == 8u);
    CHECK(ioc_is("IWDG1.Prescaler", "IWDG_PRESCALER_8"));
    CHECK(OAMR_IWDG_RUN_TIMEOUT_MS == 100u);
    CHECK(ioc_num("IWDG1.Reload") == OAMR_IWDG_RUN_RELOAD);
    /* The generated init code carries the same numbers. */
    CHECK(main_c_has("hiwdg1.Init.Reload = %lu;", OAMR_IWDG_RUN_RELOAD));
    CHECK(main_c_has("hiwdg1.Init.Window = %lu;", 4095ul));
    CHECK(strstr(main_text, "hiwdg1.Init.Prescaler = IWDG_PRESCALER_8;") != NULL);
    /* The generated call stays in the sequence (the .ioc holds the run values); it returns at once because the
     * board code has already started the watchdog, see test_watchdog_starts_after_hal_init. */
    CHECK(strstr(main_text, "MX_IWDG1_Init();") != NULL);
    CHECK(strstr(main_text, "board_watchdog_configure_debug_halt();") != NULL);
    /* The generated IWDG call stays last in the sequence, after ADC1. */
    CHECK(strstr(main_text, "MX_UART5_Init();\n  MX_UART9_Init();\n  MX_ADC1_Init();\n  MX_IWDG1_Init();\n  /* USER CODE BEGIN 2 */") != NULL);
    {
        const char *after_iwdg = strstr(main_text, "MX_IWDG1_Init();\n  /* USER CODE BEGIN 2 */");

        CHECK(after_iwdg != NULL);
        /* No further MX_ init call follows it. */
        CHECK(after_iwdg == NULL || strstr(after_iwdg + 10, "MX_") == NULL || strstr(after_iwdg + 10, "MX_") > strstr(after_iwdg, "while (1)"));
    }
}

static char *read_board_file(const char *relative);
static unsigned int count_substr(const char *text, const char *needle);

static const char *find_after(const char *text, const char *needle, const char *from)
{
    const char *p;

    if (text == NULL || from == NULL) {
        return NULL;
    }
    p = strstr(from, needle);
    return p;
}

static void test_watchdog_starts_after_hal_init_and_switches_before_the_loop(void)
{
    const char *safe = strstr(main_text, "board_boot_safe_outputs();");
    const char *hal = strstr(main_text, "  HAL_Init();");
    const char *freeze = strstr(main_text, "  board_watchdog_configure_debug_halt();");
    const char *start = strstr(main_text, "board_watchdog_start_boot()");
    const char *clock = strstr(main_text, "  SystemClock_Config();\n");
    const char *gpio = strstr(main_text, "  MX_GPIO_Init();\n");
    const char *uart3 = strstr(main_text, "  MX_USART3_UART_Init();\n");
    const char *adc = strstr(main_text, "  MX_ADC1_Init();\n");
    const char *can1 = strstr(main_text, "  MX_FDCAN1_Init();\n");
    const char *loop_init = strstr(main_text, "  board_loop_init();");
    const char *to_run = strstr(main_text, "board_watchdog_switch_to_run()");
    const char *forever = strstr(main_text, "  /* Infinite loop */");
    const char *fn = strstr(main_text, "static void MX_IWDG1_Init(void)\n{");

    /* Started right after HAL_Init(), and after the boot safe output states, before every init that can hang. */
    CHECK(safe != NULL && hal != NULL && freeze != NULL && start != NULL && clock != NULL);
    CHECK(gpio != NULL && uart3 != NULL && adc != NULL && can1 != NULL);
    if (safe && hal && freeze && start && clock && gpio && uart3 && adc && can1) {
        CHECK(safe < hal);
        CHECK(hal < freeze && freeze < start);
        CHECK(start < clock);
        CHECK(clock < gpio && start < uart3 && start < adc && start < can1);
        /* It is started with the boot period and a failure to start is a reset, not a continue. */
        CHECK(strstr(start, "Error_Handler();") != NULL && strstr(start, "Error_Handler();") < clock);
    }
    /* Nothing refreshes it between the start and the end of init (the only refresh is in board_loop.c). */
    CHECK(count_substr(main_text, "board_watchdog_refresh(") == 0u);
    /* Switched to the run period after init, just before the main loop, and a failure is a reset. */
    CHECK(loop_init != NULL && to_run != NULL && forever != NULL);
    if (loop_init && to_run && forever) {
        CHECK(loop_init < to_run && to_run < forever);
        CHECK(strstr(to_run, "Error_Handler();") != NULL && strstr(to_run, "Error_Handler();") < forever);
    }
    /* The Debug build records the init time between the start and the switch (no-ops in Release). */
    {
        const char *m_start = strstr(main_text, "board_debug_mark_init_start();");
        const char *m_end = strstr(main_text, "board_debug_mark_init_end();");

        CHECK(m_start != NULL && m_end != NULL && start != NULL && to_run != NULL);
        if (m_start && m_end && start && to_run) {
            CHECK(start < m_start && m_start < clock);
            CHECK(loop_init < m_end && m_end < to_run);
        }
    }
    /* The generated function does nothing once the watchdog has been started; the guard is in USER CODE. */
    CHECK(fn != NULL);
    if (fn != NULL) {
        const char *guard = find_after(main_text, "if (board_watchdog_is_started())", fn);
        const char *end_uc = find_after(main_text, "/* USER CODE END IWDG1_Init 0 */", fn);
        const char *hal_init = find_after(main_text, "HAL_IWDG_Init(&hiwdg1)", fn);

        CHECK(guard != NULL && end_uc != NULL && hal_init != NULL);
        if (guard && end_uc && hal_init) {
            CHECK(strstr(fn, "/* USER CODE BEGIN IWDG1_Init 0 */") < guard);
            CHECK(guard < end_uc && end_uc < hal_init);
            CHECK(strstr(guard, "return;") != NULL && strstr(guard, "return;") < end_uc);
        }
    }
    /* The .ioc holds the RUN values (the boot values are in the config header only). */
    CHECK(ioc_num("IWDG1.Reload") == OAMR_IWDG_RUN_RELOAD);
    CHECK(ioc_num("IWDG1.Reload") != OAMR_IWDG_BOOT_RELOAD);
}

static void test_watchdog_key_sequence_and_bounded_wait(void)
{
    char *wd = read_board_file("App/Src/board_watchdog.c");
    const char *start;
    const char *run;
    const char *refresh;
    const char *wp;

    CHECK(wd != NULL);
    if (wd == NULL) {
        return;
    }
    /* The keys of RM0468 section 50.4.2. */
    CHECK(strstr(wd, "BOARD_IWDG_KEY_START UINT32_C(0xCCCC)") != NULL);
    CHECK(strstr(wd, "BOARD_IWDG_KEY_UNLOCK UINT32_C(0x5555)") != NULL);
    CHECK(strstr(wd, "BOARD_IWDG_KEY_RELOAD UINT32_C(0xAAAA)") != NULL);
    /* The update flags that are waited for are PVU, RVU and WVU, with a bounded wait. */
    CHECK(strstr(wd, "BOARD_IWDG_SR_UPDATE_FLAGS (IWDG_SR_PVU | IWDG_SR_RVU | IWDG_SR_WVU)") != NULL);
    wp = strstr(wd, "static bool board_watchdog_write_period(uint32_t reload)");
    CHECK(wp != NULL);
    if (wp != NULL) {
        const char *unlock = strstr(wp, "IWDG1->KR = BOARD_IWDG_KEY_UNLOCK;");
        const char *pr = strstr(wp, "IWDG1->PR = OAMR_IWDG_PR_CODE;");
        const char *rlr = strstr(wp, "IWDG1->RLR = reload;");
        const char *wait = strstr(wp, "while ((IWDG1->SR & BOARD_IWDG_SR_UPDATE_FLAGS) != 0U)");
        const char *bound = strstr(wp, "> OAMR_IWDG_UPDATE_WAIT_MAX_MS");

        CHECK(unlock && pr && rlr && wait && bound);
        if (unlock && pr && rlr && wait && bound) {
            CHECK(unlock < pr && pr < rlr && rlr < wait && wait < bound);
        }
    }
    /* Start: the start key, then the boot period, then the reload; the boot reload is not used elsewhere. */
    start = strstr(wd, "bool board_watchdog_start_boot(void)");
    run = strstr(wd, "bool board_watchdog_switch_to_run(void)");
    refresh = strstr(wd, "bool board_watchdog_refresh(void)");
    CHECK(start && run && refresh && start < run && run < refresh);
    if (start && run && refresh) {
        const char *k = strstr(start, "IWDG1->KR = BOARD_IWDG_KEY_START;");
        const char *w = strstr(start, "board_watchdog_write_period(OAMR_IWDG_BOOT_RELOAD)");
        const char *r = strstr(start, "IWDG1->KR = BOARD_IWDG_KEY_RELOAD;");

        CHECK(k && w && r && k < w && w < r && r < run);
        /* Switch: the run period is written, a failure returns before the reload, and only then the state is RUN. */
        w = strstr(run, "board_watchdog_write_period(OAMR_IWDG_RUN_RELOAD)");
        r = strstr(run, "IWDG1->KR = BOARD_IWDG_KEY_RELOAD;");
        CHECK(w && r && w < r && r < refresh);
        if (w && r) {
            const char *fail = strstr(w, "return false;");

            CHECK(fail != NULL && fail < r);
            CHECK(strstr(run, "state = WDG_RUN;") > r);
        }
        CHECK(strstr(run, "OAMR_IWDG_BOOT_RELOAD") == NULL);
        /* Refresh works only in the RUN period and not from an interrupt. */
        CHECK(strstr(refresh, "state != WDG_RUN") != NULL && strstr(refresh, "__get_IPSR() != 0U") != NULL);
    }
    free(wd);
}

static void test_reset_cause_log_and_debug_stall_hook(void)
{
    char *boot = read_board_file("App/Src/board_boot.c");
    char *dbg = read_board_file("App/Src/board_debug.c");
    char *dbgh = read_board_file("App/Inc/board_debug.h");
    char *loop = read_board_file("App/Src/board_loop.c");

    CHECK(boot != NULL && dbg != NULL && dbgh != NULL && loop != NULL);
    if (boot && dbg && dbgh && loop) {
        const char *cap = strstr(boot, "void board_boot_capture_reset_cause(void)");
        const char *magic = strstr(boot, "board_reset_log.magic = BOARD_RESET_LOG_MAGIC;");
        const char *begin = strstr(loop, "oamr_loop_gate_begin(&gate);");
        const char *poll = strstr(loop, "board_debug_poll();");
        const char *clk = strstr(loop, "board_clock_now_us(&now_us)");

        /* The reset cause is logged at boot, through oamr_reset_record_capture, into a variable a debugger reads. */
        CHECK(strstr(boot, "volatile board_reset_log_t board_reset_log;") != NULL);
        CHECK(cap != NULL && magic != NULL && cap < magic);
        CHECK(strstr(boot, "oamr_reset_record_capture(&reset_record, &source)") != NULL);
        CHECK(strstr(boot, "board_reset_log.name = oamr_reset_cause_name(reset_record.cause);") != NULL);
        /* The capture is the first thing in main(), before HAL_Init and so before the watchdog starts. */
        CHECK(strstr(main_text, "board_boot_capture_reset_cause();") != NULL);
        CHECK(strstr(main_text, "board_boot_capture_reset_cause();") < strstr(main_text, "  HAL_Init();"));
        /* The stall hook exists only in the Debug build: the whole body is inside #ifdef DEBUG, and in
         * Release the macro is nothing. */
        CHECK(strstr(dbg, "#ifdef DEBUG") != NULL);
        CHECK(strstr(dbg, "#ifdef DEBUG") < strstr(dbg, "board_debug_stall_request"));
        CHECK(strstr(dbg, "#else") != NULL && strstr(dbg, "#else") > strstr(dbg, "board_debug_poll(void)"));
        CHECK(strstr(dbgh, "#define board_debug_poll() ((void)0)") != NULL);
        CHECK(strstr(dbgh, "#define board_debug_mark_init_start() ((void)0)") != NULL);
        CHECK(strstr(dbgh, "#define board_debug_mark_init_end() ((void)0)") != NULL);
        CHECK(strstr(dbg, "board_debug_init_time_ms") != NULL && strstr(dbg, "board_debug_init_time_ms") > strstr(dbg, "#ifdef DEBUG"));
        CHECK(strstr(dbgh, "#ifdef DEBUG") != NULL && strstr(dbgh, "#ifdef DEBUG") < strstr(dbgh, "#define board_debug_poll()"));
        /* The hook runs at the start of a pass, before any check, so a stall also withholds the refresh. */
        CHECK(begin != NULL && poll != NULL && clk != NULL && begin < poll && poll < clk);
    }
    free(boot);
    free(dbg);
    free(dbgh);
    free(loop);
}

static char *read_board_file(const char *relative)
{
    char path[512];

    (void)snprintf(path, sizeof(path), "%s%s", OAMR_BOARD_DIR, relative);
    return read_file(path);
}

static unsigned int count_substr(const char *text, const char *needle)
{
    unsigned int n = 0u;
    const char *p = text;

    if (text == NULL) {
        return 0u;
    }
    while ((p = strstr(p, needle)) != NULL) {
        n++;
        p += strlen(needle);
    }
    return n;
}

static void test_watchdog_refresh_is_last_step_of_the_loop(void)
{
    static const char *const others[] = {
        "Core/Src/main.c", "Core/Src/stm32h7xx_it.c", "Core/Src/stm32h7xx_hal_msp.c", "App/Src/board_boot.c",
        "App/Src/board_clock.c", "App/Src/board_debug.c", "App/Src/board_io.c", "App/Src/board_sense.c",
        "App/Src/stm32h7_reset_flags.c",
    };
    char *loop = read_board_file("App/Src/board_loop.c");
    size_t i;

    CHECK(loop != NULL);
    if (loop == NULL) {
        return;
    }
    /* The refresh is called from exactly one place in the program and nowhere else but the wrapper. */
    CHECK(count_substr(loop, "board_watchdog_refresh(") == 1u);
    for (i = 0u; i < sizeof(others) / sizeof(others[0]); i++) {
        char *text = read_board_file(others[i]);

        CHECK(text != NULL);
        if (text != NULL) {
            CHECK(count_substr(text, "board_watchdog_refresh(") == 0u);
            free(text);
        }
    }
    {
        const char *refresh = strstr(loop, "board_watchdog_refresh(");
        const char *gate = strstr(loop, "oamr_loop_gate_may_refresh(");
        const char *clock = strstr(loop, "board_clock_now_us(");
        const char *sense = strstr(loop, "board_sense_sample(");
        const char *fresh = strstr(loop, "board_sense_fresh(");
        const char *report_sense = strstr(loop, "OAMR_LOOP_CHECK_SENSE, sense_ok");
        const char *poll = strstr(loop, "inputs_ok = board_io_poll(now_us);");
        const char *report_inputs = strstr(loop, "OAMR_LOOP_CHECK_INPUTS, inputs_ok");
        const char *reset = strstr(loop, "board_io_reset();");

        /* Y32: the debouncer is set up in the loop init, reset on a clock discontinuity, sampled in every pass with the
         * loop's own time after the clock check, and its result is reported before the gate. */
        CHECK(strstr(loop, "  board_io_init();") != NULL);
        CHECK(poll != NULL && report_inputs != NULL && reset != NULL && clock != NULL);
        if (poll != NULL && report_inputs != NULL && reset != NULL && clock != NULL && report_sense != NULL && gate != NULL) {
            CHECK(clock < reset && reset < poll && poll < report_inputs && report_inputs < gate);
        }

        CHECK(refresh != NULL && gate != NULL && clock != NULL && sense != NULL && fresh != NULL &&
              report_sense != NULL);
        if (refresh != NULL && gate != NULL && clock != NULL && sense != NULL && fresh != NULL &&
            report_sense != NULL) {
            /* Every check of the pass, and its report, comes before the gate, and the refresh is behind the gate. */
            CHECK(clock < sense && sense < fresh && fresh < report_sense);
            CHECK(report_sense < gate && gate < refresh);
        }
        /* After the refresh nothing else happens in the pass: only the closing braces remain. */
        if (refresh != NULL) {
            const char *rest = strchr(refresh, ';');

            CHECK(rest != NULL);
            if (rest != NULL) {
                rest++;
                while (*rest == ' ' || *rest == '\n' || *rest == '}') {
                    rest++;
                }
                CHECK(*rest == '\0');
            }
        }
    }
    /* main.c runs one pass per loop iteration and does nothing else in the loop. */
    CHECK(strstr(main_text, "    board_loop_pass();\n  }\n  /* USER CODE END 3 */") != NULL);
    free(loop);
}

/* The class behind finding H1 (independent firmware audit, 19 Dec round-4 spot-check): every path of the board code
 * that reports time as valid, or services the independent watchdog, goes through the proof of the clock. A path
 * that tested the status alone (oamr_tick_status_ok) would accept the start credit again. */
static void test_every_path_that_reports_time_valid_goes_through_the_proof(void)
{
    static const char *const sources[] = {
        "Core/Src/main.c", "Core/Src/stm32h7xx_it.c", "Core/Src/stm32h7xx_hal_msp.c", "App/Src/board_boot.c",
        "App/Src/board_clock.c", "App/Src/board_debug.c", "App/Src/board_io.c", "App/Src/board_sense.c",
        "App/Src/board_loop.c", "App/Src/board_watchdog.c", "App/Src/board_stdio.c", "App/Src/stm32h7_reset_flags.c",
    };
    char *loop = read_board_file("App/Src/board_loop.c");
    size_t i;
    unsigned int readers = 0u;

    CHECK(loop != NULL);
    for (i = 0u; i < sizeof(sources) / sizeof(sources[0]); i++) {
        char *text = read_board_file(sources[i]);

        CHECK(text != NULL);
        if (text == NULL) {
            continue;
        }
        /* The status alone is never a test of validity in board code. */
        CHECK(count_substr(text, "oamr_tick_status_ok(") == 0u);
        /* Time is read by the loop and by the clock module only, and judged by the loop only. */
        if (strstr(sources[i], "board_loop.c") == NULL && strstr(sources[i], "board_clock.c") == NULL) {
            CHECK(count_substr(text, "board_clock_now_us(") == 0u);
            CHECK(count_substr(text, "board_clock_usable(") == 0u);
            CHECK(count_substr(text, "board_clock_take_progress(") == 0u);
        } else {
            readers++;
        }
        free(text);
    }
    CHECK(readers == 2u);
    {
        /* The board files of Phase 2 (the drive, motion, BMS, CAN, host interface and micro-ROS paths): they take a time STAMP from board_clock_now_us() (a receive stamp, a request
         * time) but never judge validity and never feed the watchdog: no status test, no usable test, no progress test. The loop decides, once per pass, and they are told. */
        static const char *const phase2_sources[] = {
            "App/Src/board_base_status.c", "App/Src/board_bms.c", "App/Src/board_can.c", "App/Src/board_can2.c", "App/Src/board_drive.c", "App/Src/board_drive_cfg.c",
            "App/Src/board_fdcan_rx.c", "App/Src/board_host_if.c", "App/Src/board_motion.c", "App/Src/board_transport.c", "App/Src/board_uros.c",
            "Core/Src/syscalls.c", "Core/Src/sysmem.c", "Core/Src/system_stm32h7xx.c",
            /* Phase 3 (lane H): the lift permit and its link, and the lift bus. They too take stamps and are told: the lift poll gets its time from the loop and runs only on a valid pass. */
            "App/Src/board_lift.c", "App/Src/board_can3.c",
        };
        size_t k;

        for (k = 0u; k < sizeof(phase2_sources) / sizeof(phase2_sources[0]); k++) {
            char *text = read_board_file(phase2_sources[k]);

            CHECK(text != NULL);
            if (text == NULL) {
                continue;
            }
            CHECK(count_substr(text, "oamr_tick_status_ok(") == 0u);
            CHECK(count_substr(text, "board_clock_usable(") == 0u);
            CHECK(count_substr(text, "board_clock_take_progress(") == 0u);
            free(text);
        }
    }
    {
        /* The lift module (lane H) does not judge time itself either: its poll asks the loop's answer (board_loop_time_valid(), the proof of the clock of this pass), once, as the
         * first thing it does, before it reads the receive queue, polls the controller or sends a frame; and it never reads the clock to decide validity. */
        char *lift = read_board_file("App/Src/board_lift.c");

        CHECK(lift != NULL);
        if (lift != NULL) {
            const char *guard = strstr(lift, "!board_loop_time_valid()");
            const char *first_use = strstr(lift, "board_can3_poll_state();");

            CHECK(count_substr(lift, "board_loop_time_valid(") == 1u);
            CHECK(guard != NULL && first_use != NULL && guard < first_use);
            CHECK(count_substr(lift, "board_clock_now_us(") == 1u); /* the stamp at init */
            free(lift);
        }
    }
    if (loop != NULL) {
        /* The validity of a pass is the usable test, one test, and nothing else sets it. */
        CHECK(count_substr(loop, "board_clock_usable(") == 1u);
        CHECK(strstr(loop, "clock_ok = board_clock_usable(status);") != NULL);
        CHECK(count_substr(loop, "time_valid = ") == 2u); /* init and the pass */
        CHECK(strstr(loop, "time_valid = clock_ok;") != NULL);
        /* The refresh needs the gate AND new checked progress. */
        CHECK(count_substr(loop, "board_clock_take_progress(") == 1u);
        CHECK(strstr(loop, "if (oamr_loop_gate_may_refresh(&gate) && board_clock_take_progress())") != NULL);
        free(loop);
    }
}

static void test_inputs_match_ioc(void)
{
    struct in {
        const char *name;
        char port;
        unsigned int pin;
        unsigned int pull;
        unsigned int exti;
        const char *signal;
    };
#define OAMR_X_IN(name, port, pin, pull, exti, sig) {name, port, pin, pull, exti, sig},
    static const struct in ins[] = {OAMR_BOARD_INPUT_TABLE(OAMR_X_IN)};
#undef OAMR_X_IN
    size_t i;

    for (i = 0u; i < sizeof(ins) / sizeof(ins[0]); i++) {
        const ioc_pin_t *p = find_ioc_pin(ins[i].port, ins[i].pin);
        char key[48];
        char v[64];

        CHECK(p != NULL);
        if (p == NULL) {
            continue;
        }
        CHECK(strcmp(p->signal, ins[i].signal) == 0);
        (void)snprintf(key, sizeof(key), "P%c%u.GPIO_Label", ins[i].port, ins[i].pin);
        CHECK(ioc_get(key, v, sizeof(v)) && strcmp(v, ins[i].name) == 0);
        (void)snprintf(key, sizeof(key), "P%c%u.GPIO_PuPd", ins[i].port, ins[i].pin);
        CHECK(ins[i].pull == OAMR_PIN_PULL_UP || ins[i].pull == OAMR_PIN_PULL_NONE || ins[i].pull == OAMR_PIN_PULL_DOWN);
        CHECK(ioc_get(key, v, sizeof(v)) &&
              strcmp(v, ins[i].pull == OAMR_PIN_PULL_UP     ? "GPIO_PULLUP"
                        : ins[i].pull == OAMR_PIN_PULL_DOWN ? "GPIO_PULLDOWN"
                                                            : "GPIO_NOPULL") == 0);
        (void)snprintf(key, sizeof(key), "P%c%u.GPIO_ModeDefaultEXTI", ins[i].port, ins[i].pin);
        CHECK(ins[i].exti == OAMR_EXTI_RISING_FALLING);
        CHECK(ioc_get(key, v, sizeof(v)) && strcmp(v, "GPIO_MODE_IT_RISING_FALLING") == 0);
        /* The generated GPIO init has the same pull and mode for the pin's label. */
        (void)snprintf(key, sizeof(key), "%s_Pin", ins[i].name);
        CHECK(strstr(main_text, key) != NULL);
    }
    /* IMU INT1 (PG12): both edges, internal pull-up. Y32 (PC8, behind an optocoupler, closed level 0): both edges, internal
     * pull-up as a backup of the external 10 kohm (OAMR_Y32_PULL follows OAMR_Y32_CONTACTS_CLOSED_LEVEL). */
    CHECK(OAMR_Y32_PULL == OAMR_PIN_PULL_UP);
    CHECK(strstr(main_text, "GPIO_InitStruct.Pin = IMU_INT1_IN_Pin;\n  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;\n  GPIO_InitStruct.Pull = GPIO_PULLUP;") != NULL);
    CHECK(strstr(main_text, "GPIO_InitStruct.Pin = Y32_IN_Pin;\n  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;\n  GPIO_InitStruct.Pull = GPIO_PULLUP;") != NULL);
    /* The EXTI interrupts of the IMU INT1 line (EXTI12, vector EXTI15_10) and of Y32 (EXTI8, vector EXTI9_5) are enabled
     * in the .ioc and in MX_GPIO_Init(); the EXTI3 line of the removed RESET input is not. */
    CHECK(!ioc_get("NVIC.EXTI3_IRQn", (char[64]){0}, 64u));
    CHECK(ioc_get("NVIC.EXTI15_10_IRQn", (char[64]){0}, 64u));
    CHECK(ioc_get("NVIC.EXTI9_5_IRQn", (char[64]){0}, 64u));
    CHECK(ioc_is("NVIC.EXTI9_5_IRQn", "true\\:5\\:0\\:true\\:false\\:true\\:true\\:true\\:true"));
    CHECK(strstr(main_text, "EXTI3_IRQn") == NULL);
    CHECK(strstr(main_text, "HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);") != NULL);
    CHECK(strstr(main_text, "HAL_NVIC_SetPriority(EXTI9_5_IRQn, 5, 0);\n  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);") != NULL);
    /* Y32: EXTI line 8 in the vector EXTI9_5 and the handler passes Y32_IN_Pin; main.h names the pin. */
    {
        char *it = read_board_file("Core/Src/stm32h7xx_it.c");
        char *mh = read_board_file("Core/Inc/main.h");

        CHECK(it != NULL && mh != NULL);
        if (it != NULL && mh != NULL) {
            CHECK(strstr(it, "void EXTI9_5_IRQHandler(void)\n{") != NULL);
            CHECK(strstr(it, "HAL_GPIO_EXTI_IRQHandler(Y32_IN_Pin);") != NULL);
            CHECK(strstr(mh, "#define Y32_IN_Pin GPIO_PIN_8\n#define Y32_IN_GPIO_Port GPIOC\n#define Y32_IN_EXTI_IRQn EXTI9_5_IRQn") != NULL);
        }
        free(it);
        free(mh);
    }
    /* The pull-down pins of the reserved outputs PG0 and PG1 in the generated init. */
    CHECK(strstr(main_text, "GPIO_InitStruct.Pin = RESERVED_OUT_PG0_Pin|RESERVED_OUT_PG1_Pin;\n  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;\n  GPIO_InitStruct.Pull = GPIO_PULLDOWN;") != NULL);
    CHECK(strstr(main_text, "HAL_GPIO_WritePin(GPIOG, RESERVED_OUT_PG0_Pin|RESERVED_OUT_PG1_Pin|GPIO_PIN_2|GPIO_PIN_3, GPIO_PIN_RESET);") != NULL);
}

static void test_adc_matches_ioc_and_init(void)
{
    struct ad {
        const char *name;
        char port;
        unsigned int pin;
        unsigned int rank;
        unsigned int channel;
        const char *signal;
    };
#define OAMR_X_ADC(name, port, pin, rank, ch, sig) {name, port, pin, rank, ch, sig},
    static const struct ad adcs[] = {OAMR_BOARD_ADC_TABLE(OAMR_X_ADC)};
#undef OAMR_X_ADC
    size_t i;
    char key[96];
    char want[128];
    char v[96];

    CHECK(ioc_is("ADC1.Resolution", "ADC_RESOLUTION_12B"));
    CHECK(OAMR_ADC_RESOLUTION_BITS == 12u);
    /* One channel, one conversion: no scan sequence. */
    CHECK(ioc_is("ADC1.ScanConvMode", "ADC_SCAN_DISABLE"));
    CHECK(ioc_num("ADC1.NbrOfConversion") == OAMR_SENSE_CHANNELS);
    CHECK(ioc_is("ADC1.ClockPrescaler", "ADC_CLOCK_SYNC_PCLK_DIV4"));
    CHECK(OAMR_ADC_CLOCK_HZ == OAMR_HCLK_HZ / 4u);
    CHECK(strstr(main_text, "hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;") != NULL);
    CHECK(strstr(main_text, "hadc1.Init.Resolution = ADC_RESOLUTION_12B;") != NULL);
    CHECK(main_c_has("hadc1.Init.NbrOfConversion = %lu;", OAMR_SENSE_CHANNELS));
    CHECK(strstr(main_text, "hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;") != NULL);
    CHECK(strstr(main_text, "hadc1.Init.ContinuousConvMode = DISABLE;") != NULL);
    CHECK(strstr(main_text, "hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;") != NULL);
    CHECK(strstr(main_text, "ADC_CHANNEL_10") == NULL); /* the M input is gone */
    CHECK(find_ioc_pin('C', 0u) == NULL);             /* PC0 stays in its reset (analog) state */
    /* PD14 and PD15 carry no contact input any more (UART9 uses them as the robot micro-ROS UART), PF3 is free. */
    CHECK(find_ioc_pin('F', 3u) == NULL);
    CHECK(strncmp(find_ioc_pin('D', 14u)->signal, "UART9_", 6u) == 0 && strncmp(find_ioc_pin('D', 15u)->signal, "UART9_", 6u) == 0);
    for (i = 0u; i < sizeof(adcs) / sizeof(adcs[0]); i++) {
        const ioc_pin_t *p = find_ioc_pin(adcs[i].port, adcs[i].pin);

        CHECK(p != NULL && strcmp(p->signal, adcs[i].signal) == 0);
        (void)snprintf(key, sizeof(key), "ADC1.Rank-%u\\#ChannelRegularConversion", (unsigned int)i);
        (void)snprintf(want, sizeof(want), "%u", adcs[i].rank);
        CHECK(ioc_get(key, v, sizeof(v)) && strcmp(v, want) == 0);
        (void)snprintf(key, sizeof(key), "ADC1.Channel-%u\\#ChannelRegularConversion", (unsigned int)i);
        (void)snprintf(want, sizeof(want), "ADC_CHANNEL_%u", adcs[i].channel);
        CHECK(ioc_get(key, v, sizeof(v)) && strcmp(v, want) == 0);
        /* The generated init configures the same channel at the same rank. */
        (void)snprintf(want, sizeof(want), "sConfig.Channel = ADC_CHANNEL_%u;\n  sConfig.Rank = ADC_REGULAR_RANK_%u;", adcs[i].channel,
                       adcs[i].rank);
        CHECK(strstr(main_text, want) != NULL);
        (void)snprintf(key, sizeof(key), "ADC1.SamplingTime-%u\\#ChannelRegularConversion", (unsigned int)i);
        CHECK(ioc_is(key, "ADC_SAMPLETIME_810CYCLES_5"));
    }
    CHECK(strstr(main_text, "sConfig.SamplingTime = ADC_SAMPLETIME_810CYCLES_5;") != NULL);
    /* The ADC is initialised and calibrated before the watchdog starts. */
    CHECK(strstr(main_text, "HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET_LINEARITY, ADC_SINGLE_ENDED)") != NULL);
    /* PB1 (A3) is a documented spare: not configured. */
    CHECK(find_ioc_pin('B', 1u) == NULL);
}

static void test_reserved_pins_stay_free(void)
{
    struct rp {
        char port;
        unsigned int pin;
        const char *why;
    };
#define OAMR_X_RES(port, pin, why) {port, pin, why},
    static const struct rp res[] = {OAMR_BOARD_RESERVED_PIN_TABLE(OAMR_X_RES)};
#undef OAMR_X_RES
    size_t i;
    unsigned int usb = 0u;

    for (i = 0u; i < sizeof(res) / sizeof(res[0]); i++) {
        const ioc_pin_t *p = find_ioc_pin(res[i].port, res[i].pin);

        if (strncmp(res[i].why, "USB_", 4u) == 0) {
            usb++;
            /* No pin of the USB OTG port is used for anything. */
            CHECK(p == NULL);
        } else if (p != NULL) {
            /* SWD/JTAG pins may only carry the debug function itself. */
            CHECK(strncmp(p->signal, "DEBUG_", 6u) == 0);
        }
    }
    CHECK(usb == 6u);
    /* And no peripheral of the USB OTG kind is enabled: micro-ROS runs over a UART. */
    CHECK(strstr(ioc_text, "USB_OTG") == NULL);
    /* Both micro-ROS UARTs are configured in every build: USART3 on PD8/PD9 for the bench (ST-LINK VCP) and UART9 on
     * PD14 (RX) and PD15 (TX) for the robot (DS13313 Rev 5 Table 8: AF11). The selection point decides which one has the
     * receive path (test_transport_selection, test_uart9_robot_transport). */
    CHECK(strcmp(find_ioc_pin('D', 8u)->signal, "USART3_TX") == 0);
    CHECK(strcmp(find_ioc_pin('D', 9u)->signal, "USART3_RX") == 0);
    CHECK(strcmp(find_ioc_pin('D', 14u)->signal, "UART9_RX") == 0);
    CHECK(strcmp(find_ioc_pin('D', 15u)->signal, "UART9_TX") == 0);
}

static void test_main_c_matches_header(void)
{
    CHECK(main_c_has("htim13.Init.Prescaler = %lu;", OAMR_TIM13_PRESCALER));
    CHECK(main_c_has("hfdcan1.Init.NominalPrescaler = %lu;", OAMR_FDCAN1_PRESCALER));
    CHECK(main_c_has("hfdcan2.Init.NominalPrescaler = %lu;", OAMR_FDCAN2_PRESCALER));
    CHECK(main_c_has("hfdcan3.Init.NominalPrescaler = %lu;", OAMR_FDCAN3_PRESCALER));
    CHECK(main_c_has("hfdcan1.Init.NominalTimeSeg1 = %lu;", OAMR_FDCAN1_SEG1));
    CHECK(main_c_has("hfdcan2.Init.NominalTimeSeg2 = %lu;", OAMR_FDCAN2_SEG2));
    /* SystemClock_Config() takes every clock number from oamr_clock_config.h (the HSE source is a build option),
     * so the values are checked against the .ioc through the header (test_clock_tree_matches_header), and here
     * that main.c really uses the header's names. */
    CHECK(strstr(main_text, "RCC_OscInitStruct.PLL.PLLM = OAMR_PLL1_DIVM;") != NULL);
    CHECK(strstr(main_text, "RCC_OscInitStruct.PLL.PLLN = OAMR_PLL1_DIVN;") != NULL);
    CHECK(strstr(main_text, "RCC_OscInitStruct.PLL.PLLP = OAMR_PLL1_DIVP;") != NULL);
    CHECK(strstr(main_text, "RCC_OscInitStruct.PLL.PLLQ = OAMR_PLL1_DIVQ;") != NULL);
    CHECK(strstr(main_text, "RCC_OscInitStruct.PLL.PLLR = OAMR_PLL1_DIVR;") != NULL);
    CHECK(strstr(main_text, "RCC_OscInitStruct.PLL.PLLFRACN = OAMR_PLL1_FRACN;") != NULL);
    CHECK(strstr(main_text, "RCC_OscInitStruct.PLL.PLLRGE = OAMR_HAL_PLL1_VCI_RANGE;") != NULL);
    CHECK(strstr(main_text, "RCC_OscInitStruct.HSEState = OAMR_HAL_HSE_STATE;") != NULL);
    CHECK(strstr(main_text, "RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;") != NULL);
    CHECK(strstr(main_text, "#include \"board_clock_hal.h\"") != NULL);
    /* No part of the application glue of later phases is linked into this image. */
    CHECK(strstr(main_text, "HAL_FDCAN_Start") == NULL);
    CHECK(strstr(main_text, "HAL_ETH_Start") == NULL);
    CHECK(strstr(main_text, "app_drive") == NULL);
}

static void test_timer_and_uart_policy(void)
{
    char v[96];
    unsigned int i;
    unsigned int timers = 0u;

    CHECK(ioc_num("TIM13.Prescaler") == OAMR_TIM13_PRESCALER);
    CHECK(ioc_num("TIM13.Period") == OAMR_TIM13_PERIOD);
    CHECK(ioc_num("USART3.BaudRate") == OAMR_MICROROS_UART_BAUD_DEFAULT);
    CHECK(ioc_is("USART3.Mode", "MODE_TX_RX"));
    CHECK(ioc_num("UART9.BaudRate") == OAMR_MICROROS_UART_BAUD_DEFAULT);
    CHECK(ioc_is("UART9.Mode", "MODE_TX_RX"));
    /* 7.17-K takes wheel speed from the ZLAC over CAN1: no encoder timers. TIM13 is the only timer. */
    for (i = 0u; i < 64u; i++) {
        char key[32];

        (void)snprintf(key, sizeof(key), "Mcu.IP%u", i);
        if (ioc_get(key, v, sizeof(v)) && strncmp(v, "TIM", 3u) == 0) {
            timers++;
            CHECK(strcmp(v, "TIM13") == 0);
        }
    }
    CHECK(timers == 1u);
    /* Ethernet stays configured in the .ioc and is not started by any code in this phase. */
    CHECK(ioc_is("ETH.MediaInterface", "HAL_ETH_RMII_MODE"));
}

static void test_uart9_robot_transport(void)
{
    char *it = read_board_file("Core/Src/stm32h7xx_it.c");
    char *msp = read_board_file("Core/Src/stm32h7xx_hal_msp.c");
    char *transport = read_board_file("App/Src/board_transport.c");
    const char *u9;
    const char *u9_end;

    CHECK(it != NULL && msp != NULL && transport != NULL);
    if (it == NULL || msp == NULL || transport == NULL) {
        free(it);
        free(msp);
        free(transport);
        return;
    }
    /* .ioc: UART9 is enabled, asynchronous, 8N1 at the named baud, no flow control, IRQ at the priority of the others. */
    CHECK(strstr(ioc_text, "Mcu.IP22=UART9\n") != NULL);
    CHECK(ioc_is("PD14.Mode", "Asynchronous") && ioc_is("PD15.Mode", "Asynchronous"));
    CHECK(ioc_is("UART9.VirtualMode-Asynchronous", "VM_ASYNC"));
    CHECK(ioc_is("NVIC.UART9_IRQn", "true\\:5\\:0\\:true\\:false\\:true\\:true\\:true\\:true"));
    CHECK(ioc_is("NVIC.USART3_IRQn", "true\\:5\\:0\\:true\\:false\\:true\\:true\\:true\\:true"));
    /* Generated init: the same parameters as USART3, the baud from the config header's number. */
    CHECK(main_c_has("huart9.Init.BaudRate = %lu;", OAMR_MICROROS_UART_BAUD_DEFAULT));
    CHECK(main_c_has("huart3.Init.BaudRate = %lu;", OAMR_MICROROS_UART_BAUD_DEFAULT));
    u9 = strstr(main_text, "static void MX_UART9_Init(void)\n{");
    CHECK(u9 != NULL);
    if (u9 != NULL) {
        u9_end = strstr(u9, "\n}\n");
        CHECK(u9_end != NULL);
        if (u9_end != NULL) {
            char body[2048];
            size_t n = (size_t)(u9_end - u9);

            if (n >= sizeof(body)) {
                n = sizeof(body) - 1u;
            }
            (void)memcpy(body, u9, n);
            body[n] = '\0';
            CHECK(strstr(body, "huart9.Instance = UART9;") != NULL);
            CHECK(strstr(body, "huart9.Init.WordLength = UART_WORDLENGTH_8B;") != NULL);
            CHECK(strstr(body, "huart9.Init.StopBits = UART_STOPBITS_1;") != NULL);
            CHECK(strstr(body, "huart9.Init.Parity = UART_PARITY_NONE;") != NULL);
            CHECK(strstr(body, "huart9.Init.Mode = UART_MODE_TX_RX;") != NULL);
            CHECK(strstr(body, "huart9.Init.HwFlowCtl = UART_HWCONTROL_NONE;") != NULL);
            CHECK(strstr(body, "HAL_UART_Init(&huart9)") != NULL);
        }
    }
    CHECK(strstr(main_text, "  MX_UART9_Init();\n") != NULL);
    /* MSP: clock, PD14 and PD15 as alternate function 11 with no pull, the interrupt enabled. */
    u9 = strstr(msp, "  else if(huart->Instance==UART9)\n  {");
    CHECK(u9 != NULL);
    if (u9 != NULL) {
        u9_end = strstr(u9, "/* USER CODE END UART9_MspInit 1 */");
        CHECK(u9_end != NULL);
        CHECK(strstr(u9, "__HAL_RCC_UART9_CLK_ENABLE();") != NULL && strstr(u9, "__HAL_RCC_UART9_CLK_ENABLE();") < u9_end);
        CHECK(strstr(u9, "__HAL_RCC_GPIOD_CLK_ENABLE();") != NULL && strstr(u9, "__HAL_RCC_GPIOD_CLK_ENABLE();") < u9_end);
        CHECK(strstr(u9, "GPIO_InitStruct.Pin = GPIO_PIN_14|GPIO_PIN_15;") != NULL);
        CHECK(strstr(u9, "GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;") != NULL);
        CHECK(strstr(u9, "GPIO_InitStruct.Pull = GPIO_NOPULL;") != NULL);
        CHECK(strstr(u9, "GPIO_InitStruct.Alternate = GPIO_AF11_UART9;") != NULL);
        CHECK(strstr(u9, "HAL_NVIC_SetPriority(UART9_IRQn, 5, 0);") != NULL);
        CHECK(strstr(u9, "HAL_NVIC_EnableIRQ(UART9_IRQn);") != NULL);
    }
    /* The adapter binds the selected UART, and each handler calls the receive path only if its UART is the selected one. */
    CHECK(strstr(transport, "#define OAMR_TRANSPORT_USART USART3") != NULL);
    CHECK(strstr(transport, "#define OAMR_TRANSPORT_USART UART9") != NULL);
    CHECK(strstr(it, "void UART9_IRQHandler(void)\n{\n#if OAMR_MICROROS_UART == OAMR_MICROROS_UART_ROBOT\n") != NULL);
    CHECK(strstr(it, "void USART3_IRQHandler(void)\n{\n#if OAMR_MICROROS_UART == OAMR_MICROROS_UART_BENCH\n") != NULL);
    CHECK(count_substr(it, "board_transport_uart_irq();") == 2u);
    CHECK(strstr(it, "HAL_UART_IRQHandler(&huart9);") != NULL && strstr(it, "HAL_UART_IRQHandler(&huart3);") != NULL);
    /* No DMA and no IDLE interrupt for UART9 either (test_image_rules covers the .ioc and the sources). */
    CHECK(strstr(ioc_text, "UART9.DMA") == NULL && strstr(ioc_text, "DMA_UART9") == NULL);
    free(it);
    free(msp);
    free(transport);
}

static void test_baud_is_a_build_setting(void)
{
    char *cmake = read_board_file("CMakeLists.txt");
    char *presets = read_board_file("CMakePresets.json");
    char *transport = read_board_file("App/Src/board_transport.c");

    CHECK(cmake != NULL && presets != NULL && transport != NULL);
    if (cmake != NULL && presets != NULL && transport != NULL) {
        /* The CMake cache variable feeds the named parameter; the generated init keeps the default. */
        CHECK(strstr(cmake, "set(OAMR_MICROROS_UART_BAUD \"115200\" CACHE STRING") != NULL);
        CHECK(strstr(cmake, "add_compile_definitions(OAMR_MICROROS_UART_BAUD_BUILD=") != NULL);
        CHECK(strstr(presets, "\"OAMR_MICROROS_UART_BAUD\": \"921600\"") != NULL);
        CHECK(strstr(transport, "WRITE_REG(OAMR_TRANSPORT_USART->BRR, brr);") != NULL);
        CHECK(strstr(transport, "UART_DIV_SAMPLING16(kernel_hz, OAMR_MICROROS_UART_BAUD, UART_PRESCALER_DIV1)") != NULL);
        CHECK(strstr(transport, "  board_transport_apply_baud();") != NULL);
    }
    CHECK(OAMR_MICROROS_UART_BAUD_DEFAULT == 115200u);
    free(cmake);
    free(presets);
    free(transport);
}

static void test_ethernet_is_kept_but_not_initialised(void)
{
    const char *fn = strstr(main_text, "static void MX_ETH_Init(void)\n{");
    const char *guard;
    const char *init;
    const char *user_code_end;

    /* The switch exists and is off. */
    CHECK(OAMR_ETH_ENABLE == 0u);
    /* ETH stays in the .ioc (the peripheral and its RMII pins) and the generated function stays in main.c. */
    CHECK(ioc_is("ETH.MediaInterface", "HAL_ETH_RMII_MODE"));
    CHECK(find_ioc_pin('A', 1u) != NULL && strcmp(find_ioc_pin('A', 1u)->signal, "ETH_REF_CLK") == 0);
    CHECK(fn != NULL);
    CHECK(strstr(main_text, "MX_ETH_Init();") != NULL);
    if (fn == NULL) {
        return;
    }
    /* The guard is in USER CODE ETH_Init 0, so a regeneration keeps it, and it comes before HAL_ETH_Init. */
    user_code_end = strstr(fn, "/* USER CODE END ETH_Init 0 */");
    guard = strstr(fn, "if (OAMR_ETH_ENABLE == 0U)");
    init = strstr(fn, "HAL_ETH_Init(&heth)");
    CHECK(user_code_end != NULL && guard != NULL && init != NULL);
    if (user_code_end != NULL && guard != NULL && init != NULL) {
        CHECK(strstr(fn, "/* USER CODE BEGIN ETH_Init 0 */") < guard);
        CHECK(guard < user_code_end);
        CHECK(user_code_end < init);
        /* The guard returns. */
        CHECK(strstr(guard, "return;") != NULL && strstr(guard, "return;") < user_code_end);
    }
    CHECK(strstr(main_text, "HAL_ETH_Start") == NULL);
}

static void test_early_power_wait_is_bounded(void)
{
    char *sys = read_board_file("Core/Src/system_stm32h7xx.c");
    char *startup = read_board_file("startup_stm32h723xx.s");
    const char *fn;
    const char *fn_end;
    const char *exit_run0;
    const char *call;
    const char *data_copy;

    CHECK(sys != NULL && startup != NULL);
    if (sys == NULL || startup == NULL) {
        free(sys);
        free(startup);
        return;
    }
    /* No unbounded wait for the regulator-ready flag is left in the pre-main code (independent firmware
     * audit, 18 Dec, finding H4). */
    CHECK(count_substr(sys, "while ((PWR->CSR1 & PWR_CSR1_ACTVOSRDY)") == 0u);
    CHECK(strstr(sys, "early_wait.h") == NULL);
    /* The function is naked assembly (19 Dec spot-check): a C version pushes LR and spills locals in a -O0
     * build, which RM0468 section 6.4.1 forbids before ACTVOSRDY. */
    fn = strstr(sys, "__attribute__((naked)) void ExitRun0Mode(void)");
    CHECK(fn != NULL);
    if (fn != NULL) {
        fn_end = strstr(fn, "\n}\n");
        CHECK(fn_end != NULL);
        if (fn_end != NULL) {
            const size_t len = (size_t)(fn_end - fn);
            char *body = malloc(len + 1u);

            CHECK(body != NULL);
            if (body != NULL) {
                memcpy(body, fn, len);
                body[len] = '\0';
                CHECK(strstr(body, "\"    ldr   r0, =\" OAMR_ASM_STR(OAMR_EARLY_PWR_READY_MAX_READS)") != NULL);
                CHECK(strstr(body, "tst   r1, #0x2000") != NULL);
                CHECK(strstr(body, "subs  r0, r0, #1") != NULL);
                CHECK(strstr(body, "0x05FA0004") != NULL);
                CHECK(strstr(body, "bx    lr") != NULL);
                CHECK(strstr(body, "push") == NULL && strstr(body, "pop") == NULL && strstr(body, "bl ") == NULL);
                CHECK(strstr(body, "sp") == NULL);
                /* 3 attempts, then a park (19 Dec round-4 spot-check, answer 13): the count in RTC_BKP0R, trusted only
                 * after a software reset, the park clears the reset flags and sleeps; registers r0 to r3 only. */
                CHECK(strstr(body, "ldr   r1, =0x58004050") != NULL);
                CHECK(strstr(body, "tst   r2, #0x01000000") != NULL);
                CHECK(strstr(body, "OAMR_ASM_STR(OAMR_EARLY_COUNT_MAGIC)") != NULL);
                CHECK(strstr(body, "OAMR_ASM_STR(OAMR_EARLY_MAX_ATTEMPTS)") != NULL);
                CHECK(strstr(body, "orr   r0, r0, #0x100") != NULL);
                CHECK(strstr(body, "mov   r1, #0x10000") != NULL);
                CHECK(strstr(body, "wfi") != NULL);
                CHECK(strstr(body, "r4") == NULL && strstr(body, "r5") == NULL && strstr(body, "r12") == NULL && strstr(body, "lr,") == NULL);
                free(body);
            }
        }
    }
    /* No other supply variant is left to be selected by accident. */
    CHECK(strstr(sys, "#error \"ExitRun0Mode: the stackless early path is written for the LDO supply") != NULL);
    CHECK(strstr(sys, "OAMR_WAIT_ACTVOSRDY_OR_RESET") == NULL);
    /* The wait still runs first in Reset_Handler, before the data and bss initialisation. */
    call = strstr(startup, "bl  ExitRun0Mode");
    data_copy = strstr(startup, "CopyDataInit:");
    exit_run0 = strstr(startup, "Reset_Handler:");
    CHECK(call != NULL && exit_run0 != NULL && data_copy != NULL && exit_run0 < call && call < data_copy);
    /* The wait that is left in SystemClock_Config runs after the watchdog has started. */
    CHECK(strstr(main_text, "board_watchdog_start_boot()") < strstr(main_text, "  SystemClock_Config();"));
    free(sys);
    free(startup);
}

static void test_stdio_has_no_absent_hook_path(void)
{
    char *stdio_c = read_board_file("App/Src/board_stdio.c");
    char *cmake = read_board_file("CMakeLists.txt");
    char *syscalls = read_board_file("Core/Src/syscalls.c");

    CHECK(stdio_c != NULL && cmake != NULL && syscalls != NULL);
    if (stdio_c == NULL || cmake == NULL || syscalls == NULL) {
        free(stdio_c);
        free(cmake);
        free(syscalls);
        return;
    }
    /* Independent firmware audit, 18 Dec, finding H7: the generated syscalls.c keeps its weak _read and
     * _write, which call the weak __io_getchar and __io_putchar that nothing defines. The board's own strong
     * versions replace them, they fail with ENOSYS and never call a hook, and they are built (and built with
     * -Werror) in every image. */
    CHECK(strstr(syscalls, "__attribute__((weak)) int _read(") != NULL);
    CHECK(strstr(syscalls, "__attribute__((weak)) int _write(") != NULL);
    CHECK(strstr(stdio_c, "int _write(int file, char *ptr, int len)") != NULL);
    CHECK(strstr(stdio_c, "int _read(int file, char *ptr, int len)") != NULL);
    CHECK(strstr(stdio_c, "errno = ENOSYS;") != NULL);
    CHECK(strstr(stdio_c, "__io_putchar(") == NULL && strstr(stdio_c, "__io_getchar(") == NULL);
    CHECK(strstr(stdio_c, "__attribute__((weak))") == NULL);
    CHECK(count_substr(cmake, "App/Src/board_stdio.c") == 2u);
    free(stdio_c);
    free(cmake);
    free(syscalls);
}

/* The statements of board_watchdog_configure_debug_halt() that the compiler keeps in a build: the text between
 * "#ifdef DEBUG" and "#else" in a Debug build, between "#else" and "#endif" in any other. Returned in a static buffer. */
static const char *debug_halt_statements(const char *text, int debug_build)
{
    static char buffer[1024];
    const char *fn = strstr(text, "void board_watchdog_configure_debug_halt(void)");
    const char *ifdef = fn != NULL ? strstr(fn, "#ifdef DEBUG\n") : NULL;
    const char *els = ifdef != NULL ? strstr(ifdef, "#else\n") : NULL;
    const char *endif_ = els != NULL ? strstr(els, "#endif\n") : NULL;
    const char *from;
    const char *to;
    size_t len;

    if (ifdef == NULL || els == NULL || endif_ == NULL) {
        return NULL;
    }
    from = debug_build ? ifdef + strlen("#ifdef DEBUG\n") : els + strlen("#else\n");
    to = debug_build ? els : endif_;
    len = (size_t)(to - from);
    if (len >= sizeof buffer) {
        return NULL;
    }
    memcpy(buffer, from, len);
    buffer[len] = '\0';
    return buffer;
}

/* The receive FIFOs of FDCAN stay in blocking mode (finding H6, dormant defect): the overwrite branch of the receive path wrapped its index wrongly and has no test, so nothing may enable the mode. */
static void test_the_receive_fifos_stay_in_blocking_mode(void)
{
    static const char *const files[] = {"Core/Src/main.c", "App/Src/board_can.c", "App/Src/board_can2.c", "App/Src/board_fdcan_rx.c"};
    unsigned int i;
    char *rx = read_board_file("App/Src/board_fdcan_rx.c");

    for (i = 0u; i < sizeof files / sizeof files[0]; i++) {
        char *text = read_board_file(files[i]);

        CHECK(text != NULL);
        if (text != NULL) {
            CHECK(strstr(text, "HAL_FDCAN_ConfigRxFifoOverwrite") == NULL); /* the only call that selects the overwrite mode */
            CHECK(strstr(text, "RXF0C =") == NULL && strstr(text, "RXF0C |=") == NULL && strstr(text, "RXF1C =") == NULL && strstr(text, "RXF1C |=") == NULL); /* nor a register write */
            CHECK(strstr(text, "FDCAN_RX_FIFO_OVERWRITE") == NULL || strcmp(files[i], "App/Src/board_fdcan_rx.c") == 0); /* the name appears only in the dormant test of the receive path */
        }
        free(text);
    }
    CHECK(rx != NULL);
    if (rx != NULL) {
        CHECK(strstr(rx, "(get_index + 1U) & (") == NULL); /* the HAL's wrap with "& size" is not used */
        CHECK(strstr(rx, "% ((hfdcan->Instance->RXF0C & FDCAN_RXF0C_F0S) >> FDCAN_RXF0C_F0S_Pos)") != NULL);
    }
    free(rx);
}

static void test_iwdg_debug_halt_policy_depends_on_the_build_type(void)
{
    char *wd = read_board_file("App/Src/board_watchdog.c");
    const char *debug_build;
    char debug_copy[1024];
    const char *release_build;

    CHECK(wd != NULL);
    if (wd == NULL) {
        return;
    }
    /* Independent firmware audit, 19 Dec spot-check, option B: the watchdog is frozen while a debugger halts the
     * core only in a Debug build; a Release build clears the freeze bit explicitly. One statement each, none shared. */
    CHECK(count_substr(wd, "__HAL_DBGMCU_FREEZE_IWDG1();") == 1u);
    CHECK(count_substr(wd, "__HAL_DBGMCU_UnFreeze_IWDG1();") == 1u);
    debug_build = debug_halt_statements(wd, 1);
    CHECK(debug_build != NULL);
    if (debug_build != NULL) {
        (void)snprintf(debug_copy, sizeof debug_copy, "%s", debug_build);
        CHECK(strstr(debug_copy, "__HAL_DBGMCU_FREEZE_IWDG1();") != NULL);
        CHECK(strstr(debug_copy, "UnFreeze") == NULL);
    }
    release_build = debug_halt_statements(wd, 0);
    CHECK(release_build != NULL);
    if (release_build != NULL) {
        CHECK(strstr(release_build, "__HAL_DBGMCU_UnFreeze_IWDG1();") != NULL);
        CHECK(strstr(release_build, "__HAL_DBGMCU_FREEZE_IWDG1();") == NULL);
    }
    /* The old unconditional function is gone, and nothing else touches the freeze bit. */
    CHECK(strstr(wd, "freeze_in_debug") == NULL);
    CHECK(strstr(main_text, "FREEZE_IWDG1") == NULL && strstr(main_text, "UnFreeze_IWDG1") == NULL);
    free(wd);
}

int main(void)
{
    if (!load_ioc()) {
        (void)fprintf(stderr, "cannot read %s\n", OAMR_IOC_PATH);
        return 2;
    }
    parse_pins();
    RUN(test_ioc_loads);
    RUN(test_every_pin_matches_in_both_directions);
    RUN(test_outputs_match_ioc_and_boot_level);
    RUN(test_clock_tree_matches_header);
    RUN(test_pll_fraction_sequence);
    RUN(test_can_matches_header);
    RUN(test_watchdog_matches_header_and_init);
    RUN(test_watchdog_starts_after_hal_init_and_switches_before_the_loop);
    RUN(test_watchdog_key_sequence_and_bounded_wait);
    RUN(test_reset_cause_log_and_debug_stall_hook);
    RUN(test_watchdog_refresh_is_last_step_of_the_loop);
    RUN(test_every_path_that_reports_time_valid_goes_through_the_proof);
    RUN(test_inputs_match_ioc);
    RUN(test_adc_matches_ioc_and_init);
    RUN(test_reserved_pins_stay_free);
    RUN(test_main_c_matches_header);
    RUN(test_timer_and_uart_policy);
    RUN(test_uart9_robot_transport);
    RUN(test_baud_is_a_build_setting);
    RUN(test_ethernet_is_kept_but_not_initialised);
    RUN(test_early_power_wait_is_bounded);
    RUN(test_stdio_has_no_absent_hook_path);
    RUN(test_iwdg_debug_halt_policy_depends_on_the_build_type);
    RUN(test_the_receive_fifos_stay_in_blocking_mode);
    free(ioc_text);
    free(main_text);
    return TEST_END();
}
