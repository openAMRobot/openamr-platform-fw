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
    text[got] = '\0';
    return got > 0u ? text : NULL;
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
        const char *signal;
    };
#define OAMR_X_OUT(name, port, pin, level, sig) {name, port, pin, level, sig},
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
    CHECK(ioc_is("RCC.SYSCLKSource", "RCC_SYSCLKSOURCE_PLLCLK"));
    CHECK(ioc_num("RCC.SYSCLKFreq_VALUE") == OAMR_SYSCLK_HZ);
    CHECK(ioc_is("RCC.HPRE", "RCC_HCLK_DIV2"));
    CHECK(ioc_num("RCC.HCLKFreq_Value") == OAMR_HCLK_HZ);
    CHECK(ioc_is("RCC.D2PPRE1", "RCC_APB1_DIV2"));
    CHECK(ioc_num("RCC.APB1Freq_Value") == OAMR_PCLK1_HZ);
    CHECK(ioc_num("RCC.FDCANFreq_Value") == OAMR_FDCAN_KERNEL_HZ);
    CHECK(ioc_num("RCC.DIVQ1Freq_Value") == OAMR_FDCAN_KERNEL_HZ);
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
    CHECK(OAMR_IWDG_PRESCALER_DIV == 32u);
    CHECK(ioc_is("IWDG1.Prescaler", "IWDG_PRESCALER_32"));
    CHECK(ioc_num("IWDG1.Reload") == OAMR_IWDG_RELOAD);
    /* The generated init code carries the same numbers. */
    CHECK(main_c_has("hiwdg1.Init.Reload = %lu;", OAMR_IWDG_RELOAD));
    CHECK(main_c_has("hiwdg1.Init.Window = %lu;", 4095ul));
    CHECK(strstr(main_text, "hiwdg1.Init.Prescaler = IWDG_PRESCALER_32;") != NULL);
    /* The watchdog is started in the generated init sequence and refreshed only from the loop. */
    CHECK(strstr(main_text, "MX_IWDG1_Init();") != NULL);
    CHECK(strstr(main_text, "board_watchdog_freeze_in_debug();") != NULL);
    CHECK(strstr(main_text, "board_watchdog_refresh();") != NULL);
    /* The IWDG function is last in the sequence, after the peripherals it supervises. */
    CHECK(strstr(main_text, "MX_UART5_Init();\n  MX_IWDG1_Init();") != NULL);
}

static void test_main_c_matches_header(void)
{
    CHECK(main_c_has("htim13.Init.Prescaler = %lu;", OAMR_TIM13_PRESCALER));
    CHECK(main_c_has("hfdcan1.Init.NominalPrescaler = %lu;", OAMR_FDCAN1_PRESCALER));
    CHECK(main_c_has("hfdcan2.Init.NominalPrescaler = %lu;", OAMR_FDCAN2_PRESCALER));
    CHECK(main_c_has("hfdcan3.Init.NominalPrescaler = %lu;", OAMR_FDCAN3_PRESCALER));
    CHECK(main_c_has("hfdcan1.Init.NominalTimeSeg1 = %lu;", OAMR_FDCAN1_SEG1));
    CHECK(main_c_has("hfdcan2.Init.NominalTimeSeg2 = %lu;", OAMR_FDCAN2_SEG2));
    CHECK(main_c_has("RCC_OscInitStruct.PLL.PLLM = %lu;", OAMR_PLL1_DIVM));
    CHECK(main_c_has("RCC_OscInitStruct.PLL.PLLN = %lu;", OAMR_PLL1_DIVN));
    CHECK(main_c_has("RCC_OscInitStruct.PLL.PLLQ = %lu;", OAMR_PLL1_DIVQ));
    CHECK(strstr(main_text, "RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;") != NULL);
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
    CHECK(ioc_num("USART3.BaudRate") == 115200ul);
    CHECK(ioc_is("USART3.Mode", "MODE_TX_RX"));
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
    RUN(test_can_matches_header);
    RUN(test_watchdog_matches_header_and_init);
    RUN(test_main_c_matches_header);
    RUN(test_timer_and_uart_policy);
    free(ioc_text);
    free(main_text);
    return TEST_END();
}
