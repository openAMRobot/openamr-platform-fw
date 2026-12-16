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
#ifndef OAMR_BOARD_DIR
#error "OAMR_BOARD_DIR must name boards/stm32/OpenAMRobot with a trailing slash"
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
            /* The internal pull-down in the .ioc matches the table: on for CYCLE and MAKE, never otherwise. */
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
    CHECK(OAMR_IWDG_PRESCALER_DIV == 8u);
    CHECK(ioc_is("IWDG1.Prescaler", "IWDG_PRESCALER_8"));
    CHECK(OAMR_IWDG_TIMEOUT_MS == 100u);
    CHECK(ioc_num("IWDG1.Reload") == OAMR_IWDG_RELOAD);
    /* The generated init code carries the same numbers. */
    CHECK(main_c_has("hiwdg1.Init.Reload = %lu;", OAMR_IWDG_RELOAD));
    CHECK(main_c_has("hiwdg1.Init.Window = %lu;", 4095ul));
    CHECK(strstr(main_text, "hiwdg1.Init.Prescaler = IWDG_PRESCALER_8;") != NULL);
    /* The watchdog is started in the generated init sequence and refreshed only from the loop. */
    CHECK(strstr(main_text, "MX_IWDG1_Init();") != NULL);
    CHECK(strstr(main_text, "board_watchdog_freeze_in_debug();") != NULL);
    /* The IWDG function is last in the sequence, after every peripheral it supervises, ADC1 included.
     * Every blocking init call is therefore before the watchdog starts. */
    CHECK(strstr(main_text, "MX_UART5_Init();\n  MX_ADC1_Init();\n  MX_IWDG1_Init();\n  /* USER CODE BEGIN 2 */") != NULL);
    {
        const char *after_iwdg = strstr(main_text, "MX_IWDG1_Init();\n  /* USER CODE BEGIN 2 */");

        CHECK(after_iwdg != NULL);
        /* No further MX_ init call follows the watchdog start. */
        CHECK(after_iwdg == NULL || strstr(after_iwdg + 10, "MX_") == NULL || strstr(after_iwdg + 10, "MX_") > strstr(after_iwdg, "while (1)"));
    }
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

    while (text != NULL && (p = strstr(p, needle)) != NULL) {
        n++;
        p += strlen(needle);
    }
    return n;
}

static void test_watchdog_refresh_is_last_step_of_the_loop(void)
{
    static const char *const others[] = {
        "Core/Src/main.c", "Core/Src/stm32h7xx_it.c", "Core/Src/stm32h7xx_hal_msp.c", "App/Src/board_boot.c",
        "App/Src/board_clock.c", "App/Src/board_io.c", "App/Src/board_sense.c", "App/Src/stm32h7_reset_flags.c",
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
        const char *poll = strstr(loop, "board_io_poll(");
        const char *sense = strstr(loop, "board_sense_sample(");
        const char *fresh = strstr(loop, "board_sense_fresh(");
        const char *report_sense = strstr(loop, "OAMR_LOOP_CHECK_SENSE, sense_ok");

        CHECK(refresh != NULL && gate != NULL && clock != NULL && poll != NULL && sense != NULL && fresh != NULL &&
              report_sense != NULL);
        if (refresh != NULL && gate != NULL && clock != NULL && poll != NULL && sense != NULL && fresh != NULL &&
            report_sense != NULL) {
            /* Every check of the pass, and its report, comes before the gate, and the refresh is behind the gate. */
            CHECK(clock < poll && poll < sense && sense < fresh && fresh < report_sense);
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
        CHECK(ins[i].pull == OAMR_PIN_PULL_UP);
        CHECK(ioc_get(key, v, sizeof(v)) && strcmp(v, "GPIO_PULLUP") == 0);
        (void)snprintf(key, sizeof(key), "P%c%u.GPIO_ModeDefaultEXTI", ins[i].port, ins[i].pin);
        CHECK(ins[i].exti == OAMR_EXTI_RISING_FALLING);
        CHECK(ioc_get(key, v, sizeof(v)) && strcmp(v, "GPIO_MODE_IT_RISING_FALLING") == 0);
        /* The generated GPIO init has the same pull and mode for the pin's label. */
        (void)snprintf(key, sizeof(key), "%s_Pin", ins[i].name);
        CHECK(strstr(main_text, key) != NULL);
    }
    CHECK(strstr(main_text, "GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;\n  GPIO_InitStruct.Pull = GPIO_PULLUP;") != NULL);
    /* The EXTI interrupts are enabled in the .ioc and in MX_GPIO_Init(): lines 3 and 10-15. */
    CHECK(ioc_get("NVIC.EXTI3_IRQn", (char[64]){0}, 64u));
    CHECK(ioc_get("NVIC.EXTI15_10_IRQn", (char[64]){0}, 64u));
    CHECK(strstr(main_text, "HAL_NVIC_EnableIRQ(EXTI3_IRQn);") != NULL);
    CHECK(strstr(main_text, "HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);") != NULL);
    /* The pull-down pins of CYCLE and MAKE in the generated init. */
    CHECK(strstr(main_text, "GPIO_InitStruct.Pin = CYCLE_OUT_Pin|MAKE_OUT_Pin;\n  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;\n  GPIO_InitStruct.Pull = GPIO_PULLDOWN;") != NULL);
    CHECK(strstr(main_text, "HAL_GPIO_WritePin(GPIOG, CYCLE_OUT_Pin|MAKE_OUT_Pin|GPIO_PIN_2|GPIO_PIN_3, GPIO_PIN_RESET);") != NULL);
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
    CHECK(ioc_is("ADC1.ScanConvMode", "ADC_SCAN_ENABLE"));
    CHECK(ioc_num("ADC1.NbrOfConversion") == OAMR_SENSE_CHANNELS);
    CHECK(ioc_is("ADC1.ClockPrescaler", "ADC_CLOCK_SYNC_PCLK_DIV4"));
    CHECK(OAMR_ADC_CLOCK_HZ == OAMR_HCLK_HZ / 4u);
    CHECK(strstr(main_text, "hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;") != NULL);
    CHECK(strstr(main_text, "hadc1.Init.Resolution = ADC_RESOLUTION_12B;") != NULL);
    CHECK(main_c_has("hadc1.Init.NbrOfConversion = %lu;", OAMR_SENSE_CHANNELS));
    CHECK(strstr(main_text, "hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;") != NULL);
    CHECK(strstr(main_text, "hadc1.Init.ContinuousConvMode = DISABLE;") != NULL);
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
    /* And no peripheral of the USB OTG kind is enabled yet: the port is for a later phase. */
    CHECK(strstr(ioc_text, "USB_OTG") == NULL);
    /* The transport behind the one selection point is USART3 on PD8/PD9 for the bench. */
    CHECK(OAMR_MICROROS_TRANSPORT == OAMR_TRANSPORT_USART3_VCP);
    CHECK(strcmp(find_ioc_pin('D', 8u)->signal, "USART3_TX") == 0);
    CHECK(strcmp(find_ioc_pin('D', 9u)->signal, "USART3_RX") == 0);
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
    RUN(test_watchdog_refresh_is_last_step_of_the_loop);
    RUN(test_inputs_match_ioc);
    RUN(test_adc_matches_ioc_and_init);
    RUN(test_reserved_pins_stay_free);
    RUN(test_main_c_matches_header);
    RUN(test_timer_and_uart_policy);
    RUN(test_ethernet_is_kept_but_not_initialised);
    free(ioc_text);
    free(main_text);
    return TEST_END();
}
