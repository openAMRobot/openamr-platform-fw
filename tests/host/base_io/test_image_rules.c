/* SPDX-License-Identifier: MIT */
#define _POSIX_C_SOURCE 200809L
/*
 * Rules the image sources and the .ioc text have to keep (Phase 2 step 2.1), read as text:
 *
 *   DMA   No DMA stream is circular or double-buffered, and no half-transfer interrupt is enabled (the DMA of
 *         the sensor UARTs was removed; a DMA channel that is added later is added as normal-mode transfers).
 *         The UARTs have no DMA at all.
 *   ADC   The A battery-voltage reading is a software-started single conversion of one channel, polled for the
 *         end of the conversion and averaged in firmware: no DMA, no continuous mode, no scan, no interrupt.
 *   STORE No image source can write the drive's store object 2010h: the literal 0x2010 appears only where the frame guard refuses
 *         it (the line that compares the object index with it). Saving the drive's settings is a manual commissioning step.
 *   IDLE  The UART receive path is the RXNE (RXFNE) interrupt into a ring buffer. The IDLE flag, its interrupt
 *         and the HAL receive-to-idle calls are not used anywhere in the image sources.
 *
 * Comments are removed before the sources are scanned, so a comment may say what is not used. The Drivers
 * directory (the vendored HAL, which defines these names) is not scanned; only what the image itself writes.
 * The rules are plain functions, checked first against sample text that breaks each rule, so a rule that
 * stopped matching would fail here.
 */
#include "test_harness.h"
#include "oamr_board_config.h"

#include <dirent.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#ifndef OAMR_IOC_PATH
#error "OAMR_IOC_PATH must name OpenAMRobot.ioc"
#endif
#ifndef OAMR_BOARD_DIR
#error "OAMR_BOARD_DIR must name boards/stm32/OpenAMRobot with a trailing slash"
#endif
#ifndef OAMR_REPO_DIR
#error "OAMR_REPO_DIR must name the repository root with a trailing slash"
#endif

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
    return text;
}

/* Replaces C comments with spaces (newlines kept), in place. Quotes are respected. */
static void strip_comments(char *s)
{
    char *p = s;

    while (*p != '\0') {
        if (p[0] == '"' || p[0] == '\'') {
            const char q = *p++;

            while (*p != '\0' && *p != q && *p != '\n') {
                if (*p == '\\' && p[1] != '\0') {
                    p++;
                }
                p++;
            }
            if (*p == q) {
                p++;
            }
        } else if (p[0] == '/' && p[1] == '*') {
            p[0] = ' ';
            p[1] = ' ';
            p += 2;
            while (*p != '\0' && !(p[0] == '*' && p[1] == '/')) {
                if (*p != '\n') {
                    *p = ' ';
                }
                p++;
            }
            if (*p != '\0') {
                p[0] = ' ';
                p[1] = ' ';
                p += 2;
            }
        } else if (p[0] == '/' && p[1] == '/') {
            while (*p != '\0' && *p != '\n') {
                *p++ = ' ';
            }
        } else {
            p++;
        }
    }
}

static unsigned int count_substr(const char *text, const char *needle)
{
    unsigned int n = 0u;
    const char *p = text;

    while ((p = strstr(p, needle)) != NULL) {
        n++;
        p += strlen(needle);
    }
    return n;
}

static int is_ident(char c)
{
    return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_';
}

/* Number of identifiers in text that contain "IDLE" in capitals, other than the SPI IDLENESS fields. */
static unsigned int count_idle_identifiers(const char *text)
{
    unsigned int n = 0u;
    const char *p = text;

    while (*p != '\0') {
        if (is_ident(*p)) {
            const char *start = p;
            char word[128];
            size_t len;

            while (is_ident(*p)) {
                p++;
            }
            len = (size_t)(p - start);
            if (len < sizeof(word)) {
                memcpy(word, start, len);
                word[len] = '\0';
                if (strstr(word, "IDLE") != NULL && strstr(word, "IDLENESS") == NULL) {
                    n++;
                }
            }
        } else {
            p++;
        }
    }
    return n;
}

/* The rules. Each returns the number of violations in one stripped source text. */

static const char *const dma_source_words[] = {
    "DMA_CIRCULAR",         "DMA_DOUBLE_BUFFER",    "HAL_DMAEx_MultiBufferStart", "DMA_IT_HT",
    "DMA_FLAG_HT",          "XFER_HALFCPLT",        "RxHalfCpltCallback",         "TxHalfCpltCallback",
    "DMA_SxCR_CIRC",        "DMA_SxCR_DBM",         "DMA_SxCR_HTIE",              "BDMA_CCR_CIRC",
    "BDMA_CCR_HTIE",        "HAL_UART_Receive_DMA", "HAL_UART_Transmit_DMA",      "HAL_UARTEx_ReceiveToIdle_DMA",
    "__HAL_LINKDMA",        "hdma_usart",           "hdma_uart",                  "MX_DMA_Init",
    "__HAL_RCC_DMA1_CLK_ENABLE", "__HAL_RCC_DMA2_CLK_ENABLE", "DMA1_Stream", "DMA2_Stream",
};

static unsigned int dma_source_violations(const char *text)
{
    unsigned int n = 0u;
    unsigned int i;

    for (i = 0u; i < sizeof(dma_source_words) / sizeof(dma_source_words[0]); i++) {
        n += count_substr(text, dma_source_words[i]);
    }
    return n;
}

/* A line of the .ioc is a violation if it configures a DMA stream or channel, links a request to one, or
 * selects circular or double-buffer mode. */
static unsigned int dma_ioc_violations(const char *ioc)
{
    unsigned int n = 0u;
    const char *line = ioc;

    while (*line != '\0') {
        const char *end = strchr(line, '\n');
        size_t len = end != NULL ? (size_t)(end - line) : strlen(line);
        char buf[512];

        if (len >= sizeof(buf)) {
            len = sizeof(buf) - 1u;
        }
        memcpy(buf, line, len);
        buf[len] = '\0';
        if (strncmp(buf, "DMA", 3) == 0 || strncmp(buf, "BDMA", 4) == 0 || strncmp(buf, "MDMA", 4) == 0 ||
            strstr(buf, "_RX.Stream=") != NULL || strstr(buf, "_TX.Stream=") != NULL ||
            strstr(buf, "DMA_CIRCULAR") != NULL || strstr(buf, "DOUBLE_BUFFER") != NULL ||
            strstr(buf, "CIRCULAR") != NULL || strstr(buf, "NVIC.DMA") != NULL ||
            (strncmp(buf, "Mcu.IP", 6) == 0 && strstr(buf, "=DMA") != NULL) ||
            (strncmp(buf, "Mcu.IP", 6) == 0 && strstr(buf, "=BDMA") != NULL)) {
            n++;
        }
        if (end == NULL) {
            break;
        }
        line = end + 1;
    }
    return n;
}

static const char *const idle_words[] = {
    "ReceiveToIdle", "RxEventCallback", "HAL_UARTEx_RxEvent", "IDLEIE", "IDLECF", "UART_CLEAR_IDLEF",
};

static unsigned int idle_violations(const char *text)
{
    unsigned int n = count_idle_identifiers(text);
    unsigned int i;

    for (i = 0u; i < sizeof(idle_words) / sizeof(idle_words[0]); i++) {
        n += count_substr(text, idle_words[i]);
    }
    return n;
}

/* Every use of the index of the store object 2010h that is not the guard's refusal (the comparison "index == 0x2010u"). */
static unsigned int store_object_violations(const char *text)
{
    return count_substr(text, "0x2010") - count_substr(text, "index == 0x2010u");
}

/* Every use of the index of the controlword 6040h that is not the guard's refusal: the controlword is built by one sender only (board_drive_controlword_frame, which writes the
 * index as two bytes and sends four values), and nothing else in the image names the object. */
static unsigned int controlword_object_violations(const char *text)
{
    return count_substr(text, "0x6040") - count_substr(text, "index == 0x6040u");
}

static const char *const adc_source_words[] = {
    "HAL_ADC_Start_DMA", "HAL_ADC_Start_IT", "HAL_ADCEx_MultiModeStart_DMA", "ADC_CONVERSIONDATA_DMA",
    "ADC_CONVERSIONDATA_DR_", "DMAContinuousRequests", "HAL_ADC_ConvCpltCallback", "HAL_ADCEx_InjectedStart",
    "ContinuousConvMode = ENABLE", "ADC_SCAN_ENABLE", "ADC_EXTERNALTRIGCONV_T", "ADC_EXTERNALTRIG_",
    "OversamplingMode = ENABLE", "ADC_CHANNEL_10", "ADC_REGULAR_RANK_2",
};

static unsigned int adc_source_violations(const char *text)
{
    unsigned int n = 0u;
    unsigned int i;

    for (i = 0u; i < sizeof(adc_source_words) / sizeof(adc_source_words[0]); i++) {
        n += count_substr(text, adc_source_words[i]);
    }
    return n;
}

/* A line of the .ioc that makes the ADC continuous, DMA-driven, scanned or oversampled. */
static unsigned int adc_ioc_violations(const char *ioc)
{
    unsigned int n = 0u;

    n += count_substr(ioc, "ADC1.ContinuousConvMode=ENABLE");
    n += count_substr(ioc, "ADC1.ConversionDataManagement=ADC_CONVERSIONDATA_DMA");
    n += count_substr(ioc, "ADC1.ConversionDataManagement=ADC_CONVERSIONDATA_DR_");
    n += count_substr(ioc, "ADC1.ScanConvMode=ADC_SCAN_ENABLE");
    n += count_substr(ioc, "ADC1.OversamplingMode=ENABLE");
    n += count_substr(ioc, "ADC1.DMAContinuousRequests");
    n += count_substr(ioc, "ADC1.ExternalTrigConv=");
    return n;
}

/* Walk the image source directories. */

typedef unsigned int (*file_rule_t)(const char *text);

static unsigned int walk(const char *dir, file_rule_t rule, unsigned int *files)
{
    DIR *d = opendir(dir);
    struct dirent *e;
    unsigned int n = 0u;

    if (d == NULL) {
        return 0u;
    }
    while ((e = readdir(d)) != NULL) {
        char path[1024];
        struct stat st;
        size_t len;

        if (e->d_name[0] == '.') {
            continue;
        }
        (void)snprintf(path, sizeof(path), "%s/%s", dir, e->d_name);
        if (stat(path, &st) != 0) {
            continue;
        }
        len = strlen(e->d_name);
        if (S_ISDIR(st.st_mode)) {
            n += walk(path, rule, files);
        } else if (len > 2u && (strcmp(e->d_name + len - 2u, ".c") == 0 || strcmp(e->d_name + len - 2u, ".h") == 0)) {
            char *text = read_file(path);

            if (text != NULL) {
                unsigned int v;

                strip_comments(text);
                v = rule(text);
                if (v != 0u) {
                    (void)fprintf(stderr, "rule violated in %s: %u\n", path, v);
                }
                n += v;
                (*files)++;
                free(text);
            }
        }
    }
    (void)closedir(d);
    return n;
}

/* The image sources: the board port, the generated code (not the vendored Drivers) and the portable
 * transport. */
static unsigned int scan_image(file_rule_t rule, unsigned int *files)
{
    static const char *const dirs[] = {OAMR_BOARD_DIR "App", OAMR_BOARD_DIR "Core", OAMR_BOARD_DIR "Config",
                                       OAMR_REPO_DIR "firmware/transport"};
    unsigned int n = 0u;
    unsigned int i;

    *files = 0u;
    for (i = 0u; i < sizeof(dirs) / sizeof(dirs[0]); i++) {
        n += walk(dirs[i], rule, files);
    }
    return n;
}

static void test_rules_see_what_they_forbid(void)
{
    char sample[256];

    CHECK(dma_source_violations("hdma.Init.Mode = DMA_CIRCULAR;") == 1u);
    CHECK(dma_source_violations("hdma.Init.Mode = DMA_DOUBLE_BUFFER_M0;") == 1u);
    CHECK(dma_source_violations("hdma->Instance->CR |= DMA_IT_HT;") == 1u);
    CHECK(dma_source_violations("__HAL_DMA_ENABLE_IT(h, DMA_IT_HT);") == 1u);
    CHECK(dma_source_violations("hdma->Instance->CR |= DMA_SxCR_HTIE | DMA_SxCR_CIRC;") == 2u);
    CHECK(dma_source_violations("void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *h)") == 1u);
    CHECK(dma_source_violations("HAL_UART_Receive_DMA(&huart2, buf, 64);") == 1u);
    CHECK(dma_source_violations("DMA_HandleTypeDef hdma_usart2_rx;") == 1u);
    CHECK(dma_source_violations("hdma_uart4_rx.Instance = DMA1_Stream0;") == 2u);
    (void)snprintf(sample, sizeof(sample), "int a; /* DMA_CIRCULAR */ int b; // DMA_IT_HT\nint c;\n");
    strip_comments(sample);
    CHECK(dma_source_violations(sample) == 0u);
    (void)snprintf(sample, sizeof(sample), "const char *s = \"/* not a comment */ DMA_CIRCULAR\";\n");
    strip_comments(sample);
    CHECK(dma_source_violations(sample) == 1u);

    CHECK(dma_ioc_violations("DMA1.Stream0.Mode=DMA_CIRCULAR\n") >= 1u);
    CHECK(dma_ioc_violations("DMA1.Stream0.Mode=DMA_DOUBLE_BUFFER_M0\n") >= 1u);
    CHECK(dma_ioc_violations("BDMA.Request0=UART5_RX\n") == 1u);
    CHECK(dma_ioc_violations("USART2_RX.Stream=DMA1_Stream0\n") == 1u);
    CHECK(dma_ioc_violations("NVIC.DMA1_Stream0_IRQn=true\\:5\\:0\n") == 1u);
    CHECK(dma_ioc_violations("Mcu.IP11=DMA1\n") == 1u);
    CHECK(dma_ioc_violations("Mcu.IP11=SPI4\nUSART3.BaudRate=115200\nMcu.IP4=FDCAN2\n") == 0u);

    CHECK(idle_violations("huart.Instance->CR1 |= USART_CR1_IDLEIE;") >= 1u);
    CHECK(idle_violations("__HAL_UART_ENABLE_IT(&huart2, UART_IT_IDLE);") == 1u);
    CHECK(idle_violations("if (isr & USART_ISR_IDLE) {}") == 1u);
    CHECK(idle_violations("HAL_UARTEx_ReceiveToIdle_DMA(&huart2, b, 8);") >= 1u);
    CHECK(idle_violations("void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *h, uint16_t n)") >= 1u);
    CHECK(idle_violations("huart.Instance->ICR = USART_ICR_IDLECF;") >= 1u);
    /* the SPI idleness fields and lower-case words are not the UART IDLE flag */
    CHECK(idle_violations("hspi4.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;") == 0u);
    CHECK(idle_violations("static int idle_count;") == 0u);
}

static void test_adc_rules_see_what_they_forbid(void)
{
    CHECK(adc_source_violations("HAL_ADC_Start_DMA(&hadc1, buf, 16);") == 1u);
    CHECK(adc_source_violations("HAL_ADC_Start_IT(&hadc1);") == 1u);
    CHECK(adc_source_violations("hadc1.Init.ContinuousConvMode = ENABLE;") == 1u);
    CHECK(adc_source_violations("hadc1.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DMA_CIRCULAR;") == 1u);
    CHECK(adc_source_violations("hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;") == 1u);
    CHECK(adc_source_violations("hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T1_CC1;") == 1u);
    CHECK(adc_source_violations("sConfig.Channel = ADC_CHANNEL_10;") == 1u);
    CHECK(adc_source_violations("HAL_ADC_Start(&hadc1); HAL_ADC_PollForConversion(&hadc1, 2);") == 0u);
    CHECK(adc_ioc_violations("ADC1.ContinuousConvMode=ENABLE\n") == 1u);
    CHECK(adc_ioc_violations("ADC1.ConversionDataManagement=ADC_CONVERSIONDATA_DMA_ONESHOT\n") == 1u);
    CHECK(adc_ioc_violations("ADC1.ScanConvMode=ADC_SCAN_ENABLE\n") == 1u);
    CHECK(adc_ioc_violations("ADC1.ExternalTrigConv=ADC_EXTERNALTRIG_T1_CC1\n") == 1u);
    CHECK(adc_ioc_violations("ADC1.ConversionDataManagement=ADC_CONVERSIONDATA_DR\nADC1.ScanConvMode=ADC_SCAN_DISABLE\n") == 0u);
}

static void test_adc_is_a_software_started_polled_single_conversion_averaged_in_firmware(void)
{
    char *ioc = read_file(OAMR_IOC_PATH);
    char *main_c = read_file(OAMR_BOARD_DIR "Core/Src/main.c");
    char *sense = read_file(OAMR_BOARD_DIR "App/Src/board_sense.c");
    unsigned int files = 0u;

    CHECK(ioc != NULL && main_c != NULL && sense != NULL);
    if (ioc == NULL || main_c == NULL || sense == NULL) {
        free(ioc);
        free(main_c);
        free(sense);
        return;
    }
    /* The .ioc: single conversion of one channel, data register, end of each conversion, no DMA, no continuous. */
    CHECK(adc_ioc_violations(ioc) == 0u);
    CHECK(strstr(ioc, "ADC1.ConversionDataManagement=ADC_CONVERSIONDATA_DR\n") != NULL);
    CHECK(strstr(ioc, "ADC1.EOCSelection=ADC_EOC_SINGLE_CONV\n") != NULL);
    CHECK(strstr(ioc, "ADC1.ScanConvMode=ADC_SCAN_DISABLE\n") != NULL);
    CHECK(strstr(ioc, "ADC1.NbrOfConversion=1\n") != NULL);
    CHECK(strstr(ioc, "ADC1.Resolution=ADC_RESOLUTION_12B\n") != NULL);
    /* The generated init says the same. */
    CHECK(strstr(main_c, "hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;") != NULL);
    CHECK(strstr(main_c, "hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;") != NULL);
    CHECK(strstr(main_c, "hadc1.Init.ContinuousConvMode = DISABLE;") != NULL);
    CHECK(strstr(main_c, "hadc1.Init.DiscontinuousConvMode = DISABLE;") != NULL);
    CHECK(strstr(main_c, "hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;") != NULL);
    CHECK(strstr(main_c, "hadc1.Init.NbrOfConversion = 1;") != NULL);
    CHECK(strstr(main_c, "hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;") != NULL);
    CHECK(strstr(main_c, "hadc1.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DR;") != NULL);
    CHECK(strstr(main_c, "hadc1.Init.OversamplingMode = DISABLE;") != NULL);
    /* The reading: one start and one polled wait per conversion, N conversions, averaged in firmware. */
    CHECK(count_substr(sense, "HAL_ADC_Start(&hadc1)") == 1u);
    CHECK(count_substr(sense, "HAL_ADC_PollForConversion(&hadc1, OAMR_SENSE_CONVERSION_TIMEOUT_MS)") == 1u);
    CHECK(count_substr(sense, "HAL_ADC_GetValue(&hadc1)") == 1u);
    CHECK(strstr(sense, "n < OAMR_SENSE_AVG_SAMPLES") != NULL);
    CHECK(strstr(sense, "oamr_adc_average_to_input_mv(") != NULL);
    CHECK(OAMR_SENSE_AVG_SAMPLES == 16u);
    CHECK(OAMR_SENSE_CHANNELS == 1u);
    CHECK(OAMR_ADC_RESOLUTION_BITS == 12u);
    /* Nothing in the image starts the ADC another way. */
    CHECK(scan_image(adc_source_violations, &files) == 0u);
    CHECK(files >= 20u);
    free(ioc);
    free(main_c);
    free(sense);
}

static void test_no_dma_stream_is_circular_or_double_buffered_in_the_ioc(void)
{
    char *ioc = read_file(OAMR_IOC_PATH);

    CHECK(ioc != NULL);
    if (ioc == NULL) {
        return;
    }
    CHECK(strstr(ioc, "CIRCULAR") == NULL);
    CHECK(strstr(ioc, "DOUBLE_BUFFER") == NULL);
    /* There is no DMA stream, request or vector in the .ioc at all (the ETH MAC has its own DMA, which is
     * not a DMA controller stream and has no such keys). */
    CHECK(dma_ioc_violations(ioc) == 0u);
    free(ioc);
}

static void test_image_sources_have_no_circular_or_double_buffer_dma_or_half_transfer_interrupts(void)
{
    unsigned int files = 0u;
    unsigned int violations = scan_image(dma_source_violations, &files);

    CHECK(files >= 20u); /* the scan found the sources */
    CHECK(violations == 0u);
}

static void test_no_image_source_can_write_the_store_object(void)
{
    unsigned int files = 0u;

    /* The rule sees a use of the store object's index in any hexadecimal spelling, and lets the guard's refusal through. */
    CHECK(store_object_violations("if (index == 0x2010u) { return BLOCKED; }") == 0u);
    CHECK(store_object_violations("encode_download_expedited(node, 0x2010u, 0x00u, v, 2u, &f);") == 1u);
    CHECK(store_object_violations("uint16_t i = 0x2010;") == 1u);
    CHECK(store_object_violations("static const pin_t p = {0x2010u, 0u, 2u};") == 1u);
    CHECK(scan_image(store_object_violations, &files) == 0u);
    CHECK(files >= 20u);
}

static void test_no_image_source_names_the_controlword_except_the_guard(void)
{
    unsigned int files = 0u;

    CHECK(controlword_object_violations("if (index == 0x6040u) { return BLOCKED; }") == 0u);
    CHECK(controlword_object_violations("encode_download_expedited(node, 0x6040u, 0x00u, v, 2u, &f);") == 1u);
    CHECK(controlword_object_violations("uint16_t i = 0x6040;") == 1u);
    CHECK(scan_image(controlword_object_violations, &files) == 0u);
    CHECK(files >= 20u);
}

static void test_image_sources_never_use_the_uart_idle_flag(void)
{
    unsigned int files = 0u;
    unsigned int violations = scan_image(idle_violations, &files);

    CHECK(files >= 20u);
    CHECK(violations == 0u);
}

int main(void)
{
    RUN(test_rules_see_what_they_forbid);
    RUN(test_no_image_source_can_write_the_store_object);
    RUN(test_no_image_source_names_the_controlword_except_the_guard);
    RUN(test_adc_rules_see_what_they_forbid);
    RUN(test_adc_is_a_software_started_polled_single_conversion_averaged_in_firmware);
    RUN(test_no_dma_stream_is_circular_or_double_buffered_in_the_ioc);
    RUN(test_image_sources_have_no_circular_or_double_buffer_dma_or_half_transfer_interrupts);
    RUN(test_image_sources_never_use_the_uart_idle_flag);
    return TEST_END();
}
