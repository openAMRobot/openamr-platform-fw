/* SPDX-License-Identifier: MIT */
#include "app_imu.h"
#include "main.h"
#include "test_harness.h"

SPI_HandleTypeDef hspi4 = {4};
static uint8_t registers[128];
static bool selected;
static bool timeout_data;
static bool stuck_ready;
static unsigned transactions;

void HAL_GPIO_WritePin(unsigned port, unsigned pin, unsigned state)
{
    CHECK(port == IMU_CS_GPIO_Port && pin == IMU_CS_Pin);
    CHECK(selected == (state == GPIO_PIN_SET));
    selected = state == GPIO_PIN_RESET;
}

HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *spi, const uint8_t *tx,
                                          uint8_t *rx, uint16_t len, uint32_t timeout)
{
    CHECK(spi == &hspi4 && selected);
    CHECK(len >= 2u && len <= 15u && timeout == 2u);
    transactions++;
    uint8_t addr = tx[0] & 0x7Fu;
    if ((tx[0] & 0x80u) != 0u) {
        for (uint16_t pos = 1u; pos < len; ++pos) {
            rx[pos] = registers[addr + pos - 1u];
            if (timeout_data && addr == OAMR_ICM_REG_TEMP_DATA1 && pos == 3u) {
                return HAL_TIMEOUT; /* a partial transfer must not become a sample */
            }
        }
        if (addr == OAMR_ICM_REG_INT_STATUS && !stuck_ready) {
            registers[addr] = 0u;
        }
    } else {
        registers[addr] = tx[1];
    }
    return HAL_OK;
}

void HAL_Delay(uint32_t delay_ms)
{
    CHECK(delay_ms == 1u && !selected);
}

static void candidate_board_stream_loses_and_recovers_validity(void)
{
    oamr_icm_sample_t sample;
    app_imu_poll(1u);
    CHECK(app_imu_snapshot(1u, &sample).state == OAMR_BS_INPUT_ABSENT);
    CHECK(!sample.valid && !selected);
    registers[OAMR_ICM_REG_WHO_AM_I] = 0x48u;
    app_imu_poll(1000001u);
    CHECK(app_imu_snapshot(1000001u, &sample).state == OAMR_BS_INPUT_FAULT);
    CHECK(!sample.valid);
    unsigned attempts = transactions;
    app_imu_poll(1005001u);
    CHECK(transactions == attempts);

    registers[OAMR_ICM_REG_WHO_AM_I] = 0x47u;
    app_imu_poll(2000001u);
    CHECK(app_imu_snapshot(2000001u, &sample).state == OAMR_BS_INPUT_NO_DATA);
    registers[OAMR_ICM_REG_INT_STATUS] = OAMR_ICM_DATA_RDY_INT;
    app_imu_poll(2005001u);
    CHECK(app_imu_snapshot(2005001u, &sample).state == OAMR_BS_INPUT_FRESH);
    CHECK(sample.valid && sample.stamp_us == 2005001u);
    app_imu_poll(2105002u); /* ready stays low, so the former sample expires */
    CHECK(app_imu_snapshot(2105002u, &sample).state == OAMR_BS_INPUT_STALE);
    CHECK(!sample.valid);

    registers[OAMR_ICM_REG_INT_STATUS] = OAMR_ICM_DATA_RDY_INT;
    stuck_ready = true;
    app_imu_poll(2110002u);
    CHECK(app_imu_snapshot(2110002u, &sample).state == OAMR_BS_INPUT_FAULT);
    CHECK(!sample.valid);

    stuck_ready = false;
    timeout_data = true;
    app_imu_poll(2115002u);
    CHECK(app_imu_snapshot(2115002u, &sample).state == OAMR_BS_INPUT_FAULT);
    CHECK(!sample.valid && !selected);

    timeout_data = false;
    registers[OAMR_ICM_REG_INT_STATUS] = OAMR_ICM_DATA_RDY_INT;
    app_imu_poll(2120002u);
    CHECK(app_imu_snapshot(2120002u, &sample).state == OAMR_BS_INPUT_FRESH);
    CHECK(sample.valid && sample.stamp_us == 2120002u && !selected);
}

int main(void)
{
    RUN(candidate_board_stream_loses_and_recovers_validity);
    return TEST_END();
}
