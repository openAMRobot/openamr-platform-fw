/* SPDX-License-Identifier: MIT */
#include "app_imu.h"
#include "main.h"

#define IMU_POLL_US UINT64_C(5000)
#define IMU_MAX_AGE_US UINT64_C(100000)
#define IMU_RETRY_US UINT64_C(1000000)
#define IMU_SPI_TIMEOUT_MS 2U

extern SPI_HandleTypeDef hspi4;

static oamr_icm_t imu;
static oamr_icm_result_t init_result = OAMR_ICM_NOT_CONFIGURED;
static uint64_t next_poll_us;
static uint64_t configured_us;

static bool spi_transfer(void *ctx, const uint8_t *tx, uint8_t *rx, size_t len)
{
  (void)ctx;
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET);
  HAL_StatusTypeDef result = HAL_SPI_TransmitReceive(&hspi4, tx, rx, (uint16_t)len,
                                                     IMU_SPI_TIMEOUT_MS);
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);
  return result == HAL_OK;
}

static void spi_delay(void *ctx, uint32_t us)
{
  (void)ctx;
  HAL_Delay((us + 999U) / 1000U);
}

void app_imu_poll(uint64_t now_us)
{
  static const oamr_icm_spi_t bus = {spi_transfer, spi_delay, NULL};
  /* Provisional laboratory profile, DS-000347 rev 1.6 pp. 35–36. */
  static const oamr_icm_config_t config = {
    OAMR_ICM_GYRO_FS_2000DPS, OAMR_ICM_ACCEL_FS_16G, 0x08U
  };

  if (now_us < next_poll_us)
  {
    return;
  }
  if (!imu.configured)
  {
    init_result = oamr_icm_init(&imu, &bus, &config);
    if (init_result != OAMR_ICM_OK)
    {
      next_poll_us = now_us + IMU_RETRY_US;
      return;
    }
    configured_us = now_us;
  }
  next_poll_us = now_us + IMU_POLL_US;
  (void)oamr_icm_poll(&imu, now_us);
}

oamr_bs_sensor_t app_imu_snapshot(uint64_t now_us, oamr_icm_sample_t *sample)
{
  oamr_bs_sensor_t result = {0};
  *sample = (oamr_icm_sample_t){0};
  if (!imu.configured)
  {
    const bool absent = init_result == OAMR_ICM_NOT_CONFIGURED ||
      (init_result == OAMR_ICM_WRONG_ID && (imu.who_am_i == 0U || imu.who_am_i == 0xFFU));
    result.state = absent ? OAMR_BS_INPUT_ABSENT : OAMR_BS_INPUT_FAULT;
  }
  else if (imu.counters.consecutive_bad != 0U)
  {
    result.state = OAMR_BS_INPUT_FAULT;
  }
  else
  {
    uint64_t reference_us = imu.latest.valid ? imu.latest.stamp_us : configured_us;
    result.age_us = now_us >= reference_us ? now_us - reference_us : UINT64_MAX;
    if (result.age_us > IMU_MAX_AGE_US)
    {
      result.state = OAMR_BS_INPUT_STALE;
    }
    else if (!imu.latest.valid)
    {
      result.state = OAMR_BS_INPUT_NO_DATA;
    }
    else
    {
      result.state = OAMR_BS_INPUT_FRESH;
      *sample = imu.latest;
    }
  }
  return result;
}
