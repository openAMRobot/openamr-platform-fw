/* SPDX-License-Identifier: MIT */
/*
 * Prints the board numbers that the Renode boot tests need, from the same headers the firmware is built from
 * (Config/oamr_clock_config.h, oamr_board_config.h, oamr_board_pins.h), one "key=value" per line. Host tool,
 * built and run by tools/renode/gen_board_vars.py; not part of the firmware image.
 */
#include "oamr_board_config.h"
#include "board_bms.h"
#include "oamr_bms_config.h"
#include "oamr_board_pins.h"
#include "oamr_base_config.h"
#include "oamr_drive_config.h"
#include "oamr_lift_config.h"

#include <stddef.h>
#include <stdio.h>

int main(void)
{
    (void)printf("hse_source=%s\n", OAMR_HSE_SOURCE_LABEL);
    (void)printf("y32_stable_us=%lu\n", (unsigned long)OAMR_Y32_STABLE_US);
    (void)printf("y32_closed_level=%lu\n", (unsigned long)OAMR_Y32_CONTACTS_CLOSED_LEVEL);
    (void)printf("uart_kernel_hz=%lu\n", (unsigned long)(OAMR_HCLK_HZ / UINT32_C(2))); /* APB1 and APB2 are HCLK / 2 */
    (void)printf("microros_uart=%s\n", OAMR_MICROROS_UART_LABEL);
    (void)printf("microros_instance=%s\n", OAMR_MICROROS_UART_INSTANCE_NAME);
    (void)printf("microros_baud=%lu\n", (unsigned long)OAMR_MICROROS_UART_BAUD);
    (void)printf("zlac_node_id=%lu\n", (unsigned long)OAMR_ZLAC_NODE_ID);
    (void)printf("zlac_comm_loss_ms=%lu\n", (unsigned long)OAMR_ZLAC_COMM_LOSS_MS);
    (void)printf("zlac_heartbeat_period_ms=%lu\n", (unsigned long)OAMR_ZLAC_HEARTBEAT_PERIOD_MS);
    (void)printf("zlac_heartbeat_timeout_us=%lu\n", (unsigned long)OAMR_ZLAC_HEARTBEAT_TIMEOUT_US);
    (void)printf("zlac_regen_3_dv=%lu\n", (unsigned long)OAMR_ZLAC_REGEN_3_DV);
    (void)printf("zlac_regen_4_dv=%lu\n", (unsigned long)OAMR_ZLAC_REGEN_4_DV);
    (void)printf("zlac_rulings_approved=%lu\n", (unsigned long)OAMR_ZLAC_RULINGS_APPROVED);
    (void)printf("zlac_sdo_timeout_us=%lu\n", (unsigned long)OAMR_ZLAC_SDO_TIMEOUT_US);
    (void)printf("bringup_test_values=%lu\n", (unsigned long)OAMR_BRINGUP_TEST_VALUES);
    (void)printf("wheel_radius_um=%lu\n", (unsigned long)OAMR_WHEEL_RADIUS_UM_VALUE);
    (void)printf("track_um=%lu\n", (unsigned long)OAMR_TRACK_UM_VALUE);
    (void)printf("encoder_counts_per_rev=%lu\n", (unsigned long)OAMR_ENCODER_COUNTS_PER_REV);
    (void)printf("wheel_left_sign=%ld\n", (long)OAMR_WHEEL_LEFT_SIGN);
    (void)printf("wheel_right_sign=%ld\n", (long)OAMR_WHEEL_RIGHT_SIGN);
    (void)printf("max_linear_mmps=%lu\n", (unsigned long)OAMR_MAX_LINEAR_MMPS_VALUE);
    (void)printf("linear_decel_mmps2=%lu\n", (unsigned long)OAMR_LINEAR_DECEL_MMPS2_VALUE);
    (void)printf("linear_accel_mmps2=%lu\n", (unsigned long)OAMR_LINEAR_ACCEL_MMPS2_VALUE);
    (void)printf("max_angular_mrps=%lu\n", (unsigned long)OAMR_MAX_ANGULAR_MRPS_VALUE);
    (void)printf("angular_accel_mrps2=%lu\n", (unsigned long)OAMR_ANGULAR_ACCEL_MRPS2_VALUE);
    (void)printf("angular_decel_mrps2=%lu\n", (unsigned long)OAMR_ANGULAR_DECEL_MRPS2_VALUE);
    (void)printf("cmd_vel_timeout_ms=%lu\n", (unsigned long)OAMR_CMD_VEL_TIMEOUT_MS_VALUE);
    (void)printf("host_hb_timeout_ms=%lu\n", (unsigned long)OAMR_HOST_HB_TIMEOUT_MS_VALUE);
    (void)printf("control_period_ms=%lu\n", (unsigned long)OAMR_CONTROL_PERIOD_MS_VALUE);
    (void)printf("enable_step_timeout_ms=%lu\n", (unsigned long)OAMR_ENABLE_STEP_TIMEOUT_MS_VALUE);
    (void)printf("ramp_max_ms=%lu\n", (unsigned long)OAMR_RAMP_MAX_MS_VALUE);
    (void)printf("disable_retry_ms=%lu\n", (unsigned long)OAMR_DISABLE_RETRY_MS_VALUE);
    (void)printf("y32_stop_budget_ms=%lu\n", (unsigned long)OAMR_Y32_STOP_BUDGET_MS);
    (void)printf("lift_node_id=%lu\n", (unsigned long)OAMR_LIFT_NODE_ID);
    (void)printf("lift_permit_cob_id=%lu\n", (unsigned long)OAMR_LIFT_PERMIT_COB_ID);
    (void)printf("lift_permit_period_ms=%lu\n", (unsigned long)OAMR_LIFT_PERMIT_PERIOD_MS);
    (void)printf("lift_permit_stale_ms=%lu\n", (unsigned long)OAMR_LIFT_PERMIT_STALE_MS);
    (void)printf("lift_hb_consumer_ms=%lu\n", (unsigned long)OAMR_LIFT_HB_CONSUMER_TIMEOUT_MS);
    (void)printf("lift_hb_producer_ms=%lu\n", (unsigned long)OAMR_LIFT_HB_PRODUCER_MS);
    (void)printf("lift_status_timeout_ms=%lu\n", (unsigned long)OAMR_LIFT_STATUS_TIMEOUT_MS);
    (void)printf("lift_nmt_retry_ms=%lu\n", (unsigned long)OAMR_LIFT_NMT_RETRY_MS);
    (void)printf("lift_unknown_hold_ms=%lu\n", (unsigned long)OAMR_LIFT_UNKNOWN_HOLD_MS);
    (void)printf("lift_stop_hold_ms=%lu\n", (unsigned long)OAMR_LIFT_STOP_HOLD_MS);
    (void)printf("lift_stop_wheel_mrpm=%lu\n", (unsigned long)OAMR_LIFT_STOP_WHEEL_MRPM);
    (void)printf("lift_wheel_stale_ms=%lu\n", (unsigned long)OAMR_LIFT_WHEEL_STALE_MS);
    (void)printf("lift_arm_stale_ms=%lu\n", (unsigned long)OAMR_LIFT_ARM_STALE_MS);
    (void)printf("lift_bench_no_arms=%lu\n", (unsigned long)(OAMR_BENCH_NO_ARMS_ON ? 1U : 0U));
    (void)printf("lift_deploy_profile=%lu\n", (unsigned long)(OAMR_DEPLOY_PROFILE_ON ? 1U : 0U));
    (void)printf("base_status_period_ms=%lu\n", (unsigned long)OAMR_BASE_STATUS_PERIOD_MS);
    (void)printf("base_aux_period_ms=%lu\n", (unsigned long)OAMR_BASE_AUX_PERIOD_MS);
    (void)printf("base_status_stale_ms=%lu\n", (unsigned long)OAMR_BASE_STATUS_STALE_MS);
    (void)printf("base_aux_stale_ms=%lu\n", (unsigned long)OAMR_BASE_AUX_STALE_MS);
    (void)printf("base_stopped_rpm_x100=%lu\n", (unsigned long)OAMR_BASE_STOPPED_RPM_X100_VALUE);
    (void)printf("base_stopped_hold_ms=%lu\n", (unsigned long)OAMR_BASE_STOPPED_HOLD_MS_VALUE);
    (void)printf("uros_tx_ring_bytes=%lu\n", (unsigned long)OAMR_UROS_TX_RING_BYTES);
    (void)printf("bms_board_number=%lu\n", (unsigned long)OAMR_BMS_BOARD_NUMBER);
    (void)printf("bms_poll_period_ms=%lu\n", (unsigned long)OAMR_BMS_POLL_PERIOD_MS);
    (void)printf("bms_stale_periods=%lu\n", (unsigned long)OAMR_BMS_STALE_PERIODS);
    (void)printf("bms_require_life=%lu\n", (unsigned long)OAMR_BMS_REQUIRE_LIFE_PROGRESS);
    (void)printf("bms_pack_max_dv=%lu\n", (unsigned long)OAMR_BMS_PACK_MAX_DV);
    (void)printf("bms_filter_id=%lu\n", (unsigned long)OAMR_CAN2_FILTER_ID);
    (void)printf("bms_filter_mask=%lu\n", (unsigned long)OAMR_CAN2_FILTER_MASK);
    (void)printf("fw6_low_battery_mv=%lu\n", (unsigned long)OAMR_FW6_LOW_BATTERY_MV);
    (void)printf("fw6_hysteresis_mv=%lu\n", (unsigned long)OAMR_FW6_HYSTERESIS_MV);
    (void)printf("fw6_disagree_mv=%lu\n", (unsigned long)OAMR_FW6_DISAGREE_MV);
    (void)printf("fw6_disagree_hysteresis_mv=%lu\n", (unsigned long)OAMR_FW6_DISAGREE_HYSTERESIS_MV);
    (void)printf("bms_record_size=%lu\n", (unsigned long)sizeof(board_bms_record_t));
    {
        const char *separator = "";

        (void)printf("bms_record=");
#define OAMR_X_BMS(name) \
    (void)printf("%s%s:%lu", separator, #name, (unsigned long)offsetof(board_bms_record_t, name)); \
    separator = ",";
        BOARD_BMS_RECORD_FIELDS(OAMR_X_BMS)
#undef OAMR_X_BMS
        (void)printf("\n");
    }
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
    (void)printf("stall_budget_ms=%lu\n", (unsigned long)OAMR_MAIN_LOOP_STALL_BUDGET_MS);
    (void)printf("transport_rx_ring_bytes=%lu\n", (unsigned long)OAMR_TRANSPORT_RX_RING_BYTES);
    (void)printf("sense=%lu,%lu,%lu,%lu\n", (unsigned long)OAMR_SENSE_R_TOP_OHM, (unsigned long)OAMR_SENSE_R_BOTTOM_OHM,
                 (unsigned long)OAMR_ADC_VREF_MV, (unsigned long)OAMR_ADC_RESOLUTION_BITS);
#define OAMR_X_ADC(name, port, pin, rank, ch, sig) \
    (void)printf("adc=%s,%c,%u,%u,%u\n", name, port, (unsigned)(pin), (unsigned)(rank), (unsigned)(ch));
    OAMR_BOARD_ADC_TABLE(OAMR_X_ADC)
#undef OAMR_X_ADC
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
