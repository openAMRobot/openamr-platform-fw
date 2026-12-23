# SPDX-License-Identifier: MIT
import json
import os
import subprocess
import tempfile
import unittest

import gen_board_vars as g

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


class BoardVars(unittest.TestCase):
    def test_default_source_numbers(self):
        b = g.parse_dump(g.build_and_run_dump(REPO, ""))
        self.assertEqual(b["hse_source"], "STLINK_MCO_8MHZ")
        self.assertEqual((b["hse_hz"], b["hse_bypass"]), (8000000, 1))
        self.assertEqual(b["sysclk_hz"], 192000000)
        self.assertEqual(b["fdcan_kernel_hz"], 48000000)
        self.assertEqual(b["pll1"], {"divm": 2, "divn": 96, "divp": 2, "divq": 8, "divr": 2, "fracn": 0})
        self.assertEqual(b["sysclk_actual_hz"], 192000000)
        self.assertEqual(b["pll1_vci_hz"], 4000000)
        self.assertEqual(b["transport_rx_ring_bytes"], 1024)
        self.assertEqual(b["sense"], {"r_top": 47000, "r_bottom": 3900, "vref_mv": 3300, "bits": 12})
        self.assertEqual(b["adc"], [{"name": "SENSE_A", "port": "A", "pin": 3, "rank": 1, "channel": 15}])

    def test_x3_source_numbers(self):
        b = g.parse_dump(g.build_and_run_dump(REPO, "X3_25MHZ"))
        self.assertEqual(b["hse_source"], "X3_25MHZ")
        self.assertEqual((b["hse_hz"], b["hse_bypass"]), (25000000, 0))
        self.assertEqual(b["sysclk_hz"], 192000000)
        self.assertEqual(b["fdcan_kernel_hz"], 48000000)
        self.assertEqual(b["pll1"], {"divm": 2, "divn": 30, "divp": 2, "divq": 8, "divr": 2, "fracn": 5898})
        self.assertEqual(b["pll1_vci_hz"], 12500000)
        self.assertEqual(b["sysclk_actual_hz"], 191999816)  # 12.5 MHz x (30 + 5898 / 8192) / 2, whole hertz

    def test_microros_uart_follows_the_build(self):
        b = g.parse_dump(g.build_and_run_dump(REPO, ""))
        self.assertEqual((b["microros_uart"], b["microros_instance"], b["microros_baud"]), ("BENCH_USART3_VCP", "USART3", 115200))
        b = g.parse_dump(g.build_and_run_dump(REPO, "", microros_uart="BENCH"))
        self.assertEqual(b["microros_instance"], "USART3")
        b = g.parse_dump(g.build_and_run_dump(REPO, "", microros_uart="ROBOT"))
        self.assertEqual((b["microros_uart"], b["microros_instance"], b["microros_baud"]), ("ROBOT_UART9_PD14_PD15", "UART9", 115200))
        with self.assertRaises(ValueError):
            g.build_and_run_dump(REPO, "", microros_uart="USB")
        b = g.parse_dump(g.build_and_run_dump(REPO, "", microros_uart="ROBOT", microros_baud="921600"))
        self.assertEqual((b["microros_instance"], b["microros_baud"], b["uart_kernel_hz"]), ("UART9", 921600, 48000000))
        with self.assertRaises(ValueError):
            g.build_and_run_dump(REPO, "", microros_baud="57600")

    def test_the_entity_creation_timeout_of_the_library_is_in_the_dump(self):
        b = g.parse_dump(g.build_and_run_dump(REPO, ""))
        self.assertEqual(b["microros_entity_creation_timeout_ms"], 1000)

    def test_zlac_settings_follow_the_build(self):
        b = g.parse_dump(g.build_and_run_dump(REPO, ""))
        self.assertEqual((b["zlac_node_id"], b["zlac_comm_loss_ms"], b["zlac_heartbeat_period_ms"]), (1, 250, 100))
        self.assertEqual((b["zlac_regen_3_dv"], b["zlac_regen_4_dv"], b["zlac_heartbeat_timeout_us"]), (286, 282, 300000))
        self.assertEqual(b["zlac_rulings_approved"], 0)
        b = g.parse_dump(g.build_and_run_dump(REPO, "", zlac_comm_loss="200", zlac_regen_3="300", zlac_regen_4="295"))
        self.assertEqual((b["zlac_comm_loss_ms"], b["zlac_regen_3_dv"], b["zlac_regen_4_dv"]), (200, 300, 295))
        # Out of range or not a number: refused by the header (compile error) or by the tool.
        with self.assertRaises(subprocess.CalledProcessError):
            g.build_and_run_dump(REPO, "", zlac_comm_loss="301")
        with self.assertRaises(subprocess.CalledProcessError):
            g.build_and_run_dump(REPO, "", zlac_regen_3="199")
        with self.assertRaises(subprocess.CalledProcessError):
            g.build_and_run_dump(REPO, "", zlac_regen_4="501")
        with self.assertRaises(ValueError):
            g.build_and_run_dump(REPO, "", zlac_regen_4="28v")

    def test_motion_settings_and_the_test_values_switch(self):
        b = g.parse_dump(g.build_and_run_dump(REPO, ""))
        # Defaults: no geometry, no counts, no angular or acceleration limit (unset), the owner's ceiling, deceleration and watchdogs.
        self.assertEqual((b["bringup_test_values"], b["wheel_radius_um"], b["track_um"], b["encoder_counts_per_rev"]), (0, 0, 0, 0))
        self.assertEqual((b["linear_accel_mmps2"], b["max_angular_mrps"], b["angular_accel_mrps2"], b["angular_decel_mrps2"]), (0, 0, 0, 0))
        self.assertEqual((b["max_linear_mmps"], b["linear_decel_mmps2"]), (300, 1500))
        self.assertEqual((b["cmd_vel_timeout_ms"], b["host_hb_timeout_ms"], b["y32_stop_budget_ms"]), (200, 500, 50))
        b = g.parse_dump(g.build_and_run_dump(REPO, "", defines=["OAMR_BRINGUP_TEST_VALUES=1", "OAMR_ZLAC_RULINGS_APPROVED=1"]))
        self.assertEqual((b["bringup_test_values"], b["zlac_rulings_approved"]), (1, 1))
        self.assertEqual((b["wheel_radius_um"], b["track_um"], b["encoder_counts_per_rev"]), (100000, 460000, 4096))
        # A setting given on its own wins over the test value.
        b = g.parse_dump(g.build_and_run_dump(REPO, "", defines=["OAMR_BRINGUP_TEST_VALUES=1", "OAMR_WHEEL_RADIUS_UM=80000"]))
        self.assertEqual(b["wheel_radius_um"], 80000)
        with self.assertRaises(subprocess.CalledProcessError):
            g.build_and_run_dump(REPO, "", defines=["OAMR_MAX_LINEAR_MMPS=501"])
        with self.assertRaises(subprocess.CalledProcessError):
            g.build_and_run_dump(REPO, "", defines=["OAMR_ZLAC_RULINGS_APPROVED=2"])
        with self.assertRaises(ValueError):
            g.build_and_run_dump(REPO, "", defines=["not a define"])

    def test_a_release_image_refuses_the_trial_regen_defaults_unless_acknowledged(self):
        # Owner, 18 Dec (E28): 286/282 (28.6 V / 28.2 V) are H-06b TRIAL values that exceed the 28 V maximum of the 24 V arms.
        with self.assertRaises(subprocess.CalledProcessError):
            g.build_and_run_dump(REPO, "", defines=["OAMR_RELEASE_IMAGE=1"])
        with self.assertRaises(subprocess.CalledProcessError):
            g.build_and_run_dump(REPO, "", defines=["OAMR_RELEASE_IMAGE=2"])
        with self.assertRaises(subprocess.CalledProcessError):
            g.build_and_run_dump(REPO, "", defines=["OAMR_RELEASE_IMAGE=1", "OAMR_ZLAC_REGEN_TRIAL_ARMS_DISCONNECTED=2"])
        # The acknowledgement of the trial (arms disconnected), explicit settings, and a build that is not a release image are accepted.
        g.build_and_run_dump(REPO, "", defines=["OAMR_RELEASE_IMAGE=1", "OAMR_ZLAC_REGEN_TRIAL_ARMS_DISCONNECTED=1"])
        g.build_and_run_dump(REPO, "", zlac_regen_3="300", zlac_regen_4="295", defines=["OAMR_RELEASE_IMAGE=1"])
        g.build_and_run_dump(REPO, "", defines=["OAMR_RELEASE_IMAGE=1", "OAMR_BRINGUP_TEST_VALUES=1"])
        g.build_and_run_dump(REPO, "")

    def test_bms_settings_follow_the_build(self):
        b = g.parse_dump(g.build_and_run_dump(REPO, ""))
        self.assertEqual((b["bms_board_number"], b["bms_poll_period_ms"], b["bms_stale_periods"], b["bms_require_life"]), (1, 1000, 3, 0))  # the Life-counter rule is OFF by default (owner, 18 Dec)
        self.assertEqual((b["fw6_low_battery_mv"], b["fw6_hysteresis_mv"], b["fw6_disagree_mv"], b["fw6_disagree_hysteresis_mv"]),
                         (22400, 500, 1000, 200))
        self.assertEqual((b["bms_filter_id"], b["bms_filter_mask"]), (0x04008001, 0x1F00FFFF))
        # The record of the BMS module: all 32-bit words, offsets from the firmware's own header, in order.
        rec = b["bms_record"]
        self.assertEqual(b["bms_record_size"], 4 * len(rec))
        self.assertEqual((rec["magic"], rec["version"], rec["size_bytes"]), (0, 4, 8))
        self.assertEqual(sorted(rec.values()), list(range(0, 4 * len(rec), 4)))
        for name in ("pack_dv", "fw6_faults", "fw6_inhibit", "progress_us_lo", "now_us_hi", "id0e", "fault_page2_4_6"):
            self.assertIn(name, rec)
        b = g.parse_dump(g.build_and_run_dump(REPO, "", defines=["OAMR_BMS_BOARD_NUMBER=2", "OAMR_BMS_POLL_PERIOD_MS=500",
                                                                  "OAMR_BMS_STALE_PERIODS=4", "OAMR_FW6_LOW_BATTERY_MV=23000",
                                                                  "OAMR_FW6_HYSTERESIS_MV=600", "OAMR_BMS_REQUIRE_LIFE_PROGRESS=1"]))
        self.assertEqual((b["bms_board_number"], b["bms_poll_period_ms"], b["bms_stale_periods"], b["bms_require_life"]), (2, 500, 4, 1))
        self.assertEqual((b["fw6_low_battery_mv"], b["fw6_hysteresis_mv"]), (23000, 600))
        self.assertEqual(b["bms_filter_id"], 0x04008002)
        # Out of range: refused by the header (compile error), never below 22.4 V.
        for defines in (["OAMR_FW6_LOW_BATTERY_MV=22399"], ["OAMR_FW6_LOW_BATTERY_MV=0"], ["OAMR_BMS_BOARD_NUMBER=0"],
                        ["OAMR_BMS_BOARD_NUMBER=128"], ["OAMR_BMS_POLL_PERIOD_MS=99"], ["OAMR_BMS_POLL_PERIOD_MS=10001"],
                        ["OAMR_BMS_STALE_PERIODS=0"], ["OAMR_BMS_REQUIRE_LIFE_PROGRESS=2"], ["OAMR_BMS_STALE_PERIODS=11"], ["OAMR_FW6_HYSTERESIS_MV=5001"],
                        ["OAMR_FW6_LOW_BATTERY_MV=27600", "OAMR_FW6_HYSTERESIS_MV=500"]):
            with self.assertRaises(subprocess.CalledProcessError, msg=str(defines)):
                g.build_and_run_dump(REPO, "", defines=defines)
        with self.assertRaises(ValueError):
            g.build_and_run_dump(REPO, "", defines=["OAMR_BMS_BOARD_NUMBER=1v"])
        g.build_and_run_dump(REPO, "", defines=["OAMR_FW6_LOW_BATTERY_MV=22400"])  # the floor itself is accepted

    def test_daly_is_declared_on_the_board_number(self):
        b = g.parse_dump(g.build_and_run_dump(REPO, "", defines=["OAMR_BMS_BOARD_NUMBER=5"]))
        text = g.board_repl(b, "/x/stm32h723.repl")
        self.assertIn("daly: Miscellaneous.OamrDalyModel @ sysbus", text)
        self.assertIn("boardNumber: 5", text)
        self.assertIn("zlac: Miscellaneous.OamrZlacModel @ sysbus", text)

    def test_lift_settings_and_the_profiles_follow_the_build(self):
        b = g.parse_dump(g.build_and_run_dump(REPO, ""))
        self.assertEqual((b["lift_node_id"], b["lift_permit_cob_id"], b["lift_permit_period_ms"], b["lift_permit_stale_ms"]), (16, 0x410, 50, 200))
        self.assertEqual((b["lift_hb_consumer_ms"], b["lift_hb_producer_ms"], b["lift_status_timeout_ms"]), (300, 100, 300))
        self.assertEqual(b["lift_aux_max_age_ms"], 200 + 200)  # CTL-017's stale time plus one /base/aux_status period
        self.assertNotIn("lift_stop_hold_ms", b)  # base_stopped has one rule and one setting (base_stopped_hold_ms)
        self.assertEqual((b["lift_bench_no_arms"], b["lift_deploy_profile"]), (0, 0))
        b = g.parse_dump(g.build_and_run_dump(REPO, "", defines=["OAMR_DEPLOY_PROFILE=1"]))
        self.assertEqual((b["lift_bench_no_arms"], b["lift_deploy_profile"]), (0, 1))
        b = g.parse_dump(g.build_and_run_dump(REPO, "", defines=["OAMR_BENCH_NO_ARMS=1"]))
        self.assertEqual((b["lift_bench_no_arms"], b["lift_deploy_profile"]), (1, 0))
        b = g.parse_dump(g.build_and_run_dump(REPO, "", defines=["OAMR_LIFT_PERMIT_PERIOD_MS=40", "OAMR_LIFT_PERMIT_STALE_MS=160"]))
        self.assertEqual((b["lift_permit_period_ms"], b["lift_permit_stale_ms"]), (40, 160))
        # The bench profile is refused in a deploy build; a stale time under two periods is refused.
        with self.assertRaises(subprocess.CalledProcessError):
            g.build_and_run_dump(REPO, "", defines=["OAMR_BENCH_NO_ARMS=1", "OAMR_DEPLOY_PROFILE=1"])
        with self.assertRaises(subprocess.CalledProcessError):
            g.build_and_run_dump(REPO, "", defines=["OAMR_LIFT_PERMIT_STALE_MS=80"])

    def test_the_board_platform_declares_the_lift_node_and_the_arm_feeder(self):
        b = g.parse_dump(g.build_and_run_dump(REPO, ""))
        repl = g.board_repl(b, "/x/stm32h723.repl")
        self.assertIn("ctl017: Miscellaneous.OamrCtl017Model @ sysbus\n    nodeId: 16", repl)
        self.assertIn("arms: Miscellaneous.OamrArmFeeder @ sysbus", repl)

    def test_unknown_source_is_refused(self):
        with self.assertRaises(ValueError):
            g.build_and_run_dump(REPO, "X4")

    def test_watchdog_and_outputs(self):
        b = g.parse_dump(g.build_and_run_dump(REPO, ""))
        self.assertEqual((b["iwdg_pr_code"], b["iwdg_run_reload"], b["iwdg_run_timeout_ms"]), (1, 399, 100))
        names = [o["name"] for o in b["outputs"]]
        self.assertIn("RESERVED_OUT_PG0", names)
        self.assertIn("RESERVED_OUT_PG1", names)
        by = {o["name"]: o for o in b["outputs"]}
        self.assertEqual((by["RESERVED_OUT_PG0"]["port"], by["RESERVED_OUT_PG0"]["pin"], by["RESERVED_OUT_PG0"]["inactive"]), ("G", 0, 0))
        self.assertEqual((by["RESERVED_OUT_PG1"]["port"], by["RESERVED_OUT_PG1"]["pin"], by["RESERVED_OUT_PG1"]["inactive"]), ("G", 1, 0))
        self.assertEqual(by["IMU_CS_N"]["inactive"], 1)  # the one active-low output
        self.assertNotIn("contact_sense", b)  # the stop and RESET contact inputs are gone (Architecture E)
        self.assertEqual([i["name"] for i in b["inputs"]], ["IMU_INT1_IN", "Y32_IN"])
        y32 = b["inputs"][1]
        self.assertEqual((y32["port"], y32["pin"], y32["pull"]), ("C", 8, 1))  # PC8, internal pull-up (the opto front end)
        self.assertEqual(b["y32_stable_us"], 10000)
        self.assertEqual(b["y32_closed_level"], 0)  # PC8 low = Y32 high = contacts closed

    def test_overrides_follow_the_source_and_wire_every_output(self):
        for source, hz in (("", 8000000), ("X3_25MHZ", 25000000)):
            b = g.parse_dump(g.build_and_run_dump(REPO, source))
            text = g.board_repl(b, "/x/stm32h723.repl")
            self.assertIn('using "/x/stm32h723.repl"', text)
            self.assertIn("hseFrequency: %d" % hz, text)
            self.assertIn("numberOfPins: %d" % len(b["outputs"]), text)
            self.assertEqual(text.count("-> pins@"), len(b["outputs"]))
            self.assertIn("gpioPortG:", text)

    def test_main_writes_both_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(g.main(["--repo", REPO, "--hse-source", "X3_25MHZ", "--out", tmp]), 0)
            with open(os.path.join(tmp, "board.json")) as f:
                self.assertEqual(json.load(f)["hse_hz"], 25000000)
            self.assertTrue(os.path.exists(os.path.join(tmp, "oamr_h723_board.repl")))


if __name__ == "__main__":
    unittest.main()
