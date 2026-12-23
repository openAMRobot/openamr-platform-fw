#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""A small ROS 2 node for the Renode tests of the micro-ROS client of the base controller (tests/renode/robot/oamr_boot.robot, tag uros).

It is the host side of the test: it subscribes /base/status and /base/aux_status (reliable, transient-local, depth 1: the QoS of the publisher), writes one JSON line per message
to --out, and publishes what the control file asks for: /cmd_vel (Twist, 20 Hz), /base/host_heartbeat (a counter that increases at 20 Hz) and /base/enable_request (the counter
value that the host wants, repeated at 2 Hz: the same value again is not a new request). The control file is JSON, read when its modification time changes:

  {"cmd_vel": [linear_mps, angular_rps] or null, "heartbeat": true or false, "enable": counter or null, "fault_reset": counter or null}

Nothing here is firmware and nothing in the firmware knows this node.
"""
import argparse
import json
import os
import time

import rclpy
from geometry_msgs.msg import Twist
from openamr_base_msgs.msg import BaseAuxStatus, BaseStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import UInt32


class Probe(Node):
    def __init__(self, out_path, control_path):
        super().__init__("oamr_probe")
        latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=100)  # the contract's depth is 1 for the publisher; the probe's queue is deep so that a message that the probe's executor did not take in time is not read as a loss of the controller
        reliable = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)
        sensor = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1)
        self.out = open(out_path, "a", buffering=1)
        self.control_path = control_path
        self.control = {"cmd_vel": None, "heartbeat": False, "enable": None, "fault_reset": None}
        self.control_mtime = 0.0
        self.heartbeat = 0
        self.last_enable_publish = 0.0
        self.last_fault_reset_publish = 0.0
        self.create_subscription(BaseStatus, "/base/status", self.on_status, latched)
        self.create_subscription(BaseAuxStatus, "/base/aux_status", self.on_aux, latched)
        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", sensor)
        self.pub_hb = self.create_publisher(UInt32, "/base/host_heartbeat", reliable)
        self.pub_enable = self.create_publisher(UInt32, "/base/enable_request", reliable)
        self.pub_fault_reset = self.create_publisher(UInt32, "/base/fault_reset_request", reliable)
        self.create_timer(0.05, self.tick)
        self.write({"event": "start"})

    def write(self, record):
        record["t"] = time.monotonic()
        self.out.write(json.dumps(record) + "\n")

    def on_status(self, m):
        self.write({"topic": "status", "seq": int(m.sequence), "boot_id": int(m.boot_id), "mono_us": int(m.monotonic_us),
                    "contract_version": int(m.contract_version), "controller_id": m.controller_id, "firmware_version": m.firmware_version,
                    "state": int(m.state), "operating_state": int(m.operating_state), "command_acceptance": int(m.command_acceptance),
                    "host_link": int(m.host_link), "safety_ok": int(m.safety_ok), "n_faults": len(m.faults),
                    "first_reason": int(m.first_reason), "reason_mask": int(m.reason_mask), "applied_command_state": int(m.applied_command_state),
                    "applied_linear": float(m.applied_linear_x_mps), "applied_angular": float(m.applied_angular_z_radps),
                    "n_subsystems": len(m.subsystems), "n_constraints": len(m.constraints), "reset_cause": int(m.reset_cause),
                    "fault_codes": [int(f.code) for f in m.faults]})

    def on_aux(self, m):
        self.write({"topic": "aux", "seq": int(m.sequence), "boot_id": int(m.boot_id), "mono_us": int(m.monotonic_us),
                    "contract_version": int(m.contract_version), "lift_permit": int(m.lift_permit),
                    "lift_permit_reason_code": int(m.lift_permit_reason_code), "lift_permit_max_age_ms": int(m.lift_permit_max_age_ms)})

    def read_control(self):
        try:
            mtime = os.stat(self.control_path).st_mtime
        except OSError:
            return
        if mtime != self.control_mtime:
            try:
                with open(self.control_path) as f:
                    self.control = json.load(f)
                self.control_mtime = mtime
                self.write({"event": "control", "control": self.control})
            except (OSError, ValueError):
                pass

    def tick(self):
        self.read_control()
        c = self.control
        if c.get("heartbeat"):
            self.heartbeat = (self.heartbeat + 1) & 0xFFFFFFFF
            self.pub_hb.publish(UInt32(data=self.heartbeat))
        if c.get("cmd_vel") is not None:
            t = Twist()
            t.linear.x = float(c["cmd_vel"][0])
            t.angular.z = float(c["cmd_vel"][1])
            self.pub_cmd.publish(t)
        if c.get("enable") is not None and time.monotonic() - self.last_enable_publish >= 0.5:
            self.last_enable_publish = time.monotonic()
            self.pub_enable.publish(UInt32(data=int(c["enable"])))
        if c.get("fault_reset") is not None and time.monotonic() - self.last_fault_reset_publish >= 0.5:
            self.last_fault_reset_publish = time.monotonic()
            self.pub_fault_reset.publish(UInt32(data=int(c["fault_reset"])))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True)
    ap.add_argument("--control", required=True)
    args = ap.parse_args()
    rclpy.init()
    node = Probe(args.out, args.control)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
