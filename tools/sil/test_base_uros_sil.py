# SPDX-License-Identifier: MIT
"""End-to-end SIL of the base controller I/O path with real micro-ROS.

Chain: ZLAC PDO emulator (vcan0) and CTL-017 emulator (vcan1) -> base_uros_sil_node
(drive core, lift link, I8 status, firmware/uros/src/uros_app.c) -> UDP -> micro-ROS agent
(docker, microros/micro-ros-agent:jazzy) -> DDS -> ROS 2 probe (docker image built from
ros:jazzy-ros-base plus openamr_base_msgs at interfaces 04981e82).

Needs: vcan0, vcan1, docker, the two images, and base_uros_sil_node built with
OAMR_UROS_HOST_DIR. Skips (does not pass) when any of them is missing.

Env: OAMR_UROS_SIL_NODE (binary), OAMR_UROS_PROBE_IMAGE (default oamr-ros-probe),
OAMR_UROS_AGENT_IMAGE (default microros/micro-ros-agent:jazzy).
"""

import json
import os
import shutil
import subprocess
import sys
import threading
import time

import can
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "can_sil"))

from ctl017_emulator import Ctl017Emulator  # noqa: E402
from zlac8015d_pdo import ZlacPdoEmulator  # noqa: E402

NODE_BIN = os.environ.get("OAMR_UROS_SIL_NODE",
                          os.path.join(HERE, "build", "base_uros_sil_node"))
PROBE = os.environ.get("OAMR_UROS_PROBE_IMAGE", "oamr-ros-probe")
AGENT = os.environ.get("OAMR_UROS_AGENT_IMAGE", "microros/micro-ros-agent:jazzy")
PORT = int(os.environ.get("OAMR_UROS_PORT", "8888"))
DRIVE_IF = "vcan0"
LIFT_IF = "vcan1"

ROS = ". /opt/ros/jazzy/setup.sh && . /ws/install/setup.sh && "


def _have_iface(name):
    return os.path.exists(f"/sys/class/net/{name}")


def _docker_image(name):
    if shutil.which("docker") is None:
        return False
    return subprocess.run(["docker", "image", "inspect", name], capture_output=True).returncode == 0


def ros(cmd, timeout=40):
    """Run a shell command in the ROS 2 probe container, return stdout."""
    r = subprocess.run(["docker", "run", "--rm", "--net", "host", "--ipc", "host", PROBE,
                        "bash", "-c", ROS + cmd], capture_output=True, text=True, timeout=timeout)
    return r.stdout + r.stderr


TYPES = {"/base/status": "openamr_base_msgs/msg/BaseStatus",
         "/base/aux_status": "openamr_base_msgs/msg/BaseAuxStatus",
         "/odom/unfiltered": "nav_msgs/msg/Odometry",
         "/imu/data_raw": "sensor_msgs/msg/Imu"}


def echo_once(topic, qos="", timeout=15):
    typ = TYPES.get(topic, "sensor_msgs/msg/Range")
    return ros(f"timeout {timeout} ros2 topic echo --once --full-length {qos} {topic} {typ}",
               timeout=timeout + 30)


class Node:
    def __init__(self):
        self.p = subprocess.Popen([NODE_BIN, "--drive-if", DRIVE_IF, "--lift-if", LIFT_IF,
                                   "--port", str(PORT)], stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                  bufsize=1)
        self.reports = []
        self.cmds = []
        self._t = threading.Thread(target=self._loop, daemon=True)
        self._t.start()

    def _loop(self):
        for line in self.p.stdout:
            try:
                d = json.loads(line)
            except ValueError:
                continue
            if "uros_state" in d:
                self.reports.append(d)
            elif "cmd_vel" in d:
                self.cmds.append(d)

    def send(self, text):
        self.p.stdin.write(text + "\n")
        self.p.stdin.flush()

    def wait_run(self, timeout=20):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.reports and self.reports[-1]["uros_state"] == "run":
                return True
            time.sleep(0.2)
        return False

    def stop(self):
        try:
            self.send("quit")
            self.p.wait(timeout=5)
        except (BrokenPipeError, subprocess.TimeoutExpired):
            self.p.kill()


class Feeder:
    """Keeps IMU and range inputs fresh from stdin."""

    def __init__(self, node, ranges=(0, 1, 2, 3, 4, 5)):
        self.node = node
        self.ranges = list(ranges)
        self._run = True
        self._t = threading.Thread(target=self._loop, daemon=True)
        self._t.start()

    def _loop(self):
        while self._run:
            try:
                self.node.send("imu 0.01 0.02 0.03 0.1 0.2 9.81")
                for i in self.ranges:
                    self.node.send(f"range {i} {1.0 + 0.1 * i:.2f}")
            except (BrokenPipeError, ValueError):
                return
            time.sleep(0.005)

    def stop(self):
        self._run = False
        self._t.join(timeout=1)


def start_agent():
    subprocess.run(["docker", "rm", "-f", "oamr_uagent"], capture_output=True)
    subprocess.run(["docker", "run", "-d", "--name", "oamr_uagent", "--net", "host", "--ipc",
                    "host", AGENT, "udp4", "--port", str(PORT)], check=True, capture_output=True)


def stop_agent():
    subprocess.run(["docker", "rm", "-f", "oamr_uagent"], capture_output=True)


@pytest.fixture(scope="module")
def world():
    missing = [what for what, ok in (
        ("vcan0", _have_iface(DRIVE_IF)), ("vcan1", _have_iface(LIFT_IF)),
        ("node binary", os.path.exists(NODE_BIN)), ("agent image", _docker_image(AGENT)),
        ("probe image", _docker_image(PROBE))) if not ok]
    if missing:
        pytest.skip("missing: " + ", ".join(missing))
    start_agent()
    dbus = can.Bus(interface="socketcan", channel=DRIVE_IF)
    lbus = can.Bus(interface="socketcan", channel=LIFT_IF)
    zlac = ZlacPdoEmulator(dbus, profile="commissioned").start()
    lift = Ctl017Emulator(lbus, operational=True).start()
    node = Node()
    assert node.wait_run(), f"no micro-ROS session: {node.reports[-3:]}"
    feeder = Feeder(node)
    time.sleep(2.0)
    yield {"node": node, "zlac": zlac, "lift": lift, "feeder": feeder, "lbus": lbus}
    feeder.stop()
    node.stop()
    lift.stop()
    zlac.stop()
    dbus.shutdown()
    lbus.shutdown()
    stop_agent()


def field(text, name):
    for line in text.splitlines():
        s = line.strip()
        if s.startswith(name + ":"):
            return s.split(":", 1)[1].strip()
    return None


def test_topics_and_types(world):
    out = ros("for i in 1 2 3 4 5 6 7 8; do o=$(ros2 topic list -t --no-daemon); "
              "echo \"$o\" | grep -q cmd_vel && echo \"$o\" | grep -q base/status && break; "
              "sleep 1; done; echo \"$o\"", timeout=60)
    for topic, typ in (("/base/status", "openamr_base_msgs/msg/BaseStatus"),
                       ("/base/aux_status", "openamr_base_msgs/msg/BaseAuxStatus"),
                       ("/odom/unfiltered", "nav_msgs/msg/Odometry"),
                       ("/imu/data_raw", "sensor_msgs/msg/Imu"),
                       ("/tof/front", "sensor_msgs/msg/Range"),
                       ("/ultrasonic/rear_right", "sensor_msgs/msg/Range"),
                       ("/cmd_vel", "geometry_msgs/msg/Twist")):
        assert f"{topic} [{typ}]" in out, out


def test_status_qos_is_reliable_transient_local(world):
    out = ros("for i in 1 2 3 4 5 6 7 8; do o=$(ros2 topic info -v --no-daemon /base/status "
              "2>&1); echo \"$o\" | grep -q RELIABLE && break; sleep 1; done; echo \"$o\"",
              timeout=60)
    assert "RELIABLE" in out and "TRANSIENT_LOCAL" in out, out


def test_base_status_pr1_content(world):
    out = echo_once("/base/status", "--qos-durability transient_local --qos-reliability reliable")
    assert field(out, "contract_version") == "1", out
    assert field(out, "controller_id") == "stm32h723_sil"
    assert field(out, "operating_state") == "1"      # LOCKED
    assert field(out, "command_acceptance") == "1"   # REJECTING
    assert field(out, "safety_ok") == "0"            # UNKNOWN, never OK in PR 1
    assert field(out, "host_link") == "1"            # OK while the session is up
    assert int(field(out, "sequence")) > 0
    # Drive healthy and commissioned: no fault in the list.
    assert "faults: []" in out, out
    assert field(out, "state") == "2", out           # READY


def test_status_rate(world):
    out = ros("timeout 12 ros2 topic hz -w 20 /base/status", timeout=40)
    rates = [float(line.split(":")[1]) for line in out.splitlines()
             if line.strip().startswith("average rate:")]
    assert rates, out
    assert 7.0 <= rates[-1] <= 12.0, rates


def test_aux_status_from_lift_emulator(world):
    out = echo_once("/base/aux_status",
                    "--qos-durability transient_local --qos-reliability reliable")
    assert field(out, "lift_link") == "1", out              # OK
    assert field(out, "lift_permit") == "1"                 # NO: no producer in PR 1
    assert field(out, "lift_measured_position_valid") == "0"
    assert field(out, "second_estop") in ("1", "2")
    assert field(out, "head_light_state") in ("1", "2")


def test_imu_and_range(world):
    out = echo_once("/imu/data_raw", "--qos-reliability best_effort")
    assert field(out, "frame_id") == "imu_link", out
    assert "- -1.0" in out  # orientation_covariance[0] = -1
    out = echo_once("/tof/front", "--qos-reliability best_effort")
    assert float(field(out, "range")) == pytest.approx(1.0), out
    assert float(field(out, "min_range")) == pytest.approx(0.2)
    assert float(field(out, "max_range")) == pytest.approx(8.0)
    assert field(out, "frame_id") == "tof_front", out
    out = echo_once("/ultrasonic/front_left", "--qos-reliability best_effort")
    assert field(out, "frame_id") == "us_front_left", out
    assert float(field(out, "range")) == pytest.approx(1.2), out
    assert float(field(out, "max_range")) == pytest.approx(7.65)


def test_range_unknown_is_nan_not_inf(world):
    world["feeder"].ranges = [0, 1, 2, 3, 4]   # stop feeding rear_right
    time.sleep(0.5)
    out = echo_once("/ultrasonic/rear_right", "--qos-reliability best_effort")
    world["feeder"].ranges = [0, 1, 2, 3, 4, 5]
    assert field(out, "range") == ".nan", out


def test_odom_published_from_drive_feedback(world):
    out = echo_once("/odom/unfiltered", "--qos-reliability best_effort")
    assert field(out, "frame_id") == "odom", out
    assert field(out, "child_frame_id") == "base_link"


def test_cmd_vel_reaches_core_but_pr1_sends_zero(world):
    node = world["node"]
    n0 = len(node.cmds)
    ros("ros2 topic pub -r 20 -t 30 /cmd_vel geometry_msgs/msg/Twist "
        "'{linear: {x: 0.3}, angular: {z: 0.0}}'", timeout=40)
    time.sleep(1.2)
    assert len(node.cmds) > n0 + 10, node.cmds[-3:]
    assert node.cmds[-1]["cmd_vel"][0] == pytest.approx(0.3)
    last = node.reports[-1]
    # PR 1: no permit provider -> the drive stays disabled; nothing nonzero is sent.
    assert last["drive_state"] == 0, last
    assert last["sent_l"] == 0.0


def test_agent_restart_reconnects(world):
    node = world["node"]
    s0 = node.reports[-1]["sessions"]
    stop_agent()
    end = time.monotonic() + 10   # 3 missed pings at 1 s
    while time.monotonic() < end and node.reports[-1]["uros_state"] == "run":
        time.sleep(0.2)
    assert node.reports[-1]["uros_state"] != "run", node.reports[-1]
    assert node.reports[-1]["losses"] >= 1
    start_agent()
    end = time.monotonic() + 20
    while time.monotonic() < end and not (node.reports[-1]["uros_state"] == "run"
                                          and node.reports[-1]["sessions"] > s0):
        time.sleep(0.2)
    assert node.reports[-1]["sessions"] > s0, node.reports[-1]
    assert node.reports[-1]["arena_fail"] == 0
    out = echo_once("/base/status", "--qos-durability transient_local --qos-reliability reliable")
    assert field(out, "contract_version") == "1", out


def test_lift_heartbeat_loss_reported(world):
    lift = world["lift"]
    lift.heartbeat_enabled = False
    lift.stop()
    time.sleep(1.0)
    out = echo_once("/base/aux_status",
                    "--qos-durability transient_local --qos-reliability reliable")
    assert field(out, "lift_link") == "2", out             # LOST
    assert field(out, "second_estop") == "0"                # UNKNOWN while lost
    assert field(out, "lift_declared_position_valid") == "0"
