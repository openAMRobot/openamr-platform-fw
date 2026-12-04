#!/usr/bin/env python3
"""Option A drive SIL on vcan0: the real firmware core and ZLAC backend (drive_sil_node, built
from tools/sil/CMakeLists.txt) against the ZLAC8015D emulator (tools/can_sil, #63 plus PDOs).

PR 1 scenarios (drive disabled, injected feedback, bus trace): forward, turn in place, arc, stop. The command
reaches the core, the limits apply, wheel targets are computed, the status reports the drive
disabled, the bus trace shows no enable and no non-zero target, odometry is checked with
injected feedback. Negative tests: CAN loss, bus-off, stale command (through the hook),
heartbeat loss, configuration mismatch, malformed and out-of-order frames, wheel asymmetry.

Run:  OAMR_SIL_NODE=/path/to/drive_sil_node python3 -m pytest -q tools/sil/test_drive_sil.py
Needs vcan0 up. Nothing here enables a drive: no permit provider exists in this branch.
"""
import json
import math
import os
import subprocess
import sys
import threading
import time

import can
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "can_sil"))

from zlac8015d_pdo import ZlacPdoEmulator  # noqa: E402

CHANNEL = os.environ.get("OAMR_SIL_CHANNEL", "vcan0")
NODE_BIN = os.environ.get("OAMR_SIL_NODE", os.path.join(HERE, "build", "drive_sil_node"))
R = 0.098
TRACK = 0.400  # firmware/drive/zltech_canopen/include/oamr/zlac_profile_geometry.h
RPM_TO_RAD_S = 2 * math.pi / 60

# Inhibit bits (firmware/drive/include/oamr/drive_safety_hooks.h)
NO_PROVIDER, PROFILE, CONFIG, READBACK, HEARTBEAT, BUS, FAULT, FEEDBACK, COMMAND = (
    0x1, 0x2, 0x4, 0x8, 0x10, 0x20, 0x40, 0x80, 0x100)
# Readback states (drive_backend.h)
RB_RUNNING, RB_MATCH, RB_MISMATCH, RB_PENDING, RB_UNVERIFIED = 1, 2, 3, 4, 5


class Recorder:
    """Every frame on the bus, from a separate socket."""

    def __init__(self):
        self.bus = can.Bus(interface="socketcan", channel=CHANNEL, receive_own_messages=False)
        self.frames = []
        self._run = True
        self._t = threading.Thread(target=self._loop, daemon=True)
        self._t.start()

    def _loop(self):
        while self._run:
            m = self.bus.recv(timeout=0.05)
            if m is not None:
                self.frames.append((time.monotonic(), m.arbitration_id, bytes(m.data), m.is_extended_id))

    def stop(self):
        self._run = False
        self._t.join(timeout=1)
        self.bus.shutdown()


class Node:
    def __init__(self, hooks="none"):
        if not os.path.exists(NODE_BIN):
            pytest.skip(f"drive_sil_node not built at {NODE_BIN}")
        self.p = subprocess.Popen([NODE_BIN, "--if", CHANNEL, "--hooks", hooks],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
                                  bufsize=1)
        self.lines = []
        self.faults = []
        self._t = threading.Thread(target=self._loop, daemon=True)
        self._t.start()

    def _loop(self):
        for line in self.p.stdout:
            try:
                d = json.loads(line)
            except ValueError:
                continue
            if "fault" in d:
                self.faults.append(d)
            elif "t" in d:
                self.lines.append(d)

    def send(self, text):
        self.p.stdin.write(text + "\n")
        self.p.stdin.flush()

    def last(self):
        return self.lines[-1]

    def command_for(self, v, w, seconds, period=0.02):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.send(f"cmd {v} {w}")
            time.sleep(period)

    def stop(self):
        try:
            self.send("quit")
        except BrokenPipeError:
            pass
        self.p.wait(timeout=3)


@pytest.fixture
def world(request):
    params = getattr(request, "param", {})
    rec = Recorder()
    ebus = can.Bus(interface="socketcan", channel=CHANNEL)
    emu = ZlacPdoEmulator(ebus, profile=params.get("profile", "commissioned")).start()
    node = Node(params.get("hooks", "none"))
    yield node, emu, rec
    node.stop()
    emu.stop()
    ebus.shutdown()
    rec.stop()


def wait_for(pred, node, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if node.lines and pred(node.last()):
            return node.last()
        time.sleep(0.02)
    raise AssertionError(f"condition not met; last status {node.lines[-1] if node.lines else None}")


def bus_trace_ok(rec, node_id=1):
    """No NMT, no SYNC, no RPDO0 (controlword), no SDO download, no non-zero RPDO1."""
    seen = {"sdo_upload": 0, "rpdo1": 0}
    for _, cid, data, ext in rec.frames:
        if ext:
            continue
        if cid == 0x000 or cid == 0x080 or cid == 0x200 + node_id:
            return False, f"forbidden frame 0x{cid:03X} {data.hex()}"
        if cid == 0x600 + node_id:
            if data[0] != 0x40:
                return False, f"SDO request other than upload: {data.hex()}"
            seen["sdo_upload"] += 1
        if cid == 0x300 + node_id:
            if len(data) != 8 or any(data):
                return False, f"non-zero or malformed RPDO1 {data.hex()}"
            seen["rpdo1"] += 1
    return True, seen


def node_sent(rec, node_id=1):
    return [f for f in rec.frames if f[1] in (0x600 + node_id, 0x300 + node_id)]


def test_readback_pending_with_open_rulings(world):
    node, emu, rec = world
    st = wait_for(lambda s: s["readback"] == RB_PENDING, node)
    assert st["rb_index"] == 0x2000  # first entry awaiting a ruling
    assert st["inhibit"] & READBACK and st["inhibit"] & NO_PROVIDER
    assert st["hb_alive"] == 1 and st["nmt"] == 5
    ok, info = bus_trace_ok(rec)
    assert ok, info
    assert info["sdo_upload"] >= 24 and info["rpdo1"] > 0


@pytest.mark.parametrize("world", [{"profile": "factory"}], indirect=True)
def test_readback_mismatch_on_factory_drive(world):
    node, emu, rec = world
    st = wait_for(lambda s: s["readback"] == RB_MISMATCH, node)
    assert (st["rb_index"], st["rb_sub"]) == (0x1401, 0x02) or st["rb_index"] in (0x1601, 0x1A00)
    assert st["state"] == 0
    assert bus_trace_ok(rec)[0]


def scenario(node, emu, rec, v, w, rpm_l_drive, rpm_r_drive, seconds=1.0):
    """PR 1 motion scenario: command, limits, targets computed, drive disabled, trace clean,
    odometry from injected feedback. Feedback is in drive sign: right motor mirrored."""
    wait_for(lambda s: s["lv"] == 1 and s["rv"] == 1, node)
    emu.inject_feedback(rpm_l_drive, rpm_r_drive)
    x0 = node.last()
    node.command_for(v, w, seconds)
    st = node.last()
    assert st["state"] == 0, "drive must report disabled on PR 1"
    assert st["sent_l"] == 0 and st["sent_r"] == 0
    assert st["raw_l"] == 0 and st["raw_r"] == 0
    ok, info = bus_trace_ok(rec)
    assert ok, info
    return x0, st


def test_forward(world):
    node, emu, rec = world
    rpm = 0.3 / R / RPM_TO_RAD_S
    x0, st = scenario(node, emu, rec, 0.3, 0.0, rpm, -rpm)
    assert abs(st["lim_v"] - 0.3) < 1e-3  # ramp reached the command
    assert abs(st["cmp_l"] - 0.3 / R) < 1e-2 and abs(st["cmp_r"] - 0.3 / R) < 1e-2
    assert st["meas_valid"] == 1 and abs(st["meas_v"] - 0.3) < 0.01 and abs(st["meas_w"]) < 0.01
    dx = st["x"] - x0["x"]
    assert 0.2 < dx < 0.4 and abs(st["y"]) < 0.01 and abs(st["yaw"]) < 0.01


def test_forward_above_ceiling_is_clamped(world):
    node, emu, rec = world
    x0, st = scenario(node, emu, rec, 0.6, 0.0, 0, 0, seconds=1.5)
    assert abs(st["lim_v"] - 0.5) < 1e-3
    assert st["clamped"] > 0
    assert abs(max(st["cmp_l"], st["cmp_r"]) * R - 0.5) < 1e-3


def test_turn_in_place(world):
    node, emu, rec = world
    w = 0.5
    rpm = w * TRACK / 2 / R / RPM_TO_RAD_S
    x0, st = scenario(node, emu, rec, 0.0, w, -rpm, -rpm)  # left back; right forward = drive -
    assert st["cmp_l"] < 0 < st["cmp_r"]
    assert abs(st["meas_w"] - w) < 0.02 and abs(st["meas_v"]) < 0.01
    dyaw = st["yaw"] - x0["yaw"]
    assert 0.35 < dyaw < 0.65
    assert abs(st["x"] - x0["x"]) < 0.01


def test_arc(world):
    node, emu, rec = world
    v, w = 0.2, 0.4
    rl = (v - w * TRACK / 2) / R / RPM_TO_RAD_S
    rr = (v + w * TRACK / 2) / R / RPM_TO_RAD_S
    x0, st = scenario(node, emu, rec, v, w, rl, -rr)
    assert abs(st["meas_v"] - v) < 0.01 and abs(st["meas_w"] - w) < 0.02
    assert st["x"] > x0["x"] and st["y"] > x0["y"] and st["yaw"] > x0["yaw"]


def test_stop(world):
    node, emu, rec = world
    scenario(node, emu, rec, 0.3, 0.0, 0, 0, seconds=0.8)
    node.command_for(0.0, 0.0, 0.5)
    st = node.last()
    assert st["lim_v"] == 0 and st["cmp_l"] == 0 and st["cmp_r"] == 0
    assert bus_trace_ok(rec)[0]


@pytest.mark.parametrize("world", [{"hooks": "deny-fresh"}], indirect=True)
def test_stale_command_through_hook(world):
    node, emu, rec = world
    wait_for(lambda s: s["lv"] == 1, node)
    node.command_for(0.3, 0.0, 0.5)
    assert not node.last()["inhibit"] & COMMAND  # fresh while commands arrive
    time.sleep(0.3)
    st = node.last()
    assert st["inhibit"] & COMMAND  # hook's command_fresh said stale
    assert st["lim_v"] == 0  # ramp restarted from zero, no remembered speed
    assert bus_trace_ok(rec)[0]


def test_heartbeat_loss_and_can_loss(world):
    node, emu, rec = world
    wait_for(lambda s: s["hb_alive"] == 1 and s["lv"] == 1, node)
    emu.set_bus_off(True)  # the drive falls silent: heartbeat, TPDO, SDO all gone
    st = wait_for(lambda s: s["hb_alive"] == 0, node, timeout=1.0)
    assert st["inhibit"] & HEARTBEAT and st["inhibit"] & FEEDBACK
    assert st["lv"] == 0 and st["rv"] == 0 and st["meas_valid"] == 0
    st = wait_for(lambda s: s["readback"] == RB_UNVERIFIED, node, timeout=8.0)
    emu.set_bus_off(False)  # boot-up, read-back restarts
    st = wait_for(lambda s: s["hb_alive"] == 1 and s["readback"] == RB_PENDING, node, timeout=5.0)
    assert bus_trace_ok(rec)[0]


def test_board_bus_off_and_recovery(world):
    node, emu, rec = world
    wait_for(lambda s: s["readback"] == RB_PENDING, node)
    node.send("busoff 1")
    st = wait_for(lambda s: s["bus_off"] == 1, node)
    assert st["inhibit"] & BUS
    time.sleep(0.2)
    mark = time.monotonic()
    time.sleep(0.3)
    assert not [f for f in node_sent(rec) if f[0] > mark], "no transmit while bus-off"
    node.send("busoff 0")
    st = wait_for(lambda s: s["bus_off"] == 0 and s["readback"] == RB_RUNNING, node, timeout=1.0)
    wait_for(lambda s: s["readback"] == RB_PENDING, node, timeout=5.0)


def test_configuration_mismatch_named(world):
    node, emu, rec = world
    wait_for(lambda s: s["readback"] == RB_PENDING, node)
    emu.od.set(0x1A01, 0x02, 0x606C0110)  # someone remapped TPDO1 entry 2 to 16 bit
    st = wait_for(lambda s: s["readback"] == RB_MISMATCH, node, timeout=6.0)
    assert (st["rb_index"], st["rb_sub"]) == (0x1A01, 0x02)


def test_malformed_and_out_of_order_frames(world):
    node, emu, rec = world
    wait_for(lambda s: s["lv"] == 1, node)
    before = node.last()["rx_rejected"]
    inj = can.Bus(interface="socketcan", channel=CHANNEL)
    inj.send(can.Message(arbitration_id=0x281, data=b"\x01\x02\x03", is_extended_id=False))
    inj.send(can.Message(arbitration_id=0x381, data=b"\x37\x06\x00\x00\x00\x00\x00\x00",
                         is_extended_id=False))
    inj.send(can.Message(arbitration_id=0x181, data=b"\x00" * 7, is_extended_id=False))
    inj.shutdown()
    st = wait_for(lambda s: s["rx_rejected"] >= before + 3, node)
    assert bus_trace_ok(rec)[0]


def test_wheel_asymmetry_one_wheel_implausible(world):
    node, emu, rec = world
    wait_for(lambda s: s["lv"] == 1, node)
    emu.inject_feedback(2000, 10)  # left 2000 r/min: above the 1100 plausibility bound
    st = wait_for(lambda s: s["lv"] == 0 and s["rv"] == 1, node)
    assert st["inhibit"] & FEEDBACK and st["meas_valid"] == 0
    emu.inject_feedback(10, -10)
    wait_for(lambda s: s["lv"] == 1 and s["rv"] == 1, node)


def test_rpdo_ignored_by_preoperational_drive(world):
    """The real PR 1 situation: the drive stays PRE-OPERATIONAL (no NMT start from this
    firmware), ignores every RPDO and sends no TPDO, so feedback never becomes valid."""
    node, emu, rec = world
    emu.nmt_state = 0x7F
    time.sleep(0.5)
    st = wait_for(lambda s: s["lv"] == 0 and s["nmt"] == 0x7F, node)
    assert st["inhibit"] & FEEDBACK
    n = emu.rpdo_ignored
    time.sleep(0.2)
    assert emu.rpdo_ignored > n and emu.rpdo_nonzero == 0


def test_tick_timing(world):
    node, emu, rec = world
    time.sleep(1.5)
    ts = [s["t"] for s in node.lines[-60:]]
    gaps = [b - a for a, b in zip(ts, ts[1:])]
    assert 0.018 < sum(gaps) / len(gaps) < 0.022
    assert max(s["tick_us"] for s in node.lines) < 2000



# ---- Option A configuration sequence and test-only permit (fw4-option-a) ----
# --test-rulings passes SIL TEST VALUES, not owner rulings. The test-grant
# hooks profile is test-only and never sends a controlword: the emulated
# drive stays not enabled, so targets on the bus do not turn the wheels.

CFG_READING, CFG_WRITING, CFG_OPERATIONAL, CFG_FAILED, CFG_HELD = 0, 1, 2, 3, 4


class OptNode(Node):
    """Node with extra command-line options."""

    def __init__(self, *args, hooks="none"):
        if not os.path.exists(NODE_BIN):
            pytest.skip(f"drive_sil_node not built at {NODE_BIN}")
        self.p = subprocess.Popen([NODE_BIN, "--if", CHANNEL, "--hooks", hooks, *args],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
                                  bufsize=1)
        self.lines = []
        self.faults = []
        self._t = threading.Thread(target=self._loop, daemon=True)
        self._t.start()


@pytest.fixture
def optworld(request):
    params = request.param
    rec = Recorder()
    ebus = can.Bus(interface="socketcan", channel=CHANNEL)
    emu = ZlacPdoEmulator(ebus, profile="factory", start_operational=False).start()
    node = OptNode(*params["args"], hooks=params.get("hooks", "none"))
    yield node, emu, rec
    node.stop()
    emu.stop()
    ebus.shutdown()
    rec.stop()


def downloads(rec, node_id=1):
    return [d for _, cid, d, ext in rec.frames if not ext and cid == 0x600 + node_id and d[0] != 0x40]


def nmt(rec, cs=None):
    return [d for _, cid, d, ext in rec.frames
            if not ext and cid == 0x000 and (cs is None or d[0] == cs)]


FULL = ["--configure", "--start-nmt", "--test-rulings"]


@pytest.mark.parametrize("optworld", [{"args": FULL}], indirect=True)
def test_factory_drive_configured_then_nmt_start(optworld):
    node, emu, rec = optworld
    st = wait_for(lambda s: s["cfg"] == CFG_OPERATIONAL, node, timeout=15.0)
    assert st["readback"] == RB_MATCH
    assert st["nmt_start"] == 1 and st["dl_ok"] == st["verify_ok"] > 0
    assert emu.nmt_state == 0x05
    assert emu.od.get(0x1601, 0) == 2 and emu.od.get(0x1A00, 0) > 0
    assert emu.od.get(0x2000, 0) == 500
    wait_for(lambda s: s["inhibit"] & FEEDBACK == 0, node, timeout=5.0)
    assert len(nmt(rec, 0x01)) == 1
    assert all(d[0] in (0x01, 0x80) and len(d) == 2 for d in nmt(rec))
    for d in downloads(rec):
        assert (d[1] | (d[2] << 8)) not in (0x6040, 0x2010, 0x60FF, 0x1018)
    assert not [1 for _, cid, _, _ in rec.frames if cid in (0x080, 0x201)]


@pytest.mark.parametrize("optworld", [{"args": ["--configure", "--start-nmt"]}], indirect=True)
def test_open_rulings_never_start(optworld):
    node, emu, rec = optworld
    wait_for(lambda s: s["readback"] == RB_PENDING and s["dl_ok"] > 0, node, timeout=15.0)
    time.sleep(2.0)
    st = node.last()
    assert st["cfg"] == CFG_READING and st["nmt_start"] == 0
    assert emu.nmt_state == 0x7F
    assert not nmt(rec, 0x01)


@pytest.mark.parametrize("optworld", [{"args": ["--test-rulings"]}], indirect=True)
def test_options_off_send_no_download_or_nmt(optworld):
    node, emu, rec = optworld
    wait_for(lambda s: s["readback"] == RB_MISMATCH, node, timeout=10.0)
    time.sleep(1.0)
    assert not downloads(rec)
    assert not nmt(rec)


@pytest.mark.parametrize("optworld", [{"args": FULL}], indirect=True)
def test_restart_holds_until_reconfigure(optworld):
    node, emu, rec = optworld
    wait_for(lambda s: s["cfg"] == CFG_OPERATIONAL, node, timeout=15.0)
    dl_before = len(downloads(rec))
    emu.power_cycle()
    wait_for(lambda s: s["cfg"] == CFG_HELD, node, timeout=5.0)
    time.sleep(2.0)
    st = node.last()
    assert st["cfg"] == CFG_HELD and st["nmt_start"] == 1  # running total: no new start
    assert st["inhibit"] != 0 and st["raw_l"] == 0 and st["raw_r"] == 0
    assert emu.nmt_state == 0x7F
    assert len(downloads(rec)) == dl_before  # nothing re-written while held
    node.send("reconfigure")
    st = wait_for(lambda s: s["cfg"] == CFG_OPERATIONAL, node, timeout=15.0)
    assert st["nmt_start"] == 2 and emu.nmt_state == 0x05


@pytest.mark.parametrize("optworld", [{"args": FULL + ["--bad-2000"]}], indirect=True)
def test_write_abort_fails_without_start(optworld):
    node, emu, rec = optworld
    st = wait_for(lambda s: s["cfg"] == CFG_FAILED, node, timeout=15.0)
    assert st["cfg_fail"] == 1 and st["cfg_fail_index"] == 0x2000
    assert st["nmt_start"] == 0 and emu.nmt_state == 0x7F
    assert not nmt(rec, 0x01)


@pytest.mark.parametrize("optworld", [{"args": FULL, "hooks": "test-grant"}], indirect=True)
def test_test_grant_passes_targets_only_without_inhibit(optworld):
    node, emu, rec = optworld
    wait_for(lambda s: s["cfg"] == CFG_OPERATIONAL, node, timeout=15.0)
    wait_for(lambda s: s["inhibit"] & FEEDBACK == 0, node, timeout=5.0)
    node.command_for(0.2, 0.0, 0.5)
    st = node.last()
    assert st["inhibit"] == 0, st
    assert st["raw_l"] != 0 and st["raw_r"] != 0
    emu.set_bus_off(True)  # link loss: the drive falls silent
    end = time.monotonic() + 1.5
    while time.monotonic() < end:
        node.send("cmd 0.2 0.0")
        time.sleep(0.02)
    st = node.last()
    assert st["inhibit"] != 0 and st["raw_l"] == 0 and st["raw_r"] == 0
