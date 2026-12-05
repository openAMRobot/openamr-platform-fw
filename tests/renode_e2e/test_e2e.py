# SPDX-License-Identifier: MIT
"""End-to-end scenarios on the real H723 ELF in Renode (see docs/guides/renode-e2e.md).

Run with tools/renode/run_e2e.sh. Images: a = zltech_canopen-micro-ROS-Release (development
calibration), b = zd_pwm_encoder-micro-ROS-Release with OAMR_ZD_FAKE_COUNTERS (no-output
adapter). The tests of one image share one boot and run in file order; a scenario that breaks
the link restores it before it returns.

Constants below come from the image sources, quoted where they are used. Nothing here is
hardware or safety evidence."""
import math
import time

import pytest

import rig

# openamr_base_msgs constants (BaseStatus.msg, BaseSubsystemStatus.msg, BaseAuxStatus.msg).
HOST_LINK_OK = 1
APPLIED_UNKNOWN, APPLIED_OK, APPLIED_TIMEOUT, APPLIED_INHIBITED = 0, 1, 2, 3
SUB_MOTOR_DRIVER, SUB_ENCODERS, SUB_LIFT_NODE_LINK = 1, 2, 11
SUBSTATE_ABSENT, SUBSTATE_STALE, SUBSTATE_DEGRADED, SUBSTATE_OK = 1, 2, 3, 4
RESET_POWER_ON, RESET_BROWNOUT, RESET_WATCHDOG, RESET_SOFTWARE, RESET_PIN = 1, 2, 3, 4, 5
LIFT_LINK_OK, LIFT_LINK_LOST = 1, 2
# firmware/base_status/include/oamr/base_status.h
FAULT_DRIVER_COMM_LOST = 18003
REASON_DRIVE_COMMS = 256
# firmware/drive/include/oamr/drive_safety_hooks.h
INHIBIT_NO_PROVIDER = 0x0001
INHIBIT_HEARTBEAT = 0x0010
INHIBIT_BUS = 0x0020
# RCC_RSR bits, stm32h723xx.h
RSR_BOR, RSR_PIN, RSR_POR, RSR_SFT, RSR_IWDG1 = 1 << 21, 1 << 22, 1 << 23, 1 << 24, 1 << 26
# firmware/uros/include/oamr/uros_h723_serial.h: lab USART3 periods at 115200 baud.
STATUS_PERIOD_S = 0.250
AUX_PERIOD_S = 0.500
ODOM_PERIOD_S = 1.000
# firmware/drive_core/include/oamr/drive_control.h, offsets from an arm-none-eabi-gcc build
# of offsetof() with the image's flags (see docs/guides/renode-e2e.md).
CONTROL_STATUS_INHIBIT = 228
CONTROL_STATUS_SENT = 368
# tools/renode/zd_renode_check.py OFF: app_zd_mailbox field offsets.
ZD_INHIBIT, ZD_OUTPUTS_ENABLED, ZD_TARGET0, ZD_TARGET1 = 20, 28, 64, 68
ZD_FAKE_RAW0, ZD_FAKE_RAW1 = 144, 148
# Option A geometry, firmware/drive/zltech_canopen/include/oamr/zlac_profile_geometry.h
ZLAC_RADIUS_M, ZLAC_TRACK_M = 0.098, 0.400
# Option B lab geometry, firmware/drive/zd_pwm_encoder/include/oamr/zd_lab_config.h
ZD_RADIUS_M, ZD_COUNTS_PER_REV = 0.1, 1024.0


def f32(u):
    import struct
    return struct.unpack("<f", struct.pack("<I", u & 0xFFFFFFFF))[0]


def subsystem(status, sid):
    return next((s for s in status["subsystems"] if s["subsystem"] == sid), None)


def fault_codes(status):
    return [f["code"] for f in status["faults"]]


def ids(frames):
    out = {}
    for _t, i, _d in frames:
        out[i] = out.get(i, 0) + 1
    return out


def drive_inhibit(boot):
    """The drive path's own inhibit bits, read from the image's RAM."""
    if boot.image == "a":
        return boot.renode.read32(boot.symbol("control") + CONTROL_STATUS_INHIBIT)
    return boot.renode.read32(boot.symbol("app_zd_mailbox") + ZD_INHIBIT)


def sent_targets(boot):
    if boot.image == "a":
        base = boot.symbol("control") + CONTROL_STATUS_SENT
    else:
        base = boot.symbol("app_zd_mailbox") + ZD_TARGET0
    return f32(boot.renode.read32(base)), f32(boot.renode.read32(base + 4))


# ---- boot and reset cause ----------------------------------------------------------------

def test_boot_identity(boot, record):
    s = boot.ros.last("/base/status")
    expect_id = {"a": "stm32h723_base", "b": "stm32h723_base_zd"}[boot.image]  # app_base_io.c
    record(controller_id=s["controller_id"], firmware_version=s["firmware_version"],
           boot_id=s["boot_id"], first_status_after_s=boot.t_first_status - boot.t_start)
    assert s["controller_id"] == expect_id
    assert s["contract_version"] == 1
    assert s["firmware_version"] != ""
    assert s["host_link"] == HOST_LINK_OK


# ---- base status at its rate ---------------------------------------------------------------

def test_status_rate(boot, record):
    t0 = time.time()
    time.sleep(10.0)
    v0, w0 = boot.renode.times()
    st = boot.ros.since("/base/status", t0)
    aux = boot.ros.since("/base/aux_status", t0)
    mono = [m["monotonic_us"] for m in st]
    seq = [m["sequence"] for m in st]
    periods = [(b - a) / 1e6 for a, b in zip(mono, mono[1:])]
    record(status_n=len(st), aux_n=len(aux), periods_min=min(periods, default=None),
           periods_max=max(periods, default=None), virtual_s=v0, wall_s=w0)
    # Firmware time. The publisher is due-based: a busy main loop delays one publication
    # (seen: up to 29 ms) and the next one keeps the period, so no publication is skipped.
    periods.sort()
    assert len(st) >= 20, f"{len(st)} status messages in 10 s"
    assert abs(periods[len(periods) // 2] - STATUS_PERIOD_S) <= 0.001, periods
    assert periods[-1] < 1.5 * STATUS_PERIOD_S, periods
    assert seq == list(range(seq[0], seq[0] + len(seq))), "sequence gaps"
    assert len(aux) >= 10


# ---- ZLAC read-back and NMT on CAN1 (Option A) ---------------------------------------------

def test_zlac_readback_and_nmt(boot, record):
    if boot.image != "a":
        pytest.skip("Option A only")
    frames = boot.trace1.frames(boot.t_start)
    sdo = [(t, d) for t, i, d in frames if i == 0x601]
    reply = [(t, d) for t, i, d in frames if i == 0x581]
    nmt = [(t, d) for t, i, d in frames if i == 0x000]
    downloads = [d for _t, d in sdo if d[0] in (0x23, 0x27, 0x2B, 0x2F)]
    uploads = [(d[2] << 8 | d[1], d[3]) for _t, d in sdo if d[0] == 0x40]
    aborts = [d for _t, d in reply if d[0] == 0x80]
    cycle = []
    for o in uploads:
        if o in cycle:
            break
        cycle.append(o)
    record(sdo_requests=len(sdo), uploads=len(uploads), downloads=len(downloads),
           aborts=len(aborts), cycle=[f"{i:04X}:{s:02X}" for i, s in cycle],
           nmt=[d.hex() for _t, d in nmt], controlword_rpdo=ids(frames).get(0x301, 0))
    assert uploads[:1] == [(0x1018, 0x01)], "read-back starts with vendor id 1018h:01"
    assert (0x6060, 0x00) in cycle and (0x1A02, 0x01) in cycle
    assert not aborts, "the commissioned emulator answers every pinned upload"
    # The read-back repeats; the image never writes the controlword or stores parameters.
    assert sum(1 for o in uploads if o == (0x1018, 0x01)) >= 3
    assert not any(d[1:3] == bytes([0x40, 0x60]) for d in downloads), "6040h written"
    assert not any(d[1:3] == bytes([0x10, 0x20]) for d in downloads), "2010h store written"
    # Development calibration image: configure_drive and start_drive_nmt are off (app_drive.c
    # leaves the options zeroed), so the image sends no NMT on CAN1 at all.
    assert nmt == []
    assert downloads == []


# ---- /cmd_vel with the drive disabled -------------------------------------------------------

@pytest.mark.parametrize("name,linear,angular", [("forward", 0.3, 0.0), ("turn", 0.0, 0.5),
                                                 ("stop", 0.0, 0.0)])
def test_cmd_vel_disabled(boot, record, name, linear, angular):
    t0 = time.time()
    stop = boot.ros.cmd_vel_stream(linear, angular)
    try:
        time.sleep(1.5)
        inhibit = drive_inhibit(boot)  # sampled while commands arrive (10 Hz)
        sent = sent_targets(boot)
        time.sleep(0.5)
        last = boot.ros.wait_msg("/base/status", timeout=2.0)
    finally:
        stop()
    t_end = time.time()
    rpdo = [d for t, i, d in boot.trace1.frames(t0) if i == 0x301]
    if boot.image == "b":
        outputs = boot.renode.read32(boot.symbol("app_zd_mailbox") + ZD_OUTPUTS_ENABLED)
    else:
        outputs = None
    record(inhibit=hex(inhibit), sent=sent, applied=last["applied_command_state"],
           applied_linear=last["applied_linear_x_mps"], rpdo_n=len(rpdo),
           rpdo_nonzero=sum(1 for d in rpdo if any(d)), outputs_enabled=outputs,
           reason_mask=last["reason_mask"], faults=fault_codes(last))
    # No permit provider: the drive path names NO_PROVIDER and sends zero targets.
    assert inhibit & INHIBIT_NO_PROVIDER
    assert sent == (0.0, 0.0)
    assert all(not any(d) for d in rpdo), "non-zero RPDO target on CAN1 (301h)"
    if boot.image == "a":
        # ZLAC RPDO1 sits on COB 300h + node (zlac_backend.c send_targets).
        assert len(rpdo) > 0, "the backend keeps sending the zero RPDO"
    else:
        assert outputs == 0
    # The host sees that the command was taken but not applied.
    assert last["applied_command_state"] == APPLIED_INHIBITED
    assert last["applied_linear_x_mps"] == 0.0 and last["applied_angular_z_radps"] == 0.0
    # After the last command, applied_command goes TIMEOUT (200 ms, app_base_io.c).
    to = boot.ros.wait_msg("/base/status", lambda d: d["applied_command_state"] ==
                           APPLIED_TIMEOUT, timeout=3.0, since=t_end)
    assert to is not None


# ---- injected feedback -> /odom/unfiltered --------------------------------------------------

def test_feedback_to_odom(boot, record):
    if boot.image == "a":
        rpm = 30.0
        boot.zlac.inject_feedback(rpm, -rpm)  # right drive mirrored: both wheels forward
        expect = rpm * 2 * math.pi / 60.0 * ZLAC_RADIUS_M
        try:
            t0 = time.time()
            time.sleep(3 * ODOM_PERIOD_S + 0.5)
            od = boot.ros.since("/odom/unfiltered", t0)
        finally:
            boot.zlac.clear_injection()
        vx = [m["twist"]["twist"]["linear"]["x"] for m in od]
        wz = [m["twist"]["twist"]["angular"]["z"] for m in od]
        record(n=len(od), vx=vx, wz=wz, expect_vx=expect)
        assert len(od) >= 2
        assert vx[-1] == pytest.approx(expect, rel=0.15), (vx, expect)
        assert abs(wz[-1]) < 0.05
        assert od[-1]["header"]["frame_id"] == "odom"
        assert od[-1]["child_frame_id"] == "base_link"
        return
    # Option B fake counters: the board reads raw counts from the mailbox. Step both wheels
    # forward by the same count (left encoder inverted: raw falls going forward), then hold.
    # The harness's write spacing in virtual time is irregular, so the check is on the pose:
    # distance = counts / counts_per_rev * 2 pi r, heading unchanged.
    mb = boot.symbol("app_zd_mailbox")
    raw0 = boot.renode.read32(mb + ZD_FAKE_RAW0)
    raw1 = boot.renode.read32(mb + ZD_FAKE_RAW1)
    start = boot.ros.wait_msg("/odom/unfiltered", timeout=3 * ODOM_PERIOD_S)
    step, n = 40, 20
    for k in range(1, n + 1):
        boot.renode.write32(mb + ZD_FAKE_RAW0, (raw0 - k * step) & 0xFFFF)
        boot.renode.write32(mb + ZD_FAKE_RAW1, (raw1 + k * step) & 0xFFFFFFFF)
        time.sleep(0.05)
    time.sleep(0.5)  # let velocity windows run out (no-edge stop 150 ms)
    t0 = time.time()
    end = boot.ros.wait_msg("/odom/unfiltered", timeout=3 * ODOM_PERIOD_S, since=t0)
    expect = n * step / ZD_COUNTS_PER_REV * 2 * math.pi * ZD_RADIUS_M
    p0, p1 = start["pose"]["pose"], end["pose"]["pose"]
    dx = p1["position"]["x"] - p0["position"]["x"]
    dy = p1["position"]["y"] - p0["position"]["y"]
    record(dx=dx, dy=dy, qz=(p0["orientation"]["z"], p1["orientation"]["z"]), expect_dx=expect,
           vx_end=end["twist"]["twist"]["linear"]["x"])
    assert dx == pytest.approx(expect, rel=0.02, abs=0.002), (dx, expect)
    # Left and right are two separate monitor writes, so a tick can see one wheel ahead of the
    # other: a short turn and back that leaves some lateral offset (seen: 13 mm over 0.49 m).
    assert abs(dy) < 0.03 and abs(p1["orientation"]["z"] - p0["orientation"]["z"]) < 0.01
    assert end["header"]["frame_id"] == "odom" and end["child_frame_id"] == "base_link"


# ---- heartbeat loss (Option A) ---------------------------------------------------------------

def test_drive_heartbeat_loss(boot, record):
    if boot.image != "a":
        pytest.skip("Option A only (no CAN drive in Option B)")
    boot.zlac.set_bus_off(True)  # the emulated drive falls silent
    t0 = time.time()
    try:
        lost = boot.ros.wait_msg("/base/status", lambda d: FAULT_DRIVER_COMM_LOST in
                                 fault_codes(d) and subsystem(d, SUB_MOTOR_DRIVER)["state"]
                                 == SUBSTATE_STALE, timeout=5.0, since=t0)
        t_lost = time.time()
        inhibit = drive_inhibit(boot)
    finally:
        boot.zlac.set_bus_off(False)
    t1 = time.time()
    back = boot.ros.wait_msg("/base/status", lambda d: FAULT_DRIVER_COMM_LOST not in
                             fault_codes(d), timeout=10.0, since=t1)
    record(lost_after_s=t_lost - t0 if lost else None, inhibit=hex(inhibit),
           reason_mask=lost and lost["reason_mask"], back_after_s=time.time() - t1)
    assert lost is not None, "no COMM_LOST within 5 s of the drive heartbeat stopping"
    assert lost["reason_mask"] & REASON_DRIVE_COMMS
    assert inhibit & INHIBIT_HEARTBEAT
    assert back is not None, "fault stayed after the heartbeat came back"


# ---- bus-off (register level) ----------------------------------------------------------------

def test_fdcan1_bus_off(boot, record):
    if boot.image != "a":
        pytest.skip("Option A only (no CAN drive in Option B)")
    boot.renode.bus_off("fdcan1", True)
    t0 = time.time()
    try:
        seen = boot.ros.wait_msg("/base/status", lambda d: FAULT_DRIVER_COMM_LOST in
                                 fault_codes(d), timeout=5.0, since=t0)
        inhibit = drive_inhibit(boot)
    finally:
        boot.renode.bus_off("fdcan1", False)
    t1 = time.time()
    back = boot.ros.wait_msg("/base/status", lambda d: FAULT_DRIVER_COMM_LOST not in
                             fault_codes(d), timeout=10.0, since=t1)
    record(seen=seen is not None, inhibit=hex(inhibit), back=back is not None)
    assert seen is not None
    assert inhibit & INHIBIT_BUS
    assert back is not None


# ---- agent restart and reconnect ---------------------------------------------------------------

def test_agent_restart(boot, record):
    before = boot.ros.last("/base/status")
    boot.agent.stop()
    t0 = time.time()
    time.sleep(3.0)
    gap = boot.ros.since("/base/status", t0 + 0.5)
    boot.agent.start()
    t1 = time.time()
    after = boot.ros.wait_msg("/base/status", timeout=30.0, since=t1)
    record(during_outage=len(gap), reconnect_s=(time.time() - t1) if after else None,
           boot_id=(before["boot_id"], after and after["boot_id"]),
           sequence=(before["sequence"], after and after["sequence"]))
    assert gap == []
    assert after is not None, "no /base/status within 30 s of the agent restart"
    assert after["boot_id"] == before["boot_id"], "the MCU rebooted"
    assert after["host_link"] == HOST_LINK_OK
    # The session is new; /cmd_vel still reaches the drive path.
    t2 = time.time()
    boot.ros.cmd_vel(0.2, 0.0, 1.0)
    ok = boot.ros.wait_msg("/base/status", lambda d: d["applied_command_state"] ==
                           APPLIED_INHIBITED, timeout=3.0, since=t2)
    assert ok is not None


# ---- CAN3: lift link, TPDO2, light and Getac ------------------------------------------------

def test_can3_lift_link(boot, record):
    frames = boot.trace3.frames(boot.t_start)
    after = boot.trace3.frames(boot.t_lift_nmt + 0.5)
    by_id = ids(after)
    aux = boot.ros.last("/base/aux_status")
    st = boot.ros.last("/base/status")
    image_nmt = [d.hex() for t, i, d in frames if i == 0x000 and t < boot.t_lift_nmt - 0.01]
    record(ids={hex(k): v for k, v in by_id.items()}, lift_link=aux["lift_link"],
           lift_sub=subsystem(st, SUB_LIFT_NODE_LINK), image_nmt=image_nmt,
           light=aux["head_light_state"], getac=aux["getac_power_good"])
    assert by_id.get(0x710, 0) > 0, "CTL-017 heartbeat"
    assert by_id.get(0x190, 0) > 0 and by_id.get(0x290, 0) > 0, "TPDO1 and TPDO2 after start"
    assert all(len(d) == 8 for _t, i, d in after if i == 0x290)
    assert aux["lift_link"] == LIFT_LINK_OK
    # The image never sends the RPDO1 lift command 0x210 (no host lift command path).
    assert by_id.get(0x210, 0) == 0 and ids(frames).get(0x210, 0) == 0
    # Known fw8 defect: no NMT start from the image (the harness sends it).
    assert image_nmt == []


def test_can3_light_getac_request(boot, record):
    # app_base_io_request_aux() is the only path to RPDO2 0x310 (light, Getac); it has no caller
    # in the image ("No default caller", app_base_io.h), so no host topic can trigger it.
    rpdo2 = [d for t, i, d in boot.trace3.frames(boot.t_start) if i == 0x310]
    record(rpdo2_n=len(rpdo2))
    assert rpdo2 == []
    pytest.xfail("NOT RUN: the image exposes no trigger for the light/Getac request "
                 "(app_base_io_request_aux has no caller)")


def test_lift_heartbeat_loss(boot, record):
    boot.ctl017.proc.send_signal(19)  # SIGSTOP: the node falls silent
    t0 = time.time()
    try:
        lost = boot.ros.wait_msg("/base/aux_status", lambda d: d["lift_link"] == LIFT_LINK_LOST,
                                 timeout=5.0, since=t0)
        t_lost = time.time()
    finally:
        boot.ctl017.proc.send_signal(18)  # SIGCONT
    boot.lift_nmt_start()
    t1 = time.time()
    back = boot.ros.wait_msg("/base/aux_status", lambda d: d["lift_link"] == LIFT_LINK_OK,
                             timeout=10.0, since=t1)
    record(lost_after_s=t_lost - t0 if lost else None, back=back is not None)
    assert lost is not None
    assert back is not None


# ---- reset cause (last: every case resets the MCU) ------------------------------------------

# RSR value -> reset_cause, following oamr_bs_reset_cause (base_status.c): BOR with POR is a
# power-on, BOR alone a brown-out, then watchdog, software, pin. Renode has no RCC_RSR model:
# without the hook the image reads 0 and must say UNKNOWN (0).
RESETS = [
    ("model-default", None, 0),
    ("power-on", RSR_POR | RSR_BOR | RSR_PIN, RESET_POWER_ON),
    ("watchdog", RSR_IWDG1 | RSR_PIN, RESET_WATCHDOG),
    ("software", RSR_SFT | RSR_PIN, RESET_SOFTWARE),
    ("pin", RSR_PIN, RESET_PIN),
    ("brownout", RSR_BOR | RSR_PIN, RESET_BROWNOUT),
]


@pytest.mark.parametrize("name,rsr,cause", RESETS, ids=[r[0] for r in RESETS])
def test_reset_cause(boot, record, name, rsr, cause):
    if rsr is None:
        s = boot.ros.last("/base/status")
    else:
        # A fresh agent per reset: the reset-cause path is the subject here. Reconnecting to
        # the agent that kept running is test_mcu_reset_agent_kept.
        boot.agent.stop()
        boot.renode.reset_with_rsr(rsr)
        boot.agent.start()
        t0 = time.time()
        # The first status of the new boot: it carries the injected flags and a small clock.
        s = boot.ros.wait_msg("/base/status", lambda d: d["reset_flags_raw"] == rsr and
                              d["monotonic_us"] < 10_000_000, timeout=60, since=t0)
        assert s is not None, "no /base/status from the rebooted MCU within 60 s"
    record(rsr=rsr, reset_cause=s["reset_cause"], reset_flags_raw=s["reset_flags_raw"])
    assert s["reset_cause"] == cause
    assert s["reset_flags_raw"] == (rsr or 0)


def client_keys(boot):
    """XRCE client keys the agent created sessions for, from the current agent log."""
    import re
    log = rig.ANSI.sub("", (boot.out / f"agent-{boot.agent.n}.log").read_text(errors="replace"))
    return re.findall(r"create_client .*client_key: (0x[0-9A-Fa-f]+)", log)


@pytest.mark.xfail(strict=False, reason="FINDING (RC2-D08): after an MCU reset with the agent "
                   "kept running, /base/status sometimes does not return within 30 s; seen when "
                   "the new boot draws an XRCE client key the agent already had (rand() seeded "
                   "from uxr_nanos, uros_platform.c). Cause not proven; see renode-e2e.md")
def test_mcu_reset_agent_kept(boot, record):
    """MCU resets (RSR = PIN) with the agent left running; status must come back each time."""
    results = []
    for _ in range(3):
        before = boot.ros.last("/base/status")
        boot.renode.reset_with_rsr(RSR_PIN)
        t0 = time.time()
        s = boot.ros.wait_msg("/base/status", lambda d: d["boot_id"] != before["boot_id"] or
                              d["monotonic_us"] < before["monotonic_us"], timeout=30, since=t0)
        time.sleep(1.0)
        results.append({"status_back": s is not None, "keys": client_keys(boot)[-2:],
                         "after_s": round(time.time() - t0, 1)})
        if s is None:
            # Restore the link for the cases that follow.
            boot.agent.stop()
            boot.agent.start()
            boot.ros.wait_msg("/base/status", timeout=30)
    record(resets=results)
    assert all(r["status_back"] for r in results), results
