# SPDX-License-Identifier: MIT
"""Rig for the Renode end-to-end tests: the real STM32H723 ELF in Renode 1.16.1 driven like the
robot.

  FDCAN1 -> Renode CAN hub -> SocketCAN bridge -> vcan0 <- ZLAC8015D emulator (tools/can_sil)
  FDCAN3 -> Renode CAN hub -> SocketCAN bridge -> vcan1 <- CTL-017 node (upperbody-fw ctl017_sim)
  USART3 -> Renode pty -> micro-ROS agent (serial) -> DDS -> rclpy in this process

Every run writes its artifacts to one directory: the Renode script and log, candump -L traces of
both buses, the agent logs and one JSON line per received ROS message (topics.jsonl).

Nothing here is hardware or safety evidence: Renode's STM32H743 model plus
tests/renode/stm32h723-additions.repl has no clock tree, no CAN bit timing, no acknowledgement,
no bus-off electrical behaviour, no UART inversion, no reset-cause register and no GPIO levels.
"""
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ADDITIONS = ROOT / "tests" / "renode" / "stm32h723-additions.repl"
TIME_SCRIPT = ROOT / "tools" / "renode" / "e2e_time.py"
sys.path.insert(0, str(ROOT / "tools" / "can_sil"))

ANSI = re.compile(r"\x1b\[[0-9;]*m")
CACHE = Path(os.environ.get("OAMR_E2E_CACHE", ROOT / "build" / "renode_e2e"))
RENODE = Path(os.environ.get("OAMR_E2E_RENODE",
                             CACHE / "renode_1.16.1-dotnet_portable" / "renode"))
AGENT_IMAGE = os.environ.get("OAMR_E2E_AGENT_IMAGE", "microros/micro-ros-agent:jazzy")
AGENT_BIN = os.environ.get("OAMR_E2E_AGENT_BIN", "")  # local micro_ros_agent instead of docker
CTL017_SIM = Path(os.environ.get("OAMR_E2E_CTL017_SIM",
                                 CACHE / "ubfw" / "build" / "tools" / "ctl017_sim" / "ctl017_sim"))
DRIVE_IF = os.environ.get("OAMR_E2E_DRIVE_IF", "vcan0")
LIFT_IF = os.environ.get("OAMR_E2E_LIFT_IF", "vcan1")
# The micro-ROS client chooses the DDS domain when it creates its participant (rclc default,
# domain 0); the agent environment does not change it, so the probe node must use the same one.
DOMAIN = os.environ.get("OAMR_E2E_ROS_DOMAIN", "0")
THROTTLE_MS = int(os.environ.get("OAMR_E2E_THROTTLE_MS", "5"))
# Instructions per virtual second of the model CPU. The image polls in its main loop (no WFI),
# so Renode executes instructions as fast as the host allows: about 7 million per wall second
# on a 2-core CI runner. At the platform's 100 MIPS virtual time would run at 0.07 x wall time
# and the wall-clock CAN emulators and agent would see a 15 times slower controller. The
# throttle caps virtual time at wall time; this setting decides how much CPU the firmware gets
# per virtual millisecond. Its tick overrun counters show when it is too low.
MIPS = int(os.environ.get("OAMR_E2E_MIPS", "6"))
ELF = {
    "a": Path(os.environ.get("OAMR_E2E_ELF_A", CACHE / "build" / "a-uros" / "OpenAMRobot.elf")),
    "b": Path(os.environ.get("OAMR_E2E_ELF_B",
                             CACHE / "build" / "b-uros-fake" / "OpenAMRobot.elf")),
}
# CTL-017 harness arguments: the TEST VALUES of upperbody-fw tests/ctl017_vcan (no defaults in
# ctl017_sim); base controller node 1 is what the harness's heartbeat consumer watches.
CTL017_ARGS = ["--base-node", "1", "--hb-ms", "100", "--hbc-ms", "300", "--inhibit", "100",
               "--event-ms", "100", "--rpdo1-ms", "300", "--product", "0x11",
               "--revision", "0x10000"]


def missing_prerequisites(image):
    """Names of what is missing for one image; empty when the rig can run."""
    out = []
    if not RENODE.exists():
        out.append(f"Renode ({RENODE})")
    if not ELF[image].exists():
        out.append(f"ELF ({ELF[image]})")
    for iface in (DRIVE_IF, LIFT_IF):
        if not Path(f"/sys/class/net/{iface}").exists():
            out.append(f"interface {iface}")
    if not CTL017_SIM.exists():
        out.append(f"ctl017_sim ({CTL017_SIM})")
    if not AGENT_BIN and shutil.which("docker") is None:
        out.append("docker or OAMR_E2E_AGENT_BIN")
    if shutil.which("candump") is None:
        out.append("candump (can-utils)")
    if shutil.which("arm-none-eabi-nm") is None:
        out.append("arm-none-eabi-nm")
    try:
        import can  # noqa: F401
        import rclpy  # noqa: F401
        from openamr_base_msgs.msg import BaseStatus  # noqa: F401
    except ImportError as e:
        out.append(f"python module ({e.name}); source ROS 2 Jazzy and openamr_base_msgs")
    return out


def wait_for(pred, timeout, step=0.1):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        v = pred()
        if v:
            return v
        time.sleep(step)
    return pred()


def symbol(elf, name):
    out = subprocess.run(["arm-none-eabi-nm", str(elf)], check=True, capture_output=True,
                         text=True).stdout
    for line in out.splitlines():
        p = line.split()
        if len(p) == 3 and p[2] == name:
            return int(p[0], 16)
    return None


class Renode:
    """One Renode process on the monitor's stdin; replies are read back from its log."""

    def __init__(self, elf, out, rsr=None):
        self.out = out
        self.pty = out / "usart3.pty"
        if os.path.lexists(self.pty):
            os.unlink(self.pty)
        script = out / "e2e.resc"
        script.write_text("\n".join([
            'mach create "openamr"',
            "machine LoadPlatformDescription @platforms/cpus/stm32h743.repl",
            f"machine LoadPlatformDescription @{ADDITIONS}",
            '# PWR CSR1 ACTVOSRDY read as set (H723 start-up waits for it; not in the H743 model)',
            'sysbus Tag <0x58024804, 0x58024807> "CSR1" 0x2000',
            f"sysbus LoadELF @{elf}",
            "cpu VectorTableOffset 0x08000000",
            f"cpu PerformanceInMips {MIPS}",
            'emulation CreateCANHub "can1hub"',
            "connector Connect sysbus.fdcan1 can1hub",
            f'machine CreateSocketCANBridge "can1host" "{DRIVE_IF}"',
            "connector Connect can1host can1hub",
            'emulation CreateCANHub "can3hub"',
            "connector Connect sysbus.fdcan3 can3hub",
            f'machine CreateSocketCANBridge "can3host" "{LIFT_IF}"',
            "connector Connect can3host can3hub",
            f'emulation CreateUartPtyTerminal "usart3pty" "{self.pty}" true',
            "connector Connect sysbus.usart3 usart3pty",
            f"include @{TIME_SCRIPT}",
            # RCC_RSR (RM0468 8.7.38, offset 0xD0) is not modelled; a read hook returns the flags
            # a real reset would leave, so the reset-cause path of the image runs on them.
            (f'sysbus SetHookAfterPeripheralRead sysbus.rcc "if offset == 0xD0: value = {rsr:#x}"'
             if rsr is not None else ""),
            "logLevel 3",
            "e2e_clock" if os.environ.get("OAMR_E2E_CLOCK", "1") == "1" else "",
            f"e2e_throttle {THROTTLE_MS}" if THROTTLE_MS > 0 else "e2e_time",
            "start",
        ]) + "\n")
        self.log_path = out / "renode.log"
        self.log = open(self.log_path, "w", encoding="utf-8")
        self.proc = subprocess.Popen([str(RENODE), "--disable-gui", "--console"],
                                     stdin=subprocess.PIPE, stdout=self.log,
                                     stderr=subprocess.STDOUT, text=True, start_new_session=True)
        self._q = 0
        self._lock = threading.Lock()
        self.monitor(f"include @{script}")

    def monitor(self, line):
        self.proc.stdin.write(line + "\n")
        self.proc.stdin.flush()

    def text(self):
        return ANSI.sub("", self.log_path.read_text(errors="replace"))

    def query(self, cmd, timeout=20):
        """Run one monitor command, return its output lines."""
        with self._lock:
            self._q += 1
            q = self._q
            self.monitor(f'echo "E2EQ{q}<"')
            self.monitor(cmd)
            self.monitor(f'echo "E2EQ{q}>"')
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                t = self.text()
                a, b = t.rfind(f"E2EQ{q}<"), t.rfind(f"E2EQ{q}>")
                if a >= 0 and b > a and t.find("\n", b) > 0:
                    body = t[t.find("\n", a) + 1:b]
                    return [ln.strip() for ln in body.splitlines()
                            if ln.strip() and not ln.strip().startswith("(") and "echo" not in ln]
                time.sleep(0.1)
        raise TimeoutError(cmd)

    def read32(self, addr):
        for ln in reversed(self.query(f"sysbus ReadDoubleWord 0x{addr:08x}")):
            m = re.search(r"0x[0-9A-Fa-f]+", ln)
            if m:
                return int(m.group(0), 16)
        raise ValueError(f"no value at 0x{addr:08x}")

    def write32(self, addr, value):
        self.query(f"sysbus WriteDoubleWord 0x{addr:08x} 0x{value & 0xFFFFFFFF:08x}")

    def reset_with_rsr(self, rsr):
        """Reset the MCU (Renode reloads the ELF) with RCC_RSR reading rsr afterwards."""
        hook = f"if offset == 0xD0: value = {rsr:#x}" if rsr is not None else ""
        self.query("pause")
        self.query(f'sysbus SetHookAfterPeripheralRead sysbus.rcc "{hook}"')
        self.query("machine Reset")
        # The H743 model resets VTOR to 0; the image's vectors are in flash.
        self.query("cpu VectorTableOffset 0x08000000")
        # The reset drops bus watchpoints and the NVIC frequency; install the clock hook again.
        self.query("cpu PerformanceInMips %d" % MIPS)
        if os.environ.get("OAMR_E2E_CLOCK", "1") == "1":
            self.query("e2e_clock")
        self.query(f"e2e_throttle {THROTTLE_MS}" if THROTTLE_MS > 0 else "e2e_time")
        self.query("start")

    def bus_off(self, peripheral, on):
        """Register-level bus-off: FDCAN PSR (offset 0x44) reads with BO (bit 7) set while on.
        Nothing electrical is modelled: the MCAN model keeps sending and receiving."""
        hook = 'if offset == 0x44: value = value | 0x80' if on else ""
        self.query(f'sysbus SetHookAfterPeripheralRead sysbus.{peripheral} "{hook}"')

    def times(self):
        """(virtual_s, wall_s) since the throttle started."""
        for ln in reversed(self.query("e2e_time")):
            if "E2E_TIME" in ln:
                d = json.loads(ln[ln.index("{"):])
                return d["virtual_s"], d["wall_s"]
        raise ValueError("no E2E_TIME line")

    def stop(self):
        try:
            self.monitor("quit")
            self.proc.wait(timeout=20)
        except (OSError, ValueError, subprocess.TimeoutExpired):
            os.killpg(self.proc.pid, signal.SIGKILL)
            self.proc.wait(timeout=5)
        self.log.close()


class Agent:
    """micro-ROS agent on the Renode pty: docker image or local binary."""

    def __init__(self, pty, out):
        self.pty, self.out, self.n, self.proc = pty, out, 0, None
        self.name = f"oamr_e2e_agent_{os.getpid()}"

    def start(self):
        self.n += 1
        dev = os.path.realpath(self.pty)
        log = open(self.out / f"agent-{self.n}.log", "w", encoding="utf-8")
        if AGENT_BIN:
            cmd = [AGENT_BIN, "serial", "--dev", dev, "-b", "115200", "-v4"]
        else:
            subprocess.run(["docker", "rm", "-f", self.name], capture_output=True)
            cmd = ["docker", "run", "--rm", "--name", self.name, "--net", "host", "--ipc", "host",
                   "--privileged", "-v", "/dev:/dev", "-e", f"ROS_DOMAIN_ID={DOMAIN}",
                   AGENT_IMAGE, "serial", "--dev", dev, "-b", "115200", "-v4"]
        env = dict(os.environ, ROS_DOMAIN_ID=DOMAIN)
        self.proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, env=env)

    def stop(self):
        if self.proc is None:
            return
        if not AGENT_BIN:
            subprocess.run(["docker", "rm", "-f", self.name], capture_output=True)
        self.proc.terminate()
        try:
            self.proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            self.proc.kill()
        self.proc = None


class Trace:
    """candump -L of one interface into OUT/<iface>.log, parsed on demand."""

    def __init__(self, iface, out):
        self.path = out / f"{iface}.candump.log"
        self.fh = open(self.path, "w", encoding="utf-8")
        self.proc = subprocess.Popen(["candump", "-L", iface], stdout=self.fh,
                                     stderr=subprocess.STDOUT, start_new_session=True)

    def frames(self, since=0.0):
        """[(t, id, bytes)] with t in host wall seconds (time.time())."""
        out = []
        for ln in self.path.read_text(errors="replace").splitlines():
            m = re.match(r"\((\d+\.\d+)\) \S+ ([0-9A-Fa-f]+)#([0-9A-Fa-f]*)", ln)
            if m and float(m.group(1)) >= since:
                out.append((float(m.group(1)), int(m.group(2), 16), bytes.fromhex(m.group(3))))
        return out

    def stop(self):
        self.proc.terminate()
        self.proc.wait(timeout=5)
        self.fh.close()


class Ctl017:
    """upperbody-fw ctl017_sim (the CTL-017 application and CANopen dictionary, host build)."""

    def __init__(self, out):
        self.log = open(out / "ctl017_sim.log", "w", encoding="utf-8")
        self.proc = subprocess.Popen([str(CTL017_SIM), "--iface", LIFT_IF] + CTL017_ARGS,
                                     stdin=subprocess.PIPE, stdout=self.log,
                                     stderr=subprocess.STDOUT, text=True)

    def send(self, line):
        self.proc.stdin.write(line + "\n")
        self.proc.stdin.flush()

    def stop(self):
        self.proc.terminate()
        try:
            self.proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.proc.kill()
        self.log.close()


def _msg_dict(msg):
    from rosidl_runtime_py import message_to_ordereddict
    return json.loads(json.dumps(message_to_ordereddict(msg), default=str))


class Ros:
    """rclpy node: records every message of the image's topics, publishes /cmd_vel."""

    TOPICS = ("/base/status", "/base/aux_status", "/odom/unfiltered")

    def __init__(self, out):
        os.environ["ROS_DOMAIN_ID"] = DOMAIN
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                               qos_profile_sensor_data)
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from openamr_base_msgs.msg import BaseAuxStatus, BaseStatus
        self.rclpy = rclpy
        self.Twist = Twist
        self.ctx = rclpy.Context()
        rclpy.init(context=self.ctx, domain_id=int(DOMAIN))
        self.node = rclpy.create_node("oamr_renode_e2e", context=self.ctx)
        self.lock = threading.Lock()
        self.msgs = {t: [] for t in self.TOPICS}
        self.log = open(out / "topics.jsonl", "w", encoding="utf-8")
        latched = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic, typ, qos in (("/base/status", BaseStatus, latched),
                                ("/base/aux_status", BaseAuxStatus, latched),
                                ("/odom/unfiltered", Odometry, qos_profile_sensor_data)):
            self.node.create_subscription(typ, topic, self._cb(topic), qos)
        self.pub = self.node.create_publisher(Twist, "/cmd_vel", 10)
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(self.node)
        self._run = True
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _cb(self, topic):
        def cb(msg):
            d = _msg_dict(msg)
            t = time.time()
            with self.lock:
                self.msgs[topic].append((t, d))
                self.log.write(json.dumps({"t": t, "topic": topic, "msg": d}) + "\n")
                self.log.flush()
        return cb

    def _spin(self):
        while self._run and self.ctx.ok():
            self.ex.spin_once(timeout_sec=0.05)

    def since(self, topic, t0):
        with self.lock:
            return [d for t, d in self.msgs[topic] if t >= t0]

    def last(self, topic):
        with self.lock:
            return self.msgs[topic][-1][1] if self.msgs[topic] else None

    def wait_msg(self, topic, pred=lambda d: True, timeout=10.0, since=None):
        t0 = time.time() if since is None else since
        return wait_for(lambda: next((d for d in reversed(self.since(topic, t0)) if pred(d)),
                                     None), timeout)

    def cmd_vel(self, linear, angular, seconds, rate_hz=10.0):
        """Publish one Twist at rate_hz for seconds (wall time)."""
        msg = self.Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.pub.publish(msg)
            time.sleep(1.0 / rate_hz)

    def cmd_vel_stream(self, linear, angular, rate_hz=10.0):
        """Start publishing in the background; returns a stop() callable."""
        done = threading.Event()
        msg = self.Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)

        def run():
            while not done.is_set():
                self.pub.publish(msg)
                done.wait(1.0 / rate_hz)
        th = threading.Thread(target=run, daemon=True)
        th.start()

        def stop():
            done.set()
            th.join(timeout=2)
        return stop

    def stop(self):
        self._run = False
        self.thread.join(timeout=2)
        self.node.destroy_node()
        self.rclpy.shutdown(context=self.ctx)
        self.log.close()


class Rig:
    """Brings the whole chain up for one image; stop() tears it down and keeps the artifacts."""

    def __init__(self, image, out, zlac=True, rsr=None):
        self.rsr = rsr
        self.image, self.out = image, Path(out).resolve()
        if self.out.exists():
            shutil.rmtree(self.out)
        self.out.mkdir(parents=True)
        self.elf = ELF[image].resolve()
        self.parts = []
        self.zlac = None
        self.drive_bus = self.lift_bus = None
        try:
            self._start(zlac)
        except BaseException:
            self.stop()
            raise

    def _start(self, zlac):
        import can
        self.trace1 = self._keep(Trace(DRIVE_IF, self.out))
        self.trace3 = self._keep(Trace(LIFT_IF, self.out))
        self.drive_bus = can.Bus(interface="socketcan", channel=DRIVE_IF)
        self.lift_bus = can.Bus(interface="socketcan", channel=LIFT_IF)
        if zlac:
            from zlac8015d_pdo import ZlacPdoEmulator
            self.zlac = ZlacPdoEmulator(self.drive_bus, node_id=1, profile="commissioned").start()
        self.ctl017 = self._keep(Ctl017(self.out))
        self.ros = self._keep(Ros(self.out))
        self.t_start = time.time()
        self.renode = self._keep(Renode(self.elf, self.out, self.rsr))
        if not wait_for(lambda: os.path.exists(self.renode.pty), 120):
            raise RuntimeError("Renode did not create the USART3 pty; see renode.log")
        self.agent = self._keep(Agent(self.renode.pty, self.out))
        self.agent.start()

    def _keep(self, part):
        self.parts.append(part)
        return part

    def lift_nmt_start(self):
        """CiA 301 NMT start remote node 0x10 from the harness (the image does not send it:
        known defect owned by fw8-qa-fixes)."""
        import can
        self.lift_bus.send(can.Message(arbitration_id=0x000, data=[0x01, 0x10],
                                       is_extended_id=False))

    def symbol(self, name):
        return symbol(self.elf, name)

    def stop(self):
        if self.zlac is not None:
            self.zlac.stop()
        for p in reversed(self.parts):
            try:
                p.stop()
            except Exception as e:  # keep tearing down; the artifacts matter more
                print(f"teardown {type(p).__name__}: {e}", file=sys.stderr)
        for b in (self.drive_bus, self.lift_bus):
            if b is not None:
                b.shutdown()
