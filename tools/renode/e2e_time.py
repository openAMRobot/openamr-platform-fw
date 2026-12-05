# SPDX-License-Identifier: MIT
# Loaded INTO Renode (IronPython 2.7) with "include @tools/renode/e2e_time.py" by
# tests/renode_e2e/rig.py. Two monitor commands:
#
#   e2e_throttle ms    virtual time may not run ahead of wall time by more than one slice of
#                      ms. The CAN emulators on vcan0/vcan1 and the micro-ROS agent run in wall
#                      time; without the throttle the firmware's 300 ms heartbeat timeouts and
#                      its 10 Hz status would be measured on a faster clock than the bus.
#                      Renode may still run slower than wall time (it is an upper bound only).
#   e2e_clock          make the SysTick input frequency of the model follow every value the
#                      firmware writes to SystemCoreClock, so one HAL tick is one millisecond
#                      of virtual time. Renode's H7 RCC model keeps no PLL registers: the HAL
#                      computes a core clock that is not the board's and programs SysTick from
#                      it, while the model runs SysTick at its fixed platform frequency. Clock
#                      tree, baud rates and CAN bit timing are therefore not checked.
#   e2e_time           print one "E2E_TIME {json}" line: virtual and wall seconds since the
#                      first call of either command.
#
# Same pattern as the telemetry stub of tools/renode/renode_canopen_stub.py (tlm_throttle_start).
from Antmicro.Renode.Core import EmulationManager
from Antmicro.Renode.Peripherals.Bus import Access, BusHookDelegate, SysbusAccessWidth
from Antmicro.Renode.Time import TimeInterval
from System import Action, UInt64

E2E = {"wall": None, "virtual0": 0.0, "generation": 0}


def _machine():
    return list(EmulationManager.Instance.CurrentEmulation.Machines)[0]


def _start_wall(machine):
    from System.Diagnostics import Stopwatch
    if E2E["wall"] is None:
        E2E["wall"] = Stopwatch.StartNew()
        E2E["virtual0"] = machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds


def mc_e2e_throttle(slice_ms):
    from System.Diagnostics import Stopwatch
    from System.Threading import Thread
    machine = _machine()
    _start_wall(machine)
    E2E["generation"] += 1
    generation = E2E["generation"]
    slice_us = int(slice_ms) * 1000
    watch = Stopwatch.StartNew()

    def tick(_ts):
        if generation != E2E["generation"]:
            return
        ahead_ms = slice_us / 1000 - watch.ElapsedMilliseconds
        if ahead_ms > 0:
            Thread.Sleep(int(ahead_ms))
        watch.Restart()
        machine.ScheduleAction(TimeInterval.FromMicroseconds(UInt64(slice_us)), Action[TimeInterval](tick))
    machine.ScheduleAction(TimeInterval.FromMicroseconds(UInt64(slice_us)), Action[TimeInterval](tick))


def mc_e2e_time():
    machine = _machine()
    _start_wall(machine)
    print 'E2E_TIME {"virtual_s":%.6f,"wall_s":%.6f}' % (
        machine.LocalTimeSource.ElapsedVirtualTime.TotalSeconds - E2E["virtual0"],
        E2E["wall"].ElapsedMilliseconds / 1000.0)


def mc_e2e_clock():
    machine = _machine()
    bus = machine.SystemBus
    nvic = machine["sysbus.nvic"]

    def on_write(cpu, addr, width, value):
        if value != 0:
            nvic.Frequency = int(value)
            print "E2E_CLOCK SystemCoreClock=%d" % value
    if "clock_addr" not in E2E:  # symbols are gone after machine Reset; keep the address
        E2E["clock_addr"] = bus.GetSymbolAddress("SystemCoreClock")
    bus.AddWatchpointHook(E2E["clock_addr"], SysbusAccessWidth.DoubleWord,
                          Access.Write, BusHookDelegate(on_write))
