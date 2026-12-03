#!/usr/bin/env python3
"""ZLAC8015D emulator with PDOs: the #63 node plus the PDO map of fw3-drive-a.

Adds to Zlac8015dEmulator (tools/can_sil/zlac8015d_emulator.py, platform-fw #63):
- PDO communication and mapping objects 1401h/1601h (RPDO1), 1800h-1802h and 1A00h-1A02h
  (TPDO0-2), read by SDO upload like the rest of the OD. Mapping word = index << 16 |
  sub << 8 | bits (vendor CANopen routine V1.07 p.7). profile="factory" leaves every map
  empty (routine p.28 to p.30), profile="commissioned" loads the map the firmware pins.
- TPDOs while NMT OPERATIONAL, each built from its mapping and sent every event timer
  (1800h:05 etc., ms). RPDO1 (300h + node) writes 60FFh:01/02 per the 1601h map, only in
  OPERATIONAL (CiA 301: PDOs are ignored in PRE-OPERATIONAL).
- 6064h:01/02 position counts integrated from the actual speed; counts per wheel revolution
  is a parameter (TODO(Evans): the real drive's 6064h resolution is not recorded).
- Objects that wait for an Evans ruling, present with a value so the read-back can report
  them: 2026h:03 (I/O emergency stop mode), 2026h:06, 2030h:02 (X0 function), 1018h:01.
- Test oracle only: inject_feedback(rpm_left, rpm_right) forces the actual speeds whatever
  the target, so odometry and the status are checked with the drive never enabled (PR 1).
  The real drive is never asked to do this.

Unknown V4.2 behaviour, each a parameter here and listed in the report: whether the drive
boots OPERATIONAL (start_operational, #63 default True), 1017h unit, 2000h meaning of
"communication", 6064h resolution, 2026h:05/06 meaning.
"""
import struct
import threading

from canopen_common import NMT_OPERATIONAL, NMT_PRE_OPERATIONAL
from zlac8015d_emulator import Zlac8015dEmulator

RPDO1_COB = 0x300
TPDO_COB = (0x180, 0x280, 0x380)

COMMISSIONED = {
    (0x1401, 0x02): 0xFF,
    (0x1601, 0x00): 2, (0x1601, 0x01): 0x60FF0120, (0x1601, 0x02): 0x60FF0220,
    (0x1A00, 0x00): 2, (0x1A00, 0x01): 0x60640120, (0x1A00, 0x02): 0x60640220,
    (0x1800, 0x05): 20,
    (0x1A01, 0x00): 2, (0x1A01, 0x01): 0x606C0120, (0x1A01, 0x02): 0x606C0220,
    (0x1801, 0x05): 20,
    (0x1A02, 0x00): 1, (0x1A02, 0x01): 0x60410010,
    (0x1802, 0x05): 20,
}


class ZlacPdoEmulator(Zlac8015dEmulator):
    def __init__(self, bus, node_id=1, heartbeat_ms=100, profile="commissioned",
                 counts_per_rev=16384, start_operational=True, signed_left=1, signed_right=1):
        super().__init__(bus, node_id, heartbeat_ms)
        od = self.od
        od.add(0x1018, 1, 4, 0x100, rw="ro")
        od.add(0x1401, 1, 4, RPDO1_COB + node_id)
        od.add(0x1401, 2, 1, 0xFF)
        for idx in (0x1601, 0x1A00, 0x1A01, 0x1A02):
            od.add(idx, 0, 1, 0)
            for sub in (1, 2, 3, 4):
                od.add(idx, sub, 4, 0)
        for n, idx in enumerate((0x1800, 0x1801, 0x1802)):
            od.add(idx, 1, 4, TPDO_COB[n] + node_id)
            od.add(idx, 2, 1, 0xFF)
            od.add(idx, 5, 2, 0)
        for sub in (1, 2):
            od.add(0x6064, sub, 4, 0, signed=True, rw="ro")
        od.add(0x2026, 3, 2, 0)   # I/O emergency stop mode, TODO(Evans) ruling
        od.add(0x2026, 6, 2, 0)   # p.36: velocity overshoot; revision list: resolution
        od.add(0x2030, 2, 2, 0)   # X0 function, TODO(Evans) ruling
        if profile == "commissioned":
            for (i, s), v in COMMISSIONED.items():
                od.set(i, s, v)
        elif profile != "factory":
            raise ValueError("profile must be 'factory' or 'commissioned'")
        self.profile = profile
        self.counts_per_rev = counts_per_rev
        self.sign = (signed_left, signed_right)
        self.nmt_state = NMT_OPERATIONAL if start_operational else NMT_PRE_OPERATIONAL
        self.start_operational = start_operational
        self.injected = None
        self.pos = [0.0, 0.0]
        self.tpdo_due = [0.0, 0.0, 0.0]
        self.rpdo_rx = 0
        self.rpdo_nonzero = 0
        self.rpdo_ignored = 0
        self.tpdo_sent = [0, 0, 0]
        self.malformed_rx = 0
        self.pdo_lock = threading.RLock()

    # --- test oracle --------------------------------------------------------------
    def inject_feedback(self, rpm_left, rpm_right):
        with self.lock:
            self.injected = (float(rpm_left), float(rpm_right))

    def clear_injection(self):
        with self.lock:
            self.injected = None

    def power_cycle(self):
        with self.lock:
            super().power_cycle()
            self.pos = [0.0, 0.0]
            self.nmt_state = NMT_OPERATIONAL if self.start_operational else NMT_PRE_OPERATIONAL

    # --- PDO ------------------------------------------------------------------------
    def _map(self, idx):
        n = self.od.get(idx, 0)
        return [self.od.get(idx, s) for s in range(1, min(n, 4) + 1)]

    def on_rx_frame(self, msg):
        super().on_rx_frame(msg)
        if msg.arbitration_id != RPDO1_COB + self.node_id:
            return
        self.rpdo_rx += 1
        if self.nmt_state != NMT_OPERATIONAL:
            self.rpdo_ignored += 1
            return
        data = bytes(msg.data)
        offset = 0
        values = []
        for word in self._map(0x1601):
            bits = word & 0xFF
            size = bits // 8
            if size not in (1, 2, 4) or offset + size > len(data):
                self.malformed_rx += 1
                return
            fmt = {1: "<b", 2: "<h", 4: "<i"}[size]
            values.append((word >> 16, (word >> 8) & 0xFF, struct.unpack(fmt, data[offset:offset + size])[0]))
            offset += size
        if offset != len(data) or not values:
            self.malformed_rx += 1
            return
        if any(v for _, _, v in values):
            self.rpdo_nonzero += 1
        for index, sub, value in values:
            self.on_write(index, sub, value)

    def tick(self, dt):
        super().tick(dt)
        if self.injected is not None:
            for i in (0, 1):
                self.rpm[i] = self.injected[i]
                self.od.set(0x606C, i + 1, int(round(self.rpm[i] * 10)))
        for i in (0, 1):
            self.pos[i] += self.rpm[i] / 60.0 * dt * self.counts_per_rev
            c = int(round(self.pos[i]))
            c = (c + 2 ** 31) % 2 ** 32 - 2 ** 31  # I32 wrap like the drive counter
            self.od.set(0x6064, i + 1, c)
        if self.nmt_state != NMT_OPERATIONAL:
            return
        now = self._now()
        for n, (cobbase, maps) in enumerate(zip(TPDO_COB, (0x1A00, 0x1A01, 0x1A02))):
            period = self.od.get(0x1800 + n, 5)
            words = self._map(maps)
            if period <= 0 or not words or now < self.tpdo_due[n]:
                continue
            self.tpdo_due[n] = now + period / 1000.0
            payload = b""
            for word in words:
                size = (word & 0xFF) // 8
                value = self.od.get(word >> 16, (word >> 8) & 0xFF)
                payload += (value & (2 ** (8 * size) - 1)).to_bytes(size, "little")
            if len(payload) <= 8:
                self._send(cobbase + self.node_id, payload)
                self.tpdo_sent[n] += 1
