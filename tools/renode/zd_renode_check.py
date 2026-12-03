#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Option B Renode check: boot the zd_pwm_encoder-renode-Debug image and read
the RAM mailbox (App/Inc/app_zd_mailbox.h).

Functional check only. Renode 1.16.1 has no STM32H723 model (the H743
description plus tests/renode/stm32h723-additions.repl is used), no TIM23 and
no encoder mode, so the encoder counters come from the mailbox (counter-fake
build, OAMR_ZD_FAKE_COUNTERS). Without the SIL SysTick helper the HAL tick
does not follow virtual time (SysTick reload is set for the firmware's core
clock, Renode runs SysTick at its platform frequency), so the 50 Hz check is
made against the firmware time base (uwTick): control ticks per HAL ms.

Checks:
  boot: magic, version, BOOT and DISABLE logged, no-output adapter, outputs
        disabled, fake-counter build, NO_PROVIDER inhibit, ticks running;
  counters: written raw values (with a 16-bit wrap on the left counter and a
        32-bit wrap on the right) appear as accumulated positions with the
        lab mounting signs; a jump above 512 counts is dropped;
  outputs: every APPLY entry in the log is NONE with zero duty.

usage: zd_renode_check.py RENODE_DIR ELF [--json OUT]
"""
import argparse
import json
import os
import re
import subprocess
import sys
import tempfile

MAGIC = 0x5A44424D
# Offsets in app_zd_mailbox_t (all 32-bit fields before the log).
OFF = {
    'magic': 0, 'version': 4, 'ticks': 8, 'tick_overruns': 12, 'max_tick_us': 16,
    'inhibit': 20, 'state': 24, 'outputs_enabled': 28, 'real_output': 32,
    'encoders_ready': 36, 'fake_counters': 40, 'pwm_period': 44,
    'position0': 48, 'position1': 52, 'measured0': 56, 'measured1': 60,
    'target0': 64, 'target1': 68, 'log_total': 72,
    'ev_boot': 76 + 4 * 1, 'ev_apply': 76 + 4 * 2, 'ev_disable': 76 + 4 * 3,
    'counter_read_failures': 128, 'jumps0': 132, 'jumps1': 136,
    'command_timeout_us': 140, 'fake_raw0': 144, 'fake_raw1': 148,
}
LOG_OFF = 152
LOG_N = 16
LOG_SIZE = 12


def symbol(elf, name):
    out = subprocess.run(['arm-none-eabi-nm', elf], check=True, capture_output=True,
                         text=True).stdout
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[2] == name:
            return int(parts[0], 16)
    raise SystemExit('%s not in %s (not a zd_pwm_encoder image?)' % (name, elf))


def mailbox_addr(elf):
    return symbol(elf, 'app_zd_mailbox')


def model(seq, limit=512):
    """Independent model of the expected positions: modular delta per counter
    width, jumps above limit dropped, left mounted inverted (lab config)."""
    out = ([], [])
    for w, bits, sign in ((0, 16, -1), (1, 32, 1)):
        last, pos = 0, 0
        for raw in (x[w] for x in seq):
            d = (raw - last) % (1 << bits)
            if d >= 1 << (bits - 1):
                d -= 1 << bits
            last = raw
            if abs(d) <= limit:
                pos += sign * d
            out[w].append(pos)
    return out


def s32(v):
    return v - (1 << 32) if v & 0x80000000 else v


class Renode:
    """Builds one monitor command list; values are read back in order."""

    def __init__(self, base):
        self.base = base
        self.cmds = []
        self.reads = []

    def read(self, label, offset):
        self.cmds.append('sysbus ReadDoubleWord 0x%08x' % (self.base + offset))
        self.reads.append(label)

    def read_abs(self, label, addr):
        self.cmds.append('sysbus ReadDoubleWord 0x%08x' % addr)
        self.reads.append(label)

    def write(self, offset, value):
        self.cmds.append('sysbus WriteDoubleWord 0x%08x 0x%08x' % (self.base + offset,
                                                                 value & 0xFFFFFFFF))

    def run(self, seconds):
        self.cmds.append('emulation RunFor "00:00:%02d.%03d"' % (int(seconds),
                                                                int(seconds * 1000) % 1000))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('renode_dir')
    ap.add_argument('elf')
    ap.add_argument('--json')
    a = ap.parse_args()
    repo = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    additions = os.path.join(repo, 'tests', 'renode', 'stm32h723-additions.repl')
    base = mailbox_addr(a.elf)
    tmp = tempfile.mkdtemp(prefix='zd_renode_')
    console = os.path.join(tmp, 'console.txt')
    resc = os.path.join(tmp, 'zd.resc')
    with open(resc, 'w') as f:
        f.write('\n'.join([
            'mach create "zd"',
            'machine LoadPlatformDescription @platforms/cpus/stm32h743.repl',
            'machine LoadPlatformDescription @%s' % additions,
            'sysbus Tag <0x58024804, 0x58024807> "CSR1" 0x2000',
            'sysbus LoadELF @%s' % os.path.abspath(a.elf),
            'cpu VectorTableOffset 0x08000000',
            'sysbus.usart3 CreateFileBackend @%s true' % console,
            'logLevel 3',
        ]) + '\n')

    uwtick = symbol(a.elf, 'uwTick')
    r = Renode(base)
    r.run(1.0)
    # 50 Hz loop against the firmware time base: control ticks vs HAL ms.
    r.read_abs('cad.ms0', uwtick)
    r.read('cad.ticks0', OFF['ticks'])
    r.run(1.0)
    r.read_abs('cad.ms1', uwtick)
    r.read('cad.ticks1', OFF['ticks'])
    r.read('cad.overruns', OFF['tick_overruns'])
    r.cmds.append('sysbus ReadDoubleWord 0xE000E014')  # SYST_RVR
    r.reads.append('systick.load')
    for k in ('magic', 'version', 'ticks', 'inhibit', 'state', 'outputs_enabled', 'real_output',
              'encoders_ready', 'fake_counters', 'pwm_period', 'log_total', 'ev_boot',
              'ev_disable', 'command_timeout_us', 'position0', 'position1'):
        r.read('boot.' + k, OFF[k])
    # Left: 16-bit counter, encoder mounted inverted: raw falls going forward.
    # Right: 32-bit counter. Steps below the 512-count jump limit.
    # The mailbox is zeroed at boot, so both counters seed at raw 0.
    seq = [(65500, 0xFFFFFF00), (65200, 0xFFFFFFF0), (64900, 0x00000050), (65400, 0x000001A0),
           (200, 0x000002F0)]
    for i, (l, rr) in enumerate(seq):
        r.write(OFF['fake_raw0'], l)
        r.write(OFF['fake_raw1'], rr)
        r.run(0.2)
        r.read('step%d.position0' % i, OFF['position0'])
        r.read('step%d.position1' % i, OFF['position1'])
    # Jump: +5000 counts at once on the right.
    r.write(OFF['fake_raw1'], 0x000002F0 + 5000)
    r.run(0.2)
    for k in ('position1', 'jumps1', 'jumps0', 'counter_read_failures', 'inhibit',
              'outputs_enabled', 'ticks', 'ev_apply', 'log_total'):
        r.read('jump.' + k, OFF[k])
    for i in range(LOG_N):
        r.read('log%d.a' % i, LOG_OFF + i * LOG_SIZE + 4)  # event, wheel, dir, pad
        r.read('log%d.b' % i, LOG_OFF + i * LOG_SIZE + 8)  # compare
    r.cmds.append('quit')

    cmd = ['./renode', '--disable-gui', '--console', '-e',
           'include @%s; ' % resc + '; '.join(r.cmds)]
    p = subprocess.run(cmd, cwd=a.renode_dir, capture_output=True, text=True, timeout=600)
    values = [int(m, 16) for m in re.findall(r'^0x([0-9A-Fa-f]{8})\s*$', p.stdout, re.M)]
    if len(values) != len(r.reads):
        sys.stderr.write(p.stdout[-3000:] + p.stderr[-2000:])
        raise SystemExit('expected %d values, got %d' % (len(r.reads), len(values)))
    v = dict(zip(r.reads, values))

    checks = []

    def check(name, ok, detail=''):
        checks.append({'check': name, 'ok': bool(ok), 'detail': detail})

    check('magic', v['boot.magic'] == MAGIC, hex(v['boot.magic']))
    check('version 1', v['boot.version'] == 1)
    check('ticks running', v['boot.ticks'] > 10, str(v['boot.ticks']))
    d_ms = v['cad.ms1'] - v['cad.ms0']
    d_t = v['cad.ticks1'] - v['cad.ticks0']
    check('control loop every 20 HAL ms', d_ms > 100 and abs(d_t - d_ms / 20.0) <= 1.0,
          '%d ticks in %d HAL ms (%.2f Hz of firmware time), SYST_RVR %d' %
          (d_t, d_ms, d_t * 1000.0 / d_ms if d_ms else 0, v['systick.load']))
    check('no tick overruns', v['cad.overruns'] == 0, str(v['cad.overruns']))
    check('BOOT logged once', v['boot.ev_boot'] == 1, str(v['boot.ev_boot']))
    check('DISABLE logged at start', v['boot.ev_disable'] >= 1, str(v['boot.ev_disable']))
    check('no-output adapter', v['boot.real_output'] == 0)
    check('outputs disabled', v['boot.outputs_enabled'] == 0)
    check('counter-fake build', v['boot.fake_counters'] == 1)
    check('encoder timers not configured', v['boot.encoders_ready'] == 0)
    check('NO_PROVIDER inhibit', (v['boot.inhibit'] & 0x0001) != 0, hex(v['boot.inhibit']))
    check('drive state DISABLED', v['boot.state'] == 0)
    check('timeout baseline 200 ms', v['boot.command_timeout_us'] == 200000)
    check('pwm period plausible', 1000 <= v['boot.pwm_period'] <= 65536, str(v['boot.pwm_period']))
    exp_l, exp_r = model(seq)
    got_l = [s32(v['step%d.position0' % i]) for i in range(len(seq))]
    got_r = [s32(v['step%d.position1' % i]) for i in range(len(seq))]
    check('left 16-bit wrap and sign', got_l == exp_l, 'got %s exp %s' % (got_l, exp_l))
    check('right 32-bit wrap', got_r == exp_r, 'got %s exp %s' % (got_r, exp_r))
    check('jump dropped', s32(v['jump.position1']) == exp_r[-1] and v['jump.jumps1'] == 1,
          'pos %d jumps %d' % (s32(v['jump.position1']), v['jump.jumps1']))
    check('no read failures', v['jump.counter_read_failures'] == 0)
    check('still inhibited, outputs disabled',
          (v['jump.inhibit'] & 0x0001) != 0 and v['jump.outputs_enabled'] == 0)
    check('APPLY entries logged', v['jump.ev_apply'] > 0, str(v['jump.ev_apply']))
    bad = []
    for i in range(min(LOG_N, v['jump.log_total'])):
        a_ = v['log%d.a' % i]
        ev, dirn = a_ & 0xFF, (a_ >> 16) & 0xFF
        if ev == 2 and (dirn != 0 or v['log%d.b' % i] != 0):
            bad.append(i)
    check('logged outputs all NONE / zero duty', not bad, str(bad))

    ok = all(c['ok'] for c in checks)
    for c in checks:
        print('%s %s %s' % ('PASS' if c['ok'] else 'FAIL', c['check'], c['detail']))
    with open(console, 'rb') as f:
        banner = f.read().decode('ascii', 'replace')
    print('console: %s' % ' | '.join(l.strip() for l in banner.splitlines() if l.strip())[:300])
    if a.json:
        with open(a.json, 'w') as f:
            json.dump({'ok': ok, 'checks': checks, 'raw': v, 'mailbox': hex(base)}, f, indent=1)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
