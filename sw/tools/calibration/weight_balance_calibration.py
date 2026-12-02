#!/usr/bin/env python3
#
# Copyright (C) 2026 Freek van Tienen
#
# This file is part of paparazzi.
#
# paparazzi is free software; you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation; either version 2, or (at your option)
# any later version.
#
# paparazzi is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with paparazzi; see the file COPYING.  If not, see
# <http://www.gnu.org/licenses/>.
#
"""
Calibrate the load cells of the weight_balance module against scales under the wheels.

Steps (interactive, with the aircraft and link/server running):
  1. tare: lift the aircraft so no wheel carries load, the offsets are the averaged raw readings
  2. load cases: put the aircraft on the scales (e.g. a Xicoy CG meter), type the scale readings (or read
     them from the CG meter with --cgmeter), repeat with different loads (at least 2, more is better,
     lift and set it down between cases)
  3. the scale of each wheel is fitted on all cases, the residuals, total mass and CG errors are shown,
     the data is saved (CSV) and optionally a plot, and the airframe defines are printed or written

Only the raw counts of the WEIGHT_BALANCE message are used, so the current calibration of the aircraft
does not matter. A saved CSV can be fitted again without the aircraft (--replay).

Xicoy CG meter over Bluetooth (--cgmeter, needs bleak: pip3 install bleak, and a Bluetooth adapter):
  the readings of the three pads (1 nose/tail = front, 2 left main, 3 right main) are averaged over the same
  time as the load cells instead of typed in. Switch the meter on and disconnect the phone app first
  (the meter takes one connection). The meter is zeroed during the tare step (aircraft lifted off the
  pads), or in a separate step with --check; the tare of the phone app is not used. Without an address
  the meter is searched for; --cgmeter-monitor only shows the live readings (no aircraft needed).

Examples:
  weight_balance_calibration.py --ac 1 --airframe conf/airframes/myac.xml
  weight_balance_calibration.py --ac 1 --airframe conf/airframes/myac.xml --cgmeter
  weight_balance_calibration.py --cgmeter-monitor
  weight_balance_calibration.py --replay wb_cal.csv --airframe conf/airframes/myac.xml --write
  weight_balance_calibration.py --ac 1 --airframe conf/airframes/myac.xml --check
"""

import argparse
import csv
import datetime
import os
import re
import statistics
import struct
import sys
import threading
import time

G = 9.81


# --------------------------------------------------------------------------
# Airframe: WEIGHT_BALANCE section
# --------------------------------------------------------------------------

def parse_array(value):
    return [float(v) for v in value.strip().strip('{}').split(',') if v.strip()]


def read_airframe(path):
    """ The defines of the WEIGHT_BALANCE section, as a dict name -> value string """
    text = open(path).read()
    m = re.search(r'<section\s+name="WEIGHT_BALANCE"[^>]*>(.*?)</section>', text, re.S)
    if m is None:
        raise SystemExit("no WEIGHT_BALANCE section in %s" % path)
    return dict(re.findall(r'<define\s+name="([A-Z0-9_]+)"\s+value="([^"]*)"', m.group(1)))


def write_airframe(path, values):
    """ Set (or add) defines of the WEIGHT_BALANCE section, keeping the rest of the file as it is """
    text = open(path).read()
    m = re.search(r'(<section\s+name="WEIGHT_BALANCE"[^>]*>)(.*?)(\n(\s*)</section>)', text, re.S)
    if m is None:
        raise SystemExit("no WEIGHT_BALANCE section in %s" % path)
    body = m.group(2)
    indent = m.group(4) + '  '
    for name, value in values.items():
        pat = r'(<define\s+name="%s"\s+value=")[^"]*(")' % name
        if re.search(pat, body):
            body = re.sub(pat, lambda mm: mm.group(1) + value + mm.group(2), body)
        else:
            body += '\n%s<define name="%s" value="%s"/>' % (indent, name, value)
    text = text[:m.start(2)] + body + text[m.end(2):]
    open(path, 'w').write(text)


def fmt_array(values, fmt):
    return '{' + ', '.join(fmt % v for v in values) + '}'


# --------------------------------------------------------------------------
# Aircraft: averaged raw readings of WEIGHT_BALANCE over Ivy
# --------------------------------------------------------------------------

class WeightBalanceListener(object):
    """ Collects the WEIGHT_BALANCE messages of one aircraft (decoded by link from MODULE_SPECIFIC) """

    def __init__(self, ac_id, nb_wheels, bus):
        from ivy.std_api import IvyInit, IvyStart, IvyBindMsg
        self.nb = nb_wheels
        self.lock = threading.Lock()
        self.rows = []
        self.last = None
        IvyInit("weight_balance_calibration", "", 0, lambda *a: None, lambda *a: None)
        IvyStart(bus)
        IvyBindMsg(self._cb, r"^%d WEIGHT_BALANCE (.*)" % ac_id)

    def _cb(self, agent, payload):
        f = payload.split(' ')
        try:
            row = {'mass': float(f[0]), 'cg_x': float(f[1]), 'cg_y': float(f[2]), 'valid': f[3] in ('1', 'YES'),
                   'force': [float(x) for x in f[4].split(',')[:self.nb]],
                   'raw': [float(x) for x in f[5].split(',')[:self.nb]]}
        except (IndexError, ValueError):
            return
        with self.lock:
            self.rows.append(row)
            self.last = time.time()

    def average(self, seconds):
        with self.lock:
            self.rows = []
        t0 = time.time()
        while time.time() - t0 < seconds:
            time.sleep(0.2)
            sys.stdout.write("\r  averaging %4.1f s, %d messages" % (time.time() - t0, len(self.rows)))
            sys.stdout.flush()
        print()
        with self.lock:
            rows = list(self.rows)
        if len(rows) < 3:
            raise RuntimeError("only %d WEIGHT_BALANCE messages: is link running and is WEIGHT_BALANCE "
                               "in the telemetry of the aircraft?" % len(rows))
        raw = [statistics.mean(r['raw'][i] for r in rows) for i in range(self.nb)]
        std = [statistics.pstdev(r['raw'][i] for r in rows) for i in range(self.nb)]
        return raw, std, rows

    def stop(self):
        from ivy.std_api import IvyStop
        IvyStop()


# --------------------------------------------------------------------------
# Scales
# --------------------------------------------------------------------------

def ask_scales(names):
    """ Scale readings in grams typed by the user, in the order of names; None to stop """
    while True:
        s = input("  scale readings [g] (%s), empty to stop: " % ' '.join(names)).strip()
        if not s:
            return None
        try:
            v = [float(x) for x in re.split(r'[,\s]+', s)]
        except ValueError:
            print("  numbers please")
            continue
        if len(v) != len(names):
            print("  %d values needed" % len(names))
            continue
        return v


class CGMeter(object):
    """ Xicoy CG meter (XCGM) over Bluetooth LE, needs bleak (pip3 install bleak)

    Microchip transparent UART: notifications on 1e4d, a keep-alive written to 8841 every few
    seconds. The meter streams 60 byte frames (three 20 byte notifications):
      FC FD, 56 bytes payload, 16 bit big endian sum of the payload bytes
    The payload is scrambled: out[i] = INV[p[i] ^ p[i-1]], with p[34] as key for i = 0 and out[34] = INV[p[34]].
    The weights of the three pads (nose/tail, left main, right main) are signed 32 bit big endian
    grams in out[1:5], out[5:9], out[9:13], without tare (the phone app tares itself). """

    SERVICE = '49535343-fe7d-4ae5-8fa9-9fafd205e455'
    NOTIFY = '49535343-1e4d-4bd9-ba61-23c647249616'
    WRITE = '49535343-8841-43f4-a8d4-ecbe34729bb3'
    KEEPALIVE = bytes([0xde, 0xdf, 0x70, 0x45, 0xb5])
    TABLE = bytes.fromhex(
        '63777bf26fc5012bfed7ab767c6b30670423c318059a12e2eb27b275c7960780'
        '5300ed20b15bcb394a4c58cfd1fc6abed0aafb433385f97f503c9fa8ef4d4502'
        '51408f9286c11d9e3e036157e19811698e941ee95528dff8d99b878c890dbf42'
        '68990fb054bb16a1e6412dcac97dfa47f0d4af9ca472c08259ada2cd13ec5f44'
        '17a73d645d19730c38f5b62110fff3d29dbcda604fdc229088ee14de5e0bdb81'
        '2a46b8e7376d8d4ea956ea657aae08c8d56cf470b56648f60e35b997c47e092c'
        '1a1b5aa03bb329e32f84836e52d6ba252e1cb4c6dd1f4bbd8b8a78a6e8743a0a'
        '49245cd3629195e4793206c2acb7932636f7cca5f171d83115fd3f34e5cea3e0')
    INV = bytes(map(TABLE.index, range(256)))
    PADS = ['front', 'left', 'right']

    def __init__(self, address=None, verbose=False):
        self.address = address
        self.verbose = verbose
        self.lock = threading.Lock()
        self.rows = []  # (time, [g, g, g])
        self.buf = bytearray()
        self.last = None
        self.name = None
        self.error = None
        self.running = True
        self.thread = threading.Thread(target=self._thread, daemon=True)
        self.thread.start()

    @classmethod
    def decode(cls, p):
        out = bytearray(56)
        for i in range(56):
            out[i] = cls.INV[p[i]] if i == 34 else cls.INV[p[i] ^ (p[34] if i == 0 else p[i - 1])]
        return out

    def _data(self, _char, data):
        self.buf += data
        while True:
            i = self.buf.find(b'\xfc\xfd')
            if i < 0:
                del self.buf[:-1]
                return
            del self.buf[:i]
            if len(self.buf) < 60:
                return
            p = bytes(self.buf[2:58])
            if sum(p) != (self.buf[58] << 8 | self.buf[59]):
                del self.buf[:2]  # not a frame, resync
                continue
            del self.buf[:60]
            out = self.decode(p)
            grams = list(struct.unpack('>3i', out[1:13]))
            if self.verbose:
                print("  cgmeter %s  %s" % (grams, out.hex()))
            with self.lock:
                self.rows.append((time.time(), grams))
                self.last = time.time()

    async def _find(self):
        from bleak import BleakScanner
        if self.address:
            dev = await BleakScanner.find_device_by_address(self.address, timeout=15.)
            if dev is None:
                raise RuntimeError("CG meter %s not found (switched on, not connected to the phone?)" % self.address)
            return dev
        found = await BleakScanner.discover(timeout=8., return_adv=True)
        hits = [(d, a) for d, a in found.values()
                if self.SERVICE in [u.lower() for u in a.service_uuids] or 'cgm' in (d.name or '').lower()]
        if len(hits) == 1:
            return hits[0][0]
        named = ', '.join('%s (%s)' % (d.address, d.name) for d, a in found.values() if d.name)
        if not hits:
            raise RuntimeError("no CG meter found (switched on, not connected to the phone?); devices seen: %s" % named)
        raise RuntimeError("more than one CG meter, give its address with --cgmeter ADDRESS: %s" %
                           ', '.join('%s (%s)' % (d.address, d.name) for d, a in hits))

    async def _run(self):
        import asyncio
        from bleak import BleakClient
        dev = await self._find()
        self.name = '%s (%s)' % (dev.name, dev.address)
        while self.running:
            try:
                async with BleakClient(dev, timeout=20.) as client:
                    char = client.services.get_characteristic(self.WRITE)
                    response = char is not None and 'write-without-response' not in char.properties
                    self.buf = bytearray()
                    await client.start_notify(self.NOTIFY, self._data)
                    while self.running and client.is_connected:
                        await client.write_gatt_char(self.WRITE, self.KEEPALIVE, response=response)
                        await asyncio.sleep(2.)
            except Exception as e:  # reconnect
                if self.verbose:
                    print("  cgmeter: %s, reconnecting" % e)
                await asyncio.sleep(1.)

    def _thread(self):
        import asyncio
        try:
            asyncio.run(self._run())
        except Exception as e:
            self.error = e

    def wait(self, timeout=40.):
        """ Wait for the first frame """
        t0 = time.time()
        while self.last is None:
            if self.error is not None:
                raise SystemExit("CG meter: %s" % self.error)
            if time.time() - t0 > timeout:
                raise SystemExit("no data from the CG meter %s" % (self.name or ''))
            time.sleep(0.2)

    def latest(self):
        with self.lock:
            return self.rows[-1][1] if self.rows else None

    def average(self, t0, t1):
        """ Mean and std [g] of each pad between t0 and t1 """
        with self.lock:
            rows = [g for t, g in self.rows if t0 <= t <= t1]
        if time.time() - (self.last or 0) > 3. or len(rows) < 3:
            raise RuntimeError("only %d CG meter readings, is it still connected?" % len(rows))
        return ([statistics.mean(r[i] for r in rows) for i in range(3)],
                [statistics.pstdev(r[i] for r in rows) for i in range(3)])

    def monitor(self):
        """ Print the readings until ctrl-c """
        try:
            while True:
                time.sleep(0.5)
                g = self.latest()
                sys.stdout.write("\r  %s   total %6d g   " % ('  '.join("%s %6d g" % (n, v) for n, v in zip(self.PADS, g)),
                                                              sum(g)))
                sys.stdout.flush()
        except KeyboardInterrupt:
            print()

    def stop(self):
        self.running = False
        self.thread.join(timeout=5.)


# --------------------------------------------------------------------------
# Fit and report
# --------------------------------------------------------------------------

def fit(offsets, cases, nb, quad_wheels=()):
    """
    Calibration per wheel, least squares through the tare offset: force = d * scale + d^2 * quad, d = raw - offset.
    quad is only fitted for the wheels in quad_wheels (indexes), else 0.
    """
    scales, quads = [], []
    for i in range(nb):
        xs = [c['raw'][i] - offsets[i] for c in cases]
        ys = [c['kg'][i] * G for c in cases]
        sxx = sum(x * x for x in xs)
        if sxx == 0:
            raise SystemExit("wheel %d: no load in any case" % i)
        if i not in quad_wheels:
            scales.append(sum(x * y for x, y in zip(xs, ys)) / sxx)
            quads.append(0.)
            continue
        # normalise d for a well conditioned 2x2 normal equation
        n = max(abs(x) for x in xs)
        u = [x / n for x in xs]
        a11 = sum(v * v for v in u); a12 = sum(v ** 3 for v in u); a22 = sum(v ** 4 for v in u)
        b1 = sum(v * y for v, y in zip(u, ys)); b2 = sum(v * v * y for v, y in zip(u, ys))
        det = a11 * a22 - a12 * a12
        if len(cases) < 3 or abs(det) < 1e-9 * a11 * a22:
            raise SystemExit("wheel %d: the quadratic term needs at least 3 cases with clearly different loads" % i)
        scales.append((b1 * a22 - b2 * a12) / det / n)
        quads.append((a11 * b2 - a12 * b1) / det / (n * n))
    return scales, quads


def wheel_force(d, scale, quad):
    return d * scale + d * d * quad


def cg(kg, wx, wy):
    t = sum(kg)
    if t <= 0:
        return float('nan'), float('nan')
    return sum(m * x for m, x in zip(kg, wx)) / t, sum(m * y for m, y in zip(kg, wy)) / t


def report(offsets, scales, quads, cases, names, wx, wy):
    nb = len(names)
    print("\n%-8s" % "case" + ''.join("%14s" % n for n in names) + "%16s%12s%12s" % ("total", "cg x", "cg y"))
    res = [[] for _ in range(nb)]
    out = []
    for c in cases:
        cell = [wheel_force(c['raw'][i] - offsets[i], scales[i], quads[i]) / G for i in range(nb)]
        line = "%-8s" % c['label']
        for i in range(nb):
            d = (cell[i] - c['kg'][i]) * 1000
            res[i].append(d)
            line += "%+10.0f g  " % d
        tc, ts = sum(cell), sum(c['kg'])
        (xc, yc), (xs, ys) = cg(cell, wx, wy), cg(c['kg'], wx, wy)
        line += "%+8.0f g %+4.1f%%" % ((tc - ts) * 1000, (tc - ts) / ts * 100)
        line += "%+9.0f mm%+9.0f mm" % ((xc - xs) * 1000, (yc - ys) * 1000)
        print(line)
        out.append((c['label'], cell, c['kg']))
    rms = lambda v: (sum(x * x for x in v) / len(v)) ** .5
    print("%-8s" % "rms" + ''.join("%10.0f g  " % rms(r) for r in res))
    return out


def plot(results, names, wx, wy, path):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not available, no plot")
        return
    colors = ["#2a78d6", "#eb6834", "#1baf7a", "#6250d6"]
    fig, axes = plt.subplots(1, 3, figsize=(15, 5.4), facecolor="#fcfcfb")
    labels = [r[0] for r in results]
    # per wheel
    ax = axes[0]
    allv = [v for r in results for v in r[1] + r[2]]
    lo, hi = min(allv) - 0.3, max(allv) + 0.3
    ax.fill_between([lo, hi], [lo - 0.2, hi - 0.2], [lo + 0.2, hi + 0.2], color="#f0efec", lw=0)
    ax.plot([lo, hi], [lo, hi], color="#8a8984", lw=1)
    for i, n in enumerate(names):
        ax.plot([r[2][i] for r in results], [r[1][i] for r in results], ls="none", marker="o", ms=8,
                color=colors[i % len(colors)], mec="#fcfcfb", mew=2, label=n)
    ax.set_xlim(lo, hi); ax.set_ylim(lo, hi); ax.set_aspect("equal")
    ax.set_xlabel("Scale [kg]"); ax.set_ylabel("Load cell [kg]")
    ax.set_title("Per wheel (grey band: 200 g)", loc="left"); ax.legend(loc="lower right", frameon=False)
    # total mass
    ax = axes[1]
    err = [(sum(r[1]) - sum(r[2])) / sum(r[2]) * 100 for r in results]
    ax.axhspan(-2, 2, color="#f0efec", lw=0); ax.axhline(0, color="#8a8984", lw=1)
    ax.bar(range(len(err)), err, width=0.6, color="#2a78d6")
    for k, (e, r) in enumerate(zip(err, results)):
        ax.text(k, e, "%+.1f%%\n%.1f kg" % (e, sum(r[2])), ha="center", va="bottom" if e >= 0 else "top", fontsize=8.5)
    ax.set_xticks(range(len(labels))); ax.set_xticklabels(labels)
    ax.set_ylabel("Total mass error [%]"); ax.set_title("Total mass (grey band: 2%)", loc="left")
    # CG top view
    ax = axes[2]
    for lab, cell, scl in results:
        xc, yc = cg(cell, wx, wy); xs, ys = cg(scl, wx, wy)
        ax.plot([ys * 100, yc * 100], [xs * 100, xc * 100], color="#c3c2b7", lw=1.5)
        ax.plot(ys * 100, xs * 100, ls="none", marker="o", ms=9, mfc="#fcfcfb", mec="#52514e", mew=1.8)
        ax.plot(yc * 100, xc * 100, ls="none", marker="o", ms=7, color="#2a78d6")
        ax.annotate(lab, (ys * 100, xs * 100), xytext=(8, 0), textcoords="offset points", va="center", fontsize=9)
    ax.plot([], [], ls="none", marker="o", ms=9, mfc="#fcfcfb", mec="#52514e", label="scales")
    ax.plot([], [], ls="none", marker="o", ms=7, color="#2a78d6", label="load cells")
    ax.set_xlabel("CG y, right [cm]"); ax.set_ylabel("CG x, forward [cm]")
    ax.set_title("Centre of gravity (top view)", loc="left"); ax.legend(loc="upper right", frameon=False)
    for a in axes:
        a.set_facecolor("#fcfcfb"); a.grid(color="#e6e5e0", lw=0.8); a.set_axisbelow(True)
    fig.tight_layout()
    fig.savefig(path, dpi=120, facecolor="#fcfcfb")
    print("plot: %s" % path)


# --------------------------------------------------------------------------
# Data file
# --------------------------------------------------------------------------

def save_csv(path, nb, tare, cases):
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['kind', 'label'] + ['raw%d' % i for i in range(nb)] + ['kg%d' % i for i in range(nb)])
        w.writerow(['tare', 'tare'] + ['%.1f' % r for r in tare] + [''] * nb)
        for c in cases:
            w.writerow(['case', c['label']] + ['%.1f' % r for r in c['raw']] + ['%.4f' % k for k in c['kg']])
    print("data: %s" % path)


def load_csv(path):
    tare, cases = None, []
    with open(path) as f:
        for row in csv.DictReader(f):
            nb = len([k for k in row if k.startswith('raw')])
            raw = [float(row['raw%d' % i]) for i in range(nb)]
            if row['kind'] == 'tare':
                tare = raw
            else:
                cases.append({'label': row['label'], 'raw': raw, 'kg': [float(row['kg%d' % i]) for i in range(nb)]})
    return tare, cases


# --------------------------------------------------------------------------

def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--ac', type=int, help="aircraft id")
    p.add_argument('--airframe', help="airframe file: wheel positions are read from its WEIGHT_BALANCE section, "
                   "and the results written to it with --write")
    p.add_argument('--wheels', default="back_right,back_left,front",
                   help="name of each wheel in the order of the module (WHEEL_IDS) [%(default)s]")
    p.add_argument('--scales', default="front,left,right",
                   help="order in which the scale readings are typed, as wheel names or "
                        "front/left/right; left/right are matched to the wheel names [%(default)s]")
    p.add_argument('--x', help="wheel x positions [m], comma separated (default from the airframe)")
    p.add_argument('--y', help="wheel y positions [m], comma separated (default from the airframe)")
    p.add_argument('--duration', type=float, default=15., help="averaging time per step [s] [%(default)s]")
    p.add_argument('--bus', default=os.getenv('IVYBUS', '127.255.255.255:2010'), help="Ivy bus [%(default)s]")
    p.add_argument('--replay', help="fit a saved CSV again, without the aircraft")
    p.add_argument('--check', action='store_true', help="only compare the current calibration of the aircraft "
                   "(offsets and scales of the airframe) with the scales, no fit")
    p.add_argument('--cgmeter', nargs='?', const='', metavar='ADDRESS',
                   help="read the scales from a Xicoy CG meter over Bluetooth LE (optionally its address), "
                        "the pads are in the order of --scales")
    p.add_argument('--cgmeter-monitor', action='store_true', help="only show the live CG meter readings")
    p.add_argument('-v', '--verbose', action='store_true', help="print every CG meter frame")
    p.add_argument('--quad', default='', help="wheels (comma separated names, e.g. back_right,back_left) that get a "
                   "quadratic calibration term, for a load cell behind a suspension linkage whose lever ratio changes "
                   "with the load; needs at least 3 load cases spread over the load range")
    p.add_argument('--write', action='store_true', help="write offsets and scales to the airframe")
    p.add_argument('--out', default=None, help="base name of the CSV and plot [weight_balance_YYYYmmdd_HHMMSS]")
    args = p.parse_args()

    names = args.wheels.split(',')
    nb = len(names)
    defines = read_airframe(args.airframe) if args.airframe else {}
    wx = parse_array(args.x) if args.x else parse_array(defines.get('WHEEL_X', '{' + ','.join(['0'] * nb) + '}'))
    wy = parse_array(args.y) if args.y else parse_array(defines.get('WHEEL_Y', '{' + ','.join(['0'] * nb) + '}'))
    if len(wx) != nb or len(wy) != nb:
        raise SystemExit("need %d wheel positions" % nb)

    # map typed scale readings to wheels
    order = args.scales.split(',')
    def wheel_of(s):
        if s in names:
            return names.index(s)
        hits = [i for i, n in enumerate(names) if s in n.split('_')]
        if len(hits) != 1:
            raise SystemExit("can't match scale '%s' to one of the wheels %s" % (s, names))
        return hits[0]
    scale_to_wheel = [wheel_of(s) for s in order]
    if sorted(scale_to_wheel) != list(range(nb)):
        raise SystemExit("--scales must name every wheel once")

    base = args.out or datetime.datetime.now().strftime("weight_balance_%Y%m%d_%H%M%S")

    cgm = None
    if args.cgmeter is not None or args.cgmeter_monitor:
        try:
            import bleak  # noqa: F401
        except ImportError:
            raise SystemExit("--cgmeter needs bleak: pip3 install bleak")
        if args.cgmeter_monitor or not args.replay:
            print("connecting to the CG meter...")
            cgm = CGMeter(args.cgmeter or None, args.verbose)
            cgm.wait()
            print("CG meter %s connected" % cgm.name)
        if args.cgmeter_monitor:
            print("raw pad readings (no tare), ctrl-c to stop")
            cgm.monitor()
            cgm.stop()
            return

    if args.replay:
        tare, cases = load_csv(args.replay)
    else:
        if args.ac is None:
            raise SystemExit("--ac is needed (or --replay)")
        wb = WeightBalanceListener(args.ac, nb, args.bus)
        time.sleep(1.)
        if wb.last is None:
            print("waiting for WEIGHT_BALANCE of aircraft %d (is the aircraft on, link running and WEIGHT_BALANCE "
                  "in its telemetry?)..." % args.ac)
            while wb.last is None:
                time.sleep(0.5)
        def show_pads(label, g, std):
            print("  %s " % label + '  '.join("%s %.0f g (+-%.0f)" % (n, v, s) for n, v, s in zip(order, g, std)))

        try:
            if args.check:
                tare = parse_array(defines['WHEEL_OFFSET'])
                print("using the airframe offsets %s" % tare)
                if cgm:
                    input("\n1. SCALES ZERO: lift the aircraft off the scales, then press enter ")
                    t0 = time.time()
                    time.sleep(min(args.duration, 5.))
                    zero, std = cgm.average(t0, time.time())
                    show_pads("scales zero", zero, std)
            else:
                input("\n1. TARE: lift the aircraft so no wheel carries load%s, then press enter " %
                      (" (and off the scales)" if cgm else ""))
                t0 = time.time()
                tare, std, _ = wb.average(args.duration)
                print("  offsets " + '  '.join("%s %.0f (+-%.0f)" % (n, r, s) for n, r, s in zip(names, tare, std)))
                if cgm:
                    zero, std = cgm.average(t0, time.time())
                    show_pads("scales zero", zero, std)
            print("\n2. LOAD CASES: put the aircraft on the scales, lift it and set it down between cases")
            cases = []
            while True:
                if cgm:
                    if input("  aircraft on the scales: press enter to measure, q to stop: ").strip():
                        break
                    t0 = time.time()
                    raw, std, _ = wb.average(args.duration)
                    g, gstd = cgm.average(t0, time.time())
                    v = [x - z for x, z in zip(g, zero)]
                    show_pads("scales", v, gstd)
                else:
                    v = ask_scales(order)
                    if v is None:
                        break
                    raw, std, _ = wb.average(args.duration)
                kg = [0.] * nb
                for s, w in zip(v, scale_to_wheel):
                    kg[w] = s / 1000.
                cases.append({'label': chr(ord('A') + len(cases)), 'raw': raw, 'kg': kg})
                print("  case %s: raw %s" % (cases[-1]['label'], ' '.join("%.0f" % r for r in raw)))
        finally:
            wb.stop()
            if cgm:
                cgm.stop()
        if not cases:
            raise SystemExit("no load cases")
        save_csv(base + '.csv', nb, tare, cases)

    if args.check:
        scales = parse_array(defines['WHEEL_SCALE'])
        quads = parse_array(defines['WHEEL_QUAD']) if 'WHEEL_QUAD' in defines else [0.] * nb
        quads = (quads + [0.] * nb)[:nb]
        print("\nCurrent calibration of the airframe:")
    else:
        quad_wheels = [wheel_of(q) for q in args.quad.split(',') if q]
        scales, quads = fit(tare, cases, nb, quad_wheels)
        print("\nFitted on %d cases:" % len(cases))
        for i, (n, o, s, q) in enumerate(zip(names, tare, scales, quads)):
            line = "  %-12s offset %10.0f  scale %.4e N/count" % (n, o, s)
            if i in quad_wheels:
                ds = [c['raw'][i] - o for c in cases]
                lo, hi = min(ds), max(ds)
                # change of the local slope (N/count) over the load range of the cases
                line += "  quad %+.4e N/count^2 (slope %+.1f%% from %.1f to %.1f kg)" % (
                    q, ((s + 2 * q * hi) / (s + 2 * q * lo) - 1) * 100, wheel_force(lo, s, q) / G, wheel_force(hi, s, q) / G)
            print(line)
    results = report(tare, scales, quads, cases, names, wx, wy)
    if not args.check and any(quads):
        # is the quadratic term worth it? compare with a linear fit on the same cases
        lin, _ = fit(tare, cases, nb)
        rms = lambda v: (sum(x * x for x in v) / len(v)) ** .5
        for i, q in enumerate(quads):
            if q == 0.:
                continue
            r_lin = rms([(c['raw'][i] - tare[i]) * lin[i] / G - c['kg'][i] for c in cases]) * 1000
            r_q = rms([wheel_force(c['raw'][i] - tare[i], scales[i], q) / G - c['kg'][i] for c in cases]) * 1000
            note = "" if r_q < 0.8 * r_lin else "  -> not significant, keep it linear (spread the loads, reduce friction)"
            print("  %s: rms %.0f g linear, %.0f g quadratic%s" % (names[i], r_lin, r_q, note))
    plot(results, names, wx, wy, base + '.png')

    values = {'WHEEL_OFFSET': fmt_array(tare, '%.0f.'), 'WHEEL_SCALE': fmt_array(scales, '%.4e')}
    if any(quads) or 'WHEEL_QUAD' in defines:
        values['WHEEL_QUAD'] = fmt_array(quads, '%.4e')
    if not args.check:
        print("\nAirframe, WEIGHT_BALANCE section:")
        for k, v in values.items():
            print('    <define name="%s" value="%s"/>' % (k, v))
        if args.write:
            if not args.airframe:
                raise SystemExit("--write needs --airframe")
            write_airframe(args.airframe, values)
            print("written to %s (rebuild and upload the aircraft)" % args.airframe)


if __name__ == '__main__':
    main()
