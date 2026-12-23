#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# SPDX-License-Identifier: GPL-3.0
"""AGC gain control per radio, against stand-ins that accept only the gain names and
argument types the real GNU Radio blocks do. Pure Python: no radio, no GNU Radio."""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from fpv_sdr import gain_control, split_gain


class Range:
    def __init__(self, lo, hi):
        self.minimum = self.start = lambda: lo
        self.maximum = self.stop = lambda: hi


class Soapy:
    """gr-soapy: set_gain(channel, gain) or set_gain(channel, name, gain)."""

    def __init__(self, names, lo, hi):
        self.names, self.lo, self.hi, self.calls = names, lo, hi, []

    def get_gain_range(self, channel):
        return Range(self.lo, self.hi)

    def set_gain(self, channel, *a):
        if len(a) == 2 and a[0] not in self.names:
            raise ValueError("source: Unknown gain %s for channel 0" % a[0])
        if not self.lo <= a[-1] <= self.hi:
            raise ValueError("Gain out of range")
        self.calls.append(a if len(a) == 2 else a[0])


class Uhd(Soapy):
    """gr-uhd: set_gain(gain, chan) or set_gain(gain, name, chan), chan an int."""

    def set_gain(self, gain, *a):
        if a and not isinstance(a[-1], int):
            raise TypeError("incompatible function arguments")
        if not self.lo <= gain <= self.hi:
            raise ValueError("Gain out of range")
        self.calls.append(gain)


def settle(ctl, level_at_0db, target=-20.0, steps=30):
    """The viewer's loop: 1 dB dead zone, at most 10 dB a step."""
    for _ in range(steps):
        err = target - (level_at_0db + sum(ctl.applied))
        if abs(err) >= 1.0:
            ctl.set(ctl.total + max(-10.0, min(10.0, err)))
    return level_at_0db + sum(ctl.applied)


def main():
    ok = True

    def check(label, good, detail=''):
        nonlocal ok
        ok &= bool(good)
        print("  %-52s %s -> %s" % (label, detail, "PASS" if good else "FAIL"))

    for name, src in (('bladerf', Soapy(['full'], -10, 60)), ('pluto', Soapy(['PGA'], 0, 73)),
                      ('uhd', Uhd([], 0, 76)), ('b210', Uhd([], 0, 76))):
        c = gain_control(src, name, 16)
        c.start()
        check("%s starts at the requested gain" % name, src.calls == [16.0], str(src.calls))
        lvl = settle(c, -50.0)
        check("%s settles on target" % name, abs(lvl + 20) < 1.0, "%.0f dBFS" % lvl)
        settle(c, -200.0)
        check("%s stops at its maximum" % name, src.calls[-1] == src.hi, str(src.calls[-1]))
        settle(c, 60.0)
        check("%s comes back down to its minimum" % name, src.calls[-1] == src.lo, str(src.calls[-1]))
        n = len(src.calls)
        c.set(c.total)
        check("%s leaves the radio alone when nothing changes" % name, len(src.calls) == n)

    src = Soapy(['AMP', 'LNA', 'VGA'], 0, 116)
    c = gain_control(src, 'hackrf', 24)
    check("hackrf shows the gains set at startup", c.label() == 'lna:24 vga:24', c.label())
    c.start()
    check("hackrf start splits the total", src.calls == [('LNA', 32.0), ('VGA', 16.0)], c.label())
    same = True
    for total in range(0, 103):
        c.set(total)
        same &= c.applied == split_gain(total)
    check("hackrf split follows LNA first, then VGA", same)
    c = gain_control(src, 'hackrf', 24, lna=8, vga=20)
    check("hackrf --lna/--vga are kept", c.label() == 'lna:8 vga:20', c.label())

    print("\nRESULT: %s" % ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
