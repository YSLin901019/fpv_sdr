#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# SPDX-License-Identifier: GPL-3.0

import sys
import math

UHD_ALIASES = ('uhd', 'antsdr', 'usrp', 'b200', 'b210', 'b200mini')

SOAPY_DRIVERS = {'pluto': 'plutosdr'}

# soapy driver -> our name, best first; radios that cannot reach 5.8 GHz are absent
DETECT_ORDER = (('uhd', 'uhd'), ('bladerf', 'bladerf'), ('hackrf', 'hackrf'),
                ('plutosdr', 'pluto'), ('cariboulite', 'cariboulite'))


def list_sdrs():
    """Drivers of every attached radio. Import/enumeration failures mean that
    backend is unusable here, which is the same as finding nothing through it."""
    import subprocess
    found = []
    try:
        import SoapySDR
        for d in SoapySDR.Device.enumerate():
            drv = dict(d).get('driver', '')
            if drv:
                found.append(drv)
    except ImportError:
        pass
    except RuntimeError as e:
        sys.stderr.write("[fpv] SoapySDR enumeration failed: %s\n" % e)
    if 'uhd' not in found:
        try:
            out = subprocess.run(['uhd_find_devices'], capture_output=True,
                                 timeout=15).stdout.decode('utf-8', 'replace')
            if 'type:' in out or 'serial' in out:
                found.append('uhd')
        except (FileNotFoundError, subprocess.TimeoutExpired):
            pass
    return found


def detect_sdr(default='uhd'):
    found = list_sdrs()
    for drv, name in DETECT_ORDER:
        if drv in found:
            return name
    return default


def _build_uhd(samp_rate, center_freq, gain, dev_args, antenna):
    from gnuradio import uhd

    src = uhd.usrp_source(
        dev_args,
        uhd.stream_args(cpu_format="fc32", args='', channels=[0]),
    )
    src.set_samp_rate(samp_rate)
    src.set_center_freq(center_freq, 0)
    src.set_antenna(antenna if antenna else 'TX/RX', 0)
    src.set_gain(gain, 0)

    def retune(freq):
        src.set_center_freq(freq, 0)

    return src, retune


def _build_soapy(driver, samp_rate, center_freq, gain, dev_args, antenna, lna, vga, amp):
    try:
        from gnuradio import soapy
    except ImportError:
        raise SystemExit(
            "gr-soapy not installed (need it for --sdr %s). "
            "Install gnuradio soapy + the Soapy%s plugin." % (driver, driver)
        )

    dev = 'driver=%s' % driver
    src = soapy.source(dev, "fc32", 1, dev_args, '', [''], [''])
    src.set_sample_rate(0, samp_rate)
    src.set_frequency(0, center_freq)
    src.set_bandwidth(0, min(28e6, samp_rate))
    src.set_gain_mode(0, False)

    if driver == 'hackrf':
        lna_db = max(0.0, min(40.0, float(gain if lna is None else lna)))
        vga_db = max(0.0, min(62.0, float(gain if vga is None else vga)))
        amp_db = 14.0 if amp else 0.0
        src.set_gain(0, 'AMP', amp_db)
        src.set_gain(0, 'LNA', lna_db)
        src.set_gain(0, 'VGA', vga_db)
        sys.stderr.write(
            "[fpv] hackrf RX gains: AMP=%g LNA=%g VGA=%g (max input -5 dBm; "
            "AMP off keeps the front-end safe)\n" % (amp_db, lna_db, vga_db))
    else:
        src.set_gain(0, float(gain))

    if antenna:
        src.set_antenna(0, antenna)

    def retune(freq):
        src.set_frequency(0, freq)

    return src, retune


def build_source(samp_rate, center_freq, gain, sdr='uhd', dev_args='', antenna=None,
                 lna=None, vga=None, amp=False):
    sdr = (sdr or 'uhd').lower()
    try:
        if sdr in UHD_ALIASES:
            return _build_uhd(samp_rate, center_freq, gain, dev_args, antenna)
        driver = SOAPY_DRIVERS.get(sdr, sdr)
        return _build_soapy(driver, samp_rate, center_freq, gain, dev_args, antenna, lna, vga, amp)
    except RuntimeError as e:
        raise SystemExit(
            "[fpv] no '%s' device found: %s\n"
            "      plugged in? check:  SoapySDRUtil --find   (or uhd_find_devices)" % (sdr, e))


def split_gain(total, lna_max=32.0):
    lna = max(0.0, min(float(lna_max), float(int(total) // 8 * 8)))
    vga = max(0.0, min(62.0, round((float(total) - lna) / 2.0) * 2.0))
    return lna, vga


class gain_control:
    """One RX gain number for the AGC to move, whatever the radio. HackRF has no
    overall gain, so it is split over LNA and VGA; the rest take it directly, within
    the range the radio reports."""

    ERRORS = (AttributeError, RuntimeError, TypeError, ValueError)

    def __init__(self, src, sdr, gain, lna=None, vga=None, lna_max=32.0):
        sdr = (sdr or 'uhd').lower()
        self.src = src
        self.is_uhd = sdr in UHD_ALIASES
        self.is_hackrf = sdr == 'hackrf'
        self.lna_max = float(lna_max)
        self.lo, self.hi = 0.0, 102.0
        if self.is_hackrf:
            self.applied = (max(0.0, min(40.0, float(gain if lna is None else lna))),
                            max(0.0, min(62.0, float(gain if vga is None else vga))))
        else:
            self.applied = (float(gain),)
        self.total = sum(self.applied)

    def start(self):
        """Read the radio's range and apply the starting gain. Raises one of ERRORS
        when the radio cannot be controlled."""
        if self.is_uhd:
            r = self.src.get_gain_range(0)
            self.lo, self.hi = r.start(), r.stop()
        elif not self.is_hackrf:
            r = self.src.get_gain_range(0)
            self.lo, self.hi = r.minimum(), r.maximum()
        self.applied = None
        self.set(self.total)

    def set(self, total):
        total = max(self.lo, min(self.hi, float(total)))
        if self.is_hackrf:
            want = split_gain(total, self.lna_max)
        else:
            want = (max(self.lo, min(self.hi, float(round(total)))),)
        if want != self.applied:
            if self.is_hackrf:
                self.src.set_gain(0, 'LNA', want[0])
                self.src.set_gain(0, 'VGA', want[1])
            elif self.is_uhd:
                self.src.set_gain(want[0], 0)
            else:
                self.src.set_gain(0, want[0])
            self.applied = want
        self.total = total

    def label(self):
        return ('lna:%d vga:%d' if self.is_hackrf else 'gain:%d') % self.applied


def quad_demod_gain(samp_rate):
    return samp_rate / (2 * math.pi * 850000000 / 8.0)


if __name__ == '__main__':
    if '--list' in sys.argv:
        for d in list_sdrs():
            print(d)
    else:
        print(detect_sdr())
