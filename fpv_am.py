#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# SPDX-License-Identifier: GPL-3.0
"""AM video levels: find sync tip and blanking in the |IQ| envelope and map them
onto the composite levels the NTSC/PAL decoder expects."""

import numpy as np
from gnuradio import gr
from gnuradio.filter import firdes
from gnuradio.fft import window

SYNC_LEVEL = -0.040
BLANK_LEVEL = -0.015
SYNC_MID_AM = (SYNC_LEVEL + BLANK_LEVEL) / 2.0

IF_OFFSET = 3e6
CHAN_BW = 2.5e6
# The detector must not mistake FM video for AM. A filter edge turns FM deviation
# into amplitude, so pass as much as fits, then check that the carrier holds still:
# AM stays on one frequency while FM video swings by megahertz, sync included.
DETECT_BW = 7e6
MAX_SWING = 0.8e6
EST_RATE = 2e6
EST_WINDOW = 0.02

LINE_US = 63.8
LINE_TOL_US = 1.2
HSYNC_US = (3.5, 6.0)
PORCH_US = (1.5, 2.2, 2.9)
MIN_LOCK = 0.5

# broadcast blanking level, % of peak carrier (ITU-R BT.1701), used until sync is found
BLANK_FRAC_NEG = 0.75
BLANK_FRAC_POS = 0.30


def tune_offset(rate, video_bw=1.25e6):
    """Keep the AM carrier off 0 Hz, where DC blockers and the radio's own DC
    correction would remove it. 0 when the capture is too narrow to do that."""
    off = min(IF_OFFSET, rate / 2.0 - video_bw)
    return off if off >= 1.6 * video_bw else 0.0


def channel_taps(rate, bw=CHAN_BW, trans=1.5e6):
    bw = min(bw, 0.4 * rate)
    return firdes.low_pass(1, rate, bw, min(trans, 0.5 * rate - bw), window.WIN_HAMMING, 6.76)


def measure_sync(e, rate):
    """e is an envelope oriented so that sync is the lowest level. Returns
    (sync, blank, quality); quality is the share of expected line syncs found."""
    us = rate / 1e6
    n = len(e)
    k = int(0.04 * n)
    if n < 10 * LINE_US * us:
        return None
    part = np.partition(e, (k, n // 2))
    tip, mid = float(part[k]), float(part[n // 2])
    if not mid > tip:
        return None
    thr = tip + 0.2 * (mid - tip)
    porch = np.array([int(round(p * us)) for p in PORCH_US])
    starts = None
    for _ in range(2):
        edge = np.diff((e < thr).astype(np.int8))
        starts = np.flatnonzero(edge == 1) + 1
        ends = np.flatnonzero(edge == -1) + 1
        if len(starts) == 0 or len(ends) == 0:
            return None
        ends = ends[np.searchsorted(ends, starts[0]):]
        m = min(len(starts), len(ends))
        starts, ends = starts[:m], ends[:m]
        width = ends - starts
        ok = ((width >= HSYNC_US[0] * us) & (width <= HSYNC_US[1] * us)
              & (ends + porch[-1] < n))
        starts, ends = starts[ok], ends[ok]
        if len(starts) < 5:
            return None
        tip = float(np.median(e[(starts + ends) // 2]))
        blank = float(np.median(e[ends[:, None] + porch]))
        if not blank > tip:
            return None
        thr = (tip + blank) / 2.0
    regular = np.abs(np.diff(starts) - LINE_US * us) <= LINE_TOL_US * us
    return tip, blank, float(regular.sum()) / (n / (LINE_US * us))


class level_estimator:
    """Tracks (sync, blank) envelope amplitudes over successive windows."""

    HOLD = 10       # windows to coast on the last levels once sync is lost
    RECHECK = 10    # windows between looks at the other polarity

    def __init__(self, rate, polarity='auto'):
        self.rate = float(rate)
        self.mode = polarity
        self.polarity = 'neg' if polarity == 'auto' else polarity
        self.sync = None
        self.blank = None
        self.quality = 0.0
        self._missed = self.HOLD
        self._windows = 0

    @property
    def locked(self):
        return self.quality >= MIN_LOCK

    def _measure(self, env, pol):
        s = -1.0 if pol == 'neg' else 1.0
        r = measure_sync(s * env, self.rate)
        return None if r is None else (s * r[0], s * r[1], r[2])

    def update(self, env):
        r = self._measure(env, self.polarity)
        # Regular stripes in the picture can pass for sync in the wrong polarity, but
        # real sync is also there on the blank lines, so the higher count is right.
        if self.mode == 'auto' and (not self.locked or r is None or r[2] < MIN_LOCK
                                    or self._windows % self.RECHECK == 0):
            other = 'pos' if self.polarity == 'neg' else 'neg'
            alt = self._measure(env, other)
            if alt is not None and alt[2] >= MIN_LOCK and (r is None or alt[2] > r[2] + 0.02):
                self.polarity, r = other, alt
        self._windows += 1
        self.quality = 0.0 if r is None else r[2]
        if self.locked:
            self.sync, self.blank = r[0], r[1]
            self._missed = 0
            return True
        self._missed += 1
        if self._missed <= self.HOLD:
            return False
        if self.polarity == 'neg':
            self.sync = float(np.percentile(env, 96))
            self.blank = BLANK_FRAC_NEG * self.sync
        else:
            lo, hi = np.percentile(env, (4, 99))
            self.sync = float(lo)
            self.blank = float(lo + BLANK_FRAC_POS * (hi - lo))
        return True


def envelope_map(sync, blank, contrast=1.0):
    """Gain and offset taking the envelope to SYNC_LEVEL / BLANK_LEVEL, scaled by
    contrast. blank - sync carries the sign, so either polarity comes out upright."""
    span = blank - sync
    if abs(span) < 1e-9:
        return 0.0, 0.0
    gain = (BLANK_LEVEL - SYNC_LEVEL) / span
    return gain * contrast, (BLANK_LEVEL - gain * blank) * contrast


def frequency_swing(env, freq):
    """Peak-to-peak carrier movement in Hz, ignoring moments too weak to measure."""
    f = freq[env > 0.5 * np.median(env)]
    if len(f) == 0:
        return float('inf')
    lo, hi = np.percentile(f, (2, 98))
    return float(hi - lo)


class level_sink(gr.sync_block):
    """Feeds a decimated envelope to a level_estimator, one window at a time. With
    with_freq, a second input carries the instantaneous frequency in Hz."""

    def __init__(self, rate, polarity='auto', on_update=None, with_freq=False):
        ports = 2 if with_freq else 1
        gr.sync_block.__init__(self, name='fpv_am_level_sink',
                               in_sig=[np.float32] * ports, out_sig=[])
        self.est = level_estimator(rate, polarity)
        self._on_update = on_update
        self._buf = np.zeros((ports, max(1, int(rate * EST_WINDOW))), dtype=np.float32)
        self._fill = 0
        self.swing = 0.0

    def work(self, input_items, output_items):
        total = len(input_items[0])
        size = self._buf.shape[1]
        i = 0
        while i < total:
            take = min(size - self._fill, total - i)
            for row, x in zip(self._buf, input_items):
                row[self._fill:self._fill + take] = x[i:i + take]
            self._fill += take
            i += take
            if self._fill == size:
                self._fill = 0
                if len(self._buf) == 2:
                    self.swing = frequency_swing(*self._buf)
                if self.est.update(self._buf[0]) and self._on_update is not None:
                    self._on_update(self.est.sync, self.est.blank)
        return total
