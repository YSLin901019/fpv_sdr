#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# SPDX-License-Identifier: GPL-3.0
"""AM video, end to end, without hardware: a standard NTSC/PAL composite (IRE
levels, equalising and broad pulses) is modulated to IQ and stands in for the
radio, then the real viewer has to show the picture and the real detector has to
find it -- and to leave FM video and noise alone.

usage: test_am_decode.py [levels] [viewer] [detect] [text]
       no part = all of them; text runs only the cases whose label contains it"""

import contextlib
import io
import math
import os
import re
import sys
import tempfile
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import fpv_am

SR = 20e6
STD = {
    'ntsc': dict(line=1 / 15734.264, hs=4.7e-6, bp=4.7e-6, vid=52.6e-6, lines=262.5,
                 vbi=21, eq=3.0, sync=-40.0, setup=7.5, h=240),
    'pal': dict(line=64e-6, hs=4.7e-6, bp=5.7e-6, vid=51.95e-6, lines=312.5,
                vbi=25, eq=2.5, sync=-300 / 7.0, setup=0.0, h=288),
}


def picture(h):
    p = np.tile(np.linspace(0.1, 0.9, 360), (h, 1))
    p[h // 4:h // 2, 60:140] = 1.0
    p[h // 2:3 * h // 4, 220:300] = 0.0
    return p


def composite(name, sr=SR, fields=4, pic=None):
    """Composite video in IRE: blanking 0, white 100."""
    s = STD[name]
    line = s['line']
    pic = picture(s['h']) if pic is None else pic
    t = np.mod(np.arange(int(fields * s['lines'] * line * sr)) / sr, s['lines'] * line)
    row = np.floor(t / line).astype(int)
    tl = t - row * line
    half = np.mod(t, line / 2)
    ln = t / line
    y = np.zeros(len(t))
    broad = (ln >= s['eq']) & (ln < 2 * s['eq'])
    equal = (ln < 3 * s['eq']) & ~broad
    y[equal & (half < 2.3e-6)] = s['sync']
    y[broad & (half < line / 2 - 4.7e-6)] = s['sync']
    normal = ~(broad | equal)
    y[normal & (tl < s['hs'])] = s['sync']
    v = row - s['vbi']
    tv = tl - s['hs'] - s['bp']
    act = normal & (v >= 0) & (v < s['h']) & (tv >= 0) & (tv < s['vid'])
    col = np.minimum((tv[act] / s['vid'] * 360).astype(int), 359)
    y[act] = s['setup'] + (100 - s['setup']) * pic[v[act], col]
    return y


def am_envelope(y, name, polarity='neg', blank=0.75, amp=0.3):
    if polarity == 'neg':
        return amp * (blank - (1 - blank) / -STD[name]['sync'] * y)
    return amp * (0.30 + 0.70 * y / 100)


def to_iq(env, offset=0.0, sr=SR, snr=30.0, dc=0.0):
    rng = np.random.default_rng(1)
    n = len(env)
    x = env * np.exp(1j * (2 * np.pi * offset / sr * np.arange(n) + 0.7)) + dc
    sigma = math.sqrt(np.mean(env ** 2) / 10 ** (snr / 10) / 2)
    return (x + sigma * (rng.normal(size=n) + 1j * rng.normal(size=n))).astype(np.complex64)


def fm_iq(y, name, offset=0.0, sr=SR):
    dev = (-0.015 + 0.025 / -STD[name]['sync'] * y) * 106.25e6
    return 0.3 * np.exp(1j * 2 * np.pi * np.cumsum(dev + offset) / sr).astype(np.complex64)


def video_env(env, sr=SR):
    from gnuradio.filter import firdes
    from gnuradio.fft import window
    taps = firdes.low_pass(1, sr, 1.25e6, 1.25e6, window.WIN_HAMMING, 6.76)
    return np.convolve(env, taps, 'same').astype(np.float32)


def report(label, ok, detail):
    print("  %-44s %s -> %s" % (label, detail, "PASS" if ok else "FAIL"))
    return ok


def run_levels():
    print("== level estimator: sync tip and blanking from the envelope ==")
    ok = True
    dec = int(SR / fpv_am.EST_RATE)
    stripe = {n: picture(STD[n]['h']) for n in STD}
    for p in stripe.values():       # 5 us bars, as regular as line sync
        p[:, 150:184] = 1.0
        p[:, 250:284] = 0.0
    flat = {n: {v: np.full((STD[n]['h'], 360), v) for v in (0.0, 1.0)} for n in STD}
    for name in STD:
        for pol in ('neg', 'pos'):
            for label, pic in (('picture', None), ('stripes', stripe[name]),
                               ('black', flat[name][0.0]), ('white', flat[name][1.0])):
                env = am_envelope(composite(name, fields=2, pic=pic), name, pol)
                # what those two levels read as once receiver noise is on them: near
                # zero carrier the envelope of the noise itself lifts the sync tip
                sigma = math.sqrt(np.mean(env ** 2) / 1000 / 2)
                w = np.random.default_rng(3).normal(size=(2, 50000, 2)) * sigma
                lv = am_envelope(np.array([STD[name]['sync'], 0.0]), name, pol)
                want = np.hypot(lv[:, None] + w[:, :, 0], w[:, :, 1]).mean(axis=1)
                est = fpv_am.level_estimator(SR / dec)
                est.update(video_env(np.abs(to_iq(env)))[::dec][:int(0.02 * SR / dec)])
                err = max(abs(est.sync - want[0]), abs(est.blank - want[1])) / abs(want[1] - want[0])
                ok &= report("%s %s %s" % (name, pol, label),
                             est.locked and est.polarity == pol and err < 0.05,
                             "got %s q=%.2f err=%.1f%%" % (est.polarity, est.quality, 100 * err))
    rng = np.random.default_rng(2)
    noise = np.abs(rng.normal(size=800000) + 1j * rng.normal(size=800000))
    for label, env in (('noise', noise),
                       ('FM video', np.abs(to_iq(np.abs(fm_iq(composite('ntsc', fields=2), 'ntsc')))))):
        est = fpv_am.level_estimator(SR / dec)
        est.update(video_env(env)[::dec][:int(0.02 * SR / dec)])
        ok &= report(label + " is not taken for AM", not est.locked, "q=%.2f" % est.quality)
    return ok


def best_corr(img, pic):
    """Correlation with the sent picture; the raster phase and the decoder's
    vertical skip shift it a little, so search a few rows and columns."""
    h = pic.shape[0]
    a = img[8:h - 8, 14:-14].ravel()
    if a.std() == 0:
        return 0.0
    return max(np.corrcoef(a, np.roll(pic, (dy, dx), (0, 1))[8:h - 8, 14:-14].ravel())[0, 1]
               for dy in range(-4, 2) for dx in range(-8, 5))


def view(name, env, offset=0.0, snr=30.0, dc=0.0, sdr='bladerf', step=None, sr=SR, **kw):
    """Run the real viewer; the stand-in radio honours the frequency it is tuned to."""
    from gnuradio import blocks, gr
    from PIL import Image
    import fpv_viewer as V
    tx = 5800e6
    made = {}

    def fake(rate, freq, *a, **k):
        iq = to_iq(env, tx + offset - freq, rate, snr, dc)
        src = blocks.vector_source_c(iq.tolist(), True)
        gain = blocks.multiply_const_cc(1.0)
        hier = gr.hier_block2('radio', gr.io_signature(0, 0, 0),
                              gr.io_signature(1, 1, gr.sizeof_gr_complex))
        hier.connect(src, gain, hier)
        made.update(gain=gain, freq=freq, hier=hier)
        return hier, lambda f: None

    orig, V.build_source = V.build_source, fake
    with tempfile.TemporaryDirectory() as d:
        out = os.path.join(d, 'f.png')
        try:
            tb = V.viewer(sdr, sr, tx, 30, '', None, frame_out=out, live=False,
                          oversample=1, standard=name, demod='am', **kw)
        finally:
            V.build_source = orig
        tb.start()
        time.sleep(2.0)
        if step is not None:
            made['gain'].set_k(step)
            time.sleep(2.0)
        pol, synced = tb.am_status()
        tb.stop()
        tb.wait()
        img = np.asarray(Image.open(out).convert('L'), dtype=float)
    return best_corr(img, picture(STD[name]['h'])), pol, synced, made['freq'] - tx, img


def run_viewer(only=''):
    print("== real viewer flowgraph, AM-modulated stand-in radio ==")
    ok = True
    y = {n: composite(n) for n in STD}
    e = am_envelope
    cases = (
        ('ntsc neg', 'ntsc', e(y['ntsc'], 'ntsc'), 'neg', {}),
        ('pal neg', 'pal', e(y['pal'], 'pal'), 'neg', {}),
        ('ntsc pos', 'ntsc', e(y['ntsc'], 'ntsc', 'pos'), 'pos', {}),
        ('pal pos', 'pal', e(y['pal'], 'pal', 'pos'), 'pos', {}),
        ('ntsc neg, shallow (blanking 85%)', 'ntsc', e(y['ntsc'], 'ntsc', blank=0.85), 'neg', {}),
        ('pal neg, 1 MHz off, DC spike', 'pal', e(y['pal'], 'pal'), 'neg', dict(offset=1e6, dc=0.1)),
        ('ntsc neg, level drops 10 dB', 'ntsc', e(y['ntsc'], 'ntsc'), 'neg', dict(step=0.316)),
        ('ntsc neg, no offset (UHD)', 'ntsc', e(y['ntsc'], 'ntsc'), 'neg', dict(sdr='uhd', if_offset=0.0)),
        ('ntsc neg, no offset (bladeRF)', 'ntsc', e(y['ntsc'], 'ntsc'), 'neg', dict(if_offset=0.0)),
        ('ntsc neg, 15 dB SNR', 'ntsc', e(y['ntsc'], 'ntsc'), 'neg', dict(snr=15.0)),
        ('ntsc neg, 18 Msps (bladeRF)', 'ntsc', e(composite('ntsc', 18e6), 'ntsc'), 'neg', dict(sr=18e6)),
        ('pal neg, 8 Msps (Pluto)', 'pal', e(composite('pal', 8e6), 'pal'), 'neg', dict(sr=8e6)),
    )
    for label, name, env, want, kw in cases:
        if only not in label:
            continue
        corr, pol, synced, tuned, _ = view(name, env, **kw)
        ok &= report(label, corr > 0.95 and pol == want and synced,
                     "corr=%.3f am:%s sync=%s tuned %+.1f MHz" % (corr, pol, synced, tuned / 1e6))
    return ok


def scan(iq_at, demod, tx, rate='20e6'):
    """fpv_detect.main() against a radio that follows retunes in real time."""
    from gnuradio import analog, blocks, gr
    import fpv_detect as D

    def fake(rate, freq, *a, **k):
        hier = gr.hier_block2('radio', gr.io_signature(0, 0, 0),
                              gr.io_signature(1, 1, gr.sizeof_gr_complex))
        src = blocks.vector_source_c(iq_at.tolist(), True)
        lo = analog.sig_source_c(rate, analog.GR_COS_WAVE, tx - freq, 1.0)
        mix = blocks.multiply_cc()
        # band-limit what the radio sees, or a far carrier would alias back in
        far = blocks.multiply_const_cc(1.0 if abs(tx - freq) < 0.45 * rate else 0.0)
        noise = analog.noise_source_c(analog.GR_GAUSSIAN, 0.004, 3)
        add = blocks.add_cc()
        hier.connect(src, (mix, 0))
        hier.connect(lo, (mix, 1))
        hier.connect(mix, far, (add, 0))
        hier.connect(noise, (add, 1))
        hier.connect(add, blocks.throttle(gr.sizeof_gr_complex, rate), hier)

        def retune(f):
            lo.set_frequency(tx - f)
            far.set_k(1.0 if abs(tx - f) < 0.45 * rate else 0.0)
        return hier, retune

    out, err = io.StringIO(), io.StringIO()
    orig, argv = D.build_source, sys.argv
    D.build_source = fake
    sys.argv = ['fpv_detect.py', '--sdr', 'bladerf', '--samp-rate', rate, '--demod', demod,
                '--settle', '0.3', '--chunk-dwell', '0.2',
                'R1:5658e6', 'R2:5695e6', 'R3:5732e6', 'R4:5769e6']
    try:
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            D.main()
    finally:
        D.build_source, sys.argv = orig, argv
    m = re.search(r'^HIT (\S+) (\d+)', out.getvalue(), re.M)
    why = re.search(r'(AM line sync|env-CV) .*', err.getvalue())
    return (m.group(1), float(m.group(2))) if m else None, why.group(0) if why else 'no candidate'


def run_detect(only=''):
    print("== real detector, AM and FM transmitters on R3 (5732 MHz) ==")
    ok = True
    y = composite('ntsc')
    black = composite('ntsc', pic=np.zeros((240, 360)))
    fmb = fm_iq(black, 'ntsc')
    amb = am_envelope(black, 'ntsc').astype(np.complex64)
    y40 = composite('ntsc', 40e6)
    am40 = am_envelope(y40, 'ntsc').astype(np.complex64)
    fm40 = fm_iq(y40, 'ntsc', sr=40e6)
    am = (am_envelope(y, 'ntsc') * np.exp(0.7j)).astype(np.complex64)
    fm = fm_iq(y, 'ntsc')
    for label, iq, demod, tx, want, rate in (
            ('AM on channel, scanning for AM', am, 'am', 5732e6, True, '20e6'),
            ('AM 2 MHz off channel, scanning for AM', am, 'am', 5734e6, True, '20e6'),
            ('FM on channel, scanning for AM', fm, 'am', 5732e6, False, '20e6'),
            ('FM on channel, scanning for FM', fm, 'fm', 5732e6, True, '20e6'),
            ('FM, flat black picture, scanning for AM', fmb, 'am', 5732e6, False, '20e6'),
            ('AM, flat black picture, scanning for AM', amb, 'am', 5732e6, True, '20e6'),
            ('AM at 40 Msps, scanning for AM', am40, 'am', 5732e6, True, '40e6'),
            ('FM at 40 Msps, scanning for AM', fm40, 'am', 5732e6, False, '40e6')):
        if only not in label:
            continue
        hit, why = scan(iq, demod, tx, rate)
        good = (hit is not None) == want
        if good and want and demod == 'am':
            good = hit[0] == 'R3' and abs(hit[1] - tx) < 0.5e6
        ok &= report(label, good, "%s  [%s]" % (
            "HIT %s %.2f MHz" % (hit[0], hit[1] / 1e6) if hit else "no hit", why))
    return ok


def main():
    known = ['levels', 'viewer', 'detect']
    parts = [a for a in sys.argv[1:] if a in known] or known
    only = ' '.join(a for a in sys.argv[1:] if a not in known)
    ok = True
    if 'levels' in parts:
        ok &= run_levels()
    if 'viewer' in parts:
        try:
            import gnuradio.NTSC  # noqa: F401
        except ImportError as e:
            print("== viewer test == SKIP (%s)" % e)
        else:
            ok &= run_viewer(only)
    if 'detect' in parts:
        ok &= run_detect(only)
    print("\nRESULT: %s" % ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
