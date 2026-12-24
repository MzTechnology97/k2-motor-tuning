# What a resonance spectrum means for input shaping: the vibration a shaper
# leaves and the acceleration it allows.
#
# The shaper definitions and the estimates follow Klipper's shaper_defs.py and
# shaper_calibrate.py (Dmitry Butyugin), so the numbers are those of
# SHAPER_CALIBRATE.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math

import numpy as np

DAMPING = 0.1                    # the damping ratio the shapers are built for
TEST_DAMPING = (0.075, 0.1, 0.15)
REDUCTION = 20.0                 # a shaper cuts a vibration 20 times at most
TARGET_SMOOTHING = 0.12
MIN_FREQ = 5.0
MAX_FREQ = 200.0
MAX_SHAPER_FREQ = 150.0
TYPES = ("zv", "mzv", "ei", "2hump_ei", "3hump_ei")
# "max accel" is given for these shares of vibration left
LEVELS = (0.01, 0.02)
# a new shaper frequency is proposed only when the configured shaper leaves
# more than this: below it, fits differ by less than anything that matters
# and the one a calibration names changes from run to run
PROPOSE_ABOVE = 0.01


def _family(name):
    """-> (amplitudes, pulse times of the 1 Hz shaper, lowest frequency)"""
    df = math.sqrt(1.0 - DAMPING ** 2)
    k = math.exp(-DAMPING * math.pi / df)
    v = 1.0 / REDUCTION
    if name == "zv":
        a, t, lo = [1.0, k], [0.0, 0.5], 21.0
    elif name == "zvd":
        a, t, lo = [1.0, 2.0 * k, k * k], [0.0, 0.5, 1.0], 29.0
    elif name == "mzv":
        k = math.exp(-0.75 * DAMPING * math.pi / df)
        a1 = 1.0 - 1.0 / math.sqrt(2.0)
        a, t, lo = ([a1, (math.sqrt(2.0) - 1.0) * k, a1 * k * k],
                    [0.0, 0.375, 0.75], 23.0)
    elif name == "ei":
        a1 = 0.25 * (1.0 + v)
        a, t, lo = [a1, 0.5 * (1.0 - v) * k, a1 * k * k], [0.0, 0.5, 1.0], 29.0
    elif name == "2hump_ei":
        v2 = v * v
        x = (v2 * (math.sqrt(1.0 - v2) + 1.0)) ** (1.0 / 3.0)
        a1 = (3.0 * x * x + 2.0 * x + 3.0 * v2) / (16.0 * x)
        a2 = (0.5 - a1) * k
        a, t, lo = [a1, a2, a2 * k, a1 * k ** 3], [0.0, 0.5, 1.0, 1.5], 39.0
    elif name == "3hump_ei":
        k2 = k * k
        a1 = 0.0625 * (1.0 + 3.0 * v + 2.0 * math.sqrt(2.0 * (v + 1.0) * v))
        a2 = 0.25 * (1.0 - v) * k
        a, t, lo = ([a1, a2, (0.5 * (1.0 + v) - 2.0 * a1) * k2, a2 * k2,
                     a1 * k2 * k2], [0.0, 0.5, 1.0, 1.5, 2.0], 48.0)
    else:
        raise ValueError("unknown shaper type '%s'" % name)
    return np.array(a), np.array(t) / df, lo


KNOWN = TYPES + ("zvd",)


def normalize(freqs, psd):
    """A spectrum as TEST_RESONANCES saves it, per unit of excitation."""
    psd = psd / (freqs + 0.1)
    low = freqs < 2.0 * MIN_FREQ
    psd[low] *= np.exp(-(2.0 * MIN_FREQ / (freqs[low] + 0.1)) ** 2 + 1.0)
    return psd


def peak(freqs, psd):
    """-> (Hz, height) of the highest resonance of a saved spectrum"""
    keep = freqs <= MAX_FREQ
    p = normalize(freqs[keep], psd[keep].astype(float))
    return float(freqs[keep][p.argmax()]), float(p.max())


def left(name, shaper_freqs, freqs, psd):
    """Share of the vibration that shapers of one type leave, the worst over
    the test damping ratios: one value per shaper frequency."""
    a, t1, _ = _family(name)
    t = t1[None, :] / np.atleast_1d(np.asarray(shaper_freqs, float))[:, None]
    thr = psd.max() / REDUCTION
    total = np.maximum(psd - thr, 0.0).sum()
    omega = 2.0 * math.pi * freqs[None, :, None]
    ahead = (t[:, -1:] - t)[:, None, :]
    out = np.zeros(len(t))
    for dr in TEST_DAMPING:
        w = a * np.exp(-dr * omega * ahead)
        ph = omega * math.sqrt(1.0 - dr * dr) * t[:, None, :]
        vals = np.hypot((w * np.sin(ph)).sum(2),
                        (w * np.cos(ph)).sum(2)) / a.sum()
        out = np.maximum(out, np.maximum(vals * psd - thr, 0.0).sum(1) / total)
    return out


def _smoothing_terms(name, shaper_freqs, scv):
    """smoothing = max(c90 + accel * k90, accel * k180)"""
    a, t1, _ = _family(name)
    t = t1[None, :] / np.atleast_1d(np.asarray(shaper_freqs, float))[:, None]
    inv = 1.0 / a.sum()
    dt = t - ((a * t).sum(1) * inv)[:, None]
    late = dt >= 0
    c90 = math.sqrt(2.0) * inv * scv * (a * dt * late).sum(1)
    k90 = math.sqrt(2.0) * inv * 0.5 * (a * dt * dt * late).sum(1)
    k180 = inv * 0.5 * (a * dt * dt).sum(1)
    return c90, k90, k180


def smoothing(name, shaper_freqs, accel, scv):
    c90, k90, k180 = _smoothing_terms(name, shaper_freqs, scv)
    return np.maximum(c90 + accel * k90, accel * k180)


def max_accel(name, shaper_freqs, scv):
    """The acceleration at which the shaper smooths as much as Klipper
    accepts."""
    c90, k90, k180 = _smoothing_terms(name, shaper_freqs, scv)
    return np.maximum(0.0, np.minimum(TARGET_SMOOTHING / k180,
                                      (TARGET_SMOOTHING - c90) / k90))


def _scan(name, freqs, psd):
    grid = np.arange(_family(name)[2], MAX_SHAPER_FREQ, 0.2)
    return grid, left(name, grid, freqs, psd)


def _shaper(name, freq, share, scv):
    return {"type": name, "freq": round(float(freq), 1), "left": float(share),
            "max_accel": float(max_accel(name, freq, scv)[0])}


def fit(name, freqs, psd, scv, scan=None):
    """The frequency Klipper's calibration picks for one shaper type: the
    least vibration left, then less smoothing among those within 10 %."""
    grid, v = scan or _scan(name, freqs, psd)
    score = smoothing(name, grid, 5000.0, scv) * (v ** 1.5 + v * 0.2 + 0.01)
    best = len(v) - 1 - int(np.argmin(v[::-1]))
    better = np.flatnonzero((v < v[best] * 1.1) & (score < score[best]))
    pick = better[np.argmin(score[better])] if len(better) else best
    return _shaper(name, grid[pick], v[pick], scv)


def metrics(freqs, psd, configured, scv):
    """freqs, psd: a resonance spectrum as Kalico saves it. configured:
    (type, Hz) of the shaper in use on this axis, or None."""
    keep = freqs <= MAX_FREQ
    f = freqs[keep]
    p = normalize(f, psd[keep].astype(float))
    scans = {name: _scan(name, f, p) for name in TYPES}
    out = {"peak_hz": float(f[p.argmax()]), "peak": float(p.max()),
           "band": float(p.sum()), "configured": None, "fit": None,
           "accel": [],
           "spectrum": {"freq": [round(float(x), 2) for x in f],
                        "psd": [round(float(x), 1) for x in p]}}
    if configured:
        name, hz = configured
        out["configured"] = _shaper(name, hz, left(name, hz, f, p)[0], scv)
        out["fit"] = fit(name, f, p, scv, scans.get(name))
    for level in LEVELS:
        best = None
        for name, (grid, v) in scans.items():
            ok = np.flatnonzero(v <= level)
            if len(ok):     # a higher frequency always allows more
                s = _shaper(name, grid[ok[-1]], v[ok[-1]], scv)
                if best is None or s["max_accel"] > best["max_accel"]:
                    best = s
        out["accel"].append(dict(best or {}, level=level))
    return out


def proposal(m):
    """The shaper to set for these metrics: the configured type at its fitted
    frequency, or None to keep the configured one."""
    c, f = m["configured"], m["fit"]
    if c and c["left"] > PROPOSE_ABOVE and f["left"] < c["left"] \
            and f["freq"] != c["freq"]:
        return f
    return None
