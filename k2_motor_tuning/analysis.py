# Reduction of accelerometer samples to the metrics of docs/DESIGN.md.
#
# Samples are an (N, 4) array: print time in s, then X, Y, Z acceleration in
# mm/s^2 (Kalico's accelerometer clients, axes already mapped to the
# printer). Only X and Y are used for decisions.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math

import numpy as np

from . import strokes

SETTLE_BAND = (20.0, 200.0)       # Hz, displacement metrics
HF_BAND = (200.0, 600.0)          # Hz, acceleration metric
CLIP = 0.98 * 16 * 9806.65        # mm/s^2, near the chip's +-16 g range
GAP_FACTOR = 3.0                  # a sample interval this many times the
                                  # median one is a gap
MIN_SAMPLES = 32
HUM_BAND = (150.0, 400.0)         # Hz, the motors' hum at standstill
ELEC_MM = 0.8                     # belt travel per electrical cycle of the
                                  # motor: 40 mm per turn, 50 pole pairs
ORDERS = (1, 2, 4)                # electrical order, its second harmonic,
                                  # and the full step
ORDER_BAND = (8.0, 700.0)         # Hz, where an order's line is looked for
LINE_SAMPLES = 400
DISPLACEMENT = ("settle_um", "cruise_um", "rest_um")
METRICS = DISPLACEMENT + ("hf", "ring_hz", "accel_ratio")


def sample_rate(data):
    if len(data) < 2:
        return 0.0
    return (len(data) - 1) / (data[-1, 0] - data[0, 0])


def check_samples(data, t_from, t_to):
    """Problems that make a capture unusable between t_from and t_to."""
    if len(data) < MIN_SAMPLES:
        return ["the accelerometer returned %d samples" % len(data)]
    out = []
    if data[0, 0] > t_from + 0.05 or data[-1, 0] < t_to - 0.05:
        out.append("the capture covers %.2f..%.2f s, needed %.2f..%.2f s"
                   % (data[0, 0], data[-1, 0], t_from, t_to))
    dt = np.diff(data[:, 0])
    med = float(np.median(dt))
    gaps = int(np.sum(dt > GAP_FACTOR * med))
    if gaps:
        out.append("%d gaps in the samples (longest %.1f ms)"
                   % (gaps, 1000 * float(dt.max())))
    clipped = int(np.sum(np.abs(data[:, 1:4]) >= CLIP))
    if clipped:
        out.append("%d samples at the accelerometer's range limit" % clipped)
    return out


def cut(data, t0, t1):
    i0, i1 = np.searchsorted(data[:, 0], (t0, t1))
    return data[i0:i1]


def band_rms(seg, band, displacement):
    """RMS of the in-plane (X, Y) signal of seg within band, as one
    magnitude: displacement in um, or acceleration in mm/s^2."""
    n = len(seg)
    if n < MIN_SAMPLES:
        return None
    rate = sample_rate(seg)
    t = seg[:, 0] - seg[0, 0]
    xy = seg[:, 1:3]
    # remove the linear trend: the commanded acceleration is constant here
    coef = np.polyfit(t, xy, 1)
    xy = xy - (np.outer(t, coef[0]) + coef[1])
    w = np.hanning(n)
    spec = np.fft.rfft(xy * w[:, None], axis=0)
    f = np.fft.rfftfreq(n, 1.0 / rate)
    sel = (f >= band[0]) & (f <= band[1])
    if not np.any(sel):
        return None
    s = spec[sel]
    if displacement:
        s = s / ((2 * math.pi * f[sel]) ** 2)[:, None]
    power = 2.0 * float(np.sum(np.abs(s) ** 2)) / (n * n * np.mean(w * w))
    rms = math.sqrt(power)
    return rms * 1000.0 if displacement else rms


def peak_hz(seg, band):
    n = len(seg)
    if n < MIN_SAMPLES:
        return None
    xy = seg[:, 1:3] - seg[:, 1:3].mean(axis=0)
    spec = np.abs(np.fft.rfft(xy * np.hanning(n)[:, None], axis=0)) ** 2
    f = np.fft.rfftfreq(n, 1.0 / sample_rate(seg))
    sel = (f >= band[0]) & (f <= band[1])
    if not np.any(sel):
        return None
    p = spec[sel].sum(axis=1)
    return float(f[sel][int(np.argmax(p))])


def line_um(seg, hz, pad=8):
    """The largest spectral line of the in-plane signal within 1.5 % of hz:
    (peak amplitude as displacement in um, its frequency), or None."""
    n = len(seg)
    if n < LINE_SAMPLES:
        return None
    xy = seg[:, 1:3] - seg[:, 1:3].mean(axis=0)
    w = np.hanning(n)
    spec = np.fft.rfft(xy * w[:, None], n=pad * n, axis=0)
    amp = np.sqrt((np.abs(spec) ** 2).sum(axis=1)) * 2.0 / w.sum()
    f = np.fft.rfftfreq(pad * n, 1.0 / sample_rate(seg))
    sel = (f > 0.985 * hz) & (f < 1.015 * hz)
    if not np.any(sel):
        return None
    i = int(np.argmax(amp[sel]))
    at = float(f[sel][i])
    return 1000.0 * float(amp[sel][i]) / (2 * math.pi * at) ** 2, at


def pass_metrics(seg, belt_speed):
    """Metrics of a stretch at constant speed, the turning motor's belt at
    belt_speed mm/s: the vibration at the motor's electrical orders, the
    whole 20 to 200 Hz band, and the noise above it."""
    m = {"vib_um": band_rms(seg, SETTLE_BAND, True),
         "noise": band_rms(seg, HF_BAND, False)}
    for order in ORDERS:
        hz = belt_speed * order / ELEC_MM
        got = (line_um(seg, hz)
               if ORDER_BAND[0] <= hz <= ORDER_BAND[1] else None)
        m["o%d_um" % order] = got[0] if got else None
    return m


def _rms(values):
    v = [x for x in values if x is not None]
    return math.sqrt(sum(x * x for x in v) / len(v)) if v else None


def stroke_metrics(data, stroke, t0):
    """Metrics of one stroke that started at print time t0."""
    segs = {name: cut(data, t0 + a, t0 + b)
            for name, (a, b) in strokes.windows(stroke).items()}

    def disp(name):
        seg = segs.get(name)
        return None if seg is None else band_rms(seg, SETTLE_BAND, True)

    def hf(name):
        seg = segs.get(name)
        return None if seg is None else band_rms(seg, HF_BAND, False)

    if stroke["kind"] == "corner":
        settle = disp("after_corner")        # the corner's own ringing
    else:
        settle = _rms([disp("after_acc"), disp("after_stop")])
    m = {"settle_um": settle,
         "cruise_um": disp("cruise"),
         "rest_um": disp("rest"),
         "hf": _rms([hf("cruise"), hf("rest")]),
         "ring_hz": (peak_hz(segs["after_stop"], SETTLE_BAND)
                     if "after_stop" in segs else None),
         "accel_ratio": None}
    acc, rest = segs.get("accel"), segs.get("rest")
    if (acc is not None and rest is not None and len(acc) >= 8
            and len(rest) >= MIN_SAMPLES):
        # measured mean acceleration along the stroke, the chip's static
        # offset (tilt) taken from the rest window
        offset = rest[:, 1:3].mean(axis=0)
        u = np.array(stroke["u"]) * stroke["sign"]
        along = float(np.dot(acc[:, 1:3].mean(axis=0) - offset, u))
        m["accel_ratio"] = along / stroke["accel"]
    return m


def combine(per_stroke):
    """Block value of each metric: RMS over the strokes (mean for
    ring_hz and accel_ratio)."""
    out = {}
    for k in METRICS:
        vals = [m[k] for m in per_stroke if m.get(k) is not None]
        if not vals:
            out[k] = None
        elif k in ("ring_hz", "accel_ratio"):
            out[k] = sum(vals) / len(vals)
        else:
            out[k] = _rms(vals)
    return out


def noise_floor(still):
    """Floor of the displacement metrics and of hf from a capture at
    standstill: the median over 0.2 s pieces."""
    if len(still) < MIN_SAMPLES:
        return {"um": None, "hf": None}
    t = still[:, 0]
    disp, acc = [], []
    start = t[0]
    while start + strokes.RING_TIME <= t[-1]:
        seg = cut(still, start, start + strokes.RING_TIME)
        d = band_rms(seg, SETTLE_BAND, True)
        a = band_rms(seg, HF_BAND, False)
        if d is not None:
            disp.append(d)
            acc.append(a)
        start += strokes.RING_TIME
    if not disp:
        return {"um": None, "hf": None}
    return {"um": float(np.median(disp)), "hf": float(np.median(acc))}


def at_floor(metric, value, floor):
    """True when value is below twice the noise floor of its kind."""
    ref = floor.get("um") if metric in DISPLACEMENT else (
        floor.get("hf") if metric == "hf" else None)
    return value is not None and ref is not None and value < 2.0 * ref
