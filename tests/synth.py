# Synthetic accelerometer data for the unit tests.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math

import numpy as np

RATE = 1600.0
G = 9806.65


def commanded(t, t_acc, t_cruise, t_dec, accel):
    """Commanded acceleration along the stroke at times t (0 = start)."""
    a = np.zeros_like(t)
    a[(t >= 0) & (t < t_acc)] = accel
    t2 = t_acc + t_cruise
    a[(t >= t2) & (t < t2 + t_dec)] = -accel
    return a


def ringing(t, starts, amp, hz, zeta=0.05):
    """Damped sine of amplitude amp (mm/s^2) starting at each time."""
    w = 2 * math.pi * hz
    out = np.zeros_like(t)
    for s in starts:
        dt = t - s
        on = dt >= 0
        out[on] += amp * np.exp(-zeta * w * dt[on]) * np.sin(w * dt[on])
    return out


def line_stroke(stroke, t0, before=1.0, after=0.7, ring_amp=0.0,
                ring_hz=50.0, noise=0.0, accel_scale=1.0, seed=1):
    """(N, 4) samples around a 'line' stroke starting at print time t0."""
    rng = np.random.default_rng(seed)
    dur = stroke["t_acc"] + stroke["t_cruise"] + stroke["t_dec"]
    t = np.arange(t0 - before, t0 + dur + after, 1.0 / RATE)
    rel = t - t0
    a = accel_scale * commanded(rel, stroke["t_acc"], stroke["t_cruise"],
                                stroke["t_dec"], stroke["accel"])
    a = a + ringing(rel, (stroke["t_acc"], dur), ring_amp, ring_hz)
    u = np.array(stroke["u"]) * stroke["sign"]
    data = np.empty((len(t), 4))
    data[:, 0] = t
    data[:, 1] = a * u[0] + noise * rng.standard_normal(len(t))
    data[:, 2] = a * u[1] + noise * rng.standard_normal(len(t))
    data[:, 3] = G + noise * rng.standard_normal(len(t))
    return data


def still(t0, seconds, noise, seed=2):
    rng = np.random.default_rng(seed)
    t = np.arange(t0, t0 + seconds, 1.0 / RATE)
    data = np.empty((len(t), 4))
    data[:, 0] = t
    data[:, 1:] = noise * rng.standard_normal((len(t), 3))
    data[:, 3] += G
    return data
