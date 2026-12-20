import math

import numpy as np
import pytest

from k2_motor_tuning import analysis, strokes
import synth

CENTER, LO, HI = (150.0, 150.0), (-13.0, -6.5), (302.0, 301.0)


def plan(direction="x", speed=150.0, accel=10000.0):
    sts, _ = strokes.plan_block(direction, [speed], accel, CENTER, LO, HI,
                                10.0)
    return sts


def sine(hz, amp, seconds=0.2, axis=1):
    t = np.arange(0, seconds, 1.0 / synth.RATE)
    data = np.zeros((len(t), 4))
    data[:, 0] = t
    data[:, axis] = amp * np.sin(2 * math.pi * hz * t)
    return data


def test_band_rms_displacement_of_a_sine():
    amp = 1000.0                     # mm/s^2 at 50 Hz
    want = amp / math.sqrt(2) / (2 * math.pi * 50) ** 2 * 1000   # um
    got = analysis.band_rms(sine(50, amp), analysis.SETTLE_BAND, True)
    assert got == pytest.approx(want, rel=0.1)


def test_band_rms_acceleration_and_band_edges():
    got = analysis.band_rms(sine(300, 500.0, axis=2), analysis.HF_BAND,
                            False)
    assert got == pytest.approx(500 / math.sqrt(2), rel=0.1)
    # 300 Hz is outside the displacement band
    low = analysis.band_rms(sine(300, 500.0), analysis.SETTLE_BAND, True)
    assert low < 0.05 * got / (2 * math.pi * 300) ** 2 * 1000 + 1e-3


def test_band_rms_ignores_a_linear_trend():
    data = sine(50, 0.0)
    data[:, 1] = 2000.0 + 5000.0 * data[:, 0]
    assert analysis.band_rms(data, analysis.SETTLE_BAND, True) < 1e-3


def test_too_few_samples():
    assert analysis.band_rms(sine(50, 1.0, seconds=0.01),
                             analysis.SETTLE_BAND, True) is None


@pytest.mark.parametrize("direction", ["x", "y", "mx", "my"])
def test_stroke_metrics_see_ringing_and_acceleration(direction):
    st = plan(direction)[1]                 # the back stroke: sign -1
    quiet = analysis.stroke_metrics(
        synth.line_stroke(st, 10.0, noise=20.0), st, 10.0)
    ringing = analysis.stroke_metrics(
        synth.line_stroke(st, 10.0, ring_amp=3000.0, noise=20.0), st, 10.0)
    assert ringing["settle_um"] > 5 * quiet["settle_um"]
    assert ringing["ring_hz"] == pytest.approx(50.0, abs=6.0)
    assert quiet["accel_ratio"] == pytest.approx(1.0, abs=0.05)
    weak = analysis.stroke_metrics(
        synth.line_stroke(st, 10.0, accel_scale=0.8), st, 10.0)
    assert weak["accel_ratio"] == pytest.approx(0.8, abs=0.05)


def test_short_acceleration_has_no_ratio():
    st = plan(speed=50.0, accel=10000.0)[0]       # 5 ms ramp
    m = analysis.stroke_metrics(synth.line_stroke(st, 3.0), st, 3.0)
    assert m["accel_ratio"] is None
    assert m["settle_um"] is not None


def test_combine_and_floor():
    ms = [{k: None for k in analysis.METRICS} for _ in range(2)]
    ms[0].update(settle_um=3.0, accel_ratio=1.0)
    ms[1].update(settle_um=4.0, accel_ratio=0.9)
    c = analysis.combine(ms)
    assert c["settle_um"] == pytest.approx(math.sqrt(12.5))
    assert c["accel_ratio"] == pytest.approx(0.95)
    assert c["hf"] is None
    floor = analysis.noise_floor(synth.still(0.0, 1.0, noise=50.0))
    assert floor["um"] > 0 and floor["hf"] > 0
    assert analysis.at_floor("settle_um", 1.5 * floor["um"], floor)
    assert not analysis.at_floor("settle_um", 3 * floor["um"], floor)
    assert not analysis.at_floor("ring_hz", 0.0, floor)


def test_check_samples():
    data = synth.still(0.0, 2.0, noise=10.0)
    assert analysis.check_samples(data, 0.0, 2.0) == []
    gap = np.delete(data, range(800, 820), axis=0)
    assert "gaps" in analysis.check_samples(gap, 0.0, 2.0)[0]
    clip = data.copy()
    clip[100, 1] = analysis.CLIP
    assert "range limit" in analysis.check_samples(clip, 0.0, 2.0)[0]
    assert "covers" in analysis.check_samples(data, 0.0, 3.0)[0]
    assert "returned" in analysis.check_samples(data[:5], 0.0, 1.0)[0]


def test_line_and_pass_metrics():
    t = np.arange(0, 3.0, 1.0 / synth.RATE)
    data = np.zeros((len(t), 4))
    data[:, 0] = t
    belt = 17.0                                  # order 2 at 42.5 Hz
    w = 2 * math.pi * belt * 2 / analysis.ELEC_MM
    data[:, 1] = 0.006 * w * w * np.sin(w * t)   # 6 um on X
    data[:, 2] = 0.008 * w * w * np.sin(w * t)   # 8 um on Y: 10 um in plane
    um, hz = analysis.line_um(data, 42.5)
    assert um == pytest.approx(10.0, rel=0.02)
    assert hz == pytest.approx(42.5, abs=0.1)
    m = analysis.pass_metrics(data, belt)
    assert m["o2_um"] == pytest.approx(10.0, rel=0.02)
    assert m["o1_um"] < 0.2 and m["o4_um"] < 0.2
    assert m["vib_um"] == pytest.approx(10.0 / math.sqrt(2), rel=0.05)
    # a line outside the search band, and too short a stretch
    assert analysis.pass_metrics(data, 1.0)["o1_um"] is None
    assert analysis.line_um(data[:100], 42.5) is None
