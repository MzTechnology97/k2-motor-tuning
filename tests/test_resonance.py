# The shaper figures against Klipper's own: the reference numbers come from
# Kalico's shaper_calibrate.py run on the same file (the reference printer's
# Y axis, 2026-12-24), square corner velocity 10.
import os

import numpy as np
import pytest

from k2_motor_tuning import resonance

HERE = os.path.dirname(os.path.abspath(__file__))


@pytest.fixture(scope="module")
def spectrum():
    d = np.loadtxt(os.path.join(HERE, "data", "resonances_y.csv"),
                   skiprows=1, delimiter=",")
    return d[:, 0], d[:, 4]


def test_figures_match_klipper(spectrum):
    m = resonance.metrics(*spectrum, ("mzv", 40.0), 10.0)
    assert m["peak_hz"] == pytest.approx(42.2)
    assert resonance.peak(*spectrum) == (m["peak_hz"], m["peak"])
    assert m["configured"]["left"] == pytest.approx(0.01503, abs=1e-5)
    assert m["configured"]["max_accel"] == pytest.approx(4115.9, abs=0.1)
    assert m["fit"]["freq"] == 43.2
    assert m["fit"]["left"] == pytest.approx(0.00747, abs=1e-5)
    assert m["fit"]["max_accel"] == pytest.approx(4991.9, abs=0.1)
    # the most acceleration with at most 1 % and 2 % left
    assert [(a["type"], a["freq"]) for a in m["accel"]] == [("mzv", 43.8),
                                                            ("mzv", 45.2)]
    assert m["accel"][0]["max_accel"] == pytest.approx(5165.2, abs=0.1)
    assert len(m["spectrum"]["freq"]) == len(m["spectrum"]["psd"])
    f, p = spectrum
    p = resonance.normalize(f, p.astype(float))
    for name, freq, share, accel in (
            ("zv", 46.8, 0.09737, 7216.2), ("ei", 42.2, 0.00006, 2655.8),
            ("2hump_ei", 62.6, 0.0, 3571.6), ("3hump_ei", 75.8, 0.0, 3382.7)):
        s = resonance.fit(name, f, p, 10.0)
        assert s["freq"] == freq
        assert s["left"] == pytest.approx(share, abs=1e-5)
        assert s["max_accel"] == pytest.approx(accel, abs=0.1)


def test_proposal(spectrum):
    # the October shaper leaves 1.5 %: its type at the fitted frequency
    m = resonance.metrics(*spectrum, ("mzv", 40.0), 10.0)
    assert resonance.proposal(m) == m["fit"]
    # a shaper that already leaves under 1 % stays, whatever the fit says
    m = resonance.metrics(*spectrum, ("mzv", 43.8), 10.0)
    assert m["configured"]["left"] < 0.01 and resonance.proposal(m) is None
    m = resonance.metrics(*spectrum, None, 10.0)
    assert m["fit"] is None and resonance.proposal(m) is None


def test_unknown_type():
    with pytest.raises(ValueError):
        resonance.max_accel("smooth_zv", 40.0, 5.0)
