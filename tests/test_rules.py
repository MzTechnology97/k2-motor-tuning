# stats, bounds, guards and limits: the decisions.
import math

import pytest

from k2_motor_tuning import bounds, guards, limits, stats


def test_t95_and_repeatability():
    assert stats.t95(0) is None
    assert stats.t95(4) == pytest.approx(2.776)
    assert stats.t95(100) == pytest.approx(1.984)
    r = stats.repeatability([1.0, 2.0, 3.0, None])
    assert r["n"] == 3 and r["mean"] == 2.0
    assert r["sd"] == pytest.approx(1.0) and r["cv"] == pytest.approx(0.5)
    assert stats.repeatability([None])["mean"] is None
    assert stats.repeatability([2.0])["sd"] is None


def test_paired_change():
    a = [1.0, 2.0, 4.0, 3.0]
    change, lo, hi = stats.paired_change(a, [x * 0.8 for x in a])
    assert change == pytest.approx(-0.2)
    assert lo == pytest.approx(-0.2) and hi == pytest.approx(-0.2)
    change, lo, hi = stats.paired_change([1.0, 1.0, 1.0], [0.9, 1.0, 1.1])
    assert lo < 0 < hi
    assert stats.paired_change([1.0], [2.0]) == (pytest.approx(1.0), None,
                                                 None)
    assert stats.paired_change([None, 0.0], [1.0, 1.0]) == (None, None, None)


def test_verdicts_and_keep():
    assert stats.verdict(-0.2, -0.3, -0.1) == "better"
    assert stats.verdict(-0.03, -0.04, -0.02) == "no clear change"
    assert stats.verdict(0.2, 0.1, 0.3) == "worse"
    assert stats.verdict(-0.2, -0.4, 0.01) == "no clear change"
    assert stats.verdict(-0.2, -0.3, -0.1, floor=True) == "at noise floor"
    assert stats.verdict(-0.2, None, None) == "no clear change"
    assert stats.keep({"settle_um": "better", "hf": "no clear change"},
                      "settle_um")
    assert not stats.keep({"settle_um": "better", "hf": "worse"},
                          "settle_um")
    assert not stats.keep({"settle_um": "no clear change"}, "settle_um")


KP = "controller_spd_loop_pid_param_kp"


def test_bounds_accept_and_refuse():
    assert bounds.check_write("x", KP, "0.035", 0.032) == 0.035
    for motor, key, value, start, exp in [
            ("e", KP, 0.032, 0.032, False),             # extruder
            ("x", "motor_param_R", 0.8, 0.78, False),   # not in the table
            ("x", KP, 0.07, 0.032, False),              # above the bound
            ("x", KP, float("nan"), 0.032, False),
            ("x", KP, "abc", 0.032, False),
            ("x", KP, 0.05, 0.032, False),              # > 3 steps away
            ("x", "controller_leso_param_z3k", 0.2, 0.0, False),
            ("x", KP, 0.035, 0.0, False),               # no ratio
            ("x", "controller_pos_loop_pid_param_kp", 272.7, 300.0,
             False)]:                                   # weak filament cuts
        with pytest.raises(bounds.BoundsError):
            bounds.check_write(motor, key, value, start, exp)
    assert bounds.check_write("y", "controller_leso_param_z3k", 0.2, 0.0,
                              experimental=True) == 0.2
    assert bounds.check_write("x", KP, 0.032 * 1.1 ** 3, 0.032) > 0


def test_next_value_and_cfg_key():
    assert bounds.next_value(KP, 0.032, 1) == 0.0352
    assert bounds.next_value(KP, 0.032, -1) == pytest.approx(0.02909)
    assert bounds.next_value(KP, 0.058, 1) is None
    assert bounds.next_value("controller_cur_filter_param_fc", 8000, 1) \
        == 9000
    assert bounds.cfg_key("x", KP) == "x_" + KP
    assert set(bounds.ORDER) == set(bounds.PARAMS)


OK_MOTORS = {"motor_ready": True, "faults": {"x": {"error_code": 0}},
             "temperatures": {"x": {"valid": True, "temperature": 60.0}}}


def test_guards():
    assert guards.busy_reason("standby", False, "xyz", OK_MOTORS) is None
    assert "printing" in guards.busy_reason("printing", False, "xyz",
                                            OK_MOTORS)
    assert "paused" in guards.busy_reason("paused", False, "xyz", OK_MOTORS)
    assert "file" in guards.busy_reason("standby", True, "xyz", OK_MOTORS)
    assert "home" in guards.busy_reason("standby", False, "xz", OK_MOTORS)
    assert guards.busy_reason("standby", False, "xy", OK_MOTORS) is None
    assert "not ready" in guards.motor_problem({"motor_ready": False})
    fault = dict(OK_MOTORS, faults={"y": {"error_code": 256}})
    assert "256" in guards.motor_problem(fault)
    hot = dict(OK_MOTORS,
               temperatures={"x": {"valid": True, "temperature": 95.0}})
    assert "95" in guards.motor_problem(hot)
    stale = dict(OK_MOTORS,
                 temperatures={"x": {"valid": False, "temperature": 95.0}})
    assert guards.motor_problem(stale) is None


def test_step_values():
    assert limits.step_values("velocity")[:3] == [300, 350, 400]
    assert limits.step_values("velocity")[-1] == 1000
    assert limits.step_values("scv", 5, 10) == [5, 7.5, 10]
    with pytest.raises(ValueError):
        limits.step_values("accel", 5000, 50000)
    with pytest.raises(ValueError):
        limits.step_values("accel", 9000, 8000)


def step(settle=1.0, rest=0.5, ratio=1.0, problems=()):
    return {"x": {"metrics": {"settle_um": settle, "rest_um": rest,
                              "accel_ratio": ratio},
                  "problems": list(problems)}}


def test_check_step():
    first = step()
    assert limits.check_step(first, None) == []
    assert limits.check_step(step(settle=2.9), first) == []
    assert "settle_um" in limits.check_step(step(settle=3.5), first)[0]
    assert "rest_um" in limits.check_step(step(rest=2.0), first)[0]
    assert "acceleration" in limits.check_step(step(ratio=0.85), first)[0]
    assert limits.check_step(step(ratio=None), first) == []
    assert "gaps" in limits.check_step(step(problems=["2 gaps"]), first)[0]
    assert limits.check_step(step(), first, "motor x hot") == ["motor x hot"]


def test_summarize():
    res = [{"value": v, "reasons": [], "step": {}} for v in (300, 350, 400)]
    s = limits.summarize("velocity", res + [{"value": 450,
                                             "reasons": ["x"], "step": {}}])
    assert s["last_pass"] == 400 and s["first_fail"] == 450
    assert s["recommended"] == pytest.approx(340.0)
    assert not s["reached_cap"]
    capped = [{"value": 1000, "reasons": [], "step": {}}]
    assert limits.summarize("velocity", capped)["reached_cap"]
    none = limits.summarize("accel", [{"value": 5000, "reasons": ["x"],
                                       "step": {}}])
    assert none["last_pass"] is None and none["recommended"] is None

    def corner(v, ring):
        return {"value": v, "reasons": [],
                "step": {"corner": {"metrics": {"settle_um": ring}}}}
    s = limits.summarize("scv", [corner(5, 1.0), corner(7.5, 1.2),
                                 corner(10, 1.4), corner(12.5, 1.1)])
    assert s["recommended"] == 12.5
    f = limits.summarize("scv", [corner(v, 41.0 + v / 50)
                                 for v in (5.0, 10.0, 15.0, 25.0)])
    assert f["flat"] and f["recommended"] is None and f["last_pass"] == 25.0
    assert math.isclose(s["last_pass"], 12.5)
