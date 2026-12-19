# Statistics of repeated blocks and of paired A/B comparisons.
#
# The paired comparison follows klipper-phase-correction's ON/OFF pairs:
# one log ratio per pair, geometric mean change with a 95 % Student t
# interval over the pairs.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math

MIN_CHANGE = 0.05     # a change smaller than 5 % is not called a change
# metrics where lower is better; ring_hz and accel_ratio are reported only
JUDGED = ("settle_um", "cruise_um", "rest_um", "hf")
# two-sided 95 % t quantiles for 1..10 degrees of freedom
_T95 = (12.706, 4.303, 3.182, 2.776, 2.571, 2.447, 2.365, 2.306, 2.262,
        2.228)


def t95(df):
    if df < 1:
        return None
    return _T95[df - 1] if df <= len(_T95) else 1.96 + 2.4 / df


def repeatability(values):
    """Mean, sample standard deviation and coefficient of variation."""
    v = [x for x in values if x is not None]
    if not v:
        return {"n": 0, "mean": None, "sd": None, "cv": None}
    mean = sum(v) / len(v)
    sd = (math.sqrt(sum((x - mean) ** 2 for x in v) / (len(v) - 1))
          if len(v) > 1 else None)
    cv = sd / mean if sd is not None and mean else None
    return {"n": len(v), "mean": mean, "sd": sd, "cv": cv}


def paired_change(a, b):
    """a, b: the metric per pair for the current values (A) and the
    candidate (B). -> (change, lo, hi) as fractions, e.g. -0.12 = 12 %
    less; lo/hi None with fewer than two usable pairs."""
    lr = [math.log(y / x) for x, y in zip(a, b)
          if x is not None and y is not None and x > 0 and y > 0]
    if not lr:
        return None, None, None
    mean = sum(lr) / len(lr)
    if len(lr) < 2:
        return math.exp(mean) - 1, None, None
    sd = math.sqrt(sum((x - mean) ** 2 for x in lr) / (len(lr) - 1))
    half = t95(len(lr) - 1) * sd / math.sqrt(len(lr))
    return (math.exp(mean) - 1, math.exp(mean - half) - 1,
            math.exp(mean + half) - 1)


def verdict(change, lo, hi, floor=False):
    if floor:
        return "at noise floor"
    if change is None or lo is None:
        return "no clear change"
    if hi < 0 and change <= -MIN_CHANGE:
        return "better"
    if lo > 0 and change >= MIN_CHANGE:
        return "worse"
    return "no clear change"


def keep(verdicts, target):
    """A candidate is kept when its target metric is better and nothing
    is worse."""
    return (verdicts.get(target) == "better"
            and "worse" not in verdicts.values())
