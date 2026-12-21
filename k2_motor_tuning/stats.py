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


ORDER_KEYS = ("o1_um", "o2_um", "o4_um")
VERIFY_KEYS = ("motor_um",) + ORDER_KEYS + ("vib_um", "noise")


def motor_um(row):
    """The motor's own vibration in one pass: its electrical orders taken
    together (root of the sum of squares), um."""
    v = [row[k] for k in ORDER_KEYS if row.get(k) is not None]
    return math.sqrt(sum(x * x for x in v)) if v else None


def _mean(v):
    v = [x for x in v if x is not None]
    return sum(v) / len(v) if v else None


def verify_summary(sweeps, speeds):
    """sweeps: [{"pair", "side": "a" (stock) or "b" (in use), "rows",
    "hum"}]. -> per speed and overall: the stock and in-use means and the
    paired change with its 95 % interval. Overall is the mean over the
    speeds both sides measured, one value per pair, as a whole sweep."""
    by = {(s["pair"], s["side"]): s for s in sweeps}
    pairs = sorted({s["pair"] for s in sweeps
                    if (s["pair"], "a") in by and (s["pair"], "b") in by})

    def val(pair, side, speed, key):
        row = next((r for r in by[(pair, side)]["rows"]
                    if r["speed"] == speed and not r.get("skipped")), None)
        if row is None:
            return None
        return motor_um(row) if key == "motor_um" else row.get(key)

    def change(a, b):
        both = [(x, y) for x, y in zip(a, b) if x is not None
                and y is not None]
        ch, lo, hi = paired_change([x for x, _ in both], [y for _, y in both])
        return {"a": _mean([x for x, _ in both]),
                "b": _mean([y for _, y in both]), "change": ch, "lo": lo,
                "hi": hi, "verdict": verdict(ch, lo, hi)}

    rows = []
    for v in speeds:
        row = {"speed": v}
        for k in VERIFY_KEYS:
            row[k] = change([val(p, "a", v, k) for p in pairs],
                            [val(p, "b", v, k) for p in pairs])
        rows.append(row)
    overall = {}
    for k in VERIFY_KEYS:
        a, b = [], []
        for p in pairs:
            both = [(val(p, "a", v, k), val(p, "b", v, k)) for v in speeds]
            both = [(x, y) for x, y in both if x is not None and y is not None]
            a.append(_mean([x for x, _ in both]))
            b.append(_mean([y for _, y in both]))
        overall[k] = change(a, b)
    overall["hum"] = change([by[(p, "a")]["hum"] for p in pairs],
                            [by[(p, "b")]["hum"] for p in pairs])
    # every pair at every speed as one ratio: an interval from two pairs.
    # The speeds are not true repeats, so the interval is wider where the
    # change differs between speeds, which is the cautious side.
    pooled = {k: change([val(p, "a", v, k) for p in pairs for v in speeds],
                        [val(p, "b", v, k) for p in pairs for v in speeds])
              for k in VERIFY_KEYS}
    per = [(r["speed"], r["motor_um"]["change"]) for r in rows
           if r["motor_um"]["change"] is not None]
    if per:
        overall["per_speed"] = {"best": min(c for _, c in per),
                                "weakest": max(c for _, c in per),
                                "weakest_speed": max(per, key=lambda q: q[1])[0]}
    return {"pairs": len(pairs), "speeds": rows, "overall": overall,
            "pooled": pooled}


def step_kept(pooled, speed_loop):
    """A tuning step is kept when the motor's vibration is better (for the
    observers and the current loop: or the noise), and nothing is worse.
    The speed loop's noise is left to the steps after it: a stiffer speed
    loop raises it, faster observers and current loop bring it back."""
    v = {k: pooled[k]["verdict"] for k in ("motor_um", "vib_um", "noise")}
    if speed_loop:
        return v["motor_um"] == "better" and v["vib_um"] != "worse"
    return ("better" in (v["motor_um"], v["noise"])
            and "worse" not in v.values())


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
