# The limit search: which steps to run and when a step fails.
#
# This file may be distributed under the terms of the GNU GPLv3 license.

# test: (first step, step, hard cap, unit)
TESTS = {
    "velocity": (300.0, 50.0, 1000.0, "mm/s"),
    "accel": (5000.0, 2500.0, 40000.0, "mm/s^2"),
    "scv": (5.0, 2.5, 25.0, "mm/s"),
}
ACCEL_TEST_SPEED = 600.0   # long enough an acceleration phase to measure
SCV_TEST_SPEED = 150.0
MIN_ACCEL_RATIO = 0.90     # relative to the first step
MAX_GROWTH = 3.0           # settle_um, rest_um relative to the first step
SCV_FLAT = 1.1             # ringing within this over all steps: no finding
SCV_RING_MARGIN = 1.25     # recommended scv: corner ringing within this
RECOMMEND = 0.85           # of the last passing velocity / acceleration


def step_values(test, start=None, end=None):
    first, step, cap, _ = TESTS[test]
    start = first if start is None else start
    end = cap if end is None else end
    if not 0 < start <= end <= cap:
        raise ValueError("%s: START=%s END=%s must be within 0..%s"
                         % (test, start, end, cap))
    out, v = [], start
    while v <= end + 1e-9:
        out.append(round(v, 3))
        v += step
    return out


def check_step(step, first, motor_problem=None):
    """step / first: {direction: {"metrics": {...}, "problems": [...]}}.
    first is None for the first step. -> list of reasons it fails."""
    reasons = []
    if motor_problem:
        reasons.append(motor_problem)
    for d, res in sorted(step.items()):
        reasons += ["%s: %s" % (d, p) for p in res.get("problems", [])]
        ref = (first or {}).get(d)
        if not ref:
            continue
        m, r = res["metrics"], ref["metrics"]
        if m.get("accel_ratio") is not None and r.get("accel_ratio"):
            rel = m["accel_ratio"] / r["accel_ratio"]
            if rel < MIN_ACCEL_RATIO:
                reasons.append("%s: measured acceleration %.0f %% of the "
                               "first step's" % (d, 100 * rel))
        for k in ("settle_um", "rest_um"):
            if m.get(k) is not None and r.get(k) \
                    and m[k] > MAX_GROWTH * r[k]:
                reasons.append("%s: %s %.2f um, more than %.0fx the first "
                               "step's %.2f um" % (d, k, m[k], MAX_GROWTH,
                                                   r[k]))
    return reasons


def summarize(test, results):
    """results: [{"value", "reasons", "step"}] in order. -> summary."""
    _, _, cap, unit = TESTS[test]
    passing = [r for r in results if not r["reasons"]]
    out = {"test": test, "unit": unit, "steps": len(results),
           "last_pass": passing[-1]["value"] if passing else None,
           "first_fail": next((r["value"] for r in results
                               if r["reasons"]), None),
           "recommended": None}
    out["reached_cap"] = bool(out["first_fail"] is None and passing
                              and passing[-1]["value"] >= cap - 1e-9)
    if not passing:
        return out
    if test != "scv":
        out["recommended"] = round(RECOMMEND * out["last_pass"], 1)
        return out
    ref = passing[0]["step"].get("corner", {}).get("metrics", {}) \
        .get("settle_um")
    best = passing[0]["value"]
    for r in passing:
        ring = r["step"].get("corner", {}).get("metrics", {}).get("settle_um")
        if ref and ring is not None and ring <= SCV_RING_MARGIN * ref:
            best = r["value"]
    rings = [r["step"].get("corner", {}).get("metrics", {}).get("settle_um")
             for r in passing]
    rings = [x for x in rings if x]
    if len(rings) > 2 and max(rings) <= SCV_FLAT * min(rings):
        # the shaper hides the corner from the accelerometer: no finding
        out["recommended"] = None
        out["flat"] = True
        return out
    out["recommended"] = best
    return out
