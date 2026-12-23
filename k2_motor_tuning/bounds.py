# The only motor parameters this tool may write, with hard bounds.
#
# Bounds come from the firmware analysis of the K2 Pro's mot2_002_071
# controller firmware and sit narrowly around the values in use in 2026.
# The firmware itself checks nothing. Anything not in this table is refused.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math

MAX_STEPS = 3         # a run moves a parameter at most this many steps

# key (Kalico motor_control name, without the axis prefix):
#   name: the firmware's name, as the parameter API prints it, id: firmware
#   id, lo/hi: hard bounds, step: factor (mul) or increment, target: the
#   metric that decides, experimental: only with EXPERIMENTAL=1
PARAMS = {
    "controller_spd_loop_pid_param_kp": dict(
        name="spd_kp", id=86, lo=0.015, hi=0.06, step=1.10, mul=True,
        target="settle_um"),
    "controller_spd_loop_pid_param_ki": dict(
        name="spd_ki", id=87, lo=2.0, hi=12.0, step=1.10, mul=True,
        target="settle_um"),
    "controller_pos_loop_pid_param_kp": dict(
        # never below stock 300: at 240 some filament cuts came out weak (the
        # cutter stroke reverses at cut_pos_x with only 0.4 mm of margin)
        name="pos_kp", id=70, lo=300.0, hi=450.0, step=1.10, mul=True,
        target="settle_um"),
    "controller_leso_param_b0k": dict(
        name="leso_b0k", id=116, lo=0.5, hi=2.0, step=1.10, mul=True,
        target="settle_um"),
    "controller_cur_filter_param_fc": dict(
        name="iaib_filter_fc", id=130, lo=3000.0, hi=10000.0, step=1000.0,
        mul=False, target="hf"),
    "controller_leso_param_z3k": dict(
        name="leso_z3k", id=118, lo=0.0, hi=1.0, step=0.2, mul=False,
        target="settle_um", experimental=True),
}
ORDER = list(PARAMS)
MOTORS = ("x", "y")


class BoundsError(ValueError):
    pass


def lookup(token):
    """The key of a tunable parameter given its key or firmware name."""
    t = (token or "").strip().lower()
    for key, p in PARAMS.items():
        if t in (key, p["name"]):
            return key
    raise BoundsError("PARAM %r: one of %s" % (token, ", ".join(
        p["name"] for p in PARAMS.values())))


def same(a, b):
    """Equal as the motors store them (32-bit floats)."""
    return math.isclose(float(a), float(b), rel_tol=1e-5, abs_tol=1e-9)


def cfg_key(motor, key):
    """The [motor_control] option name, e.g. x_controller_leso_param_b0k."""
    return "%s_%s" % (motor, key)


def _steps_between(p, a, b):
    if p["mul"]:
        if a <= 0 or b <= 0:
            return float("inf")              # refuse: no ratio to step by
        return abs(math.log(b / a)) / math.log(p["step"])
    return abs(b - a) / p["step"]


def check_write(motor, key, value, start, experimental=False):
    """Refuse a write that is not allowed. start: the value the run began
    with."""
    if motor not in MOTORS:
        raise BoundsError("motor %r: only x and y are tuned" % (motor,))
    p = PARAMS.get(key)
    if p is None:
        raise BoundsError("%s is not a parameter this tool writes" % key)
    if p.get("experimental") and not experimental:
        raise BoundsError("%s needs EXPERIMENTAL=1" % key)
    try:
        value = float(value)
    except (TypeError, ValueError):
        raise BoundsError("%s: %r is not a number" % (key, value))
    if not math.isfinite(value) or not p["lo"] <= value <= p["hi"]:
        raise BoundsError("%s=%s is outside %s..%s"
                          % (key, value, p["lo"], p["hi"]))
    if start is not None and _steps_between(p, float(start), value) \
            > MAX_STEPS + 1e-6:
        raise BoundsError("%s=%s is more than %d steps from %s"
                          % (key, value, MAX_STEPS, start))
    return value


def next_value(key, current, direction):
    """One step up (+1) or down (-1), rounded; None outside the bounds."""
    p = PARAMS[key]
    if p["mul"]:
        v = current * p["step"] ** direction
    else:
        v = current + p["step"] * direction
    v = float("%.4g" % v)
    return v if p["lo"] <= v <= p["hi"] else None
