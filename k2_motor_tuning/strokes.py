# Stroke geometry and the commanded timing of each stroke.
#
# A stroke is a straight move from rest to rest (or, for the square corner
# test, two legs with a 90 degree corner). The planner runs it as a
# trapezoid, so the times at which the commanded acceleration changes are
# known; the analysis cuts the accelerometer data at those times.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math

_S = math.sqrt(0.5)
# Unit vectors of the stroke directions. On the K2 Pro the controller that
# [motor_control] calls x turns alone on (+1, -1) and y on (+1, +1):
# measured with the drives' speed telemetry, 2026-12-20.
DIRECTIONS = {"x": (1.0, 0.0), "y": (0.0, 1.0),
              "mx": (_S, -_S), "my": (_S, _S)}
MOTOR_DIRECTION = {"x": "mx", "y": "my"}
# mm/s of belt at any single motor. At 24 V the drives run out of voltage
# between 900 and 1000: measured with telemetry, 2026-12-24.
MOTOR_SPEED_CAP = 900.0

EDGE = 0.010          # windows start this long after a commanded change
RING_TIME = 0.200     # "after acceleration", "after stop", "after corner"
REST_TIME = 0.300
POST_DWELL = EDGE + RING_TIME + REST_TIME + 0.090


def motor_speed(direction, speed):
    """Highest belt speed of the two CoreXY motors for a path speed."""
    ux, uy = DIRECTIONS[direction]
    return speed * max(abs(ux + uy), abs(ux - uy))


def half_span(center, lo, hi, margin, u):
    """Largest distance from center along +-u that stays margin inside the
    XY limits lo, hi."""
    best = float("inf")
    for i in range(2):
        if abs(u[i]) > 1e-9:
            room = min(hi[i] - margin - center[i], center[i] - lo[i] - margin)
            best = min(best, room / abs(u[i]))
    return max(0.0, best)


def _line(direction, speed, accel, sign, start, end, cruise):
    t_acc = speed / accel
    return {"kind": "line", "direction": direction, "speed": speed,
            "accel": accel, "sign": sign, "start": start,
            "segments": [(end, speed)], "u": DIRECTIONS[direction],
            "t_acc": t_acc, "t_cruise": cruise, "t_dec": t_acc}


def plan_block(direction, speeds, accel, center, lo, hi, margin,
               want_cruise=0.45, min_cruise=0.22):
    """Forward and back stroke for each speed, centred on center.
    -> (strokes, skipped)"""
    u = DIRECTIONS[direction]
    room = 2.0 * half_span(center, lo, hi, margin, u)
    strokes, skipped = [], []
    for v in speeds:
        ramp = v * v / accel
        cruise = min(want_cruise, (room - ramp) / v)
        if cruise < min_cruise:
            skipped.append({"direction": direction, "speed": v,
                            "reason": "needs %.0f mm, %.0f mm free"
                            % (ramp + min_cruise * v, room)})
            continue
        dist = ramp + cruise * v
        a = (center[0] - u[0] * dist / 2, center[1] - u[1] * dist / 2)
        b = (center[0] + u[0] * dist / 2, center[1] + u[1] * dist / 2)
        strokes.append(_line(direction, v, accel, 1, a, b, cruise))
        strokes.append(_line(direction, v, accel, -1, b, a, cruise))
    return strokes, skipped


def plan_corner(speed, accel, scv, center, lo, hi, margin, cruise=0.25):
    """A square corner, +X then +Y, and back the same way. For a 90 degree
    corner the planner's junction speed equals square_corner_velocity.
    -> (strokes, skipped)"""
    leg = (speed * speed / (2 * accel)
           + (speed * speed - scv * scv) / (2 * accel) + cruise * speed)
    side = min(half_span(center, lo, hi, margin, (1.0, 0.0)),
               half_span(center, lo, hi, margin, (0.0, 1.0)))
    if leg / 2 > side:
        return [], [{"direction": "corner", "speed": speed,
                     "reason": "needs a %.0f mm square, %.0f mm free"
                     % (leg, 2 * side)}]
    cx, cy = center
    p0 = (cx - leg / 2, cy - leg / 2)
    p1 = (cx + leg / 2, cy - leg / 2)
    p2 = (cx + leg / 2, cy + leg / 2)
    t_leg1 = speed / accel + cruise + (speed - scv) / accel
    common = {"kind": "corner", "direction": "corner", "speed": speed,
              "accel": accel, "scv": scv, "t_corner": t_leg1,
              "t_acc2": (speed - scv) / accel, "t_cruise": cruise,
              "t_dec": speed / accel}
    fwd = dict(common, sign=1, start=p0, segments=[(p1, speed), (p2, speed)],
               u=(0.0, 1.0))
    back = dict(common, sign=-1, start=p2, segments=[(p1, speed),
                                                     (p0, speed)],
                u=(-1.0, 0.0))
    return [fwd, back], []


def duration(stroke):
    """Commanded time from the start of the stroke to rest."""
    if stroke["kind"] == "corner":
        return (stroke["t_corner"] + stroke["t_acc2"] + stroke["t_cruise"]
                + stroke["t_dec"])
    return stroke["t_acc"] + stroke["t_cruise"] + stroke["t_dec"]


def windows(stroke):
    """Analysis windows in seconds after the start of the stroke, as
    {name: (start, end)}. A window that does not fit is left out."""
    w = {}
    stop = duration(stroke)
    if stroke["kind"] == "corner":
        start = stroke["t_corner"] + stroke["t_acc2"] + EDGE
        end = stroke["t_corner"] + stroke["t_acc2"] + stroke["t_cruise"]
        w["after_corner"] = (start, min(start + RING_TIME, end))
    else:
        acc_end = stroke["t_acc"]
        cruise_end = acc_end + stroke["t_cruise"]
        start = acc_end + EDGE
        w["after_acc"] = (start, min(start + RING_TIME, cruise_end))
        if cruise_end - (start + RING_TIME) >= 0.05:
            w["cruise"] = (start + RING_TIME, cruise_end)
        if stroke["t_acc"] >= 0.010:
            w["accel"] = (stroke["t_acc"] / 2, stroke["t_acc"] - 0.002)
    w["after_stop"] = (stop + EDGE, stop + EDGE + RING_TIME)
    w["rest"] = (stop + EDGE + RING_TIME, stop + EDGE + RING_TIME + REST_TIME)
    return w
