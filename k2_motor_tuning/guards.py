# When the tool refuses to move or write.
#
# This file may be distributed under the terms of the GNU GPLv3 license.

MAX_MOTOR_TEMP = 90.0      # C; the controller warns at 115


def motor_problem(status, axes=("x", "y"), max_temp=MAX_MOTOR_TEMP):
    """Problem in Kalico's motor_control status, or None."""
    if not status.get("motor_ready"):
        return "motor control is not ready"
    faults = status.get("faults") or {}
    for axis in axes:
        f = faults.get(axis) or {}
        if f.get("error_code") or f.get("warning_code"):
            return ("motor %s reports error code %s, warning code %s"
                    % (axis, f.get("error_code"), f.get("warning_code")))
    temps = status.get("temperatures") or {}
    for axis in axes:
        t = temps.get(axis) or {}
        if t.get("valid") and t.get("temperature") is not None \
                and t["temperature"] >= max_temp:
            return "motor %s controller at %.0f C" % (axis, t["temperature"])
    return None


def busy_reason(print_state, sd_active, homed_axes, motor_status):
    """Why the tool must not move the printer now, or None. homed_axes None:
    homing is not needed (a write without moves)."""
    if print_state in ("printing", "paused"):
        return "a print is %s" % print_state
    if sd_active:
        return "a print file is being run"
    # Z need not be homed: then the strokes run at the current height
    if homed_axes is not None and any(a not in homed_axes for a in "xy"):
        return "home X and Y first (G28 X Y)"
    return motor_problem(motor_status)
