# The only module that knows Kalico's motor parameter API: motor_control in
# kalico-k2pro, documented in its docs/K2_MOTOR_PARAM_API.md. Reads, RAM
# writes and the return to the boot values go through it and through
# nothing else; this tool never talks to the motor bus.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from . import bounds

API_VERSION = 1
CALLS = ("param_dump", "param_set", "param_restore")


def problem(mc, eventtime):
    """Why parameter writes are not available, or None."""
    if not all(hasattr(mc, name) for name in CALLS):
        return ("this Kalico has no motor parameter API "
                "(kalico-k2pro, MOTOR_PARAM_*)")
    version = (mc.get_status(eventtime).get("param_api") or {}).get("version")
    if version != API_VERSION:
        return ("motor parameter API version %r; this tool knows version %d"
                % (version, API_VERSION))
    return None


def read(mc, motor, eventtime):
    """Read every parameter of one motor, RAM and flash. -> the API's view
    of the axis plus "tunable": {Kalico key: RAM value} of bounds.PARAMS."""
    mc.param_dump((motor,), flash=True, save=False)
    st = mc.get_status(eventtime)
    ax = st["params"]["axes"][motor]
    if not ax.get("firmware") or not ax.get("writable"):
        raise ValueError("motor %s reports parameter version %s, which the "
                         "API cannot write" % (motor, ax.get("param_version")))
    table = st["param_api"]["tables"][ax["firmware"]]["params"]
    by_key = {p.get("key"): name for name, p in table.items()}
    tunable = {}
    for key in bounds.PARAMS:
        name = by_key.get(key)
        if name is None or ax["values"].get(name) is None:
            raise ValueError("motor %s: %s could not be read (%s)" % (
                motor, key, ax["errors"].get(name, "not in the table")))
        tunable[key] = float(ax["values"][name])
    return {"firmware": ax["firmware"],
            "param_version": ax["param_version"],
            "ram": dict(ax["values"]), "flash": dict(ax["flash"]),
            "boot": dict(ax["boot"]), "errors": dict(ax["errors"]),
            "tunable": tunable}


def write(mc, motor, key, value):
    """One RAM write through the API, which checks its own bounds, waits for
    standstill, reads the value back and un-homes X and Y. -> read-back."""
    res = mc.param_set((motor,), key, value, experimental=bool(
        bounds.PARAMS[key].get("experimental")))
    rec = res["writes"][-1]
    if not rec["verified"]:
        raise ValueError("motor %s %s: wrote %s, read back %s"
                         % (motor, key, value, rec["readback"]))
    return rec["readback"]


def set_value(mc, motors, name, value, experimental):
    """A write of any parameter the API allows, inside the API's own bounds
    and levels (a manual change, not a tuning step). -> the API's result"""
    res = mc.param_set(tuple(motors), name, value, experimental=experimental)
    bad = [w["axis"] for w in res["writes"] if not w.get("verified")]
    if bad:
        raise ValueError("motor %s: the value read back differs from %s"
                         % (",".join(bad), value))
    return res


def config_key(mc, motor, name, eventtime):
    """The [motor_control] key (motor_map name) of a parameter, from the
    API's table."""
    st = mc.get_status(eventtime)
    firmware = st["params"]["axes"][motor].get("firmware")
    table = st["param_api"]["tables"].get(firmware or "", {}).get("params", {})
    t = str(name).strip().lower()
    for n, p in table.items():
        if t in (n.lower(), str(p.get("id")), (p.get("key") or "").lower()):
            if not p.get("key"):
                raise ValueError("%s has no [motor_control] key" % n)
            return p["key"]
    raise ValueError("motor %s has no parameter %r" % (motor, name))


def restore_boot(mc, motors):
    """Every writable parameter back to its boot value (the [motor_control]
    override, else the motor's flash). -> the API's result."""
    return mc.param_restore(tuple(motors))
