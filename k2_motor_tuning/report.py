# Reports: one JSON file per run plus a short text version.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import os

from . import store

UNITS = {"settle_um": "um", "cruise_um": "um", "rest_um": "um",
         "hf": "mm/s2", "ring_hz": "Hz", "accel_ratio": ""}


def _num(v, fmt="%.3g"):
    return "-" if v is None else fmt % v


def measure_text(result):
    s = result["settings"]
    out = ["Motor tuning measurement %s" % result["created"],
           "speeds %s mm/s, accel %s mm/s2, %d repeats"
           % (",".join("%g" % v for v in s["speeds"]), _num(s["accel"]),
              s["repeats"]), ""]
    for d, metrics in sorted(result["summary"].items()):
        out.append("direction %s" % d)
        for k, r in metrics.items():
            cv = "-" if r["cv"] is None else "%.1f %%" % (100 * r["cv"])
            out.append("  %-12s %8s %-6s spread %8s%s"
                       % (k, _num(r["mean"]), UNITS[k], cv,
                          "  (at noise floor)" if r.get("at_floor") else ""))
    notes = sorted({"%s %s mm/s skipped: %s" % (k["direction"], k["speed"],
                                                k["reason"])
                    for b in result["blocks"] for k in b["skipped"]})
    notes += ["%s repeat %d: %s" % (b["direction"], b["repeat"], p)
              for b in result["blocks"] for p in b["problems"]]
    if notes:
        out += [""] + notes
    return "\n".join(out) + "\n"


def limits_text(result):
    sm = result["summary"]
    unit = sm["unit"]
    out = ["Motor tuning limit search, %s, %s" % (sm["test"],
                                                  result["created"])]
    for st in result["steps"]:
        out.append("  %8g %s  %s" % (st["value"], unit,
                                     "; ".join(st["reasons"]) or "pass"))
    if not result.get("complete"):
        out.append("  (stopped before the end)")
    out.append("last pass %s %s, first failure %s, recommended %s %s%s"
               % (_num(sm["last_pass"], "%g"), unit,
                  _num(sm["first_fail"], "%g"),
                  _num(sm["recommended"], "%g"), unit,
                  " (the corner ringing is the same at every value: the "
                  "accelerometer cannot choose it, print a corner test)"
                  if sm.get("flat") else
                  " (no limit found up to the cap)" if sm.get("reached_cap")
                  else ""))
    return "\n".join(out) + "\n"


def sweep_text(result):
    out = ["Motor tuning sweep %s" % result["created"]]
    for motor, m in sorted(result["motors"].items()):
        out += ["", "motor %s on direction %s, hum at standstill %s mm/s2"
                % (motor, m["direction"], _num(m["hum"])),
                "  %s" % ", ".join("%s %g" % kv
                                   for kv in sorted(m["values"].items())),
                "  %6s %6s %8s %8s %8s %8s %8s" % (
                    "mm/s", "belt", "o1 um", "o2 um", "o4 um", "vib um",
                    "noise")]
        for r in m["rows"]:
            if r.get("skipped"):
                out.append("  %6g skipped: %s" % (r["speed"], r["skipped"]))
                continue
            out.append("  %6g %6.4g %8s %8s %8s %8s %8s%s" % (
                r["speed"], r["belt"], _num(r["o1_um"]), _num(r["o2_um"]),
                _num(r["o4_um"]), _num(r["vib_um"]), _num(r["noise"]),
                "  " + "; ".join(r["problems"]) if r["problems"] else ""))
    return "\n".join(out) + "\n"


def homing_text(result):
    out = ["Motor tuning homing check %s: %d of %d homings of X and Y passed"
           % (result["created"], result["ok"], result["count"])]
    if result["error"]:
        out.append("stopped at the first failure: %s" % result["error"])
        out.append("X and Y are not homed. Do not keep these motor values.")
    return "\n".join(out) + "\n"


def _pct(v):
    return "-" if v is None else "%+.1f %%" % (100 * v)


def _comparison(summary):
    out = []
    for d, metrics in sorted(summary.items()):
        out.append("direction %s" % d)
        for k, r in metrics.items():
            out.append("  %-12s A %8s  B %8s %-6s change %8s (%s .. %s)  %s"
                       % (k, _num(r["a"]), _num(r["b"]), UNITS[k],
                          _pct(r["change"]), _pct(r["lo"]), _pct(r["hi"]),
                          r["verdict"]))
    return out


def compare_text(result):
    out = ["Motor tuning comparison %s, motor %s" % (result["created"],
                                                     result["motor"]),
           "%s: A %g, B %g, %d pairs" % (result["param"], result["from"],
                                         result["to"], result["pairs"])]
    out += _comparison(result["summary"])
    out.append("B kept, [motor_control] updated" if result["kept"]
               else "B not kept, A written back")
    return "\n".join(out) + "\n"


def calibrate_text(result):
    out = ["Motor tuning calibration %s, motor %s, %d pairs per step"
           % (result["created"], result["motor"], result["pairs"])]
    for st in result["steps"]:
        out.append("  %-34s %10g -> %-10g %s" % (
            st["param"], st["from"], st["to"],
            "kept" if st["kept"] else "not kept"))
    if not result.get("complete"):
        out.append("  (stopped before the end)")
    changed = [k for k in result.get("best", {})
               if result["best"][k] != result["start"][k]]
    if changed:
        out.append("changed: %s; [motor_control] updated. Calibrate input "
                   "shaping again before printing." % ", ".join(
                       "%s %g -> %g" % (k, result["start"][k],
                                        result["best"][k]) for k in changed))
    else:
        out.append("nothing changed")
    return "\n".join(out) + "\n"


def _pct0(change):
    return "-" if change is None else "%+.0f %%" % (100 * change)


def _ci(c):
    return ("" if c["lo"] is None else " (95 %% %s .. %s)"
            % (_pct0(c["lo"]), _pct0(c["hi"])))


def verify_text(result):
    """The verification: stock values against the values in use."""
    if "motors" not in result:          # a report of the old verification
        return ("Motor tuning verification %s, motor %s\n"
                % (result["created"], result.get("motor")))
    s = result["settings"]
    out = ["Motor tuning verification %s: stock values against the values in "
           "use, %d pairs of speed sweeps in random order"
           % (result["created"], s["pairs"])]
    for motor, m in sorted(result["motors"].items()):
        if m.get("same"):
            out += ["", "motor %s: runs its stock values, nothing to compare"
                    % motor]
            continue
        o = m["summary"]["overall"]
        out += ["", "motor %s (%s): %s" % (motor, m["direction"], ", ".join(
            "%s %g -> %g" % (k, m["stock"][k], m["now"][k])
            for k in sorted(m["stock"])))]
        for k, name in (("motor_um", "motor vibration"),
                        ("vib_um", "all vibration 20-200 Hz"),
                        ("noise", "noise 200-600 Hz"),
                        ("hum", "hum at standstill")):
            c = o[k]
            out.append("  %-24s %8s -> %-8s %s%s" % (
                name, _num(c["a"]), _num(c["b"]), _pct0(c["change"]), _ci(c)))
        out.append("  %6s %10s %10s %8s" % ("mm/s", "stock um", "in use um",
                                            "change"))
        for r in m["summary"]["speeds"]:
            c = r["motor_um"]
            out.append("  %6g %10s %10s %8s%s" % (
                r["speed"], _num(c["a"]), _num(c["b"]), _pct0(c["change"]),
                _ci(c)))
    return "\n".join(out) + "\n"


def auto_text(result):
    """The one-click run: tuning steps, homing check, saved values, then
    the verification."""
    out = ["Motor tuning, automatic run %s%s" % (
        result["created"], "" if result.get("complete")
        else ": did not finish (%s)" % result.get("error", "running"))]
    for s in result["steps"]:
        c = s["summary"]["pooled"]
        out.append("motor %s, %s %s: %s; motor vibration %s, noise %s" % (
            s["motor"], s["group"], ", ".join(
                "%s %g -> %g" % (n, s["from"][n], s["to"][n])
                for n in sorted(s["to"])),
            "kept" if s["kept"] else "not kept",
            _pct0(c["motor_um"]["change"]), _pct0(c["noise"]["change"])))
    if not result["steps"] and result.get("complete"):
        out.append("no tuning step to try: the values in use are already "
                   "at the tops this tool tries")
    for h in result["homing"]:
        out.append("homing check: %d of %d%s" % (
            h["ok"], h["count"], ", " + h["error"] if h["error"] else ""))
    for motor, s in sorted(result.get("saved", {}).items()):
        out.append("motor %s saved: %s (previous file %s)" % (
            motor, ", ".join("%s %g" % kv for kv in sorted(
                s["values"].items())), s["config_backup"]))
    if "motors" in result:
        out += ["", verify_text(dict(result, settings=dict(
            result["settings"], pairs=result["settings"]["verify_pairs"])))]
    return "\n".join(out) + "\n"


TEXT = {"measure": measure_text, "limits": limits_text, "sweep": sweep_text,
        "homing": homing_text,
        "compare": compare_text, "calibrate": calibrate_text,
        "verify": verify_text, "auto": auto_text}


def write(data_dir, result):
    """-> (json path, text path)"""
    name = "%s-%s" % (result["kind"], result["created"])
    base = os.path.join(data_dir, "reports", name)
    store.write_json(base + ".json", result)
    text = TEXT[result["kind"]](result)
    with open(base + ".txt", "w") as f:
        f.write(text)
    return base + ".json", base + ".txt"
