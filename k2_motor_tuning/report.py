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
                  " (no limit found up to the cap)" if sm.get("reached_cap")
                  else ""))
    return "\n".join(out) + "\n"


def write(data_dir, result):
    """-> (json path, text path)"""
    name = "%s-%s" % (result["kind"], result["created"])
    base = os.path.join(data_dir, "reports", name)
    store.write_json(base + ".json", result)
    text = (measure_text if result["kind"] == "measure" else limits_text)(
        result)
    with open(base + ".txt", "w") as f:
        f.write(text)
    return base + ".json", base + ".txt"
