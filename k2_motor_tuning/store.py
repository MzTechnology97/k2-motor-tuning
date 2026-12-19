# Files: parameter backups, profiles, reports, and edits of the file that
# holds [motor_control].
#
# Everything lives in <config dir>/k2_motor_tuning/. JSON files carry a
# format number and are written to a temporary file and renamed.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import glob
import json
import os
import re
import shutil
import time

FORMAT = 1
_HEADER = re.compile(r"^\[([^\]]+)\]")
_OPTION = re.compile(r"^([A-Za-z0-9_]+)\s*[:=]")


def stamp(t=None):
    return time.strftime("%Y%m%d-%H%M%S", time.localtime(t))


def _unique(path):
    """path, or path with -1, -2... before the extension if it exists: a
    copy is never overwritten by a later one of the same second."""
    base, ext = os.path.splitext(path)
    n = 0
    while os.path.exists(path):
        n += 1
        path = "%s-%d%s" % (base, n, ext)
    return path


def write_json(path, obj):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(obj, f, indent=1, sort_keys=True)
        f.write("\n")
    os.replace(tmp, path)


def read_json(path, kind=None):
    with open(path) as f:
        obj = json.load(f)
    if obj.get("format") != FORMAT or (kind and obj.get("kind") != kind):
        raise ValueError("%s: not a k2_motor_tuning %s file (format %r)"
                         % (path, kind or "", obj.get("format")))
    return obj


def _params_file(kind, motor, params, note, when):
    return {"format": FORMAT, "kind": kind, "motor": motor,
            "created": stamp(when), "note": note,
            "params": dict(params)}


def save_stock(data_dir, motor, params, note="", when=None):
    """The values before the first write to this motor. Never replaced."""
    path = os.path.join(data_dir, "stock-%s.json" % motor)
    if os.path.exists(path):
        raise FileExistsError("%s exists and is never replaced" % path)
    write_json(path, _params_file("stock", motor, params, note, when))
    return path


def save_backup(data_dir, motor, params, note="", when=None):
    """The values at the start of a run."""
    path = _unique(os.path.join(data_dir, "backups",
                                "backup-%s-%s.json" % (motor, stamp(when))))
    write_json(path, _params_file("backup", motor, params, note, when))
    return path


def save_profile(data_dir, motor, values, shaper=None, report=None,
                 when=None):
    """The values a tuning run kept, with the input shaper settings they
    were verified with and the report that kept them."""
    path = os.path.join(data_dir, "profile-%s.json" % motor)
    write_json(path, {"format": FORMAT, "kind": "profile", "motor": motor,
                      "created": stamp(when), "values": dict(values),
                      "shaper": shaper, "report": report})
    return path


def find_section_files(path, section, _seen=None):
    """Files that hold [section], following [include] from path."""
    seen = set() if _seen is None else _seen
    path = os.path.abspath(path)
    if path in seen or not os.path.isfile(path):
        return []
    seen.add(path)
    found = []
    with open(path) as f:
        for line in f:
            m = _HEADER.match(line)
            if not m:
                continue
            name = m.group(1).strip()
            if name == section:
                found.append(path)
            elif name.startswith("include "):
                pattern = os.path.join(os.path.dirname(path),
                                       name[len("include "):].strip())
                for inc in sorted(glob.glob(pattern)):
                    found += find_section_files(inc, section, seen)
    return found


def set_section_values(text, section, values):
    """text with values ({option: value}) set in [section]: an existing
    option line is replaced, a missing one is added after the section's
    last option. Comments and everything else stay as they are."""
    nl = "\r\n" if "\r\n" in text else "\n"
    lines = text.splitlines()
    starts = [i for i, s in enumerate(lines)
              if _HEADER.match(s) and _HEADER.match(s).group(1).strip()
              == section]
    if len(starts) != 1:
        raise ValueError("[%s] found %d times" % (section, len(starts)))
    start = starts[0]
    end = next((i for i in range(start + 1, len(lines))
                if _HEADER.match(lines[i])), len(lines))
    todo = {k.lower(): v for k, v in values.items()}
    last = start
    for i in range(start + 1, end):
        s = lines[i]
        if s.strip() and not s.lstrip().startswith(("#", ";")):
            last = i
        m = _OPTION.match(s)
        if m and m.group(1).lower() in todo:
            key = m.group(1).lower()
            lines[i] = "%s: %s" % (key, _fmt(todo.pop(key)))
    new = ["%s: %s" % (k, _fmt(v)) for k, v in todo.items()]
    lines[last + 1:last + 1] = new
    return nl.join(lines) + (nl if text.endswith("\n") else "")


def _fmt(v):
    return format(v, ".6g") if isinstance(v, float) else str(v)


def update_config(path, section, values, backup_dir, when=None):
    """Save a dated copy of path in backup_dir, then set values in
    [section]. -> the copy's path."""
    path = os.path.realpath(path)       # edit the file, not a link to it
    with open(path, newline="") as f:
        text = f.read()
    new = set_section_values(text, section, values)
    os.makedirs(backup_dir, exist_ok=True)
    backup = _unique(os.path.join(backup_dir, "%s.%s.bak"
                                  % (os.path.basename(path), stamp(when))))
    shutil.copy2(path, backup)
    tmp = path + ".k2mt.tmp"
    with open(tmp, "w", newline="") as f:
        f.write(new)
    shutil.copymode(path, tmp)
    os.replace(tmp, path)
    return backup
