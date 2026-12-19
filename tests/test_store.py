import os

import pytest

from k2_motor_tuning import report, store

CFG = """[motor_control]
switch: 1
x_controller_spd_loop_pid_param_kp: 0.032
#x_controller_leso_param_b0k: 1.0
x_controller_spd_loop_pid_param_ki = 5.5
y_controller_spd_loop_pid_param_kp: 0.032

# trailing comment of the section

[gcode_macro FOO]
gcode:
  x_controller_spd_loop_pid_param_kp: 9
"""


def test_set_section_values_replaces_adds_and_keeps_the_rest():
    new = store.set_section_values(CFG, "motor_control", {
        "x_controller_spd_loop_pid_param_kp": 0.0352,
        "x_controller_spd_loop_pid_param_ki": 6.05,
        "x_controller_leso_param_b0k": 1.1})
    lines = new.splitlines()
    assert "x_controller_spd_loop_pid_param_kp: 0.0352" in lines
    assert "x_controller_spd_loop_pid_param_ki: 6.05" in lines
    assert "#x_controller_leso_param_b0k: 1.0" in lines
    # added after the last option, before the comment and the next section
    i = lines.index("x_controller_leso_param_b0k: 1.1")
    assert lines[i - 1] == "y_controller_spd_loop_pid_param_kp: 0.032"
    assert "  x_controller_spd_loop_pid_param_kp: 9" in lines   # macro
    assert new.endswith("\n") and new.count("\n") == CFG.count("\n") + 1


def test_set_section_values_crlf_and_errors():
    crlf = CFG.replace("\n", "\r\n")
    new = store.set_section_values(crlf, "motor_control",
                                   {"X_CONTROLLER_SPD_LOOP_PID_PARAM_KP": 1})
    assert "\r\nx_controller_spd_loop_pid_param_kp: 1\r\n" in new
    assert "\n" not in new.replace("\r\n", "")
    with pytest.raises(ValueError):
        store.set_section_values(CFG, "stepper_x", {"a": 1})
    with pytest.raises(ValueError):
        store.set_section_values(CFG + "[motor_control]\n",
                                 "motor_control", {"a": 1})


def test_find_section_files(tmp_path):
    (tmp_path / "macros").mkdir()
    (tmp_path / "printer.cfg").write_text(
        "[include macros/*.cfg]\n[printer]\nkinematics: corexy\n"
        "#*# [motor_control]\n")
    (tmp_path / "macros" / "a.cfg").write_text("[gcode_macro A]\n")
    (tmp_path / "macros" / "motor.cfg").write_text(CFG)
    found = store.find_section_files(str(tmp_path / "printer.cfg"),
                                     "motor_control")
    assert found == [str(tmp_path / "macros" / "motor.cfg")]
    # an include loop does not hang
    (tmp_path / "macros" / "a.cfg").write_text("[include ../printer.cfg]\n")
    assert len(store.find_section_files(str(tmp_path / "printer.cfg"),
                                        "motor_control")) == 1


def test_update_config_saves_a_copy_first(tmp_path):
    cfg = tmp_path / "motor.cfg"
    cfg.write_bytes(CFG.replace("\n", "\r\n").encode())
    backup = store.update_config(
        str(cfg), "motor_control",
        {"y_controller_spd_loop_pid_param_kp": 0.0352},
        str(tmp_path / "backups"), when=0)
    assert open(backup, "rb").read() == CFG.replace("\n", "\r\n").encode()
    assert b"y_controller_spd_loop_pid_param_kp: 0.0352\r\n" in \
        cfg.read_bytes()
    assert not [p for p in os.listdir(tmp_path) if p.endswith(".tmp")]
    # a second edit in the same second keeps the first copy
    second = store.update_config(
        str(cfg), "motor_control", {"y_controller_spd_loop_pid_param_kp": 0.04},
        str(tmp_path / "backups"), when=0)
    assert second != backup and os.path.exists(backup)


def test_stock_is_never_replaced(tmp_path):
    params = {"controller_spd_loop_pid_param_kp": 0.032}
    path = store.save_stock(str(tmp_path), "x", params)
    with pytest.raises(FileExistsError):
        store.save_stock(str(tmp_path), "x", {"other": 1})
    stock = store.read_json(path, "stock")
    assert stock["params"] == params and stock["motor"] == "x"
    b = store.save_backup(str(tmp_path), "x", params, when=0)
    assert store.read_json(b, "backup")["params"] == params
    assert store.save_backup(str(tmp_path), "x", params, when=0) != b
    p = store.save_profile(str(tmp_path), "y", params, shaper={"x": 70})
    assert store.read_json(p, "profile")["shaper"] == {"x": 70}
    with pytest.raises(ValueError):
        store.read_json(path, "profile")


def test_reports(tmp_path):
    summary = {"x": {"settle_um": {"n": 3, "mean": 1.2, "sd": 0.1,
                                   "cv": 0.08, "at_floor": False},
                     "hf": {"n": 0, "mean": None, "sd": None, "cv": None,
                            "at_floor": False}}}
    measure = {"format": 1, "kind": "measure", "created": "20261219-120000",
               "settings": {"speeds": [50.0, 150.0], "accel": 10000.0,
                            "repeats": 3},
               "blocks": [{"direction": "x", "repeat": 1, "problems": ["p"],
                           "skipped": [{"direction": "x", "speed": 900,
                                        "reason": "r"}]}],
               "summary": summary}
    text = report.measure_text(measure)
    assert "settle_um" in text and "8.0 %" in text and "900" in text
    j, t = report.write(str(tmp_path), measure)
    assert store.read_json(j, "measure")["summary"] == summary
    assert open(t).read() == text
    lim = {"format": 1, "kind": "limits", "created": "x", "complete": False,
           "steps": [{"value": 300, "reasons": []},
                     {"value": 350, "reasons": ["a", "b"]}],
           "summary": {"test": "velocity", "unit": "mm/s", "last_pass": 300,
                       "first_fail": 350, "recommended": 255.0,
                       "reached_cap": False}}
    text = report.limits_text(lim)
    assert "a; b" in text and "stopped before" in text and "255" in text
