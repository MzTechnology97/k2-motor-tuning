# The plugin's commands against a fake Kalico: a toolhead that times its
# moves as trapezoids and an accelerometer that reports the commanded
# acceleration of those moves. Checks the command flow, the guards and that
# the analysis windows line up with the moves (accel_ratio close to 1).
# The fake motor parameter API rings the toolhead less as the speed loop
# gain spd_kp goes up, so a comparison has a known answer.
import contextlib
import json
import math
import os
import tempfile

import numpy as np
import pytest

import k2_motor_tuning as k2mt
import synth
from k2_motor_tuning import bounds

SENT = object()


class CommandError(Exception):
    pass


class ConfigError(Exception):
    pass


class Reactor:
    def monotonic(self):
        return 100.0

    def pause(self, waketime):
        pass


class Toolhead:
    def __init__(self):
        self.pos = [10.0, 10.0, 5.0, 0.0]
        self.print_time = 1.0
        self.accel = 4000.0
        self.accel_cap = None        # a motor that cannot deliver more
        self.ring = 0.0              # mm/s^2 at 60 Hz after each ramp
        self.ripple = {}             # electrical order: um while cruising
        self.moves = []
        self.status = {"homed_axes": "xyz",
                       "axis_minimum": [-13.0, -6.5, -10.0, 0.0],
                       "axis_maximum": [302.0, 301.0, 303.0, 0.0],
                       "square_corner_velocity": 10.0}

    def get_status(self, eventtime):
        return dict(self.status, max_accel=self.accel)

    def get_position(self):
        return list(self.pos)

    def get_last_move_time(self):
        return self.print_time

    def dwell(self, delay):
        self.print_time += delay

    def wait_moves(self):
        pass

    def manual_move(self, coord, speed):
        new = list(self.pos)
        for i, c in enumerate(coord):
            if c is not None:
                new[i] = c
        d = np.array(new[:3]) - np.array(self.pos[:3])
        dist = float(np.linalg.norm(d))
        if dist:
            a = self.accel
            v = min(speed, math.sqrt(dist * a))
            t_acc = v / a
            cruise = (dist - v * v / a) / v
            scale = 1.0 if self.accel_cap is None else min(1, self.accel_cap
                                                           / a)
            self.moves.append((self.print_time, d[:2] / dist, t_acc, cruise,
                               a * scale, self.ring, v))
            self.print_time += 2 * t_acc + cruise
        self.pos = new


class Client:
    def __init__(self, th):
        self.th, self.start, self.end = th, th.print_time, None

    def finish_measurements(self):
        self.end = self.th.print_time

    def get_samples(self):
        t = np.arange(self.start, self.end, 1.0 / synth.RATE)
        acc = np.zeros((len(t), 2))
        for t0, u, t_acc, cruise, a, ring, v in self.th.moves:
            if t0 < self.start - 2 or t0 > self.end:
                continue
            prof = synth.commanded(t - t0, t_acc, cruise, t_acc, a)
            belt = v * max(abs(u[0] + u[1]), abs(u[0] - u[1]))
            on = (t >= t0 + t_acc) & (t < t0 + t_acc + cruise)
            for order, um in self.th.ripple.items():
                w = 2 * math.pi * belt * order / 0.8
                prof[on] += um / 1000.0 * w * w * np.sin(w * t[on])
            prof += synth.ringing(t, (t0 + t_acc, t0 + 2 * t_acc + cruise),
                                  ring, 60.0)
            acc += np.outer(prof, u)
        rng = np.random.default_rng(3)
        acc += 30.0 * rng.standard_normal(acc.shape)
        return [(ti, x, y, synth.G) for ti, (x, y) in zip(t, acc)]


class Chip:
    def __init__(self, th):
        self.th = th

    def start_internal_client(self):
        return Client(self.th)


START = {"spd_kp": 0.032, "spd_ki": 5.5, "pos_kp": 300.0, "leso_b0k": 1.0,
         "iaib_filter_fc": 8000.0, "leso_z3k": 0.0, "leso_wp": 4000.0,
         "leso_ws": 4000.0, "cur_kp": 2.5, "zazen_gain_spd_kp": 0.7}
TABLE = dict({p["name"]: {"key": k, "writable": True}
              for k, p in bounds.PARAMS.items()},
             leso_wp={"key": "controller_leso_param_wp", "writable": True},
             leso_ws={"key": "controller_leso_param_ws", "writable": True},
             cur_kp={"key": "controller_cur_loop_pid_param_kp",
                     "writable": True},
             zazen_gain_spd_kp={"key": "zazen_param_zazen_gain_spd_kp",
                                "writable": True})


def ring(spd_kp):
    return 1500.0 * (0.032 / spd_kp) ** 3


class Motor:
    """motor_control with the parameter API (kalico-k2pro PR #121)."""

    def __init__(self, th):
        self.th = th
        self.status = {"motor_ready": True, "faults": {}, "temperatures": {}}
        self.values = {"x": dict(START), "y": dict(START)}
        self.dumped, self.writes, self.restores = False, [], []
        self.fail = None
        self.unverified = False
        th.ring = ring(START["spd_kp"])

    def get_status(self, et):
        # like Kalico after a restart: the table is known only once read
        axes = {a: {"firmware": "mot2_002_071" if self.dumped else None,
                    "param_version": 583,
                    "writable": True, "errors": {}, "boot": dict(START),
                    "values": dict(v) if self.dumped else {},
                    "flash": dict(START)}
                for a, v in self.values.items()}
        return dict(self.status, params={"axes": axes},
                    param_api={"version": 1,
                               "tables": {"mot2_002_071": {"params": TABLE}}})

    def param_dump(self, axes, flash=True, save=False):
        self.dumped = True

    def param_set(self, axes, key, value, experimental=False):
        name = bounds.PARAMS[key]["name"] if key in bounds.PARAMS else key
        if self.fail:
            raise RuntimeError(self.fail)
        writes = []
        for axis in axes:
            writes.append({"axis": axis, "name": name, "to": value,
                           "from": self.values[axis][name],
                           "verified": not self.unverified,
                           "readback": float(np.float32(value))})
            self.values[axis][name] = value
            self.writes.append((axis, name, value))
        self.th.status["homed_axes"] = (
            "z" if "z" in self.th.status["homed_axes"] else "")
        self.th.ring = ring(self.values["x"]["spd_kp"])
        if self.th.ripple:              # the orders fall as spd_kp rises
            self.th.ripple = {2: 10.0 * 0.032 / self.values["x"]["spd_kp"]}
        return {"writes": writes, "rehome_required": True}

    def param_restore(self, axes):
        self.restores.append(axes)
        return {"writes": [], "rehome_required": False, "skipped": []}


class Obj:
    def __init__(self, **kw):
        self.__dict__.update(kw)


class GCode:
    def __init__(self, th):
        self.th, self.commands, self.scripts, self.msgs = th, {}, [], []
        self.homings, self.homing_fails_at = 0, None
        self.tested = []

    def register_command(self, name, func, desc=None):
        self.commands[name] = func

    def respond_info(self, msg):
        self.msgs.append(msg)

    def run_script_from_command(self, script):
        self.scripts.append(script)
        if script == "G28 X Y":
            self.homings += 1
            if self.homings == self.homing_fails_at:
                self.th.status["homed_axes"] = ""
                raise CommandError("No trigger on x after full movement")
            self.th.status["homed_axes"] = "xy" + (
                "z" if "z" in self.th.status["homed_axes"] else "")
            self.th.pos[:2] = [0.0, 0.0]
            return
        if script.startswith("TEST_RESONANCES"):
            # Kalico's CSV: one resonance, moved up by the speed loop gain
            # as on the reference printer's Y axis
            axis, name = script.split()[1][-1].lower(), script.split()[3][5:]
            self.tested.append((axis, self.motor.values["x"]["spd_kp"]))
            f = np.arange(5.0, 200.0, 1.5625)
            f0 = {"x": 52.0, "y": 41.0 + 150.0 * (
                self.motor.values["x"]["spd_kp"] - 0.032)}[axis]
            psd = 1e5 * f / (1.0 + ((f - f0) / (0.1 * f0)) ** 2)
            with open(os.path.join(tempfile.gettempdir(), "resonances_%s_%s"
                                   ".csv" % (axis, name)), "w") as out:
                out.write("freq,psd_x,psd_y,psd_z,psd_xyz,accel_per_hz\n")
                out.writelines("%.1f,0,0,0,%.3e,135.0\n" % row
                               for row in zip(f, psd))
            return
        for part in script.split()[1:]:
            k, v = part.split("=")
            if k == "ACCEL":
                self.th.accel = float(v)


class GCmd:
    error = CommandError

    def __init__(self, **params):
        self.params = {k.upper(): str(v) for k, v in params.items()}
        self.msgs = []

    def get(self, name, default=SENT):
        if name in self.params:
            return self.params[name]
        if default is SENT:
            raise CommandError("missing " + name)
        return default

    def get_int(self, name, default=SENT, minval=None, maxval=None):
        v = self.get(name, default)
        return None if v is None else int(v)

    def get_float(self, name, default=SENT, above=None, minval=None,
                  maxval=None):
        v = self.get(name, default)
        return None if v is None else float(v)

    def respond_info(self, msg):
        self.msgs.append(msg)


class Printer:
    command_error = CommandError
    config_error = ConfigError

    def __init__(self, cfgdir):
        self.cfgdir = cfgdir
        self.handlers = {}
        self.th = Toolhead()
        self.motor = Motor(self.th)
        self.print_state = "standby"
        self.objects = {
            "toolhead": self.th,
            "gcode": GCode(self.th),
            "configfile": Obj(get_status=lambda et: {"settings": {
                "input_shaper": {"shaper_type": "mzv",
                                 "shaper_type_x": "2hump_ei",
                                 "shaper_freq_x": 71.6,
                                 "shaper_freq_y": 40.0}}}),
            "webhooks": Obj(register_endpoint=lambda path, cb: None),
            "lis2dw": Chip(self.th),
            "resonance_tester": Obj(accel_chip_names=[("xy", "lis2dw")],
                                    probe_points=[[150.0, 150.0, 10.0]]),
            "motor_control": self.motor,
            "print_stats": Obj(get_status=lambda et: {
                "state": self.print_state}),
            "virtual_sdcard": Obj(is_active=lambda: False),
        }
        self.objects["gcode"].motor = self.motor

    def lookup_object(self, name, default=SENT):
        if name in self.objects:
            return self.objects[name]
        if default is SENT:
            raise ConfigError(name)
        return default

    def get_reactor(self):
        return Reactor()

    def get_start_args(self):
        return {"config_file": os.path.join(self.cfgdir, "printer.cfg")}

    def register_event_handler(self, event, cb):
        self.handlers[event] = cb


class Section:
    def __init__(self, d):
        self.d = d

    def get(self, key, default=None):
        return self.d.get(key, default)

    def getfloat(self, key, default=None, **kw):
        v = self.d.get(key, default)
        return None if v is None else float(v)


class Config(Section):
    error = ConfigError

    def __init__(self, printer):
        Section.__init__(self, {})
        self.printer = printer

    def get_printer(self):
        return self.printer

    def getsection(self, name):
        return Section({"kinematics": "corexy", "max_velocity": 800,
                        "max_accel": 20000})


@pytest.fixture
def setup(tmp_path):
    (tmp_path / "printer.cfg").write_text("[include motor.cfg]\n")
    (tmp_path / "motor.cfg").write_text(
        "[motor_control]\nx_controller_spd_loop_pid_param_kp: 0.032\n")
    printer = Printer(str(tmp_path))
    plugin = k2mt.load_config(Config(printer))
    printer.handlers["klippy:connect"]()

    def suspend(max_accel, max_velocity, gcmd):
        printer.th.accel = max_accel
        return contextlib.nullcontext()
    plugin._suspend_limits = suspend
    return printer, plugin, tmp_path


def test_measure_end_to_end(setup):
    printer, plugin, tmp = setup
    gcmd = GCmd(REPEATS=2, DIRECTION="x,mx")
    plugin.cmd_MOTOR_TUNING_MEASURE(gcmd)
    reports = os.listdir(tmp / "k2_motor_tuning" / "reports")
    assert len(reports) == 2
    rep = json.load(open(plugin.last_report))
    assert len(rep["blocks"]) == 4
    assert all(not b["problems"] for b in rep["blocks"])
    for d in ("x", "mx"):
        s = rep["summary"][d]
        # the windows sit where the fake moved: the measured acceleration
        # matches the commanded one
        assert s["accel_ratio"]["mean"] == pytest.approx(1.0, abs=0.05)
        assert s["settle_um"]["mean"] is not None
    assert plugin.state == "idle"
    assert not os.path.exists(plugin.marker)
    assert printer.objects["gcode"].scripts[-1].endswith(
        "SQUARE_CORNER_VELOCITY=10.000")
    assert "report:" in gcmd.msgs[-1]


def test_sweep_finds_the_electrical_orders(setup):
    printer, plugin, tmp = setup
    printer.th.ripple = {2: 10.0}
    printer.motor.dumped = True
    gcmd = GCmd(MOTOR="x", SPEEDS="12,25,290")
    plugin.cmd_MOTOR_TUNING_SWEEP(gcmd)
    rep = json.load(open(plugin.last_report))
    m = rep["motors"]["x"]
    assert m["direction"] == "mx"
    slow, mid, fast = m["rows"]
    for row in (slow, mid):
        assert not row["problems"]
        assert row["belt"] == pytest.approx(row["speed"] * math.sqrt(2))
        assert row["o2_um"] == pytest.approx(10.0, rel=0.1)
        assert row["o1_um"] < 1.5
    assert "skipped" in fast            # no room for a long enough pass
    assert m["hum"] is not None
    assert m["values"]["spd_kp"] == 0.032
    assert plugin.state == "idle"
    assert "o2 um" in gcmd.msgs[-1]
    with pytest.raises(CommandError, match="SPEEDS"):
        plugin.cmd_MOTOR_TUNING_SWEEP(GCmd(SPEEDS="12,900"))


def test_verify_stock_against_the_values_in_use(setup):
    printer, plugin, tmp = setup
    with pytest.raises(CommandError, match="stock values"):
        plugin.cmd_MOTOR_TUNING_VERIFY(GCmd(MOTOR="x"))  # no stock file yet
    plugin.cmd_MOTOR_TUNING_SET(GCmd(MOTOR="x", PARAM="spd_kp", VALUE=0.05))
    printer.objects["gcode"].run_script_from_command("G28 X Y")
    printer.th.ripple = {2: 10.0 * 0.032 / 0.05}
    gcmd = GCmd(MOTOR="x", SPEEDS="12,25", PAIRS=2)
    plugin.cmd_MOTOR_TUNING_VERIFY(gcmd)
    rep = json.load(open(plugin.last_report))
    m = rep["motors"]["x"]
    assert m["stock"] == {"spd_kp": 0.032} and m["now"] == {"spd_kp": 0.05}
    assert len(m["sweeps"]) == 4 and sorted(m["order"][0]) == ["a", "b"]
    o = m["summary"]["overall"]["motor_um"]
    assert o["a"] == pytest.approx(10.0, rel=0.1)
    assert o["change"] == pytest.approx(0.032 / 0.05 - 1, abs=0.05)
    assert m["summary"]["speeds"][0]["o2_um"]["b"] == pytest.approx(6.4,
                                                                      rel=0.1)
    # the values in use are back, X and Y homed
    assert printer.motor.values["x"]["spd_kp"] == 0.05
    assert "x" in printer.th.status["homed_axes"]
    assert plugin.state == "idle"
    assert "motor vibration" in gcmd.msgs[-1]
    # a failure writes the values in use back
    printer.motor.values["x"]["spd_kp"] = 0.05
    printer.objects["gcode"].homing_fails_at = printer.objects[
        "gcode"].homings + 1
    with pytest.raises(CommandError):
        plugin.cmd_MOTOR_TUNING_VERIFY(GCmd(MOTOR="x", SPEEDS="12", PAIRS=2))
    assert printer.motor.values["x"]["spd_kp"] == 0.05
    printer.objects["gcode"].run_script_from_command("G28 X Y")
    plugin._backup("y", "test")               # stock = in use for motor y
    with pytest.raises(CommandError, match="nothing to compare"):
        plugin.cmd_MOTOR_TUNING_VERIFY(GCmd(MOTOR="y"))


def test_resonance_stock_against_the_values_in_use(setup, monkeypatch):
    printer, plugin, tmp = setup
    monkeypatch.setattr(tempfile, "tempdir", str(tmp))
    gcode = printer.objects["gcode"]
    printer.th.status["homed_axes"] = "xy"
    with pytest.raises(CommandError, match="Z is not homed"):
        plugin.cmd_MOTOR_TUNING_RESONANCE(GCmd())
    printer.th.status["homed_axes"] = "xyz"
    # motors at their stock values: the values in use only
    plugin.cmd_MOTOR_TUNING_RESONANCE(GCmd(PAIRS=1))
    r = json.load(open(plugin.last_report))["resonance"]
    assert r["same"] and r["axes"]["y"]["a"] is None
    assert r["axes"]["y"]["b"]["peak_hz"] == pytest.approx(41.0, abs=1.0)
    assert r["axes"]["y"]["proposal"] is None
    for m in "xy":
        plugin.cmd_MOTOR_TUNING_SET(GCmd(MOTOR=m, PARAM="spd_kp", VALUE=0.05))
    gcode.run_script_from_command("G28 X Y")
    gcode.tested, homings = [], gcode.homings
    gcmd = GCmd()
    plugin.cmd_MOTOR_TUNING_RESONANCE(gcmd)
    rep = json.load(open(plugin.last_report))
    r = rep["resonance"]
    # in use, stock, stock, in use: two switches, X and Y homed after each
    assert [kp for _, kp in gcode.tested] == [0.05] * 2 + [0.032] * 4 + [
        0.05] * 2
    assert gcode.homings == homings + 2
    assert r["stock"]["y"] == {"spd_kp": 0.032} and r["order"] == "baab"
    y = r["axes"]["y"]
    assert y["a"]["peak_hz"] < y["b"]["peak_hz"]
    assert y["b"]["configured"]["left"] > y["a"]["configured"]["left"]
    # the configured type at the frequency that fits the moved resonance
    assert y["proposal"]["type"] == "mzv"
    assert 41.0 < y["proposal"]["freq"] < 47.0
    assert y["proposal"]["left"] < y["b"]["configured"]["left"]
    assert r["axes"]["x"]["proposal"] is None
    assert len(y["runs"]) == 4 and len(y["b"]["spectrum"]["freq"]) > 100
    assert "set shaper_freq_y" in gcmd.msgs[-1]
    assert "keep 2hump_ei 71.6 Hz" in gcmd.msgs[-1]
    assert printer.motor.values["y"]["spd_kp"] == 0.05
    assert plugin.state == "idle"
    assert not [f for f in os.listdir(tmp) if f.startswith("resonances_")]
    # a failure on the stock side writes the values in use back
    gcode.homing_fails_at = gcode.homings + 1
    with pytest.raises(CommandError):
        plugin.cmd_MOTOR_TUNING_RESONANCE(GCmd())
    assert printer.motor.values["x"]["spd_kp"] == 0.05
    assert printer.motor.values["y"]["spd_kp"] == 0.05


@pytest.fixture
def auto(setup, monkeypatch):
    monkeypatch.setattr(tempfile, "tempdir", str(setup[2]))
    monkeypatch.setattr(k2mt, "AUTO_SPEEDS", "12,25")
    monkeypatch.setattr(k2mt, "VERIFY_SPEEDS", "12,25")
    monkeypatch.setattr(k2mt, "VERIFY_PAIRS", 2)
    monkeypatch.setattr(k2mt, "AUTO_HOMINGS", 3)
    setup[0].th.ripple = {2: 10.0}
    return setup


def test_auto_tunes_saves_and_verifies(auto):
    printer, plugin, tmp = auto
    gcmd = GCmd(MOTOR="x")
    plugin.cmd_MOTOR_TUNING_AUTO(gcmd)
    rep = json.load(open(plugin.last_report))
    # the fake answers spd_kp only: both speed loop steps kept, the idle
    # gain follows, the other groups are tried once and not kept
    assert [(s["group"], s["kept"]) for s in rep["steps"]] == [
        ("speed loop", True), ("speed loop", True), ("observers", False),
        ("current loop", False)]
    assert rep["steps"][0]["to"] == {"spd_kp": 0.04,
                                     "zazen_gain_spd_kp": 0.56}
    assert rep["steps"][2]["to"] == {"leso_wp": 6000.0, "leso_ws": 6000.0}
    assert rep["homing"][0]["ok"] == 3 and not rep["homing"][0]["error"]
    saved = {"spd_kp": 0.05, "zazen_gain_spd_kp": 0.45}
    assert rep["saved"]["x"]["values"] == saved
    cfg = (tmp / "motor.cfg").read_text()
    assert "x_controller_spd_loop_pid_param_kp: 0.05" in cfg
    assert "x_zazen_param_zazen_gain_spd_kp: 0.45" in cfg
    m = rep["motors"]["x"]
    assert m["stock"] == {"spd_kp": 0.032, "zazen_gain_spd_kp": 0.7}
    assert m["summary"]["overall"]["motor_um"]["change"] < -0.2
    v = printer.motor.values["x"]
    assert (v["spd_kp"], v["zazen_gain_spd_kp"], v["leso_wp"]) == (
        0.05, 0.45, 4000.0)
    assert "x" in printer.th.status["homed_axes"]
    assert rep["complete"] and plugin.state == "idle"
    assert "kept" in gcmd.msgs[-1] and "motor vibration" in gcmd.msgs[-1]
    # the run ends with the resonance test and the shaper it calls for
    assert rep["resonance"]["axes"]["y"]["proposal"]["type"] == "mzv"
    assert "set shaper_freq_y" in gcmd.msgs[-1]
    # again: nothing left to try, still a homing check and a verification;
    # no resonance test without Z homed
    printer.th.status["homed_axes"] = "xy"
    plugin.cmd_MOTOR_TUNING_AUTO(GCmd(MOTOR="x"))
    rep = json.load(open(plugin.last_report))
    assert rep["resonance"] == {"skipped": "Z is not homed"}
    assert [s["group"] for s in rep["steps"]] == ["observers", "current loop"]
    assert not rep["saved"] and rep["motors"]["x"]["now"]["spd_kp"] == 0.05


def test_auto_steps_back_when_homing_fails(auto):
    printer, plugin, tmp = auto
    real, calls = plugin._homing_check, []

    def check(gcmd, count):
        calls.append(dict(printer.motor.values["x"]))
        if len(calls) == 1:
            return {"count": count, "ok": 1, "error": "No trigger on x"}
        return real(gcmd, count)
    plugin._homing_check = check
    plugin.cmd_MOTOR_TUNING_AUTO(GCmd(MOTOR="x"))
    rep = json.load(open(plugin.last_report))
    assert calls[0]["spd_kp"] == 0.05 and calls[1]["spd_kp"] == 0.04
    assert rep["saved"]["x"]["values"] == {"spd_kp": 0.04,
                                           "zazen_gain_spd_kp": 0.56}
    # a second failure puts the values from before the run back
    plugin._homing_check = lambda gcmd, count: {
        "count": count, "ok": 0, "error": "No trigger on x"}
    with pytest.raises(CommandError, match="homing failed"):
        plugin.cmd_MOTOR_TUNING_AUTO(GCmd(MOTOR="x", FROM_STOCK=1))
    assert printer.motor.values["x"]["spd_kp"] == 0.04
    assert plugin.state == "idle"


def test_homing_check(setup):
    printer, plugin, tmp = setup
    gcmd = GCmd(COUNT=6)
    plugin.cmd_MOTOR_TUNING_HOMING(gcmd)
    rep = json.load(open(plugin.last_report))
    assert (rep["ok"], rep["count"], rep["error"]) == (6, 6, None)
    assert printer.objects["gcode"].homings == 6
    assert "6 of 6" in gcmd.msgs[-1]
    # a failure ends the check and is reported, not raised
    printer.objects["gcode"].homing_fails_at = 9
    gcmd = GCmd(COUNT=6)
    plugin.cmd_MOTOR_TUNING_HOMING(gcmd)
    rep = json.load(open(plugin.last_report))
    assert rep["ok"] == 2 and "No trigger" in rep["error"]
    assert "Do not keep" in gcmd.msgs[-1]
    assert plugin.state == "idle"


def test_limits_stop_where_the_acceleration_falls_short(setup):
    printer, plugin, tmp = setup
    printer.th.accel_cap = 9500.0
    gcmd = GCmd(TEST="accel", START=5000, END=12500, DIRECTION="x",
                ROUNDS=1)
    plugin.cmd_MOTOR_TUNING_LIMITS(gcmd)
    rep = json.load(open(plugin.last_report))
    sm = rep["summary"]
    assert sm["last_pass"] == 10000 and sm["first_fail"] == 12500
    assert sm["recommended"] == 8500
    assert "acceleration" in rep["steps"][-1]["reasons"][0]
    assert rep["complete"]


def test_limits_record_a_motor_fault(setup):
    printer, plugin, tmp = setup
    calls = []

    def status(et):
        calls.append(1)
        if len(calls) > 3:
            return {"motor_ready": True, "faults": {"x": {"error_code": 256}}}
        return {"motor_ready": True, "faults": {}}
    printer.objects["motor_control"] = Obj(get_status=status)
    plugin.motor_control = printer.objects["motor_control"]
    plugin.cmd_MOTOR_TUNING_LIMITS(GCmd(TEST="scv", START=5, END=10,
                                        ROUNDS=1))
    rep = json.load(open(plugin.last_report))
    assert "256" in rep["steps"][-1]["reasons"][0]
    assert plugin.state == "idle"


def test_measure_without_z_homed_keeps_z(setup):
    printer, plugin, tmp = setup
    printer.th.status["homed_axes"] = "xy"
    printer.th.pos[2] = 123.0
    plugin.cmd_MOTOR_TUNING_MEASURE(GCmd(REPEATS=2, DIRECTION="x"))
    assert printer.th.pos[2] == 123.0
    assert not json.load(open(plugin.last_report))["blocks"][0]["problems"]


def test_refusals(setup):
    printer, plugin, tmp = setup
    printer.print_state = "printing"
    with pytest.raises(CommandError, match="print"):
        plugin.cmd_MOTOR_TUNING_MEASURE(GCmd())
    printer.print_state = "standby"
    printer.th.status["homed_axes"] = "xz"
    with pytest.raises(CommandError, match="home"):
        plugin.cmd_MOTOR_TUNING_LIMITS(GCmd(TEST="velocity"))
    printer.th.status["homed_axes"] = "xyz"
    with pytest.raises(CommandError, match="ACCEL"):
        plugin.cmd_MOTOR_TUNING_MEASURE(GCmd(ACCEL=30000))
    with pytest.raises(CommandError, match="not allowed"):
        plugin.cmd_MOTOR_TUNING_MEASURE(GCmd(SPEEDS="50,900"))
    with pytest.raises(CommandError, match="DIRECTION"):
        plugin.cmd_MOTOR_TUNING_MEASURE(GCmd(DIRECTION="z"))
    with pytest.raises(CommandError, match="START"):
        plugin.cmd_MOTOR_TUNING_LIMITS(GCmd(TEST="accel", END=50000))
    assert printer.th.moves == []


def test_status_and_interrupted_run(setup):
    printer, plugin, tmp = setup
    gcmd = GCmd()
    plugin.cmd_MOTOR_TUNING_STATUS(gcmd)
    assert str(tmp / "motor.cfg") in gcmd.msgs[0]
    assert "motor parameter writes: available" in gcmd.msgs[0]
    os.makedirs(tmp / "k2_motor_tuning", exist_ok=True)
    (tmp / "k2_motor_tuning" / "running.json").write_text(json.dumps(
        {"format": 1, "kind": "running", "run": "limits",
         "created": "20261219-1200"}))
    printer.handlers["klippy:connect"]()
    assert "limits run started 20261219-1200" in plugin.interrupted
    assert "RESTORE" not in plugin.interrupted
    assert not os.path.exists(plugin.marker)


def cfg_lines(tmp):
    return [line for line in (tmp / "motor.cfg").read_text().splitlines()
            if line.startswith("x_")]


def test_compare_keeps_a_better_value(setup):
    printer, plugin, tmp = setup
    plugin.cmd_MOTOR_TUNING_COMPARE(GCmd(MOTOR="x", PARAM="spd_kp",
                                         VALUE=0.0352, PAIRS=3))
    rep = json.load(open(plugin.last_report))
    s = rep["summary"]["mx"]
    assert s["settle_um"]["verdict"] == "better", s["settle_um"]
    assert s["hf"]["verdict"] == "at noise floor"     # only noise above 200 Hz
    assert rep["kept"] and len(rep["order"]) == 3
    assert printer.motor.values["x"]["spd_kp"] == 0.0352
    assert printer.th.status["homed_axes"] == "xyz"
    assert cfg_lines(tmp) == ["x_controller_spd_loop_pid_param_kp: 0.0352"]
    data = tmp / "k2_motor_tuning"
    assert (data / "stock-x.json").exists()
    assert len(os.listdir(data / "config-backups")) == 1
    assert len(os.listdir(data / "backups")) == 1


def test_compare_writes_a_worse_value_back(setup):
    printer, plugin, tmp = setup
    plugin.cmd_MOTOR_TUNING_COMPARE(GCmd(MOTOR="x", PARAM="spd_kp",
                                         VALUE=0.0291, PAIRS=3))
    rep = json.load(open(plugin.last_report))
    assert rep["summary"]["mx"]["settle_um"]["verdict"] == "worse"
    assert not rep["kept"]
    assert printer.motor.values["x"]["spd_kp"] == 0.032
    assert printer.motor.writes[-1] == ("x", "spd_kp", 0.032)
    assert cfg_lines(tmp) == ["x_controller_spd_loop_pid_param_kp: 0.032"]
    assert not (tmp / "k2_motor_tuning" / "config-backups").exists()


def test_compare_refusals(setup):
    printer, plugin, tmp = setup
    for args, text in (
            (dict(MOTOR="x", PARAM="spd_kp", VALUE=0.1), "outside"),
            (dict(MOTOR="x", PARAM="spd_kp", VALUE=0.05), "steps"),
            (dict(MOTOR="x", PARAM="leso_z3k", VALUE=0.2), "EXPERIMENTAL"),
            (dict(MOTOR="x", PARAM="cur_kp", VALUE=2.5), "PARAM"),
            (dict(MOTOR="xy", PARAM="spd_kp", VALUE=0.035), "MOTOR")):
        with pytest.raises(CommandError, match=text):
            plugin.cmd_MOTOR_TUNING_COMPARE(GCmd(**args))
    assert printer.motor.writes == [] and printer.th.moves == []


def test_failed_compare_writes_the_start_values_back(setup):
    printer, plugin, tmp = setup
    real, calls = plugin._capture, []

    def capture(plan):
        calls.append(1)
        if len(calls) == 3:
            plugin.stop_requested = True
            plugin._check_stop()
        return real(plan)
    plugin._capture = capture
    with pytest.raises(CommandError, match="stopped"):
        plugin.cmd_MOTOR_TUNING_COMPARE(GCmd(MOTOR="x", PARAM="spd_kp",
                                             VALUE=0.0352, PAIRS=3))
    assert printer.motor.values["x"]["spd_kp"] == 0.032
    assert plugin.state == "idle" and not os.path.exists(plugin.marker)


def test_failed_write_back_keeps_the_first_error(setup):
    printer, plugin, tmp = setup
    real = plugin._capture

    def capture(plan):
        if printer.motor.writes:
            printer.motor.fail = "motor_fault: written, and the motor reports"
            raise CommandError("k2_motor_tuning: motor x reports error code 1")
        return real(plan)
    plugin._capture = capture
    with pytest.raises(CommandError, match="error code 1"):
        plugin.cmd_MOTOR_TUNING_COMPARE(GCmd(MOTOR="x", PARAM="spd_kp",
                                             VALUE=0.0352, PAIRS=3))
    assert "MOTOR_TUNING_RESTORE FROM=boot" in \
        printer.objects["gcode"].msgs[-1]


def test_calibrate_steps_up_while_it_helps(setup):
    printer, plugin, tmp = setup
    plugin.cmd_MOTOR_TUNING_CALIBRATE(GCmd(MOTOR="x", PAIRS=3))
    rep = json.load(open(plugin.last_report))
    kept = [(s["param"], s["to"]) for s in rep["steps"] if s["kept"]]
    key = "controller_spd_loop_pid_param_kp"
    assert kept == [(key, 0.0352), (key, 0.03872), (key, 0.04259)]
    assert "controller_leso_param_z3k" not in {s["param"]
                                              for s in rep["steps"]}
    assert rep["complete"] and rep["best"][key] == 0.04259
    assert printer.motor.values["x"]["spd_kp"] == 0.04259
    assert printer.motor.values["x"]["spd_ki"] == 5.5
    assert cfg_lines(tmp) == ["x_controller_spd_loop_pid_param_kp: 0.04259"]
    prof = json.load(open(tmp / "k2_motor_tuning" / "profile-x.json"))
    assert prof["values"][key] == 0.04259


def test_restore(setup):
    printer, plugin, tmp = setup
    plugin.cmd_MOTOR_TUNING_BACKUP(GCmd(MOTOR="x"))
    printer.motor.values["x"]["spd_kp"] = 0.04    # e.g. a kept candidate
    gcmd = GCmd(MOTOR="x")
    plugin.cmd_MOTOR_TUNING_RESTORE(gcmd)
    assert printer.motor.writes == [("x", "spd_kp", 0.032)]
    assert "G28 X Y" in gcmd.msgs[0]
    assert len(os.listdir(tmp / "k2_motor_tuning" / "config-backups")) == 1
    assert "x_controller_leso_param_z3k: 0" in cfg_lines(tmp)
    plugin.cmd_MOTOR_TUNING_RESTORE(GCmd(FROM="boot"))
    assert printer.motor.restores == [("x", "y")]
    with pytest.raises(CommandError, match="FROM"):
        plugin.cmd_MOTOR_TUNING_RESTORE(GCmd(MOTOR="y", FROM="nothing.json"))


def test_without_the_parameter_api(setup):
    printer, plugin, tmp = setup
    plugin.motor_control = Obj(get_status=lambda et: printer.motor.status)
    gcmd = GCmd()
    plugin.cmd_MOTOR_TUNING_STATUS(gcmd)
    assert "no motor parameter API" in gcmd.msgs[0]
    with pytest.raises(CommandError, match="no motor parameter API"):
        plugin.cmd_MOTOR_TUNING_COMPARE(GCmd(MOTOR="x", PARAM="spd_kp",
                                             VALUE=0.0352))


def test_set_by_hand(setup):
    printer, plugin, tmp = setup
    gcmd = GCmd(MOTOR="x", PARAM="spd_ki", VALUE=6, SAVE=1)
    plugin.cmd_MOTOR_TUNING_SET(gcmd)
    assert printer.motor.values["x"]["spd_ki"] == 6.0
    assert printer.motor.values["y"]["spd_ki"] == 5.5
    assert "x_controller_spd_loop_pid_param_ki: 6" in cfg_lines(tmp)
    assert "G28 X Y" in gcmd.msgs[0]
    assert (tmp / "k2_motor_tuning" / "stock-x.json").exists()
    gcmd = GCmd(MOTOR="xy", PARAM="pos_kp", VALUE=280)
    plugin.cmd_MOTOR_TUNING_SET(gcmd)
    assert printer.motor.values["y"]["pos_kp"] == 280.0
    assert "not saved" in gcmd.msgs[0]
    assert not [line for line in cfg_lines(tmp) if "pos_loop" in line]
    with pytest.raises(CommandError, match="no parameter"):
        plugin.cmd_MOTOR_TUNING_SET(GCmd(MOTOR="x", PARAM="nothing",
                                         VALUE=1, SAVE=1))
    printer.motor.unverified = True
    with pytest.raises(CommandError, match="read back differs"):
        plugin.cmd_MOTOR_TUNING_SET(GCmd(MOTOR="y", PARAM="spd_ki", VALUE=7))
    assert plugin.progress is None
