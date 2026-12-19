# The plugin's commands against a fake Kalico: a toolhead that times its
# moves as trapezoids and an accelerometer that reports the commanded
# acceleration of those moves. Checks the command flow, the guards and that
# the analysis windows line up with the moves (accel_ratio close to 1).
import contextlib
import json
import math
import os

import numpy as np
import pytest

import k2_motor_tuning as k2mt
import synth

SENT = object()


class CommandError(Exception):
    pass


class ConfigError(Exception):
    pass


class Reactor:
    def monotonic(self):
        return 100.0


class Toolhead:
    def __init__(self):
        self.pos = [10.0, 10.0, 5.0, 0.0]
        self.print_time = 1.0
        self.accel = 4000.0
        self.accel_cap = None        # a motor that cannot deliver more
        self.moves = []
        self.status = {"homed_axes": "xyz",
                       "axis_minimum": [-13.0, -6.5, -10.0, 0.0],
                       "axis_maximum": [302.0, 301.0, 303.0, 0.0],
                       "square_corner_velocity": 10.0}

    def get_status(self, eventtime):
        return dict(self.status)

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
                               a * scale))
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
        for t0, u, t_acc, cruise, a in self.th.moves:
            prof = synth.commanded(t - t0, t_acc, cruise, t_acc, a)
            acc += np.outer(prof, u)
        rng = np.random.default_rng(3)
        acc += 30.0 * rng.standard_normal(acc.shape)
        return [(ti, x, y, synth.G) for ti, (x, y) in zip(t, acc)]


class Chip:
    def __init__(self, th):
        self.th = th

    def start_internal_client(self):
        return Client(self.th)


class Obj:
    def __init__(self, **kw):
        self.__dict__.update(kw)


class GCode:
    def __init__(self, th):
        self.th, self.commands, self.scripts, self.msgs = th, {}, [], []

    def register_command(self, name, func, desc=None):
        self.commands[name] = func

    def respond_info(self, msg):
        self.msgs.append(msg)

    def run_script_from_command(self, script):
        self.scripts.append(script)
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
        self.motor_status = {"motor_ready": True, "faults": {},
                             "temperatures": {}}
        self.print_state = "standby"
        self.objects = {
            "toolhead": self.th,
            "gcode": GCode(self.th),
            "webhooks": Obj(register_endpoint=lambda path, cb: None),
            "lis2dw": Chip(self.th),
            "resonance_tester": Obj(accel_chip_names=[("xy", "lis2dw")],
                                    probe_points=[[150.0, 150.0, 10.0]]),
            "motor_control": Obj(get_status=lambda et: self.motor_status),
            "print_stats": Obj(get_status=lambda et: {
                "state": self.print_state}),
            "virtual_sdcard": Obj(is_active=lambda: False),
        }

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
    (tmp_path / "motor.cfg").write_text("[motor_control]\nswitch: 1\n")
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


def test_refusals(setup):
    printer, plugin, tmp = setup
    printer.print_state = "printing"
    with pytest.raises(CommandError, match="print"):
        plugin.cmd_MOTOR_TUNING_MEASURE(GCmd())
    printer.print_state = "standby"
    printer.th.status["homed_axes"] = "xy"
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
    assert "waiting for Kalico's parameter API" in gcmd.msgs[0]
    os.makedirs(tmp / "k2_motor_tuning", exist_ok=True)
    (tmp / "k2_motor_tuning" / "running.json").write_text(json.dumps(
        {"format": 1, "kind": "running", "run": "limits",
         "created": "20261219-1200"}))
    printer.handlers["klippy:connect"]()
    assert "limits run started 20261219-1200" in plugin.interrupted
    assert not os.path.exists(plugin.marker)
