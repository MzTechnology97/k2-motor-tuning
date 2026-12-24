# K2 motor tuning: accelerometer measurements of the closed-loop X/Y motors
# of the Creality K2 Pro, as a Kalico plugin. See docs/DESIGN.md.
#
# Motor parameters are read and written only through Kalico's motor
# parameter API (params.py).
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import contextlib
import logging
import os
import random
import tempfile

import numpy as np

from . import (analysis, bounds, guards, limits, params, report, resonance,
               stats, store, strokes)

TRAVEL_SPEED = 150.0
Z_SPEED = 10.0
STILL_TIME = 1.0
PRE_DWELL = 0.5
SECTION = "motor_control"
ALL_DIRECTIONS = ("x", "y", "mx", "my")
TUNE_SPEEDS = (50.0, 150.0, 300.0)
TUNE_ACCEL = 10000.0
WRITE_RUNS = ("compare", "calibrate", "verify", "auto", "resonance")
# constant-speed passes: path speeds on the motor's own diagonal. Chosen so
# that the electrical orders cross the frame resonance and the full step
# line stays in the accelerometer's range.
SWEEP_SPEEDS = "8,10,12,15,20,25,30,40,60,80,100,150,200"
PASS_ACCEL = 5000.0
PASS_CRUISE = 4.0     # s, the longest stretch at constant speed
PASS_TRIM = 0.2       # s left out after the ramp up and before the ramp down
IDLE_DWELL = 1.5      # s; the controller drops to its idle gains 1 s after
                      # the last step
# verification: stock values against the values in use, in sweeps taken in
# turns (sweeps hours apart differ by up to 30 % on one line)
VERIFY_SPEEDS = "8,10,12,15,20,25,30,40,60,100,150"
VERIFY_PAIRS = 3
# automatic tuning: the parameters that cut the motors' vibration on the
# reference printer (docs/FINDINGS.md), in the order they are tried, each
# with the values tried in turn above the one in use. The tops are the
# values proven there; spd_kp 0.06 broke homing.
AUTO_STEPS = (("speed loop", ("spd_kp",), (0.04, 0.05)),
              ("observers", ("leso_wp", "leso_ws"), (6000.0,)),
              ("current loop", ("cur_kp",), (3.25,)))
IDLE_GAIN = "zazen_gain_spd_kp"   # follows spd_kp: the gain at rest stays
AUTO_SPEEDS = "12,15,30,60,100"
AUTO_PAIRS = 2
AUTO_HOMINGS = 20
HOMING_SPEED = 600.0  # mm/s of the moves between two homings
HOMING_IDLE = 3.0     # s at rest before every second homing
# resonance: Kalico's own test on X and Y, stock values and values in use in
# turns; about four minutes per turn
RESONANCE_PAIRS = 2
RESONANCE_NAME = "k2mt"
# the parameters today's findings single out, as the API names them
SHOWN_VALUES = ("spd_kp", "spd_ki", "pos_kp", "leso_wp", "leso_ws", "cur_kp",
                "zazen_gain_spd_kp")


class K2MotorTuning:
    def __init__(self, config):
        self.printer = printer = config.get_printer()
        self.reactor = printer.get_reactor()
        self.gcode = printer.lookup_object("gcode")
        self.z_height = config.getfloat("z_height", 20.0, minval=5.0)
        self.margin = config.getfloat("margin", 10.0, minval=5.0)
        self.motor_config_file = config.get("motor_config_file", None)
        pcfg = config.getsection("printer")
        if pcfg.get("kinematics") != "corexy":
            raise config.error("k2_motor_tuning: needs corexy kinematics")
        self.cfg_max_velocity = pcfg.getfloat("max_velocity")
        self.cfg_max_accel = pcfg.getfloat("max_accel")
        self.main_cfg = printer.get_start_args()["config_file"]
        self.data_dir = os.path.join(os.path.dirname(self.main_cfg),
                                     "k2_motor_tuning")
        self.marker = os.path.join(self.data_dir, "running.json")
        self.state = "idle"
        self.progress = None
        self.stop_requested = False
        self.last_report = None
        self.interrupted = None
        self.motor_control = self.chip = self.chip_name = self.center = None
        printer.register_event_handler("klippy:connect", self._connect)
        printer.register_event_handler("klippy:ready", self._ready)
        for name, desc in (
                ("MOTOR_TUNING_STATUS", "Show the motor tuning state"),
                ("MOTOR_TUNING_MEASURE",
                 "Measure the motors' accelerometer signature and its "
                 "repeatability"),
                ("MOTOR_TUNING_SWEEP",
                 "Measure each motor's vibration at its electrical orders "
                 "over a range of speeds"),
                ("MOTOR_TUNING_HOMING",
                 "COUNT=: home X and Y repeatedly, after fast moves and "
                 "after rest"),
                ("MOTOR_TUNING_LIMITS",
                 "TEST=velocity|accel|scv: step a limit up until a check "
                 "fails"),
                ("MOTOR_TUNING_BACKUP", "Save the motors' parameters"),
                ("MOTOR_TUNING_SET",
                 "MOTOR= PARAM= VALUE= [SAVE=1]: write one parameter by hand"),
                ("MOTOR_TUNING_RESTORE",
                 "FROM=stock|boot|<backup file>: write saved parameters "
                 "back"),
                ("MOTOR_TUNING_COMPARE",
                 "MOTOR= PARAM= VALUE=: A/B pairs, keep the value if better"),
                ("MOTOR_TUNING_CALIBRATE",
                 "MOTOR=: tune the parameters one step at a time"),
                ("MOTOR_TUNING_VERIFY",
                 "[MOTOR=x|y|xy] [PAIRS=3]: the stock values against the "
                 "values in use, speed sweeps in random pairs"),
                ("MOTOR_TUNING_AUTO",
                 "[MOTOR=x|y|xy] [FROM_STOCK=1]: tune, check homing, save "
                 "and verify in one run"),
                ("MOTOR_TUNING_RESONANCE",
                 "[PAIRS=2]: Kalico's resonance test on X and Y with the "
                 "stock values and the values in use, and what it means "
                 "for input shaping")):
            self.gcode.register_command(name, getattr(self, "cmd_" + name),
                                        desc=desc)
        printer.lookup_object("webhooks").register_endpoint(
            "k2_motor_tuning/stop", self._web_stop)

    # -- start-up ---------------------------------------------------------
    def _connect(self):
        try:
            self.motor_control = self.printer.lookup_object(SECTION)
            rt = self.printer.lookup_object("resonance_tester")
        except self.printer.config_error:
            raise self.printer.config_error(
                "k2_motor_tuning needs [motor_control] and "
                "[resonance_tester]")
        self.chip_name = rt.accel_chip_names[0][1]
        self.chip = self.printer.lookup_object(self.chip_name)
        self.center = tuple(rt.probe_points[0][:2])
        if os.path.exists(self.marker):
            try:
                run = store.read_json(self.marker, "running")
                self.interrupted = ("the %s run started %s did not finish"
                                    % (run["run"], run["created"]))
                if run["run"] in WRITE_RUNS:
                    self.interrupted += (
                        "; motor values it wrote may still be in RAM: "
                        "MOTOR_TUNING_RESTORE FROM=boot puts the "
                        "[motor_control] values back")
            except (OSError, ValueError, KeyError) as e:
                self.interrupted = "unreadable run marker (%s)" % e
            os.remove(self.marker)
            logging.warning("k2_motor_tuning: %s", self.interrupted)

    def _ready(self):
        if self.interrupted:
            self.gcode.respond_info("k2_motor_tuning: %s" % self.interrupted)

    def get_status(self, eventtime):
        return {"state": self.state, "stop_requested": self.stop_requested,
                "progress": self.progress, "last_report": self.last_report,
                "interrupted": self.interrupted}

    def _progress(self, gcmd, text, done=None, total=None):
        """What the run is doing now: in the status for the web page, and
        on the console."""
        self.progress = {"text": text, "done": done, "total": total}
        gcmd.respond_info(text)

    def _web_stop(self, web_request):
        if self.state != "idle":
            self.stop_requested = True
        web_request.send({"state": self.state,
                          "stop_requested": self.stop_requested})

    # -- guards -----------------------------------------------------------
    def _error(self, msg):
        return self.printer.command_error("k2_motor_tuning: " + msg)

    def _check_ready(self, homed=True):
        et = self.reactor.monotonic()
        ps = self.printer.lookup_object("print_stats", None)
        sd = self.printer.lookup_object("virtual_sdcard", None)
        th = self.printer.lookup_object("toolhead")
        reason = guards.busy_reason(
            ps.get_status(et)["state"] if ps is not None else None,
            bool(sd is not None and sd.is_active()),
            th.get_status(et)["homed_axes"] if homed else None,
            self.motor_control.get_status(et))
        if self.state != "idle":
            reason = "a %s run is active" % self.state
        if reason:
            raise self._error(reason)

    def _check_stop(self):
        if self.stop_requested:
            raise self._error("stopped on request")
        problem = guards.motor_problem(
            self.motor_control.get_status(self.reactor.monotonic()))
        if problem:
            raise self._error(problem)

    # -- moving and recording ---------------------------------------------
    def _suspend_limits(self, max_accel, max_velocity, gcmd):
        # Kalico's own: input shaper off, minimum_cruise_ratio 0, the given
        # limits; everything restored afterwards
        from ...extras.resonance_tester import suspend_limits
        return suspend_limits(self.printer, max_accel, max_velocity, False,
                              gcmd)

    def _go_start(self):
        th = self.printer.lookup_object("toolhead")
        # with Z not homed, Z never moves: the strokes run where it is
        if "z" in th.get_status(self.reactor.monotonic())["homed_axes"]:
            th.manual_move([None, None, self.z_height], Z_SPEED)
        th.manual_move(list(self.center), TRAVEL_SPEED)

    def _home_xy(self):
        # a parameter write un-homes X and Y; home with the printer's own
        # acceleration, not the test's
        run = self.gcode.run_script_from_command
        run("SET_VELOCITY_LIMIT ACCEL=%.1f" % self._accel[0])
        run("G28 X Y")
        run("SET_VELOCITY_LIMIT ACCEL=%.1f" % self._accel[1])
        self._go_start()

    @contextlib.contextmanager
    def _run(self, kind, gcmd, max_accel, max_velocity):
        th = self.printer.lookup_object("toolhead")
        st = th.get_status(self.reactor.monotonic())
        old_scv = st["square_corner_velocity"]
        self._accel = (st["max_accel"], max_accel)
        self.state, self.stop_requested = kind, False
        store.write_json(self.marker, {"format": store.FORMAT,
                                       "kind": "running", "run": kind,
                                       "created": store.stamp()})
        try:
            with self._suspend_limits(max_accel,
                                      max(max_velocity, TRAVEL_SPEED), gcmd):
                self._go_start()
                yield
        finally:
            self.gcode.run_script_from_command(
                "SET_VELOCITY_LIMIT SQUARE_CORNER_VELOCITY=%.3f" % old_scv)
            self.state, self.stop_requested = "idle", False
            self.progress = None
            if os.path.exists(self.marker):
                os.remove(self.marker)

    def _capture(self, plan):
        """One second at standstill, then the strokes of plan, recorded in
        one go. -> (samples, (still start, still end), [(stroke, t0)])"""
        th = self.printer.lookup_object("toolhead")
        client = self.chip.start_internal_client()
        timed = []
        try:
            th.dwell(PRE_DWELL)
            t_still = th.get_last_move_time()
            th.dwell(STILL_TIME)
            for st in plan:
                self._check_stop()
                pos = th.get_position()
                if max(abs(pos[0] - st["start"][0]),
                       abs(pos[1] - st["start"][1])) > 1e-3:
                    th.manual_move(list(st["start"]), TRAVEL_SPEED)
                    th.dwell(PRE_DWELL)
                t0 = th.get_last_move_time()
                for end, speed in st["segments"]:
                    th.manual_move(list(end), speed)
                th.dwell(strokes.POST_DWELL)
                timed.append((st, t0))
        finally:
            client.finish_measurements()
        data = np.array(client.get_samples(), dtype=float).reshape(-1, 4)
        if not len(data):
            raise self._error("accelerometer '%s' measured no data"
                              % self.chip_name)
        return data, (t_still, t_still + STILL_TIME), timed

    def _analyse(self, data, still, timed):
        """Metrics of one block. Strokes with bad samples are dropped."""
        block = {"floor": analysis.noise_floor(analysis.cut(data, *still)),
                 "problems": [], "strokes": []}
        usable = []
        for st, t0 in timed:
            t1 = t0 + strokes.duration(st) + strokes.POST_DWELL - 0.05
            probs = analysis.check_samples(
                analysis.cut(data, t0 - 0.1, t1 + 0.1), t0, t1)
            m = None if probs else analysis.stroke_metrics(data, st, t0)
            block["strokes"].append({"speed": st["speed"],
                                     "sign": st["sign"], "t0": t0,
                                     "metrics": m, "problems": probs})
            if m is not None:
                usable.append(m)
        if len(usable) * 3 < len(timed) * 2:
            block["problems"].append(
                "only %d of %d strokes usable: %s"
                % (len(usable), len(timed), "; ".join(sorted(
                    {p for s in block["strokes"] for p in s["problems"]}))))
        block["metrics"] = analysis.combine(usable)
        return block

    def _xy_limits(self):
        st = self.printer.lookup_object("toolhead").get_status(
            self.reactor.monotonic())
        return st["axis_minimum"][:2], st["axis_maximum"][:2]

    def _directions(self, gcmd):
        dirs = [d.strip().lower() for d in gcmd.get(
            "DIRECTION", ",".join(ALL_DIRECTIONS)).split(",") if d.strip()]
        bad = [d for d in dirs if d not in strokes.DIRECTIONS]
        if bad or not dirs:
            raise gcmd.error("DIRECTION: use some of %s"
                             % ",".join(ALL_DIRECTIONS))
        return dirs

    # -- commands ---------------------------------------------------------
    def _motor_config_path(self):
        if self.motor_config_file:
            return os.path.join(os.path.dirname(self.main_cfg),
                                os.path.expanduser(self.motor_config_file))
        found = sorted(set(store.find_section_files(self.main_cfg, SECTION)))
        if len(found) != 1:
            raise self._error("[%s] found in %d files; set "
                              "motor_config_file:" % (SECTION, len(found)))
        return found[0]

    def cmd_MOTOR_TUNING_STATUS(self, gcmd):
        lines = ["k2_motor_tuning: %s" % self.state]
        if self.interrupted:
            lines.append("last start: %s" % self.interrupted)
        try:
            lines.append("[%s] is in %s" % (SECTION,
                                            self._motor_config_path()))
        except self.printer.command_error as e:
            lines.append(str(e))
        for motor in ("x", "y"):
            path = os.path.join(self.data_dir, "stock-%s.json" % motor)
            lines.append("stock backup motor %s: %s" % (
                motor, path if os.path.exists(path) else "none"))
            path = os.path.join(self.data_dir, "profile-%s.json" % motor)
            lines.append("profile motor %s: %s" % (
                motor, path if os.path.exists(path) else "none"))
        lines.append("motor parameter writes: %s" % (params.problem(
            self.motor_control, self.reactor.monotonic()) or "available"))
        lines.append("accelerometer: %s, centre %.1f, %.1f" % (
            (self.chip_name,) + tuple(self.center)))
        if self.last_report:
            lines.append("last report: %s" % self.last_report)
        gcmd.respond_info("\n".join(lines))

    def cmd_MOTOR_TUNING_MEASURE(self, gcmd):
        self._check_ready()
        dirs = self._directions(gcmd)
        try:
            speeds = [float(v) for v in
                      gcmd.get("SPEEDS", "50,150,300").split(",")]
        except ValueError:
            raise gcmd.error("SPEEDS: comma separated mm/s values")
        accel = gcmd.get_float("ACCEL", 10000.0, above=0.0)
        repeats = gcmd.get_int("REPEATS", 3, minval=2, maxval=10)
        if accel > self.cfg_max_accel:
            raise gcmd.error("ACCEL above the printer's max_accel %g"
                             % self.cfg_max_accel)
        for d in dirs:
            for v in speeds:
                if not 0 < v <= self.cfg_max_velocity or \
                        strokes.motor_speed(d, v) > strokes.MOTOR_SPEED_CAP:
                    raise gcmd.error("speed %g mm/s not allowed on %s" % (v, d))
        lo, hi = self._xy_limits()
        plans = {}
        for d in dirs:
            plans[d] = strokes.plan_block(d, speeds, accel, self.center, lo,
                                          hi, self.margin)
            if not plans[d][0]:
                raise gcmd.error("no stroke fits on %s: %s" % (
                    d, "; ".join(s["reason"] for s in plans[d][1])))
        result = {"format": store.FORMAT, "kind": "measure",
                  "created": store.stamp(),
                  "settings": {"speeds": speeds, "accel": accel,
                               "repeats": repeats, "directions": dirs,
                               "center": self.center, "z": self.z_height,
                               "chip": self.chip_name},
                  "blocks": []}
        with self._run("measure", gcmd, accel, max(speeds)):
            for rep in range(repeats):
                for d in dirs:
                    self._progress(gcmd, "measuring %s, repeat %d of %d"
                                   % (d, rep + 1, repeats),
                                   len(result["blocks"]),
                                   repeats * len(dirs))
                    block = self._analyse(*self._capture(plans[d][0]))
                    block.update(direction=d, repeat=rep + 1,
                                 skipped=plans[d][1])
                    result["blocks"].append(block)
        result["summary"] = measure_summary(result["blocks"], dirs)
        path, _ = report.write(self.data_dir, result)
        self.last_report = path
        gcmd.respond_info(report.measure_text(result) + "report: %s" % path)

    # -- constant-speed passes --------------------------------------------
    def _pass(self, direction, speed):
        """A pass forward and one back at constant speed. -> the mean of
        their metrics, or why there are none."""
        lo, hi = self._xy_limits()
        plan, skipped = strokes.plan_block(
            direction, [speed], PASS_ACCEL, self.center, lo, hi, self.margin,
            want_cruise=PASS_CRUISE, min_cruise=1.0 + 2 * PASS_TRIM)
        row = {"speed": speed,
               "belt": strokes.motor_speed(direction, speed), "problems": []}
        if not plan:
            return dict(row, skipped=skipped[0]["reason"])
        data, _, timed = self._capture(plan)
        per = []
        for st, t0 in timed:
            a = t0 + st["t_acc"] + PASS_TRIM
            b = t0 + st["t_acc"] + st["t_cruise"] - PASS_TRIM
            probs = analysis.check_samples(
                analysis.cut(data, a - 0.1, b + 0.1), a, b)
            if probs:
                row["problems"] += probs
            else:
                per.append(analysis.pass_metrics(analysis.cut(data, a, b),
                                                 row["belt"]))
        for k in ("o1_um", "o2_um", "o4_um", "vib_um", "noise"):
            vals = [m[k] for m in per if m[k] is not None]
            row[k] = sum(vals) / len(vals) if vals else None
        return row

    def _hum(self):
        """Acceleration in the hum band at standstill, idle gains active."""
        self.printer.lookup_object("toolhead").dwell(IDLE_DWELL)
        data, still, _ = self._capture([])
        return analysis.band_rms(analysis.cut(data, *still),
                                 analysis.HUM_BAND, False)

    def _speeds(self, gcmd, default):
        try:
            speeds = [float(v) for v in gcmd.get("SPEEDS", default).split(",")]
        except ValueError:
            raise gcmd.error("SPEEDS: comma separated mm/s values")
        if not speeds or min(speeds) <= 0 or max(speeds) > 300:
            raise gcmd.error("SPEEDS: between 0 and 300 mm/s")
        return speeds

    def _sweep(self, gcmd, motor, speeds, label, done, total):
        """One pass per speed on the motor's own diagonal, then the hum at
        standstill. -> {"rows", "hum"}"""
        d = strokes.MOTOR_DIRECTION[motor]
        rows = []
        for j, v in enumerate(speeds):
            self._check_stop()
            self._progress(gcmd, "motor %s%s at %g mm/s" % (motor, label, v),
                           done + j, total)
            rows.append(self._pass(d, v))
        return {"rows": rows, "hum": self._hum()}

    def _shown_values(self, motor):
        ax = ((self.motor_control.get_status(self.reactor.monotonic())
               .get("params") or {}).get("axes") or {}).get(motor) or {}
        values = ax.get("values") or {}
        return {n: values[n] for n in SHOWN_VALUES
                if values.get(n) is not None}

    def cmd_MOTOR_TUNING_SWEEP(self, gcmd):
        self._check_ready()
        motors = self._motors(gcmd)
        speeds = self._speeds(gcmd, SWEEP_SPEEDS)
        result = {"format": store.FORMAT, "kind": "sweep",
                  "created": store.stamp(),
                  "settings": {"speeds": speeds, "accel": PASS_ACCEL,
                               "center": self.center, "chip": self.chip_name},
                  "motors": {}}
        with self._run("sweep", gcmd, PASS_ACCEL, max(speeds)):
            for i, motor in enumerate(motors):
                sw = self._sweep(gcmd, motor, speeds, "", i * len(speeds),
                                 len(motors) * len(speeds))
                result["motors"][motor] = dict(
                    sw, direction=strokes.MOTOR_DIRECTION[motor],
                    values=self._shown_values(motor))
        path, _ = report.write(self.data_dir, result)
        self.last_report = path
        gcmd.respond_info(report.sweep_text(result) + "report: %s" % path)

    # -- homing reliability -----------------------------------------------
    def _homing_check(self, gcmd, count):
        """Home X and Y count times: every homing follows fast moves, every
        second one also a rest in which the controllers drop to their idle
        gains. Stops at the first homing that fails. -> {count, ok, error}"""
        th = self.printer.lookup_object("toolhead")
        cx, cy = self.center
        speed = min(HOMING_SPEED, self.cfg_max_velocity)
        ok, error = 0, None
        for i in range(count):
            self._check_stop()
            self._progress(gcmd, "homing %d of %d" % (i + 1, count), i, count)
            try:
                self.gcode.run_script_from_command("G28 X Y")
            except self.printer.command_error as e:
                error = str(e)
                break
            ok += 1
            for dx in (-110.0, 110.0, 0.0):
                th.manual_move([cx + dx, cy + dx, None], speed)
            if i % 2:
                th.dwell(HOMING_IDLE)
            th.wait_moves()
        return {"count": count, "ok": ok, "error": error}

    def cmd_MOTOR_TUNING_HOMING(self, gcmd):
        self._check_ready()
        count = gcmd.get_int("COUNT", 20, minval=1, maxval=100)
        th = self.printer.lookup_object("toolhead")
        accel = th.get_status(self.reactor.monotonic())["max_accel"]
        result = {"format": store.FORMAT, "kind": "homing",
                  "created": store.stamp(),
                  "values": {m: self._shown_values(m) for m in ("x", "y")}}
        with self._run("homing", gcmd, accel, HOMING_SPEED):
            result.update(self._homing_check(gcmd, count))
        path, _ = report.write(self.data_dir, result)
        self.last_report = path
        gcmd.respond_info(report.homing_text(result) + "report: %s" % path)

    def _limit_plans(self, test, value, dirs, rounds):
        lo, hi = self._xy_limits()
        if test == "scv":
            plan, skipped = strokes.plan_corner(
                limits.SCV_TEST_SPEED, self.cfg_max_accel, value,
                self.center, lo, hi, self.margin)
            return {"corner": (plan * rounds, skipped)}
        v, a = ((value, self.cfg_max_accel) if test == "velocity"
                else (limits.ACCEL_TEST_SPEED, value))
        out = {}
        for d in dirs:
            if strokes.motor_speed(d, v) > strokes.MOTOR_SPEED_CAP:
                out[d] = ([], [{"direction": d, "speed": v,
                                "reason": "motor speed cap %g mm/s"
                                % strokes.MOTOR_SPEED_CAP}])
            else:
                out[d] = strokes.plan_block(d, [v] * rounds, a, self.center,
                                            lo, hi, self.margin,
                                            want_cruise=0.2, min_cruise=0.05)
        return out

    def cmd_MOTOR_TUNING_LIMITS(self, gcmd):
        self._check_ready()
        test = gcmd.get("TEST").lower()
        if test not in limits.TESTS:
            raise gcmd.error("TEST: one of %s" % ", ".join(limits.TESTS))
        try:
            values = limits.step_values(
                test, gcmd.get_float("START", None, above=0.0),
                gcmd.get_float("END", None, above=0.0))
        except ValueError as e:
            raise gcmd.error(str(e))
        rounds = gcmd.get_int("ROUNDS", 3, minval=1, maxval=5)
        dirs = self._directions(gcmd)
        if test == "velocity":
            max_v, max_a = values[-1], self.cfg_max_accel
        elif test == "accel":
            max_v, max_a = limits.ACCEL_TEST_SPEED, values[-1]
        else:
            max_v, max_a = limits.SCV_TEST_SPEED, self.cfg_max_accel
        result = {"format": store.FORMAT, "kind": "limits", "test": test,
                  "created": store.stamp(), "complete": False,
                  "settings": {"values": values, "rounds": rounds,
                               "directions": dirs, "center": self.center,
                               "z": self.z_height, "chip": self.chip_name},
                  "steps": []}
        first = None
        with self._run("limits", gcmd, max_a, max_v):
            for value in values:
                self._progress(gcmd, "%s %g" % (test, value),
                               len(result["steps"]), len(values))
                if test == "accel":
                    self.gcode.run_script_from_command(
                        "SET_VELOCITY_LIMIT ACCEL=%.1f" % value)
                elif test == "scv":
                    self.gcode.run_script_from_command(
                        "SET_VELOCITY_LIMIT SQUARE_CORNER_VELOCITY=%.3f"
                        % value)
                step = {}
                try:
                    for d, (plan, skipped) in self._limit_plans(
                            test, value, dirs, rounds).items():
                        res = {"skipped": skipped, "problems": [],
                               "metrics": {}}
                        if plan:
                            res.update(self._analyse(*self._capture(plan)))
                        step[d] = res
                    reasons = limits.check_step(step, first,
                                                guards.motor_problem(
                                                    self.motor_control
                                                    .get_status(
                                                        self.reactor
                                                        .monotonic())))
                    if not any(r["metrics"] for r in step.values()):
                        reasons.append("no stroke fits at this step")
                except self.printer.command_error as e:
                    reasons = [str(e)]
                result["steps"].append({"value": value, "reasons": reasons,
                                        "step": step})
                result["summary"] = limits.summarize(test, result["steps"])
                path, _ = report.write(self.data_dir, result)
                self.last_report = path
                gcmd.respond_info("%s %g: %s" % (test, value,
                                                 "; ".join(reasons) or "pass"))
                if reasons:
                    break
                if first is None:
                    first = step
        result["complete"] = True
        path, _ = report.write(self.data_dir, result)
        gcmd.respond_info(report.limits_text(result) + "report: %s" % path)

    # -- motor parameters (through params.py only) -------------------------
    def _api(self, func, *args):
        try:
            return func(*args)
        except self.printer.command_error:
            raise
        except Exception as e:     # the API's MotorParamError and refusals
            raise self._error("motor parameters: %s" % e)

    def _require_api(self):
        problem = params.problem(self.motor_control, self.reactor.monotonic())
        if problem:
            raise self._error(problem)

    def _motors(self, gcmd, single=False):
        allowed = ("x", "y") if single else ("x", "y", "xy")
        motors = (gcmd.get("MOTOR") if single
                  else gcmd.get("MOTOR", "xy")).strip().lower()
        if motors not in allowed:
            raise gcmd.error("MOTOR: one of %s" % ", ".join(allowed))
        return tuple(motors)

    def _backup(self, motor, note):
        """Read every parameter of a motor and save it: as the stock file
        the first time, as a dated backup always. -> tunable values"""
        snap = self._api(params.read, self.motor_control, motor,
                         self.reactor.monotonic())
        stock = os.path.join(self.data_dir, "stock-%s.json" % motor)
        if not os.path.exists(stock):
            store.save_stock(self.data_dir, motor, snap, note)
        store.save_backup(self.data_dir, motor, snap, note)
        return snap

    def _set_values(self, motor, target, current, start):
        """Write the values of target that differ from current, after
        checking all of them. -> True if anything was written."""
        todo = [k for k in bounds.ORDER
                if k in target and not bounds.same(target[k], current[k])]
        try:
            for k in todo:
                bounds.check_write(motor, k, target[k],
                                   start.get(k) if start else None, True)
        except bounds.BoundsError as e:
            raise self._error(str(e))
        for k in todo:
            current[k] = self._api(params.write, self.motor_control, motor,
                                   k, target[k])
        return bool(todo)

    def _write_back(self, motor, target, current, start, failed=False):
        if not failed:
            if self._set_values(motor, target, current, start):
                self._home_xy()
            return
        try:                       # keep the original error
            self._set_values(motor, target, current, start)
        except Exception as e:
            logging.exception("k2_motor_tuning: write back failed")
            self.gcode.respond_info(
                "k2_motor_tuning: could not write motor %s back (%s); run "
                "MOTOR_TUNING_RESTORE FROM=boot" % (motor, e))

    def _persist(self, motor, values):
        """Kept values into the file holding [motor_control], after a dated
        copy of it. -> the copy's path"""
        return store.update_config(
            self._motor_config_path(), SECTION,
            {bounds.cfg_key(motor, k): v for k, v in values.items()},
            os.path.join(self.data_dir, "config-backups"))

    def _compare(self, gcmd, motor, sides, directions, pairs, start,
                 current):
        """A/B pairs in random order. sides: {"a": values, "b": values}."""
        lo, hi = self._xy_limits()
        plans = {}
        for d in directions:
            plans[d] = strokes.plan_block(d, TUNE_SPEEDS, TUNE_ACCEL,
                                          self.center, lo, hi, self.margin)
            if not plans[d][0]:
                raise self._error("no stroke fits on %s" % d)
        blocks, order = [], []
        rng = random.Random()
        for i in range(pairs):
            pair = rng.sample(("a", "b"), 2)
            order.append("".join(pair))
            for side in pair:
                self._progress(gcmd, "pair %d of %d: %s" % (
                    i + 1, pairs, "A (current values)" if side == "a"
                    else "B (candidate)"), len(blocks) // len(directions),
                    2 * pairs)
                if self._set_values(motor, sides[side], current, start):
                    self._home_xy()
                for d in directions:
                    block = self._analyse(*self._capture(plans[d][0]))
                    block.update(pair=i + 1, side=side, direction=d)
                    blocks.append(block)
        return {"order": order, "blocks": blocks,
                "summary": compare_summary(blocks, directions, pairs)}

    def _verdicts(self, summary):
        return {k: r["verdict"] for k, r in summary.items()}

    def cmd_MOTOR_TUNING_BACKUP(self, gcmd):
        self._check_ready(homed=False)
        self._require_api()
        for motor in self._motors(gcmd):
            self._backup(motor, "MOTOR_TUNING_BACKUP")
            gcmd.respond_info("motor %s saved in %s" % (motor, self.data_dir))

    def cmd_MOTOR_TUNING_SET(self, gcmd):
        """One parameter by hand, any the API allows, inside the API's
        bounds; SAVE=1 also puts it into [motor_control]."""
        self._check_ready(homed=False)
        self._require_api()
        motors = self._motors(gcmd)
        name = gcmd.get("PARAM")
        value = gcmd.get_float("VALUE")
        experimental = bool(gcmd.get_int("EXPERIMENTAL", 0))
        for m in motors:
            self._backup(m, "before MOTOR_TUNING_SET %s" % name)
        # after the backup read: Kalico knows a motor's table only once read
        et = self.reactor.monotonic()
        keys = {}
        if gcmd.get_int("SAVE", 0):
            keys = {m: self._api(params.config_key, self.motor_control, m,
                                 name, et) for m in motors}
        res = self._api(params.set_value, self.motor_control, motors, name,
                        value, experimental)
        lines = ["motor %s %s: %s -> %s, read back %s" % (
            w["axis"], w["name"], w["from"], w["to"], w["readback"])
            for w in res["writes"]]
        for m, key in keys.items():
            copy = self._persist(m, {key: value})
            lines.append("[%s] %s_%s: %s saved, previous file in %s"
                         % (SECTION, m, key, value, copy))
        if not keys:
            lines.append("not saved: a Kalico restart puts the [%s] value "
                         "back" % SECTION)
        lines.append("home X and Y (G28 X Y) before moving")
        gcmd.respond_info("\n".join(lines))

    def cmd_MOTOR_TUNING_RESTORE(self, gcmd):
        self._check_ready(homed=False)
        self._require_api()
        motors = self._motors(gcmd)
        source = gcmd.get("FROM", "stock")
        if source == "boot":
            res = self._api(params.restore_boot, self.motor_control, motors)
            gcmd.respond_info(
                "%d values written back to their boot values%s; home X and "
                "Y (G28 X Y) before moving" % (len(res["writes"]), "".join(
                    "\nskipped %s %s: %s" % (s["axis"], s["name"], s["reason"])
                    for s in res.get("skipped", []))))
            return
        targets = {}
        for motor in motors:
            if source == "stock":
                path = os.path.join(self.data_dir, "stock-%s.json" % motor)
                kind = "stock"
            else:
                path = os.path.join(self.data_dir, "backups",
                                    os.path.basename(source))
                kind = "backup"
            try:
                saved = store.read_json(path, kind)
            except (OSError, ValueError) as e:
                raise gcmd.error("FROM=%s: %s" % (source, e))
            if saved["motor"] != motor:
                raise gcmd.error("%s is a file of motor %s" % (path,
                                                               saved["motor"]))
            targets[motor] = saved["params"]["tunable"]
        for motor, target in targets.items():
            current = self._backup(motor, "before restore")["tunable"]
            written = self._set_values(motor, target, current, None)
            copy = self._persist(motor, target)
            gcmd.respond_info(
                "motor %s: %s; [%s] updated, previous file saved as %s" % (
                    motor, "values written, home X and Y (G28 X Y) before "
                    "moving" if written else "already at these values",
                    SECTION, copy))

    def _tuning_args(self, gcmd):
        self._check_ready()
        self._require_api()
        motor = self._motors(gcmd, single=True)[0]
        pairs = gcmd.get_int("PAIRS", 5, minval=3, maxval=10)
        return motor, pairs, bool(gcmd.get_int("EXPERIMENTAL", 0))

    def cmd_MOTOR_TUNING_COMPARE(self, gcmd):
        motor, pairs, experimental = self._tuning_args(gcmd)
        try:
            key = bounds.lookup(gcmd.get("PARAM"))
            start = self._backup(motor, "before compare")["tunable"]
            value = bounds.check_write(motor, key, gcmd.get_float("VALUE"),
                                       start[key], experimental)
        except bounds.BoundsError as e:
            raise gcmd.error(str(e))
        d = strokes.MOTOR_DIRECTION[motor]
        a, b = dict(start), dict(start, **{key: value})
        current = dict(start)
        result = {"format": store.FORMAT, "kind": "compare",
                  "created": store.stamp(), "motor": motor, "param": key,
                  "from": start[key], "to": value, "pairs": pairs,
                  "direction": d, "kept": False}
        with self._run("compare", gcmd, TUNE_ACCEL, max(TUNE_SPEEDS)):
            try:
                result.update(self._compare(gcmd, motor, {"a": a, "b": b},
                                            [d], pairs, start, current))
            except BaseException:
                self._write_back(motor, a, current, start, failed=True)
                raise
            result["kept"] = stats.keep(
                self._verdicts(result["summary"][d]),
                bounds.PARAMS[key]["target"])
            self._write_back(motor, b if result["kept"] else a, current,
                             start)
        if result["kept"]:
            result["config_backup"] = self._persist(motor, {key: value})
        path, _ = report.write(self.data_dir, result)
        self.last_report = path
        gcmd.respond_info(report.compare_text(result) + "report: %s" % path)

    def cmd_MOTOR_TUNING_CALIBRATE(self, gcmd):
        motor, pairs, experimental = self._tuning_args(gcmd)
        try:
            keys = ([bounds.lookup(gcmd.get("PARAM"))]
                    if gcmd.get("PARAM", None) else
                    [k for k in bounds.ORDER
                     if experimental or not bounds.PARAMS[k].get(
                         "experimental")])
            for k in keys:
                if bounds.PARAMS[k].get("experimental") and not experimental:
                    raise bounds.BoundsError("%s needs EXPERIMENTAL=1" % k)
        except bounds.BoundsError as e:
            raise gcmd.error(str(e))
        start = self._backup(motor, "before calibrate")["tunable"]
        d = strokes.MOTOR_DIRECTION[motor]
        best, current = dict(start), dict(start)
        result = {"format": store.FORMAT, "kind": "calibrate",
                  "created": store.stamp(), "motor": motor, "pairs": pairs,
                  "direction": d, "start": start, "steps": [],
                  "complete": False}
        with self._run("calibrate", gcmd, TUNE_ACCEL, max(TUNE_SPEEDS)):
            try:
                for key in keys:
                    for sign in (1, -1):
                        kept = 0
                        while kept < bounds.MAX_STEPS:
                            v = bounds.next_value(key, best[key], sign)
                            try:
                                bounds.check_write(motor, key, v, start[key],
                                                   True)
                            except bounds.BoundsError:
                                break
                            cand = dict(best, **{key: v})
                            cmp = self._compare(gcmd, motor,
                                                {"a": best, "b": cand}, [d],
                                                pairs, start, current)
                            ok = stats.keep(self._verdicts(cmp["summary"][d]),
                                            bounds.PARAMS[key]["target"])
                            result["steps"].append({
                                "param": key, "from": best[key], "to": v,
                                "kept": ok, "order": cmp["order"],
                                "summary": cmp["summary"]})
                            result["best"] = dict(best)
                            report.write(self.data_dir, result)
                            gcmd.respond_info("%s %g -> %g: %s" % (
                                bounds.PARAMS[key]["name"], best[key], v,
                                "kept" if ok else "not kept"))
                            if not ok:
                                break
                            best, kept = cand, kept + 1
                        if kept:
                            break
            except BaseException:
                self._write_back(motor, start, current, start, failed=True)
                raise
            self._write_back(motor, best, current, start)
        result.update(best=best, complete=True)
        changed = {k: v for k, v in best.items()
                   if not bounds.same(v, start[k])}
        path, _ = report.write(self.data_dir, result)
        self.last_report = path
        if changed:
            result["config_backup"] = self._persist(motor, changed)
            cf = self.printer.lookup_object("configfile", None)
            shaper = (cf.get_status(self.reactor.monotonic())["settings"]
                      .get("input_shaper") if cf is not None else None)
            store.save_profile(self.data_dir, motor, best, shaper, path)
            path, _ = report.write(self.data_dir, result)
        gcmd.respond_info(report.calibrate_text(result) + "report: %s" % path)

    # -- verification: stock against the values in use ----------------------
    def _stock_diff(self, motor):
        """The writable parameters whose stock value (the RAM saved before
        this tool first changed anything) differs from RAM now.
        -> ({name: stock}, {name: now})"""
        try:
            stock = store.read_json(os.path.join(
                self.data_dir, "stock-%s.json" % motor), "stock")
        except (OSError, ValueError) as e:
            raise self._error("motor %s has no stock values saved (%s): they "
                              "are saved before the first change" % (motor, e))
        snap = self._backup(motor, "before verify")
        table = (self.motor_control.get_status(self.reactor.monotonic())
                 ["param_api"]["tables"][snap["firmware"]]["params"])
        was, now = stock["params"]["ram"], snap["ram"]
        names = [n for n, p in table.items() if p.get("writable")
                 and was.get(n) is not None and now.get(n) is not None
                 and not bounds.same(was[n], now[n])]
        return ({n: float(was[n]) for n in names},
                {n: float(now[n]) for n in names})

    def _apply(self, motor, values, current):
        """Write the values that differ from current, by API name, inside
        the API's bounds. -> True if anything was written."""
        todo = [n for n in values if not bounds.same(values[n], current[n])]
        for n in todo:
            self._api(params.set_value, self.motor_control, (motor,), n,
                      values[n], True)
            current[n] = values[n]
        return bool(todo)

    def _restore_values(self, gcmd, motor, values, current):
        """After a failure: values back into RAM, keeping the original
        error."""
        try:
            self._apply(motor, values, current)
        except Exception as e:
            logging.exception("k2_motor_tuning: write back failed")
            gcmd.respond_info(
                "k2_motor_tuning: could not write motor %s back (%s); run "
                "MOTOR_TUNING_RESTORE FROM=boot" % (motor, e))

    def _ab_sweeps(self, gcmd, motor, a, b, current, speeds, pairs, names):
        """Speed sweeps with the values a and b in turn, each pair in random
        order (sweeps hours apart differ by up to 30 %); b is in RAM
        afterwards. names: what the progress calls a and b.
        -> (sweeps, order)"""
        sweeps, order = [], []
        rng = random.Random()
        for i in range(pairs):
            pair = rng.sample(("a", "b"), 2)
            order.append("".join(pair))
            for side in pair:
                if self._apply(motor, a if side == "a" else b, current):
                    self._home_xy()
                sw = self._sweep(gcmd, motor, speeds, ", pair %d, %s" % (
                    i + 1, names[side == "b"]), self._done, self._total)
                self._done += len(speeds)
                sweeps.append(dict(sw, pair=i + 1, side=side))
        if self._apply(motor, b, current):
            self._home_xy()
        return sweeps, order

    def _verify(self, gcmd, motors, speeds, pairs):
        """Stock values against the values in use, per motor.
        -> {motor: report entry}"""
        out = {}
        for motor in motors:
            a, b = self._stock_diff(motor)
            if not a:
                out[motor] = {"same": True}
                continue
            current = dict(b)
            try:
                sweeps, order = self._ab_sweeps(
                    gcmd, motor, a, b, current, speeds, pairs,
                    ("stock", "values in use"))
            except BaseException:
                self._restore_values(gcmd, motor, b, current)
                raise
            out[motor] = {"direction": strokes.MOTOR_DIRECTION[motor],
                          "stock": a, "now": b, "order": order,
                          "sweeps": sweeps,
                          "summary": stats.verify_summary(sweeps, speeds)}
        return out

    def cmd_MOTOR_TUNING_VERIFY(self, gcmd):
        self._check_ready()
        self._require_api()
        motors = self._motors(gcmd)
        pairs = gcmd.get_int("PAIRS", VERIFY_PAIRS, minval=2, maxval=5)
        speeds = self._speeds(gcmd, VERIFY_SPEEDS)
        todo = [m for m in motors if self._stock_diff(m)[0]]
        if not todo:
            raise gcmd.error("the motors run their stock values: nothing to "
                             "compare")
        result = {"format": store.FORMAT, "kind": "verify",
                  "created": store.stamp(),
                  "settings": {"speeds": speeds, "pairs": pairs,
                               "accel": PASS_ACCEL, "chip": self.chip_name}}
        self._done, self._total = 0, len(todo) * pairs * 2 * len(speeds)
        with self._run("verify", gcmd, PASS_ACCEL, max(speeds)):
            result["motors"] = self._verify(gcmd, motors, speeds, pairs)
        path, _ = report.write(self.data_dir, result)
        self.last_report = path
        gcmd.respond_info(report.verify_text(result) + "report: %s" % path)

    # -- resonance: what the values in use mean for input shaping ------------
    def _z_homed(self):
        th = self.printer.lookup_object("toolhead")
        return "z" in th.get_status(self.reactor.monotonic())["homed_axes"]

    def _shapers(self):
        """What [input_shaper] sets per axis: {axis: (type, Hz) or None}"""
        cf = self.printer.lookup_object("configfile", None)
        s = (cf.get_status(self.reactor.monotonic())["settings"]
             .get("input_shaper") if cf is not None else None) or {}
        out = {}
        for axis in "xy":
            kind = s.get("shaper_type_" + axis) or s.get("shaper_type")
            freq = float(s.get("shaper_freq_" + axis) or 0.0)
            out[axis] = ((kind, freq) if kind in resonance.KNOWN and freq > 0
                         else None)
        return out

    def _resonance_test(self, axis):
        """Kalico's TEST_RESONANCES on one axis. -> (freqs, psd)"""
        path = os.path.join(tempfile.gettempdir(), "resonances_%s_%s.csv"
                            % (axis, RESONANCE_NAME))
        self.gcode.run_script_from_command(
            "TEST_RESONANCES AXIS=%s OUTPUT=resonances NAME=%s"
            % (axis.upper(), RESONANCE_NAME))
        try:
            with open(path) as f:
                head = f.readline()
                data = np.loadtxt(f, delimiter=",", ndmin=2)
            os.remove(path)
        except (OSError, ValueError) as e:
            raise self._error("cannot read the resonance test's result %s "
                              "(%s)" % (path, e))
        if not head.startswith("freq,psd_x,psd_y,psd_z,psd_xyz") \
                or len(data) < 10:
            raise self._error("unexpected resonance data in %s" % path)
        return data[:, 0], data[:, 4]

    def _resonance(self, gcmd, pairs):
        """Kalico's resonance test on X and Y with the stock values and the
        values in use, in turns. Both motors switch together: on a CoreXY
        each axis moves both. The values in use are in RAM afterwards.
        -> report entry"""
        th = self.printer.lookup_object("toolhead")
        scv = th.get_status(self.reactor.monotonic())["square_corner_velocity"]
        a, b = {}, {}
        for m in "xy":
            if not os.path.exists(os.path.join(self.data_dir,
                                               "stock-%s.json" % m)):
                self._backup(m, "before the resonance test")
            a[m], b[m] = self._stock_diff(m)
        same = not (a["x"] or a["y"])
        # b a a b: starts and ends on the values in use
        sides = "b" * pairs if same else "".join(
            ("ba", "ab")[i % 2] for i in range(pairs))
        current = {m: dict(b[m]) for m in "xy"}
        spectra = {axis: {"a": [], "b": []} for axis in "xy"}
        done = 0
        try:
            for side in sides + "b":       # the last one only switches back
                if any([self._apply(m, (a if side == "a" else b)[m],
                                    current[m]) for m in "xy"]):
                    self._home_xy()
                if done == 2 * len(sides):
                    break
                for axis in "xy":
                    self._check_stop()
                    self._progress(gcmd, "resonance test %s, %s" % (
                        axis.upper(), "stock values" if side == "a"
                        else "values in use"), done, 2 * len(sides))
                    spectra[axis][side].append(self._resonance_test(axis))
                    done += 1
        except BaseException:
            for m in "xy":
                self._restore_values(gcmd, m, b[m], current[m])
            raise
        self._progress(gcmd, "resonance test: working out the shapers")
        shapers = self._shapers()
        axes = {}
        for axis in "xy":
            entry = {"runs": []}
            for side in "ab":
                runs = spectra[axis][side]
                if len({len(f) for f, _ in runs}) > 1:
                    raise self._error("the resonance tests gave spectra of "
                                      "different lengths")
                for f, p in runs:
                    hz, height = resonance.peak(f, p)
                    entry["runs"].append({"side": side, "peak_hz": hz,
                                          "peak": height})
                entry[side] = resonance.metrics(
                    runs[0][0], np.mean([p for _, p in runs], axis=0),
                    shapers[axis], scv) if runs else None
                self.reactor.pause(self.reactor.monotonic() + 0.05)
            entry["proposal"] = resonance.proposal(entry["b"])
            axes[axis] = entry
        return {"pairs": pairs, "scv": scv, "same": same, "order": sides,
                "stock": a, "now": b, "axes": axes}

    def cmd_MOTOR_TUNING_RESONANCE(self, gcmd):
        self._check_ready()
        self._require_api()
        if not self._z_homed():
            raise gcmd.error(
                "Z is not homed: Kalico's resonance test moves to its probe "
                "point. Home all axes first, with the bed clear")
        pairs = gcmd.get_int("PAIRS", RESONANCE_PAIRS, minval=1, maxval=4)
        result = {"format": store.FORMAT, "kind": "resonance",
                  "created": store.stamp(),
                  "settings": {"chip": self.chip_name}}
        with self._run("resonance", gcmd, PASS_ACCEL, TRAVEL_SPEED):
            result["resonance"] = self._resonance(gcmd, pairs)
        path, _ = report.write(self.data_dir, result)
        self.last_report = path
        gcmd.respond_info(report.resonance_text(result) + "report: %s" % path)

    # -- one-click run: tune, check homing, save, verify ---------------------
    def _tune(self, gcmd, motor, best, current, stock, speeds, pairs,
              result):
        """Every step of AUTO_STEPS above the best values so far, against
        them; a group ends at its first step not kept. best is updated in
        place. -> the speed loop values kept, in order, from the first"""
        kps = [{n: best[n] for n in ("spd_kp", IDLE_GAIN) if n in best}]
        for group, names, ladder in AUTO_STEPS:
            if any(n not in best for n in names):
                continue
            for v in ladder:
                if v <= best[names[0]] * (1 + 1e-6):
                    continue
                cand = dict(best, **{n: v for n in names})
                if names[0] == "spd_kp":
                    cand.update(idle_gain(stock, best, v))
                diff = [n for n in cand if not bounds.same(cand[n], best[n])]
                sweeps, order = self._ab_sweeps(
                    gcmd, motor, best, cand, current, speeds, pairs,
                    ("best so far", "%s %g" % (group, v)))
                summary = stats.verify_summary(sweeps, speeds)
                kept = stats.step_kept(summary["pooled"], names[0] == "spd_kp")
                result["steps"].append({
                    "motor": motor, "group": group,
                    "from": {n: best[n] for n in diff},
                    "to": {n: cand[n] for n in diff}, "kept": kept,
                    "order": order, "sweeps": sweeps, "summary": summary})
                report.write(self.data_dir, result)
                gcmd.respond_info("motor %s, %s %g: %s" % (
                    motor, group, v, "kept" if kept else "not kept"))
                if not kept:
                    break
                best.update(cand)
                if names[0] == "spd_kp":
                    kps.append({n: cand[n] for n in kps[0]})
        return kps

    def cmd_MOTOR_TUNING_AUTO(self, gcmd):
        self._check_ready()
        self._require_api()
        motors = self._motors(gcmd)
        from_stock = bool(gcmd.get_int("FROM_STOCK", 0))
        speeds = [float(v) for v in AUTO_SPEEDS.split(",")]
        vspeeds = [float(v) for v in VERIFY_SPEEDS.split(",")]
        names = [n for _, ns, _ in AUTO_STEPS for n in ns] + [IDLE_GAIN]
        start, best, stock = {}, {}, {}
        for m in motors:
            ram = self._backup(m, "before automatic tuning")["ram"]
            stock[m] = store.read_json(os.path.join(
                self.data_dir, "stock-%s.json" % m), "stock")["params"]["ram"]
            start[m] = {n: float(ram[n]) for n in names
                        if ram.get(n) is not None}
            best[m] = {n: float(stock[m][n]) if from_stock
                       and stock[m].get(n) is not None else v
                       for n, v in start[m].items()}
        result = {"format": store.FORMAT, "kind": "auto",
                  "created": store.stamp(), "complete": False,
                  "settings": {"speeds": speeds, "pairs": AUTO_PAIRS,
                               "verify_speeds": vspeeds,
                               "verify_pairs": VERIFY_PAIRS,
                               "homings": AUTO_HOMINGS,
                               "from_stock": from_stock, "accel": PASS_ACCEL,
                               "chip": self.chip_name},
                  "start": start, "steps": [], "homing": [], "saved": {}}
        per_step = AUTO_PAIRS * 2 * len(speeds)
        plan = {m: per_step * sum(1 for _, ns, ladder in AUTO_STEPS
                                  if ns[0] in best[m] for v in ladder
                                  if v > best[m][ns[0]] * (1 + 1e-6))
                for m in motors}
        self._done = 0
        self._total = (sum(plan.values())
                       + len(motors) * VERIFY_PAIRS * 2 * len(vspeeds))
        current = {m: dict(start[m]) for m in motors}
        fallback = start       # what a failure writes back
        with self._run("auto", gcmd, PASS_ACCEL, HOMING_SPEED):
            try:
                kps = {}
                for m in motors:
                    end = self._done + plan[m]
                    kps[m] = self._tune(gcmd, m, best[m], current[m],
                                        stock[m], speeds, AUTO_PAIRS, result)
                    self._done = end
                while True:
                    for m in motors:
                        self._apply(m, best[m], current[m])
                    self._home_xy()
                    # the printer's own acceleration, as in a print
                    run = self.gcode.run_script_from_command
                    run("SET_VELOCITY_LIMIT ACCEL=%.1f" % self._accel[0])
                    check = self._homing_check(gcmd, AUTO_HOMINGS)
                    run("SET_VELOCITY_LIMIT ACCEL=%.1f" % self._accel[1])
                    check["values"] = {m: dict(best[m]) for m in motors}
                    result["homing"].append(check)
                    if not check["error"]:
                        break
                    # one step back on the speed loop, once
                    back = [m for m in motors if len(kps[m]) > 1]
                    if not back or len(result["homing"]) > 1:
                        raise self._error(
                            "homing failed with the new values (%s): the "
                            "values in use before the run are back, nothing "
                            "saved" % check["error"])
                    for m in back:
                        kps[m].pop()
                        best[m].update(kps[m][-1])
                et = self.reactor.monotonic()
                for m in motors:
                    changed = {n: v for n, v in best[m].items()
                               if not bounds.same(v, start[m][n])}
                    if changed:
                        keys = {self._api(params.config_key,
                                          self.motor_control, m, n, et): v
                                for n, v in changed.items()}
                        result["saved"][m] = {
                            "values": changed,
                            "config_backup": self._persist(m, keys)}
                fallback = best
                self._progress(gcmd, "verifying: stock values against the "
                               "new ones")
                result["motors"] = self._verify(gcmd, motors, vspeeds,
                                                VERIFY_PAIRS)
                # the tuned values move the resonances a little: the run
                # ends with what that means for the input shaper
                result["resonance"] = (
                    self._resonance(gcmd, RESONANCE_PAIRS) if self._z_homed()
                    else {"skipped": "Z is not homed"})
            except BaseException as e:
                if fallback is start:   # the verification restores its own
                    for m in motors:
                        self._restore_values(gcmd, m, start[m], current[m])
                result["error"] = str(e)
                report.write(self.data_dir, result)
                raise
        result.update(final=best, complete=True)
        path, _ = report.write(self.data_dir, result)
        self.last_report = path
        gcmd.respond_info(report.auto_text(result) + "report: %s" % path)


def idle_gain(stock, values, spd_kp):
    """{IDLE_GAIN: value} that keeps the speed loop's gain at rest where the
    stock values have it (0.7 x 0.032 = 0.45 x 0.05), or {} when a value is
    missing."""
    if IDLE_GAIN not in values or any(stock.get(n) is None
                                      for n in (IDLE_GAIN, "spd_kp")):
        return {}
    return {IDLE_GAIN: round(float(stock[IDLE_GAIN]) * float(stock["spd_kp"])
                             / spd_kp, 2)}


def compare_summary(blocks, dirs, pairs):
    """Per direction and metric: A and B means, the paired change with its
    interval and the verdict. Pairs with a bad block are left out."""
    out = {}
    for d in dirs:
        mine = [b for b in blocks if b["direction"] == d]
        floors = {}
        for k in ("um", "hf"):
            vals = [b["floor"][k] for b in mine if b["floor"][k] is not None]
            floors[k] = sum(vals) / len(vals) if vals else None
        per = {"a": [None] * pairs, "b": [None] * pairs}
        for b in mine:
            if not b["problems"]:
                per[b["side"]][b["pair"] - 1] = b["metrics"]
        out[d] = {}
        for k in analysis.METRICS:
            av = [m[k] if m else None for m in per["a"]]
            bv = [m[k] if m else None for m in per["b"]]
            both = [(x, y) for x, y in zip(av, bv)
                    if x is not None and y is not None]
            pa, pb = [x for x, _ in both], [y for _, y in both]
            change, lo, hi = stats.paired_change(pa, pb)
            ma = stats.repeatability(pa)["mean"]
            mb = stats.repeatability(pb)["mean"]
            if k in stats.JUDGED:
                v = stats.verdict(change, lo, hi, floor=(
                    analysis.at_floor(k, ma, floors)
                    and analysis.at_floor(k, mb, floors)))
            else:
                v = "information"
            out[d][k] = {"a": ma, "b": mb, "pairs": len(pa),
                         "change": change, "lo": lo, "hi": hi, "verdict": v}
    return out


def measure_summary(blocks, dirs):
    """Per direction and metric: mean and spread over the usable blocks."""
    out = {}
    for d in dirs:
        good = [b for b in blocks if b["direction"] == d
                and not b["problems"]]
        floors = {}
        for k in ("um", "hf"):
            vals = [b["floor"][k] for b in good if b["floor"][k] is not None]
            floors[k] = sum(vals) / len(vals) if vals else None
        out[d] = {}
        for k in analysis.METRICS:
            r = stats.repeatability([b["metrics"][k] for b in good])
            r["at_floor"] = analysis.at_floor(k, r["mean"], floors)
            out[d][k] = r
    return out


def load_config(config):
    return K2MotorTuning(config)
