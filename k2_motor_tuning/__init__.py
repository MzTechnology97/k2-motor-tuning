# K2 motor tuning: accelerometer measurements of the closed-loop X/Y motors
# of the Creality K2 Pro, as a Kalico plugin. See docs/DESIGN.md.
#
# This version measures and searches limits. Writing motor parameters waits
# for Kalico's motor parameter API.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import contextlib
import logging
import os

import numpy as np

from . import analysis, guards, limits, report, stats, store, strokes

TRAVEL_SPEED = 150.0
Z_SPEED = 10.0
STILL_TIME = 1.0
PRE_DWELL = 0.5
SECTION = "motor_control"
ALL_DIRECTIONS = ("x", "y", "mx", "my")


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
                ("MOTOR_TUNING_LIMITS",
                 "TEST=velocity|accel|scv: step a limit up until a check "
                 "fails")):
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
            except (OSError, ValueError, KeyError) as e:
                self.interrupted = "unreadable run marker (%s)" % e
            os.remove(self.marker)
            logging.warning("k2_motor_tuning: %s", self.interrupted)

    def _ready(self):
        if self.interrupted:
            self.gcode.respond_info("k2_motor_tuning: %s" % self.interrupted)

    def get_status(self, eventtime):
        return {"state": self.state, "stop_requested": self.stop_requested,
                "last_report": self.last_report,
                "interrupted": self.interrupted}

    def _web_stop(self, web_request):
        if self.state != "idle":
            self.stop_requested = True
        web_request.send({"state": self.state,
                          "stop_requested": self.stop_requested})

    # -- guards -----------------------------------------------------------
    def _error(self, msg):
        return self.printer.command_error("k2_motor_tuning: " + msg)

    def _check_ready(self):
        et = self.reactor.monotonic()
        ps = self.printer.lookup_object("print_stats", None)
        sd = self.printer.lookup_object("virtual_sdcard", None)
        th = self.printer.lookup_object("toolhead")
        reason = guards.busy_reason(
            ps.get_status(et)["state"] if ps is not None else None,
            bool(sd is not None and sd.is_active()),
            th.get_status(et)["homed_axes"],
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

    @contextlib.contextmanager
    def _run(self, kind, gcmd, max_accel, max_velocity):
        th = self.printer.lookup_object("toolhead")
        old_scv = th.get_status(self.reactor.monotonic())[
            "square_corner_velocity"]
        self.state, self.stop_requested = kind, False
        store.write_json(self.marker, {"format": store.FORMAT,
                                       "kind": "running", "run": kind,
                                       "created": store.stamp()})
        try:
            with self._suspend_limits(max_accel,
                                      max(max_velocity, TRAVEL_SPEED), gcmd):
                th.manual_move([None, None, self.z_height], Z_SPEED)
                th.manual_move(list(self.center), TRAVEL_SPEED)
                yield
        finally:
            self.gcode.run_script_from_command(
                "SET_VELOCITY_LIMIT SQUARE_CORNER_VELOCITY=%.3f" % old_scv)
            self.state, self.stop_requested = "idle", False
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
        lines.append("motor parameter writes: not available in this "
                     "version (waiting for Kalico's parameter API)")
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
                    gcmd.respond_info("measuring %s, repeat %d of %d"
                                      % (d, rep + 1, repeats))
                    block = self._analyse(*self._capture(plans[d][0]))
                    block.update(direction=d, repeat=rep + 1,
                                 skipped=plans[d][1])
                    result["blocks"].append(block)
        result["summary"] = measure_summary(result["blocks"], dirs)
        path, _ = report.write(self.data_dir, result)
        self.last_report = path
        gcmd.respond_info(report.measure_text(result) + "report: %s" % path)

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
