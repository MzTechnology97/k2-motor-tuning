# Design

Status: **agreed on 2026-12-19 (decisions in section 9). Nothing was run on
a printer yet.** Numbers marked *(estimate)* are computed or assumed and have
to be measured on the printer before anyone relies on them.

This tool tunes the closed-loop X/Y motors of a Creality K2 Pro on
K2-OpenHost with the printer's own accelerometer, then looks for the usable
maximum velocity, acceleration and square corner velocity. It is a Kalico
plugin. The way it measures and verifies (accelerometer, randomised A/B
pairs, a report per run) follows
[klipper-phase-correction](https://github.com/tetsu97/klipper-phase-correction);
what it changes is different, because the K2's motors are not Trinamic
steppers.

## 1. What the motors are, and what follows from it

X and Y are servo steppers. Each has its own controller: an encoder, a
position loop, a speed loop, a current loop and an observer, running its own
firmware. Kalico sends step and direction pulses and talks to the controllers
over RS-485 through its `motor_control` module. The facts below come from a
static analysis of the controller firmware; none was confirmed by a live
experiment yet.

The analysis covered firmware `mot2_002_071` (parameter version 583). A
read-only dump on 2026-12-20 shows that the reference printer's X, Y and E
controllers report parameter version 587 (the `mot2_002_081` layout). The
six parameters this tool tunes have the same ids there, and their values
match the `[motor_control]` start-up values (spd_kp 0.032, spd_ki 5.5,
pos_kp 300, b0k 1, filter corner 8000 Hz, z3k 0). The motors' flash holds
the factory values (for example spd_kp 0.028, spd_ki 6, current filter off
at 6000 Hz); the values in use exist only because Kalico writes them at
every start. PR #121 now has a table for version 587 (77 parameters per
motor, names from that table, each with its `[motor_control]` key, which is
what this tool uses). Its first RAM write on the printer (2026-12-20, same
value) read back correctly, raised no fault, did not move the encoder and
took 0.93 s; after it X and Y were unhomed until `G28 X Y`, as this tool
expects. A real change (X pos_kp 300 to 280) and `MOTOR_PARAM_RESTORE`
worked too, without a fault. The facts below may still differ in `081`.

Telemetry at rest (API session, 2026-12-20): with the drives off, every
controller variable (position, speed, id, iq reference and feedback) is
frozen; only the phase currents, temperature and voltage change. Anything
measured from telemetry needs the drives enabled. Polling X, Y and E with
all signals gives about 373 samples/s in total, because E is slow and the
axes are polled in turn. Telemetry reads one signal per request, so a
position reference and its feedback are about 1.7 ms apart; at speed that
is about 0.08 rad, as large as the effect of a gain change. Tracking error
is therefore not computed from telemetry; the accelerometer decides. The
`081` firmware's 10-tick buffers (commands 0x15/0x16) could give it later,
once the API exposes them.

| Fact | Consequence for the tool |
|---|---|
| The firmware accepts any value for any parameter. | Every bound lives in the tool, and the tool refuses anything outside its own table. |
| A parameter write switches the motor's power stage off, re-initialises the controller and switches it on again. | Writes happen only at standstill, never in a print. The motor may settle by up to 0.1 mm while it is off *(estimate)*, so the axes are homed again after writes. |
| A write to the controller's flash also stores other values that happen to be in its RAM. | The tool never writes flash. Tuned values live in RAM and in Kalico's `[motor_control]` configuration, which Kalico re-applies at every start. The tool writes kept values into that configuration file itself, after a backup of the file. |
| The position error the controller sees is not readable, and its telemetry is slow (one value per request; measured at standstill: about 580 per second in total on X and Y, about 220 on E). Whether the current and speed feedback signals follow the motor while it moves is not shown yet. | The accelerometer is the instrument. Telemetry is used only for slow quantities: current at constant acceleration, supply voltage, temperature. |
| A motor fault on X or Y (tracking error above 0.3 rad = 1.9 mm of belt for 0.1 s, over-speed, over-current) makes Kalico shut down. | The limit search has to stop *before* a fault. A fault ends the run and needs a firmware restart. |
| The feedback loops are soft (speed loop around 30 Hz *(estimate)*), in the same band as the frame resonances. | A gain change moves what input shaping sees. Input shaper calibration has to be repeated after tuning, and a profile is only valid together with its shaper settings. |
| The extruder motor has different hardware, no tracking protection and sits behind another bus. | Out of scope. X and Y only. |

The X and Y motors are labelled **MS17HD2P415A-04**, a NEMA 17 hybrid
stepper by Moons'. I found no data sheet for the `-04` variant. The catalogue
part MS17HD2P4150 is listed at 1.5 A, 1.98 Ω and 0.5 N·m. The controller
firmware's model of the X/Y motors is R 0.78 Ω, L 1.4 mH,
Ke 0.0987 V·s/rad. I cannot tell whether `-04` is a different winding or
whether the firmware values are wrong. The motor model (ids 41 to 43) stays
off limits until a measurement settles it, for example the phase resistance
measured with the motor unplugged.

Motor naming: "motor x" is the controller Kalico calls `x` (bus address
0x81) and "motor y" is `y` (0x82). On the reference K2 Pro motor x alone
moves the toolhead along the (+1, −1) diagonal and motor y alone along
(+1, +1). A move along X or Y turns both. This is measured: with speed
telemetry on both controllers, a stroke along (+1, +1) at 300 mm/s gave
67 rad/s on y and under 1 rad/s on x, and the reverse along (+1, −1).

Up to 2026-12-20 the plugin had the two diagonals swapped (it assumed the
mapping from the names). The calibration and verification reports made that
morning (`calibrate-20261220-120317`, `calibrate-20261220-123035`,
`verify-20261220-130205`) therefore changed one motor and measured on the
diagonal of the other, and in the measurement report of that day `mx` and
`my` are exchanged.

## 2. What is measured

### 2.1 Moves

One measurement is a **stroke**: a single straight move from rest to rest at a
set speed and acceleration, followed by a short dwell. Strokes run around the
bed centre at a fixed height (20 mm by default), forwards and back.

Four directions: X, Y, the motor-x diagonal and the motor-y diagonal. Motor
parameters are tuned on that motor's diagonal, where the accelerometer sees
one controller and nothing else turns. X and Y strokes are used to verify the
result, because that is how the printer prints.

Default strokes for tuning, per block: 50, 150 and 300 mm/s at 10000 mm/s²,
each forwards and back (six strokes, about 8 s *(estimate)*). The stroke is
long enough for 0.45 s of constant speed where the bed allows it, and at
least 0.22 s; a speed that does not fit is skipped and reported as skipped.
Speed and acceleration never exceed the printer's configured `max_velocity`
and `max_accel`. On a diagonal the turning motor runs at 1.41 times the path
speed.

During strokes input shaping is switched off and `minimum_cruise_ratio` is 0,
the way Kalico's own resonance test does it, and both are restored afterwards
even if the run fails. Without the shaper the accelerometer sees the axis as
it is; with it, most of what a gain change does would be hidden. Heaters and
fans are not touched.

### 2.2 The accelerometer

The nozzle board's LIS2DW, read through Kalico's own driver and
`start_internal_client()`, the same path `SHAPER_CALIBRATE` uses: 1600
samples per second, three axes, time-stamped in print time. The chip is taken
from `[resonance_tester]`.

### 2.3 What a stroke is reduced to

The commanded move is a trapezoid, so the times at which the acceleration
changes are known. The samples are cut into four windows in which the
commanded acceleration is constant, so nothing has to be subtracted and the
exact time alignment does not matter. Each window starts 10 ms after the
commanded change.

| Window | When | What it shows |
|---|---|---|
| after acceleration | first 0.2 s of constant speed | how the axis rings after the acceleration ends |
| cruise | the rest of the constant-speed part | vibration at constant speed (motor ripple, loop noise) |
| after stop | first 0.2 s after the move ends | how the axis rings after the stop |
| rest | the 0.3 s after that | whether the motor hunts or buzzes at standstill |

Per window: remove the linear trend, apply a Hann window, take the spectrum
of the two in-plane axes. From that:

| Metric | Definition | Used for |
|---|---|---|
| `settle_um` | RMS displacement in 20 to 200 Hz (acceleration divided by (2πf)²), X and Y combined, over the two "after" windows | the main number for the loop gains: less ringing is better |
| `cruise_um` | the same in the cruise window | motor ripple at constant speed |
| `rest_um` | the same in the rest window | hunting at standstill: the first sign of a gain that is too high |
| `hf` | RMS acceleration in 200 to 600 Hz over cruise and rest, in mm/s² | buzz and current-loop noise |
| `ring_hz` | frequency of the largest peak after the stop | reported, not a decision: shows whether a resonance moved |
| `accel_ratio` | mean measured acceleration in the second half of the acceleration phase, divided by the commanded one, relative to the same number on a gentle reference stroke | limit search only: below 1 the motor no longer delivers the acceleration |

X and Y are combined as a magnitude, so the result does not depend on how the
accelerometer is turned around the vertical axis. Z is recorded but not used
for decisions.

Displacement in µm, not acceleration, because ringing on a print is a
position error. The price is a noise floor that grows towards low
frequencies: about 0.2 to 0.4 µm for this chip from 20 Hz up *(estimate)*.
Every block starts with one second of recording at standstill; the same
metrics computed on 0.2 s pieces of it give the floor. A metric below twice
that floor is reported as "at the noise floor", where neither an improvement
nor a worsening is real.

A **block** is one set of strokes on one direction. Its value for a metric is
the RMS over its strokes; the per-speed values are kept in the report.

Each sample set is checked before it is used: no gaps, the expected sample
rate, no clipping, all windows inside the capture. A stroke that fails is
dropped and named; a block with fewer than two thirds of its strokes fails the
run.

### 2.4 Repeatability

`MOTOR_TUNING_MEASURE` runs the block several times without changing anything
and reports, per metric, the mean and the spread between blocks (coefficient
of variation). That is the baseline signature of the printer and the answer to
"how small a change can this printer show". It needs no parameter write.

Once parameter writes are possible, the same is done with a write of the
*unchanged* value between blocks (an A/A run). It shows how much a write and
the homing after it disturb the result by themselves.

## 3. How one parameter change is compared

A candidate (B) is compared with the current values (A) in **pairs**. A pair
is two blocks, one with A and one with B, in random order; each switch is a
parameter write, a read-back check and a homing of X and Y. Random order
inside the pair keeps a drift (motors warming up) from looking like an effect.

Per pair and metric the tool takes ln(B / A). Over the pairs it reports the
geometric mean change and its 95 % confidence interval (Student t), the same
statistics klipper-phase-correction uses for its ON/OFF pairs.

Five pairs by default (3 to 10). With five, a change has to be about 1.2
times the pair-to-pair spread to be seen.

Verdict per metric:

- **better**: the whole interval is below zero and the change is at least −5 %;
- **worse**: the whole interval is above zero and the change is at least +5 %;
- **no clear change**: everything else, including any metric at the noise floor.

A candidate is **kept** only if its target metric is better and no other
metric is worse, no guard stopped the run (section 6) and the motor
temperature stayed in bounds. In every other case the tool writes A back. A
tie goes to the current values.

One comparison takes about 1.5 minutes of strokes plus up to ten writes and homings,
about 4 minutes in total *(estimate; write and homing times are not measured
yet)*. If the first hardware session shows that a write does not move the
axis, homing once per comparison is enough and this drops to about 2 minutes.

`MOTOR_TUNING_VERIFY` compares the stock values (the motor's RAM saved
before the first change) with the values in use: every writable parameter
that differs is switched together. It does not use strokes but speed sweeps,
because the motor parameters act on the electrical orders at low speed, and
it takes the sweeps in random pairs, because two sweeps taken hours apart
differ by up to 30 % on one line. The headline is the change in motor
vibration (the orders taken together, averaged over the speeds), paired
sweep by sweep with its 95 % interval.

`MOTOR_TUNING_AUTO` strings the pieces together. Its tuning steps are the
ones that mattered on the reference printer ([findings](FINDINGS.md)):
speed loop gain 0.04 and 0.05, observer poles 6000, current loop gain 3.25,
in that order, each tried only above the value in use. The idle gain
follows the speed loop gain so that their product stays at stock
(0.7 x 0.032 = 0.45 x 0.05): the stiffer loop otherwise hums more at rest.
Each step is 2 pairs of speed sweeps against the best values so far. With
two pairs a per-pair interval is useless (one degree of freedom), so a step
is judged on every pair at every speed as one ratio; the speeds are not
true repeats, and where the change differs between speeds the interval
widens, which errs towards not keeping. The speed loop step is judged on
motor vibration alone, because it raises the noise that the next two steps
take away; the verification at the end shows the noise of the whole set
against stock. The tops of the steps are the values proven on one printer;
the run never goes above them.

`MOTOR_TUNING_RESONANCE` answers what the strokes and sweeps cannot: what
the new values do to input shaping. Stiffer loops move the frame's
resonances by a few hertz ([findings](FINDINGS.md)), and a shaper set for
the old peak then leaves more vibration. The command runs Kalico's own
`TEST_RESONANCES` on X and Y, through G-code and the CSV file it saves,
with the stock values and the values in use in turns (in use, stock, stock,
in use, so drift cancels and the run starts and ends on the values in use),
and switches both motors together because each axis of a CoreXY moves both.
`resonance.py` works the spectra out as Klipper's `shaper_calibrate.py`
does, with numpy alone and the same shaper definitions, so the figures are
those of `SHAPER_CALIBRATE`: the share of the vibration a shaper leaves and
the acceleration at which it smooths as much as Klipper accepts. Two sets
of motor values are compared by the acceleration a shaper allows for the
same vibration left (1 % and 2 %), over every type and frequency, not by
the shaper a calibration recommends: between two shapers that both leave
next to nothing the recommendation changes from run to run. For the same
reason a new frequency is proposed only when the configured shaper leaves
more than 1 %, and then for the configured type. The command does not write
the input shaper: `[input_shaper]` usually lives in the printer's own
configuration, and the page offers `SET_INPUT_SHAPER` to try the value.
The automatic run ends with this test when Z is homed.

An independent check, outside this tool: the vibrations profile of
[Wobblescope](https://github.com/mjonuschat/wobblescope) recorded with the
stock values and again with the tuned ones. Both tools move the toolhead, so
they never run at the same time.

## 4. Order of tuning, and bounds

One parameter at a time, one motor at a time, in this order. For each
parameter: try one step up; if it is kept, continue in that direction; if
not, try one step down; stop at the first step that is not kept. At most
three kept steps per parameter in one run.

| # | Parameter (firmware id) | Kalico key | Today (X = Y) | Hard bounds | Step | Target metric |
|---|---|---|---|---|---|---|
| 1 | speed loop kp (86) | `controller_spd_loop_pid_param_kp` | 0.032 | 0.015 to 0.06 | ×1.10 | `settle_um` |
| 2 | speed loop ki (87) | `controller_spd_loop_pid_param_ki` | 5.5 | 2 to 12 | ×1.10 | `settle_um` |
| 3 | position loop kp (70) | `controller_pos_loop_pid_param_kp` | 300 | 300 to 450 (below 300 the filament cuts came out uneven, see FINDINGS) | ×1.10 | `settle_um` |
| 4 | plant gain scale b0k (116) | `controller_leso_param_b0k` | 1.0 | 0.5 to 2.0 | ×1.10 | `settle_um` |
| 5 | phase-current filter corner (130) | `controller_cur_filter_param_fc` | 8000 Hz | 3000 to 10000 | 1000 Hz | `hf` |
| opt | disturbance compensation z3k (118) | `controller_leso_param_z3k` | 0 | 0 to 1 | +0.2 | `settle_um`; only with `EXPERIMENTAL=1` |

The bounds are narrow on purpose and sit around today's values; they are a
first proposal from the firmware analysis, not limits the firmware knows.
The values of the K2 Plus are never used: different motors and mechanics.

If the Kalico API offers motor telemetry, step 4 is replaced by a
measurement: the motor current at constant acceleration gives the real plant
gain, and b0k is set from it and then confirmed with one comparison.

Everything else is refused by the tool, whatever the API would allow:

- protection: enable flag, current, speed and temperature limits, and in this
  version also the tracking error limit and time;
- current measurement scale, supply voltage, motor R, L and Ke;
- calibration results, phase order, direction, step subdivision;
- PWM and task periods, pulse counter settings, flash keys and versions;
- current loop gains, anti-windup, nonlinear gain, field weakening, observer
  poles, idle ("zazen") factors: possible later, each needs its own reasoning;
- every flash command, the factory reset, the protection disable, reboot.

After a tuning run the report says that input shaping must be calibrated
again, and the saved profile records the shaper settings it was verified with.

## 5. Finding the limits

`MOTOR_TUNING_LIMITS TEST=velocity|accel|scv`. No parameter is written; the
tool only moves and measures. Each step is three round trips (forwards and
back) on each of the four directions; the corner test uses a square corner
instead, three times each way.

| Test | Fixed | Stepped | Hard cap |
|---|---|---|---|
| velocity | acceleration as configured | path speed from 300 mm/s in steps of 50 | 900 mm/s path and 900 mm/s at any single motor (141 rad/s; 1000 and 1200 until 2026-12-24, when the drives were found out of voltage at 1000) |
| acceleration | 600 mm/s, so the acceleration phase lasts at least 15 ms and can be measured | from 5000 mm/s² in steps of 2500 | 40000 mm/s² |
| square corner velocity | 150 mm/s, acceleration as configured, a 90° corner | from 5 mm/s in steps of 2.5 | 25 mm/s |

The diagonals decide the velocity limit: at 800 mm/s path speed one motor
runs at 1131 mm/s, above the speed where the controller starts weakening the
field (764 mm/s *(estimate)*).

A step **passes** when all of these hold; the first step that does not pass
ends the test:

1. Kalico's `motor_control` status shows no fault, no warning and no stall
   event on X or Y, and the motors are ready.
2. `accel_ratio` is at least 0.90: the toolhead still gets the commanded
   acceleration up to the end of the ramp.
3. `rest_um` and `settle_um` are below three times their value at the first
   step.
4. The accelerometer did not clip and lost no samples.
5. Motor controller temperatures are below 90 °C (the controller warns at
   115 °C).
6. With telemetry from the API: the supply voltage stays above 21 V and the
   current feedback still follows its reference.

The result is the last passing step, and the recommended setting is 85 % of
it. For square corner velocity there is no hard limit: the report gives the
corner ringing per step and recommends the highest value whose ringing is no
more than 25 % above the ringing at 5 mm/s.

What this cannot do: the controller's tracking error is not readable, so the
distance to its 1.9 mm trip is not known. `accel_ratio` is my substitute and
it is unproven. The first hardware runs use small ranges to see whether it
moves before anything else does. If the search does trip a fault, Kalico
shuts down, the report up to the last finished step is already on disk, and
the next start says the run was interrupted.

## 6. Safety rules

1. **Stock backup first.** Before the first write to a motor the tool reads
   every parameter the API can read and saves it as `stock-<motor>.json`.
   That file is never overwritten. Each later run saves its own
   `backup-<motor>-<time>.json` first. No backup, no write.
2. **Restore.** `MOTOR_TUNING_RESTORE [MOTOR=] [FROM=stock|<file>]` writes
   the saved values of the tunable parameters back, checks each by reading it
   again and reports any that differ. `FROM=boot` instead uses the API's own
   restore: every writable parameter back to its `[motor_control]` value or,
   without one, to the motor's flash value. A failed run restores the values
   it started with by itself.
3. **No flash.** No flash write, ever. Candidates are written to the motor's
   RAM. Values a run keeps are also written into the file that holds
   `[motor_control]`, after a dated copy of that file is saved; Kalico's
   start-up pass then re-applies them. A restore writes the saved values back
   to the motors and into the same file, again after a copy.
4. **Standstill only.** A write waits for all moves to finish and for the
   toolhead to be at rest; it is refused while anything is queued.
5. **Home again.** X and Y are homed after writes, before the next stroke.
6. **Not during a print.** Every command except the status is refused while
   `print_stats` says printing or paused or the virtual SD card is active.
   There is no override.
7. **Hard bounds.** A write is refused unless the parameter is in the table
   of section 4, the value is inside its bounds and within three steps of the
   value the run started with. The API's own bounds apply on top. A change
   by hand (`MOTOR_TUNING_SET`, the page's Parameters tab) is not a tuning
   step: it may write any parameter the API allows, within the API's bounds
   and levels only, after the same backup, and goes into `[motor_control]`
   only when asked (`SAVE=1`).
8. **Read back.** A write counts only when the value read back equals the
   value written. A mismatch stops the run and restores.
9. **Stop.** A stop request (a webhook, or the page's stop button) ends the
   run after the current stroke and restores. An emergency stop works as
   always.
10. **Preconditions for moving.** All axes homed, the configured limits
    respected, strokes at least 10 mm inside the axis limits. The tool knows
    the axis limits and nothing else: the bed has to be clear.

## 7. What depends on the Kalico parameter API

The motor parameters are reached only through the API added to Kalico in
[kalico-k2pro PR #121](https://github.com/MzTechnology97/kalico-k2pro/pull/121)
(`MOTOR_PARAM_*`, contract in its `docs/K2_MOTOR_PARAM_API.md`). The tool
never talks to the bus. On 2026-12-19 that pull request is open and nothing
in it has run on a printer.

| Needs the API | Works without it |
|---|---|
| stock backup and restore | plugin loading, status, guards |
| every comparison of a parameter change, the tuning run, the profile verification | stroke planning, accelerometer capture, reduction to the metrics, statistics |
| the A/A run with writes | `MOTOR_TUNING_MEASURE`: signature and repeatability |
| telemetry checks in the limit search, b0k from the motor current | `MOTOR_TUNING_LIMITS` with the accelerometer and Kalico's fault status |

What the tool uses, from Python inside Kalico (`params.py` is the only
module that knows it):

- `param_dump((motor,))` and the `motor_control.params` status: every
  parameter of one motor, RAM and flash, and the name table in
  `motor_control.param_api`, which must report version 1;
- `param_set((motor,), key, value)`: one RAM write. The API checks its own
  allow-list and bounds (for the five parameters they equal this tool's),
  refuses during prints, homing or a fault, waits for standstill, reads the
  value back and saves a full backup of the axis before its first write
  after a Kalico start (`motor_params/` next to `printer.cfg`). A refusal is
  an error with a code, which the tool turns into a command error;
- `param_restore((motor,))`, for `MOTOR_TUNING_RESTORE FROM=boot`.

What the API answers to the open questions:

- a write clears the homed state of X and Y, so the tool homes X and Y
  (`G28 X Y`, with the printer's own acceleration) after every switch
  between A and B;
- a runtime value that differs from `[motor_control]` does not change
  Kalico's readiness; a Kalico restart writes the `[motor_control]` values
  back, which is why kept values go into that file;
- telemetry exists (polled, a few hundred samples per second in total) but
  this version does not use it.

## 8. Layout, install, update

```
k2_motor_tuning/         the plugin, linked into Kalico's klippy/plugins/
  __init__.py            load_config, G-code commands, status, guards
  strokes.py             stroke geometry and the trapezoid's phase times
  analysis.py            windows, spectra, metrics (numpy)
  stats.py               paired comparison, verdicts
  limits.py              limit search steps and their pass/fail checks
  bounds.py              the parameter table and its checks
  guards.py              print state, homing and motor status checks
  store.py               backup, profile and report files, config file edits
  report.py              the text report
  params.py              the Kalico parameter API, and nothing else
tests/                   unit tests on synthetic and recorded samples
install.sh               link the plugin, add the update manager entry
moonraker-update.conf    the entry, for reference
docs/
.github/workflows/       tests and linter
```

- **Loading.** Kalico loads every module in `klippy/plugins/`. The printer
  configuration gets a `[k2_motor_tuning]` section; without it nothing is
  loaded. The plugin needs `[motor_control]`, `[resonance_tester]` with an
  accelerometer, CoreXY kinematics and numpy in Kalico's environment (it is
  there already). No other package is installed.
- **Install.** Clone the repository in the home directory and run
  `install.sh`. It makes one symlink in `klippy/plugins/`, refuses to replace
  anything that is not its own link, and adds
  `[update_manager k2_motor_tuning]` to `moonraker.conf` between marker
  comments after saving a copy. It restarts nothing; it says what to restart
  and that this must wait for an idle printer. `install.sh --uninstall`
  removes both.
- **Update.** Through Moonraker's update manager, like the other plugins.
- **Files on the printer.** `~/printer_data/config/k2_motor_tuning/`:
  `stock-*.json`, `backup-*.json`, `profile-*.json`, `reports/`. All JSON
  with a format number, written to a temporary file and renamed.
- **Reports.** Every run writes one JSON report (conditions, per-stroke
  metrics, statistics, verdicts, what was skipped and why) and a short text
  version of it. The console shows the summary.

Commands: `MOTOR_TUNING_STATUS`, `MOTOR_TUNING_MEASURE`,
`MOTOR_TUNING_LIMITS`, and with the API `MOTOR_TUNING_BACKUP`,
`MOTOR_TUNING_RESTORE`, `MOTOR_TUNING_SET`, `MOTOR_TUNING_COMPARE`,
`MOTOR_TUNING_CALIBRATE`, `MOTOR_TUNING_VERIFY`, `MOTOR_TUNING_AUTO`,
`MOTOR_TUNING_RESONANCE`.

The web page (`web/`, one HTML file, one script, one style sheet, no build)
is served by nginx at `/server/k2-motor-tuning/` and linked from Mainsail's
sidebar. It reads `k2_motor_tuning` (state, progress, last report) and
`motor_control` (params, param_api, faults, temperatures, readiness) through
Moonraker's subscription, reads reports through Moonraker's file API and
sends G-code; it has no logic of its own that moves or writes anything.
The idea of a standalone page under `/server/` comes from
klipper-phase-correction's panel.

## 9. Decisions (2026-12-19)

1. **One motor at a time**, each on its own diagonal, then X and Y to verify.
2. **Stroke envelope** as proposed: 50, 150, 300 mm/s at 10000 mm/s² for
   tuning; caps for the limit search 1000 mm/s path, 1200 mm/s per motor,
   40000 mm/s², square corner velocity 25 mm/s.
3. **Parameters:** the five of section 4, z3k only on request.
4. **Permanent results:** the tool writes kept values into the file that
   holds `[motor_control]`, after saving a dated copy of it
   (`<file>.<time>.bak` in `k2_motor_tuning/config-backups/`). The file is
   found by following `[include]` from `printer.cfg`, or set with
   `motor_config_file:`.

## 10. To be measured in the first hardware sessions

What the first day gave is in [FINDINGS.md](FINDINGS.md): the noise floor,
which parameters matter, the current the motors use. It also shows that the
order and bounds of section 4 need a revision: the electrical orders at
constant speed are the better target, the observer poles and the current loop
gain belong in the list, and a speed loop gain needs a homing check. Still
open:

- how long a write takes and how far the axis moves during it;
- whether `accel_ratio` falls before a fault when the acceleration is stepped
  up in a small range;
- that a restore brings every value back.
