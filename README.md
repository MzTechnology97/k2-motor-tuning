# k2-motor-tuning

Accelerometer-based tuning of the closed-loop X/Y motors of the Creality K2 Pro
running [K2-OpenHost](https://mztechnology97.github.io/K2-OpenHost/) (Kalico on
an external host), and a search for the printer's usable maximum velocity,
acceleration and square corner velocity.

> **Status: early development. First results on one printer on 2026-12-20:
> [docs/FINDINGS.md](docs/FINDINGS.md). Most of them were measured with a
> bench script; the plugin does not yet measure what turned out to matter
> (the motors' electrical orders at several speeds, homing reliability).**
>
> | Part | State |
> |---|---|
> | Measurement (`MOTOR_TUNING_MEASURE`) | ran on the reference printer: 12 blocks in 2 minutes, most metrics repeat within 1 to 8 % |
> | Speed sweep (`MOTOR_TUNING_SWEEP`) | run on the reference printer on both motors, twice with the kept values and once with stock; its numbers agree with the bench script used before. Sweeps taken hours apart differ by up to 30 % on a line, so compare sweeps taken one after the other |
> | Homing check (`MOTOR_TUNING_HOMING`) | run on the reference printer: 20 of 20 twice |
> | Verification (`MOTOR_TUNING_VERIFY`): stock values against the values in use | rewritten on 2026-12-21 as speed sweeps in random pairs; run on the reference printer the same day (3 pairs, 8 to 150 mm/s, 27 minutes): the values in use remove 34 % (X) and 32 % (Y) of the motor vibration, 21 % and 17 % of all vibration from 20 to 200 Hz, 9 % of the noise; the values in use were back on both motors afterwards |
> | Resonance and input shaping, before and after (`MOTOR_TUNING_RESONANCE`, "Resonance test" on the web page) | written on 2026-12-24 and run once on the reference printer the same day (2 pairs, 16 minutes): X peak 51.6 Hz with both sets, Y peak 40.7 Hz with stock and 42.2 Hz with the values in use and 19 % lower; a shaper allows 6 % (X) and 7 % (Y) more acceleration for 1 % of vibration left; the values in use were back on both motors afterwards. Its shaper figures match Kalico's own on a spectrum of that printer. The proposal of a new shaper frequency is tested offline only: by then the Y shaper had already been moved by hand from MZV 40.0 to 43.2 Hz, after 36 runs of Kalico's `TEST_RESONANCES` showed the Y resonance 2 to 3 Hz higher ([findings](docs/FINDINGS.md)). |
> | One-click run (`MOTOR_TUNING_AUTO`, "Tune automatically" on the web page): tuning, homing check, save, verification, resonance test | written on 2026-12-21, the resonance test added on 2026-12-24. Run twice on the reference printer on 2026-12-24. With the motors already at the values it tries (47 minutes): nothing to tune, nothing saved, 20 of 20 homings. With both motors put back to their stock values first (84 minutes): 7 of 8 steps kept, and the run arrived by itself at the values found by hand on that printer, except the current loop gain of motor Y, which it left at 2.5 because 3.25 changed nothing it could measure there (motor vibration +1 %, noise -3 %); 20 of 20 homings; values saved; against stock, motor vibration 38 % lower on X and 31 % on Y, all vibration 25 % and 20 %, noise 12 % and 9 %, hum at standstill with no clear change; resonance test as in the row above. The step back after a failed homing is tested offline only, and so is the `FROM_STOCK=1` option: for that run the stock values were written with `MOTOR_PARAM_SET` before the start |
> | Limit search (`MOTOR_TUNING_LIMITS`) | the acceleration test ran once on the reference printer and stopped at 17500 mm/s², for a reason that is not a motor limit: its pass criterion needs rework ([findings](docs/FINDINGS.md)). Velocity test: offline on synthetic data only. The limits of the reference printer were measured on 2026-12-24 with a separate script that reads the drives' currents: fine up to 40000 mm/s² and 900 mm/s at each motor, out of voltage at 1000. The search does not read those currents yet |
> | Installer and update manager entry | written, tested against a fake Kalico tree |
> | Parameter backup, restore, A/B comparison, tuning, verification | ran on the reference printer with Kalico's motor parameter API ([kalico-k2pro PR #121](https://github.com/MzTechnology97/kalico-k2pro/pull/121), merged): writes, re-homing, backups and the configuration write work. Those first runs had the two motor diagonals swapped (fixed since), so they say nothing about the parameters |
> | Web page in Mainsail's sidebar (`web/`) | installed on the reference printer and shows its live state; its buttons were tried only against a simulated Moonraker |

## What it is meant to do

The K2's X, Y and extruder motors are closed-loop servo steppers: each one has
its own controller with its own firmware and parameters (position, speed and
current loops, observer, protection thresholds). Kalico's `motor_control`
module talks to those controllers. This tool builds on it:

1. **Measure.** Run repeatable strokes and reduce what the printer's own
   accelerometer sees to a few numbers: ringing after acceleration and stop,
   vibration at constant speed, buzz, hunting at standstill. Report how
   repeatable they are.
2. **Tune.** Change one controller parameter at a time, within hard bounds,
   and compare it with the current value in randomised A/B pairs.
3. **Find the limits.** Step up velocity, acceleration or square corner
   velocity until a motor fault, the measured acceleration or the vibration
   says stop, and recommend a setting with a margin.
4. **Keep a record.** Save the motors' values before any change, write kept
   values into the `[motor_control]` configuration after a backup of that
   file, and restore with one command.

How and why: [docs/DESIGN.md](docs/DESIGN.md).

It is a Kalico plugin installed next to Kalico, not a fork. The way it
measures and verifies with the accelerometer follows
[klipper-phase-correction](https://github.com/tetsu97/klipper-phase-correction),
which does it for Trinamic drivers; that plugin cannot run on the K2's motor
controllers.

## Requirements

- Creality K2 Pro on K2-OpenHost with the Kalico fork
  [kalico-k2pro](https://github.com/MzTechnology97/kalico-k2pro):
  `[motor_control]`, `[resonance_tester]` with the nozzle accelerometer,
  CoreXY kinematics. Parameter writes also need the motor parameter API of
  PR #121; without it the measurement and limit commands still work and the
  others refuse. The reference printer's motors report parameter version
  587; PR #121 has a table for it on its branch (first RAM write tested on
  the printer on 2026-12-20: verified read-back, no fault, 0.93 s). With the Kalico the printer runs now, without PR #121,
  the parameter commands refuse.
- numpy in Kalico's Python environment (already there for input shaping).

## Install

```bash
cd ~ && git clone https://github.com/MzTechnology97/k2-motor-tuning.git
./k2-motor-tuning/install.sh
```

`install.sh` links `k2_motor_tuning/` into `~/klipper/klippy/plugins/`, never
replaces anything that is not its own link, and adds
`[update_manager k2_motor_tuning]` to `moonraker.conf` after saving a copy of
it. It restarts nothing. Then, while the printer is idle, add to the printer
configuration:

```ini
[k2_motor_tuning]
#z_height: 20          # strokes run at this height, mm
#margin: 10            # distance kept from the axis limits, mm
#motor_config_file:    # the file with [motor_control]; found through
                       # [include] from printer.cfg when not set
```

and restart Moonraker and Klipper. `install.sh --uninstall` removes the link
and the entry.

## Commands

| Command | What it does |
|---|---|
| `MOTOR_TUNING_STATUS` | State, where `[motor_control]` lives, stock backups, last report |
| `MOTOR_TUNING_MEASURE [DIRECTION=x,y,mx,my] [SPEEDS=50,150,300] [ACCEL=10000] [REPEATS=3]` | Strokes at the bed centre on X, Y and each motor's own diagonal (`mx`, `my`); metrics and their spread between repeats |
| `MOTOR_TUNING_SWEEP [MOTOR=x\|y\|xy] [SPEEDS=8,10,...,200]` | Passes at constant speed on each motor's own diagonal: the vibration at the motor's electrical orders (0.8, 0.4 and 0.2 mm of belt) against speed, the noise above 200 Hz and the hum at standstill. Writes nothing. The web page lays one sweep over an earlier one |
| `MOTOR_TUNING_HOMING [COUNT=20]` | Homes X and Y repeatedly with the motors' current values, each time after fast moves and every second time after a rest, and stops at the first failure. A speed loop gain that is too high breaks the stall detection that homing uses |
| `MOTOR_TUNING_LIMITS TEST=velocity\|accel\|scv [START=] [END=] [ROUNDS=3] [DIRECTION=]` | Steps the value up until a check fails; recommends 85 % of the last passing velocity or acceleration |
| `MOTOR_TUNING_BACKUP [MOTOR=x\|y\|xy]` | Reads every parameter of the motors and saves it; the first file of each motor is its stock file and is never replaced |
| `MOTOR_TUNING_COMPARE MOTOR=x\|y PARAM= VALUE= [PAIRS=5] [EXPERIMENTAL=1]` | A/B pairs of the current value and VALUE on the motor's own diagonal; keeps VALUE (in RAM and in `[motor_control]`) only if its target metric is better and nothing is worse |
| `MOTOR_TUNING_CALIBRATE MOTOR=x\|y [PARAM=] [PAIRS=5] [EXPERIMENTAL=1]` | The comparison above, one step at a time, for each parameter in turn; saves `profile-<motor>.json` |
| `MOTOR_TUNING_VERIFY [MOTOR=x\|y\|xy] [PAIRS=3] [SPEEDS=8,10,...,150]` | The motors' stock values against the values in use: a speed sweep with each, in pairs, in random order, on each motor's own diagonal. Reports how much of the motor's vibration (its electrical orders) the values in use remove, per speed and overall, with a 95 % interval, and the change in all vibration, noise and hum. Writes only RAM and puts the values in use back at the end, also after a failure. About 30 minutes for both motors |
| `MOTOR_TUNING_RESONANCE [PAIRS=2]` | What the values in use mean for input shaping. Runs Kalico's `TEST_RESONANCES` on X and on Y with the stock values and with the values in use, in turns (in use, stock, stock, in use), both motors together because on a CoreXY each axis moves both. Reports per axis the resonance peak, the vibration over the whole band, the share the configured shaper leaves, the highest acceleration a shaper allows with 1 % and 2 % left, and, when the configured shaper leaves more than 1 %, the frequency to set for its type, worked out as `SHAPER_CALIBRATE` does. It does not change the input shaper. Needs every axis homed: the test moves to its probe point. Writes only RAM and puts the values in use back at the end, also after a failure. About 16 minutes |
| `MOTOR_TUNING_AUTO [MOTOR=x\|y\|xy] [FROM_STOCK=1]` | Everything in one run. Tuning: speed loop gain 0.04 then 0.05 (the idle gain follows so the gain at rest stays at stock), observers 6000, current loop gain 3.25, each step only if above the value in use (or stock with `FROM_STOCK=1`), each against the best values so far in 2 pairs of speed sweeps in random order, kept when the motor vibration (for the observers and current loop: or the noise) is better and nothing is worse. Then 20 homings (on a failure the speed loop goes one step back, once), the kept values into `[motor_control]`, the verification above against stock, and the resonance test above when Z is homed (skipped otherwise). A stop or failure before saving puts the values from before the run back. About 50 minutes with nothing to tune, up to about 95 from stock |
| `MOTOR_TUNING_SET MOTOR=x\|y\|xy PARAM= VALUE= [SAVE=1] [EXPERIMENTAL=1]` | Writes one parameter by hand: any the parameter API allows, within the API's bounds (its experimental and expert levels need `EXPERIMENTAL=1`); saves a backup first; `SAVE=1` also puts the value into `[motor_control]` |
| `MOTOR_TUNING_RESTORE [MOTOR=x\|y\|xy] [FROM=stock\|boot\|<backup file>]` | Writes the stock or a backup's values back to the motors and into `[motor_control]`; `FROM=boot` puts back the values the motors get at start-up |

`PARAM` is one of `spd_kp`, `spd_ki`, `pos_kp`, `leso_b0k`,
`iaib_filter_fc`, and `leso_z3k` with `EXPERIMENTAL=1`. Each switch between
A and B is a write, after which X and Y are homed again (`G28 X Y`). After a
kept value, calibrate input shaping again. `[motor_control]` is changed only
after a dated copy of its file is saved in `k2_motor_tuning/config-backups/`.

`POST /printer/k2_motor_tuning/stop` (through Moonraker, untested) ends a run
after the current stroke; an emergency stop always works.

Reports are written to `~/printer_data/config/k2_motor_tuning/reports/`
(JSON and text). Each limit step is on disk before the next one starts.

## Web page

```bash
~/k2-motor-tuning/web/install-panel.sh       # asks for the sudo password
~/k2-motor-tuning/web/install-panel.sh -u    # removes it
```

The script adds `location ^~ /server/k2-motor-tuning/` (an include of
`/etc/nginx/snippets/k2-motor-tuning.conf`) to Mainsail's nginx site after a
dated copy of it, checks and reloads nginx (and puts the site back if nginx
refuses it), and adds "Motor tuning" to Mainsail's sidebar through
`~/printer_data/config/.theme/navi.json`. The page is served from the
checkout, so the update manager updates it with the plugin. It needs no
build and loads nothing from the internet.

The page talks to Moonraker like Mainsail does and only sends the commands
above, Kalico's `MOTOR_*` commands and `G28`; everything that moves the
printer or writes a motor is behind a confirmation. Tabs:

- **Overview**: the next step to take, the result of the last verification
  for each motor (the change in motor vibration and its chart, stock against
  in use), the last resonance test in short (peak, acceleration a shaper
  allows, what to do with the input shaper), the key parameters with their
  stock values, the motors' temperatures and faults, and the "Tune
  automatically" button that runs `MOTOR_TUNING_AUTO` (the dialog lists the
  steps it will try and the time).
- **Parameters**: every parameter the API knows, grouped (loops, observer,
  current loop, idle mode, field weakening, protection, and the read-only
  groups on request), with a plain name, the value of each motor, the stock
  and factory value and the allowed range; edit the writable ones
  (`MOTOR_TUNING_SET`), restore stock or start-up values.
- **Tests**: speed sweep, homing check, limit search and the comparison of
  one value; the older stroke measurement and first automatic calibration
  are folded away. The current run's progress and a stop button show on
  every tab.
- **Motor calibration**: Creality's own `MOTOR_CALIBRATE` for X and Y in its
  two steps, the electrical offsets and their residuals, the start-up check
  and whether it blocks homing (`MOTOR_ACCEPT_CALIBRATION`), `MOTOR_STATUS`,
  clearing faults and the fault history. This calibration finds the angle
  between each motor's encoder and rotor; it is not an endstop calibration,
  but homing depends on it, because the K2 homes X and Y on a motor stall.
- **Reports**: every report with its charts. A verification shows, per
  motor, the change in motor vibration, all vibration, noise and hum, the
  stock and in-use curves with the removed vibration shaded, the change per
  speed with its 95 % interval, and each electrical order. An automatic run
  adds its tuning steps (kept or not, with the change of each), the homing
  check and the values saved, then the same verification. JSON and text
  download, and print or save as PDF.
- **Console**: the G-code answers since the page opened.

For development, open `web/index.html?moonraker=<printer>:7125` from any web
server; Moonraker must allow that origin (`cors_domains`).

## Rules it follows

- Every command except the status is refused while a print is running or
  paused, without homed X and Y, or while a motor reports a fault or runs
  hot. With Z homed, strokes run at `z_height`; with Z not homed, Z never
  moves and the strokes run at the current height (the bed must then be low
  enough for the nozzle to clear anything on it).
- Input shaping is off and `minimum_cruise_ratio` is 0 during strokes, as in
  Kalico's own resonance test; both are restored afterwards.
- Limit caps: 900 mm/s path speed, 900 mm/s at either motor (the drives run
  out of voltage above it, see the [findings](docs/FINDINGS.md)),
  40000 mm/s², square corner velocity 25 mm/s.
- Parameter writes: stock values are saved before the first write, writes
  happen only at standstill and only through Kalico's API, only five
  parameters (six with `EXPERIMENTAL=1`) within narrow bounds and at most
  three steps from the value a run started with, never to the controllers'
  flash. A run that fails or is stopped writes its starting values back.

## Not yet verified on hardware

- that the stroke timing lines up with the accelerometer data on the real
  printer (it does in the offline test with a simulated toolhead);
- whether the measured acceleration drops before a motor fault in the limit
  search. The motors' tracking error is not readable, so a limit search can
  still end in a motor fault, which shuts Kalico down;
- whether a comparison can see the change of one 10 % step: the first runs
  had the motor diagonals swapped and were not repeated;
- homing on a cold printer with a raised speed loop gain (0.06 fails warm on
  the reference printer);
- how long a comparison takes (estimate: about 4 minutes);
- the web page against the real Moonraker and Kalico (status fields, the
  parameter table of the 587 firmware, the calibration steps).

Experienced users only, at your own risk: wrong motor parameters and limit
searches can damage the printer. Read the K2-OpenHost
[disclaimer](https://mztechnology97.github.io/K2-OpenHost/DISCLAIMER/) first.

## Tests

```bash
python -m pytest -q          # needs numpy and pytest
bash tests/test_install.sh   # as a normal user; also tests web/install-panel.sh
```

## License

GPL-3.0, like Kalico.
