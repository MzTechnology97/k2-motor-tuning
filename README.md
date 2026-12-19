# k2-motor-tuning

Accelerometer-based tuning of the closed-loop X/Y motors of the Creality K2 Pro
running [K2-OpenHost](https://mztechnology97.github.io/K2-OpenHost/) (Kalico on
an external host).

> **Status: planning. Nothing here can be installed or used yet.**

## What it is meant to do

The K2's X, Y and extruder motors are closed-loop servo steppers: each one has
its own controller with its own firmware and parameters (position, speed and
current loops, observer, protection thresholds). Kalico's `motor_control`
module already talks to those controllers. This tool builds on it:

1. **Measure.** Run repeatable moves and record what the printer's own
   accelerometer sees, together with what the motor controllers report.
2. **Tune.** Change one controller parameter at a time, within safe bounds, and
   compare before and after with randomised A/B runs.
3. **Find the limits.** Step up velocity, acceleration and square corner
   velocity until the motors' tracking error or the vibration says stop, and
   report limits with a margin.
4. **Keep a record.** Save the stock parameters before any change, save each
   tuned profile per motor, and restore stock with one command.

It will be a Kalico plugin installed next to Kalico, not a fork, with G-code
commands and a panel in Mainsail. The approach to measuring and verifying with
the accelerometer follows
[klipper-phase-correction](https://github.com/tetsu97/klipper-phase-correction),
which does it for Trinamic drivers; that plugin cannot run on the K2's motor
controllers.

## Rules it will follow

- No parameter is written before the stock values are saved.
- Calibration tables and the limits that protect the driver are never written.
- Nothing runs while a print is running or paused.
- Every measurement states what it measured and how repeatable it was.

## Requirements (expected)

- Creality K2 Pro on K2-OpenHost with the Kalico fork
  [kalico-k2pro](https://github.com/MzTechnology97/kalico-k2pro).
- The nozzle accelerometer the printer already has.

Experienced users only, at your own risk: wrong motor parameters can damage
the printer. Read the K2-OpenHost
[disclaimer](https://mztechnology97.github.io/K2-OpenHost/DISCLAIMER/) first.

## License

GPL-3.0, like Kalico.
