# Findings on the reference printer

One K2 Pro, about 6000 print hours, stock pulleys and motors, 2026-12-20.
Controllers at 58 to 62 °C, bed lowered, Z not homed. These numbers describe
this printer on this day; they are not recommended values for another one.

Most of this was measured with a throw-away bench script, not with the
plugin: constant-speed passes, randomised A/B pairs through Kalico's
`MOTOR_PARAM_SET` and `G28 X Y`, and the controllers' own telemetry. The
plugin does not have these measurements yet (see the end).

## Which motor is which

The controller that `[motor_control]` calls x turns alone on the (+1, -1)
diagonal, y on (+1, +1). Measured with the speed telemetry. The first
calibration runs of the day assumed the opposite and are void.

## What the accelerometer shows at stock values

- Ringing after acceleration and stop: 6 µm rms on X, 23 µm on Y, 17 to 26 µm
  on the diagonals, at 42 to 57 Hz. Blocks repeat within 1 to 8 %.
- At constant speed the vibration sits on the motors' electrical orders, not
  on the pulley rotation (no 40 mm component). One electrical cycle is 0.8 mm
  of belt. The second order (0.4 mm) is the largest: about 16 µm at a path
  speed of 12 mm/s on a motor's diagonal (17 mm/s of belt), where it meets
  the frame resonance near 42 Hz. The first order peaks at 4 to 6 µm around
  25 to 30 mm/s of path speed.
  Both motors behave alike.
- Friction is even over the travel: 0.06 to 0.08 A at 100 mm/s. Near X min an
  elastic force of about 1 N pushes back over the last 80 mm, most likely the
  toolhead cable chain.

## How much current the motors use

Read from the controllers (their own amperes; the measurement spans about
±1.65 A):

| Move | Peak current |
|---|---|
| cruise at 300 to 560 mm/s | 0.10 to 0.13 A |
| 300 mm/s, 20000 mm/s² | 0.20 to 0.30 A |
| 560 mm/s on a diagonal, 30000 mm/s² | 0.44 to 0.46 A |
| 800 mm/s on X or Y, 30000 mm/s² | 0.35 to 0.45 A |

So the configured limits (800 mm/s, 20000 mm/s²) use about a fifth of the
measurable range. Homing after every step of this climb found the endstops
within 0.03 mm: no belt tooth skipped. Nothing above 800 mm/s or
30000 mm/s² has been tried.

## The plugin's acceleration search

`MOTOR_TUNING_LIMITS TEST=accel` from 15000 mm/s² stopped at 17500: the
acceleration the toolhead's accelerometer sees during the ramp fell below
90 % of the first step's.

| Direction | 15000 mm/s² | 17500 mm/s² |
|---|---|---|
| X | 0.99 | 0.93 |
| motor x diagonal | 0.96 | 0.88 |
| Y | 0.87 | 0.74 |
| motor y diagonal | 0.86 | 0.76 |

The motors are not the cause: at 30000 mm/s² they use under 0.5 A, report no
fault and lose no position. The ramp at 600 mm/s lasts 34 to 40 ms, less
than two periods of the 45 Hz resonance, and a toolhead that follows the
motors a few milliseconds late shows exactly this shortfall inside the
commanded window. So the number measures the compliance between motors and
toolhead, more on Y than on X, and it depends on the ramp length. As a pass
criterion it is wrong; a measured delay would be the honest quantity.

## Which parameters matter

A/B pairs on one motor, on its own diagonal, at path speeds of 12, 25 and
100 mm/s. "Noise"
is the acceleration in the 200 to 600 Hz band.

| Change | Effect |
|---|---|
| speed loop kp 0.032 → 0.05 | second order -30 to -42 %, first order at 25 mm/s -22 to -34 %, ringing -22 to -32 %; noise at 25 mm/s +73 %, standstill hum up; nothing changes at 100 mm/s and above |
| speed loop kp 0.06 | homing fails on X: the stall detection never triggers cleanly |
| observer poles `leso_wp`, `leso_ws` 4000 → 6000 (at kp 0.05) | noise at 25 mm/s -30 % each, -46 % together; second order at 100 mm/s -16 % each |
| observer poles 4000 → 2500 | clearly worse: noise +75 %, second order +44 % |
| current loop kp 2.5 → 3.25 | noise at 25 mm/s -20 % |
| position loop kp 300 → 400 (on the kept set) | second order at 25 mm/s -8 %, but ringing +13 to +24 % and more noise: rejected |
| position loop kp 300 → 240, 200 (on the kept set) | ringing -8 to -17 % at 240 and -9 to -28 % at 200; noise and orders unchanged at 240. Not kept yet, see below |
| speed loop ki 5.5 → 8/12 | small and mixed |
| plant gain scale `leso_b0k` 1 → 1.5, 0.7 | no effect on ringing (within 4 %) |
| current loop ki, current filter corner, `leso_wd`, `leso_z3k` | no clear effect |
| current filter off | worse |
| idle gain `zazen_gain_spd_kp` 0.7 → 0.45 (at kp 0.05) | standstill hum back to about the stock level |

The stiffer speed loop is what reduces the motor's own vibration. Its cost
is a loop closer to its stability margin at low speed, and that margin comes
from delay: faster observer poles and a faster current loop give it back.
Slower ones make it worse, so the extra noise is not amplified sensor noise.

Three of these (`leso_wp`, `leso_ws`, current loop kp) gave their best result
at the upper bound Kalico's API allows today. Whether more helps is open.

## What was kept

Written to `[motor_control]` for both motors after 20 of 20 homings (half
right after 600 mm/s moves, half after idle) and a full measurement:

| Key (per motor) | Stock | Kept |
|---|---|---|
| `controller_spd_loop_pid_param_kp` | 0.032 | 0.05 |
| `controller_leso_param_wp` | 4000 | 6000 |
| `controller_leso_param_ws` | 4000 | 6000 |
| `controller_cur_loop_pid_param_kp` | 2.5 | 3.25 |
| `zazen_param_zazen_gain_spd_kp` | 0.7 | 0.45 |

Against stock: ringing 22 to 32 % lower, the second electrical order about
35 % lower at low speed and about 60 % lower at 100 mm/s, noise in the 200 to
600 Hz band back at the stock level, X resonance back near 52 Hz.

## The position loop gain is a candidate, not a result

A lower position loop gain rings less after acceleration and stop, on all
four directions, and costs nothing in the measurements above. At 240 homing
passed 20 of 20 and the moves at 30000 mm/s² and up to 800 mm/s ran with the
same current and no fault. It stays at 300 for two reasons:

- the filament cut is the one move where the toolhead pushes against the
  frame, and a softer position loop yields more there. Not tested: filament
  was loaded;
- a lower gain should let the toolhead lag more in accelerations, which
  rounds corners. The accelerometer metric cannot see that and the telemetry
  lag is not usable. It needs a printed corner test.

## The stock calibration and the motors' flash

`MOTOR_CALIBRATE AXIS=X|Y` in Kalico sends the controller one command, the
electrical-offset calibration. The host sends no flash write with it, and
Kalico's start-up never runs it: it only reads the stored offset and its
residual and flags a suspicious one. The only other flash write in
`motor_control` is `MOTOR_FLASH_PARAM ... COMMIT=1`, a console command.

The controller itself stores the result, and according to the analysis of
its firmware it does so by saving every parameter it holds in RAM. Not
verified from the host. If that is right, a calibration run after tuning
makes the tuned values, or a test value left in RAM, the motor's permanent
values, and the factory values in its flash are gone. The web page therefore
reads RAM and flash before it offers the calibration, lists what differs and
asks for an explicit acceptance.

On this printer the stored residuals are 3.97° (X) and 3.87° (Y) against an
acceptance of 15°. A new calibration is not expected to change the second
electrical order: an offset error does not produce it.

## Not known yet

- Homing with these gains on a cold printer. A failed `G28` is a failed
  print start, so this matters more than any number above.
- Whether Kalico reads the new keys back correctly at start-up (Klipper has
  not been restarted since the write).
- Any effect on a printed part. No print has been made with these values, and
  input shaping has not been recalibrated.
- The position lag during acceleration. The telemetry reads one signal per
  request, so reference and feedback are never sampled together; medians of
  20 to 60 µm come out, with artefacts of millimetres at high speed. Not
  usable as it is.
- Why the current needed to accelerate is three to five times lower than the
  mass and the controller's plant gain suggest.
- The limits above 800 mm/s and 30000 mm/s².
- The worn pulleys of this printer may shape some of these results.

## What this means for the plugin

The plugin measures ringing, cruise vibration, buzz and rest, and since this
day the electrical orders against speed (`MOTOR_TUNING_SWEEP`, not yet run on
hardware). Its tuning still judges by ringing only, it has no homing check
before keeping a speed loop gain, and its three steps of 10 % per run cannot
reach the values kept here. Those come next, then one command that runs
baseline, tuning, verification and a before/after report.
