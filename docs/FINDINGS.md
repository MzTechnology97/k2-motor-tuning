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
within 0.03 mm: no belt tooth skipped.

## Where the motors stop following: speed, not torque

On 2026-12-24 the climb went on with the kept values, 100 mm free beyond
both ends of every stroke, a homing check after every step and a stop at
1.5 A. "Belt" is the speed at the faster motor: the path speed on X or Y,
1.41 times the path speed on a 45 degree diagonal. "Asked" is the largest
current the speed loop asks for, "measured" the largest one that flows.

| Move | Belt | Asked | Measured |
|---|---|---|---|
| X, 800 mm/s, 40000 mm/s² | 800 | 0.38 A | 0.37 A |
| Y, 800 mm/s, 40000 mm/s² | 800 | 0.49 A | 0.51 A |
| X, 900 mm/s, 30000 mm/s² | 900 | 0.39 A | 0.34 A |
| Y, 900 mm/s, 30000 mm/s² | 900 | 0.47 A | 0.50 A |
| diagonals, 636 mm/s, 40000 mm/s² | 900 | 0.55 to 0.57 A | 0.54 A |
| X, 1000 mm/s, 30000 mm/s² | 1000 | 0.37 A | 0.43 A |
| X, 1000 mm/s, 40000 mm/s² | 1000 | **0.83 A** | 0.45 A |
| diagonal of motor x, 700 mm/s, 40000 mm/s² | 990 | **1.94 A** | 0.55 A |
| Y, 1000 mm/s, 30000 mm/s² | 1000 | **1.71 A** | 0.46 A |

Up to 900 mm/s of belt the current follows what is asked, at 40000 mm/s²
too, with two thirds of the measurable range to spare. At 1000 the speed
loop asks for up to four times the current that flows and the motor
overshoots its speed by up to 8 %: the drive has no voltage left to push the
current in. The field current says the same: zero at 566 mm/s of belt,
-0.05 A at 792, -0.21 A at 900, while the supply stays at 24.1 to 24.4 V.
The firmware's own motor constant puts the limit at the same place: 24 V
over the square root of three, divided by 0.0987 V·s/rad, is 140 rad/s or
890 mm/s of belt.

No fault, no warning, and the endstops stayed within 0.08 mm of the first
homing. The climb stopped there; 1000 mm/s on the Y diagonal and anything
faster was not tried. No gain can move this limit, only a higher supply
voltage or another motor.

What it means for a printer configuration: acceleration up to 40000 mm/s² is
no problem for the motors (ringing is another matter), and a `max_velocity`
of 800 is safe along X and Y only. On a 45 degree travel the motors reach
their limit at 636 mm/s, so a travel speed of 600 mm/s holds in every
direction.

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
| position loop kp 300 → 240, 200 (on the kept set) | ringing -8 to -17 % at 240 and -9 to -28 % at 200; noise and orders unchanged at 240. Rejected: uneven filament cuts, see below |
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

## Stock against kept values, measured by the plugin

One `MOTOR_TUNING_SWEEP` with the kept values and one with the stock values
put back in RAM, the same evening. One sweep each, no repeats.

| | Motor X stock | kept | Motor Y stock | kept |
|---|---|---|---|---|
| Order 2 at 12 mm/s of path speed, µm | 15.2 | 8.9 | 15.8 | 11.1 |
| Order 1 at 25 mm/s, µm | 6.5 | 3.2 | 5.4 | 3.8 |
| Noise 200 to 600 Hz at 80 mm/s, mm/s² | 365 | 251 | 492 | 298 |
| Noise at 8 to 25 mm/s, mm/s² | 58 to 126 | 70 to 124 | 67 to 161 | 69 to 144 |
| Hum at standstill, mm/s² | 48.8 | 59.2 | 49.2 | 41.8 |

The orders fall by 25 to 55 % at every speed up to 100 mm/s. The hum moved
in opposite directions on the two motors: it is one capture of 1.5 s each,
too little to say anything. Eight A/B pairs per motor settled it afterwards:
with the stock idle gain of 0.7 instead of the kept 0.45, motor X hums 21 %
more (interval -1 to +48 %) and its vibration at rest below 200 Hz is 19 %
higher (+6 to +34 %); motor Y shows no difference (+2 %, -21 to +33 %).

Fifteen minutes of continuous rasters at 250 mm/s and 20000 mm/s² warmed the
motor controllers by about 2 °C with either set (58.5 to 60.7 °C and 59.7 to
61.7 °C with the kept values, 60.2 to 62.2 °C and 61.2 to 62.5 °C with stock
right after). The kept values do not heat the motors more.

After a Klipper restart the kept values came back from the config file as
written, and homing passed 20 of 20 with the plugin's own
`MOTOR_TUNING_HOMING`.

## Input shaping: stock against kept values

2026-12-24, controllers at 61 to 62 °C. Kalico's `TEST_RESONANCES` on X and
on Y (20 to 135 Hz, 1 Hz/s, sweeping), every set of values twice, in turns
(A B C D D C B A), values changed in RAM on both motors. 36 runs. The two
runs of a set agree within 4 % on every number below. Kalico's own shaper
code then gives, for a spectrum, the vibration a shaper leaves and the
acceleration it allows.

What started this: two Shake&Tune graphs of X, where the recommendation
changed from MZV at 50 Hz with the stock values to a 2HUMP_EI at 42 Hz with
the kept ones. That reading is wrong. On this X axis several fits leave
under 0.1 %, and which of them a tool names depends on differences far below
anything that matters; the MZV fit jumped the same way, from 50 to 32 Hz, in
a repeat with the stock values. The recommended shaper of one run does not
compare two sets of values. The numbers below do.

| | X stock | X kept | Y stock | Y kept |
|---|---|---|---|---|
| Largest peak, Hz | 51.6 | 51.6 | 40.7 | 42.2 to 43.8 |
| Height of that peak | 78 | 77 | 139 | 110 |
| Vibration over the whole band | 1024 | 997 | 1473 | 1444 |
| Left by the configured shaper | 0.1 % | 0.0 % | 0.3 % | 1.5 % |
| Max accel, at most 0.5 % left | 5540 | 5980 | 4600 | 4520 |
| Max accel, at most 1 % left | 5980 | 6370 | 4820 | 5170 |
| Max accel, at most 2 % left | 6440 | 6840 | 5170 | 5520 |

Peak and band are in the spectrum's own units, in thousands. The configured
shapers are 2HUMP_EI at 71.6 Hz on X and MZV at 40.0 Hz on Y, calibrated in
October with the stock values. "Max accel" is the highest acceleration any
shaper type and frequency allows while it leaves no more than that share, at
Kalico's smoothing target and a square corner velocity of 10 mm/s.

- X: nothing to correct. The configured shaper removes the resonance with
  either set.
- X with MZV instead is slightly worse with the kept values: MZV at 50 Hz
  leaves 3.8 to 4.0 % against 3.0 % with stock, and in the speed loop series
  1.4, 2.3 to 2.7, 3.1 and 3.6 % at a gain of 0.025, 0.032, 0.04 and 0.05. MZV
  has a second minimum near 32 Hz, far below the 51.6 Hz resonance; once 50 Hz
  leaves this much, a tool names that one. It is a poor choice: about 2400
  mm/s² against 7100 at 50 Hz and 5000 for the configured 2HUMP_EI.
- Y: the kept values lower the peak by a fifth and move it up by 2 to 3 Hz,
  away from the configured shaper, which now leaves 1.5 % instead of 0.3 %.
  Kalico's fit for the kept values is MZV at 43.2 Hz (0.7 % left).
- With a shaper fitted again, the kept values allow 6 to 8 % more
  acceleration than stock for the same vibration left, on both axes, except
  at the strictest level on Y.

The speed loop gain alone, with the rest of the kept set:

| Speed loop kp | 0.025 | 0.032 | 0.04 | 0.05 |
|---|---|---|---|---|
| X peak height | 93 | 82 | 80 | 78 |
| Y peak, Hz | 40.7 | 42.2 | 42.2 | 42.2 to 43.8 |
| Y peak height | 193 | 141 | 123 | 111 |
| Y, left by MZV at 40.0 Hz | 0.0 % | 0.4 % | 0.9 % | 1.6 % |
| X max accel, at most 0.5 % left | 5610 | 5610 | 5910 | 6060 |
| Y max accel, at most 1 % left | 4820 | 4820 | 5050 | 5170 |

A stiffer speed loop damps the Y resonance: the peak falls by 43 % from 0.025
to 0.05 and gets wider. On X the current loop gain and the observer poles
change nothing (single Shake&Tune runs, one value put back at a time).

Other values, on the kept set:

| Change | Peak height X / Y | Max accel X at 0.5 % / Y at 1 % |
|---|---|---|
| speed loop ki 5.5 → 9 | +18 % / +34 % | +6 % / +7 % |
| speed loop ki 5.5 → 3 | -13 % / -17 % | -5 % / -9 % |
| position loop kp 300 → 360 | +9 % / +17 % | +4 % / +5 % |

These trade damping against a narrower peak. A narrower peak suits the
shaper, but a higher one also answers more to what no shaper removes, such as
the motors' electrical orders crossing the resonance at low speed. None of
them is kept.

So the kept values do not harm input shaping, but they move the Y resonance:
the shaper has to be calibrated again after tuning, as the design says, and
on this printer that had not been done. The plugin's own strokes do not show
any of this.

## The position lag

The telemetry reads one signal per request, so reference and feedback are
never sampled together. Evaluating the reference at the feedback's sample
times, with a parabola through the three samples around each, gives a usable
number as a median over about a hundred samples; one sample alone is good to
about 30 µm. On each motor's diagonal at 300 mm/s and 20000 mm/s², in µm of
belt:

| | Speeding up | Slowing down | Constant speed |
|---|---|---|---|
| Stock values | 37 to 43 behind | 26 to 29 ahead | under 2 |
| Kept values | 35 to 39 behind | 23 to 28 ahead | under 2 |
| Kept, position loop gain 240 | 41 to 49 behind | 30 to 35 ahead | under 2 |
| Kept, position loop gain 200 | 51 to 56 behind | 34 to 39 ahead | under 2 |

The speed loop, observer and current loop values do not change the lag. The
position loop gain does, roughly in inverse proportion.

## Square corner velocity

`MOTOR_TUNING_LIMITS TEST=scv` passed every value from 5 to 25 mm/s with no
fault, and the ringing after the corner was 41 to 42 µm at all of them. With
input shaping on, the accelerometer does not see the corner speed. The motors
do not limit it in this range; the value has to come from printed corners.
The plugin now says so instead of recommending the highest value.

## Faster observers and current loop: tried, not kept

With the bounds of the parameter API raised, on motor X, four A/B pairs each
against the kept set:

| Change | Better | Not better |
|---|---|---|
| Observers 6000 to 8000 | order 2 at 100 mm/s -15 %, noise -7 to -10 % | order 1, hum |
| Observers 6000 to 10000 | order 1 at 25 mm/s -15 %, order 2 at 100 mm/s -16 % | the order 2 peak at 12 mm/s; hum +8 % (inside its interval) |
| Current loop gain 3.25 to 4.0 | noise at 25 mm/s -7 % | everything else |
| All three | order 1 -16 to -18 %, order 2 at 100 mm/s -18 % | the peak at 12 mm/s; rest vibration below 200 Hz +7 % |

Observers at 10000 then went on both motors: homing passed 20 of 20, the
position lag did not change, ringing after acceleration did not change (+1 to
+5 %), noise fell 6 % on the diagonals. But a plugin sweep at 10000 did not
show the gain on order 1 (motor X 3.2 to 4.1 µm at 25 mm/s, motor Y 3.8 to
3.5 µm) against the sweep at 6000 taken an hour and a half earlier.

Not kept. The largest line does not move, the one gain that is more than
noise is about half a micron on one line, it did not show in a second kind of
measurement, and 10000 is the edge of what was tried. The observers stay at
6000 and the current loop gain at 3.25.

Two sweeps taken hours apart differ by up to 30 % on a single line with
nothing changed in between that should matter. A comparison of two sets of
values needs sweeps taken in turns, A B B A, the way the A/B pairs are.

## The position loop gain stays at 300

A lower position loop gain rings less after acceleration and stop, on all
four directions, and costs nothing in the measurements above. At 240 homing
passed 20 of 20 and the moves at 30000 mm/s² and up to 800 mm/s ran with the
same current and no fault. A lower gain also lets the motor lag more in
accelerations: about 8 µm more at 240 and 15 µm more at 200, at
20000 mm/s² (see the position lag above), for 8 to 17 % and 9 to 28 % less
ringing.

240 was in use for a day (2026-12-22/23) and is not kept:

- a printed 50 mm vase cube at 300 and at 240 showed the same corners; the
  ringing change is too small to see in a print;
- three cutter strokes with an empty toolhead at 240 were clean, but with
  filament loaded the cuts were uneven: some hit hard, one barely cut the
  filament. The cut is the one move where the toolhead pushes against the
  frame: the stroke goes to `cut_pos_x` and comes straight back, with only
  0.4 mm beyond full actuation, and a softer position loop yields more under
  the blade's load. The cutter sensor only sees the lever come back, so the
  log shows nothing;
- back at 300, seven unload and load cycles cut cleanly and evenly, with no
  retry or motor error in the log.

The tool no longer goes below 300 when it tunes this gain. A change to it
has to be checked with real cuts, filament loaded. The depth the toolhead
reaches in a cut was not measured; the link to the gain rests on the cuts
heard and seen.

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
- Any effect on a printed part, beyond one vase cube with unchanged corners.
  The Y shaper on this printer went from MZV 40.0 to 43.2 Hz on 2026-12-24;
  with it `MOTOR_TUNING_RESONANCE` measured 0.6 % of vibration left with the
  values in use and 1.2 % with stock. No part printed with it yet.
- Why the current needed to accelerate is three to five times lower than the
  mass and the controller's plant gain suggest.
- The worn pulleys of this printer may shape some of these results.

## What this means for the plugin

The plugin measures ringing, cruise vibration, buzz and rest, and since this
day the electrical orders against speed (`MOTOR_TUNING_SWEEP`) and repeated
homing (`MOTOR_TUNING_HOMING`), both run on this printer. Its tuning still judges by ringing only, it has no homing check
before keeping a speed loop gain, and its three steps of 10 % per run cannot
reach the values kept here. A before/after comparison must take its sweeps
in turns, not hours apart. Those come next, then one command that runs
baseline, tuning, verification and a before/after report.

It had no resonance measurement either. Since 2026-12-24
`MOTOR_TUNING_RESONANCE` runs the resonance test on X and Y with the stock
values and the values in use, reports peak, vibration and the acceleration
a shaper allows at equal vibration left, and proposes the shaper frequency;
the automatic run ends with it.
