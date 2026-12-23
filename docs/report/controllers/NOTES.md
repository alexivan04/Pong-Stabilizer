# LQR and MPC controllers: design, twin tests and rig test (2026-12-22/23)

Material for the report. The report's "future developments" proposed LQR or MPC in
place of the PID. Both are now in the firmware (`teensy_code/src/modelControl.cpp`),
selectable at run time next to the PID. Sections 1–9 were done in the digital
twin, which runs the unchanged firmware sources as a host library. Section 10 is
the test on the rig (2026-12-23): a 57 min session, the three controllers
rotated through CENTER, CIRCLE, STAR and FIGURE 8 three times.

Scripts: `digital_twin/experiments/control/` (run from `digital_twin/` with its
venv). Data: `data/` (`summary_<variant>.json` are the final comparison,
`batch_<tag>.json` every batch, `safety/` the safety and switching runs). Figures:
`figures/`. Raw logs are in `digital_twin/sim_runs/ctrl/` (not in git).

## 1. The model (system identification, `sysid.py`)
The PID was run on the twin's CIRCLE, STAR and step patterns. Every 5 ms the
firmware's own tilt command (read from the host library), the arms' real tilt and
the ball's true position were recorded (`digital_twin/experiments/control/sysid_pid.npz`).
Fitted, per axis:

    x'' = -b * p,   p = the command after a dead time, through a first-order lag

| | x axis | y axis |
|---|---|---|
| b [mm/s² per deg of command] | 106.3 | 105.7 |
| dead time / lag | 5 ms / 34 ms | 5 ms / 34 ms |
| R² of the acceleration fit | 0.69 | 0.70 |

Plausibility: a rolling ball gets 5/7·g·sin θ, about 122 mm/s² per degree of plate
tilt; the command's degree is an arm-share degree, not exactly a plate degree.
The rest of the loop: a frame reaches the Teensy about 35 ms after the middle of
its exposure, at 60 frames/s; the control loop runs at 200 Hz.

## 2. The controllers (`design.py` → `teensy_code/include/controlGains.h`)
- **Limits:** the tilt vector (roll, pitch) is capped at 10° in LQR/MPC (section 9),
  and the per-axis −12…15° of the PID still applies.
- **Estimator** (runs in every mode, so a switch starts from a warm state): a
  Kalman filter on [x, v, d] per axis. d is a constant push: the plate's level
  error, rolling resistance. The tilt it predicts with is the one actually applied.
  The frame is 7 ticks old when it arrives, so the innovation is taken against the
  estimate of 7 ticks ago, and the correction is carried forward through the free
  motion.
- **LQR**: discrete LQR at 5 ms on [x − r, v − ṙ, p − p_ref, q − p_ref], where q is
  last tick's command (the dead time) and p_ref = (d − r̈)/b is the tilt that gives
  the ball the target's acceleration. The target's derivatives come from the
  pattern generator run ahead (a copy of it, `main.cpp` `targetStep`).
- **MPC**: 25 commands 20 ms apart (0.5 s), states [x, v, p] with the dead time
  folded into the lag, cost on the error to the previewed target, on the command
  away from p_ref, and on command changes; terminal cost from the Riccati solution;
  |u| ≤ 12°. The Hessian is fixed, so it is inverted offline: the unconstrained
  optimum is one matrix-vector product, and only when it breaks the limit do 25
  projected-gradient (FISTA) steps follow.
- **Firmware integration:** packet 10 selects the controller (0 PID, 1 LQR, 2 MPC);
  the Teensy echoes it on a change and every second; the GUI shows PID | LQR | MPC
  and `c` cycles it. BOUNCE always uses the PID (its plate is not the model's). The
  false-ball check uses the model's command as the "lean" in LQR/MPC. Level
  (e-stop, false ball) clears d as it clears the PID's integral.

## 3. How they were tested
`batch.py` runs the full test protocol (`sim_test_runner.py`, 509 s of simulated
time per run) for several designs × rig variants × seeds, each design on its own
firmware build. Metrics are the report's (`compare.py`), plus arm travel, arm
jitter, ball losses and lost steps (from the twin's stepper model).

| Variant | What it changes |
|---|---|
| nominal | the twin as calibrated against the rig |
| slow | +20 ms on the camera-to-Teensy latency |
| noisy | pixel noise 0.48 px, radius noise 0.7 px (rig-like detector noise) |
| rolling | rolling resistance 1.5 mm (an uneven, sticky plate) |
| weak | holding torque 0.25 Nm (steppers lose steps sooner) |

## 4. Results: PID vs LQR vs MPC
Final design (section 7): b × 1.3, r 20, d_drift 1000, tilt vector capped at 10°.
Batch `final4` (`batch_final4.json`): 3 seeds per cell, 45 runs, all on the same
firmware build. PID / LQR / MPC:

| Variant | CIRCLE mm | STAR mm | FIGURE 8 mm | Step overshoot % | Step settling s | Tap recovery s | Arm travel °/s |
|---|---|---|---|---|---|---|---|
| nominal | 10.6 / 2.3 / 2.2 | 7.5 / 6.6 / 3.7 | 11.7 / 3.0 / 3.0 | 49 / 31 / 14 | 1.30 / 2.08 / 1.35 | 1.77 / 1.46 / 1.49 | 5.9 / 5.9 / 5.7 |
| slow | 11.4 / 2.9 / 2.8 | 8.2 / 7.0 / 3.9 | 12.2 / 3.3 / 3.2 | 58 / 38 / 16 | 1.73 / 1.98 / 1.42 | 1.83 / 1.39 / 1.46 | 6.2 / 6.0 / 5.7 |
| noisy | 10.7 / 2.5 / 2.5 | 7.8 / 6.9 / 4.4 | 11.9 / 3.3 / 3.2 | 50 / 32 / 16 | 3.85 / 3.97 / 4.41 | 2.15 / 1.64 / 1.57 | 12.9 / 13.4 / 13.1 |
| rolling | 14.9 / 12.0 / 12.6 | 8.6 / 8.5 / 7.8 | 13.0 / 12.1 / 12.6 | 7 / 10 / 9 | 0.93 / 2.09 / 2.44 | 1.29 / 1.64 / 1.72 | 5.5 / 6.5 / 6.4 |
| weak | 10.5 / 2.4 / 2.4 | 7.3 / 6.7 / 3.9 | 11.5 / 3.1 / 3.1 | 49 / 32 / 14 | 1.29 / 2.08 / 1.35 | 1.78 / 1.45 / 1.48 | 5.7 / 5.7 / 5.5 |

No ball losses and no lost steps in any of the 45 runs. CENTER holds 0.3–1.0 mm
for all three (the twin's CENTER error is mostly camera noise). For scale, the rig's
own PID campaign: CIRCLE 14.2, STAR 14.6, FIGURE 8 16.5 mm, overshoot 59 %. The
twin's PID is somewhat better than the rig's, so the absolute numbers on the rig
will be worse; the ratios are the claim.

`figures/tracking_by_variant.png`: mean distance from the target on the three
patterns, per variant (the dashed line is the rig's own PID result from the test
campaign). `figures/step_nominal.png`: the STEP_X response. `figures/paths_*.png`:
the ball's path on CIRCLE and FIGURE 8.

What the numbers say:
- On curved paths the model controllers remove most of the PID's error: the PID's
  error is an outward swing (amplitude 1.19, the ball runs wide), which the
  feed-forward of the target's acceleration cancels (amplitude 1.01).
- The MPC sees the step coming (preview), so it starts early and barely overshoots;
  the LQR only sees the jump when it happens.
- Rolling resistance is the hardest case for them: the estimated push d has to
  track a force that changes with the ball's speed. They still beat the PID on the
  patterns, but settle a step more slowly.
- With the 10° cap the arms work no harder than under the PID (arm travel within
  ±5 %, except +18 % on the rolling plate). Before the cap they did, and lost steps.
- Rolling: the PID settles a step faster (0.9 s against 2.1–2.4 s) and recovers from
  a tap faster; the model controllers' d estimate lags the resistance.

## 5. Tuning (`batch_tune1.json`)
Weights on position 1, speed 0.01; command weight r and the MPC's slew weight
varied (nominal, one seed):

| Design | LQR CIRCLE / STAR mm | MPC CIRCLE / STAR mm | Note |
|---|---|---|---|
| r = 8 | 1.2 / 4.2 | 1.4 / 1.6 | lost steps on many runs (rob1) |
| r = 20 | 1.8 / 5.2 | 2.0 / 2.4 | **chosen** |
| r = 50 | 2.6 / 6.3 | 2.9 / 3.5 | |
| slew 0.5 / 8 (MPC) | | 2.0 / 2.8, 2.0 / 1.8 | little effect |

## 6. The level-error estimate (d_drift)
How fast d may change is the Kalman filter's process noise on d.
- With 200 mm/s³ (the first choice) the rolling variant was worse than the PID:
  CIRCLE 18 mm against 15.
- Sweep (`batch_rob1.json`, `batch_dsweep.json`, rolling variant, CIRCLE mm, LQR / MPC):

  | d_drift | 200 | 300 | 500 | 1000 | 3000 | 10000 |
  |---|---|---|---|---|---|---|
  | rolling | 17.9 / 18.7 | 17.3 / 17.8 | 15.2 / 15.9 | 10.7 / 11.4 | 5.5 / 5.8 | 84 / 82 (lost) |
  | ball losses | 0 | 0 | 0 | 0 | 1–2 per run | many |

- 3000 tracks better still, but loses the ball; 10000 is unstable (and two of its
  runs never left WAIT_BALL; `batch.py` now caps a run at 1500 s). **1000 chosen.**

## 7. Model mismatch: the gain margin
The rig's b is only known through the twin. A design for a b that is wrong by a
factor tests what an error in the model does (`design.py --b`: the design believes
b is that times the identified one, so the plant is 1/that of the model).

`figures/margin.png` (`margin.py`, data `margin_linear.json`): the band of
true/design b where the LQR loop is stable on the linear model alone, against
d_drift, with the twin's runs over it. A faster d estimate narrows the band from
above: at 1000 the linear loop tolerates a plant up to 1.71× stronger than
designed (0.33× weaker).

In the twin the limit came sooner, and not as an oscillation: with a design at the
identified b (×1.0) and no tilt cap, a plant 1.43× stronger (design ×0.7) lost the
ball in both controllers with ~9000 lost steps. Higher effective gain → the arms
are driven at full lean → the steppers stall. A plant 2× weaker (design ×2) was
fine, only slower (overshoot 34–48 %).

So the design is centred instead: **it assumes b × 1.3.** Twin runs with the final
design (cap included), design scale relative to the identified b:

| Design scale | 0.78 | 0.91 | 1.0 | **1.3** | 2.6 |
|---|---|---|---|---|---|
| = rig b this many times the design's | 1.28 | 1.10 | 1.0 | | 0.38 |
| ball losses (LQR, MPC; 2 seeds) | 0, 0 | 0, 0 | 0, 0 | 0, 0 (3 seeds × 5 variants) | 0, 0 |
| CIRCLE mm (LQR / MPC) | 1.6 / 1.7 | 1.5 / 1.6 | 1.7 / 1.6 | 2.3 / 2.2 | 4.7 / 4.9 |
| step overshoot % | 14 / 4 | 19 / 4 | 22 / 6 | 31 / 14 | 54 / 44 |

In terms of the rig: with the design at 1.3, its real b may be anywhere from 0.5 to
1.67 times the twin's identified 106 mm/s²/deg without losing the ball in the twin.
The price is the step overshoot (6 → 14 % for the MPC, 22 → 31 % for the LQR) and
0.6 mm on the circle. Once the rig's b is measured, the design can move back
toward 1.0.

## 8. Safety and mode switching (`scripts/`, `data/safety/`)
| Test | PID | LQR | MPC |
|---|---|---|---|
| False ball (static blob, no ball) | caught, 12 FALSE_BALL; max 11.9° arm spread; level after | caught; max 15.9°; one arm 1 step low after (see 9) | caught; max 15.7°; same |
| Real ball from 60, 50, 64, 12, 11, 90 mm (CENTER held) | ≤ 1 mm after 5 s each; never flagged | same | same |
| Fresh start from (12, 0), (0, 11), (90, 0), (−70, 30), then CIRCLE / STAR / FIGURE 8 20 s each | on the plate, never flagged | same | same |
| E-stop while balancing, ball 50 mm off | level within 0.5 s | level within 0.5 s | level within 0.5 s |
| E-stop during BOUNCE | run ends, level | same | same |
| BOUNCE 30 s with the controller selected, then CENTER | ball within 3 mm, back to 0.3 mm | 5 mm, 0.4 mm | 4 mm, 0.5 mm |
| Switching every 3 s, CENTER and CIRCLE, all six pairs | — | arm motion per 25 ms 0.04–0.18° after a switch, as before it; no jump | same |

- The model controllers lean harder at a false ball before it is caught (to their
  cap on a 54 mm error; the PID to about 6°). It is still caught in the same 0.6 s.
- Final-firmware runs: `data/safety/final/`; earlier ones (before the cap and the
  1.3 design) in `data/safety/`.
- The e-stop's 0.5 s ease to level lost one full step (64 microsteps) on one arm in
  some runs, under the PID as well as the MPC: it depends on what the arms were
  doing when the stop came, not on the controller.

## 9. What failed, and what was fixed on the way
- **C float literals:** the first generated header wrote `0f`, which does not
  compile; `design.py` writes literals with `fl()` now.
- **Stale firmware in reused workers:** the host library keeps its state and its
  thread while loaded, so a reused process ran the previous run's firmware
  (spurious ball losses and lost steps). Fixed with one fresh process per run.
- **Build cache keyed by name:** a cached build named "default" was reused after
  the design defaults changed, so the first "final" LQR/MPC numbers were from an old
  design. The cache key is now a hash of the design string, the design script and
  the firmware sources.
- **A ball-loss "bug" that was the test:** a chain of ball placements lost the ball
  under all three controllers (also seen in the e-stop notes). It was the start-up
  default pattern, CYCLE_ALL, switching to CIRCLE after 25 s, so the later
  placements dropped the ball onto a moving target. Pinned to CENTER, every
  placement centres to ≤ 1 mm (`scripts/chain_diag.py`, `data/safety/real_*`).
- **Dropped frames:** for a frame without the ball, `main.cpp` sends the target to
  the centre. The PID doesn't feel it (its position goes to the centre too), but the
  model controllers chased a 50 mm jump from where they estimated the ball, which
  showed as inward loops on the circle. They now keep the last target for up to
  100 ms of loss. The averages barely moved (dropouts are rare).
- **Lost steps after a push:** after the 1.3 design, 64–256 microsteps were still
  lost in some runs, never under the PID. `batch.py` was made to record when
  (`lost_events`): every time in the tap test, with the arms spread 9°–39°. The
  model controllers answer a push with full lean on both axes at once (12° per
  axis is 17° diagonally), and an arm loaded that way slips. Tried:
  - a limit on the command's rate (`--u-rate` 60–240 °/s): no effect (the fake
    ball case lost the same 64 microsteps at every rate);
  - a cap on the tilt vector's length (`--u-norm`, `batch_limits.json`): at 10° or
    8°, no lost steps in 18 runs (nominal, rolling, weak), with the same tracking.
    **10° chosen.**
- **Known limit:** a false ball seen right at start-up, while the plate is still
  at its lowest, under LQR/MPC: the lean towards it loses one full step on one arm
  before the check catches it (also with the cap). The PID's smaller lean doesn't.
  A real ball started 60–90 mm off centre loses nothing.
- **Parallel twin starts** rebuilt the firmware library over each other ("file too
  short"); `twin.py` now builds under a lock into a temporary file.

## 10. On the rig (2026-12-23, `data/rig/`, `scripts/rig_suite.py`, `scripts/rig_analyse.py`)

**Setup.** Firmware with the final design flashed 2026-12-23 (previous hex kept on
the Pi as `~/firmware_before_ctl.hex`). First a short hand check: LQR and MPC
selected with `c` from the dashboard, ball on CENTER, the patterns cycling: no
loss, the Teensy confirmed every switch. Then the measured session.

**Method.** The normal dashboard (`4_gui_track_w_mode.py`) kept running the whole
time; nothing was restarted and nobody touched the ball. `rig_suite.py`, next to it on
the Pi:
- presses the dashboard's keys itself: it writes the same `k <code>` lines the
  window process sends up its key pipe, through `/proc/<pid>/fd/<n>`;
- reads every frame's state (ball, target, pattern, the controller the Teensy
  confirms) from the mirror relay's UDP stream, at the full 60 fps;
- logs the Teensy's USB log lines (MPC solve time, faults).

The protocol had 3 rounds. In each, every controller ran once, the order rotated
(PID LQR MPC / LQR MPC PID / MPC PID LQR) so drift over the hour (warming motors,
dust on the ball) falls on all three alike. One block:
- CENTER 30 s;
- then CIRCLE, STAR and FIGURE 8 for 90 s each, each one after 15 s of CENTER.

Metrics are those of the PID campaign (`docs/report/tests/analyze_tests.py`, whose
helpers are imported):
- **error:** ball to target over the steady part, from 20 s to the end of each
  pattern; for CENTER, from 5 s;
- **lag:** the time shift that best lines up ball and target;
- **amplitude:** the ball's mean radius over the target's;
- **shape:** the ball's distance to the ideal path, whatever the lag.

**External events.** The ball was lost twice, 50 min in, both times during the
last LQR block (round 3). Both times the room light was switched off. The camera
looks up through the plate at the ceiling light, so it can no longer see the ball.
The suite then went to PID on CENTER, waited for the ball, and ran the block again
from its start. The two cut-short attempts are left out of every number (they are
drawn pale in the timeline); the block's third, complete attempt counts. Every
controller therefore has 3 complete runs of every pattern. Apart from that, the
ball was seen in every frame: 99.5 % over the whole session, with the two
light-off spans included. There were no other ball losses and no e-stops. The only
Teensy faults were two "End byte mismatch" messages, each a single corrupt UART
packet, both while the light was off. The longest MPC solve was 525 µs, and LQR's
69 µs, of the 5000 µs tick.

**Results** (mean of 3 runs ± sd between runs, mm; `data/rig/summary_rig.json`,
`summary_rig.txt`):

| | PID | LQR | MPC |
|---|---|---|---|
| CENTER, holding | 2.9 ± 0.8 | **2.1 ± 0.7** | 3.3 ± 0.8 |
| CIRCLE | 11.6 ± 0.4 | **5.5 ± 0.1** | 5.7 ± 0.2 |
| STAR | 11.4 ± 0.3 | 11.1 ± 0.6 | **8.5 ± 0.2** |
| FIGURE 8 | 16.7 ± 0.6 | **6.3 ± 0.5** | **6.3 ± 0.2** |
| 95th percentile: CIRCLE / STAR / FIG 8 | 16.6 / 23.9 / 31.8 | 10.2 / 22.3 / 12.6 | 10.9 / 17.8 / 12.7 |
| amplitude: CIRCLE / STAR / FIG 8 | 1.21 / 1.07 / 1.29 | 1.06 / 1.05 / 1.08 | 1.07 / 1.03 / 1.08 |
| shape error: CIRCLE / STAR / FIG 8 | 10.4 / 7.3 / 12.8 | 3.9 / 6.9 / 4.5 | 4.2 / 5.4 / 4.7 |
| lag: CIRCLE / STAR / FIG 8, ms | −67 / 78 / 17 | −17 / 67 / −11 | −28 / 61 / −6 |

What the rig shows:
- **CIRCLE and FIGURE 8:** LQR and MPC halve the PID's error on CIRCLE (−52 %,
  −50 %) and cut FIGURE 8 by 62 %. The PID's ball runs 21 % (circle) and 29 %
  (figure 8) wider than the path. That overshoot of the curve is most of its
  error: with the lag taken out it only falls from 11.6 to 10.7 mm on CIRCLE. LQR and MPC stay within
  6–8 % of the path's size.
- **STAR:** only MPC gains (−25 %). It sees the corners coming (its 0.5 s horizon
  holds the target ahead). LQR is no better than the PID here (−3 %): like the
  PID, it overshoots each point; in the paths figure the ball runs up to 80 mm
  out on the 60 mm top point.
- **CENTER:** all three hold 2–3 mm. LQR is the tightest and MPC the loosest, by
  about 1 mm. The spread from run to run (± 0.7–0.8) is as large as the
  differences between controllers, so this is noise rather than a ranking.
- **Run to run:** the controllers repeat closely. The sd between the 3 runs is
  0.1–0.6 mm on the patterns, against differences of 3–10 mm between
  controllers.

**Twin vs rig.** The twin got the ranking right, but not the size of the gain:

| mean error, mm | PID twin → rig | LQR twin → rig | MPC twin → rig |
|---|---|---|---|
| CIRCLE | 10.6 → 11.6 (×1.1) | 2.3 → 5.5 (×2.4) | 2.2 → 5.7 (×2.6) |
| STAR | 7.5 → 11.4 (×1.5) | 6.6 → 11.1 (×1.7) | 3.7 → 8.5 (×2.3) |
| FIGURE 8 | 11.7 → 16.7 (×1.4) | 3.0 → 6.3 (×2.1) | 3.0 → 6.3 (×2.1) |

What that means:
- **PID:** its CIRCLE is within 10 % of the twin's prediction, which is expected:
  the twin was fitted on PID logs.
- **LQR and MPC:** their errors are about twice the twin's. They lean on the model
  (the plate-to-ball gain b, the delay) far more than the PID does. In the twin
  the model is exact, apart from the deliberate 1.3× margin on b (section 7). On
  the rig, whatever the model leaves out remains:
  - stiction of the steppers and the gearbox backlash;
  - the plate not being perfectly flat;
  - the ball's rolling resistance.
  The PID's own error is set by its slow integral and its overshoot, so those
  things change it less.
- **Improvement over the PID:** the predicted gain was −78 % (CIRCLE) and −74 %
  (FIGURE 8); the rig gave about −50 % and −62 %.
- **What would close the gap:** a re-identification from these rig logs (the
  frames carry target, ball and controller). The model would then come from LQR
  data too, not just from PID data.

**Figures.**
- `figures/rig_tracking.png`: mean error per pattern and controller, with each
  run as a dot.
- `figures/rig_error_cdf.png`: share of frames within a given distance of the
  target, all runs pooled.
- `figures/rig_paths.png`: the ball's path over the steady part of the median
  run, against the ideal path.
- `figures/rig_timeline.png`: the whole session, the 2 s mean error coloured by
  controller; the light-off spans are shaded.
- `figures/rig_vs_twin.png`: the twin's prediction next to the rig measurement.

**Not done on the rig yet.**
- The step tests (STEP_X / STEP_Y) and the taps: they need someone at the rig to
  tap the ball. `5_test_runner.py --controllers pid,lqr,mpc` (it now logs the
  controller too) covers them.
- The safety cases (false ball, e-stop) under LQR / MPC.

## Reproduce
```sh
cd digital_twin
python experiments/control/sysid.py experiments/control/sysid_pid.npz
python experiments/control/design.py                      # controlGains.h
python experiments/control/batch.py final --variant nominal --variant slow --variant noisy --variant rolling --variant weak --seeds 0,1,2
python experiments/control/tabulate.py final ../docs/report/controllers/data/batch_final.json
python experiments/control/margin.py ../docs/report/controllers/figures/margin.png
```
Rig session (on the Pi, the dashboard and `tools/mirror_relay.py` running, ball on CENTER):
```sh
python3 rig_suite.py --rounds 3 --pattern-s 90            # ~52 min, writes ~/ctl_suite/<stamp>/
# on the PC, with the session copied into data/rig/<stamp>/:
python3 scripts/rig_analyse.py data/rig/20261223_111326 --lost-cause "room light switched off" \
    --json data/rig/summary_rig.json > data/rig/summary_rig.txt
```
