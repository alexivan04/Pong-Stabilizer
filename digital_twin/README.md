# OctoBouncer digital twin (MuJoCo)

A MuJoCo model of the rig built from the CAD, driven by **the real control code**:

- **Teensy:** the firmware in `teensy_code/src` is compiled unchanged for the PC
  (`firmware_host/`) and runs on a virtual clock in lock-step with the physics. It gets
  the same UART bytes as on the rig, and its step pulses drive the simulated motors.
- **Pi:** the camera is emulated (60 fps, 16.5 ms exposure, the measured 23-28 ms delay,
  pixel noise, radius bias). The pixel circle then goes through the real
  `ball_detector.py` tracker code (plausibility gate, Z from radius, medians,
  plate-centred mm).
- **Test protocol:** `sim_test_runner.py` runs `5_test_runner.py`'s phases with its own
  `Teensy` class and a simulated operator, and writes the same `test.csv`. So
  `analyze_tests.py` / `compare.py` measure the real and the simulated log the same way.

Conventions are the firmware's: arm angles in degrees above the low stop, M0..M3 as in
`main.cpp`, positions in mm from the plate centre with +X towards M0/M1 (right) and +Y
towards M0/M3 (back).

## Run

    pip install mujoco numpy opencv-python-headless matplotlib
    firmware_host/build.sh                 # also rebuilt automatically when teensy_code changes
    python twin.py                         # viewer; keys 0-6 = pattern (0 CENTER .. 4 cycle, 5/6 steps)
    python sim_test_runner.py --runs 1 --out sim_runs/test.csv.gz   # ~8.5 min sim, ~1 min wall
    python compare.py sim_runs/test.csv.gz # report metrics, real vs twin
    python calibrate.py static|dynamic|all # refit twin_params.json against the real log

In the viewer, double-click the ball and ctrl + right-drag to push it.

## Files

| File | What |
|---|---|
| `twin.py` | model corrections, stepper model, firmware binding, camera/Pi emulation, viewer |
| `twin_config.py` | every parameter, with its source (CAD, report, log, code, assumed, calibrated) |
| `twin_params.json` | values fitted by `calibrate.py` (override the defaults) |
| `firmware_host/` | Arduino/Teensy stand-ins (`shim/`), virtual clock (`host.cpp`), `build.sh` |
| `sim_test_runner.py` | the automated test protocol with a simulated operator |
| `compare.py` | `analyze_tests.py` metrics for a simulated log, next to `metrics.json` |
| `calibrate.py` | static fit (low stop, Z bias, delay) and dynamic grid search |
| `octobouncer*.xml`, `meshes/`, `build_model.py`, `holes.py` | the CAD-generated model (unchanged) |
| `sim.py` | the original generic demo (own PID, position-servo motors), kept for reference |

## What the twin corrects over the CAD model

- **Ball:** a thin shell (I = 2/3 m r²); MuJoCo's default solid sphere rolls ~19 % too fast.
- **Plate:** an 8 mm acrylic octagon (the CAD plate is 5 mm), 364 g. The four pivot
  brackets (PET-G, ~80 g) and the eight M4 screw heads at r = 95 mm are collision
  obstacles, so screw contacts happen where they do on the rig.
- **Masses:** PET-G density, plus an estimated 4 g of bearing/screws per arm joint.
  The moving parts total 713 g.
- **Low stops:** each arm has a hard stop. 0° is the stop, as in the firmware.
- **Steppers:** torque = T(speed) · sin(50 · (commanded − actual)). An overloaded motor
  falls into the next detent and loses 4 full steps (7.2°) at a time, as a real one does.
  Rotor inertia and damping are included.
- **Plate compliance:** four arms over-constrain the plate in one mode, the twist
  (saddle). Each pivot sits on a short slider: soft in twist (the plate flexes), stiff in
  heave and tilt.
- **Camera:** looks up (the generated model had it looking down). The exposure window
  averages the ball's motion, and blur is available as a parameter.

## Calibration (twin_params.json)

- **Static, from the start-up rise in the real log:** the real plate rises **2.16 mm per
  arm degree**. The twin's CAD geometry gives 2.1-2.3, so the geometry is right (the
  1.6 mm/deg in `docs/ball-tracking-and-control.md` is too low). The fit puts the low
  stop 16.2° below the level pose and finds the Pi's ball radius ~0.64 px too large
  (Z reads ~4 % short, and so do X/Y). A camera mount 24.5 mm off the CAD fits equally
  well but is not believable. A ruler measurement of the plate height would settle it.
  The Pi delay is sampled from the log (23-28 ms).
- **Dynamic, `calibrate.py dynamic`:** a coarse grid over the exposure timing, rolling
  resistance and holding torque, scored on the report's metrics.

The rig itself is not at full accuracy yet (the mounts in particular), so the real
metrics are a reference, not a target to match exactly. Results are in Results below.

## Results

Calibrated values: stop 16.2° below level, radius bias 0.64 px, exposure ending at the
frame timestamp, rolling resistance 0.3 mm, holding torque 1.0 Nm.

Holding torque turned out to be the parameter that decides whether the twin works.
At 0.45 Nm (a guess from the 1.5 A motor at 2.7 A drive) the arms lose steps on every
60 mm step and the ball is lost. From 0.8 Nm up the losses mostly stop, and 1.0 Nm
had none. The real rig holds the steps, so its motors give at least ~0.8 Nm in
practice.

Twin (2 seeds, `calibrate.py dynamic`) against the 25 Oct log:

| metric | real | twin |
|---|---|---|
| CENTER mean error [mm] | 2.27 | 0.38 |
| CENTER position noise [mm] | 0.33 | 0.22 |
| CENTER Z std / frame-to-frame std [mm] | 2.81 / 1.27 | 2.36 / 1.88 |
| CENTER plate height [deg] | 21.8 | 19.3 |
| Step rise 10-90 % / delay at 50 % [s] | 0.35 / 0.18 | 0.30 / 0.11 |
| Step overshoot [%] | 59 | 55 |
| Step settling to 3 mm, median [s] | 3.5 | 1.8 |
| Step remaining error [mm] | 1.8 | 3.0 |
| CIRCLE mean error [mm] / amplitude | 14.3 / 1.24 | 13.8 / 1.20 |
| STAR mean error [mm] / amplitude | 14.6 / 1.09 | 11.3 / 1.07 |
| FIGURE 8 mean error [mm] / amplitude | 16.5 / 1.29 | 13.7 / 1.21 |
| Tap peak deviation [mm] | 40.9 | 34.5 |
| Tap recovery to 5 mm [s] | 3.8 | 2.1 |
| Ball losses per run | 0.2 | 0 |
| Screw contacts per run | 15 | 1 |

The dynamics match well: overshoot, rise time and the pattern gains.

The twin is cleaner than the rig at rest and in recovery. It holds CENTER to 0.4 mm
where the rig manages 2.3 mm, it settles twice as fast, and it hits the screws less.
That is expected, because the twin has no play, no plate unevenness and no base tilt
(see Not modelled).

## What the twin shows about the rig

- **Four arms over-constrain the plate.** When the firmware clamps one arm (at 5° or
  40°), the arm targets ask for a twisted plate, and the motors are the softest part. In
  the twin this is the main way steps get lost: at start-up (height 5°, any tilt clamps
  the low arms), and in violent moves.
- **A lost-step offset larger than the integral's authority (~7°) parks the ball
  off-centre** with a level plate, until a re-home. That's the README's "ball rests
  off-centre" symptom.
- **Re-homing is borderline.** `REHOME_BELOW_DEG = 4` drives the field 4° past the
  stalled rotor, beyond half a detent period (3.6°). Gravity keeps the arm down in the
  twin, but an arm with little load can flip up one detent (~3° above the stop) and be
  zeroed there. 3° would be safe.
- **D kick on re-acquisition.** While the ball is missing, the firmware's smoothed
  position decays to 0. When the ball reappears, that smoothing produces a fake velocity,
  and the D term tilts the plate several degrees. Seeding the filter with the first
  measurement would avoid it.
- **D kick when a step starts.** The target's 120 mm/s ramp enters the D term at once
  (about 6° of tilt), by design.

## Not modelled

Joint play and backlash, PET-G arm flex beyond the twist mode, plate scratches and
unevenness, base tilt against gravity, lighting and detection failures, the real
image (detection is emulated from the true position). `holding_torque_nm`, the masses
of printed parts and the plate twist stiffness are estimates: weigh a plate and an arm,
and read the motor's datasheet torque.
