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
    python twin.py                         # viewer; keys 0-7 = pattern (0 CENTER .. 4 cycle, 5/6 steps, 7 BOUNCE),
                                           # 8 take the ball off, 9 put it down 40 mm off centre
    python sim_test_runner.py --runs 1 --out sim_runs/test.csv.gz   # ~8.5 min sim, ~1 min wall
    python sim_test_runner.py --runs 1 --controller mpc --out sim_runs/mpc.csv.gz   # or lqr
    python compare.py sim_runs/test.csv.gz # report metrics, real vs twin
    python calibrate.py static|dynamic|all # refit twin_params.json against the real log
    TWIN_FW_LIB=/path/libfw.so python ...  # run on another firmware build (no auto-rebuild)

In the viewer, double-click the ball and ctrl + right-drag to push it.

### Live mirror of the rig

    python mirror.py                       # the twin follows the running rig (Pi at 192.168.0.136)

On the Pi, `tools/mirror_relay.py` (in `pi_code/ball_tracking`) starts at boot
(`~/.config/autostart/mirror_relay.desktop`, log `~/mirror_relay.log`); it also
appends the Teensy's USB log to `~/teensy_usb.log`. Stop it before flashing:
`pkill -f "^/usr/bin/python3 tools/mirror_relay.py"`. The Pi's Wi-Fi power saving
is off (`nmcli ... 802-11-wireless.powersave 2`): with it on, ~40 % of the frames
and step samples were lost in bursts of up to 1.7 s, and the bounces fell apart.
The firmware streams the four arms' step pulses on USB every 5 ms; they drive the
twin's motor model, so its arms and plate move as the real ones are commanded (exact
while no steps are lost: the rig is open loop). The blue ball is where the camera sees
it on the plate. In BOUNCE its height is drawn as gravity arcs from one impact to the
next, not the camera's per-frame height, which scatters about ±30 mm and reads high.
While the ball is locked to the plate's rhythm (hop rate within 12 % of the
plate's), it lands once per plate cycle. The impacts are then the twin's plate
cycles, at the ball's phase from a fit over the last 3 s of frames, so every arc is
one period long and as high as gravity makes it. Otherwise the impacts come from the
dips in the camera's height, and a faint ball shows the camera alone. Each arc starts
and ends on the twin's plate. Tests and figures: `docs/report/twin_mirror/NOTES.md`.
The scene runs 0.3 s behind the rig (`--delay`), so the
next impact is already seen when an arc is drawn.
Without the stream (older firmware) the plate stays level and only the ball moves.

`python fake_rig.py` plays a simulated rig into it (`mirror.py --pi 127.0.0.1 --port
5006`) with the true poses: the mirror's error is on screen (2026-12: plate 0.6 mm,
tilt 0.01 deg; ball in flight 5.4 mm mean against 7.5 mm for the camera alone,
though an impact the camera misses still gives one arc too tall).

## Files

| File | What |
|---|---|
| `mirror.py`, `fake_rig.py` | live mirror of the rig, and a simulated rig to test it |
| `twin.py` | model corrections, stepper model, firmware binding, camera/Pi emulation, viewer |
| `twin_config.py` | every parameter, with its source (CAD, report, log, code, assumed, calibrated) |
| `twin_params.json` | values fitted by `calibrate.py` (override the defaults) |
| `firmware_host/` | Arduino/Teensy stand-ins (`shim/`), virtual clock (`host.cpp`), `build.sh` |
| `sim_test_runner.py` | the automated test protocol with a simulated operator |
| `compare.py` | `analyze_tests.py` metrics for a simulated log, next to `metrics.json` |
| `calibrate.py` | static fit (low stop, Z bias, delay) and dynamic grid search |
| `experiments/bounce.py` | prototype of controlled vertical bouncing (Kalman filter on height) |
| `experiments/bounce_fw.py` | the firmware's BOUNCE (`teensy_code/src/bounce.cpp`) on the twin, with rig-like errors (camera tilt, height scale, frame age, a sideways throw); `pattern_on_s` runs it as a pattern of the normal firmware |
| `experiments/launch_test.py` | launch-only runs (the plate's throw) on the twin |
| `experiments/dry_run.py` | the firmware's ball-free dry runs (`teensy_code/src/dryRun.cpp`) on the twin: arm lag, lost steps, DIR errors, plate bend and leg push |
| `experiments/control/` | the LQR / MPC: `sysid.py` (fits the model from PID runs), `design.py` (gains into `teensy_code/include/controlGains.h`), `batch.py` (many runs: designs × rig variants × seeds, each on its own firmware build), `tabulate.py` / `compare_ctrl.py` (metrics), `margin.py` (gain margin of the linear loop), `plot_*.py`. Results: `docs/report/controllers/NOTES.md` |
| `experiments/record_playback.py` | records the firmware balancing a ball on the twin into `teensy_code/include/playbackData.h`, which the playback dry run replays on the rig |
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
- **Steppers:** torque = T(speed) · sin(50 · (commanded − actual)), with T = 0.4 Nm
  (the 1.5 A motor overdriven at 2.7 A; an estimate). An overloaded motor falls into the
  next detent and loses 4 full steps (7.2°) at a time, as a real one does. Electrical
  damping acts on the rotor's speed relative to the field (the DM556's anti-resonance);
  without it the rotor rang around the field at ~20 Hz.
- **Gearbox and metal arms (since Dec 2026):** a 5:1 planetary gearbox per motor multiplies the
  stepper's torque (x 0.9 efficiency) and stiffness at the arm, divides its speed, and reflects the
  rotor's inertia x 25; a slip now costs 1.44° of arm. Backlash is not modelled (the plate's weight
  keeps the teeth on one side). The arms are aluminium (assumed: half the printed parts' volume,
  stiffer sideways); weigh one to replace the estimate. The rotor's field damping is joint damping
  (implicit), since through the gearbox it is too stiff for an explicit term.
- **DM556 DIR setup time:** the driver needs DIR stable 5 µs before the STEP edge. The
  firmware host times every pin write (inside the ISR too), and a pulse with DIR changed
  later than that moves in the old direction, as on the rig.
- **Plate compliance:** four arms over-constrain the plate in two ways. Twist (saddle):
  each pivot sits on a short slider along the plate normal, soft in twist, stiff in heave
  and tilt. Yaw: each leg is a planar linkage, stiff sideways, so a tilt about a diagonal
  asks the X legs and the Y legs for opposite yaws (~0.4 mm at 7°). Rigid, that put
  ~0.2 Nm of internal load on the motors; a sideways slider per leg (1 N/mm, the arms
  bending and the joints' play) removes it.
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
- **Dynamic, `calibrate.py dynamic`:** a coarse grid over the exposure timing and rolling
  resistance, scored on the report's metrics. The holding torque comes from the motor,
  not from the fit.

The rig itself is not at full accuracy yet (the mounts in particular), so the real
metrics are a reference, not a target to match exactly. Results are in Results below.

## Results

Calibrated values: stop 16.2° below level, radius bias 0.64 px, exposure ending at the
frame timestamp, rolling resistance 0.3 mm. Holding torque 0.4 Nm (motor estimate).

Twin (2 seeds, `sim_test_runner.py`, with the D-kick and DIR fixes in the firmware)
against the 25 Oct log:

| metric | real | twin |
|---|---|---|
| CENTER mean error [mm] | 2.27 | 0.9 |
| CENTER position noise [mm] | 0.33 | 0.22 |
| CENTER Z std / frame-to-frame std [mm] | 2.81 / 1.27 | 2.36 / 1.88 |
| CENTER plate height [deg] | 21.8 | 19.7 |
| Step rise 10-90 % / delay at 50 % [s] | 0.35 / 0.18 | 0.29 / 0.13 |
| Step overshoot [%] | 59 | 53-55 |
| Step settling to 3 mm, median [s] | 3.5 | 2.5 |
| Step remaining error [mm] | 1.8 | 0.6 |
| CIRCLE mean error [mm] / amplitude | 14.3 / 1.24 | 11.2 / 1.22 |
| STAR mean error [mm] / amplitude | 14.6 / 1.09 | 6.6 / 1.06 |
| FIGURE 8 mean error [mm] / amplitude | 16.5 / 1.29 | 11.9 / 1.24 |
| Tap peak deviation [mm] | 40.9 | 27-34 |
| Tap recovery to 5 mm [s] | 3.8 | 1.6-2.4 |
| Ball losses per run | 0.2 | 0 |
| Screw contacts per run | 15 | 1-2 |

The dynamics match well: overshoot, rise time and the pattern gains.

The twin is cleaner than the rig at rest and in recovery: it holds CENTER to under 1 mm
where the rig manages 2.3 mm, it settles faster, and it hits the screws less. That is
expected, because the twin has no play, no plate unevenness and no base tilt (see Not
modelled).

## What the twin shows about the rig

- **Four arms over-constrain the plate.** When the firmware clamps one arm (at 5° or
  40°), the arm targets ask for a twisted plate, and the motors are the softest part:
  at start-up (height 5°, any tilt clamps the low arms), and in violent moves.
- **A lost-step offset larger than the integral's authority (~7°) parks the ball
  off-centre** with a level plate, until a re-home. That's the README's "ball rests
  off-centre" symptom.
- **Re-homing is borderline.** `REHOME_BELOW_DEG = 4` drives the field 4° past the
  stalled rotor, beyond half a detent period (3.6°). Gravity keeps the arm down in the
  twin, but an arm with little load can flip up one detent (~3° above the stop) and be
  zeroed there. 3° would be safe.
- **The motors carry ~0.18 Nm of gravity** (178 g per arm on a ~0.1 m crank) all the time,
  against ~0.25-0.4 Nm available. The twin keeps the ball down to ~0.25 Nm, but slips
  then (at start-up mostly). Little margin is left for violent moves.
- **Stepping speed is not the problem.** Balancing never moves an arm faster than
  ~110°/s (~1000 microsteps/s, a tenth of the 10000 limit); halving the limit or adding a
  braking curve changed nothing.
- **DIR was set too late (fixed).** The firmware set DIR 250 ns before the STEP edge; the
  DM556 needs 5 µs, so the first pulse after every reversal went the old way. The errors
  cancel at the next reversal, so they don't add up, but they act like 2 microsteps of
  backlash: fixing it halved the twin's CENTER error (0.9 → 0.47 mm) and reduced slips at
  0.25 Nm. DIR is now set one 20 µs tick before the step.
- **D kick on re-acquisition (fixed).** While the ball was missing, the smoothed position
  decayed to 0, and when the ball came back the smoothing looked like a fast move to the
  D term: 8-10° of tilt for a ball put down 40 mm off centre, often overshooting. The
  filters now restart from the first measurement: ~4° (the P term alone).
- **D kick when a step starts.** The target's 120 mm/s ramp enters the D term at once
  (about 6° of tilt), by design.

## Not modelled

Joint play and backlash, PET-G arm flex beyond the twist mode, plate scratches and
unevenness, base tilt against gravity, lighting and detection failures, the real
image (detection is emulated from the true position), the motors' electrical resonance
beyond the damping term. `holding_torque_nm`, the masses of printed parts, the twist and
sideways leg stiffness are estimates: weigh a plate and an arm, and read the torque off
the motor's label.

One twin per process: the firmware library is loaded once and keeps its state.
