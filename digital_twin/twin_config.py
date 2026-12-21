"""
Parameters of the digital twin, with where each value comes from.

    CAD         from the STEP assembly (octobouncer*.xml, meshes/)
    report      docs/report/main_english.tex
    log         the real test log, docs/report/tests/data/test_*.csv.gz
    code        the firmware / Pi code (read at run time where possible)
    assumed     a reasonable value nobody has measured yet: replace when known
    calibrated  fitted by calibrate.py against the real log (twin_params.json)

calibrate.py writes the fitted values to twin_params.json; load_params() puts
them over these defaults. Edit DEFAULTS for things you measured yourself.
"""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
PI_CODE = os.path.join(REPO, "pi_code", "ball_tracking")
REAL_LOG = os.path.join(REPO, "docs", "report", "tests", "data", "test_20261025_154451.csv.gz")
PARAMS_FILE = os.path.join(HERE, "twin_params.json")

DEFAULTS = dict(
    model="octobouncer_simple.xml",   # same arms/plate/ball as the full model, simpler base
    timestep=0.0005,                  # s

    # ---- plate --------------------------------------------------------------
    plate_thickness_mm=8.0,           # report (8 mm acrylic); the CAD plate is only 5 mm
    plate_circumradius_mm=116.4,      # CAD: octagon corners (flats at 107.5 mm, facing the legs)
    plate_top_area_mm2=38184.0,       # CAD: top face of the plate, holes and notches removed
    acrylic_density=1.19,             # g/cm3, PMMA
    printed_density=1.27,             # g/cm3, PET-G printed solid (assumed: weigh a part to check)
    bracket_volume_cm3=63.3,          # CAD: the four pivot brackets on the plate rim
    screw_radius_mm=95.2,             # CAD: M4 holes, 2 per leg, +-10 mm either side of the leg axis
    screw_head_d_mm=7.0,              # assumed: M4 socket head
    screw_head_h_mm=4.0,              # assumed
    hardware_per_joint_g=4.0,         # assumed: bearing + screw + nut per arm joint (4 per arm)
    # The arms (crank, coupler, link) are metal since Dec 2026, PET-G before. Assumed:
    # aluminium, cut to the printed parts' outline at ~half their thickness (a printed
    # arm is stacked 3 mm plates). Weigh one arm to replace this estimate.
    arm_density=2.70,                 # g/cm3, aluminium (PET-G arms: printed_density)
    arm_volume_scale=0.5,             # metal part volume / printed part volume, assumed
    # Compliance where each arm holds the plate (a slider along the plate normal).
    # Four arms over-constrain the plate: if one arm is clamped while the others
    # tilt, they ask for a twisted plate. The real plate twists (8 mm acrylic on
    # four corners, ~4 N/mm by plate theory) and the PET-G arms flex; a rigid
    # model puts the whole mismatch on the motors and they lose steps.
    plate_twist_n_mm=4.0,             # assumed (estimate above): the twist mode
    arm_stiffness_n_mm=200.0,         # assumed: heave and tilt modes (metal arms; 50 with PET-G)
    # Each leg is a planar linkage, stiff sideways (tangentially) where it holds
    # the plate, so four legs over-constrain the plate's yaw too: a tilt about a
    # diagonal asks the X legs and the Y legs for opposite yaws (~0.4 mm each at
    # 7 deg). Rigid, that cost ~0.2 Nm per motor; the real arms bend sideways
    # and the joints have play. Metal arms hardly bend, so the play is most of it.
    leg_shear_n_mm=4.0,               # assumed: metal arms plus joint play (PET-G arms: 1.0)

    # ---- ball ---------------------------------------------------------------
    ball_radius_mm=20.0,              # report
    ball_mass_g=2.7,                  # standard 40 mm ball
    friction=0.6,                     # sliding, ball on acrylic (assumed; the ball rolls, rarely slides)
    rolling_mm=0.1,                   # calibrated: rolling resistance (MuJoCo rolling friction, length)
    restitution=0.85,                 # assumed, ping-pong ball on acrylic; only matters for bouncing
    contact_hz=100.0,                 # contact stiffness as a natural frequency (soft, stable at 0.5 ms)

    # ---- arms and low stop ----------------------------------------------------
    # Angles are degrees above the mechanical low stop, like the firmware. The stop
    # is set relative to the pose in which equal arm angles give a level plate.
    stop_deg_below_level=22.0,        # calibrated from the plate rise at start-up (log)
    arm_upper_limit_deg=70.0,         # assumed; the firmware never goes past 40
    # Firmware motor -> direction in the camera frame (code: M0 right-back,
    # M1 right-front, M2 left-front, M3 left-back; +X = right, +Y = back).
    motor_dirs=[[1, 1], [1, -1], [-1, -1], [-1, 1]],
    motor_pins=[[8, 7], [4, 3], [6, 5], [10, 9]],   # code: (step, dir) for M0..M3
    motor_up_sign=[-1, 1, -1, 1],     # code: up = negative steps on M0/M2, positive on M1/M3
    # Camera +X axis as an angle in the CAD frame. The legs are on the CAD axes
    # and on the camera diagonals (the screw contacts are on the diagonals), so
    # it is 45 deg off; which of the four 90 deg choices is real is not known
    # (assumed), and the CAD legs are near enough symmetric for it not to matter.
    camera_x_deg=45.0,

    # ---- steppers (NEMA 17, DM556 at 1/16) ----------------------------------
    # Motor: Robofun "Nema17 1.5A, 200 pasi" (report), no torque given; ~34 mm
    # body, so ~0.25-0.3 Nm at 1.5 A. The DM556 runs it at 2.7 A RMS (over its
    # rating), which gains some torque before the iron saturates: ~0.4 Nm assumed.
    holding_torque_nm=0.4,            # assumed (see above)
    pullout_zero_rpm=1500.0,          # assumed: torque falls linearly to zero here (48 V supply)
    rotor_inertia=3.8e-6,             # kg m2, assumed (typical 34 mm NEMA 17)
    rotor_damping=0.001,              # N m s/rad, assumed: bearings, on the absolute speed
    # Electrical damping acts on the rotor's speed relative to the field (back-EMF
    # against the driver's current loop, the DM556's anti-resonance). Without it
    # the rotor rings around the field at ~20 Hz with a damping ratio of ~0.02.
    field_damping_nms=0.06,           # N m s/rad, assumed: damping ratio ~0.15 at 0.4 Nm
    field_speed_tau_ms=2.0,           # the field speed is smoothed over this (it moves in microsteps)
    dir_setup_us=5.0,                 # DM556 datasheet: DIR must lead the STEP edge by >= 5 us
    rotor_teeth=50,                   # 1.8 deg motor: 50 electrical periods per turn
    steps_per_rev=3200,               # report: 1/16 microstepping (microsteps per motor turn)
    # 5:1 planetary gearbox between each motor and its arm (TODO candidate: StepperOnline
    # MGL17-G5): torque x ratio x efficiency, speed / ratio, rotor inertia x ratio^2 at the
    # arm. Its backlash (<= 30 arcmin at the output) is not modelled: the plate's weight
    # keeps every arm's teeth on the same side while balancing.
    gear_ratio=5.0,                   # firmware GEAR_RATIO
    gear_efficiency=0.9,              # datasheet (MGL17-G5)
    gear_inertia=1.0e-6,              # kg m2 at the gearbox input, assumed

    # ---- camera and Pi ------------------------------------------------------
    fps=60.054,                       # log
    exposure_ms=16.5,                 # code: 20 ms requested, capped by the 16.7 ms frame time
    # Where the exposure sits relative to SensorTimestamp, the frame time in the
    # log: 0 = the exposure ends at it, 1 = it starts there.
    exposure_after_ts=0.0,            # calibrated
    latency="log",                    # Pi delay from SensorTimestamp to the packet: "log" samples the
                                      # measured delays (median 25.3 ms), or a number in ms
    uart_baud=115200,                 # code
    pixel_noise_px=0.12,              # calibrated: std of the ball centre in the image
    radius_noise_px=0.35,             # calibrated: std of the ball radius in the image
    radius_bias_px=0.0,               # calibrated: the detected radius is this much too large
    camera_height_offset_mm=0.0,      # calibrated: real camera above its CAD position

    # ---- operator in the test protocol ---------------------------------------
    place_delay_s=8.0,                # assumed: pick the ball up, wait for the re-home (README: put it back when the plate rises)
    place_spread_mm=8.0,              # assumed: how far from the centre it is put down
    tap_speed_mm_s=260.0,             # calibrated: ball speed right after a tap (real peak ~41 mm)
)


def load_params(**overrides):
    p = dict(DEFAULTS)
    if os.path.exists(PARAMS_FILE):
        with open(PARAMS_FILE) as f:
            p.update(json.load(f).get("params", {}))
    p.update(overrides)
    return p
