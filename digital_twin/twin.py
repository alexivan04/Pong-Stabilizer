"""
twin.py - the OctoBouncer digital twin running the real control code.

    physics   MuJoCo model from the CAD (octobouncer_simple.xml), corrected in
              build_model() below: 8 mm acrylic plate, hollow ball, octagon
              plate with the pivot brackets and screw heads as obstacles,
              printed-part masses, arm low stops.
    motors    stepper model: torque = T(speed) * sin(50 * (commanded - actual)),
              so an overloaded motor really loses steps (in 7.2 deg jumps).
    Teensy    the firmware in teensy_code/src, compiled unchanged for the PC
              (firmware_host/), running on a virtual clock in lock-step with
              the physics; it gets the same UART bytes as on the rig.
    Pi        the camera is emulated (frame rate, exposure window, measured
              delay, pixel noise, radius bias); the pixel circle then goes
              through the real ball_detector.py code (plausibility gate,
              Z from radius, medians, plate-centred mm) and the real packet.

Run interactively:
    python twin.py                     # viewer; keys 1-5 and 0 pick the pattern like the GUI
    python twin.py --pattern 1         # start in CIRCLE
The test protocol (like 5_test_runner.py) is in sim_test_runner.py.

Conventions are the firmware's: arm angles in degrees above the low stop,
M0..M3 as in main.cpp, positions in mm relative to the plate centre with +X
towards M0/M1 (right) and +Y towards M0/M3 (back).
"""
import ctypes
import importlib.util
import math
import os
import struct
import subprocess
import sys

import numpy as np
import mujoco

from twin_config import HERE, PI_CODE, load_params

FW_DIR = os.path.join(HERE, "firmware_host")
FW_LIB = os.environ.get("TWIN_FW_LIB") or os.path.join(FW_DIR, "libfirmware.so")   # (TWIN_FW_LIB: a build of yours, not rebuilt)
MESHES = os.path.join(HERE, "meshes")
LEGS = (3, 4, 5, 6)              # leg numbers in the CAD model


def _import_pi(name, filename):
    sys.path.insert(0, PI_CODE)
    spec = importlib.util.spec_from_file_location(name, os.path.join(PI_CODE, filename))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def read_stl(path):
    """Triangles (n, 3, 3) of a binary STL, in its own units."""
    b = open(path, "rb").read()
    n = int.from_bytes(b[80:84], "little")
    a = np.frombuffer(b[84:84 + n * 50],
                      dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("x", "<u2")]))
    return a["v"].astype(float)


# =============================================================================
# model
# =============================================================================
def build_model(p, stop_rad=None, ghost=False):
    """MjModel with the corrections; stop_rad: low-stop angle of each motor joint
    (CAD order 3,4,5,6), None while the stops are still unknown. ghost: also
    balls that only show (mocap, no contacts), for mirror.py."""
    spec = mujoco.MjSpec.from_file(os.path.join(HERE, p["model"]))
    spec.option.timestep = p["timestep"]
    G = mujoco.mjtGeom

    # camera looks up through the plate (the generated model had it looking down)
    cam = spec.camera("picam")
    cam.alt.type = mujoco.mjtOrientation.mjORIENTATION_QUAT
    cam.quat = [0, 1, 0, 0]

    # contact: soft enough for 0.5 ms steps, damping from the restitution
    w = 2 * math.pi * p["contact_hz"]
    lr = math.log(p["restitution"])
    zeta = -lr / math.sqrt(math.pi ** 2 + lr ** 2)
    solref = [-w * w, -2 * zeta * w]
    fric = [p["friction"], 0.005, p["rolling_mm"] / 1000.0]

    # ---- ball: a thin shell (I = 2/3 m r^2, not the solid 2/5)
    ball = spec.geom("ball")
    ball.size = [p["ball_radius_mm"] / 1000.0, 0, 0]
    ball.mass = p["ball_mass_g"] / 1000.0
    ball.typeinertia = mujoco.mjtGeomInertia.mjINERTIA_SHELL
    ball.friction = fric
    ball.solref = solref

    # ---- plate: octagon slab (8 mm acrylic), brackets and screw heads
    plate = spec.body("plate")
    spec.delete(spec.geom("plate_top"))
    for g in plate.geoms:
        if g.type == G.mjGEOM_MESH:
            g.mass = 0.0                         # CAD visual: 5 mm plate, masses set below
    R = p["plate_circumradius_mm"] / 1000.0
    th = p["plate_thickness_mm"] / 1000.0
    ang = np.radians(22.5 + 45.0 * np.arange(8))
    octa = [[R * math.cos(a), R * math.sin(a), z] for z in (0.0, -th) for a in ang]
    spec.add_mesh(name="plate_octagon", uservert=np.array(octa).ravel().tolist())
    slab_mass = p["plate_top_area_mm2"] * p["plate_thickness_mm"] / 1000.0 * p["acrylic_density"] / 1000.0
    plate.add_geom(name="plate_slab", type=G.mjGEOM_MESH, meshname="plate_octagon", mass=slab_mass,
                   contype=1, conaffinity=1, friction=fric, solref=solref, rgba=[0, 0, 0, 0])
    # brackets: the parts of the plate mesh above its top face, one per leg axis
    V = read_stl(os.path.join(MESHES, "plate.stl")).reshape(-1, 3)
    up = V[V[:, 2] > 0.0005]
    up_ang = np.degrees(np.arctan2(up[:, 1], up[:, 0]))
    bracket_mass = p["bracket_volume_cm3"] * p["printed_density"] / 1000.0 / 4
    for k, axis in enumerate((0, 90, 180, -90)):
        sel = up[np.abs(((up_ang - axis + 180) % 360) - 180) < 30]
        spec.add_mesh(name=f"bracket{k}", uservert=sel.ravel().tolist())
        plate.add_geom(name=f"bracket{k}", type=G.mjGEOM_MESH, meshname=f"bracket{k}", mass=bracket_mass,
                       contype=1, conaffinity=1, friction=fric, solref=solref, rgba=[0, 0, 0, 0])
        a = math.radians(axis)
        rad, tan = p["screw_radius_mm"] / 1000.0, 0.010
        hr, hh = p["screw_head_d_mm"] / 2000.0, p["screw_head_h_mm"] / 2000.0
        for s in (-1, 1):
            pos = [rad * math.cos(a) - s * tan * math.sin(a), rad * math.sin(a) + s * tan * math.cos(a), hh]
            plate.add_geom(name=f"screw{k}{'ab'[s > 0]}", type=G.mjGEOM_CYLINDER, size=[hr, hh, 0], pos=pos,
                           mass=0.0, contype=1, conaffinity=1, friction=fric, solref=solref,
                           rgba=[0.2, 0.2, 0.2, 1])

    # ---- arm parts: metal (see arm_density) instead of the generator's PLA, plus bearings/screws
    scale = p["arm_density"] * p["arm_volume_scale"] / 1.24
    hw = p["hardware_per_joint_g"] / 1000.0
    for a in LEGS:
        for part in ("crank", "coupler", "link"):
            for g in spec.body(f"{part}{a}").geoms:
                g.mass = g.mass * scale
        crank = spec.body(f"crank{a}")
        tip = spec.site(f"crank_tip{a}").pos
        for pos, body in (([0, 0, 0], crank), (tip, crank), ([0, 0, 0], spec.body(f"coupler{a}")),
                          ([0, 0, 0], spec.body(f"link{a}"))):
            body.add_geom(type=G.mjGEOM_SPHERE, size=[0.003, 0, 0], pos=list(pos), mass=hw,
                          contype=0, conaffinity=0, rgba=[0.6, 0.6, 0.6, 1])

    # ---- compliant plate mounts: soft in the twist mode only (see twin_config)
    kw = p["plate_twist_n_mm"] * 1000.0
    kr = p["arm_stiffness_n_mm"] * 1000.0
    for a in LEGS:
        j = spec.body(f"link{a}").add_joint(name=f"mount{a}", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0, 0, 1])
        j.stiffness = [kw, 0, 0]
        j.damping = [5.0, 0, 0]
        j.armature = 1e-4
    ks = p["leg_shear_n_mm"] * 1000.0
    for a in LEGS:
        axis = list(spec.joint(f"elbow{a}").axis)      # tangential, in the link frame
        j = spec.body(f"link{a}").add_joint(name=f"shear{a}", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=axis)
        j.stiffness = [ks, 0, 0]
        j.damping = [5.0, 0, 0]
        j.armature = 1e-4
    for name, coefs in (("heave", {3: 1, 4: 1, 5: 1, 6: 1}), ("tilt_y", {3: 1, 4: -1}), ("tilt_x", {5: 1, 6: -1})):
        t = spec.add_tendon(name=name)
        for a, c in coefs.items():
            t.wrap_joint(f"mount{a}", c)
        t.stiffness = [(kr - kw) / len(coefs), 0, 0]
        t.springlength = [0, 0]

    # ---- joints: rotor inertia and damping on the motors, light passive joints
    for j in spec.joints:
        if j.type == mujoco.mjtJoint.mjJNT_HINGE:
            if j.name.startswith("motor"):
                # the motor joint is the arm's: rotor and gearbox input reflected through the ratio
                n2 = p["gear_ratio"] ** 2
                j.armature = (p["rotor_inertia"] + p["gear_inertia"]) * n2
                # field damping c (w - w_field): the c w part is joint damping (integrated
                # implicitly: through the gearbox it is too stiff for an explicit term at
                # 0.5 ms), the c w_field part is applied with the stepper torque
                j.damping = [(p["rotor_damping"] + p["field_damping_nms"]) * n2, 0, 0]
                j.solref_limit = [0.004, 1.0]
            elif not j.name.startswith(("mount", "shear")):
                j.armature = 1e-6
                j.damping = [0.0005, 0, 0]
    if stop_rad is not None:
        for a, q0 in zip(LEGS, stop_rad):
            j = spec.joint(f"motor{a}")
            j.limited = mujoco.mjtLimited.mjLIMITED_TRUE
            j.range = [q0, q0 + math.radians(p["arm_upper_limit_deg"])]

    # ---- actuators: stiff position servos to pose the arms (set-up only), and
    # torque inputs for the stepper model
    for act in spec.actuators:
        act.name = "hold" + act.name[1:]
        act.forcelimited = mujoco.mjtLimited.mjLIMITED_FALSE
        act.ctrllimited = mujoco.mjtLimited.mjLIMITED_FALSE
        act.gainprm[0] = 20.0
        act.biasprm[1], act.biasprm[2] = -20.0, -0.5
    for a in LEGS:
        act = spec.add_actuator(name=f"stepper{a}", target=f"motor{a}",
                                trntype=mujoco.mjtTrn.mjTRN_JOINT)
        act.set_to_motor()
    if ghost:   # mirror.py: the ball as shown (blue, like the rig's) and the camera's own reading (faint)
        for name, rgba in (("ball_seen", [0.15, 0.4, 1.0, 1]), ("ball_cam", [0.5, 0.7, 1.0, 0.25])):
            b = spec.worldbody.add_body(name=name, mocap=True, pos=[0.5, 0.5, -1])
            b.add_geom(name=name, type=G.mjGEOM_SPHERE, size=[p["ball_radius_mm"] / 1000.0, 0, 0],
                       contype=0, conaffinity=0, mass=0, rgba=rgba)
    return spec.compile()


class Pose:
    """Helpers that pose the arms with the hold servos (no firmware)."""

    def __init__(self, m):
        self.m = m
        self.hold = [m.actuator(f"hold{a}").id for a in LEGS]
        self.step = [m.actuator(f"stepper{a}").id for a in LEGS]
        self.motor_q = [m.jnt_qposadr[m.joint(f"motor{a}").id] for a in LEGS]
        self.ball_q = m.jnt_qposadr[m.joint("ball_free").id]
        self.ball_v = m.jnt_dofadr[m.joint("ball_free").id]

    def park_ball(self, d):
        d.qpos[self.ball_q:self.ball_q + 7] = [0.5, 0.5, 0.0205, 1, 0, 0, 0]
        d.qvel[self.ball_v:self.ball_v + 6] = 0

    def settle(self, d, q, seconds=0.5):
        d.ctrl[:] = 0
        d.ctrl[self.hold] = q
        for _ in range(int(seconds / self.m.opt.timestep)):
            mujoco.mj_step(self.m, d)

    @staticmethod
    def plate_normal(d):
        return d.body("plate").xmat.reshape(3, 3)[:, 2].copy()

    def level_pose(self, d, q=None):
        """Motor angles (CAD order) with a level plate, all arms near the CAD pose."""
        q = np.zeros(4) if q is None else q.copy()
        self.settle(d, q, 0.6)
        h = 0.01
        for _ in range(4):
            n0 = self.plate_normal(d)[:2]
            J = np.zeros((2, 4))
            base = d.qpos.copy()
            for i in range(4):
                dq = q.copy(); dq[i] += h
                dd = mujoco.MjData(self.m); dd.qpos[:] = base
                self.settle(dd, dq, 0.3)
                J[:, i] = (self.plate_normal(dd)[:2] - n0) / h
            # level with no change of the mean arm angle (minimum-norm step)
            A = np.vstack([J, np.ones((1, 4)) / 4])
            q = q + np.linalg.lstsq(A, np.r_[-n0, 0.0], rcond=None)[0]
            self.settle(d, q, 0.4)
        return d.qpos[self.motor_q].copy()     # actual angles (the servos sag a little)


def level_and_stops(p):
    """(level motor angles, low-stop angles), both in CAD order. Cached per model."""
    m = build_model(p)
    d = mujoco.MjData(m)
    P = Pose(m)
    P.park_ball(d)
    q_level = P.level_pose(d)
    return q_level, q_level - math.radians(p["stop_deg_below_level"])


# =============================================================================
# firmware
# =============================================================================
class Firmware:
    BYTE_NS = None

    def __init__(self, p, verbose=False):
        src = [os.path.join(HERE, "..", "teensy_code", d) for d in ("src", "include")]
        newest = max(os.path.getmtime(os.path.join(s, f)) for s in src + [FW_DIR, os.path.join(FW_DIR, "shim")]
                     for f in os.listdir(s) if f.endswith((".cpp", ".h")))
        if not os.environ.get("TWIN_FW_LIB") and (not os.path.exists(FW_LIB) or os.path.getmtime(FW_LIB) < newest):
            # several twins starting at once: one builds (to a temporary file, then renamed
            # into place), the others wait for it instead of loading a half-written library
            import fcntl
            with open(FW_LIB + ".lock", "w") as lock:
                fcntl.flock(lock, fcntl.LOCK_EX)
                if not os.path.exists(FW_LIB) or os.path.getmtime(FW_LIB) < newest:
                    tmp = f"{FW_LIB}.{os.getpid()}.tmp"
                    subprocess.run([os.path.join(FW_DIR, "build.sh")], check=True, stdout=subprocess.DEVNULL,
                                   env=dict(os.environ, OUT=tmp))
                    os.replace(tmp, FW_LIB)
        L = ctypes.CDLL(FW_LIB)
        L.fw_run_until.argtypes = [ctypes.c_uint64]
        L.fw_now_ns.restype = ctypes.c_uint64
        L.fw_uart_push.argtypes = [ctypes.c_char_p, ctypes.c_int, ctypes.c_uint64, ctypes.c_uint32]
        L.fw_uart_pop.argtypes = [ctypes.c_void_p, ctypes.c_int]
        L.fw_steps_all.argtypes = [ctypes.c_void_p, ctypes.c_int]
        L.fw_set_dir_setup_ns.argtypes = [ctypes.c_uint64]
        L.fw_dir_errors.restype = ctypes.c_longlong
        L.fw_usb_capture.argtypes = [ctypes.c_int]
        L.fw_usb_pop.argtypes = [ctypes.c_void_p, ctypes.c_int]
        L.fw_set_dir_setup_ns(int(round(p["dir_setup_us"] * 1000)))
        self.L = L
        for i, (step, dirp) in enumerate(p["motor_pins"]):
            L.fw_set_stepper(i, step, dirp)
        self.byte_ns = int(round(10 * 1e9 / p["uart_baud"]))
        self._steps = np.zeros(4, np.int64)
        self._rx = (ctypes.c_uint8 * 8192)()
        L.fw_start(1 if verbose else 0)

    def run_until(self, t_s):
        self.L.fw_run_until(int(round(t_s * 1e9)))

    def steps(self):
        self.L.fw_steps_all(self._steps.ctypes.data, 4)
        return self._steps

    def write(self, data, t_s):
        self.L.fw_uart_push(bytes(data), len(data), int(round(t_s * 1e9)), self.byte_ns)

    def read(self):
        n = self.L.fw_uart_pop(self._rx, len(self._rx))
        return bytes(self._rx[:n])

    def dir_errors(self):
        """Step pulses per motor that the driver took in the old direction (DIR set too late)."""
        return [self.L.fw_dir_errors(i) for i in range(4)]

    def usb_messages(self):
        return self.L.fw_usb_messages()

    def usb_capture(self, on=True):
        """Keep what the firmware writes to USB (Serial) for usb_read()."""
        self.L.fw_usb_capture(1 if on else 0)

    def usb_read(self):
        buf = (ctypes.c_uint8 * 65536)()
        n = self.L.fw_usb_pop(buf, len(buf))
        return bytes(buf[:n])


# =============================================================================
# camera + Pi
# =============================================================================
class PiCamera:
    """Frame timing, exposure averaging, pixel noise; the result goes through the
    real tracker code (ball_detector.SliderTracker._state, used by the auto
    tracker too)."""

    def __init__(self, p, twin, rng):
        self.p, self.twin, self.rng = p, twin, rng
        bd = _import_pi("ball_detector", "ball_detector.py")
        self.bd = bd
        cwd = os.getcwd()
        os.chdir(PI_CODE)   # the tracker reads its files from the current directory
        try:
            _, _, new_K = bd.load_undistort()

            class SimTracker(bd.SliderTracker):
                def _detect(self, det):      # the "frame" is already the pixel circle
                    return det
            self.tracker = SimTracker(new_K)
        finally:
            os.chdir(cwd)
        self.fx, self.fy = new_K[0, 0], new_K[1, 1]
        self.cx, self.cy = new_K[0, 2], new_K[1, 2]
        q = p.get("latency_quantiles_ms")
        self.lat_q = np.array(q) / 1000.0 if (p["latency"] == "log" and q) else None
        self.period = 1.0 / p["fps"]
        self.next_ts = self.period
        self.pending = []        # (t_send, ts, det)
        self.E = p["exposure_ms"] / 1000.0
        self.a = p["exposure_after_ts"]

    def latency(self):
        if self.lat_q is not None:
            return float(np.interp(self.rng.random(), np.linspace(0, 1, len(self.lat_q)), self.lat_q))
        return (p if isinstance(p := self.p["latency"], (int, float)) else 25.3) / 1000.0

    def measure(self, t0, t1):
        """Pixel circle of the ball exposed over [t0, t1], or None if not visible."""
        tw = self.twin
        pos, blur = tw.ball_window(t0, t1)
        X, Y, Zc = tw.camera_coords(pos)
        if Zc < 50.0:
            return None                       # under the plate (on the floor)
        pc = self.bd.PLATE_CENTRE_MM
        u = self.cx + self.fx * (X + pc[0]) / Zc
        v = self.cy + self.fy * (Y + pc[1]) / Zc
        if not self.tracker._on_plate(u, v):
            return None
        dd = math.hypot(u - self.cx, v - self.cy)
        r = self.fx * self.p["ball_radius_mm"] * math.sqrt(1 + (dd / self.fx) ** 2) / Zc
        blur_px = blur * self.fx / Zc
        r += self.p["radius_bias_px"] + self.p.get("blur_in_radius", 0.0) * blur_px / 2
        u += self.rng.normal(0, self.p["pixel_noise_px"])
        v += self.rng.normal(0, self.p["pixel_noise_px"])
        r += self.rng.normal(0, self.p["radius_noise_px"])
        return (u, v, r)

    def poll(self, t):
        """Called every physics step; returns [(t_send, ts, BallState)] that are due."""
        if t >= self.next_ts + self.E * self.a:
            ts = self.next_ts
            det = self.measure(ts - self.E * (1 - self.a), ts + self.E * self.a)
            self.pending.append((ts + self.latency(), ts, det))
            self.next_ts += self.period
        out = []
        while self.pending and self.pending[0][0] <= t:
            t_send, ts, det = self.pending.pop(0)
            out.append((t_send, ts, self.tracker.update(det, now=t_send)))
        return out


# =============================================================================
# the twin
# =============================================================================
class Twin:
    def __init__(self, p=None, seed=0, verbose_fw=False, cached=None, mirror=False):
        """mirror: no firmware or camera; drive() moves the motors (mirror.py)."""
        self.p = p = p or load_params()
        self.rng = np.random.default_rng(seed)
        q_level, q_stop = cached or level_and_stops(p)
        self.q_level, self.q_stop = q_level, q_stop
        self.m = m = build_model(p, stop_rad=q_stop, ghost=mirror)
        self.d = d = mujoco.MjData(m)
        self.P = P = Pose(m)
        P.park_ball(d)
        # arms resting on the low stop, motors powered there
        P.settle(d, q_stop - math.radians(0.5), 0.6)
        self.dt = m.opt.timestep
        # firmware motor i -> CAD leg, from its direction in the camera frame
        cx = math.radians(p["camera_x_deg"])
        self.X = np.array([math.cos(cx), math.sin(cx), 0.0])
        self.Y = np.array([-math.sin(cx), math.cos(cx), 0.0])
        legs_xy = np.array([d.body(f"crank{a}").xpos[:2] for a in LEGS])
        self.leg_of_motor = []
        for sx, sy in p["motor_dirs"]:
            w = sx * self.X[:2] + sy * self.Y[:2]
            self.leg_of_motor.append(int(np.argmax(legs_xy @ w)))
        assert sorted(self.leg_of_motor) == [0, 1, 2, 3], self.leg_of_motor
        self.qadr = np.array([P.motor_q[k] for k in self.leg_of_motor])
        self.vadr = np.array([m.jnt_dofadr[m.joint(f"motor{LEGS[k]}").id] for k in self.leg_of_motor])
        self.act = np.array([P.step[k] for k in self.leg_of_motor])
        self.up_sign = np.array(p["motor_up_sign"], float)
        self.N = p["gear_ratio"]
        self.rad_per_step = 2 * math.pi / (p["steps_per_rev"] * self.N)   # of arm
        # switch the hold servos off, the steppers hold the arms from here on
        m.actuator_gainprm[P.hold, 0] = 0
        m.actuator_biasprm[P.hold, 1:3] = 0
        d.ctrl[:] = 0
        mujoco.mj_forward(m, d)
        self.theta0 = d.qpos[self.qadr].copy()    # rotor angle at power-on
        self.T_hold = p["holding_torque_nm"] * self.N * p["gear_efficiency"]   # at the arm
        self.w0 = p["pullout_zero_rpm"] * 2 * math.pi / 60
        self.c_field = p["field_damping_nms"] * self.N ** 2
        self.k_field = min(1.0, self.dt / (p["field_speed_tau_ms"] / 1000.0))
        self.cmd_prev = self.theta0.copy()
        self.w_field = np.zeros(4)
        self.Nr = p["rotor_teeth"] * self.N       # electrical periods per arm turn
        # plate centre and camera in the world (camera fixed to the base)
        P2 = Pose(m)
        dd = mujoco.MjData(m); dd.qpos[:] = d.qpos
        m.actuator_gainprm[P.hold, 0] = 20; m.actuator_biasprm[P.hold, 1:3] = [-20, -0.5]
        P2.settle(dd, q_level, 0.6)
        m.actuator_gainprm[P.hold, 0] = 0; m.actuator_biasprm[P.hold, 1:3] = 0
        self.plate_centre = dd.site("plate_centre").xpos.copy()
        self.cam_z = d.cam("picam").xpos[2] + p["camera_height_offset_mm"] / 1000.0
        # ball history for the exposure window
        self.hist_t = np.full(400, -1.0)
        self.hist_p = np.zeros((400, 3))
        self.hist_i = 0
        self.fw = None if mirror else Firmware(p, verbose=verbose_fw)
        self.cam = None if mirror else PiCamera(p, self, self.rng)
        self.lost_steps = np.zeros(4)
        self.bid = m.body("ball").id

    # ---- geometry helpers ------------------------------------------------
    def camera_coords(self, pos):
        """(X, Y, Z) in mm: X/Y from the plate centre in the camera axes, Z from the camera."""
        rel = pos - self.plate_centre
        return rel @ self.X * 1000, rel @ self.Y * 1000, (pos[2] - self.cam_z) * 1000

    def world_from_camera(self, x_mm, y_mm):
        return self.plate_centre[:2] + (x_mm * self.X[:2] + y_mm * self.Y[:2]) / 1000

    def arm_deg(self):
        """Real arm angles above the low stop, firmware order."""
        return np.degrees(self.d.qpos[self.qadr] - self.q_stop[self.leg_of_motor])

    def ball_window(self, t0, t1):
        """Mean ball position over [t0, t1] and how far it moved (mm)."""
        sel = (self.hist_t >= t0) & (self.hist_t <= t1)
        if not sel.any():
            return self.d.xpos[self.bid].copy(), 0.0
        pts = self.hist_p[sel]
        return pts.mean(axis=0), float(np.linalg.norm(pts[-1] - pts[0]) * 1000)

    # ---- operator ----------------------------------------------------------
    def place_ball(self, x_mm=0.0, y_mm=0.0):
        """Put the ball down at rest on the plate."""
        P, d = self.P, self.d
        xy = self.world_from_camera(x_mm, y_mm)
        mujoco.mj_kinematics(self.m, d)
        # height of the plate top under that point
        R = d.body("plate").xmat.reshape(3, 3)
        c = d.site("plate_centre").xpos
        n = R[:, 2]
        z = c[2] - (n[0] * (xy[0] - c[0]) + n[1] * (xy[1] - c[1])) / n[2]
        d.qpos[P.ball_q:P.ball_q + 7] = [xy[0], xy[1], z + self.p["ball_radius_mm"] / 1000 + 0.0005, 1, 0, 0, 0]
        d.qvel[P.ball_v:P.ball_v + 6] = 0

    def remove_ball(self):
        self.P.park_ball(self.d)

    def tap(self, speed_mm_s, angle=None):
        angle = self.rng.uniform(0, 2 * math.pi) if angle is None else angle
        v = speed_mm_s / 1000 * (math.cos(angle) * self.X + math.sin(angle) * self.Y)
        self.d.qvel[self.P.ball_v:self.P.ball_v + 3] += v

    def ball_on_plate(self):
        X, Y, Z = self.camera_coords(self.d.xpos[self.bid])
        return Z > 50 and math.hypot(X, Y) < 110

    # ---- stepping ----------------------------------------------------------
    def step(self):
        """One physics step; returns the camera frames delivered during it."""
        self.fw.run_until(self.d.time)
        self.drive(self.fw.steps())
        return self.cam.poll(self.d.time)

    def cmd_angles(self, steps):
        """Motor angles (firmware order, rad) that step counts since power-on command."""
        return self.theta0 + self.up_sign * np.asarray(steps, float) * self.rad_per_step

    def drive(self, steps):
        """One physics step with the motors told steps (firmware order, since power-on)."""
        m, d = self.m, self.d
        cmd = self.cmd_angles(steps)
        q = d.qpos[self.qadr]
        w = d.qvel[self.vadr]
        lag = cmd - q
        self.w_field += ((cmd - self.cmd_prev) / self.dt - self.w_field) * self.k_field
        self.cmd_prev = cmd
        T_av = self.T_hold * np.clip(1 - np.abs(w) * self.N / self.w0, 0, 1)
        T = np.clip(T_av * np.sin(self.Nr * lag), -T_av, T_av) + self.c_field * self.w_field
        d.ctrl[self.act] = T
        mujoco.mj_step(m, d)
        # lost steps: the rotor sits in another electrical period than commanded
        self.lost_steps = np.round(lag * self.Nr / (2 * math.pi)) * 4 * self.p["steps_per_rev"] / 200   # motor microsteps
        i = self.hist_i % len(self.hist_t)
        self.hist_t[i] = d.time
        self.hist_p[i] = d.xpos[self.bid]
        self.hist_i += 1


# =============================================================================
# interactive viewer
# =============================================================================
def run_viewer(pattern=4):
    """3D viewer running in real time; keys 0-7 send a pattern change like the GUI (7: BOUNCE)."""
    import time
    from mujoco import viewer as mjviewer
    tw = Twin()
    lnk = UartLink(tw)
    tw.place_ball(0, 0)                                   # on the plate before START, like on the rig
    lnk.send(3, b"")                                      # START
    pending = [pattern]

    ball_cmd = []

    def key(kc):
        if ord("0") <= kc <= ord("7"):
            pending.append(kc - ord("0"))
        elif kc in (ord("8"), ord("9")):
            ball_cmd.append(kc)
    print("keys: 0 CENTER, 1 CIRCLE, 2 STAR, 3 FIGURE 8, 4 cycle, 5 STEP X, 6 STEP Y, 7 BOUNCE; "
          "8 take the ball off, 9 put it down 40 mm off centre; "
          "double-click the ball and ctrl+right-drag to push it")
    with mjviewer.launch_passive(tw.m, tw.d, key_callback=key) as v:
        while v.is_running():
            t0 = time.time()
            for _ in range(int(0.016 / tw.dt)):
                for t_send, ts, ball in tw.step():
                    lnk.ball(ball, t_send, ts)
                if pending:
                    lnk.send(4, struct.pack("<B", pending.pop(0)))
                if ball_cmd:
                    if ball_cmd.pop(0) == ord("8"):
                        tw.remove_ball()
                    else:
                        tw.place_ball(40, 0)
            lnk.poll()
            v.sync()
            time.sleep(max(0.0, 0.016 - (time.time() - t0)))


class UartLink:
    """Pi side of the UART for the viewer (the test runner uses its own Teensy class)."""

    def __init__(self, tw):
        self.tw = tw

    def send(self, ptype, payload, t=None):
        csum = ptype ^ len(payload)
        for b in payload:
            csum ^= b
        self.tw.fw.write(struct.pack("<BBB", 0xAA, ptype, len(payload)) + payload + struct.pack("<BB", csum, 0xBB),
                         self.tw.d.time if t is None else t)

    def ball(self, b, t, ts):
        """A ball packet as the GUI sends it: the trailing floats are the frame's
        age (s, from the middle of the exposure), the height's standard deviation
        (mm) and the ball's height from this frame alone (mm from the camera)."""
        p, cam = self.tw.p, self.tw.cam
        extra = (0.0, 0.0, 0.0)
        if b.found and b.r > p["radius_bias_px"] + 1:
            r_ball = p["ball_radius_mm"]
            dd = math.hypot(b.u - cam.cx, b.v - cam.cy)
            zc = cam.fx * r_ball * math.sqrt(1 + (dd / cam.fx) ** 2) / (b.r - p["radius_bias_px"])
            E = p["exposure_ms"] / 1000
            extra = (t - (ts - E * (1 - cam.a) + E / 2), zc * zc * p["radius_noise_px"] / (cam.fx * r_ball) + 0.5, zc)
        self.send(1, struct.pack("<Bffffff", 1 if b.found else 0, b.x, b.y, b.z, *extra), t)

    def poll(self):
        self.tw.fw.read()


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--pattern", type=int, default=4, help="0 CENTER .. 4 cycle, 5/6 steps, 7 bounce")
    run_viewer(ap.parse_args().pattern)
