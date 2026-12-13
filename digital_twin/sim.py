"""
sim.py - OctoBouncer digital twin: physics + emulated camera + emulated Teensy loop.

run:   python sim.py                 # opens the 3D viewer
       python sim.py --pattern circle
       python sim.py --headless 10   # 10 s without viewer, writes log.csv

in the viewer: double-click the ball, then ctrl + right-drag to push it around.

the parts marked "REPLACE WITH YOUR CODE" are where the real Pi/Teensy logic goes.
"""
import argparse, collections, csv, time
import numpy as np
import mujoco

# ---------------- parameters to calibrate against the real robot ----------------
CAM_FPS = 60.0          # Pi camera frame rate
CAM_LATENCY = 0.025     # s, exposure + processing + serial, frame -> Teensy
CAM_NOISE = 0.0008      # m, std dev of detected ball position
CTRL_HZ = 1000.0        # Teensy control loop rate
STEPS_PER_REV = 3200    # 200 full steps * 16 microsteps (DM556 setting)
MAX_SPEED = 20.0        # rad/s stepper speed limit
MAX_ACCEL = 400.0       # rad/s^2 stepper accel limit
TILT_LIMIT = 0.12       # max plate normal component (~7 deg)

# PID on ball position -> plate tilt (REPLACE WITH YOUR GAINS)
KP, KI, KD = 1.2, 0.3, 0.55


class Camera:
    """emulates the Pi: samples at CAM_FPS, adds noise, delivers after CAM_LATENCY."""
    def __init__(self, rng):
        self.rng, self.next_frame, self.queue = rng, 0.0, collections.deque()

    def update(self, t, true_xy):
        if t >= self.next_frame:
            self.next_frame += 1.0 / CAM_FPS
            meas = true_xy + self.rng.normal(0, CAM_NOISE, 2)
            self.queue.append((t + CAM_LATENCY, meas))
        if self.queue and t >= self.queue[0][0]:
            return self.queue.popleft()[1]       # new frame arrives at the Teensy
        return None


class Controller:
    """emulates the Teensy. REPLACE WITH YOUR CODE (PID + IK)."""
    def __init__(self, J_pinv, q_home):
        self.Jp, self.q_home = J_pinv, q_home
        self.integ = np.zeros(2); self.prev = None; self.vel = np.zeros(2)
        self.tilt = np.zeros(2)

    def on_frame(self, xy, target, dt):
        err = xy - target
        if self.prev is not None:
            self.vel = 0.6 * self.vel + 0.4 * (xy - self.prev) / dt   # filtered derivative
        self.prev = xy
        self.integ = np.clip(self.integ + err * dt, -0.05, 0.05)
        u = -(KP * err + KI * self.integ + KD * self.vel)
        self.tilt = np.clip(u, -TILT_LIMIT, TILT_LIMIT)

    def motor_targets(self):
        # linearised IK: plate (nx, ny, dz) -> 4 motor angles
        return self.q_home + self.Jp @ np.array([self.tilt[0], self.tilt[1], 0.0])


class Stepper:
    """speed/accel-limited, microstep-quantised position, like AccelStepper on the Teensy."""
    def __init__(self, q0):
        self.q, self.v = q0.copy(), np.zeros_like(q0)

    def step(self, target, dt):
        err = target - self.q
        v_des = np.clip(err / dt, -MAX_SPEED, MAX_SPEED)
        # brake in time: v <= sqrt(2 a |err|)
        v_des = np.sign(v_des) * np.minimum(np.abs(v_des), np.sqrt(2 * MAX_ACCEL * np.abs(err)))
        self.v += np.clip(v_des - self.v, -MAX_ACCEL * dt, MAX_ACCEL * dt)
        self.q += self.v * dt
        quant = 2 * np.pi / STEPS_PER_REV
        return np.round(self.q / quant) * quant


# ---------------- helpers ----------------
MOTORS = ["m3", "m4", "m5", "m6"]


def plate_state(m, d):
    R = d.body("plate").xmat.reshape(3, 3)
    n = R[:, 2]
    return np.array([n[0], n[1], d.body("plate").xpos[2]])


def settle(m, d, q, seconds=0.4):
    d.ctrl[:] = q
    for _ in range(int(seconds / m.opt.timestep)):
        mujoco.mj_step(m, d)


def calibrate(m):
    """finds the level 'home' pose and the motor->plate Jacobian from the model itself."""
    d = mujoco.MjData(m)
    q = np.zeros(4)
    settle(m, d, q)
    J = np.zeros((3, 4)); h = 0.01
    for _ in range(3):  # Newton iterations to level the plate
        s0 = plate_state(m, d)
        for i in range(4):
            dq = q.copy(); dq[i] += h
            dd = mujoco.MjData(m); dd.qpos[:] = d.qpos; dd.qvel[:] = 0
            settle(m, dd, dq, 0.25)
            J[:, i] = (plate_state(m, dd) - s0) / h
        Jp = np.linalg.pinv(J)
        q = q + Jp @ np.array([-s0[0], -s0[1], 0.0])
        settle(m, d, q)
    return q, Jp, d.qpos.copy()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--headless", type=float, default=0, help="seconds to run without viewer")
    ap.add_argument("--pattern", default="hold", choices=["hold", "circle", "square"])
    ap.add_argument("--model", default="octobouncer.xml")
    args = ap.parse_args()

    m = mujoco.MjModel.from_xml_path(args.model)
    print("calibrating...")
    q_home, Jp, qpos_home = calibrate(m)
    print("home motor angles (deg):", np.round(np.degrees(q_home), 2))

    d = mujoco.MjData(m)
    d.qpos[:] = qpos_home
    bq = m.jnt_qposadr[m.joint("ball_free").id]
    mujoco.mj_forward(m, d)
    top = d.site("plate_centre").xpos
    d.qpos[bq:bq + 3] = top + np.array([0.06, -0.04, 0.0205])
    d.qpos[bq + 3:bq + 7] = [1, 0, 0, 0]
    d.qvel[:] = 0
    mujoco.mj_forward(m, d)

    rng = np.random.default_rng(0)
    cam, ctrl, step = Camera(rng), Controller(Jp, q_home), Stepper(q_home)
    ctrl_dt = 1.0 / CTRL_HZ
    n_sub = max(1, int(round(ctrl_dt / m.opt.timestep)))
    centre = d.site("plate_centre").xpos[:2].copy()
    log = []

    def target(t):
        if args.pattern == "circle":
            return 0.05 * np.array([np.cos(0.8 * t), np.sin(0.8 * t)])
        if args.pattern == "square":
            k = int(t / 3) % 4
            return 0.05 * np.array([[1, 1], [-1, 1], [-1, -1], [1, -1]][k])
        return np.zeros(2)

    def tick():
        t = d.time
        true_xy = d.body("ball").xpos[:2] - centre       # camera is fixed to the base
        frame = cam.update(t, true_xy)
        tgt = target(t)
        if frame is not None:
            ctrl.on_frame(frame, tgt, 1.0 / CAM_FPS)
        d.ctrl[:] = step.step(ctrl.motor_targets(), ctrl_dt)
        for _ in range(n_sub):
            mujoco.mj_step(m, d)
        log.append([t, *true_xy, *tgt, *ctrl.tilt, *d.qpos[[m.jnt_qposadr[m.joint(f"motor{a}").id] for a in (3, 4, 5, 6)]]])

    if args.headless:
        while d.time < args.headless:
            tick()
    else:
        from mujoco import viewer as mjviewer
        with mjviewer.launch_passive(m, d) as v:
            while v.is_running():
                t0 = time.time()
                for _ in range(16):   # ~16 ms of sim per frame
                    tick()
                v.sync()
                time.sleep(max(0, 0.016 - (time.time() - t0)))

    with open("log.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "ball_x", "ball_y", "tgt_x", "tgt_y", "tilt_x", "tilt_y", "q3", "q4", "q5", "q6"])
        w.writerows(log)
    arr = np.array(log)
    err = np.linalg.norm(arr[:, 1:3] - arr[:, 3:5], axis=1)
    print(f"logged {len(arr)} rows -> log.csv | final error {err[-1]*1000:.1f} mm | "
          f"mean error last 3 s {err[arr[:,0] > arr[-1,0]-3].mean()*1000:.1f} mm")


if __name__ == "__main__":
    main()
