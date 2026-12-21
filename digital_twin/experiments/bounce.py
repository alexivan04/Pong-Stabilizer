"""Prototype (experiment, not firmware): closed-loop vertical bouncing on the
twin with the direct-drive motors.

    python experiments/bounce.py                       # 30 s, prints a summary
    python experiments/bounce.py '{"view": true}'      # watch it (quarter speed)
    python experiments/bounce.py '{"view": true, "slow": 1.0}'   # real time
    python experiments/bounce.py '{"view": true, "h_target_mm": 25}'   # lower hops

Twin results with the 5:1 gearboxes and metal arms (4 seeds, 30 s, 35 mm target):
~139 bounces from one launch, apex median 35-36 mm, 80 % of the hops within ~32-39 mm,
the ball within ~4 mm of the centre, no lost steps, also at 0.25 Nm motor torque.
The launch brakes at 5 g so the plate stops right after the ball leaves (with the
gearbox the plate follows the command exactly; the softer launch for direct drive
left only a ~3 mm first hop). 15 mm hops are too low for the camera's 25 ms delay.
"""
import math
import os
import sys
import json
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import twin as T

G = 9.81e3            # mm/s^2
USTEP_PER_DEG = 3200 * 5.0 / 360    # replaced in run() from the twin's parameters


class FakeFW:
    """Stands in for the firmware: the arms follow the field angles set here."""
    def __init__(self): self.s = np.zeros(4, np.int64)
    def run_until(self, t): pass
    def steps(self): return self.s
    def dir_errors(self): return [0] * 4
    def read(self): return b""


def plate_curve(tw, p):
    """Plate height (mm) against the common arm angle, from the model (the firmware has the IK)."""
    import mujoco
    m2 = T.build_model(p, stop_rad=tw.q_stop)
    P2 = T.Pose(m2)
    deg = np.arange(4.0, 41.0, 3.0)
    z = []
    for a in deg:
        d2 = mujoco.MjData(m2)
        P2.park_ball(d2)
        P2.settle(d2, tw.q_stop + math.radians(a), 0.5)
        z.append(d2.site("plate_centre").xpos[2] * 1000)
    return deg, np.array(z)


class Plate:
    """The plate's commanded vertical motion (mm above the start height) and tilt."""

    def __init__(self):
        self.strokes = []     # (t_start, Tb, s): raised cosine up and back down
        self.tilts = []       # (t_centre, Tt, ax, ay) radians
        self.launch = None    # (t_start, tt, zz)

    base0 = 0.0

    def base(self, t):
        """Height without the strokes."""
        if self.launch is None:
            return self.base0
        tl, tt, zz = self.launch
        return self.base0 + float(np.interp(t - tl, tt, zz, left=0.0, right=zz[-1]))

    def z(self, t):
        z = self.base(t)
        for ts, Tb, s in self.strokes:
            tau = t - ts
            if 0.0 <= tau <= Tb:
                z += s / 2 * (1 - math.cos(2 * math.pi * tau / Tb))
        return z

    def v(self, t, h=0.0005):
        return (self.z(t + h) - self.z(t - h)) / (2 * h)

    def tilt(self, t):
        tx = ty = 0.0
        for tc, Tt, ax, ay in self.tilts:
            if abs(t - tc) < Tt / 2:
                k = (1 + math.cos(2 * math.pi * (t - tc) / Tt)) / 2
                tx += ax * k
                ty += ay * k
        return tx, ty

    def prune(self, now):
        self.strokes = [s for s in self.strokes if s[0] + s[1] > now - 0.5]
        self.tilts = [s for s in self.tilts if s[0] + s[1] / 2 > now - 0.5]


class BallFilter:
    """Kalman filter on [height above the start plate level (mm), vertical speed (mm/s)],
    with impacts against the commanded plate motion."""

    DT = 0.0005

    def __init__(self, plate, e, sig_e, q_v, carry_sv=150.0):
        self.plate, self.e, self.sig_e, self.q_v = plate, e, sig_e, q_v
        self.carry_sv = carry_sv
        self.t = None
        self.x = np.zeros(2)
        self.P = np.diag([1.0, 25.0])
        self.hist = []        # (t, x, P) after each step, for the delayed updates
        self.impacts = []     # times of the impacts the filter saw

    def start(self, t):
        self.t = t
        self.x = np.array([self.plate.z(t), 0.0])
        self.P = np.diag([1.0, 25.0])
        self.hist = [(t, self.x.copy(), self.P.copy())]

    def _step(self, t, x, P):
        dt = self.DT
        carry_sv = self.carry_sv
        x = np.array([x[0] + x[1] * dt - 0.5 * G * dt * dt, x[1] - G * dt])
        F = np.array([[1.0, dt], [0.0, 1.0]])
        P = F @ P @ F.T + np.diag([0.0, self.q_v * dt])
        t += dt
        zp = self.plate.z(t)
        if x[0] <= zp:
            vp = self.plate.v(t)
            if x[1] < vp - 30.0:          # an impact
                v_rel = vp - x[1]
                x = np.array([zp, vp + self.e * v_rel])
                J = np.array([[1.0, 0.0], [0.0, -self.e]])
                P = J @ P @ J.T + np.diag([0.0, (self.sig_e * v_rel) ** 2])
                self.impacts.append(t)
            else:                         # resting on it / carried by it
                x = np.array([zp, max(x[1], vp)])
                P = np.diag([1.0, carry_sv ** 2])
        return t, x, P

    def advance(self, now):
        while self.t + self.DT <= now:
            self.t, self.x, self.P = self._step(self.t, self.x, self.P)
            self.hist.append((self.t, self.x.copy(), self.P.copy()))
        if len(self.hist) > 600:
            self.hist = self.hist[-400:]

    def update(self, t_meas, h_meas, sigma):
        """A measurement taken at t_meas (in the past): update there, run forward to now."""
        k = None
        for i in range(len(self.hist) - 1, -1, -1):
            if self.hist[i][0] <= t_meas:
                k = i
                break
        if k is None:
            return
        t, x, P = self.hist[k]
        S = P[0, 0] + sigma ** 2
        innov = h_meas - x[0]
        if abs(innov) > 4 * math.sqrt(S):  # outlier
            return
        K = P[:, 0] / S
        x = x + K * innov
        P = P - np.outer(K, P[0, :])
        now = self.t
        self.hist = self.hist[:k] + [(t, x.copy(), P.copy())]
        self.t, self.x, self.P = t, x, P
        self.impacts = [ti for ti in self.impacts if ti <= t]
        self.advance(now)

    def predict_impact(self, extra_s):
        """Next impact with the plate at its base + extra_s/2: (t_i, v_ball) or None."""
        h, v = self.x
        t0 = self.t
        zc = self.plate.base(t0) + extra_s / 2
        tau = None
        for _ in range(3):
            A, B, C = -0.5 * G, v, h - zc
            disc = B * B - 4 * A * C
            if disc < 0:
                return None
            tau = (-B - math.sqrt(disc)) / (2 * A)
            if tau <= 0:
                return None
            zc = self.plate.base(t0 + tau) + extra_s / 2
        return t0 + tau, v - G * tau


def run(seed=0, tq=0.4, h_target_mm=35.0, e_est=0.83, sig_e=0.05, q_v=20000.0, carry_sv=150.0, Tb=0.14, vp_max=150.0,
        tilt_gain=0.4, max_tilt_deg=1.2, sim_s=30.0, H0=12.0, launch_v=0.6, launch_up_g=1.5,
        launch_dn_g=5.0, radius_noise_px=None, viewer=None, debug=False, apex_gain=0.2):
    global USTEP_PER_DEG
    p = T.load_params(holding_torque_nm=tq)
    USTEP_PER_DEG = p["steps_per_rev"] * p["gear_ratio"] / 360
    if radius_noise_px is not None:
        p["radius_noise_px"] = radius_noise_px
    tw = T.Twin(p=p, seed=seed)
    d = tw.d
    tw.fw = FakeFW()
    cam = tw.cam
    r_ball = p["ball_radius_mm"]
    legs = []
    for i in range(4):
        a = T.LEGS[tw.leg_of_motor[i]]
        X, Y, _ = tw.camera_coords(d.body(f"link{a}").xpos)
        legs.append((X, Y))
    legs = np.array(legs)
    curve_deg, curve_z = plate_curve(tw, p)
    z_H0 = float(np.interp(H0, curve_deg, curve_z))

    def deg_of(z):
        return float(np.interp(z_H0 + z, curve_z, curve_deg))

    def mm_per_deg(z):
        a = deg_of(z)
        return float(np.interp(a + 0.5, curve_deg, curve_z) - np.interp(a - 0.5, curve_deg, curve_z))

    plate = Plate()
    flt = BallFilter(plate, e_est, sig_e, q_v, carry_sv)
    t0 = d.time

    def set_arms(t):
        tr = t - t0
        if tr < 2.0:
            deg = H0 * tr / 2.0 * np.ones(4)
        else:
            z = plate.z(t)
            tx, ty = plate.tilt(t)
            tilt_mm = -(math.tan(tx) * legs[:, 0] + math.tan(ty) * legs[:, 1])
            deg = deg_of(z) + tilt_mm / mm_per_deg(z)
        tw.fw.s[:] = tw.up_sign * np.round(deg * USTEP_PER_DEG).astype(np.int64)

    def zc_of(b):
        dd = math.hypot(b.u - cam.cx, b.v - cam.cy)
        return cam.fx * r_ball * math.sqrt(1 + (dd / cam.fx) ** 2) / (b.r - p["radius_bias_px"])

    def z_sigma(Zc):
        return Zc * Zc * p["radius_noise_px"] / (cam.fx * r_ball) + 0.5

    def do_launch(now):
        a_up, a_dn = launch_up_g * G, launch_dn_g * G
        v = launch_v * 1000
        T1, T2 = 2 * v / a_up, 2 * v / a_dn
        dt = 0.0005
        tt = np.arange(0, T1 + T2 + dt, dt)
        acc = np.where(tt < T1, a_up * np.sin(np.pi * tt / T1) ** 2, -a_dn * np.sin(np.pi * (tt - T1) / T2) ** 2)
        zz = np.cumsum(np.cumsum(acc) * dt) * dt
        plate.launch = (now + 0.01, tt, zz)

    xy_frames = []        # (t, x, y) camera, for the steering
    h_cmd = [h_target_mm]  # commanded apex, corrected from the filter's apex estimates
    flight_max = [0.0]; n_planned = [0]; n_imp_launch = [0]
    planned = [None]      # (t_i, t_start, s)

    def plan(now):
        h, v = flt.x
        if h - plate.z(flt.t) < 0.5 and v - plate.v(flt.t) < 50:
            return                                  # resting or carried
        if planned[0] is not None and planned[0][1] <= now:
            return                                  # the current stroke has started
        s_guess = 1.0
        Tb_ = Tb
        for _ in range(4):
            res = flt.predict_impact(s_guess)
            if res is None:
                return
            t_i, vb = res
            Tb_ = min(Tb, max(0.06, 4 * (t_i - now - 0.005)))
            v_out = math.sqrt(2 * G * h_cmd[0])
            vp = (v_out + e_est * vb) / (1 + e_est)
            vp = min(max(vp, 0.0), vp_max)
            s_new = vp * Tb_ / math.pi
            if abs(s_new - s_guess) < 0.05:
                break
            s_guess = s_new
        t_start = t_i - Tb_ / 4
        if min(t_start, t_i - 0.03) < now + 0.004:
            return                                  # too late to change
        plate.strokes = [s for s in plate.strokes if s[0] <= now] + [(t_start, Tb_, s_new)]
        last_imp = flt.impacts[-1] if flt.impacts else -1.0
        pts = [f for f in xy_frames if f[0] > last_imp + 0.01]
        ax = ay = 0.0
        if len(pts) >= 3:
            tt = np.array([f[0] for f in pts]) - t_i
            A = np.vstack([np.ones_like(tt), tt]).T
            cx = np.linalg.lstsq(A, np.array([f[1] for f in pts]), rcond=None)[0]
            cy = np.linalg.lstsq(A, np.array([f[2] for f in pts]), rcond=None)[0]
            T_next = 2 * v_out / G
            v_rel = vp - vb
            lim = math.radians(max_tilt_deg)
            ax = max(-lim, min(lim, (-tilt_gain * cx[0] / T_next - cx[1]) / ((1 + e_est) * v_rel)))
            ay = max(-lim, min(lim, (-tilt_gain * cy[0] / T_next - cy[1]) / ((1 + e_est) * v_rel)))
        plate.tilts = [s for s in plate.tilts if s[0] - s[1] / 2 <= now] + [(t_i, 0.06, ax, ay)]
        planned[0] = (t_i, min(t_start, t_i - 0.03), s_new)

    placed, launched = False, False
    rest_since, last_launch, launches = None, -10.0, 0
    lower_until = None
    plate_ref = None; rest_z_true = None
    zc_rest, zc_ref = [], None
    apex, cur_apex, airborne = [], 0.0, False
    drift, slips = 0.0, 0
    det_prev = tw.lost_steps.copy()
    imp_err = []
    while d.time - t0 < sim_s:
        now = d.time
        tr = now - t0
        if not placed and tr > 2.5:
            tw.place_ball(0, 0)
            placed = True
        set_arms(now)
        for t_send, ts, b in tw.step():
            if not b.found:
                continue
            t_mid = ts - p["exposure_ms"] / 2000
            Zc = zc_of(b)
            if tr < 4.0:
                if tr > 3.0:
                    zc_rest.append(Zc)
                continue
            if zc_ref is None:
                zc_ref = float(np.median(zc_rest))
                flt.start(now)
                rest_z_true = d.xpos[tw.bid][2] * 1000
            flt.advance(now)
            flt.update(t_mid, Zc - zc_ref, z_sigma(Zc))
            pc = cam.bd.PLATE_CENTRE_MM
            bx = (b.u - cam.cx) * Zc / cam.fx - pc[0]
            by = (b.v - cam.cy) * Zc / cam.fy - pc[1]
            xy_frames.append((t_mid, bx, by))
            xy_frames[:] = xy_frames[-30:]
            plan(now)
        if flt.t is not None:
            flt.advance(now)
            if int(tr / tw.dt) % 4 == 0:
                plan(now)
            if debug and 4.5 < tr < 6.0 and int(tr / tw.dt) % 10 == 0:
                vt = d.qvel[tw.P.ball_v + 2] * 1000
                print(f"t={tr:.3f} filt h {flt.x[0]:6.1f} v {flt.x[1]:6.0f} sd {math.sqrt(flt.P[0,0]):4.1f} | true h {d.xpos[tw.bid][2]*1000-rest_z_true:6.1f} v {vt:6.0f} | plate cmd {plate.z(now):5.1f} tilt {np.round(np.degrees(plate.tilt(now)),2)} strokes {len(plate.strokes)} arms {np.round(tw.arm_deg(),1)}")
        if planned[0] is not None and now > planned[0][0] + 0.01:
            planned[0] = None
            n_planned[0] += 1
            if apex_gain > 0 and n_planned[0] > 5 and flight_max[0] > 0.5 * h_target_mm:
                h_cmd[0] += apex_gain * (h_target_mm - flight_max[0])
                h_cmd[0] = min(max(h_cmd[0], 0.5 * h_target_mm), 1.5 * h_target_mm)
            flight_max[0] = 0.0
        # apex correction: the filter's highest estimate over each flight
        if flt.t is not None:
            flight_max[0] = max(flight_max[0], flt.x[0] - plate.base(flt.t))
        plate.prune(now)
        if plate_ref is None and tr > 3.9:
            plate_ref = d.site('plate_centre').xpos[2] * 1000
        if flt.t is not None:
            h_, v_ = flt.x
            if h_ - plate.z(flt.t) < 0.5 and abs(v_ - plate.v(flt.t)) < 50:
                if rest_since is None:
                    rest_since = now
            else:
                rest_since = None
        if zc_ref is not None and tr > 4.5 and launched and rest_since is not None \
                and now - rest_since > 0.6 and now - last_launch > 1.5 and lower_until is None:
            # the ball is resting: bring the plate smoothly back to the start height, then launch again
            b0 = plate.base(now)
            dur = max(0.6, abs(b0) / 40.0)
            tt_ = np.arange(0, dur + 0.0005, 0.0005)
            plate.base0 = 0.0
            plate.launch = (now, tt_, b0 * (1 + np.cos(np.pi * tt_ / dur)) / 2)
            lower_until = now + dur + 0.3
        if zc_ref is not None and tr > 4.5 and (not launched or (lower_until is not None and now > lower_until)):
            plate.launch = None
            plate.base0 = 0.0
            do_launch(now)
            launched = True
            lower_until = None
            last_launch = now
            launches += 1
            n_planned[0] = 0
        # truth, for the report only
        n = T.Pose.plate_normal(d)
        c = d.site("plate_centre").xpos
        gap = float((d.xpos[tw.bid] - c) @ n) * 1000 - r_ball
        if gap > 1.0:
            airborne = True
            cur_apex = max(cur_apex, gap)
        elif airborne and gap < 0.3:
            airborne = False
            if tr > 6.5:
                apex.append(cur_apex)
                if flt.impacts:
                    imp_err.append(now - min(flt.impacts, key=lambda ti: abs(ti - now)))
            cur_apex = 0.0
        X, Y, _ = tw.camera_coords(d.xpos[tw.bid])
        if tr > 6.5:
            drift = max(drift, math.hypot(X, Y))
        det = tw.lost_steps
        slips += int(np.sum(det != det_prev))
        det_prev = det.copy()
        if viewer is not None and int(tr / tw.dt) % 33 == 0:
            viewer(tw)
        if tr > 6 and not tw.ball_on_plate():
            break
    ap = np.array(apex) if apex else np.array([0.0])
    ie = np.array(imp_err) * 1000 if imp_err else np.array([0.0])
    return dict(seed=seed, tq=tq, h_target=h_target_mm, sim_s=round(d.time - t0, 1), bounces=len(apex), launches=launches,
                apex_mm_median=round(float(np.median(ap)), 1),
                apex_mm_p10_p90=[round(float(np.percentile(ap, 10)), 1), round(float(np.percentile(ap, 90)), 1)],
                impact_timing_ms_median_abs=round(float(np.median(np.abs(ie))), 1),
                h_cmd_end=round(h_cmd[0], 1), max_drift_mm=round(drift, 1), slips=slips,
                on_plate=bool(tw.ball_on_plate()))


def make_viewer(slow):
    import time
    import mujoco.viewer
    st = {}

    def cb(tw):
        if "v" not in st:
            st["v"] = mujoco.viewer.launch_passive(tw.m, tw.d)
            st["t"], st["s"] = time.time(), tw.d.time
        if not st["v"].is_running():
            raise SystemExit
        st["v"].sync()
        ahead = (tw.d.time - st["s"]) / slow - (time.time() - st["t"])
        if ahead > 0:
            time.sleep(ahead)
    cb.st = st
    return cb


if __name__ == "__main__":
    kw = json.loads(sys.argv[1]) if len(sys.argv) > 1 else {}
    if kw.pop("view", False):
        kw["viewer"] = make_viewer(kw.pop("slow", 0.25))
    else:
        kw.pop("slow", None)
    try:
        print(json.dumps(run(**kw)))
    finally:
        # close the viewer before the interpreter exits (it crashed on exit otherwise)
        v = getattr(kw.get("viewer"), "st", {}).get("v")
        if v is not None:
            v.close()
            # the viewer's render thread still crashed in the interpreter's teardown:
            # skip the teardown (the result is already printed)
            sys.stdout.flush()
            os._exit(0)
