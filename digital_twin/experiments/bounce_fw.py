"""The firmware's bouncer (teensy_code/src/bounce.cpp, built with -DBOUNCE_MODE)
on the twin: the real firmware centres the ball, launches it and keeps it
bouncing; this script plays the Pi (pi_code/ball_tracking/bounce_run.py):
ball packets with the frame's age, the height's sigma and the one-frame height.

    python experiments/bounce_fw.py                         # 40 s, summary
    python experiments/bounce_fw.py '{"view": true}'        # watch it
    python experiments/bounce_fw.py '{"e": 0.65, "plate_stiff": 0.5}'   # robustness
"""
import json
import math
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
import twin as T


def run(seed=0, tq=0.4, seconds=40.0, x0=20.0, y0=-10.0, view=False, h_target=40.0, e_est=0.75,
        flags="", slow=1.0, zc_scale=1.0, age_err_s=0.0, arm_offset_deg=None,
        kick_mm_s=0.0, kick_angle_deg=180.0, cam_tilt_deg=0.0,
        pattern_on_s=None, pattern_off_s=None, heights=(), **over):
    # heights: [[t, mm], ...], bounce heights requested at those times (the GUI's slider)
    # pattern_on_s: the default firmware instead, balancing (CENTER) until then,
    # then the BOUNCE pattern (7) until pattern_off_s, then CENTER again (the GUI's keys)
    default_fw = pattern_on_s is not None
    lib = f"libfirmware_bounce_{abs(hash((h_target, e_est, flags, pattern_on_s is None))) % 10**8}.so"
    subprocess.run([os.path.join(T.FW_DIR, "build.sh")], check=True, stdout=subprocess.DEVNULL,
                   env=dict(os.environ, OUT=lib, EXTRA_FLAGS=("" if default_fw else "-DBOUNCE_MODE ") + f"-DBNC_H_TARGET={float(h_target)}f "
                                                             f"-DBNC_E_EST={float(e_est)}f {flags}"))
    T.FW_LIB = os.path.join(T.FW_DIR, lib)
    p = T.load_params(holding_torque_nm=tq)
    p.update(over)
    tw = T.Twin(p=p, seed=seed, verbose_fw=True)
    tw.remove_ball()
    if arm_offset_deg:   # unequal zeros: the plate is tilted when commanded level
        tw.theta0 = tw.theta0 + tw.up_sign * np.radians(np.array(arm_offset_deg, float))
        tw.cmd_prev = tw.theta0.copy()
    lnk = T.UartLink(tw)
    lnk.send(3, b"")
    if default_fw:
        lnk.send(4, bytes([0]))
    sent_on = sent_off = False
    d, cam = tw.d, tw.cam
    r_ball = p["ball_radius_mm"]
    E = p["exposure_ms"] / 1000

    def zc_of(b):
        dd = math.hypot(b.u - cam.cx, b.v - cam.cy)
        return cam.fx * r_ball * math.sqrt(1 + (dd / cam.fx) ** 2) / (b.r - p["radius_bias_px"])

    def z_sigma(zc):
        return zc * zc * p["radius_noise_px"] / (cam.fx * r_ball) + 0.5

    zc_ref0 = 187.0
    viewer = None
    if view:
        import mujoco.viewer
        viewer = mujoco.viewer.launch_passive(tw.m, d)
    t0 = d.time
    placed = False
    apex, cur, airborne, hop_t = [], 0.0, False, []
    rx, counts = b"", []       # (t, hops counted by the firmware) from its status packets
    todo, max_arm = [list(h) for h in heights], 0.0
    drift, max_lost = 0.0, 0
    lost_at = None
    lost_log = []
    kicked, calm = False, 0.0
    import time as _t
    wall0 = _t.time()
    while d.time - t0 < seconds:
        tr = d.time - t0
        while todo and tr >= todo[0][0]:
            lnk.send(7, __import__("struct").pack("<f", todo.pop(0)[1]))
        max_arm = max(max_arm, float(np.max(tw.arm_deg())))
        rx += tw.fw.read()
        while (k := rx.find(b"\xaa\x06\x2c")) >= 0 and len(rx) >= k + 49:
            v = __import__("struct").unpack("<BBHHHfffffffff", rx[k + 3:k + 47])
            counts.append((tr, v[2], v[3], v[6], v[13]))
            rx = rx[k + 49:]
        if default_fw and not sent_on and tr >= pattern_on_s:
            lnk.send(4, bytes([7])); sent_on = True
        if default_fw and pattern_off_s and not sent_off and tr >= pattern_off_s:
            lnk.send(4, bytes([0])); sent_off = True
        if not placed and tr > 2.2:
            tw.place_ball(x0, y0)
            placed = True
        for t_send, ts, b in tw.step():
            if not placed:
                continue
            if b.found and b.r > p["radius_bias_px"] + 1:
                zc = zc_of(b)
                mid = ts - E * (1 - cam.a) + E / 2
                zr = zc_ref0 + (zc - zc_ref0) * zc_scale   # a height scale error around the resting height
                extra = (t_send - mid + age_err_s, z_sigma(zc), zr)
            else:
                extra = (0.0, 0.0, 0.0)
            import struct
            bx = b.x
            if cam_tilt_deg and b.found and extra[2] > 0:   # a tilted camera sees height as sideways motion
                bx += (extra[2] - zc_ref0) * math.tan(math.radians(cam_tilt_deg))
            lnk.send(1, struct.pack("<Bffffff", 1 if b.found else 0, bx, b.y, b.z, *extra), t_send)
        if placed:
            n = T.Pose.plate_normal(d)
            c = d.site("plate_centre").xpos
            gap = float((d.xpos[tw.bid] - c) @ n) * 1000 - r_ball
            vz = d.qvel[tw.P.ball_v + 2] * 1000
            if kick_mm_s and not kicked and gap > 1.0 and vz > 600:   # a launch (strokes give < 600)
                tw.tap(kick_mm_s, math.radians(kick_angle_deg))     # the rig's sideways throw
                kicked = True
            if kicked and abs(vz) < 30 and gap < 0.3:
                calm += tw.dt
                if calm > 0.5:
                    kicked, calm = False, 0.0
            else:
                calm = 0.0
            if gap > 1.0:
                airborne, cur = True, max(cur, gap)
            elif airborne and gap < 0.3:
                airborne = False
                if cur > 5:
                    apex.append(cur)
                    hop_t.append(tr)
                cur = 0.0
            X, Y, _ = tw.camera_coords(d.xpos[tw.bid])
            if apex:
                drift = max(drift, math.hypot(X, Y))
            if lost_at is None and tr > 3 and not tw.ball_on_plate():
                lost_at = round(tr, 2)
        lost_now = int(np.abs(tw.lost_steps).max())
        if lost_now > max_lost:
            lost_log.append((round(tr, 3), [int(v) for v in tw.lost_steps], [round(v, 1) for v in tw.arm_deg()]))
        max_lost = max(max_lost, lost_now)
        if viewer is not None and int(tr / tw.dt) % 33 == 0:
            viewer.sync()
            lag = (d.time - t0) * slow - (_t.time() - wall0)
            if lag > 0:
                _t.sleep(lag)
        if lost_at is not None and tr > lost_at + 2:
            break
    if viewer is not None:
        viewer.close()
    ap = np.array(apex) if apex else np.array([0.0])
    by_h = []
    def counted(t1, t2):
        c = [v for v in counts if t1 <= v[0] <= t2]
        return sum(max(0, b[2] - a[2]) for a, b in zip(c, c[1:]))
    hop_check = []     # per height: real hops, counted hops, real apex, the firmware's apex
    for i, (t1, h) in enumerate(heights):
        t2 = heights[i + 1][0] if i + 1 < len(heights) else seconds
        ap_ = [v for v, th in zip(apex, hop_t) if t1 <= th <= t2]
        fa = [v[3] for v in counts if (t1 + t2) / 2 <= v[0] <= t2]
        hop_check.append((h, len(ap_), counted(t1, t2), round(float(np.median(ap_[len(ap_) // 2:] or [0])), 1), round(float(np.median(fa or [0])), 1)))
    for i, (t1, h) in enumerate(heights):   # the hops once settled at each height
        t2 = heights[i + 1][0] if i + 1 < len(heights) else seconds
        a = [v for v, th in zip(apex, hop_t) if t1 + 0.5 * (t2 - t1) < th <= t2]
        by_h.append((h, len(a) / (0.5 * (t2 - t1)), *(np.percentile(a, [10, 50, 90]) if a else (0, 0, 0))))
    return dict(bounces=len(apex), counted=counted(0, seconds), hop_check=hop_check, first_hop_at=round(hop_t[0], 2) if hop_t else None,
                apex_median=round(float(np.median(ap)), 1),
                apex_p10_p90=(round(float(np.percentile(ap, 10)), 1), round(float(np.percentile(ap, 90)), 1)),
                by_height=[tuple(round(float(v), 1) for v in b) for b in by_h], max_arm_deg=round(max_arm, 1),
                max_drift_mm=round(drift, 1), ball_lost_at=lost_at, lost_steps=max_lost,
                lost_log=lost_log[:12])


if __name__ == "__main__":
    kw = json.loads(sys.argv[1]) if len(sys.argv) > 1 else {}
    res = run(**kw)
    for k, v in res.items():
        print(f"{k}: {v}", flush=True)
    os._exit(0)
