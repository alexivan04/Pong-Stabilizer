"""The launch-only dry run (teensy_code/src/dryRun.cpp, -DBOUNCE_DRY_RUN
-DDRY_LAUNCH_ONLY) on the twin, with a ball: the firmware centres the ball with
the PID while the plate holds still, then launches it and lets it bounce out on
the still plate. Reports where the ball was at each launch and how high it went.

    python experiments/launch_test.py
    python experiments/launch_test.py '{"x0": 30, "y0": -20, "view": true}'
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

LIB = os.path.join(T.FW_DIR, "libfirmware_launch.so")
# launch times (s from START), from dryRun.cpp: rampS + k * cycleLen + DRY_HOLD_S
def launch_times(v=600.0, up=1.5, dn=5.0):
    T1, T2 = 2 * v / (up * 9810), 2 * v / (dn * 9810)
    top = v * T1 / 2 + v * T2 / 2
    cycle = 5.0 + T1 + T2 + 0.17 + 18 * 0.17 + max(0.6, top / 40)
    return [2.0 + k * cycle + 5.0 for k in range(5)], top


def run(seed=0, tq=0.4, seconds=52.0, x0=25.0, y0=-15.0, view=False, v=600.0, up=1.5, dn=5.0, **over):
    subprocess.run([os.path.join(T.FW_DIR, "build.sh")], check=True, stdout=subprocess.DEVNULL,
                   env=dict(os.environ, EXTRA_FLAGS=f"-DBOUNCE_DRY_RUN -DDRY_LAUNCH_ONLY -DLAUNCH_V_MM_S={float(v)}f -DLAUNCH_UP={float(up)}f -DLAUNCH_DN={float(dn)}f",
                            OUT=f"libfirmware_launch_{v:g}_{up:g}_{dn:g}.so"))
    T.FW_LIB = os.path.join(T.FW_DIR, f"libfirmware_launch_{v:g}_{up:g}_{dn:g}.so")
    LAUNCH_AT, top = launch_times(v, up, dn)
    worst_lag, max_arm, max_lost = 0.0, 0.0, 0
    p = T.load_params(holding_torque_nm=tq)
    p.update(over)
    tw = T.Twin(p=p, seed=seed)
    tw.remove_ball()
    lnk = T.UartLink(tw)
    lnk.send(3, b"")
    d = tw.d
    t0 = d.time
    viewer = None
    if view:
        import mujoco.viewer
        viewer = mujoco.viewer.launch_passive(tw.m, d)
    placed = False
    launches, hops, log = [], [], []
    airborne, apex = False, 0.0
    r_ball = p["ball_radius_mm"]
    lost_at = None
    while d.time - t0 < seconds:
        tr = d.time - t0
        if not placed and tr > 2.2:
            tw.place_ball(x0, y0)
            placed = True
        for t_send, ts, b in tw.step():
            if placed:
                lnk.ball(b, t_send, ts)
        if len(launches) < len(LAUNCH_AT) and tr >= LAUNCH_AT[len(launches)]:
            X, Y, _ = tw.camera_coords(d.xpos[tw.bid])
            launches.append((round(tr, 2), round(X, 1), round(Y, 1)))
        cmd = tw.theta0 + tw.up_sign * tw.fw.steps() * tw.rad_per_step
        worst_lag = max(worst_lag, float(np.max(np.abs(cmd - d.qpos[tw.qadr]))))
        max_arm = max(max_arm, float(np.max(tw.arm_deg())))
        max_lost = max(max_lost, int(np.abs(tw.lost_steps).max()))
        if placed:
            n = T.Pose.plate_normal(d)
            c = d.site("plate_centre").xpos
            gap = float((d.xpos[tw.bid] - c) @ n) * 1000 - r_ball
            if gap > 1.0:
                airborne, apex = True, max(apex, gap)
            elif airborne and gap < 0.3:
                airborne = False
                hops.append((round(tr, 2), round(apex, 1)))
                apex = 0.0
            if lost_at is None and tr > 3 and not tw.ball_on_plate():
                lost_at = round(tr, 2)
        if viewer is not None and int(tr / tw.dt) % 33 == 0:
            viewer.sync()
    if viewer is not None:
        viewer.close()
    return dict(top_mm=round(top, 1), worst_arm_lag_deg=round(math.degrees(worst_lag), 2),
                max_arm_deg=round(max_arm, 1), launches=launches, hops=[h for h in hops if h[1] > 2.0], lost_at=lost_at,
                lost_steps_during=max_lost, lost_steps_end=int(np.abs(tw.lost_steps).max()))


if __name__ == "__main__":
    kw = json.loads(sys.argv[1]) if len(sys.argv) > 1 else {}
    res = run(**kw)
    for k, v in res.items():
        print(f"{k}: {v}", flush=True)
    os._exit(0)
