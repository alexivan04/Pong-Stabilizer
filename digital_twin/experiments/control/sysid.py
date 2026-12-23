"""System identification for the model-based controllers (LQR, MPC), on the twin.

Runs the firmware's PID on CIRCLE, STAR and the step patterns and records, every
5 ms: the PID's commanded tilt (the firmware's motorAngles, read from the host
library), the arms' real tilt share, and the ball's true position. Fits

    x'' = -b * u_actual(t)             (ball on the plate, per axis)
    u_actual = u_cmd through a first-order lag tau and a dead time

and prints b, tau, the dead time and the fit quality.

    python experiments/control/sysid.py [out.npz]
"""
import ctypes, math, struct, sys, os
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
from twin import Twin, UartLink

def shares_pid(m):
    """(u_x, u_y) in the PID's own sign (x'' = -b u) from the four arm shares m (deg, + up)."""
    # motorAngles = [-p + r, p + r, p - r, -p - r] with r = -roll_pid, p = pitch_pid; share = -motorAngles
    ma = -np.asarray(m)
    r = (ma[0] + ma[1] - ma[2] - ma[3]) / 4
    p = (-ma[0] + ma[1] + ma[2] - ma[3]) / 4
    return np.array([-r, p])

def record(seconds_per=(30, 30, 40, 40), patterns=(1, 2, 5, 6), seed=0):
    tw = Twin(seed=seed); lnk = UartLink(tw)
    ma = (ctypes.c_float * 4).in_dll(tw.fw.L, "motorAngles")
    tw.place_ball(0, 0); lnk.send(3, b"")
    rows = []
    def run(sec):
        t_end = tw.d.time + sec
        nxt = tw.d.time
        while tw.d.time < t_end:
            for t_send, ts, ball in tw.step():
                lnk.ball(ball, t_send, ts)
            if tw.d.time >= nxt:
                nxt += 0.005
                a = tw.arm_deg()
                X, Y, _ = tw.camera_coords(tw.d.xpos[tw.bid])
                cmd = -np.array([ma[i] for i in range(4)])      # commanded shares, + up
                rows.append([tw.d.time, X, Y, *shares_pid(-cmd), *shares_pid(-(a - a.mean())), *a])
            if int(tw.d.time / tw.dt) % 20 == 0: tw.fw.read()
    run(8)
    for p, s in zip(patterns, seconds_per):
        lnk.send(4, struct.pack("<B", p)); run(s)
    return np.array(rows)

def fit(R):
    t, X, Y = R[:, 0], R[:, 1], R[:, 2]
    out = {}
    for ax, pos, uc, ua in (("x", X, R[:, 3], R[:, 5]), ("y", Y, R[:, 4], R[:, 6])):
        dt = 0.005
        # acceleration of the true ball, smoothed (central differences over 4 samples)
        acc = (np.roll(pos, -4) - 2 * pos + np.roll(pos, 4)) / (4 * dt) ** 2
        sel = slice(20, -20)
        # b from the real arms (shares measured on the arms, no lag)
        A = np.c_[ua[sel], np.ones_like(ua[sel])]
        (k, c), *_ = np.linalg.lstsq(A, acc[sel], rcond=None)
        res = acc[sel] - A @ np.array([k, c])
        # the arms against the command: dead time + first-order lag, by grid search
        best = None
        for dead in range(0, 12):                  # x 5 ms
            for tau in np.arange(0.002, 0.08, 0.002):
                a = math.exp(-dt / tau)
                y = np.zeros_like(uc); s = ua[0]
                for i in range(len(uc)):
                    s = a * s + (1 - a) * uc[max(0, i - dead)]
                    y[i] = s
                e = float(np.mean((y[sel] - ua[sel]) ** 2))
                if best is None or e < best[0]: best = (e, dead, tau)
        out[ax] = dict(b=-k, bias=c, acc_r2=1 - res.var() / acc[sel].var(),
                       dead_ms=best[1] * 5, tau_ms=best[2] * 1000, arm_rms=math.sqrt(best[0]),
                       u_rms=float(uc.std()))
    return out

if __name__ == "__main__":
    R = record()
    if len(sys.argv) > 1: np.savez_compressed(sys.argv[1], R=R)
    for ax, v in fit(R).items():
        print(ax, {k: round(float(x), 4) for k, x in v.items()})
