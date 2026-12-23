"""Gain margin of the LQR loop as the firmware runs it, on the linear model alone.

    python experiments/control/margin.py [out.png]

The plant's b is k times what the design assumes; for each disturbance-estimate drift
(design.py --d-drift) this finds the band of k where the loop still settles. The loop
is the firmware's: 5 ms ticks, a frame every 1/60 s seen 35 ms late, the delayed-
innovation estimator of modelControl.cpp, the LQR with its d feed-forward, the
command one tick dead and then the arms' 34 ms lag. No limits, no noise: an unstable
loop shows as growth, read from the envelope of a small initial offset.
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import design as D

TICKS_DELAY = round(D.MEAS_DELAY / D.TS)


def growth(K, L, B, k, secs=40.0):
    """Ratio of the late envelope to the early one: > 1 grows (unstable)."""
    Bt = k * B
    a = np.exp(-D.TS / D.TAU)
    x, v, p, q = 10.0, 0.0, 0.0, 0.0          # true plant
    ex, ev, ed, ep, eq = 10.0, 0.0, 0.0, 0.0, 0.0   # estimate
    hist = [ex] * 16
    xs = [x] * 16
    head = 0
    env = []
    n = int(secs / D.TS)
    next_frame = 0.0
    for i in range(n):
        t = i * D.TS
        # command (LQR with the level feed-forward, target 0)
        pref = ed / B
        u = pref - (K[0] * ex + K[1] * ev + K[2] * (ep - pref) + K[3] * (eq - pref))
        # true plant over one tick (q is last tick's command: one tick dead)
        acc = -Bt * p
        x += D.TS * v + 0.5 * D.TS ** 2 * acc
        v += D.TS * acc
        p = a * p + (1 - a) * q
        q = u
        # estimator predict, as ctlPredict
        acc = -B * ep + ed
        ex += D.TS * ev + 0.5 * D.TS ** 2 * acc
        ev += D.TS * acc
        ep = a * ep + (1 - a) * eq
        eq = u
        head = (head + 1) % 16
        hist[head] = ex
        xs[head] = x
        # a frame: the ball as it was TICKS_DELAY ago
        if t >= next_frame:
            next_frame += 1 / 60.0
            z = xs[(head - TICKS_DELAY) % 16]
            y = z - hist[(head - TICKS_DELAY) % 16]
            dx, dv, dd = L[0] * y, L[1] * y, L[2] * y
            for j in range(TICKS_DELAY + 1):
                tj = j * D.TS
                hist[(head - TICKS_DELAY + j) % 16] += dx + tj * dv + 0.5 * tj * tj * dd
            tb = TICKS_DELAY * D.TS
            ex += dx + tb * dv + 0.5 * tb * tb * dd
            ev += dv + tb * dd
            ed += dd
        env.append(abs(x))
        if abs(x) > 1e9:
            return np.inf
    env = np.array(env)
    m = len(env) // 4
    return env[-m:].max() / max(env[m:2 * m].max(), 1e-12)


def band(d_drift, ks):
    a = D.args(["--d-drift", str(d_drift)])
    D.B = D.B0
    o = D.design(a)
    stable = [k for k in ks if growth(o["K"], o["L"], D.B, k) < 1.0]
    return (min(stable), max(stable)) if stable else (np.nan, np.nan), stable

def twin_points(data_dir):
    """The twin's mismatch runs, from tabulate.py's batch_*.json: (d_drift, true/design b, ball lost?).
    A design 'b=0.7' believes b is 0.7 of the identified one, so the plant is 1/0.7 of the model."""
    import glob
    import json
    import re
    default_drift = {"rob1": 200}            # the design's default was 200 when rob1 ran, 1000 after
    pts = []
    for f in glob.glob(os.path.join(data_dir, "batch_*.json")):
        tag = os.path.basename(f)[6:-5]
        for r in json.load(open(f)):
            mb = re.search(r"(?:^|_)b(\d+p?\d*)", r["design"])
            md = re.search(r"d_drift(\d+)", r["design"])
            if not mb or r["variant"] != "nominal" or r["ctrl"] == "pid":
                continue
            b = float(mb.group(1).replace("p", "."))
            dd = float(md.group(1)) if md else default_drift.get(tag, 1000)
            pts.append((dd, 1 / b, r["ctrl"], (r.get("losses_max") or 0) > 0))
    return pts


if __name__ == "__main__":
    ks = np.round(np.exp(np.linspace(np.log(0.2), np.log(4.0), 61)), 3)
    drifts = [100, 200, 300, 500, 700, 1000, 2000, 3000]
    rows = []
    for dd in drifts:
        (lo, hi), stable = band(dd, ks)
        # contiguous band around k = 1
        rows.append((dd, lo, hi))
        print(f"d_drift {dd:5d}: stable for true/design b in [{lo:.2f}, {hi:.2f}] (of {ks[0]}..{ks[-1]})", flush=True)
    if len(sys.argv) > 1:
        import json
        import matplotlib
        import matplotlib.ticker
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        r = np.array(rows, float)
        fig, ax = plt.subplots(figsize=(7, 3.6))
        ax.fill_between(r[:, 0], r[:, 1], r[:, 2], color="#0072B2", alpha=0.25, lw=0, label="stable (LQR, linear model)")
        ax.plot(r[:, 0], r[:, 1], color="#0072B2", lw=1.5); ax.plot(r[:, 0], r[:, 2], color="#0072B2", lw=1.5)
        ax.axhline(1.0, color="#555", lw=1, ls="--"); ax.text(drifts[0], 1.03, "model = plant", fontsize=8, color="#555")
        ax.set_xscale("log"); ax.set_yscale("log")
        ax.set_xlabel("d_drift (how fast the level-error estimate may move)")
        ax.set_ylabel("true b / design b")
        ax.set_yticks([0.25, 0.5, 1, 2, 4], ["0.25", "0.5", "1", "2", "4"])
        ax.yaxis.set_minor_formatter(matplotlib.ticker.NullFormatter())
        ax.text(drifts[0] * 1.05, ks[0] * 1.06, "(sweep floor: lower is stable too)", fontsize=7, color="#555")
        ax.grid(alpha=0.25, lw=0.6, which="both")
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        data = os.path.join(os.path.dirname(sys.argv[1]), "..", "data")
        for dd, k, ctrl, lost in twin_points(data):
            dx = dd * (1.06 if ctrl == "mpc" else 0.94)     # LQR left, MPC right of the column
            ax.plot(dx, k, "x" if lost else "o", ms=7, mew=2, color="#D55E00" if lost else "#009E73",
                    mfc="none" if not lost else None)
        ax.plot([], [], "o", mfc="none", color="#009E73", mew=2, label="twin: kept the ball")
        ax.plot([], [], "x", color="#D55E00", mew=2, label="twin: lost it (LQR left, MPC right)")
        ax.legend(frameon=False, fontsize=8, loc="lower right")
        plt.tight_layout(); plt.savefig(sys.argv[1], dpi=110, bbox_inches="tight")
        json.dump([dict(d_drift=a, k_min=b, k_max=c) for a, b, c in rows],
                  open(os.path.join(data, "margin_linear.json"), "w"), indent=1)
