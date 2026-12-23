"""The ball's path against the target on CIRCLE and FIGURE 8, one column per log.

    python experiments/control/plot_paths.py out.png name=log.csv.gz ...
"""
import csv
import gzip
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load(p):
    with gzip.open(p, "rt") as f:
        r = list(csv.DictReader(f))
    g = lambda k: np.array([float(x[k]) for x in r])
    return dict(t=g("t"), x=g("x"), y=g("y"), tx=g("target_x"), ty=g("target_y"),
                found=np.array([x["found"] in ("1", "True") for x in r]), phase=np.array([x["phase"] for x in r]))


COLOURS = {"pid": "#E69F00", "lqr": "#0072B2", "mpc": "#009E73"}   # Okabe-Ito: one colour per controller
colour = lambda name, i: COLOURS.get(name.split()[0].lower(), ["#CC79A7", "#56B4E9", "#D55E00"][i % 3])

out, logs = sys.argv[1], [a.rpartition("=") for a in sys.argv[2:]]
fig, axs = plt.subplots(2, len(logs), figsize=(3.6 * len(logs), 7), squeeze=False)
for j, (name, _, p) in enumerate(logs):
    d = load(p)
    for i, ph in enumerate(("CIRCLE", "FIGURE 8")):
        ax = axs[i, j]
        win = d["phase"] == ph
        t0 = d["t"][win][0]
        win &= d["t"] > t0 + 20          # past the blend-in
        # a dropped frame logs the ball at 0, and the Teensy's echo of it a target of 0 two
        # rows later: those rows are left out, and the lines broken there (NaN), not joined
        ok = d["found"] & np.roll(d["found"], 1) & np.roll(d["found"], 2)
        sel = win & ok
        gap = lambda v: np.where(ok, v, np.nan)[win]
        ax.plot(gap(d["tx"]), gap(d["ty"]), color="k", lw=1, label="target")
        ax.plot(gap(d["x"]), gap(d["y"]), lw=1, alpha=0.85, color=colour(name, j), label="ball")
        e = np.hypot(d["x"][sel] - d["tx"][sel], d["y"][sel] - d["ty"][sel])
        ax.set_title(f"{name}: {ph}, {e.mean():.1f} mm from the target", fontsize=10)
        ax.set_aspect("equal"); ax.set_xlim(-85, 85); ax.set_ylim(-85, 85); ax.grid(alpha=0.3)
        if i == 1:
            ax.set_xlabel("x, mm")
        if j == 0:
            ax.set_ylabel("y, mm")
axs[0, 0].legend(loc="upper left", fontsize=8)
plt.tight_layout()
plt.savefig(out, dpi=90, bbox_inches="tight")
