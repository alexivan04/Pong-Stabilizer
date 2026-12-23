"""Step responses (STEP_X) of several simulated logs, one figure.

    python experiments/control/plot_steps.py out.png name=log.csv.gz ...
"""
import gzip, os, sys
import numpy as np
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt

def load(p):
    import csv
    with gzip.open(p, "rt") as f:
        r = list(csv.DictReader(f))
    t = np.array([float(x["t"]) for x in r]); ph = np.array([x["phase"] for x in r])
    x = np.array([float(x["x"]) for x in r]); tx = np.array([float(x["target_x"]) for x in r])
    ok = np.array([x["found"] in ("1", "True") for x in r])
    ok &= np.roll(ok, 1) & np.roll(ok, 2)   # a dropped frame logs x = 0, and the Teensy's echo of it a target of 0
    return t[ok], ph[ok], x[ok], tx[ok]

COLOURS = {"pid": "#E69F00", "lqr": "#0072B2", "mpc": "#009E73"}   # Okabe-Ito: one colour per controller
colour = lambda name, i: COLOURS.get(name.split()[0].lower(), ["#CC79A7", "#56B4E9", "#D55E00"][i % 3])

out = sys.argv[1]
fig, ax = plt.subplots(figsize=(11, 4))
for i, a in enumerate(sys.argv[2:]):
    name, _, p = a.rpartition("=")
    t, ph, x, tx = load(p)
    sel = ph == "STEP_X"
    t0 = t[sel][0]
    w = sel & (t < t0 + 20)
    if i == 0:
        ax.plot(t[w] - t0, tx[w], color="k", lw=1, label="target")
    ax.plot(t[w] - t0, x[w], lw=1.6, color=colour(name, i), label=name)
ax.set_xlabel("s into STEP_X"); ax.set_ylabel("x, mm"); ax.legend(loc="upper right", frameon=False); ax.grid(alpha=0.25, lw=0.6)
for k in ("top", "right"): ax.spines[k].set_visible(False)
plt.savefig(out, dpi=90, bbox_inches="tight")
