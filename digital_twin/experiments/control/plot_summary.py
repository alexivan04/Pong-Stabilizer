"""Mean tracking error per pattern, per twin variant, for PID / LQR / MPC.

    python experiments/control/plot_summary.py out.png DATA_DIR

DATA_DIR holds summary_<variant>.json from compare_ctrl.py (JSON_OUT). The rig's
own PID numbers ("real") are drawn as a dashed line for scale.
"""
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

COLOURS = {"pid": "#E69F00", "lqr": "#0072B2", "mpc": "#009E73"}   # Okabe-Ito, as in plot_steps / plot_paths
VARIANTS = ["nominal", "slow", "noisy", "rolling", "weak"]
PATTERNS = [("circle_mean", "CIRCLE"), ("star_mean", "STAR"), ("fig8_mean", "FIGURE 8")]

out, src = sys.argv[1], sys.argv[2]
data = {v: json.load(open(os.path.join(src, f"summary_{v}.json"))) for v in VARIANTS
        if os.path.exists(os.path.join(src, f"summary_{v}.json"))}
vs = list(data)
fig, axs = plt.subplots(1, len(PATTERNS), figsize=(13, 3.8), sharey=True)
w = 0.26
for ax, (key, title) in zip(axs, PATTERNS):
    x = np.arange(len(vs))
    for i, c in enumerate(("pid", "lqr", "mpc")):
        y = [data[v][c][key] for v in vs]
        bars = ax.bar(x + (i - 1) * w, y, w - 0.03, color=COLOURS[c], label=c.upper())
        for b, val in zip(bars, y):
            ax.text(b.get_x() + b.get_width() / 2, val + 0.3, f"{val:.1f}", ha="center", fontsize=7, color="#333")
    real = data[vs[0]]["real"][key]
    ax.axhline(real, color="#555", lw=1, ls="--")
    ax.text(len(vs) - 0.5, real + 0.3, "rig, PID", ha="right", fontsize=8, color="#555")
    ax.set_xticks(x, vs)
    ax.set_title(title, fontsize=10)
    ax.grid(axis="y", alpha=0.25, lw=0.6)
    for k in ("top", "right"):
        ax.spines[k].set_visible(False)
axs[0].set_ylabel("mean distance from target, mm")
axs[0].legend(frameon=False, fontsize=8, loc="upper left")
plt.tight_layout()
plt.savefig(out, dpi=110, bbox_inches="tight")
