"""One batch (sim_runs/ctrl/TAG) as a table: every design / variant / controller, seeds averaged.

    python experiments/control/tabulate.py TAG [out.json]

Ball losses and lost steps are given as the worst seed, not the mean: one bad seed is
the finding. They come from the .json next to each log (batches from before batch.py
wrote it have none); a run with a log but no .json either predates it or never finished.
"""
import glob
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from compare_ctrl import summary

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "..", "sim_runs", "ctrl")
COLS = [("circle_mean", "CIRCLE mm", 1), ("star_mean", "STAR mm", 1), ("fig8_mean", "FIG 8 mm", 1),
        ("step_overshoot", "overshoot %", 0), ("step_settle5", "settle s", 2), ("tap_recovery", "tap rec s", 2),
        ("arm_travel_deg_s", "arm deg/s", 1)]


def main():
    tag = sys.argv[1]
    root = os.path.join(OUT, tag)
    rows = []
    for vdir in sorted(glob.glob(os.path.join(root, "*", "*"))):
        design, variant = os.path.relpath(vdir, root).split(os.sep)
        for ctrl in ("pid", "lqr", "mpc"):
            logs = sorted(glob.glob(os.path.join(vdir, f"{ctrl}_s*.csv.gz")))
            if not logs:
                continue
            done = [p for p in logs if os.path.exists(p.replace(".csv.gz", ".json"))]
            runs = [json.load(open(p.replace(".csv.gz", ".json"))) for p in done]
            row = dict(design=design, variant=variant, ctrl=ctrl, seeds=len(logs), unfinished=len(logs) - len(done),
                       losses_max=max([r.get("ball_losses", 0) for r in runs], default=float("nan")),
                       lost_steps_max=max([r.get("lost_steps_max", 0) for r in runs], default=float("nan")))
            try:
                row.update(summary(logs))
            except Exception as e:          # a run that lost the ball for good has no pattern phases
                row["error"] = str(e)[:80]
            rows.append(row)
    head = f"{'design':22s}{'variant':9s}{'ctrl':5s}{'n':>3s}" + "".join(f"{h:>12s}" for _, h, _ in COLS) + f"{'losses':>8s}{'lost st':>9s}"
    print(head)
    for r in rows:
        cells = "".join(f"{r.get(k, float('nan')):12.{d}f}" for k, _, d in COLS)
        extra = f"  ({r['unfinished']} without .json)" if r["unfinished"] else ""
        print(f"{r['design']:22s}{r['variant']:9s}{r['ctrl']:5s}{r['seeds']:3d}{cells}{r['losses_max']:8.0f}{r['lost_steps_max']:9.0f}{extra}")
    if len(sys.argv) > 2:
        clean = [{k: (None if isinstance(v, float) and math.isnan(v) else v) for k, v in r.items()} for r in rows]
        json.dump(clean, open(sys.argv[2], "w"), indent=1)


if __name__ == "__main__":
    main()
