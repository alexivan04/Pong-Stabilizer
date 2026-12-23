"""The report's test metrics for several simulated logs side by side (and the real rig's).

    python experiments/control/compare_ctrl.py sim_runs/ctrl/pid.csv.gz sim_runs/ctrl/lqr.csv.gz ...
    (a name=path argument names its column; several paths joined by + are averaged: name=a.csv.gz+b.csv.gz)
"""
import json, math, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
import numpy as np
import compare

def summary(paths):
    S = []
    for p in paths:
        s = compare.summarise(*compare.metrics(p))
        j = p.replace(".csv.gz", ".json")
        if os.path.exists(j):
            r = json.load(open(j))
            s.update({k: r[k] for k in ("arm_travel_deg_s", "arm_jitter_deg", "tilt_rms_deg") if k in r})
            s["losses"] = r.get("ball_losses", float("nan"))
            s["lost_steps"] = r.get("lost_steps_max", float("nan"))
        S.append(s)
    return {k: float(np.nanmean([s.get(k, float("nan")) for s in S])) for k in S[0]}

if __name__ == "__main__":
    cols = [("real", compare.real_summary())]
    for a in sys.argv[1:]:
        name, _, paths = a.rpartition("=")
        paths = paths.split("+")
        cols.append((name or os.path.basename(paths[0]).split(".")[0], summary(paths)))
    print(f"{'metric':38s}" + "".join(f"{n:>10s}" for n, _ in cols))
    labels = compare.LABELS + [("arm_travel_deg_s", "Arm travel [deg/s]"), ("arm_jitter_deg", "Arm jitter (>~10 Hz) [deg]"),
                               ("tilt_rms_deg", "Tilt share rms [deg]"), ("losses", "Ball lost (twin) per run"),
                               ("lost_steps", "Lost steps, max")]
    for k, lab in labels:
        print(f"{lab:38s}" + "".join(f"{c.get(k, float('nan')):10.2f}" for _, c in cols))
    if os.environ.get("JSON_OUT"):
        json.dump({n: c for n, c in cols}, open(os.environ["JSON_OUT"], "w"), indent=1)
