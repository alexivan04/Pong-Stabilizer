"""
compare.py - the report's test metrics for a simulated log, next to the real ones.

Uses the functions of docs/report/tests/analyze_tests.py on the simulated
test.csv(.gz), so both logs are measured the same way, and compares with the
real campaign (docs/report/tests/metrics.json).

    python compare.py sim_runs/test.csv.gz
"""
import importlib.util
import json
import math
import os
import sys

import numpy as np

from twin_config import REPO

TESTS = os.path.join(REPO, "docs", "report", "tests")


def _analyzer():
    spec = importlib.util.spec_from_file_location("analyze_tests", os.path.join(TESTS, "analyze_tests.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _mean(v):
    v = [x for x in v if x is not None and np.isfinite(x)]
    return float(np.mean(v)) if v else float("nan")


def _median(v):
    v = [x for x in v if x is not None and np.isfinite(x)]
    return float(np.median(v)) if v else float("nan")


def summarise(M, extra=None):
    """The numbers the twin is compared on, from a metrics dict (metrics.json layout)."""
    S = {}
    c = M["center"]
    S["center_mean"] = _mean([x["mean"] for x in c])
    S["center_noise"] = _mean([x["noise"] for x in c])
    st = M["steps"]["x"] + M["steps"]["y"]
    for k in ("rise", "delay", "overshoot", "steady"):
        S[f"step_{k}"] = _mean([x[k] for x in st])
    S["step_settle5"] = _median([x["settle5"] for x in st])
    for name, key in (("CIRCLE", "circle"), ("STAR", "star"), ("FIGURE 8", "fig8")):
        P = M["patterns"].get(name, [])
        S[f"{key}_mean"] = _mean([x["mean"] for x in P])
        S[f"{key}_lag"] = _mean([x["lag"] for x in P])
        S[f"{key}_amp"] = _mean([x["amplitude"] for x in P])
    taps = [t for t in M["taps"] if t.get("detected")]
    S["tap_peak"] = _mean([t["peak"] for t in taps])
    S["tap_recovery"] = _mean([t["recovery"] for t in taps])
    runs = max([x["run"] for x in c] or [1])
    S["ball_lost_per_run"] = M["ball_lost"] / runs
    S["contacts_per_run"] = M["contacts"]["total"] / runs
    if extra:
        S.update(extra)
    return S


def metrics(path, quiet=True):
    """metrics.json-style dict for one log (same computations as analyze_tests.main)."""
    A = _analyzer()
    A.DATA = path
    d = A.load()
    segs = A.segments(d)
    con = A.contacts(d)
    cidx = con["index"]
    M = {"source": path, "frames": int(len(d["t"])), "ball_lost": int(np.sum(d["event"] == "ball_lost")),
         "latency_ms": float(np.nanmedian(d["t"] - d["t_exposure"]) * 1000)}
    center, steps, pats, taps = [], {"x": [], "y": []}, {p: [] for p in A.PATTERNS}, []
    for run, ph, a, e in segs:
        try:
            if ph == "CENTER":
                center.append(dict(run=run, **A.analyse_center(d, a, e)))
            elif ph in ("STEP_X", "STEP_Y"):
                ax = ph[-1].lower()
                steps[ax] += [dict(run=run, **{k: v for k, v in s.items() if k not in ("T", "y", "yt")})
                              for s in A.analyse_steps(d, a, e, ax)]
            elif ph in A.PATTERNS:
                r, _ = A.analyse_pattern(d, a, e, A.PATTERNS[ph], cidx)
                pats[ph].append(dict(run=run, **r))
            elif ph == "DISTURB":
                taps += [{k: v for k, v in t.items() if k not in ("T", "err")} | dict(run=run)
                         for t in A.analyse_taps(d, a, e)]
        except Exception as ex:          # a phase cut short by the time limit
            if not quiet:
                print(f"skipped {ph} run {run}: {ex}")
    M.update(center=center, steps=steps, patterns=pats, taps=taps,
             contacts=dict(total=int(len(cidx))))
    # extra: Z noise while holding CENTER, plate height
    sel = (d["phase"] == "CENTER") & d["found"]
    extra = {}
    if sel.any():
        z = d["z"][sel]
        extra["center_z_std"] = float(np.nanstd(z))
        extra["center_z_diff_std"] = float(np.nanstd(np.diff(z)))
        extra["center_height"] = float(np.nanmedian(d["height_deg"][sel]))
    return M, extra


def real_summary():
    with open(os.path.join(TESTS, "metrics.json")) as f:
        M = json.load(f)
    p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "real_extra.json")
    extra = json.load(open(p)) if os.path.exists(p) else None
    return summarise(M, extra)


LABELS = [
    ("center_mean", "CENTER mean error [mm]"), ("center_noise", "CENTER position noise [mm]"),
    ("center_z_std", "CENTER Z std [mm]"), ("center_z_diff_std", "CENTER Z frame-to-frame std [mm]"),
    ("center_height", "CENTER plate height [deg]"),
    ("step_rise", "Step rise 10-90 % [s]"), ("step_delay", "Step delay at 50 % [s]"),
    ("step_overshoot", "Step overshoot [%]"), ("step_settle5", "Step settling to 3 mm [s], median"),
    ("step_steady", "Step remaining error [mm]"),
    ("circle_mean", "CIRCLE mean error [mm]"), ("circle_lag", "CIRCLE lag [s]"), ("circle_amp", "CIRCLE amplitude"),
    ("star_mean", "STAR mean error [mm]"), ("star_lag", "STAR lag [s]"), ("star_amp", "STAR amplitude"),
    ("fig8_mean", "FIGURE 8 mean error [mm]"), ("fig8_lag", "FIGURE 8 lag [s]"), ("fig8_amp", "FIGURE 8 amplitude"),
    ("tap_peak", "Tap peak deviation [mm]"), ("tap_recovery", "Tap recovery to 5 mm [s]"),
    ("ball_lost_per_run", "Ball losses per run"), ("contacts_per_run", "Screw contacts per run"),
]


def table(real, sim, title="twin"):
    lines = [f"{'metric':38s} {'real':>9s} {title:>9s}"]
    for k, lab in LABELS:
        r, s = real.get(k, float("nan")), sim.get(k, float("nan"))
        lines.append(f"{lab:38s} {r:9.2f} {s:9.2f}")
    return "\n".join(lines)


if __name__ == "__main__":
    M, extra = metrics(sys.argv[1], quiet=False)
    print(table(real_summary(), summarise(M, extra)))
