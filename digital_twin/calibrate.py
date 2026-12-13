"""
calibrate.py - fits the twin's uncertain parameters to the real test log and
writes them to twin_params.json (twin_config.load_params() reads it).

    python calibrate.py static      # low stop + Z measurement, from the plate rise at start-up
    python calibrate.py dynamic     # timing, rolling resistance, noise, tap: whole protocol runs
    python calibrate.py all

static:  the real log has the commanded plate height (deg above the low stop)
         and the Pi's Z for every frame. During the first rise (5 -> 17 deg at
         2 deg/s, then the height loop) no steps have been lost yet, so it maps
         arm angle to Z. The twin gives Z(arm angle) from the CAD geometry; the
         fit finds where the low stop is, and how the Pi's Z differs from the
         true distance (a radius bias of the detected ball, or a camera height
         offset). Also stores the Pi's measured delay distribution.

dynamic: runs the simulated test protocol (sim_test_runner.py) over a grid of
         the parameters that cannot be measured statically, in parallel, and
         scores each against the report's metrics (compare.py).
"""
import csv
import gzip
import itertools
import json
import math
import os
import sys
from multiprocessing import Pool

import numpy as np
import mujoco

from twin_config import HERE, PARAMS_FILE, REAL_LOG, load_params
import twin as twin_mod

RUNS_DIR = os.path.join(HERE, "sim_runs")


def save(params_update, notes):
    data = {"params": {}, "notes": {}}
    if os.path.exists(PARAMS_FILE):
        with open(PARAMS_FILE) as f:
            data = json.load(f)
    data["params"].update(params_update)
    data["notes"].update(notes)
    with open(PARAMS_FILE, "w") as f:
        json.dump(data, f, indent=1)
    print("wrote", PARAMS_FILE)


def read_real():
    with gzip.open(REAL_LOG, "rt") as f:
        rows = list(csv.DictReader(f))
    num = lambda k: np.array([float(r[k]) if r[k] not in ("", "nan") else np.nan for r in rows])
    d = {k: num(k) for k in ("t", "t_exposure", "found", "x", "y", "z", "vx", "vy", "height_deg")}
    d["phase"] = np.array([r["phase"] for r in rows])
    d["run"] = np.array([r["run"] for r in rows])
    return d


# =============================================================================
# static
# =============================================================================
def real_rise(d):
    """(height deg, median Z) during the first rise of run 1, ball near the centre."""
    t0 = d["t"][0]
    s = ((d["t"] - t0 < 28) & (d["found"] == 1) & np.isfinite(d["height_deg"])
         & (np.hypot(d["x"], d["y"]) < 30))
    h, z = d["height_deg"][s], d["z"][s]
    pts = []
    for lo in np.arange(5, 20, 1.0):
        b = (h >= lo) & (h < lo + 1)
        if b.sum() >= 20:
            pts.append((float(np.median(h[b])), float(np.median(z[b])), int(b.sum())))
    return pts


def twin_z_curve(p, thetas_deg):
    """True camera-to-ball distance (mm) with the ball at rest on the plate centre,
    for arm angles relative to the level pose (all four equal)."""
    m = twin_mod.build_model(p)
    d = mujoco.MjData(m)
    P = twin_mod.Pose(m)
    P.park_ball(d)
    q_level = P.level_pose(d)
    cam_z = d.cam("picam").xpos[2]
    out = []
    for th in thetas_deg:
        P.settle(d, q_level + math.radians(th), 0.5)
        top = d.site("plate_centre").xpos[2]
        out.append((top + p["ball_radius_mm"] / 1000 - cam_z) * 1000)
    return np.array(out)


def pi_z(z_true, bias_px, fx):
    """What the Pi reports for a ball at z_true (on the axis) if its radius reads bias_px too big."""
    r = fx * 20.0 / z_true
    return fx * 20.0 / (r + bias_px)


def static():
    p = load_params()
    d = read_real()
    pts = real_rise(d)
    H = np.array([q[0] for q in pts]); Zr = np.array([q[1] for q in pts]); W = np.sqrt([q[2] for q in pts])
    print("real rise (height deg, median Z mm, frames):")
    for q in pts:
        print(f"   {q[0]:5.2f}  {q[1]:6.1f}  {q[2]}")
    thetas = np.arange(-45, 16, 1.0)
    Zt = twin_z_curve(p, thetas)
    slope = np.gradient(Zt, thetas)
    fx = 144.5
    try:
        bd = twin_mod._import_pi("ball_detector", "ball_detector.py")
        cwd = os.getcwd(); os.chdir(twin_mod.PI_CODE)
        _, _, K = bd.load_undistort(); os.chdir(cwd); fx = float(K[0, 0])
    except Exception as ex:
        print("fx from calibration file failed, using 144.5:", ex)

    def model(s, extra, kind):
        zt = np.interp(H - s, thetas, Zt)
        return pi_z(zt, extra, fx) if kind == "bias" else zt + extra

    best = {}
    for kind, grid in (("bias", np.arange(-2.0, 3.01, 0.02)), ("offset", np.arange(-40, 40.1, 0.25))):
        b = (np.inf, None, None)
        for s in np.arange(5, 40, 0.1):
            for e in grid:
                res = W * (model(s, e, kind) - Zr)
                c = float(np.mean(res ** 2) / np.mean(W ** 2))
                if c < b[0]:
                    b = (c, s, e)
        best[kind] = b
        print(f"fit with {kind:6s}: stop {b[1]:5.1f} deg below level, {kind} {b[2]:6.2f}, rms {math.sqrt(b[0]):.2f} mm")
    # Both usually fit the rise equally well. A radius bias of a fraction of a
    # pixel is what a blob detector does (halo, blur); a camera mount tens of mm
    # away from the CAD is not believable, so the bias is used unless the
    # offset fits clearly better. (The bias also matches the hand-measured
    # Z ~145 mm of ball_detector.py to within a few mm.)
    kind = "offset" if best["offset"][0] < 0.7 * best["bias"][0] else "bias"
    c, s, e = best[kind]
    upd = dict(stop_deg_below_level=round(float(s), 2),
               radius_bias_px=round(float(e), 3) if kind == "bias" else 0.0,
               camera_height_offset_mm=round(float(e), 2) if kind == "offset" else 0.0)
    th_work = np.interp(Zr[-1], Zt, thetas) if kind == "offset" else None
    k_mm_deg = float(np.interp(H.mean() - s, thetas, slope))
    print(f"chosen: {kind}; twin plate rise {k_mm_deg:.2f} mm per arm degree around the rise")
    lat = (d["t"] - d["t_exposure"])[np.isfinite(d["t_exposure"])] * 1000
    q = np.percentile(lat, np.linspace(0, 100, 41))
    upd["latency_quantiles_ms"] = [round(float(x), 2) for x in q]
    # extra real numbers that metrics.json does not have
    sel = (d["phase"] == "CENTER") & (d["found"] == 1)
    extra = dict(center_z_std=float(np.nanstd(d["z"][sel])),
                 center_z_diff_std=float(np.nanstd(np.diff(d["z"][sel]))),
                 center_height=float(np.nanmedian(d["height_deg"][sel])))
    with open(os.path.join(HERE, "real_extra.json"), "w") as f:
        json.dump(extra, f, indent=1)
    save(upd, {"static": f"fit to the first plate rise of the real log ({len(pts)} height bins): "
                         f"{kind} model, rms {math.sqrt(c):.2f} mm; the other model: "
                         f"{'bias' if kind == 'offset' else 'offset'} rms "
                         f"{math.sqrt(best['bias' if kind == 'offset' else 'offset'][0]):.2f} mm; "
                         f"twin plate rise {k_mm_deg:.2f} mm/deg"})
    return upd


# =============================================================================
# dynamic
# =============================================================================
def _one(args):
    over, seed, runs, tag = args
    import sim_test_runner as runner
    import compare
    p = load_params(**over)
    out = os.path.join(RUNS_DIR, f"cal_{tag}_{seed}.csv.gz")
    info = runner.run(runs, out, seed=seed, params=p, quiet=True)
    M, extra = compare.metrics(out)
    S = compare.summarise(M, extra)
    S["lost_steps_max"] = info["lost_steps_max"]
    return over, seed, S


# metric -> (weight, scale): score = sum w * ((sim - real) / scale)^2
SCORE = dict(step_overshoot=(2, 15), step_rise=(1, 0.08), step_delay=(1, 0.05), step_settle5=(1, 1.5),
             center_mean=(2, 1.0), center_noise=(1, 0.1), center_z_diff_std=(1, 0.3),
             circle_mean=(1, 3), star_mean=(1, 3), fig8_mean=(1, 3),
             circle_lag=(0.5, 0.1), star_lag=(0.5, 0.1), fig8_lag=(0.5, 0.1),
             tap_peak=(1, 8), tap_recovery=(1, 1.0), ball_lost_per_run=(2, 0.5))


def score(S, R):
    tot = 0.0
    for k, (w, sc) in SCORE.items():
        a, b = S.get(k, np.nan), R.get(k, np.nan)
        tot += w * (min(((a - b) / sc) ** 2, 25.0) if np.isfinite(a) and np.isfinite(b) else 25.0)
    return tot


def dynamic(grid=None, seeds=(0, 1), runs=1, procs=16):
    import compare
    R = compare.real_summary()
    # holding torque: below ~0.8 N m the twin loses the ball on most 60 mm steps,
    # which the rig does not (screened beforehand), so only plausible values remain
    grid = grid or dict(exposure_after_ts=[0.0, 0.5, 1.0], rolling_mm=[0.03, 0.1, 0.3],
                        holding_torque_nm=[0.8, 1.0])
    keys = list(grid)
    combos = [dict(zip(keys, v)) for v in itertools.product(*grid.values())]
    jobs = [(c, s, runs, "_".join(f"{k}{v}" for k, v in c.items())) for c in combos for s in seeds]
    os.makedirs(RUNS_DIR, exist_ok=True)
    with Pool(min(procs, len(jobs))) as pool:
        res = pool.map(_one, jobs)
    table = {}
    for over, seed, S in res:
        table.setdefault(json.dumps(over, sort_keys=True), []).append(S)
    ranked = []
    for k, Ss in table.items():
        avg = {m: float(np.nanmean([S.get(m, np.nan) for S in Ss])) for m in Ss[0]}
        ranked.append((score(avg, R), json.loads(k), avg))
    ranked.sort(key=lambda x: x[0])
    for sc, over, avg in ranked[:8]:
        print(f"score {sc:7.1f}  {over}  overshoot {avg['step_overshoot']:.0f}% rise {avg['step_rise']:.2f} "
              f"delay {avg['step_delay']:.2f} center {avg['center_mean']:.1f} circle {avg['circle_mean']:.1f} "
              f"lost/run {avg['ball_lost_per_run']:.1f}")
    return ranked, R


if __name__ == "__main__":
    what = sys.argv[1] if len(sys.argv) > 1 else "all"
    if what in ("static", "all"):
        static()
    if what in ("dynamic", "all"):
        ranked, R = dynamic()
        best = ranked[0]
        save(best[1], {"dynamic": f"best of {len(ranked)} settings, score {best[0]:.1f}"})
        import compare
        print(compare.table(R, best[2]))
