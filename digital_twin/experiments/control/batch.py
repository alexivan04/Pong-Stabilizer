"""Runs the test protocol (sim_test_runner) for many cases in parallel.

A case = controller x design (weights / model passed to design.py) x twin variant x seed.
Each design gets its own firmware build (TWIN_FW_LIB), so cases never share a header.

    python experiments/control/batch.py TAG --ctrl pid,lqr,mpc --design "r=20" --design "r=50" \
        --variant nominal --variant slow --seeds 0,1 [-j 12]

Logs go to sim_runs/ctrl/TAG/<design>/<variant>/<ctrl>_s<seed>.csv.gz.

Variants (the twin made worse than what the controllers were designed for):
    nominal   as calibrated
    slow      20 ms more camera latency
    noisy     4x the pixel noise, 2x the radius noise
    rolling   5x the rolling resistance
    weak      motors at 0.25 Nm holding torque (0.4 calibrated)
    b70/b140  the controllers designed for 70 % / 140 % of the identified tilt gain b
              (a design option: --design "b=0.7")
"""
import argparse
import itertools
import os
import shutil
import subprocess
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
TWIN = os.path.abspath(os.path.join(HERE, "..", ".."))
REPO = os.path.abspath(os.path.join(TWIN, ".."))
OUT = os.path.join(TWIN, "sim_runs", "ctrl")

VARIANTS = {
    "nominal": {},
    "slow": {"latency_add_ms": 20.0},
    "noisy": {"pixel_noise_px": 0.48, "radius_noise_px": 0.7},
    "rolling": {"rolling_mm": 1.5},
    "weak": {"holding_torque_nm": 0.25},
}


def build(design, libdir):
    """design 'r=20,slew=2,b=0.7' -> a firmware library with that controlGains.h."""
    tag = design.replace("=", "").replace(",", "_").replace(".", "p") or "default"
    # the build is cached by what makes it: the design script and the firmware sources
    import hashlib
    h = hashlib.md5(design.encode())
    for root in (HERE, os.path.join(REPO, "teensy_code", "src"), os.path.join(REPO, "teensy_code", "include")):
        for f in sorted(os.listdir(root)):
            if f.endswith((".py", ".cpp", ".h")) and f != "controlGains.h":
                h.update(open(os.path.join(root, f), "rb").read())
    lib = os.path.join(libdir, f"libfw_{tag}_{h.hexdigest()[:8]}.so")
    if os.path.exists(lib):
        return tag, lib
    tmp = tempfile.mkdtemp(prefix="fw_")
    shutil.copytree(os.path.join(REPO, "teensy_code"), os.path.join(tmp, "teensy_code"),
                    ignore=shutil.ignore_patterns(".pio", "*.zip"))
    shutil.copytree(os.path.join(TWIN, "firmware_host"), os.path.join(tmp, "digital_twin", "firmware_host"),
                    ignore=shutil.ignore_patterns("*.so"))
    opts = []
    for kv in filter(None, design.split(",")):
        k, v = kv.split("=")
        opts += [f"--{k.replace('_', '-')}", v]
    subprocess.run([sys.executable, os.path.join(HERE, "design.py"), *opts, "--out",
                    os.path.join(tmp, "teensy_code", "include", "controlGains.h")], check=True,
                   stdout=subprocess.DEVNULL)
    subprocess.run(["sh", os.path.join(tmp, "digital_twin", "firmware_host", "build.sh")], check=True,
                   stdout=subprocess.DEVNULL, env=dict(os.environ, OUT=lib))
    shutil.rmtree(tmp)
    return tag, lib


def one(job):
    lib, ctrl, variant, seed, out = job
    os.environ["TWIN_FW_LIB"] = lib
    sys.path.insert(0, TWIN)
    os.chdir(TWIN)
    import sim_test_runner as R
    from twin_config import load_params
    p = load_params()
    mods = dict(VARIANTS[variant])
    add = mods.pop("latency_add_ms", 0.0)
    if add:
        p["latency_quantiles_ms"] = [q + add for q in p["latency_quantiles_ms"]]
    p.update(mods)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    # the arms' motion, sampled every 5 ms (how busy each controller keeps them)
    import numpy as np
    import twin as T
    arms, lost = [], []
    step0 = T.Twin.step
    def step(self):
        fr = step0(self)
        if not arms or self.d.time - arms[-1][0] >= 0.005:
            arms.append((self.d.time, *self.arm_deg()))
            ls = [float(v) for v in np.round(self.lost_steps)]
            if (lost[-1][1] if lost else [0.0] * 4) != ls:      # when steps were lost, and the arms then
                lost.append((round(self.d.time, 3), ls, [round(float(v), 1) for v in self.arm_deg()]))
        return fr
    T.Twin.step = step
    r = R.run(1, out, seed, params=p, quiet=True, controller=["pid", "lqr", "mpc"].index(ctrl), max_sim_s=1500)
    a = np.array(arms)
    tilt = a[:, 1:] - a[:, 1:].mean(axis=1, keepdims=True)      # each arm's share of the tilt
    k = 10                                                     # 50 ms
    smooth = np.cumsum(tilt, axis=0)
    smooth = (smooth[k:] - smooth[:-k]) / k
    r["arm_travel_deg_s"] = float(np.abs(np.diff(tilt, axis=0)).sum(axis=0).mean() / (a[-1, 0] - a[0, 0]))
    r["arm_jitter_deg"] = float(np.sqrt(np.mean((tilt[k // 2:k // 2 + len(smooth)] - smooth) ** 2)))
    r["tilt_rms_deg"] = float(np.sqrt(np.mean(tilt ** 2)))
    r["lost_events"] = lost
    import json
    json.dump(r, open(out.replace(".csv.gz", ".json"), "w"))
    return out, r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("tag")
    ap.add_argument("--ctrl", default="pid,lqr,mpc")
    ap.add_argument("--design", action="append", default=None)
    ap.add_argument("--variant", action="append", default=None)
    ap.add_argument("--seeds", default="0")
    ap.add_argument("-j", type=int, default=12)
    a = ap.parse_args()
    libdir = os.path.join(OUT, "_libs")
    os.makedirs(libdir, exist_ok=True)
    designs = [build(d, libdir) for d in (a.design or [""])]
    jobs = []
    for (tag, lib), variant, ctrl, seed in itertools.product(designs, a.variant or ["nominal"],
                                                            a.ctrl.split(","), map(int, a.seeds.split(","))):
        out = os.path.join(OUT, a.tag, tag, variant, f"{ctrl}_s{seed}.csv.gz")
        if not os.path.exists(out):
            jobs.append((lib, ctrl, variant, seed, out))
    print(f"{len(jobs)} runs", flush=True)
    # one fresh process per run: the firmware library keeps its state (and its thread)
    # for as long as it is loaded, so a reused worker would run on the last run's firmware
    import multiprocessing as mp
    with ProcessPoolExecutor(a.j, mp_context=mp.get_context("spawn"), max_tasks_per_child=1) as ex:
        for out, r in ex.map(one, jobs):
            print(os.path.relpath(out, OUT), "losses", r.get("ball_losses"), "lost steps", r.get("lost_steps_max"),
                  "arm travel %.1f deg/s, jitter %.3f deg" % (r["arm_travel_deg_s"], r["arm_jitter_deg"]), flush=True)


if __name__ == "__main__":
    main()
