"""The firmware's dry run (teensy_code/src/dryRun.cpp, built with
-DBOUNCE_DRY_RUN) on the twin, with no ball: the arms play the bounce and the
patterns (or the tilt sweep); reports how closely the arms follow and any lost steps.

    python experiments/dry_run.py                     # summary
    python experiments/dry_run.py '{"tq": 0.25}'      # weaker motors
    python experiments/dry_run.py '{"view": true}'          # watch it (real time)
    python experiments/dry_run.py '{"sweep": true, "seconds": 66}'   # the tilt sweep (-DDRY_TILT_SWEEP)
    python experiments/dry_run.py '{"linear_mix": true}'    # the old mixing in degrees
"""
import json
import math
import os
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
import twin as T

DRY_LIB = os.path.join(T.FW_DIR, "libfirmware_dry.so")


def run(tq=0.4, seconds=106.0, view=False, seed=0, linear_mix=False, sweep=False, check=False, slow=False, playback=False, remix=False, **over):
    subprocess.run([os.path.join(T.FW_DIR, "build.sh")], check=True, stdout=subprocess.DEVNULL,
                   env=dict(os.environ, EXTRA_FLAGS="-DBOUNCE_DRY_RUN" + (" -DDRY_LINEAR_MIX" if linear_mix else "")
                            + (" -DDRY_TILT_SWEEP" if sweep else "") + (" -DDRY_ARM_CHECK" if check else "") + (" -DDRY_SLOW_CHECK" if slow else "") + (" -DDRY_PLAYBACK" if playback else "") + (" -DDRY_PLAYBACK_REMIX" if remix else ""),
                            OUT="libfirmware_dry.so"))
    T.FW_LIB = DRY_LIB
    p = T.load_params(holding_torque_nm=tq)
    p.update(over)
    tw = T.Twin(p=p, seed=seed)
    tw.remove_ball()
    lnk = T.UartLink(tw)
    lnk.send(3, b"")                                      # START
    d = tw.d
    t0 = d.time
    deg_per_step = 360.0 / (p["steps_per_rev"] * p["gear_ratio"])
    worst_lag, worst_spread, lost = 0.0, 0.0, np.zeros(4)
    lag_by_part = {}       # worst arm lag (deg) in each part of the program
    first_loss = None
    plate_z = []
    qa = {a: tw.m.jnt_qposadr[tw.m.joint(f"mount{a}").id] for a in T.LEGS}
    qs = [tw.m.jnt_qposadr[tw.m.joint(f"shear{a}").id] for a in T.LEGS]
    twist_by_part = {}     # the plate's bend (mm): (m3 + m4) - (m5 + m6) of the mount sliders
    worst_shear = 0.0
    shear_by_part = {}     # the legs' sideways give (mm), worst of the four
    v = None
    if view:
        from mujoco import viewer as mjviewer
        v = mjviewer.launch_passive(tw.m, tw.d)
    try:
        wall0 = time.time()
        while d.time - t0 < seconds:
            tw.step()
            cmd = tw.fw.steps() * tw.up_sign * deg_per_step
            arm = tw.arm_deg()
            lag = arm - cmd
            if d.time - t0 > 1.5:                           # after the lift off the stop
                worst_lag = max(worst_lag, float(np.max(np.abs(lag))))
                worst_spread = max(worst_spread, float(np.ptp(arm)))
                if playback:   # 25 s per pattern, recorded from START + 1.5 s
                    part = (["center", "circle", "star", "figure8"] + ["end"] * 9)[max(0, int((d.time - t0 - 1.5) // 25))]
                elif slow:    # 20 s each after a 2 s rise
                    part = (["heave", "diag02", "diag13", "turning"] + ["end"] * 9)[max(0, int((d.time - t0 - 3.5) // 20))]
                elif check:   # level hold, then the diagonal steps at 4 and 7 deg (20 s each)
                    tt = d.time - t0 - 3.5
                    part = "level" if tt < 3 else "diag4" if tt < 23 else "diag7" if tt < 43 else "end"
                elif sweep:   # tilt levels (deg of arm), 10 s each after a 2 s rise
                    part = (["1", "2", "3", "4", "6", "8"] + ["end"] * 9)[max(0, int((d.time - t0 - 3.5) // 10))]
                else:
                    part = ["bounce", "circle", "star", "figure8", "end"][min(4, int((d.time - t0 - 1.5) // 25))]
                tw_mm = abs((d.qpos[qa[3]] + d.qpos[qa[4]] - d.qpos[qa[5]] - d.qpos[qa[6]]) * 1000)
                twist_by_part[part] = max(twist_by_part.get(part, 0.0), round(float(tw_mm), 3))
                sh = float(np.max(np.abs(d.qpos[qs]))) * 1000
                worst_shear = max(worst_shear, sh)
                shear_by_part[part] = max(shear_by_part.get(part, 0.0), round(sh, 3))
                lag_by_part[part] = max(lag_by_part.get(part, 0.0), round(float(np.max(np.abs(lag))), 3))
            lost = np.maximum(lost, np.abs(tw.lost_steps))
            if first_loss is None and np.any(tw.lost_steps != 0):
                first_loss = round(d.time - t0, 2)
            if int((d.time - t0) / tw.dt) % 10 == 0:
                plate_z.append(d.site("plate_centre").xpos[2] * 1000)
            if v is not None and int((d.time - t0) / tw.dt) % 33 == 0:
                if not v.is_running():
                    break
                v.sync()
                time.sleep(max(0.0, (d.time - t0) - (time.time() - wall0)))
            lnk.poll()
    finally:
        if v is not None:
            v.close()
    pz = np.array(plate_z)
    arm_end = tw.arm_deg()
    pair_diff = float((arm_end[0] + arm_end[2]) / 2 - (arm_end[1] + arm_end[3]) / 2)
    return dict(tq=tq, seconds=round(d.time - t0, 1),
                worst_arm_lag_deg=round(worst_lag, 3), lag_by_part=lag_by_part, plate_twist_mm_by_part=twist_by_part,
                worst_leg_shear_mm=round(worst_shear, 3), leg_shear_mm_by_part=shear_by_part, first_lost_step_s=first_loss,
                lost_steps=lost.astype(int).tolist(), dir_errors=tw.fw.dir_errors(),
                pair_diff_deg_at_end=round(pair_diff, 2),
                plate_travel_mm=round(float(pz.max() - pz.min()), 1))


if __name__ == "__main__":
    kw = json.loads(sys.argv[1]) if len(sys.argv) > 1 else {}
    view = kw.get("view", False)
    try:
        print(json.dumps(run(**kw)))
    finally:
        if view:            # the viewer's render thread crashes in the interpreter's teardown
            sys.stdout.flush()
            os._exit(0)
