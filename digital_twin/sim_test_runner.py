"""
sim_test_runner.py - the automated test protocol (pi_code/ball_tracking/5_test_runner.py)
on the digital twin, with a simulated operator.

It uses the runner's own protocol() (phases and durations) and its Teensy class
(packets, parsing), talking to the compiled firmware through a fake serial
port, and writes the same test.csv columns, so docs/report/tests/analyze_tests.py
and compare.py read the real and the simulated log the same way.

    python sim_test_runner.py --runs 5 --out sim_runs/test.csv.gz

The operator puts the ball down at rest near the centre when asked (like on the
rig, the ball is already on the plate at START), and taps it a random direction
when told, after a human reaction time.
"""
import argparse
import gzip
import importlib.util
import math
import os
import struct
import sys
import time

import numpy as np

from twin_config import PI_CODE, load_params
import twin as twin_mod

LOST_ABORT_S = 1.0


def load_runner():
    sys.path.insert(0, PI_CODE)
    try:
        import serial  # noqa: F401  (only the rig needs it; the twin uses FakeSerial)
    except ImportError:
        import types
        sys.modules["serial"] = types.ModuleType("serial")
    spec = importlib.util.spec_from_file_location("test_runner", os.path.join(PI_CODE, "5_test_runner.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class FakeSerial:
    """pyserial stand-in: bytes go to the firmware's Serial1 at the current sim time."""

    def __init__(self, tw):
        self.tw, self.buf = tw, bytearray()

    def write(self, data):
        self.tw.fw.write(data, self.tw.d.time)

    @property
    def in_waiting(self):
        self.buf += self.tw.fw.read()
        return len(self.buf)

    def read(self, n=1):
        out, self.buf = bytes(self.buf[:n]), self.buf[n:]
        return out

    def flush(self):
        pass

    def close(self):
        pass


def run(runs=1, out="sim_runs/test.csv.gz", seed=0, params=None, taps=True, quiet=False, max_sim_s=None, controller=0):
    """controller: 0 PID, 1 LQR, 2 MPC (sent with every START)."""
    p = params or load_params()
    rt = load_runner()
    rng = np.random.default_rng(seed + 1000)
    tw = twin_mod.Twin(p, seed=seed)
    teensy = rt.Teensy.__new__(rt.Teensy)
    teensy.ser, teensy.buf, teensy.state = FakeSerial(tw), bytearray(), 0
    teensy.target, teensy.height, teensy.pattern = (0.0, 0.0), float("nan"), -1
    P = rt.PATTERNS

    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    log = gzip.open(out, "wt") if out.endswith(".gz") else open(out, "w")
    log.write("t,t_exposure,found,x,y,z,vx,vy,target_x,target_y,pattern,height_deg,run,phase,event\n")
    say = (lambda m: None) if quiet else (lambda m: print(f">>> [{tw.d.time:7.1f} s] {m}", flush=True))
    st = dict(started=False, last_seen=0.0, place_at=None, tap_at=None, lost_steps_max=0)
    spread = p["place_spread_mm"]

    def put_ball():
        r = abs(rng.normal(0, spread)); a = rng.uniform(0, 2 * math.pi)
        tw.place_ball(r * math.cos(a), r * math.sin(a))

    def frame_step(run, phase, event=""):
        teensy.poll()
        while True:
            frames = tw.step()
            if st["place_at"] is not None and tw.d.time >= st["place_at"]:
                st["place_at"] = None
                put_ball()
            if st["tap_at"] is not None and tw.d.time >= st["tap_at"]:
                st["tap_at"] = None
                tw.tap(abs(rng.normal(p["tap_speed_mm_s"], 0.25 * p["tap_speed_mm_s"])))
            if frames:
                break
        t_send, ts, ball = frames[-1]
        now = tw.d.time
        if ball.found and not st["started"]:
            teensy.send(rt.PACKET_TYPE_START); teensy.send(10, bytes([controller]))
            st["started"] = True
        if st["started"]:
            teensy.ball(1 if ball.found else 0, ball.x, ball.y, ball.z, ball.vx, ball.vy, ball.vz)
        if ball.found:
            st["last_seen"] = now
        tx, ty = teensy.target
        log.write(f"{now:.4f},{ts:.4f},{int(ball.found)},{ball.x:.2f},{ball.y:.2f},{ball.z:.1f},"
                  f"{ball.vx:.0f},{ball.vy:.0f},{tx:.2f},{ty:.2f},{teensy.pattern},{teensy.height:.2f},"
                  f"{run},{phase},{event}\n")
        st["lost_steps_max"] = max(st["lost_steps_max"], int(np.abs(tw.lost_steps).max()))
        if max_sim_s and now > max_sim_s:
            raise TimeoutError
        return ball, now

    def wait_for_ball(run):
        teensy.set_pattern(P["CENTER"])
        say("Put the ball on the plate (centre).")
        if not tw.ball_on_plate():
            tw.remove_ball()
            st["place_at"] = tw.d.time + p["place_delay_s"]
        seen_since = None
        while True:
            ball, now = frame_step(run, "WAIT_BALL")
            if ball.found:
                seen_since = seen_since or now
                if now - seen_since > 3.0:
                    return
            else:
                seen_since = None
                if st["place_at"] is None and not tw.ball_on_plate():
                    tw.remove_ball()
                    st["place_at"] = now + p["place_delay_s"]

    def run_phase(run, phase, pattern, duration):
        teensy.set_pattern(P[pattern])
        t0 = tw.d.time
        next_tap = t0 + rt.TAP_EVERY_S if phase == "DISTURB" else None
        taps_done = 0
        while True:
            event = ""
            if next_tap is not None and taps_done < rt.TAPS and tw.d.time >= next_tap:
                event = f"tap{taps_done + 1}"
                taps_done += 1
                next_tap += rt.TAP_EVERY_S
                st["tap_at"] = tw.d.time + rng.uniform(0.15, 0.45)   # reaction time
            ball, now = frame_step(run, phase, event)
            if now - st["last_seen"] > LOST_ABORT_S:
                log.write(f"{now:.4f},,0,,,,,,,,,,{run},{phase},ball_lost\n")
                say(f"Ball lost during {phase}: phase will be repeated.")
                return False
            if now - t0 >= duration:
                return True

    w0 = time.time()
    losses = 0
    try:
        teensy.send(rt.PACKET_TYPE_START); teensy.send(10, bytes([controller]))
        put_ball()                      # on the rig the ball is on the plate before the start
        wait_for_ball(1)
        for r in range(1, runs + 1):
            say(f"Run {r} of {runs}")
            for phase, pattern, duration in rt.protocol(taps):
                while not run_phase(r, phase, pattern, duration):
                    losses += 1
                    wait_for_ball(r)
                    run_phase(r, "SETTLE", "CENTER", 10.0)
    except TimeoutError:
        say("stopped: sim time limit")
    finally:
        log.close()
    info = dict(sim_s=tw.d.time, wall_s=time.time() - w0, ball_losses=losses,
                lost_steps_max=st["lost_steps_max"], fw_usb_messages=tw.fw.usb_messages(), out=out)
    run.last_twin = tw
    if not quiet:
        print(info)
    return info


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", type=int, default=1)
    ap.add_argument("--out", default="sim_runs/test.csv.gz")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--no-taps", action="store_true")
    ap.add_argument("--controller", choices=["pid", "lqr", "mpc"], default="pid")
    a = ap.parse_args()
    run(a.runs, a.out, a.seed, taps=not a.no_taps, controller=["pid", "lqr", "mpc"].index(a.controller))
