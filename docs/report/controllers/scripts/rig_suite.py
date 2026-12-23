#!/usr/bin/env python3
"""Rig test of the three controllers on the patterns, run next to the normal
dashboard (4_gui_track_w_mode.py) without stopping it or touching the ball.

How it drives and reads the running dashboard:
  - keys: the dashboard's window process (gui_window.py) sends key presses up
    a pipe as "k <code>" lines; this writes the same lines into that pipe
    through /proc/<window pid>/fd/<n> (one short write, so it is never split).
    Pattern keys '1'..'4', controller CONTROLLER_KEY + index (0 PID, 1 LQR, 2 MPC).
  - frames: tools/mirror_relay.py passes on each frame's state (x, y, target,
    pattern, controller, found, ...) to any UDP subscriber; this subscribes.
  - the Teensy's USB log lines (ctl solve times, lost steps) come the same way.

Protocol: ROUNDS rounds; in each, every controller in turn, the order rotated
per round so drift over the session is shared out evenly. Per block:
    CENTER 30 s, then CIRCLE, STAR, FIGURE 8 for PATTERN_S each, each one
    preceded by REST_S of CENTER.
If the ball is missing for LOST_S the block goes to PID on CENTER and waits for
the ball (nobody may be there: the run then just logs that).

    python3 rig_suite.py [--rounds 3] [--pattern-s 60] [--out ~/ctl_suite]
At the end the dashboard is left on PID and CENTER.
"""
import argparse
import json
import os
import socket
import subprocess
import time

CONTROLLER_KEY = 0x1000
CTRL = ["pid", "lqr", "mpc"]
KEY = {"CENTER": "1", "CIRCLE": "2", "STAR": "3", "FIGURE 8": "4"}
LOST_S = 3.0


def pids(pattern):
    return [int(p) for p in subprocess.run(["pgrep", "-f", pattern], capture_output=True,
                                            text=True).stdout.split()]


def key_pipe():
    """The window process's end of the pipe its keys go up: the write-only pipe
    it holds that the tracker holds too (the tracker reads the other end)."""
    win, trk = pids("^/usr/bin/python3 .*gui_window.py"), pids("^(/usr/bin/)?python3 4_gui_track_w_mode.py")
    if len(win) != 1 or len(trk) != 1:
        raise SystemExit(f"expected one dashboard (window {win}, tracker {trk})")
    def fds(pid):
        d = f"/proc/{pid}/fd"
        return {n: os.readlink(f"{d}/{n}") for n in os.listdir(d)}
    tracker_pipes = set(v for v in fds(trk[0]).values() if v.startswith("pipe:"))
    for n, v in fds(win[0]).items():
        if v.startswith("pipe:") and v in tracker_pipes and n != "0":
            return f"/proc/{win[0]}/fd/{n}"
    raise SystemExit("could not find the dashboard's key pipe")


class Rig:
    def __init__(self, out):
        self.pipe = os.open(key_pipe(), os.O_WRONLY)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self.relay = ("127.0.0.1", 5005)
        self.hello_t = 0.0
        self.frames = open(os.path.join(out, "frames.csv"), "w", buffering=1)
        self.frames.write("t,t_frame,found,coast,x,y,tgt_x,tgt_y,pat,ctrl,estop,fps,"
                          "round,block,ctrl_set,phase\n")
        self.events = open(os.path.join(out, "events.csv"), "w", buffering=1)
        self.events.write("t,kind,text\n")
        self.st = {}
        self.last_found = time.time()
        self.tag = (0, 0, "", "")

    def key(self, code):
        os.write(self.pipe, f"k {code}\n".encode())

    def event(self, kind, text):
        self.events.write(f"{time.time():.4f},{kind},\"{text}\"\n")
        print(f"{time.strftime('%H:%M:%S')} {kind}: {text}", flush=True)

    def pump(self, secs):
        end = time.time() + secs
        while True:
            now = time.time()
            if now - self.hello_t > 1.0:
                self.sock.sendto(b"hello", self.relay)
                self.hello_t = now
            try:
                data, _ = self.sock.recvfrom(65536)
            except BlockingIOError:
                if now >= end:
                    return
                time.sleep(0.002)
                continue
            now = time.time()
            if data.startswith(b"s "):
                try:
                    s = json.loads(data[2:])
                except ValueError:
                    continue
                self.st = s
                if s.get("found"):
                    self.last_found = now
                r, b, c, ph = self.tag
                tg = s.get("tgt") or [None, None]
                self.frames.write(
                    f"{now:.4f},{s.get('t')},{int(bool(s.get('found')))},{s.get('coast')},"
                    f"{s.get('x')},{s.get('y')},{tg[0]},{tg[1]},{s.get('pat')},{s.get('ctrl')},"
                    f"{int(bool(s.get('estop')))},{s.get('fps')},{r},{b},{c},{ph}\n")
            elif data.startswith(b"L "):
                text = data.split(b" ", 2)[2].decode("utf-8", "replace")
                if not text.startswith("BNC"):
                    self.event("teensy", text.replace('"', "'"))

    def lost(self):
        return time.time() - self.last_found > LOST_S


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rounds", type=int, default=3)
    ap.add_argument("--pattern-s", type=float, default=60.0)
    ap.add_argument("--rest-s", type=float, default=15.0)
    ap.add_argument("--out", default=os.path.expanduser("~/ctl_suite"))
    a = ap.parse_args()
    out = os.path.join(a.out, time.strftime("%Y%m%d_%H%M%S"))
    os.makedirs(out, exist_ok=True)
    rig = Rig(out)
    rig.event("start", f"rounds {a.rounds}, pattern {a.pattern_s} s, rest {a.rest_s} s")
    rig.pump(2.0)
    if not rig.st:
        raise SystemExit("no frame states from the relay: is tools/mirror_relay.py running?")

    def phase(name, pattern, secs):
        rig.tag = rig.tag[:3] + (name,)
        rig.key(ord(KEY[pattern]))
        rig.event("phase", f"{rig.tag[2]} {name} {pattern} {secs:.0f} s")
        end = time.time() + secs
        while time.time() < end:
            rig.pump(0.1)
            if rig.st.get("estop"):
                rig.event("estop", "emergency stop is on: waiting")
                while rig.st.get("estop"):
                    rig.pump(0.5)
                return False
            if rig.lost():
                return False
        rig.event("phase_done", f"{rig.tag[2]} {name} {pattern}")
        return True

    def recover():
        rig.event("lost", f"ball missing during {rig.tag}: PID, CENTER, waiting for the ball")
        rig.key(CONTROLLER_KEY)
        rig.tag = rig.tag[:3] + ("WAIT",)
        rig.key(ord("1"))
        while rig.lost() or rig.st.get("estop"):
            rig.pump(0.5)
        rig.pump(10.0)

    try:
        block = 0
        for rnd in range(1, a.rounds + 1):
            k = (rnd - 1) % len(CTRL)
            for c in CTRL[k:] + CTRL[:k]:
                block += 1
                rig.tag = (rnd, block, c, "")
                for attempt in range(3):
                    rig.key(CONTROLLER_KEY + CTRL.index(c))
                    plan = [("CENTER", "CENTER", 30.0)]
                    for p in ["CIRCLE", "STAR", "FIGURE 8"]:
                        plan += [("REST", "CENTER", a.rest_s), (p, p, a.pattern_s)]
                    if all(phase(*s) for s in plan):
                        break
                    recover()
                    rig.tag = (rnd, block, c, "")
        rig.event("done", out)
    except KeyboardInterrupt:
        rig.event("stopped", "interrupted")
    finally:
        rig.key(CONTROLLER_KEY)
        rig.key(ord("1"))
        rig.pump(1.0)


if __name__ == "__main__":
    main()
