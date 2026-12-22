"""
mirror.py - the digital twin following the live rig.

    python mirror.py [--pi 192.168.0.136] [--delay 0.12]

On the Pi, tools/mirror_relay.py must run (next to the tracker). It sends:

  - the arms' step pulses, from the Teensy (every 5 ms). They drive the twin's
    motor model, so its arms, linkage and plate move as the real ones are
    commanded: the same plate pose as on the rig, as long as no steps are lost
    (the rig is open loop, so that is all it knows too);
  - each camera frame's state from the tracker. The blue ball is at the camera's
    x, y. Its height: on the plate surface, and in flight a parabola under
    gravity from one impact to the next, both on the plate where the twin has it
    at those moments. The impacts' times come from the camera (the lowest points
    of its height reading); the camera's height itself reads high in dim light,
    so it only gives the timing. A free physics ball was tried: its bounces soon
    get out of step with the real ones (31 mm mean error against 8 mm for the
    camera alone, on fake_rig.py). The faint ball is the camera alone: on the
    plate, in BOUNCE at the height it measures.

Both have the Pi's timestamps; the scene is shown --delay seconds behind the
rig, so every sample has arrived (and the next impact is known) and nothing is
guessed: the motors are interpolated between real samples.
The twin's own ball (physics) stays off the plate. Without step pulses (a
firmware without the stream) the plate stays level and only the ball follows.

Overlay: rig state, stream rates and delays, and in BOUNCE the plate's base
height the Teensy reports against the twin's mean plate height over the last
seconds (the rhythm averages out): a check of the whole geometry chain, mm.

fake_rig.py plays a simulated rig into it, with the true poses, to measure how
closely the mirror follows (--pi 127.0.0.1 --port 5006).
"""
import argparse
import json
import math
import os
import re
import socket
import sys
import time
from collections import deque

import numpy as np
import mujoco

from twin import LEGS, Twin, UartLink  # noqa: F401  (UartLink: re-exported for fake_rig)
from twin_config import HERE

PORT = 5005
BOUNCE = 7
KEEP_S = 3.0


def fw_const(name, default):
    """A float constant from bounce.cpp (H0_DEG ...), so the mirror follows the firmware."""
    try:
        src = open(os.path.join(HERE, "..", "teensy_code", "src", "bounce.cpp")).read()
        m = re.search(rf"const float {name}\s*=\s*([-0-9.]+)f?;", src)
        return float(m.group(1)) if m else default
    except OSError:
        return default


class Feed:
    """The relay's packets, put on the Pi's clock."""

    def __init__(self, pi, port=PORT):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", 0))
        self.sock.setblocking(False)
        self.pi = (pi, port)
        self.hello_t = 0.0
        self.arms = deque()          # (pi time, steps[4])
        self.states = deque()        # (pi time, state dict)
        self.logs = deque(maxlen=6)
        self.off_tp = None           # Teensy ms -> Pi s (smallest USB delay seen)
        self.tp_seen = deque()       # (pi recv, raw offset) for the window minimum
        self.off_cp = None           # PC monotonic -> Pi s (smallest network delay seen)
        self.cp_seen = deque()
        self.n_arms = self.n_states = 0
        self.truth = deque()         # (pi time, [plate x y z, normal x y z, ball x y z, ball shown])

    def _offset(self, q, now, value, keep=20.0, pick=max):
        q.append((now, value))
        while q and now - q[0][0] > keep:
            q.popleft()
        return pick(v for _, v in q)

    def poll(self):
        now = time.monotonic()
        if now - self.hello_t > 1.0:
            self.hello_t = now
            try:
                self.sock.sendto(b"hello", self.pi)
            except OSError:
                pass
        while True:
            try:
                data, _ = self.sock.recvfrom(65536)
            except (BlockingIOError, ConnectionRefusedError):
                break
            now = time.monotonic()
            if data.startswith(b"A "):
                f = data.split()
                if len(f) != 7:
                    continue
                pi_t, ms = float(f[1]), int(f[2])
                steps = np.array([int(v) for v in f[3:]], np.int64)
                self.off_cp = self._offset(self.cp_seen, now, pi_t - now)
                # the Teensy's own clock (USB jitter removed): the earliest arrival seen
                self.off_tp = self._offset(self.tp_seen, now, pi_t - ms / 1000.0, pick=min)
                self.arms.append((ms / 1000.0 + self.off_tp, steps))
                self.n_arms += 1
            elif data.startswith(b"s "):
                try:
                    st = json.loads(data[2:])
                except ValueError:
                    continue
                self.states.append((st["t"], st))
                self.n_states += 1
            elif data.startswith(b"T "):         # fake_rig.py: the true poses
                v = [float(x) for x in data.split()[1:]]
                self.truth.append((v[0], np.array(v[1:])))
            elif data.startswith(b"L "):
                self.logs.append(data.split(b" ", 2)[2].decode("utf-8", "replace"))
        for q in (self.arms, self.states, self.truth):
            while len(q) > 2 and q[-1][0] - q[0][0] > KEEP_S:
                q.popleft()

    def pi_now(self):
        """The Pi's clock now, if known (from the step pulses, the most frequent)."""
        return None if self.off_cp is None else time.monotonic() + self.off_cp

    def steps_at(self, t):
        """Step pulses at Pi time t, interpolated (held after the last sample)."""
        if not self.arms:
            return None
        ts = np.fromiter((a[0] for a in self.arms), float, len(self.arms))
        v = np.array([a[1] for a in self.arms], float)
        return np.array([np.interp(t, ts, v[:, i]) for i in range(4)])

    def state_at(self, t):
        """The newest frame state at or before Pi time t (and the next one, to blend)."""
        prev = nxt = None
        for ts, st in self.states:
            if ts <= t:
                prev = (ts, st)
            else:
                nxt = (ts, st)
                break
        return prev, nxt


class Mirror:
    def __init__(self, feed, delay=0.3):
        self.feed, self.delay = feed, delay
        self.tw = tw = Twin(mirror=True)
        self.m, self.d = tw.m, tw.d
        self.ghost = self.m.body("ball_seen").mocapid[0]
        self.r = tw.p["ball_radius_mm"] / 1000.0
        self.ghost_cam = self.m.body("ball_cam").mocapid[0]
        self.plate_hist = deque()
        self.impacts = []
        self.locked = False              # the impacts come from the plate's cycle (locked_impacts)
        self.exp_half = tw.p["exposure_ms"] / 2000.0
        self.park_ball()
        self.sim_off = None              # Pi time = d.time + sim_off
        self.synced_steps = False
        # the plate at H0, where the Teensy measures the ball's resting height for BOUNCE
        self.h0_deg = fw_const("H0_DEG", 12.0)
        self.z_h0 = self.plate_z_at(np.full(4, self.h0_deg))
        self.sync_pose(None)
        self.check = deque(maxlen=400)   # (Teensy plate mm, twin plate mm) in BOUNCE
        self.err = deque(maxlen=2000)    # against fake_rig's truth: plate mm, tilt deg, ball mm
        self.lag = 0.0

    # ---- poses -------------------------------------------------------------
    def park_ball(self):
        """The twin's physics ball, out of the way (the mirror shows the camera's)."""
        P, d = self.tw.P, self.d
        d.qpos[P.ball_q:P.ball_q + 7] = [5.0, 5.0, 0.0205, 1, 0, 0, 0]
        d.qvel[P.ball_v:P.ball_v + 6] = 0

    def _hold(self, on):
        P, m = self.tw.P, self.m
        m.actuator_gainprm[P.hold, 0] = 20 if on else 0
        m.actuator_biasprm[P.hold, 1:3] = [-20, -0.5] if on else [0, 0]

    def _cad(self, fw_angles):
        q = np.zeros(4)
        for i, k in enumerate(self.tw.leg_of_motor):
            q[k] = fw_angles[i]
        return q

    def plate_z_at(self, arm_deg):
        """Plate centre height (m) with the arms at arm_deg above the stop (firmware order)."""
        tw = self.tw
        dd = mujoco.MjData(self.m)
        dd.qpos[:] = self.d.qpos
        self._hold(True)
        tw.P.settle(dd, self._cad(tw.q_stop[tw.leg_of_motor] + np.radians(arm_deg)), 0.8)
        self._hold(False)
        return dd.site("plate_centre").xpos[2]

    def sync_pose(self, steps):
        """Put the arms where steps command (level plate without them), then hand over to the motors."""
        tw = self.tw
        if steps is None:
            q = tw.q_level
            self.steps_hold = None
        else:
            q = self._cad(tw.cmd_angles(steps))
            self.steps_hold = np.asarray(steps, float)
        self._hold(True)
        tw.P.settle(self.d, q, 0.8)
        self._hold(False)
        self.park_ball()
        mujoco.mj_forward(self.m, self.d)
        tw.cmd_prev = tw.cmd_angles(steps) if steps is not None else self.d.qpos[tw.qadr].copy()
        tw.w_field[:] = 0
        if steps is None:   # hold where the servos left them
            tw.theta_hold = self.d.qpos[tw.qadr].copy()

    def surface_z(self, xy):
        d = self.d
        R = d.body("plate").xmat.reshape(3, 3)
        c = d.site("plate_centre").xpos
        n = R[:, 2]
        return c[2] - (n[0] * (xy[0] - c[0]) + n[1] * (xy[1] - c[1])) / n[2]

    # ---- one viewer frame --------------------------------------------------
    def update(self):
        f, tw, d = self.feed, self.tw, self.d
        f.poll()
        pi_now = f.pi_now()
        if pi_now is None and f.states:
            pi_now = f.states[-1][0] + 0.05      # no step pulses: follow the frames
        if pi_now is None:
            return
        T = pi_now - self.delay
        if f.arms and not self.synced_steps:
            self.sync_pose(f.steps_at(T))
            self.synced_steps = True
            self.sim_off = None
        if self.sim_off is None or abs(d.time + self.sim_off - T) > 0.5:   # (re)start, or fell behind
            if self.sim_off is not None and f.arms:
                self.sync_pose(f.steps_at(T))
            self.sim_off = T - d.time
        t0 = time.perf_counter()
        while d.time + self.sim_off < T and time.perf_counter() - t0 < 0.05:
            if f.arms:
                tw.drive(f.steps_at(d.time + self.sim_off))
            else:
                self.hold_level()
        self.lag = T - (d.time + self.sim_off)
        self.impacts = self.find_impacts()
        self.place_ghost(d.time + self.sim_off)

    def hold_level(self):
        """No step pulses: the motors hold the level pose (what drive() does with fixed commands)."""
        tw = self.tw
        steps = (tw.theta_hold - tw.theta0) / (tw.up_sign * tw.rad_per_step)
        tw.drive(steps)

    G = 9.81

    def record_plate(self, t):
        """The plate's pose over time, for its surface at past and coming impacts."""
        d = self.d
        c = d.site("plate_centre").xpos
        n = d.body("plate").xmat.reshape(3, 3)[:, 2]
        self.plate_hist.append((t, c[0], c[1], c[2], n[0] / n[2], n[1] / n[2]))
        while len(self.plate_hist) > 2 and t - self.plate_hist[0][0] > 4.0:
            self.plate_hist.popleft()

    def surface_at(self, t, xy):
        """Height of the plate's top at xy at time t (m), from the recorded poses."""
        h = self.plate_hist
        if not h:
            return self.surface_z(xy)
        a = np.array(h)
        cx, cy, cz, sx, sy = (np.interp(t, a[:, 0], a[:, i]) for i in range(1, 6))
        return cz - (sx * (xy[0] - cx) + sy * (xy[1] - cy))

    def find_impacts(self):
        """Impact times in BOUNCE, from the camera's height.

        Coarse: the lowest frame of each dip (+-8 ms at 60 fps; height goes with the
        flight time squared, so that alone is +-15 %). Then each flight's frames get a
        parabola, all with the same curvature (the camera's height scale is off, its
        timing is not), and an impact is where two neighbouring flights' parabolas
        meet: ~10 frames an impact instead of one. A missed dip (a gap of about two
        periods) is filled in, and a dip far too early is dropped."""
        self.locked = False
        pts = [(ts - self.exp_half, st["hz"]) for ts, st in self.feed.states
               if st.get("found") and st.get("pat") == BOUNCE and st.get("hz") is not None]
        if len(pts) < 7:
            return []
        a = np.array(pts)
        t, h = a[:, 0], a[:, 1]
        coarse = []
        for i in range(1, len(t) - 1):
            if h[i] > h[np.abs(t - t[i]) <= 0.05].min():
                continue
            if h[np.abs(t - t[i]) <= 0.15].max() - h[i] < 12.0:    # resting, not bouncing
                continue
            if coarse and t[i] - coarse[-1] < 0.05:
                continue
            coarse.append(t[i])
        if len(coarse) < 3:
            return coarse
        locked = self.locked_impacts(t, h)
        self.locked = locked is not None
        if locked is not None:
            return locked
        per = float(np.median(np.diff(coarse)))
        fixed = [coarse[0]]
        for c in coarse[1:]:
            gap = c - fixed[-1]
            if gap < 0.5 * per:
                continue                                  # too early: noise
            if 1.6 * per < gap < 2.6 * per:
                fixed.append(fixed[-1] + gap / 2)         # one missed in between
            fixed.append(c)
        # the flights between them: a shared curvature, then the crossings
        t_ref = t[0]
        segs = []
        for ta, tb in zip(fixed[:-1], fixed[1:]):
            sel = (t > ta + 0.012) & (t < tb - 0.012)
            if sel.sum() >= 4:
                segs.append((ta, tb, t[sel] - t_ref, h[sel]))
        curv = [np.polyfit(x, y, 2)[0] for _, _, x, y in segs if len(x) >= 5]
        curv = [c for c in curv if c < 0]
        if not curv:
            return fixed
        c = float(np.median(curv))
        lines = {}
        for ta, tb, x, y in segs:
            b1, b0 = np.polyfit(x, y - c * x * x, 1)
            lines[(ta, tb)] = (b0, b1)
        out = list(fixed)
        for k in range(1, len(fixed) - 1):
            l0, l1 = lines.get((fixed[k - 1], fixed[k])), lines.get((fixed[k], fixed[k + 1]))
            if l0 is None or l1 is None or abs(l0[1] - l1[1]) < 1e-6:
                continue
            tx = (l1[0] - l0[0]) / (l0[1] - l1[1]) + t_ref
            if abs(tx - fixed[k]) < 0.03:
                out[k] = tx
        return out

    LOCK_TOL = 0.12      # hop rate within this of the plate's: one hop per plate cycle

    def locked_impacts(self, t, h):
        """Impact times while the ball is locked to the plate's rhythm, else None.

        Locked, the ball lands once per plate cycle at a fixed phase of it. The
        plate's motion is known exactly (the twin's plate, driven by the real step
        pulses), so the impacts are the plate's cycles at the ball's phase. That
        phase comes from all the camera's frames of the last 3 s (~180): their
        height's first harmonic at the plate's frequency peaks at the apex, and the
        impact is half a cycle from it. (The circular mean of the dips alone often
        failed: noise makes extra dips.) Each flight is then exactly one
        period, and its height comes from gravity, not from the camera's height
        (which is noisy, +-30 mm a frame, and reads high in dim light)."""
        st = self.feed.states[-1][1] if self.feed.states else {}
        rate = st.get("rate")
        if not rate or not rate[1] or abs(rate[0] - rate[1]) > self.LOCK_TOL * rate[1]:
            return None
        hp = np.array(self.plate_hist)
        if len(hp) < 30 or hp[-1, 0] - hp[0, 0] < 1.0:
            return None
        recent = hp[:, 0] > hp[-1, 0] - 2.0
        tp, zp = hp[recent, 0], hp[recent, 3]
        w0 = 2 * np.pi * rate[1]
        # the plate's frequency (it glides when the height changes) and phase: a sine fit
        best = None
        for w in w0 * np.linspace(0.96, 1.04, 33):
            A = np.c_[np.ones_like(tp), np.sin(w * tp), np.cos(w * tp)]
            coef, res, *_ = np.linalg.lstsq(A, zp, rcond=None)
            r = float(np.sum((A @ coef - zp) ** 2))
            if best is None or r < best[0]:
                best = (r, w, coef)
        _, w, (_, b, c) = best
        if math.hypot(b, c) < 0.0005:             # under 0.5 mm: the plate isn't vibrating
            return None
        theta = math.atan2(c, b)                   # plate z ~ sin(w t + theta)
        t_last = t[-1]
        sel = t > t_last - 3.0
        if sel.sum() < 60:
            return None
        ph = w * t[sel] + theta
        A = np.c_[np.ones(sel.sum()), np.sin(ph), np.cos(ph)]
        (_, hb, hc), *_ = np.linalg.lstsq(A, h[sel], rcond=None)
        if math.hypot(hb, hc) < 6.0:   # mm; a 40 mm hop's first harmonic is ~16 mm: no rhythm, no lock
            return None
        psi = math.atan2(hb, hc) + np.pi           # the apex at atan2(b, c), the impact half a cycle on
        per = 2 * np.pi / w
        k0 = math.floor((w * (t_last - 4.0) + theta - psi) / (2 * np.pi))
        k1 = math.ceil((w * (t_last + 1.0) + theta - psi) / (2 * np.pi))
        return [(psi - theta + 2 * np.pi * k) / w for k in range(k0, k1 + 1)] if per > 0 else None

    def ball_z(self, t, xy):
        """In flight: the parabola between the impacts around t; else on the plate."""
        on_plate = self.surface_at(t, xy) + self.r
        before = [x for x in self.impacts if x <= t]
        after = [x for x in self.impacts if x > t]
        if not before or t - before[-1] > 0.6:
            return on_plate
        ta = before[-1]
        if after and after[0] - ta < 0.6:
            tb = after[0]
        elif len(before) > 1 and before[-1] - before[-2] < 0.6:
            tb = ta + (before[-1] - before[-2])         # not seen yet: the last flight's length
            if t >= tb:
                return on_plate
        else:
            return on_plate
        T, tau = tb - ta, t - ta
        za, zb = self.surface_at(ta, xy) + self.r, self.surface_at(tb, xy) + self.r
        return max(on_plate, za + (zb - za) * tau / T + self.G / 2 * tau * (T - tau))

    def place_ghost(self, t):
        prev, nxt = self.feed.state_at(t + self.exp_half)   # a frame shows mid-exposure
        d = self.d
        self.record_plate(t)
        if prev is None or not prev[1].get("found"):
            d.mocap_pos[self.ghost] = d.mocap_pos[self.ghost_cam] = [0.5, 0.5, -1]
            self.st = prev[1] if prev else None
            return
        st = prev[1]
        x, y = st["x"], st["y"]
        if nxt is not None and nxt[1].get("found") and nxt[0] > prev[0]:
            k = (t + self.exp_half - prev[0]) / (nxt[0] - prev[0])
            x += k * (nxt[1]["x"] - x)
            y += k * (nxt[1]["y"] - y)
        xy = self.tw.world_from_camera(x, y)
        z_plate = self.surface_z(xy) + self.r
        # the camera alone (faint)
        z_cam = z_plate
        bs = st.get("bs")
        if st.get("pat") == BOUNCE and bs and bs.get("zc_ref", 0) > 0 and st.get("hz") is not None:
            z_cam = max(z_plate, self.z_h0 + self.r + st["hz"] / 1000.0)
        if st.get("pat") == BOUNCE and bs and self.feed.arms:
            # the Teensy's plate height (mm above H0) against the twin's
            self.check.append((bs["plate_mm"], (d.site("plate_centre").xpos[2] - self.z_h0) * 1000))
        # (hidden while locked: its +-30 mm a frame only looks like jitter next to the arcs)
        d.mocap_pos[self.ghost_cam] = [xy[0], xy[1], z_cam] if not self.locked else [0.5, 0.5, -1]
        d.mocap_pos[self.ghost] = [xy[0], xy[1], self.ball_z(t, xy) if st.get("pat") == BOUNCE else z_plate]
        self.st = st
        self.compare(t)

    def compare(self, t):
        """Against the fake rig's truth at the same time (when there is one)."""
        tr = self.feed.truth
        if not tr or t < tr[0][0] or t > tr[-1][0]:
            return
        ts = np.fromiter((a[0] for a in tr), float, len(tr))
        i = int(np.searchsorted(ts, t))
        v = tr[min(i, len(tr) - 1)][1]
        d = self.d
        pc = d.site("plate_centre").xpos
        n = d.body("plate").xmat.reshape(3, 3)[:, 2]
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(n, v[3:6]) / np.linalg.norm(v[3:6]))))))
        cam = np.linalg.norm(d.mocap_pos[self.ghost_cam] - v[6:9]) * 1000
        ball = np.linalg.norm(d.mocap_pos[self.ghost] - v[6:9]) * 1000
        st = getattr(self, "st", None) or {}
        flying = bool(st.get("pat") == BOUNCE and st.get("bs") and st["bs"]["state"] == 2)
        self.err.append((np.linalg.norm(pc - v[0:3]) * 1000, tilt, ball, cam, flying))

    def texts(self):
        f = self.feed
        st = getattr(self, "st", None)
        left = ["rig", "ball", "steps", "frames", "delay"]
        pat = "-" if st is None else st.get("pat_name", "?")
        if st and st.get("pat") == BOUNCE and st.get("bs"):
            names = ["RISE", "CENTRE", "BOUNCE", "LOWER", "PARK", "CALIB"]
            bs = st["bs"]
            pat += f" {names[bs['state']] if bs['state'] < 6 else '?'}  hops {bs['hops']}"
        ball = "-" if st is None else ("seen" if st.get("found") else "not seen")
        if st and st.get("pat") == BOUNCE:
            ball += ("; arcs locked to the plate's cycle" if self.locked
                     else "; arcs from the camera's dips (faint: the camera alone)")
        steps = f"{f.n_arms} (" + ("live" if f.arms else "none: firmware without the stream?") + ")"
        right = [pat, ball, steps, f"{f.n_states}", f"{self.delay * 1000:.0f} ms, lag {self.lag * 1000:.0f} ms"]
        if len(self.check) > 100:
            a = np.array(self.check)
            left.append("plate height")
            right.append(f"Teensy base {a[:, 0].mean():.1f} mm, twin mean {a[:, 1].mean():.1f} mm")
        if self.err:
            e = np.array(self.err)
            left.append("vs truth")
            right.append(f"plate {e[:, 0].mean():.2f} mm, tilt {e[:, 1].mean():.3f} deg, ball {e[:, 2].mean():.1f} mm"
                         f" (camera alone {e[:, 3].mean():.1f}), means")
            b = e[e[:, 4] > 0]
            if len(b) > 50:
                left.append("  bouncing")
                right.append(f"ball {b[:, 2].mean():.1f} mm (camera alone {b[:, 3].mean():.1f}), "
                             f"95% under {np.percentile(b[:, 2], 95):.0f} ({np.percentile(b[:, 3], 95):.0f})")
        return "\n".join(left), "\n".join(right)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pi", default="192.168.0.136", help="the Pi running tools/mirror_relay.py")
    ap.add_argument("--port", type=int, default=PORT)
    ap.add_argument("--delay", type=float, default=0.3, help="s behind the rig (all samples and the next impact in)")
    ap.add_argument("--headless", type=float, default=0, help="run this many s without a window, print checks")
    a = ap.parse_args()
    feed = Feed(a.pi, a.port)
    mir = Mirror(feed, a.delay)
    if a.headless:
        t_end = time.monotonic() + a.headless
        while time.monotonic() < t_end:
            mir.update()
            time.sleep(0.016)
        print(mir.texts()[1].replace("\n", " | "))
        return
    from mujoco import viewer as mjviewer
    print(f"mirroring {a.pi}:{a.port} (tools/mirror_relay.py must run there)")
    with mjviewer.launch_passive(mir.m, mir.d) as v:
        v.cam.lookat[:] = mir.d.site("plate_centre").xpos
        v.cam.distance, v.cam.elevation, v.cam.azimuth = 0.7, -25, 135
        while v.is_running():
            t0 = time.time()
            mir.update()
            l, r = mir.texts()
            try:
                v.set_texts((mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT, l, r))
            except Exception:
                pass
            v.sync()
            time.sleep(max(0.0, 0.016 - (time.time() - t0)))


if __name__ == "__main__":
    sys.exit(main())
