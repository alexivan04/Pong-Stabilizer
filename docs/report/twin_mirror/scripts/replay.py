"""Replays a recorded live feed through digital_twin/mirror.py; plots the drawn ball against the camera.

    python replay.py ../data/bounce1.jsonl.gz 10 2 out.png [delay_s] [--dips]

(from digital_twin's venv; --dips: without the plate-locked impacts, the earlier method)
"""
import sys, os, gzip, json, collections, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../../../digital_twin"))
import mirror
if "--dips" in sys.argv:
    sys.argv.remove("--dips")
    mirror.Mirror.locked_impacts = lambda self, *a: None
rec = {"arms": [], "states": []}
with gzip.open(sys.argv[1], "rt") as fh:
    next(fh)
    for line in fh:
        kind, t, v = json.loads(line)
        rec["arms" if kind == "A" else "states"].append((t, v))
T0, SPAN = float(sys.argv[2]), float(sys.argv[3])
class Stub(mirror.Feed):
    def __init__(self):
        self.arms, self.states, self.truth = collections.deque(), collections.deque(), collections.deque()
        self.now = None; self._a = list(rec["arms"]); self._s = list(rec["states"])
    def poll(self):
        while self._a and self._a[0][0] <= self.now: self.arms.append(self._a.pop(0))
        while self._s and self._s[0][0] <= self.now: self.states.append(self._s.pop(0))
        for q in (self.arms, self.states):
            while len(q) > 2 and q[-1][0] - q[0][0] > mirror.KEEP_S: q.popleft()
    def pi_now(self): return self.now
f = Stub()
t_start = rec["states"][0][0] + T0
f.now = t_start - 3.5
M = mirror.Mirror(f, delay=float(sys.argv[5]) if len(sys.argv) > 5 else 0.3)
out = []
while f.now < t_start + SPAN:
    f.now += 1 / 60
    M.update()
    t = M.d.time + M.sim_off
    if t >= t_start:
        out.append((t, M.d.mocap_pos[M.ghost][2], M.d.mocap_pos[M.ghost_cam][2],
                    M.surface_z(M.d.mocap_pos[M.ghost][:2]) + M.r, list(M.impacts)))
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
o = np.array([r[:4] for r in out]); z0 = M.z_h0 + M.r
fr = np.array([(ts - M.exp_half, st["hz"]) for ts, st in rec["states"] if st.get("hz") is not None and t_start <= ts <= t_start + SPAN])
plt.figure(figsize=(11, 4))
plt.plot(fr[:, 0] - t_start, fr[:, 1], ".", color="tab:orange", ms=5, label="camera frames (hz)")
plt.plot(o[:, 0] - t_start, (o[:, 1] - z0) * 1000, color="tab:blue", label="mirror ball")
plt.plot(o[:, 0] - t_start, (o[:, 3] - z0) * 1000, color="k", lw=0.8, label="twin plate surface + r")
for x in out[-1][4]:
    if t_start <= x <= t_start + SPAN: plt.axvline(x - t_start, color="tab:green", lw=0.5)
plt.legend(loc="upper right"); plt.ylabel("mm above the H0 rest height"); plt.xlabel("s")
plt.savefig(sys.argv[4], dpi=90, bbox_inches="tight")
print("impacts in window:", sum(t_start <= x <= t_start + SPAN for x in out[-1][4]))
