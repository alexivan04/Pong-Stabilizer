import sys, time
sys.path.insert(0, "/home/biban/Pong-Stabilizer/digital_twin")
import numpy as np, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
import mirror
f = mirror.Feed("127.0.0.1", 5006); m = mirror.Mirror(f, 0.3)
rec = []; t_end = time.monotonic() + 75
while time.monotonic() < t_end:
    m.update(); time.sleep(0.004)
    tr = f.truth
    if tr and m.sim_off is not None and m.st and m.st.get("pat") == 7:
        t = m.d.time + m.sim_off
        ts = np.array([a[0] for a in tr]); i = min(int(np.searchsorted(ts, t)), len(tr) - 1)
        rec.append((t, m.d.mocap_pos[m.ghost][2], m.d.mocap_pos[m.ghost_cam][2], tr[i][1][8]))
a = np.array(rec); a = a[a[:, 0] > a[-1, 0] - 2.0]
plt.figure(figsize=(10, 3.6))
for j, lab, c in ((3, "truth", "k"), (1, "mirror (parabolas)", "tab:blue"), (2, "camera alone", "tab:orange")):
    plt.plot(a[:, 0] - a[0, 0], (a[:, j] - a[:, 3].min()) * 1000, c, label=lab, lw=1.6 if j != 2 else 1)
plt.ylim(-10, 70); plt.xlabel("s"); plt.ylabel("ball height, mm"); plt.legend(); plt.tight_layout()
plt.savefig("/tmp/claude-1000/s/885452727177/scratchpad/zplot.png", dpi=90)
