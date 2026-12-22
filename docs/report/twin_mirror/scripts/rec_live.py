import sys, time, pickle
sys.path.insert(0, "/home/biban/Pong-Stabilizer/digital_twin")
import mirror
mirror.KEEP_S = 1e9
f = mirror.Feed("192.168.0.136")
arms, states = [], []
t0 = time.time()
while time.time() - t0 < float(sys.argv[1]):
    f.poll()
    time.sleep(0.002)
pickle.dump({"arms": list(f.arms), "states": list(f.states), "off_tp": getattr(f, "off_tp", None)},
            open(sys.argv[2], "wb"))
ss = [s for _, s in f.states]
print(len(f.arms), "arm samples,", len(ss), "frames; patterns", sorted({s.get("pat") for s in ss}),
      "bounce states", sorted({(s.get("bs") or {}).get("state") for s in ss if s.get("bs")}))
