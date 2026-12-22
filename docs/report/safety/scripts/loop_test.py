import sys, math, numpy as np
sys.path.insert(0, "/home/biban/Pong-Stabilizer/digital_twin")
from twin import Twin, UartLink
tw = Twin(); lnk = UartLink(tw)
tw.place_ball(50, 20); lnk.send(3, b"")
while tw.d.time < 0.3 or tw.cam.measure(tw.d.time - 0.01, tw.d.time) is None:
    for a in tw.step(): lnk.ball(a[2], a[0], a[1])
fake = tw.cam.measure(tw.d.time - 0.01, tw.d.time)
real_measure = tw.cam.measure
tw.remove_ball()
rng = np.random.default_rng(1)
state = {"real": False}
def measure(t0, t1):
    f = (fake[0] + rng.normal(0, .3), fake[1] + rng.normal(0, .3), fake[2] + rng.normal(0, .3))
    if state["real"]:
        r = real_measure(t0, t1)
        # the slider tracker takes the biggest blob; the real ball's is the same size: alternate
        # isn't possible with one circle, so the fake shows only while it isn't ignored
        if tw.cam.tracker.ignored is not None or r is None:
            tw.cam.tracker._is_ignored(*f)
            return r
    return f
tw.cam.measure = measure
buf = b""; ignored_at = None; spread = []
while tw.d.time < 14:
    for t_send, ts, ball in tw.step():
        lnk.ball(ball, t_send, ts)
    if int(tw.d.time / tw.dt) % 20 == 0:
        buf += tw.fw.read() or b""
        while (i := buf.find(bytes([0xAA, 9, 8]))) >= 0 and len(buf) >= i + 13:
            buf = buf[i + 13:]
            if tw.cam.tracker.accepted is not None:
                print(f"t {tw.d.time:.2f}: FALSE_BALL -> ignored"); ignored_at = ignored_at or tw.d.time
            tw.cam.tracker.ignore_current()
        buf = buf[-64:]
    if ignored_at and not state["real"] and tw.d.time > ignored_at + 2:
        tw.place_ball(-40, -30); state["real"] = True; print(f"t {tw.d.time:.2f}: real ball placed at -40,-30")
    if int(tw.d.time / tw.dt) % 100 == 0:
        a = tw.arm_deg(); spread.append((tw.d.time, a.max() - a.min()))
X, Y, _ = tw.camera_coords(tw.d.xpos[tw.bid])
print(f"end: real ball at {X:.0f}, {Y:.0f} mm, on plate {tw.ball_on_plate()}, ignored spot kept: {tw.cam.tracker.ignored is not None}")
s = np.array(spread); print("max arm spread after ignoring, before the real ball:", s[(s[:,0] > ignored_at + 0.7) & (s[:,0] < ignored_at + 2)][:,1].max().round(1))
