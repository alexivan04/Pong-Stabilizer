"""Safety cases under a chosen controller (CTRL=0 PID, 1 LQR, 2 MPC), on the twin.

    CTRL=2 python ../docs/report/controllers/scripts/safety_ctrl.py fake|real|estop|estop_bounce|start<x>,<y>

Run from digital_twin/ with its venv. Results of the runs for the report: ../data/safety/.
"""
import sys, struct, math, numpy as np
sys.path.insert(0, "/home/biban/Pong-Stabilizer/digital_twin")
from twin import Twin, UartLink

def run(tw, lnk, secs, log, fake=None, every=None):
    t_end = tw.d.time + secs
    while tw.d.time < t_end:
        for t_send, ts, ball in tw.step():
            lnk.ball(ball, t_send, ts)
        if every and int(tw.d.time / tw.dt) % 50 == 0:
            every(tw)
        if int(tw.d.time / tw.dt) % 20 == 0:
            data = tw.fw.read()
            log["rx"] += data if data else b""
            u = tw.fw.usb_read()
            if u: log["usb"] += u

def tilt(tw):
    a = tw.arm_deg(); return a.max() - a.min()

def falses(rx):
    return rx.count(bytes([0xAA, 9, 8]))

case = sys.argv[1]
tw = Twin(); lnk = UartLink(tw); tw.fw.usb_capture(True)
log = {"rx": b"", "usb": b""}
if case == "real":
    tw.place_ball(0, 0); lnk.send(3, b""); lnk.send(10, bytes([int(__import__("os").environ.get("CTRL", "0"))])); run(tw, lnk, 6, log); lnk.send(4, b"\x00")
    for x, y in [(60, 0), (0, -50), (-45, 45), (12, 0), (0, 11), (90, 0)]:
        tw.place_ball(x, y)
        tr = []
        run(tw, lnk, 5, log, every=lambda t: tr.append(tw.camera_coords(tw.d.xpos[tw.bid])[:2]))
        e = [math.hypot(*p) for p in tr]
        print(f"false so far {falses(log['rx'])}; ball from {x},{y}: dist after 5 s {e[-1]:.0f} mm, max {max(e):.0f}")
    lnk.send(4, struct.pack("<B", 1)); run(tw, lnk, 15, log)   # circle
    lnk.send(4, struct.pack("<B", 3)); run(tw, lnk, 15, log)   # figure 8
    print("on plate:", tw.ball_on_plate(), "FALSE_BALL packets:", falses(log["rx"]))
elif case.startswith("start"):
    x, y = map(float, case[5:].split(","))
    tw.place_ball(x, y); lnk.send(3, b""); lnk.send(10, bytes([int(__import__("os").environ.get("CTRL", "0"))])); run(tw, lnk, 10, log)
    print(case, "centred:", round(math.hypot(*tw.camera_coords(tw.d.xpos[tw.bid])[:2])), "mm; false", falses(log["rx"]))
    for pat in (1, 2, 3):
        lnk.send(4, struct.pack("<B", pat)); run(tw, lnk, 20, log)
        print(" pattern", pat, "on plate", tw.ball_on_plate(), "false", falses(log["rx"]))
elif case == "fake":
    tw.place_ball(50, 20); lnk.send(3, b""); lnk.send(10, bytes([int(__import__("os").environ.get("CTRL", "0"))])); run(tw, lnk, 0.3, log)
    m = tw.cam.measure(tw.d.time - 0.01, tw.d.time)
    print("fake circle", m)
    tw.remove_ball()
    rng = np.random.default_rng(1)
    tw.cam.measure = lambda t0, t1: (m[0] + rng.normal(0, .3), m[1] + rng.normal(0, .3), m[2] + rng.normal(0, .3))
    tl = []
    run(tw, lnk, 8, log, every=lambda t: tl.append((tw.d.time, tilt(tw))))
    tl = np.array(tl)
    for t0 in (1, 2, 3, 4, 6, 8):
        print(f"t {t0}s: arm spread {tl[tl[:,0] <= t0][-1,1]:.1f} deg, max so far {tl[tl[:,0] <= t0][:,1].max():.1f}")
    print("FALSE_BALL packets:", falses(log["rx"]), "lost steps", tw.lost_steps, "arms", tw.arm_deg().round(1))
elif case in ("estop", "estop_bounce"):
    tw.place_ball(0, 0); lnk.send(3, b""); lnk.send(10, bytes([int(__import__("os").environ.get("CTRL", "0"))])); run(tw, lnk, 8, log)
    if case == "estop_bounce":
        lnk.send(4, struct.pack("<B", 7)); run(tw, lnk, 25, log)
    else:
        tw.place_ball(50, 0); run(tw, lnk, 0.3, log)
    print("before: spread", round(tilt(tw), 1), "arms", tw.arm_deg().round(1), "lost", tw.lost_steps)
    lnk.send(8, b"\x01")
    tl = []
    run(tw, lnk, 6, log, every=lambda t: tl.append((tw.d.time, tilt(tw), tw.arm_deg().mean())))
    tl = np.array(tl); t0 = tl[0, 0]
    for dt in (0.25, 0.5, 1, 2, 4, 6):
        r = tl[tl[:, 0] - t0 <= dt][-1]
        print(f"+{dt}s: spread {r[1]:.2f} deg, mean arm {r[2]:.1f}")
    print("lost after stop", tw.lost_steps)
    lnk.send(8, b"\x00"); tw.place_ball(0, 0); run(tw, lnk, 6, log)
    print("after resume: spread", round(tilt(tw), 1), "ball on plate", tw.ball_on_plate())
print("USB:", [l for l in log["usb"].decode(errors="replace").splitlines() if not l.startswith("A ") and l.strip()][-12:])
