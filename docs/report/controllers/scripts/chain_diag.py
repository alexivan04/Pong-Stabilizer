"""Chained ball placements with the default pattern (CYCLE_ALL): shows the target
starting the CIRCLE after 25 s, which is what lost the ball in the first real-ball
chain (not the placements).  CTRL=0|1|2 python .../chain_diag.py
"""
import sys, math, os
sys.path.insert(0, "/home/biban/Pong-Stabilizer/digital_twin")
from twin import Twin, UartLink
tw = Twin(); lnk = UartLink(tw)
def run(secs, rec=None):
    t_end = tw.d.time + secs
    while tw.d.time < t_end:
        for t_send, ts, ball in tw.step():
            lnk.ball(ball, t_send, ts)
            if rec is not None: rec.append((round(tw.d.time,3), ball, tuple(round(v) for v in tw.camera_coords(tw.d.xpos[tw.bid])[:2]), tw.arm_deg().round(1).tolist()))
        if int(tw.d.time / tw.dt) % 20 == 0: tw.fw.read()
tw.place_ball(0, 0); lnk.send(3, b""); lnk.send(10, bytes([int(os.environ.get("CTRL","0"))])); run(6)
for x, y in [(60, 0), (0, -50), (-45, 45)]:
    tw.place_ball(x, y); run(5)
for x, y in [(12, 0), (0, 11), (90, 0)]:
    tw.place_ball(x, y); r = []; run(5, r)
    print(x, y, "->", [row[2] for row in r[::30]], "arms", r[-1][3])
