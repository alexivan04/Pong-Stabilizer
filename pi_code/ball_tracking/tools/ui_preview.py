#!/usr/bin/env python3
"""Renders the dashboard (gui_ui.py) from made-up states, without a camera or Teensy.

    QT_QPA_PLATFORM=offscreen python3 tools/ui_preview.py frame.png out_dir [W H]

Writes out_dir/normal.png, bounce.png, estop.png and false_ball.png. Without QT_QPA_PLATFORM it
opens the window instead, running the bounce demo live.
"""
import math
import os
import sys

import cv2
import numpy as np
from PyQt5 import QtCore, QtWidgets

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import gui_ui  # noqa: E402

CFG = dict(pattern_scale=1.0, unit_scale=1.4, stray_mm=85.0, plate_deg=(17.0, 40.0), bounce_h=(15.0, 140.0, 5.0))


def states(pat, t_end, fps=60.0):
    """Made-up frames: the ball on a figure 8 (or bouncing at 50 mm on a 4.9 Hz plate)."""
    out = []
    for i in range(int(t_end * fps)):
        t = i / fps
        a = 2 * math.pi * t / 6.0
        tx, ty = 60 * math.sin(a), 30 * math.sin(2 * a)
        x, y = tx + 6 * math.sin(3 * t), ty + 5 * math.cos(2 * t)
        if pat == gui_ui.BOUNCE:
            tx = ty = 0.0
            x, y = 9 * math.sin(0.7 * t), 6 * math.cos(0.9 * t)
        st = dict(t=t, found=1, coast=0, u=320 + x * 1.6, v=240 + y * 1.6, r=17.0, x=x, y=y, z=191.0,
                  vx=60 * math.cos(a), vy=40 * math.cos(2 * a), vz=0.0, roi=(322, 238, 205),
                  pat=pat, pat_name="FIGURE 8" if pat == 3 else "BOUNCE", tgt=(tx, ty), plate_deg=24.1,
                  fps=60.0, cam_fps=60.0, gain=4.0, win="1092x1020", view=(80, 15, 480, 450), cycle=False,
                  ctrl=2)
        if pat == gui_ui.BOUNCE:
            f = 4.9
            plate = 20 + 3 * math.sin(2 * math.pi * f * t)
            ph = (t * f) % 1.0
            st["hz"] = plate + 50 * 4 * ph * (1 - ph) + np.random.normal(0, 3)
            st["bh"] = 50.0
            seg = 0.9          # a new made-up launch every 0.9 s: [hops it reaches]
            total = [140, 377, 212, 577, 61, 488, 300, 433, 356, 250, 520]
            li = min(int(t / seg), len(total) - 1)
            hops = int(min(1.0, (t - li * seg) / seg) * total[li])
            st["bs"] = dict(state=2, stop=0, launches=li + 1, hops=hops, best=577, bounce_s=63.7 + t,
                            apex=112.0, tilt_x=0.8, tilt_y=-0.5, zc_ref=191.0, z_scale=1.02, plate_mm=plate,
                            h_want=50.0, h_now=50.0)
            st["rate"] = (5.1, 4.9)
        out.append(st)
    return out


def main():
    frame = cv2.imread(sys.argv[1]) if len(sys.argv) > 1 else np.full((480, 640, 3), 40, np.uint8)
    out_dir = sys.argv[2] if len(sys.argv) > 2 else "."
    W, H = (int(sys.argv[3]), int(sys.argv[4])) if len(sys.argv) > 4 else (1280, 800)
    app = QtWidgets.QApplication(sys.argv[:1])
    sent = []
    d = gui_ui.Dashboard(lambda *v: sent.append(v), CFG)
    d.resize(W, H)
    d.set_frame(frame)
    if os.environ.get("QT_QPA_PLATFORM") == "offscreen":
        for name, pat in (("normal", 3), ("bounce", gui_ui.BOUNCE)):
            for st in states(pat, 9.0):
                d.feed(st)
            d.grab().save(os.path.join(out_dir, f"{name}.png"))
            d.grab()
            print(name, f"paint {d.paint_s * 1000:.1f} ms")
        # the emergency stop, and a false ball the Teensy refused
        for name, extra in (("estop", dict(estop=True, found=0)), ("false_ball", dict(false_ago=1.0))):
            for st in states(3, 2.0):
                d.feed(dict(st, **extra))
            d.grab().save(os.path.join(out_dir, f"{name}.png"))
            print(name, f"paint {d.paint_s * 1000:.1f} ms")
        return
    sts = states(gui_ui.BOUNCE, 60.0)
    it = iter(sts)
    timer = QtCore.QTimer()
    timer.timeout.connect(lambda: (d.feed(next(it)), d.update()))
    timer.start(16)
    d.show()
    app.exec_()
    print(sent)


if __name__ == "__main__":
    main()
