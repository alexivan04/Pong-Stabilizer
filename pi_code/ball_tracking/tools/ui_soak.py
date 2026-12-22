#!/usr/bin/env python3
"""Drives the real window process (gui_window.GuiWindow) with made-up frames
and states at 60 fps, no camera or Teensy, and reports what the tracking loop
pays for it and how often the window paints.

    python3 tools/ui_soak.py frame.png [seconds] [bounce]
"""
import os
import sys
import time

import cv2

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gui_window import GuiWindow  # noqa: E402
import ui_preview  # noqa: E402

frame = cv2.imread(sys.argv[1])
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 10.0
pat = 7 if "bounce" in sys.argv else 3
win = GuiWindow("Ball Tracking", 640, 480, ui_preview.CFG)
sts = ui_preview.states(pat, secs)
cost, keys, heights = [], [], []
t0 = time.monotonic()
for i, st in enumerate(sts):
    st["t"] = time.monotonic()
    a = time.perf_counter()
    win.state(st)
    win.show(frame)
    k = win.poll(heights.append)
    cost.append(time.perf_counter() - a)
    if k != 255:
        keys.append(k)
        if k == 27:
            break
    time.sleep(max(0.0, t0 + (i + 1) / 60.0 - time.monotonic()))
cost.sort()
print(f"loop side: median {cost[len(cost) // 2] * 1000:.2f} ms, 99% {cost[int(len(cost) * 0.99)] * 1000:.2f} ms,"
      f" dropped states {win.dropped}, keys {keys}, heights {heights}")
win.close()
