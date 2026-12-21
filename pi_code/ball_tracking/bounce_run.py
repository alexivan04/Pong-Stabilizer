#!/usr/bin/env python3
"""Recorded bounce run without the GUI (teensy_code/src/bounce.cpp: the normal
firmware's BOUNCE pattern, or the -DBOUNCE_MODE build):
sends START, then one ball packet per frame with, in the trailing floats,

    the frame's age (s): from the middle of its exposure to now
    the height's standard deviation (mm)
    the ball's height from this frame alone (mm from the camera, radius bias removed)

and records the frames (state, threshold, a crop around the ball) and the
Teensy's USB log, both on the monotonic clock, in chunks every 5 s.

    python3 bounce_run.py [seconds] [out prefix]       (Ctrl-C / SIGTERM stops it)
"""
import os, signal, struct, sys, threading, time

import cv2
import numpy as np
import serial

from ball_detector import (HEIGHT, WIDTH, EXPOSURE_US, REAL_BALL_DIAMETER_MM, create_tracker,
                           load_undistort, start_camera)

SECONDS = float(sys.argv[1]) if len(sys.argv) > 1 else 120.0
OUT = sys.argv[2] if len(sys.argv) > 2 else "/home/biban/bounce_rec"
RADIUS_BIAS_PX = 1.5     # the detected radius is this much too large (fit to the launch tests' free flight)
RADIUS_NOISE_PX = 0.35   # std of the radius, for the height's sigma
HALF = 80

usb = serial.Serial("/dev/ttyACM0", 115200, timeout=0.05)
uart = serial.Serial("/dev/ttyAMA0", 115200)
log, stop = [], False


def reader():
    buf = b""
    while not stop:
        b = usb.read(256)
        if b:
            buf += b
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                s = line.decode(errors="replace").strip()
                log.append((time.monotonic(), s))
                print(f"{time.monotonic() - t0:7.2f} {s}", flush=True)


def send_packet(ptype, payload):
    c = ptype ^ len(payload)
    for x in payload:
        c ^= x
    uart.write(struct.pack("<BBB", 0xAA, ptype, len(payload)) + payload + struct.pack("<BB", c, 0xBB))


def _stop(signum, frame):
    raise KeyboardInterrupt
signal.signal(signal.SIGTERM, _stop)
signal.signal(signal.SIGHUP, _stop)

map1, map2, K = load_undistort()
fx, cx, cy = K[0, 0], K[0, 2], K[1, 2]
cam = start_camera()
tr = create_tracker(K)
for _ in range(30):
    cam.capture_array()

t0 = time.monotonic()
threading.Thread(target=reader, daemon=True).start()
send_packet(3, b"")
send_packet(4, bytes([7]))   # the BOUNCE pattern (the normal firmware; the bounce-only build ignores it)
print("START sent", flush=True)

rows, crops, origins = [], [], []
saved, part = 0, 0


def _write(path, r, c, o, logcopy):
    np.savez(path, rows=np.array(r, float), crops=np.array(c), origins=np.array(o), K=K)
    with open(f"{OUT}_log.txt", "w") as f:
        f.writelines(f"{t - t0:.3f} {s}\n" for t, s in logcopy)
    os.sync()


def save_chunk(wait=False):
    global saved, part
    if len(rows) > saved:
        th = threading.Thread(target=_write, args=(f"{OUT}_part{part:02d}.npz", rows[saved:], crops[saved:],
                                                   origins[saved:], list(log)))
        th.start()
        if wait:
            th.join()
        saved, part = len(rows), part + 1


E = EXPOSURE_US / 1e6
try:
    while time.monotonic() - t0 < SECONDS:
        req = cam.capture_request()
        raw = req.make_array("main")
        ts = req.get_metadata()["SensorTimestamp"] / 1e9   # end of the exposure, monotonic clock
        req.release()
        E = min(E, 1 / 60.0)
        frame = cv2.remap(raw, map1, map2, cv2.INTER_LINEAR)
        now = time.monotonic()
        b = tr.update(frame, now)
        age = zc = sigma = 0.0
        if b.found and b.r > RADIUS_BIAS_PX + 1:
            d = np.hypot(b.u - cx, b.v - cy)
            zc = fx * REAL_BALL_DIAMETER_MM / 2 * np.sqrt(1 + (d / fx) ** 2) / (b.r - RADIUS_BIAS_PX)
            sigma = zc * zc * RADIUS_NOISE_PX / (fx * REAL_BALL_DIAMETER_MM / 2) + 0.5
        sent = time.monotonic()
        age = sent - (ts - E / 2)
        send_packet(1, struct.pack("<Bffffff", 1 if b.found else 0, b.x, b.y, b.z, age, sigma, zc))
        c = tr.last if tr.last is not None else tr.roi
        x0 = int(min(max(c[0] - HALF, 0), WIDTH - 2 * HALF))
        y0 = int(min(max(c[1] - HALF, 0), HEIGHT - 2 * HALF))
        crops.append(frame[y0:y0 + 2 * HALF, x0:x0 + 2 * HALF].copy())
        origins.append((x0, y0))
        rows.append((now - t0, b.found, b.x, b.y, b.z, age, sigma, b.u, b.v, b.r,
                     -1 if tr.t is None else tr.t, zc, ts - t0))
        if len(rows) - saved >= 300:
            save_chunk()
except KeyboardInterrupt:
    print("stopped", flush=True)
stop = True
for _ in range(3):   # the ball is gone: the firmware lowers and centres (parks after 5 s)
    send_packet(1, struct.pack("<Bffffff", 0, 0, 0, 0, 0, 0, 0))
uart.flush()
cam.stop()
save_chunk(wait=True)
r = np.array(rows)
print(f"saved {len(r)} frames in {part} chunks, found {r[:, 1].mean() * 100:.0f}%", flush=True)
