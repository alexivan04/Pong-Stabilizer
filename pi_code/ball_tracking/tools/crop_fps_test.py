#!/usr/bin/env python3
"""High frame rate test for the Global Shutter camera (IMX296), by reading only a
band of sensor rows (the GScrop method: media-ctl sets the sensor's crop before
the camera starts; libcamera then sees a faster mode).

For each band height it reports what libcamera picked, the frame rate and
skipped frames measured from the sensor timestamps, the image brightness at the
longest exposure that fits the frame, and the per-frame cost of undistorting and
searching the band. Saves one frame per band (crop_<rows>.png) and restores the
full sensor at the end. Needs no motors and no Teensy.

    python3 tools/crop_fps_test.py [rows ...]          (default: 1088 540 512 450)
"""
import os
import re
import subprocess
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from ball_detector import ANALOGUE_GAIN, WIDTH, HEIGHT, load_gain, load_undistort  # noqa: E402

SENSOR_W, SENSOR_H = 1456, 1088
OUT = os.path.expanduser("~/crop_test")
SECONDS = 4.0


def find_sensor():
    """(media device, entity name) of the imx296 subdevice."""
    for m in range(8):
        dev = f"/dev/media{m}"
        if not os.path.exists(dev):
            continue
        p = subprocess.run(["media-ctl", "-d", dev, "-p"], capture_output=True, text=True)
        e = re.search(r"entity \d+: (imx296 [0-9a-f]+-001a)", p.stdout)
        if e:
            return dev, e.group(1)
    raise SystemExit("no imx296 found by media-ctl")


def set_crop(dev, ent, rows):
    y = (SENSOR_H - rows) // 2
    y -= y % 2
    fmt = f"'{ent}':0 [fmt:SBGGR10_1X10/{SENSOR_W}x{rows} crop:(0,{y})/{SENSOR_W}x{rows}]"
    p = subprocess.run(["media-ctl", "-d", dev, "--set-v4l2", fmt], capture_output=True, text=True)
    if p.returncode:
        print("  media-ctl failed:", p.stderr.strip())
        return None
    return y


def predicted_fps(rows):
    # fits the GScrop measurements (96 rows: 536 fps, 136 rows: ~400 fps) and 60.4 fps at 1088
    return 67500.0 / (rows + 30)


def run(rows, dev, ent, maps):
    from picamera2 import Picamera2
    print(f"\n=== {rows} rows (predicted {predicted_fps(rows):.0f} fps)")
    y0 = set_crop(dev, ent, rows)
    if y0 is None:
        return None
    cam = Picamera2()
    modes = [(m["size"], round(m.get("fps", 0), 1), m.get("crop_limits")) for m in cam.sensor_modes]
    print("  sensor modes:", modes)
    fps = min(predicted_fps(rows), 200.0)
    out_h = int(round(rows * WIDTH / SENSOR_W / 2)) * 2
    gain = load_gain()
    res = None
    for variant in ("sensor-size", "no-raw", "plain"):
        try:
            kw = dict(main={"size": (WIDTH, out_h), "format": "BGR888"}, buffer_count=6)
            if variant == "sensor-size":
                kw["sensor"] = {"output_size": (SENSOR_W, rows), "bit_depth": 10}
            elif variant == "no-raw":
                kw["raw"] = None
            cfg = cam.create_video_configuration(**kw)
            cam.configure(cfg)
            frame_us = int(1e6 / fps)
            cam.set_controls({"FrameDurationLimits": (frame_us, frame_us),
                              "ExposureTime": frame_us - 500, "AnalogueGain": gain,
                              "AeEnable": False, "AwbEnable": False})
            cam.start()
            sens = cam.camera_configuration().get("sensor")
            ts, durs, exps, costs, means = [], [], [], [], []
            t_end = time.monotonic() + SECONDS
            saved = None
            while time.monotonic() < t_end:
                req = cam.capture_request()
                img = req.make_array("main")
                md = req.get_metadata()
                req.release()
                ts.append(md["SensorTimestamp"] / 1e9)
                durs.append(md.get("FrameDuration", 0))
                exps.append(md.get("ExposureTime", 0))
                # the band's work: undistort its rows from the full-frame maps, then the
                # colour conversion and threshold the detector does
                a = time.perf_counter()
                band = np.zeros((HEIGHT, WIDTH, 3), np.uint8)
                top = (HEIGHT - img.shape[0]) // 2
                band[top:top + img.shape[0]] = img[:HEIGHT]
                und = cv2.remap(band, maps[0], maps[1], cv2.INTER_LINEAR)
                hsv = cv2.cvtColor(und, cv2.COLOR_BGR2HSV)
                cv2.inRange(hsv, (98, 100, 40), (116, 255, 255))
                costs.append(time.perf_counter() - a)
                means.append(float(img.mean()))
                saved = img
            cam.stop()
            d = np.diff(ts)
            res = dict(rows=rows, variant=variant, sensor=sens, out=saved.shape[:2],
                       fps=1 / np.median(d), skipped=int(np.sum(d > 1.5 * np.median(d))), frames=len(ts),
                       frame_dur_us=int(np.median(durs)), exp_us=int(np.median(exps)), gain=gain,
                       brightness=round(float(np.median(means)), 1),
                       cost_ms=(round(1e3 * float(np.median(costs)), 2), round(1e3 * float(np.percentile(costs, 95)), 2)))
            cv2.imwrite(os.path.join(OUT, f"crop_{rows}.png"), saved)
            break
        except Exception as e:          # report it and try the next configuration
            print(f"  {variant}: {type(e).__name__}: {e}")
            try:
                cam.stop()
            except Exception:
                pass
    cam.close()
    if res:
        print("  " + ", ".join(f"{k} {v}" for k, v in res.items()))
    return res


def main():
    rows_list = [int(r) for r in sys.argv[1:]] or [1088, 540, 512, 450]
    os.makedirs(OUT, exist_ok=True)
    dev, ent = find_sensor()
    print("sensor:", dev, ent, " camera gain", load_gain(), "(default", ANALOGUE_GAIN, ")")
    m1, m2, _ = load_undistort()
    try:
        results = [run(r, dev, ent, (m1, m2)) for r in rows_list]
    finally:
        set_crop(dev, ent, SENSOR_H)    # the full sensor again, for the tracker
        print("\nfull sensor restored")
    print("\nrows  fps (predicted)  skipped/frames  exposure  brightness  band work ms (median, p95)")
    for r in results:
        if r:
            print(f"{r['rows']:4d}  {r['fps']:6.1f} ({predicted_fps(r['rows']):.0f})   {r['skipped']:3d}/{r['frames']:<5d}"
                  f"  {r['exp_us'] / 1000:5.1f} ms   {r['brightness']:6.1f}     {r['cost_ms']}")


if __name__ == "__main__":
    main()
