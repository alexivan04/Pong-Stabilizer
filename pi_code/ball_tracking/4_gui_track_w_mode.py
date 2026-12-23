#!/usr/bin/env python3
import cv2
import time
import serial
import struct
import signal
import math
import os
import sys
from collections import deque

from ball_detector import (BallState, FRAMERATE, full_frame, WIDTH, HEIGHT, PATTERN_SCALE, UNIT_SCALE, REAL_BALL_DIAMETER_MM,
                           GAIN_MIN, GAIN_MAX, create_tracker, load_gain, load_undistort, save_gain,
                           start_camera)
from gui_window import GuiWindow

def _on_sigterm(signum, frame):
    raise KeyboardInterrupt
signal.signal(signal.SIGTERM, _on_sigterm)

# --- UART CONFIG ---
START_BYTE = 0xAA
END_BYTE   = 0xBB
PACKET_TYPE_BALL_DATA      = 1
PACKET_TYPE_PID_UPDATE     = 2
PACKET_TYPE_START          = 3
PACKET_TYPE_PATTERN_CHANGE = 4
PACKET_TYPE_TARGET_POS     = 5
PACKET_TYPE_BOUNCE_STATUS  = 6
PACKET_TYPE_BOUNCE_HEIGHT  = 7
PACKET_TYPE_ESTOP          = 8    # Pi -> Teensy: emergency stop on/off
PACKET_TYPE_FALSE_BALL     = 9    # Teensy -> Pi: the "ball" didn't roll when the plate leaned on it
PACKET_TYPE_CONTROLLER     = 10   # both ways: the balancing controller (teensy_code modelControl.h)
CONTROLLERS                = ["PID", "LQR", "MPC"]
CONTROLLER_KEY             = 0x1000   # the dashboard's controller buttons send this + the index
PATTERN_BOUNCE             = 7
# Teensy's plate-height range in deg above the low stop (HEIGHT_MIN/MAX_DEG in inverseKinematics.h)
PLATE_HEIGHT_MIN_DEG, PLATE_HEIGHT_MAX_DEG = 17.0, 40.0

SERIAL_PORT = '/dev/ttyAMA0'
BAUD_RATE   = 115200

try:
    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0)
except serial.SerialException:
    print("Could not open serial port.")
    exit()

# --- PATTERN STATE ---
# Teensy always sends the real sub-pattern (0-3), never 4.
PATTERN_NAMES = {
    0: "CENTER",
    1: "CIRCLE",
    2: "STAR",
    3: "FIGURE 8",
    7: "BOUNCE",
}
current_pattern      = 0
current_pattern_text = "CENTER"
pattern_start_time   = time.time()
cycling              = False      # 5: the Teensy goes through the patterns by itself
target_x, target_y   = 0.0, 0.0   # Teensy's current target, from TARGET_POS packets
plate_height_deg     = None       # Teensy's plate height setting (newer firmware only)

# --- BOUNCE pattern (teensy_code/src/bounce.cpp) ---
# Every ball packet's trailing floats carry what the bounce pattern needs: the
# frame's age (s, from the middle of its exposure), the height's standard
# deviation (mm) and the ball's height from this frame alone (mm from the
# camera); the Teensy answers with BOUNCE_STATUS packets.
RADIUS_BIAS_PX  = 1.5    # the detected radius is this much too large (fit to free-flight launches)
RADIUS_NOISE_PX = 0.35   # std of the radius
BOUNCE_STATES  = ["RISE", "CENTRE", "BOUNCE", "LOWER", "PARK", "CALIBRATE"]
BOUNCE_STOPS   = ["", "ball came to rest", "ball lost", "ball strayed", "pattern change", "30 min restart"]
STRAY_MM       = 85.0    # bounce.cpp STRAY_MM
bounce_status  = None    # dict from the last BOUNCE_STATUS packet
bounce_status_t = 0.0
# The bounce height asked for (slider in the panel, or [ and ]); the same limits
# as bounce.cpp (BNC_H_MIN/MAX). The Teensy sets it by the vibration's frequency
# and reports back what it uses, so a restarted Teensy gets it again.
BOUNCE_H_MIN, BOUNCE_H_MAX, BOUNCE_H_STEP = 15.0, 140.0, 5.0
bounce_height   = 40.0
height_sent_t   = 0.0
hop_times      = deque() # (time, hop count) of the last HOP_RATE_S, for the measured hop rate
HOP_RATE_S     = 4.0

# --- EMERGENCY STOP (Space, or the STOP button) ---
# Detection stops (the Teensy is only told "no ball"), the Teensy eases the plate
# level and holds it there (a bounce run ends first); Space again resumes. The
# firmware before the e-stop packet only sees "no ball": it re-homes after 3 s,
# which also ends level. Sent again every ESTOP_RESEND_S, in case it was lost.
ESTOP_RESEND_S  = 0.25
estop           = False
estop_sent_t    = 0.0
false_ball_t    = -1e9    # when the Teensy last called the ball a false one
# The balancing controller (c, or the dashboard's buttons): PID, or the model-based
# LQR / MPC (BOUNCE always uses the PID). The Teensy starts with the PID and reports
# the one in use; None: firmware without them.
controller_now  = None

# --- OPTIONAL RUN LOG (TRACK_LOG=/path/dir): per-frame CSV + a frame every 2 s ---
LOG_DIR = os.environ.get("TRACK_LOG")
log_file, last_log_frame = None, 0.0
if LOG_DIR:
    os.makedirs(LOG_DIR, exist_ok=True)
    log_file = open(os.path.join(LOG_DIR, "track.csv"), "w", buffering=1)
    log_file.write("t,found,x,y,z,vx,vy,target_x,target_y,pattern,height_deg\n")

# --- SERIAL SEND ---
def send_packet(packet_type, payload):
    payload_size = len(payload)
    checksum = packet_type ^ payload_size
    for byte in payload:
        checksum ^= byte
    header = struct.pack('<BBB', START_BYTE, packet_type, payload_size)
    footer = struct.pack('<BB', checksum, END_BYTE)
    ser.write(header + payload + footer)

def send_pattern_to_teensy(pattern_idx):
    """Send a pattern change command from Pi to Teensy."""
    send_packet(PACKET_TYPE_PATTERN_CHANGE, struct.pack('<B', pattern_idx))

def set_estop(on):
    global estop, estop_sent_t
    estop = on
    estop_sent_t = time.monotonic()
    for _ in range(1 if on else 3):
        send_packet(PACKET_TYPE_ESTOP, struct.pack('<B', 1 if on else 0))
    print("EMERGENCY STOP: plate held level, Space resumes" if on else "resumed")

def set_controller(n):
    send_packet(PACKET_TYPE_CONTROLLER, struct.pack('<B', n))
    print(f"controller: {CONTROLLERS[n]}")

def sync_bounce_height():
    """Send the wanted bounce height until the Teensy reports it."""
    global height_sent_t
    now = time.monotonic()
    if bounce_status and abs(bounce_status["h_want"] - bounce_height) > 0.1 and now - height_sent_t > 0.1:
        height_sent_t = now
        send_packet(PACKET_TYPE_BOUNCE_HEIGHT, struct.pack('<f', bounce_height))

def set_bounce_height(h):
    global bounce_height
    bounce_height = min(BOUNCE_H_MAX, max(BOUNCE_H_MIN, BOUNCE_H_STEP * round(h / BOUNCE_H_STEP)))

# --- SERIAL RECEIVE (robust state-machine parser) ---
_rx_buf   = bytearray()
_rx_state = 0  # 0=waiting for START_BYTE, 1=reading packet

def receive_packets():
    global current_pattern, current_pattern_text, pattern_start_time
    global target_x, target_y, plate_height_deg, bounce_status, bounce_status_t, false_ball_t, controller_now
    global _rx_buf, _rx_state

    while ser.in_waiting > 0:
        b = ser.read(1)[0]

        if _rx_state == 0:
            if b == START_BYTE:
                _rx_buf   = bytearray()
                _rx_state = 1

        elif _rx_state == 1:
            _rx_buf.append(b)

            if len(_rx_buf) < 2:
                continue

            p_type = _rx_buf[0]
            p_size = _rx_buf[1]
            total  = 1 + 1 + p_size + 1 + 1  # type+size+payload+csum+end

            if len(_rx_buf) == total:
                end_byte = _rx_buf[-1]
                rx_csum  = _rx_buf[-2]
                payload  = _rx_buf[2 : 2 + p_size]

                calc_csum = p_type ^ p_size
                for byte in payload:
                    calc_csum ^= byte

                if end_byte == END_BYTE and calc_csum == rx_csum:
                    if p_type == PACKET_TYPE_PATTERN_CHANGE and p_size >= 1:
                        new_pattern = payload[0]
                        if new_pattern != current_pattern:
                            current_pattern      = new_pattern
                            current_pattern_text = PATTERN_NAMES.get(new_pattern, "UNKNOWN")
                            pattern_start_time   = time.time()
                    elif p_type == PACKET_TYPE_TARGET_POS and p_size == 8:
                        target_x, target_y = struct.unpack('<ff', bytes(payload))
                    elif p_type == PACKET_TYPE_TARGET_POS and p_size == 12:
                        target_x, target_y, plate_height_deg = struct.unpack('<fff', bytes(payload))
                    elif p_type == PACKET_TYPE_CONTROLLER and p_size == 1 and payload[0] < len(CONTROLLERS):
                        controller_now = payload[0]
                    elif p_type == PACKET_TYPE_FALSE_BALL and p_size == 8:
                        fx, fy = struct.unpack('<ff', bytes(payload))
                        if tracker.accepted is not None:
                            print(f"false ball at {fx:.0f}, {fy:.0f} mm (it didn't roll): ignored")
                        tracker.ignore_current()
                        false_ball_t = time.monotonic()
                    elif p_type == PACKET_TYPE_BOUNCE_STATUS and p_size == 44:
                        v = struct.unpack('<BBHHHfffffffff', bytes(payload))
                        bounce_status = dict(zip(
                            ("state", "stop", "launches", "hops", "best", "bounce_s", "apex",
                             "tilt_x", "tilt_y", "zc_ref", "z_scale", "plate_mm", "h_want", "h_now"), v))
                        bounce_status_t = time.monotonic()
                        if hop_times and bounce_status["hops"] < hop_times[-1][1]:
                            hop_times.clear()      # a new launch
                        hop_times.append((bounce_status_t, bounce_status["hops"]))
                        while bounce_status_t - hop_times[0][0] > HOP_RATE_S:
                            hop_times.popleft()

                _rx_state = 0
                _rx_buf   = bytearray()

# --- CAMERA CONFIG ---
map1, map2, new_K = load_undistort()
FX, CX, CY = new_K[0, 0], new_K[0, 2], new_K[1, 2]
# --fps N: faster than 60 by reading only a band of the sensor (see ball_detector
# band_for: at 90 fps the plate's front and back edges are cut off)
# (--fps plate: just the plate's circle, the fastest that sees all of it, ~64).
# The camera reads only the plate's circle by default (--window full: all of
# the sensor): the same detection, less to process, and nicer to look at.
CAMERA_FPS = sys.argv[sys.argv.index("--fps") + 1] if "--fps" in sys.argv else FRAMERATE
CAMERA_FPS = CAMERA_FPS if CAMERA_FPS == "plate" else float(CAMERA_FPS)
CAMERA_WINDOW = sys.argv[sys.argv.index("--window") + 1] if "--window" in sys.argv else "plate"
picam2  = start_camera(CAMERA_FPS, None if CAMERA_WINDOW == "full" or (CAMERA_FPS != "plate" and CAMERA_FPS > FRAMERATE) else "plate")
EXPOSURE_S = picam2.exposure_s
frame_times = deque(maxlen=120)   # for the measured frame rate on screen
camera_gain = load_gain()
tracker = create_tracker(new_K)

# the part of the picture the window shows: the camera's window on the sensor, a little padded
if picam2.band:
    _l, _t, _w, _h = picam2.band["out"]
    _p = 6
    VIEW = [max(0, _l - _p), max(0, _t - _p), min(WIDTH, _l + _w + _p) - max(0, _l - _p),
            min(HEIGHT, _t + _h + _p) - max(0, _t - _p)]
else:
    VIEW = None
# its own process: a big window doesn't slow the tracking
window  = GuiWindow("Ball Tracking", WIDTH, HEIGHT, dict(
    pattern_scale=PATTERN_SCALE, unit_scale=UNIT_SCALE, stray_mm=STRAY_MM,
    plate_deg=(PLATE_HEIGHT_MIN_DEG, PLATE_HEIGHT_MAX_DEG), bounce_h=(BOUNCE_H_MIN, BOUNCE_H_MAX, BOUNCE_H_STEP)))

send_packet(PACKET_TYPE_START, b'')
isStarted   = False
show_mask   = False

def hop_rate():
    """Measured hops a second and the plate's: equal = the ball is locked to the
    rhythm, so it really flies as high as set (the camera reads high in dim light)."""
    st = bounce_status
    if st["state"] != 2 or st["h_now"] <= 0 or len(hop_times) < 2 or hop_times[-1][0] - hop_times[0][0] < 2.0:
        return None
    rate = (hop_times[-1][1] - hop_times[0][1]) / (hop_times[-1][0] - hop_times[0][0])
    return [round(rate, 2), round(5.5 * math.sqrt(40.0 / st["h_now"]), 2)]

# ─────────────────────────────────────────────────────────────
# MAIN LOOP
# ─────────────────────────────────────────────────────────────
try:
    while True:
        receive_packets()
        if current_pattern == PATTERN_BOUNCE:
            sync_bounce_height()
        if estop and time.monotonic() - estop_sent_t > ESTOP_RESEND_S:
            estop_sent_t = time.monotonic()
            send_packet(PACKET_TYPE_ESTOP, struct.pack('<B', 1))

        req       = picam2.capture_request()
        raw_frame = req.make_array("main")
        ts_frame  = req.get_metadata()["SensorTimestamp"] / 1e9   # end of the exposure, monotonic clock
        req.release()
        frame_times.append(ts_frame)
        frame     = cv2.remap(full_frame(picam2, raw_frame), map1, map2, cv2.INTER_LINEAR)

        ball = BallState() if estop else tracker.update(frame)   # e-stop: no detection
        is_found = 1 if ball.found else 0
        X_real, Y_real, Z_depth = ball.x, ball.y, ball.z
        vx, vy, vz = ball.vx, ball.vy, ball.vz
        draw_x, draw_y, radius = int(ball.u), int(ball.v), int(ball.r)
        # this frame's own height (mm from the camera) and its noise, for the bounce pattern
        zc = sigma = 0.0
        if ball.found and ball.r > RADIUS_BIAS_PX + 1:
            d = math.hypot(ball.u - CX, ball.v - CY)
            zc = FX * REAL_BALL_DIAMETER_MM / 2 * math.sqrt(1 + (d / FX) ** 2) / (ball.r - RADIUS_BIAS_PX)
            sigma = zc * zc * RADIUS_NOISE_PX / (FX * REAL_BALL_DIAMETER_MM / 2) + 0.5

        if is_found and not isStarted:
            send_packet(PACKET_TYPE_START, b'')
            isStarted = True
        if isStarted:
            age = time.monotonic() - (ts_frame - EXPOSURE_S / 2)
            ball_payload = struct.pack('<Bffffff',
                is_found,
                float(X_real), float(Y_real), float(Z_depth),
                float(age),    float(sigma),  float(zc))
            send_packet(PACKET_TYPE_BALL_DATA, ball_payload)

        # GUI: the window process draws everything from this (gui_ui.py)
        tnow = time.monotonic()
        bs_fresh = bounce_status if bounce_status and tnow - bounce_status_t < 0.5 else None
        hz = None
        if current_pattern == PATTERN_BOUNCE and bs_fresh and bs_fresh["zc_ref"] > 0 and zc > 0:
            hz = (zc - bs_fresh["zc_ref"]) * (bs_fresh["z_scale"] or 1.0)
        fps_now = (len(frame_times) - 1) / (frame_times[-1] - frame_times[0]) if len(frame_times) > 10 else None
        def f1(v, n=1):
            return round(float(v), n)
        window.state({
            "t": f1(ts_frame, 4), "found": is_found, "coast": int(bool(ball.coasting)),
            "u": f1(ball.u), "v": f1(ball.v), "r": f1(ball.r),
            "x": f1(X_real), "y": f1(Y_real), "z": f1(Z_depth),
            "vx": f1(vx, 0), "vy": f1(vy, 0), "vz": f1(vz, 0),
            "roi": [f1(v) for v in tracker.roi[:3]],
            "pat": current_pattern, "pat_name": PATTERN_NAMES.get(current_pattern, "?"), "cycle": cycling,
            "tgt": [f1(target_x), f1(target_y)], "plate_deg": plate_height_deg,
            "fps": fps_now and f1(fps_now), "cam_fps": f1(picam2.fps), "gain": float(camera_gain),
            "win": f"{picam2.band['w']}x{picam2.band['h']}" if picam2.band else None, "view": VIEW,
            "bs": bs_fresh, "bh": bounce_height, "hz": hz and f1(hz),
            "rate": hop_rate() if bs_fresh else None,
            "estop": estop, "ctrl": controller_now, "false_ago": f1(tnow - false_ball_t) if tnow - false_ball_t < 10 else None,
        })
        window.show(frame)
        if log_file is not None:
            now = time.time()
            log_file.write(f"{now:.3f},{is_found},{X_real:.1f},{Y_real:.1f},{Z_depth:.1f},"
                           f"{vx:.0f},{vy:.0f},{target_x:.1f},{target_y:.1f},{current_pattern},"
                           f"{plate_height_deg if plate_height_deg is not None else float('nan'):.2f}\n")
            if now - last_log_frame >= 2.0:
                last_log_frame = now
                shot = frame.copy()
                if is_found:
                    cv2.circle(shot, (draw_x, draw_y), radius, (0, 255, 0), 2)
                cv2.imwrite(os.path.join(LOG_DIR, "latest.jpg"), shot)
        window.show_mask(tracker.mask if show_mask else None)

        key = window.poll(set_bounce_height)
        if key == 27:
            break
        elif key == ord(' '):
            set_estop(not estop)
        elif key == ord('c'):
            set_controller(((controller_now or 0) + 1) % len(CONTROLLERS))
        elif CONTROLLER_KEY <= key < CONTROLLER_KEY + len(CONTROLLERS):
            set_controller(key - CONTROLLER_KEY)
        elif estop and key in tuple(map(ord, "123456")):
            print("emergency stop is on: Space resumes first")
        elif key in (ord('+'), ord('='), ord('-')):
            # brighter / darker image for the room's light; kept for the next start
            camera_gain = min(GAIN_MAX, max(GAIN_MIN, camera_gain + (-1.0 if key == ord('-') else 1.0)))
            picam2.set_controls({"AnalogueGain": camera_gain})
            save_gain(camera_gain)
            print(f"camera gain {camera_gain:.0f}")
        elif key in (ord('['), ord(']')):
            set_bounce_height(bounce_height + (BOUNCE_H_STEP if key == ord(']') else -BOUNCE_H_STEP))
        elif key == ord('m'):
            show_mask = not show_mask
        elif key == ord('d'):
            stamp = time.strftime("%Y%m%d_%H%M%S")
            cv2.imwrite(f"snapshot_{stamp}_frame.png", frame)
            if tracker.mask is not None:
                cv2.imwrite(f"snapshot_{stamp}_mask.png", tracker.mask)
            print(f"Saved snapshot_{stamp}_*.png")
        elif key == ord('1'):
            send_pattern_to_teensy(0)
            cycling              = False
            current_pattern      = 0
            current_pattern_text = PATTERN_NAMES[0]
            pattern_start_time   = time.time()
        elif key == ord('2'):
            send_pattern_to_teensy(1)
            cycling              = False
            current_pattern      = 1
            current_pattern_text = PATTERN_NAMES[1]
            pattern_start_time   = time.time()
        elif key == ord('3'):
            send_pattern_to_teensy(2)
            cycling              = False
            current_pattern      = 2
            current_pattern_text = PATTERN_NAMES[2]
            pattern_start_time   = time.time()
        elif key == ord('4'):
            send_pattern_to_teensy(3)
            cycling              = False
            current_pattern      = 3
            current_pattern_text = PATTERN_NAMES[3]
            pattern_start_time   = time.time()
        elif key == ord('5'):
            send_pattern_to_teensy(4)
            cycling              = True
            current_pattern_text = "CYCLE ALL"
        elif key == ord('6'):
            cycling              = False
            # the ball must be on the plate; the Teensy lowers it, centres the ball,
            # calibrates the height once, then launches and keeps it bouncing
            send_pattern_to_teensy(PATTERN_BOUNCE)
            current_pattern      = PATTERN_BOUNCE
            current_pattern_text = PATTERN_NAMES[PATTERN_BOUNCE]
            pattern_start_time   = time.time()

except KeyboardInterrupt:
    print("\nStopped.")
finally:
    picam2.stop()
    if 'ser' in locals() and ser.is_open:
        # tell the Teensy the ball is gone, or it keeps acting on the last position
        # (the I term then winds the plate up to its tilt limit)
        if estop:
            send_packet(PACKET_TYPE_ESTOP, struct.pack('<B', 0))   # the next start begins unstopped
        for _ in range(3):
            send_packet(PACKET_TYPE_BALL_DATA, struct.pack('<Bffffff', 0, 0, 0, 0, 0, 0, 0))
        ser.flush()
        ser.close()
    if log_file is not None:
        log_file.close()
    window.close()
