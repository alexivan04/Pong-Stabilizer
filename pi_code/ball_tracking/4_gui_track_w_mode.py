#!/usr/bin/env python3
import cv2
import numpy as np
import time
import serial
import struct
import signal
import math
import os
import sys
from collections import deque

from ball_detector import (FRAMERATE, full_frame, WIDTH, HEIGHT, PATTERN_SCALE, UNIT_SCALE, EXPOSURE_US, REAL_BALL_DIAMETER_MM,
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
height_trace   = deque() # (time, ball height above its resting level, mm)
TRACE_S        = 3.0
# The bounce height asked for (slider in the panel, or [ and ]); the same limits
# as bounce.cpp (BNC_H_MIN/MAX). The Teensy sets it by the vibration's frequency
# and reports back what it uses, so a restarted Teensy gets it again.
BOUNCE_H_MIN, BOUNCE_H_MAX, BOUNCE_H_STEP = 15.0, 140.0, 5.0
bounce_height   = 40.0
height_sent_t   = 0.0
hop_times      = deque() # (time, hop count) of the last HOP_RATE_S, for the measured hop rate
HOP_RATE_S     = 4.0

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
    global target_x, target_y, plate_height_deg, bounce_status, bounce_status_t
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

window  = GuiWindow("Ball Tracking", WIDTH, HEIGHT)   # its own process: a big window doesn't slow the tracking

send_packet(PACKET_TYPE_START, b'')
isStarted   = False
show_mask   = False

# ─────────────────────────────────────────────────────────────
# PATTERN VISUALIZER
# ─────────────────────────────────────────────────────────────
PANEL_SIZE   = 170
PANEL_MARGIN = 10
PANEL_STEPS  = 200
MAX_EXTENT   = 70.0 * UNIT_SCALE
# Teensy pattern sizes (main.cpp), same units as the ball position
CIRCLE_R     = 50.0 * PATTERN_SCALE
STAR_R_OUT   = 60.0 * PATTERN_SCALE
STAR_R_IN    = 25.0 * PATTERN_SCALE
FIG8_RX      = 60.0 * PATTERN_SCALE
FIG8_RY      = 30.0 * PATTERN_SCALE

def mm_to_panel_px(x_mm, y_mm):
    half = PANEL_SIZE / 2.0
    px   = int(half + (x_mm / MAX_EXTENT) * (half - 8))
    py   = int(half + (y_mm / MAX_EXTENT) * (half - 8))  # no flip: match Teensy direction
    return (px, py)

def get_pattern_outline(pat):
    pts = []
    if pat == 0:
        pts = [(0.0, 0.0)]
    elif pat == 1:
        omega = (2.0 * math.pi) / 5.0
        for i in range(PANEL_STEPS + 1):
            t = (i / PANEL_STEPS) * 5.0
            pts.append((CIRCLE_R * math.cos(omega * t),
                        CIRCLE_R * math.sin(omega * t)))
    elif pat == 2:
        for i in range(11):
            angle = (math.pi / 2.0) + i * (math.pi / 5.0)
            r     = STAR_R_OUT if (i % 2 == 0) else STAR_R_IN
            pts.append((r * math.cos(angle), r * math.sin(angle)))
    elif pat == 3:
        omega = (2.0 * math.pi) / 6.0
        for i in range(PANEL_STEPS + 1):
            t = (i / PANEL_STEPS) * 6.0
            pts.append((FIG8_RX * math.sin(omega * t),
                        FIG8_RY * math.sin(2.0 * omega * t)))
    return [mm_to_panel_px(p[0], p[1]) for p in pts]

def get_pattern_dot(pat, t):
    if pat == 0:
        return mm_to_panel_px(0.0, 0.0)
    elif pat == 1:
        omega = (2.0 * math.pi) / 5.0
        return mm_to_panel_px(CIRCLE_R * math.cos(omega * t),
                               CIRCLE_R * math.sin(omega * t))
    elif pat == 2:
        period   = 10.0
        mod_t    = math.fmod(t, period)
        seg      = period / 10
        idx      = int(mod_t / seg)
        progress = (mod_t - idx * seg) / seg
        next_idx = (idx + 1) % 10
        def gp(i):
            a = (math.pi / 2.0) + i * (math.pi / 5.0)
            r = STAR_R_OUT if (i % 2 == 0) else STAR_R_IN
            return r * math.cos(a), r * math.sin(a)
        x1, y1 = gp(idx)
        x2, y2 = gp(next_idx)
        return mm_to_panel_px(x1 + (x2 - x1) * progress,
                               y1 + (y2 - y1) * progress)
    elif pat == 3:
        omega = (2.0 * math.pi) / 6.0
        return mm_to_panel_px(FIG8_RX * math.sin(omega * t),
                               FIG8_RY * math.sin(2.0 * omega * t))
    return mm_to_panel_px(0.0, 0.0)

_cached_outline_pat = -1
_cached_outline     = None

def get_cached_outline(pat):
    global _cached_outline, _cached_outline_pat
    if pat != _cached_outline_pat:
        _cached_outline     = get_pattern_outline(pat)
        _cached_outline_pat = pat
    return _cached_outline

def draw_pattern_panel(frame, t_elapsed, ball_x_mm=None, ball_y_mm=None, ball_found=False):
    pw = PANEL_SIZE
    ph = PANEL_SIZE + 28
    px0 = WIDTH  - pw - PANEL_MARGIN
    py0 = HEIGHT - ph - PANEL_MARGIN

    overlay = frame.copy()
    cv2.rectangle(overlay, (px0, py0), (px0 + pw, py0 + ph), (20, 20, 20), -1)
    cv2.addWeighted(overlay, 0.65, frame, 0.35, 0, frame)
    cv2.rectangle(frame, (px0, py0), (px0 + pw, py0 + ph), (80, 80, 80), 1)

    title = current_pattern_text
    (tw, _), _ = cv2.getTextSize(title, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
    cv2.putText(frame, title,
                (px0 + (pw - tw) // 2, py0 + 18),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 255), 1, cv2.LINE_AA)

    draw_top = py0 + 26
    mid_x    = px0 + pw // 2
    mid_y    = draw_top + PANEL_SIZE // 2
    cv2.line(frame, (px0 + 4, mid_y),         (px0 + pw - 4, mid_y),              (50, 50, 50), 1)
    cv2.line(frame, (mid_x, draw_top + 4),    (mid_x, draw_top + PANEL_SIZE - 4), (50, 50, 50), 1)

    def to_frame(p):
        return (p[0] + px0, p[1] + draw_top)

    # --- shape outline ---
    outline = get_cached_outline(current_pattern)
    trail   = [to_frame(p) for p in outline]

    if len(trail) > 1:
        pts_np = np.array(trail, dtype=np.int32).reshape((-1, 1, 2))
        closed = current_pattern in (1, 2)
        cv2.polylines(frame, [pts_np], isClosed=closed,
                      color=(0, 160, 255), thickness=1, lineType=cv2.LINE_AA)

    # --- animated target dot (green) ---
    # the Teensy's actual target (TARGET_POS packets): recomputing it here from the
    # Pi's clock put it out of phase, e.g. on the opposite side of the figure-8
    dot = to_frame(mm_to_panel_px(target_x, target_y))
    if current_pattern == 0:
        cv2.drawMarker(frame, dot, (0, 255, 180), cv2.MARKER_CROSS, 12, 1, cv2.LINE_AA)
    else:
        cv2.circle(frame, dot, 5, (0, 255, 180),  -1, cv2.LINE_AA)
        cv2.circle(frame, dot, 5, (255, 255, 255),  1, cv2.LINE_AA)

    # --- real ball position (yellow dot) ---
    if ball_found and ball_x_mm is not None and ball_y_mm is not None:
        ball_px = to_frame(mm_to_panel_px(ball_x_mm, ball_y_mm))
        # clamp inside panel bounds
        ball_px = (
            max(px0 + 4, min(px0 + pw - 4, ball_px[0])),
            max(draw_top + 4, min(draw_top + PANEL_SIZE - 4, ball_px[1]))
        )
        cv2.circle(frame, ball_px, 5, (0, 220, 255),  -1, cv2.LINE_AA)
        cv2.circle(frame, ball_px, 5, (255, 255, 255),  1, cv2.LINE_AA)

# ─────────────────────────────────────────────────────────────
# BOUNCE PANEL
# ─────────────────────────────────────────────────────────────
BP_W, BP_H = 330, 290
# the height slider's track, in frame pixels
SL_X0, SL_X1 = WIDTH - BP_W - PANEL_MARGIN + 16, WIDTH - PANEL_MARGIN - 16
SL_Y         = HEIGHT - PANEL_MARGIN - 12
slider_drag  = False

def on_mouse(event, x, y, flags, param):
    """Click or drag the bounce panel's height slider."""
    global slider_drag
    if event == cv2.EVENT_LBUTTONDOWN:
        slider_drag = (current_pattern == PATTERN_BOUNCE and SL_X0 - 14 <= x <= SL_X1 + 14 and abs(y - SL_Y) <= 14)
    elif event == cv2.EVENT_LBUTTONUP:
        slider_drag = False
    if slider_drag and event in (cv2.EVENT_LBUTTONDOWN, cv2.EVENT_MOUSEMOVE):
        set_bounce_height(BOUNCE_H_MIN + (x - SL_X0) / (SL_X1 - SL_X0) * (BOUNCE_H_MAX - BOUNCE_H_MIN))

def draw_height_slider(frame, h_now):
    font = cv2.FONT_HERSHEY_SIMPLEX
    def sx(h):
        return int(SL_X0 + (h - BOUNCE_H_MIN) / (BOUNCE_H_MAX - BOUNCE_H_MIN) * (SL_X1 - SL_X0))
    now = f"   now {h_now:.0f} mm" if h_now > 0 else ""
    cv2.putText(frame, f"bounce height {bounce_height:.0f} mm{now}   [ / ] or drag", (SL_X0 - 6, SL_Y - 14),
                font, 0.42, (255, 255, 255), 1, cv2.LINE_AA)
    cv2.line(frame, (SL_X0, SL_Y), (SL_X1, SL_Y), (110, 110, 110), 3, cv2.LINE_AA)
    if h_now > 0:
        cv2.line(frame, (SL_X0, SL_Y), (sx(h_now), SL_Y), (0, 200, 0), 3, cv2.LINE_AA)
    cv2.circle(frame, (sx(bounce_height), SL_Y), 7, (0, 220, 255), -1, cv2.LINE_AA)

STATE_COLOURS = {"BOUNCE": (0, 230, 0), "CENTRE": (0, 220, 255), "CALIBRATE": (0, 220, 255),
                 "RISE": (200, 200, 200), "LOWER": (200, 200, 200), "PARK": (140, 140, 140)}

def hop_rate_text(st):
    """Measured hops a second against the plate's: equal = the ball is locked to
    the rhythm, so it really flies as high as set (the camera reads high in dim light)."""
    if st["state"] != 2 or st["h_now"] <= 0 or len(hop_times) < 2 or hop_times[-1][0] - hop_times[0][0] < 2.0:
        return ""
    rate = (hop_times[-1][1] - hop_times[0][1]) / (hop_times[-1][0] - hop_times[0][0])
    return f"hops/s {rate:.1f} (plate {5.5 * math.sqrt(40.0 / st['h_now']):.1f})"

def draw_bounce_panel(frame, ball_x_mm, ball_y_mm, ball_found):
    px0 = WIDTH - BP_W - PANEL_MARGIN
    py0 = HEIGHT - BP_H - PANEL_MARGIN
    overlay = frame.copy()
    cv2.rectangle(overlay, (px0, py0), (px0 + BP_W, py0 + BP_H), (20, 20, 20), -1)
    cv2.addWeighted(overlay, 0.7, frame, 0.3, 0, frame)
    cv2.rectangle(frame, (px0, py0), (px0 + BP_W, py0 + BP_H), (80, 80, 80), 1)
    font = cv2.FONT_HERSHEY_SIMPLEX

    st = bounce_status
    stale = st is None or time.monotonic() - bounce_status_t > 0.5
    if stale:
        cv2.putText(frame, "BOUNCE: waiting for the Teensy", (px0 + 10, py0 + 24), font, 0.5,
                    (0, 0, 255), 1, cv2.LINE_AA)
        cv2.putText(frame, "(needs the firmware with the BOUNCE pattern)", (px0 + 10, py0 + 46), font, 0.4,
                    (160, 160, 160), 1, cv2.LINE_AA)
        return
    name = BOUNCE_STATES[st["state"]] if st["state"] < len(BOUNCE_STATES) else "?"
    col = STATE_COLOURS.get(name, (255, 255, 255))
    draw_height_slider(frame, st["h_now"])
    cv2.putText(frame, f"BOUNCE  {name}", (px0 + 10, py0 + 24), font, 0.6, col, 2, cv2.LINE_AA)

    # --- top view: the ball against the centre and the stray limit ---
    S = 110
    mx0, my0 = px0 + 10, py0 + 36
    c = (mx0 + S // 2, my0 + S // 2)
    lim = 100.0   # mm at the panel's edge
    k = (S / 2 - 4) / lim
    cv2.rectangle(frame, (mx0, my0), (mx0 + S, my0 + S), (60, 60, 60), 1)
    cv2.circle(frame, c, int(STRAY_MM * k), (0, 0, 160), 1, cv2.LINE_AA)
    cv2.circle(frame, c, int(10 * k), (0, 120, 0), 1, cv2.LINE_AA)
    cv2.drawMarker(frame, c, (0, 255, 180), cv2.MARKER_CROSS, 10, 1, cv2.LINE_AA)
    if ball_found:
        bx = int(c[0] + max(-lim, min(lim, ball_x_mm)) * k)
        by = int(c[1] + max(-lim, min(lim, ball_y_mm)) * k)
        cv2.circle(frame, (bx, by), 5, (0, 220, 255), -1, cv2.LINE_AA)
    # the plate's steering tilt as an arrow (deg, 6 deg at the stray circle)
    tx, ty = st["tilt_x"], st["tilt_y"]
    tip = (int(c[0] + tx / 6.0 * STRAY_MM * k), int(c[1] + ty / 6.0 * STRAY_MM * k))
    if abs(tx) + abs(ty) > 0.05:
        cv2.arrowedLine(frame, c, tip, (255, 120, 0), 1, cv2.LINE_AA, tipLength=0.25)

    # --- numbers ---
    lines = [
        (f"launch {st['launches']}", (220, 220, 220)),
        (f"hops {st['hops']}   best {st['best']}", (0, 255, 0) if st["state"] == 2 else (220, 220, 220)),
        (f"bouncing {st['bounce_s']:.1f} s" if st["state"] == 2 else "", (220, 220, 220)),
        (hop_rate_text(st), (220, 220, 220)),
        (f"measured height {st['apex']:.0f} mm" if st["state"] == 2 and st["apex"] > 0 else "", (220, 220, 220)),
        (f"tilt {tx:+.1f}, {ty:+.1f} deg", (255, 160, 60)),
        (f"height scale {st['z_scale']:.2f}" if st["z_scale"] > 0 else "not calibrated yet", (160, 160, 160)),
    ]
    if st["stop"] and st["state"] != 2:
        lines.append((f"last stop: {BOUNCE_STOPS[st['stop']] if st['stop'] < len(BOUNCE_STOPS) else '?'}",
                      (0, 140, 255)))
    for i, (txt, cl) in enumerate(lines):
        if txt:
            cv2.putText(frame, txt, (mx0 + S + 10, my0 + 12 + i * 17), font, 0.42, cl, 1, cv2.LINE_AA)

    # --- the ball's height over the last TRACE_S seconds ---
    gx0, gy0, gw, gh = px0 + 10, py0 + 156, BP_W - 20, 84
    cv2.rectangle(frame, (gx0, gy0), (gx0 + gw, gy0 + gh), (60, 60, 60), 1)
    hmax = max(100.0, 1.4 * max(bounce_height, st["h_now"]) + 50.0)   # room for the plate's 20 mm and the noise
    def gy(h):
        return int(gy0 + gh - 2 - max(0.0, min(hmax, h)) / hmax * (gh - 4))
    for h in ((20, 40, 60, 80) if hmax <= 110 else range(50, int(hmax), 50)):
        cv2.line(frame, (gx0 + 1, gy(h)), (gx0 + gw - 1, gy(h)), (45, 45, 45), 1)
        cv2.putText(frame, str(h), (gx0 + 3, gy(h) - 2), font, 0.3, (110, 110, 110), 1, cv2.LINE_AA)
    cv2.line(frame, (gx0 + 1, gy(st["plate_mm"])), (gx0 + gw - 1, gy(st["plate_mm"])), (0, 0, 180), 1)
    now = time.monotonic()
    pts = [(int(gx0 + gw - 1 - (now - t) / TRACE_S * (gw - 2)), gy(h)) for t, h in height_trace]
    if len(pts) > 1:
        cv2.polylines(frame, [np.array(pts, np.int32).reshape(-1, 1, 2)], False, (0, 220, 255), 1, cv2.LINE_AA)
    cv2.putText(frame, "ball height, mm (red: plate)", (gx0 + gw - 190, gy0 + 12), font, 0.35,
                (150, 150, 150), 1, cv2.LINE_AA)

# ─────────────────────────────────────────────────────────────
# MAIN LOOP
# ─────────────────────────────────────────────────────────────
try:
    while True:
        receive_packets()
        if current_pattern == PATTERN_BOUNCE:
            sync_bounce_height()

        req       = picam2.capture_request()
        raw_frame = req.make_array("main")
        ts_frame  = req.get_metadata()["SensorTimestamp"] / 1e9   # end of the exposure, monotonic clock
        req.release()
        frame_times.append(ts_frame)
        frame     = cv2.remap(full_frame(picam2, raw_frame), map1, map2, cv2.INTER_LINEAR)

        ball = tracker.update(frame)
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

        # the ball's height above its resting level, for the bounce panel
        if current_pattern == PATTERN_BOUNCE and bounce_status and bounce_status["zc_ref"] > 0:
            tnow = time.monotonic()
            if zc > 0:
                scale = bounce_status["z_scale"] or 1.0
                height_trace.append((tnow, (zc - bounce_status["zc_ref"]) * scale))
            while height_trace and tnow - height_trace[0][0] > TRACE_S:
                height_trace.popleft()

        # GUI
        clean_frame = frame.copy()   # undrawn, for the 'd' snapshot
        cv2.circle(frame, (int(tracker.roi[0]), int(tracker.roi[1])), int(tracker.roi[2]),
                   (0, 200, 255), 1)
        if is_found:
            ring_col = (0, 200, 255) if ball.coasting else (0, 255, 0)
            cv2.circle(frame, (draw_x, draw_y), radius, ring_col, 2)
            cv2.circle(frame, (draw_x, draw_y), 5, (0, 0, 255), -1)

        status = ("PREDICTED" if ball.coasting else "FOUND") if is_found else "LOST"
        col    = (0, 255, 0) if is_found else (0, 0, 255)
        cv2.putText(frame, f"Status: {status}", (20, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, col, 2)
        cv2.putText(frame, f"X: {X_real:.1f} mm",  (20,  60),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        cv2.putText(frame, f"Y: {Y_real:.1f} mm",  (20,  90),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        cv2.putText(frame, f"Z: {Z_depth:.1f} mm", (20, 120),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        if plate_height_deg is not None:
            at_limit = (plate_height_deg <= PLATE_HEIGHT_MIN_DEG + 0.05 or
                        plate_height_deg >= PLATE_HEIGHT_MAX_DEG - 0.05)
            cv2.putText(frame, f"Plate: {plate_height_deg:.1f} deg" + (" (limit)" if at_limit else ""),
                        (20, 250), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (0, 0, 255) if at_limit else (255, 255, 255), 2)
        if len(frame_times) > 10:
            fps_now = (len(frame_times) - 1) / (frame_times[-1] - frame_times[0])
            # (an empty plate makes the detector search all of it every frame: slower)
            cv2.putText(frame, f"{fps_now:.0f} fps", (WIDTH - 110, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                        (255, 255, 255) if fps_now > 0.9 * picam2.fps else (0, 140, 255), 2)
            if picam2.band:
                cv2.putText(frame, f"of {picam2.fps:.0f}, window {picam2.band['w']}x{picam2.band['h']}", (WIDTH - 190, 52),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 200), 1, cv2.LINE_AA)
        cv2.putText(frame, f"Vx: {vx:.1f}", (20, 160),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 255), 2)
        cv2.putText(frame, f"Vy: {vy:.1f}", (20, 190),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 255), 2)
        cv2.putText(frame, f"Vz: {vz:.1f}", (20, 220),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 255), 2)

        # key hints overlay (each line must end before the bounce panel, x = 300)
        hints = [
            "1:CENTER  2:CIRCLE",
            "3:STAR    4:FIG.8",
            "5:CYCLE   6:BOUNCE  [ ]:height",
            f"+/-:camera gain ({camera_gain:.0f})  M:mask",
            "D:snapshot  F:full screen  ESC:quit",
        ]
        for hi, htxt in enumerate(hints):
            cv2.putText(frame, htxt,
                        (20, HEIGHT - 15 - (len(hints) - 1 - hi) * 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (160, 160, 160), 1, cv2.LINE_AA)

        t_elapsed = time.time() - pattern_start_time
        if current_pattern == PATTERN_BOUNCE:
            draw_bounce_panel(frame, X_real, Y_real, bool(is_found))
        else:
            draw_pattern_panel(frame, t_elapsed,
                               ball_x_mm=X_real, ball_y_mm=Y_real,
                               ball_found=bool(is_found))

        window.show(frame)
        if log_file is not None:
            now = time.time()
            log_file.write(f"{now:.3f},{is_found},{X_real:.1f},{Y_real:.1f},{Z_depth:.1f},"
                           f"{vx:.0f},{vy:.0f},{target_x:.1f},{target_y:.1f},{current_pattern},"
                           f"{plate_height_deg if plate_height_deg is not None else float('nan'):.2f}\n")
            if now - last_log_frame >= 2.0:
                last_log_frame = now
                cv2.imwrite(os.path.join(LOG_DIR, "latest.jpg"), frame)
        window.show_mask(tracker.mask if show_mask else None)

        key = window.poll(on_mouse)
        if key == 27:
            break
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
            cv2.imwrite(f"snapshot_{stamp}_frame.png", clean_frame)
            if tracker.mask is not None:
                cv2.imwrite(f"snapshot_{stamp}_mask.png", tracker.mask)
            print(f"Saved snapshot_{stamp}_*.png")
        elif key == ord('1'):
            send_pattern_to_teensy(0)
            current_pattern      = 0
            current_pattern_text = PATTERN_NAMES[0]
            pattern_start_time   = time.time()
        elif key == ord('2'):
            send_pattern_to_teensy(1)
            current_pattern      = 1
            current_pattern_text = PATTERN_NAMES[1]
            pattern_start_time   = time.time()
        elif key == ord('3'):
            send_pattern_to_teensy(2)
            current_pattern      = 2
            current_pattern_text = PATTERN_NAMES[2]
            pattern_start_time   = time.time()
        elif key == ord('4'):
            send_pattern_to_teensy(3)
            current_pattern      = 3
            current_pattern_text = PATTERN_NAMES[3]
            pattern_start_time   = time.time()
        elif key == ord('5'):
            send_pattern_to_teensy(4)
            current_pattern_text = "CYCLE ALL"
        elif key == ord('6'):
            # the ball must be on the plate; the Teensy lowers it, centres the ball,
            # calibrates the height once, then launches and keeps it bouncing
            send_pattern_to_teensy(PATTERN_BOUNCE)
            current_pattern      = PATTERN_BOUNCE
            current_pattern_text = PATTERN_NAMES[PATTERN_BOUNCE]
            pattern_start_time   = time.time()
            height_trace.clear()

except KeyboardInterrupt:
    print("\nStopped.")
finally:
    picam2.stop()
    if 'ser' in locals() and ser.is_open:
        # tell the Teensy the ball is gone, or it keeps acting on the last position
        # (the I term then winds the plate up to its tilt limit)
        for _ in range(3):
            send_packet(PACKET_TYPE_BALL_DATA, struct.pack('<Bffffff', 0, 0, 0, 0, 0, 0, 0))
        ser.flush()
        ser.close()
    if log_file is not None:
        log_file.close()
    window.close()
