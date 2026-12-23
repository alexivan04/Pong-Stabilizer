#!/usr/bin/env python3
"""The tracker's dashboard: a Qt window drawn at the screen's own resolution.

The tracking loop draws nothing. Each frame it leaves the camera picture in
shared memory and sends one line of state (gui_window.GuiWindow.state); this
module paints the picture, its overlays, the side panels and the charts from
those. Clicks and keys go back to the tracker as lines on stdout:

    k <code>     a key (or a pattern button, as its key)
    h <mm>       the bounce height slider

Everything is laid out on a 720-unit-high canvas scaled to the window, so text
and lines stay sharp at any size and the layout is the same on every screen.
"""
import math
import time
from collections import deque

import cv2
import numpy as np
from PyQt5 import QtGui, QtWidgets
from PyQt5.QtCore import QPointF, QRectF, Qt

# ------------------------------------------------------------------ palette --
# dark chart palette (dataviz reference instance, dark steps)
PAGE, CARD, CARD_HI, EDGE, GRID = "#0b0b0b", "#191919", "#232323", "#2a2a2a", "#303030"
INK, INK2, INK3 = "#efefef", "#9c9c9c", "#6a6a6a"
BALL, TARGET, PLATE, TILT, ACCENT = "#f2a600", "#00b894", "#9887ef", "#e76624", "#338ced"
GOOD, WARN, SERIOUS, CRIT = "#0aac23", "#fbb315", "#f18a59", "#dc3c3d"

BOUNCE = 7
PATTERN_KEYS = [  # (key, label, pattern, icon)
    ("1", "Center", 0, "center"), ("2", "Circle", 1, "circle"), ("3", "Star", 2, "star"),
    ("4", "Figure 8", 3, "fig8"), ("5", "Cycle", None, "cycle"), ("6", "Bounce", BOUNCE, "bounce"),
]
CONTROLLERS = [("PID", "proportional-integral-derivative"), ("LQR", "linear-quadratic state feedback"),
               ("MPC", "model-predictive, sees the path ahead")]
CONTROLLER_KEY = 0x1000   # + index: the tracker's code for "this controller" (4_gui_track_w_mode.py)
BOUNCE_STATES = ["RISE", "CENTRE", "BOUNCE", "LOWER", "PARK", "CALIBRATE"]
STATE_INFO = {  # name: (colour, what it is doing)
    "RISE": (INK2, "lifting the plate"),
    "CENTRE": (WARN, "centring the ball, then the launch"),
    "CALIBRATE": (WARN, "measuring the camera's height scale"),
    "BOUNCE": (GOOD, "keeping the ball bouncing"),
    "LOWER": (INK2, "bringing the plate down"),
    "PARK": (INK3, "parked: put the ball on the plate"),
}
BOUNCE_STOPS = ["", "ball came to rest", "ball lost", "ball strayed", "pattern change", "30 min restart"]

POS_S, HEIGHT_S, TRAIL_S, PATH_S = 8.0, 4.0, 0.5, 2.5   # history lengths, s
BASE_H, MIN_W = 720.0, 1040.0                           # the canvas


def C(hex_, alpha=None):
    c = QtGui.QColor(hex_)
    if alpha is not None:
        c.setAlphaF(alpha)
    return c


def pick_family():
    have = set(QtGui.QFontDatabase().families())
    for f in ("Inter", "Cantarell", "Noto Sans", "DejaVu Sans", "Liberation Sans"):
        if f in have:
            return f
    return QtGui.QFont().family()


def poly_from(xy):
    """A QPolygonF from an (n, 2) array, without a Python loop."""
    n = len(xy)
    poly = QtGui.QPolygonF(n)
    ptr = poly.data()
    ptr.setsize(n * 16)
    np.frombuffer(ptr, np.float64).reshape(n, 2)[:] = xy
    return poly


def runs(xy):
    """The rows of xy between NaN rows (a gap breaks the line)."""
    bad = np.isnan(xy).any(axis=1)
    if not bad.any():
        return [xy] if len(xy) > 1 else []
    idx = np.flatnonzero(np.diff(np.r_[0, (~bad).astype(np.int8), 0]))
    return [xy[a:b] for a, b in zip(idx[::2], idx[1::2]) if b - a > 1]


# -------------------------------------------------------------- the figures --
def pattern_outline(pat, cfg):
    """Each pattern's path in mm (main.cpp's sizes)."""
    s = cfg.get("pattern_scale", 1.0)
    if pat == 1:
        return [(50 * s * math.cos(a), 50 * s * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 121)]
    if pat == 2:
        return [((60 if i % 2 == 0 else 25) * s * math.cos(math.pi / 2 + i * math.pi / 5),
                 (60 if i % 2 == 0 else 25) * s * math.sin(math.pi / 2 + i * math.pi / 5)) for i in range(11)]
    if pat == 3:
        return [(60 * s * math.sin(a), 30 * s * math.sin(2 * a)) for a in np.linspace(0, 2 * math.pi, 161)]
    return []


def icon_path(kind, c, r):
    """A small line icon for a pattern button, centred at c, size r."""
    p = QtGui.QPainterPath()
    if kind == "center":
        p.addEllipse(c, r * 0.55, r * 0.55)
        p.moveTo(c.x() - r, c.y()); p.lineTo(c.x() - r * 0.3, c.y())
        p.moveTo(c.x() + r * 0.3, c.y()); p.lineTo(c.x() + r, c.y())
        p.moveTo(c.x(), c.y() - r); p.lineTo(c.x(), c.y() - r * 0.3)
        p.moveTo(c.x(), c.y() + r * 0.3); p.lineTo(c.x(), c.y() + r)
    elif kind == "circle":
        p.addEllipse(c, r * 0.85, r * 0.85)
    elif kind == "star":
        for i in range(11):
            a = -math.pi / 2 + i * math.pi / 5
            rr = r * (0.95 if i % 2 == 0 else 0.42)
            q = QPointF(c.x() + rr * math.cos(a), c.y() + rr * math.sin(a))
            p.moveTo(q) if i == 0 else p.lineTo(q)
    elif kind == "fig8":
        for i, a in enumerate(np.linspace(0, 2 * math.pi, 49)):
            q = QPointF(c.x() + r * math.sin(a), c.y() + r * 0.5 * math.sin(2 * a))
            p.moveTo(q) if i == 0 else p.lineTo(q)
    elif kind == "cycle":
        p.arcMoveTo(QRectF(c.x() - r * 0.8, c.y() - r * 0.8, r * 1.6, r * 1.6), 60)
        p.arcTo(QRectF(c.x() - r * 0.8, c.y() - r * 0.8, r * 1.6, r * 1.6), 60, 280)
        e = p.currentPosition()
        p.moveTo(e.x() - r * 0.45, e.y() - r * 0.05); p.lineTo(e); p.lineTo(e.x() + r * 0.05, e.y() - r * 0.5)
    elif kind == "bounce":
        p.moveTo(c.x() - r, c.y() + r * 0.8); p.lineTo(c.x() + r, c.y() + r * 0.8)
        p.addEllipse(QPointF(c.x(), c.y() - r * 0.45), r * 0.32, r * 0.32)
        p.moveTo(c.x() - r * 0.7, c.y() + r * 0.55)
        p.quadTo(c.x() - r * 0.55, c.y() - r * 0.2, c.x() - r * 0.38, c.y() - r * 0.3)
    return p


# --------------------------------------------------------------- dashboard --
class Dashboard(QtWidgets.QWidget):
    def __init__(self, send, cfg, title="Ball Tracking"):
        super().__init__()
        self.send, self.cfg = send, cfg
        self.setWindowTitle(title)
        self.setMouseTracking(True)
        self.setAttribute(Qt.WA_OpaquePaintEvent)
        self.family = pick_family()
        self.fonts = {}
        self.st = {}
        self.frame = self.mask = None
        self.trail = deque()      # (t, u, v): the ball on the picture
        self.path = deque()       # (t, x, y): the ball on the top views
        self.pos = deque()        # (t, x, y, target x, target y)
        self.heights = deque()    # (t, ball height or None, plate mm, set mm)
        self.launches = deque(maxlen=16)   # hops of each finished launch
        self.last_bs = None
        self.hits = []            # (QRectF in canvas units, action)
        self.slider = None        # (x0, x1, y) of the height slider's track
        self.drag_h = None        # the height being dragged to (shown before the tracker echoes it)
        self.drag_until = 0.0
        self.dragging = False
        self.hover = None
        self.paint_s = 0.0
        self.toggle_full = None   # set by the window glue
        self.still = False        # painting the static layer
        self.bg = self.bg_key = None
        self.err_t = -1e9
        self._layout()

    # ---- state in ----
    def feed(self, st):
        """One frame's state from the tracker (every frame, drawn or not)."""
        self.st = st
        t = st.get("t", time.monotonic())
        if st.get("found"):
            self.trail.append((t, st["u"], st["v"]))
            self.path.append((t, st["x"], st["y"]))
        tg = st.get("tgt") or (0.0, 0.0)
        nan = float("nan")
        self.pos.append((t, st.get("x", 0.0) if st.get("found") else nan,
                         st.get("y", 0.0) if st.get("found") else nan, tg[0], tg[1]))
        bs = st.get("bs")
        if bs and self.last_bs and bs["launches"] != self.last_bs["launches"] and self.last_bs["hops"] > 0:
            self.launches.append(self.last_bs["hops"])
        if bs:
            self.last_bs = bs
        if st.get("pat") == BOUNCE and st.get("bs"):
            hz = st.get("hz")
            self.heights.append((t, nan if hz is None else hz, st["bs"]["plate_mm"], st.get("bh", 0.0)))
        else:
            self.heights.clear()
        for q, keep in ((self.trail, TRAIL_S), (self.path, PATH_S), (self.pos, POS_S), (self.heights, HEIGHT_S)):
            while q and t - q[0][0] > keep:
                q.popleft()
        if self.drag_h is not None and not self.dragging and (
                abs(st.get("bh", -1) - self.drag_h) < 0.1 or time.monotonic() > self.drag_until):
            self.drag_h = None

    def set_frame(self, frame, mask=None):
        self.frame, self.mask = frame, mask

    # ---- geometry ----
    def _layout(self):
        w, h = max(1, self.width()), max(1, self.height())
        self.k = h / BASE_H
        self.LW, self.LH = w / self.k, BASE_H
        if self.LW < MIN_W:
            self.k = w / MIN_W
            self.LW, self.LH = MIN_W, h / self.k

    def resizeEvent(self, e):
        self._layout()
        super().resizeEvent(e)

    def to_canvas(self, p):
        return QPointF(p.x() / self.k, p.y() / self.k)

    def font(self, px, weight=QtGui.QFont.Normal, spacing=0.0):
        key = (px, weight, spacing)
        f = self.fonts.get(key)
        if f is None:
            f = QtGui.QFont(self.family)
            f.setPixelSize(max(1, int(round(px))))
            f.setWeight(weight)
            if spacing:
                f.setLetterSpacing(QtGui.QFont.AbsoluteSpacing, spacing)
            f.setHintingPreference(QtGui.QFont.PreferNoHinting)
            self.fonts[key] = f
        return f

    # ---- painting helpers ----
    # The page is painted in two layers. The static one (cards, titles, buttons,
    # grids, axis labels) is drawn into an image only when something in it
    # changes (static_key); each frame copies it and paints the live parts over
    # it. The same functions draw both: self.still is True in the static pass.
    def text(self, p, x, y, s, px=13, col=INK, weight=QtGui.QFont.Normal, align=Qt.AlignLeft, spacing=0.0,
             still=False):
        """Text with its baseline at y; align Left/Right/HCenter about x. Returns its width.
        still: part of the static layer (else a live value)."""
        f = self.font(px, weight, spacing)
        wdt = QtGui.QFontMetricsF(f).horizontalAdvance(s)
        if still != self.still:
            return wdt
        p.setFont(f)
        p.setPen(C(col))
        if align & Qt.AlignRight:
            x -= wdt
        elif align & Qt.AlignHCenter:
            x -= wdt / 2
        p.drawText(QPointF(x, y), s)
        return wdt

    def card(self, p, r, title=None, right=None):
        if not self.still:
            return
        p.setPen(QtGui.QPen(C(EDGE), 1))
        p.setBrush(C(CARD))
        p.drawRoundedRect(r, 12, 12)
        if title:
            self.text(p, r.x() + 16, r.y() + 26, title.upper(), 11, INK2, QtGui.QFont.DemiBold, spacing=1.2,
                      still=True)
        if right:
            self.text(p, r.right() - 16, r.y() + 26, right, 11, INK3, align=Qt.AlignRight, still=True)

    def pill(self, p, x, y, label, dot, filled=False, align_right=False, px=12):
        """A status chip (live): a coloured dot (the meaning) and a label in text ink."""
        f = self.font(px, QtGui.QFont.DemiBold)
        wdt = QtGui.QFontMetricsF(f).horizontalAdvance(label) + 34
        if align_right:
            x -= wdt
        if self.still:
            return wdt
        r = QRectF(x, y, wdt, 26)
        p.setPen(QtGui.QPen(C(dot, 0.55) if filled else C(EDGE), 1))
        p.setBrush(C(dot, 0.16) if filled else C(CARD_HI))
        p.drawRoundedRect(r, 13, 13)
        p.setPen(Qt.NoPen)
        p.setBrush(C(dot))
        p.drawEllipse(QPointF(x + 14, y + 13), 4.5, 4.5)
        self.text(p, x + 25, y + 17.5, label, px, INK, QtGui.QFont.DemiBold)
        return wdt

    def hmax(self):
        """The height chart's top, mm: room for the set height, the plate and the noise,
        and for what the camera reads (high in dim light), in 50 mm steps."""
        bs = self.st.get("bs") or {}
        top = max(100.0, 1.4 * max(self.st.get("bh", 40.0), bs.get("h_now", 0)) + 50.0)
        if self.heights:
            v = np.array([q[1] for q in self.heights], np.float64)
            v = v[~np.isnan(v)]
            if len(v) > 10:
                top = max(top, 1.1 * np.percentile(v, 98))
        return 50.0 * math.ceil(top / 50.0)

    def static_key(self):
        st = self.st
        bounce = st.get("pat") == BOUNCE
        return (self.width(), self.height(), st.get("pat"), st.get("cycle"), st.get("pat_name"), self.hover,
                st.get("win"), st.get("plate_deg") is None, bounce and st.get("bs") is None, st.get("estop"),
                st.get("ctrl"),
                bounce and self.hmax())

    # ---- the page ----
    def paintEvent(self, e):
        t0 = time.perf_counter()
        key = self.static_key()
        if key != self.bg_key or self.bg is None:
            self.bg_key = key
            self.bg = QtGui.QImage(self.size(), QtGui.QImage.Format_RGB32)
            self.bg.fill(C(PAGE))
            p = QtGui.QPainter(self.bg)
            self.hits = []
            self.still = True
            self.safe_page(p)
            p.end()
        p = QtGui.QPainter(self)
        p.drawImage(0, 0, self.bg)
        self.still = False
        self.safe_page(p)
        p.end()
        self.paint_s = time.perf_counter() - t0

    def safe_page(self, p):
        """A drawing bug costs a frame (and a line in the log), not the window."""
        try:
            self.page(p)
        except Exception:
            now = time.monotonic()
            if now - self.err_t > 10:
                self.err_t = now
                import traceback
                traceback.print_exc()

    def page(self, p):
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        p.setRenderHint(QtGui.QPainter.TextAntialiasing)
        p.scale(self.k, self.k)
        st = self.st
        bounce = st.get("pat") == BOUNCE
        M, G, SIDE, TOP, FOOT = 16.0, 12.0, 404.0, 60.0, 26.0
        bottom = self.LH - FOOT
        side = QRectF(self.LW - M - SIDE, TOP, SIDE, bottom - TOP)
        main_w = side.x() - G - M
        chart_h = 204.0
        cam = QRectF(M, TOP, main_w, bottom - TOP - chart_h - G)
        chart = QRectF(M, cam.bottom() + G, main_w, chart_h)

        self.draw_top_bar(p, M)
        self.draw_camera(p, cam)
        self.draw_alerts(p, cam)
        y = side.y()
        y = self.draw_patterns(p, QRectF(side.x(), y, SIDE, 128 if st.get("ctrl") is None else 172)) + G
        if bounce:
            bs = st.get("bs")
            if bs is None:
                self.draw_height_chart(p, chart)
                self.card(p, QRectF(side.x(), y, SIDE, side.bottom() - y), "Bounce")
                self.text(p, side.x() + 16, y + 64, "Waiting for the Teensy", 20, INK, QtGui.QFont.DemiBold,
                          still=True)
                self.text(p, side.x() + 16, y + 90, "It needs the firmware with the BOUNCE pattern.", 13, INK2,
                          still=True)
            else:
                ctrl_h, room = 140.0, side.bottom() - y
                if room - 186 - ctrl_h - 2 * G >= 200:     # a tall window: the top view under them
                    y = self.draw_bounce_status(p, QRectF(side.x(), y, SIDE, 186), bs) + G
                    y = self.draw_height_control(p, QRectF(side.x(), y, SIDE, ctrl_h), bs) + G
                    self.draw_bounce_view(p, QRectF(side.x(), y, SIDE, side.bottom() - y), bs)
                    self.draw_height_chart(p, chart)
                else:                                      # beside the height chart
                    y = self.draw_bounce_status(p, QRectF(side.x(), y, SIDE, room - ctrl_h - G), bs) + G
                    self.draw_height_control(p, QRectF(side.x(), y, SIDE, ctrl_h), bs)
                    vw = chart.height() + 24
                    self.draw_height_chart(p, chart.adjusted(0, 0, -vw - G, 0))
                    self.draw_bounce_view(p, QRectF(chart.right() - vw, chart.y(), vw, chart.height()), bs)
        else:
            self.draw_position_chart(p, chart)
            ball_h = 112.0
            plate_h = 86.0 if st.get("plate_deg") is not None else -G   # (this firmware may not report it)
            view = QRectF(side.x(), y, SIDE, side.bottom() - y - ball_h - plate_h - 2 * G)
            self.draw_path_view(p, view)
            y = view.bottom() + G
            self.draw_ball_card(p, QRectF(side.x(), y, SIDE, ball_h))
            if st.get("plate_deg") is not None:
                self.draw_plate_card(p, QRectF(side.x(), y + ball_h + G, SIDE, plate_h))

        hints = ("Space  emergency stop    1–6  pattern    C  controller    [ ]  bounce height    + −  camera gain"
                 "    M  mask    D  snapshot    F  full screen    Esc  quit")
        self.text(p, M + 2, self.LH - 9, hints, 11.5, INK3, still=True)

    # ---- top bar ----
    def draw_top_bar(self, p, M):
        st = self.st
        y = 34
        w = self.text(p, M + 2, y, "OctoBouncer", 21, INK, QtGui.QFont.Bold, still=True)
        name = st.get("pat_name", "").title()
        if st.get("cycle"):
            name = "Cycle · " + name
        w += 18 + self.text(p, M + w + 18, y, name, 21, INK2, still=True)
        self.draw_stop_button(p, QRectF(M + w + 24, 10, 152, 32))
        x = self.LW - M
        gain = st.get("gain")
        if gain is not None:
            x -= self.pill(p, x, 13, f"gain {gain:.0f}", INK3, align_right=True) + 8
        win = st.get("win")
        if win:   # the camera's window on the sensor
            x -= self.pill(p, x, 13, win.replace("x", " × "), INK3, align_right=True) + 8
        if self.still:
            return
        fps, cam_fps = st.get("fps"), st.get("cam_fps")
        if fps:
            ok = fps > 0.9 * (cam_fps or fps)
            label = f"{fps:.0f} fps" + (f"  of {cam_fps:.0f}" if cam_fps and not ok else "")
            x -= self.pill(p, x, 13, label, GOOD if ok else SERIOUS, align_right=True) + 8
        if st.get("estop"):
            lab, col = "STOPPED", CRIT
        elif st.get("found"):
            lab, col = ("PREDICTED", WARN) if st.get("coast") else ("TRACKING", GOOD)
        else:
            lab, col = "NO BALL", CRIT
        self.pill(p, x, 13, lab, col, filled=True, align_right=True)

    # ---- emergency stop ----
    def draw_stop_button(self, p, b):
        """STOP (Space): detection off, the plate held level; RESUME while stopped. Static."""
        if not self.still:
            return
        on = bool(self.st.get("estop"))
        hov = self.hover == ("k", " ")
        col = GOOD if on else CRIT
        p.setPen(QtGui.QPen(C(col), 1.4))
        p.setBrush(C(col, (0.30 if hov else 0.18) if on else (1.0 if hov else 0.85)))
        p.drawRoundedRect(b, 9, 9)
        c = QPointF(b.x() + 20, b.center().y())
        p.setPen(Qt.NoPen)
        p.setBrush(C(INK))
        if on:     # a play triangle
            p.drawPolygon(QtGui.QPolygonF([c + QPointF(-5, -6.5), c + QPointF(7, 0), c + QPointF(-5, 6.5)]))
        else:      # a stop square
            p.drawRoundedRect(QRectF(c.x() - 6, c.y() - 6, 12, 12), 2, 2)
        self.text(p, b.x() + 36, b.center().y() + 5, "RESUME" if on else "STOP", 14, INK, QtGui.QFont.Bold,
                  spacing=0.8, still=True)
        self.text(p, b.right() - 10, b.center().y() + 4.5, "Space", 10.5, INK if not on else INK2,
                  align=Qt.AlignRight, still=True)
        self.hits.append((b, ("k", " ")))

    def draw_alerts(self, p, r):
        """Live, over the camera: the e-stop banner, and a false ball the Teensy refused."""
        if self.still:
            return
        st = self.st
        ago = st.get("false_ago")
        if ago is not None and ago < 5 and not st.get("estop"):
            self.pill(p, r.x() + 14, r.y() + 14, "Ignored a false ball: it didn't roll when the plate leaned",
                      WARN, filled=True)
        if not st.get("estop"):
            return
        b = QRectF(r.center().x() - 230, r.center().y() - 52, 460, 104)
        p.setPen(QtGui.QPen(C(CRIT, 0.8), 1.4))
        p.setBrush(C("#140707", 0.92))
        p.drawRoundedRect(b, 14, 14)
        p.setPen(Qt.NoPen)
        p.setBrush(C(CRIT))
        p.drawRoundedRect(QRectF(b.x() + 24, b.y() + 26, 22, 22), 4, 4)
        self.text(p, b.x() + 60, b.y() + 45, "EMERGENCY STOP", 22, INK, QtGui.QFont.Bold, spacing=1.0)
        self.text(p, b.x() + 24, b.y() + 76, "Detection is off and the plate is held level.", 13.5, INK2)
        self.text(p, b.x() + 24, b.y() + 94, "Space or RESUME carries on.", 13.5, INK2)

    # ---- camera ----
    def draw_camera(self, p, r):
        st = self.st
        if self.still:
            p.setPen(Qt.NoPen)
            p.setBrush(C("#050505"))
            p.drawRoundedRect(r, 14, 14)
            return
        if self.frame is None:
            self.text(p, r.center().x(), r.center().y(), "waiting for the camera", 15, INK3, align=Qt.AlignHCenter)
            return
        fh, fw = self.frame.shape[:2]
        vx, vy, vw, vh = st.get("view") or (0, 0, fw, fh)
        inner = r.adjusted(4, 4, -4, -4)        # clear of the card's round corners
        s = min(inner.width() / vw, inner.height() / vh)
        dst = QRectF(r.center().x() - vw * s / 2, r.center().y() - vh * s / 2, vw * s, vh * s)
        # scaled in device pixels with OpenCV (fast), then drawn 1:1
        k = self.k
        dw, dh = max(1, int(round(dst.width() * k))), max(1, int(round(dst.height() * k)))
        crop = self.frame[vy:vy + vh, vx:vx + vw]
        if self.mask is not None:
            m = self.mask[vy:vy + vh, vx:vx + vw] > 0
            crop = crop.copy()
            crop[m] = (crop[m] * 0.35 + np.array([240, 200, 40]) * 0.65).astype(np.uint8)
        img = cv2.resize(crop, (dw, dh), interpolation=cv2.INTER_LINEAR if s * k > 1 else cv2.INTER_AREA)
        roi = st.get("roi")     # the detector's search circle
        qi = QtGui.QImage(img.data, dw, dh, img.strides[0], QtGui.QImage.Format_BGR888)
        p.save()
        p.resetTransform()
        p.drawImage(QPointF(round(dst.x() * k), round(dst.y() * k)), qi)
        p.restore()

        def at(u, v):
            return QPointF(dst.x() + (u - vx) * s, dst.y() + (v - vy) * s)

        def at_np(u, v):
            return np.stack([dst.x() + (u - vx) * s, dst.y() + (v - vy) * s], 1)

        if roi:
            pen = QtGui.QPen(C(INK, 0.35), 1, Qt.DashLine)
            pen.setCosmetic(True)
            p.setPen(pen)
            p.setBrush(Qt.NoBrush)
            p.drawEllipse(at(roi[0], roi[1]), roi[2] * s, roi[2] * s)
        # the trail: the last half second, fading
        now = st.get("t", 0.0)
        pts = list(self.trail)
        if len(pts) > 1:
            a = np.array(pts, np.float64)
            self.faded(p, at_np(a[:, 1], a[:, 2]), now - a[:, 0], TRAIL_S, BALL, 3.0)
        if st.get("found"):
            c = at(st["u"], st["v"])
            rad = max(4.0, st["r"] * s)
            col = WARN if st.get("coast") else BALL
            p.setBrush(Qt.NoBrush)
            p.setPen(QtGui.QPen(C(col, 0.25), 8))
            p.drawEllipse(c, rad + 4, rad + 4)
            p.setPen(QtGui.QPen(C(col), 2.2, Qt.DashLine if st.get("coast") else Qt.SolidLine))
            p.drawEllipse(c, rad + 4, rad + 4)
            # where it is heading: the picture's motion over the last 80 ms, 0.25 s ahead
            old = [q for q in pts if now - q[0] <= 0.08]
            if len(old) >= 2 and old[-1][0] > old[0][0]:
                dt = old[-1][0] - old[0][0]
                du, dv = (old[-1][1] - old[0][1]) / dt * 0.25, (old[-1][2] - old[0][2]) / dt * 0.25
                L = math.hypot(du, dv) * s
                if L > rad + 10:
                    ux, uy = du * s / L, dv * s / L
                    L = min(L, 160.0)
                    a0 = QPointF(c.x() + ux * (rad + 8), c.y() + uy * (rad + 8))
                    a1 = QPointF(c.x() + ux * (rad + 8 + L), c.y() + uy * (rad + 8 + L))
                    p.setPen(QtGui.QPen(C(INK, 0.9), 2, Qt.SolidLine, Qt.RoundCap))
                    p.drawLine(a0, a1)
                    head = QtGui.QPolygonF([a1, QPointF(a1.x() - ux * 10 - uy * 6, a1.y() - uy * 10 + ux * 6),
                                            QPointF(a1.x() - ux * 10 + uy * 6, a1.y() - uy * 10 - ux * 6)])
                    p.setPen(Qt.NoPen)
                    p.setBrush(C(INK, 0.9))
                    p.drawPolygon(head)
        if self.mask is not None:
            self.pill(p, r.x() + 12, r.y() + 12, "MASK", "#28c8f0", filled=True)

    # ---- pattern buttons (static: they change with the pattern and the hover) ----
    def draw_patterns(self, p, r):
        if not self.still:
            return r.bottom()
        self.card(p, r)
        st = self.st
        cols, gap = 3, 8
        bw = (r.width() - 24 - gap * (cols - 1)) / cols
        bh = (128 - 24 - gap) / 2
        for i, (key, label, pat, icon) in enumerate(PATTERN_KEYS):
            x = r.x() + 12 + (i % cols) * (bw + gap)
            y = r.y() + 12 + (i // cols) * (bh + gap)
            b = QRectF(x, y, bw, bh)
            active = bool(st.get("cycle")) if pat is None else (st.get("pat") == pat and not st.get("cycle"))
            hov = self.hover == ("k", key)
            p.setPen(QtGui.QPen(C(ACCENT) if active else C(EDGE), 1.2))
            p.setBrush(C(ACCENT, 0.22) if active else C(CARD_HI if hov else "#1d1d1d"))
            p.drawRoundedRect(b, 9, 9)
            p.setBrush(Qt.NoBrush)
            p.setPen(QtGui.QPen(C(INK if active else INK2), 1.6, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
            p.drawPath(icon_path(icon, QPointF(x + 22, y + bh / 2), 9))
            self.text(p, x + 40, y + bh / 2 + 5, label, 13.5, INK if active else INK2,
                      QtGui.QFont.DemiBold if active else QtGui.QFont.Normal, still=True)
            self.text(p, b.right() - 10, y + bh / 2 + 4.5, key, 11, INK3, align=Qt.AlignRight, still=True)
            self.hits.append((b, ("k", key)))
        if st.get("ctrl") is not None:
            self.draw_controllers(p, QRectF(r.x() + 12, r.y() + 12 + 2 * (bh + gap), r.width() - 24, 34))
        return r.bottom()

    def draw_controllers(self, p, r):
        """The balancing controller (static): a segmented control, c cycles."""
        st = self.st
        bounce = st.get("pat") == BOUNCE
        # (BOUNCE always balances with the PID, whichever is chosen)
        self.text(p, r.x() + 2, r.y() + 22, "Bounce: PID" if bounce and st.get("ctrl") else "Controller", 12.5,
                  INK2, still=True)
        x0, seg_w = r.x() + 92, (r.width() - 92) / len(CONTROLLERS)
        for i, (name, _) in enumerate(CONTROLLERS):
            b = QRectF(x0 + i * seg_w, r.y(), seg_w - 4, r.height())
            active = st.get("ctrl") == i
            hov = self.hover == ("k", chr(CONTROLLER_KEY + i))
            p.setPen(QtGui.QPen(C(ACCENT) if active else C(EDGE), 1.2))
            p.setBrush(C(ACCENT, 0.22) if active else C(CARD_HI if hov else "#1d1d1d"))
            p.drawRoundedRect(b, 8, 8)
            self.text(p, b.center().x(), b.center().y() + 5, name, 13, INK if active else INK2,
                      QtGui.QFont.DemiBold if active else QtGui.QFont.Normal, align=Qt.AlignHCenter, still=True)
            self.hits.append((b, ("k", chr(CONTROLLER_KEY + i))))

    # ---- normal mode: top view ----
    def draw_path_view(self, p, r):
        st = self.st
        self.card(p, r, "Top view", None)
        size = min(r.width() - 32, r.height() - 48)
        box = QRectF(r.center().x() - size / 2, r.y() + 38 + (r.height() - 48 - size) / 2, size, size)
        ext = 70.0 * self.cfg.get("unit_scale", 1.4)
        c = box.center()
        k = (size / 2 - 6) / ext

        def at_np(x, y):
            return np.stack([c.x() + np.clip(x, -ext, ext) * k, c.y() + np.clip(y, -ext, ext) * k], 1)

        def at(x, y):
            q = at_np(np.array([x]), np.array([y]))[0]
            return QPointF(q[0], q[1])

        if self.still:
            self.legend(p, r.right() - 16, r.y() + 26, [("Ball", BALL), ("Target", TARGET)])
            p.setPen(QtGui.QPen(C(GRID), 1))
            p.setBrush(Qt.NoBrush)
            for f in (0.33, 0.66, 1.0):
                p.drawEllipse(c, size / 2 * f - 2, size / 2 * f - 2)
            p.drawLine(QPointF(box.x(), c.y()), QPointF(box.right(), c.y()))
            p.drawLine(QPointF(c.x(), box.y()), QPointF(c.x(), box.bottom()))
            pts = pattern_outline(st.get("pat", 0), self.cfg)
            if pts:
                a = np.array(pts)
                self.line(p, at_np(a[:, 0], a[:, 1]), TARGET, 2.0, 0.55)
            self.text(p, box.right(), box.bottom() + 2, f"{ext:.0f} mm", 10.5, INK3, align=Qt.AlignRight,
                      still=True)
            return
        self.trail_path(p, self.path, at_np, st.get("t", 0.0), PATH_S)
        tg = st.get("tgt") or (0.0, 0.0)
        self.dot(p, at(*tg), TARGET, 6)
        if st.get("found"):
            self.dot(p, at(st["x"], st["y"]), BALL, 7)

    def trail_path(self, p, q, at, now, keep):
        """The ball's recent path on a top view (at: mm -> canvas, numpy arrays)."""
        a = np.array(q, np.float64).reshape(-1, 3)
        if len(a) < 2:
            return
        xy = at(a[:, 1], a[:, 2])
        xy[1:][np.diff(a[:, 0]) > 0.15] = np.nan      # a gap where it was lost
        self.faded(p, xy, now - a[:, 0], keep, BALL, 2.0)

    def dot(self, p, c, col, rad):
        p.setPen(QtGui.QPen(C(CARD), 2))   # surface ring where marks overlap
        p.setBrush(C(col))
        p.drawEllipse(c, rad, rad)

    def legend(self, p, x, y, items, dashed=()):
        """Static: dot (or dash) and name per series, right-aligned at x."""
        for label, col in reversed(items):
            x -= self.text(p, x, y, label, 11.5, INK2, align=Qt.AlignRight, still=True) + 8
            if label in dashed:
                p.setPen(QtGui.QPen(C(col), 2, Qt.DashLine))
                p.drawLine(QPointF(x - 14, y - 4), QPointF(x, y - 4))
                x -= 30
            else:
                p.setPen(Qt.NoPen)
                p.setBrush(C(col))
                p.drawEllipse(QPointF(x - 4, y - 4), 4, 4)
                x -= 22

    # ---- normal mode: numbers ----
    def draw_ball_card(self, p, r):
        st = self.st
        self.card(p, r, "Ball")
        found = st.get("found")
        self.text(p, r.right() - 16, r.y() + 26, "mm" if found else "not seen", 11, INK3, align=Qt.AlignRight)
        cw = (r.width() - 32) / 3
        for i, (lab, key) in enumerate((("X", "x"), ("Y", "y"), ("Z", "z"))):
            x = r.x() + 16 + i * cw
            self.text(p, x, r.y() + 52, lab, 11, INK3, QtGui.QFont.DemiBold, still=True)
            v = st.get(key, 0.0)
            self.text(p, x, r.y() + 80, f"{v:+.1f}" if key != "z" else f"{v:.0f}", 26,
                      INK if found else INK3, QtGui.QFont.DemiBold)
        sp = math.hypot(st.get("vx", 0.0), st.get("vy", 0.0))
        self.text(p, r.x() + 16, r.bottom() - 12, f"speed {sp:.0f} mm/s", 12, INK2)
        self.text(p, r.right() - 16, r.bottom() - 12,
                  f"vx {st.get('vx', 0):+.0f}   vy {st.get('vy', 0):+.0f}   vz {st.get('vz', 0):+.0f}",
                  12, INK3, align=Qt.AlignRight)

    def draw_plate_card(self, p, r):
        st = self.st
        lo, hi = self.cfg.get("plate_deg", (17.0, 40.0))
        d = st.get("plate_deg")
        self.card(p, r, "Plate height")
        if d is None:
            self.text(p, r.x() + 16, r.y() + 60, "not reported by this firmware", 13, INK3, still=True)
            return
        bar = QRectF(r.x() + 16, r.y() + 50, r.width() - 32, 8)
        if self.still:
            p.setPen(Qt.NoPen)
            p.setBrush(C(GRID))
            p.drawRoundedRect(bar, 4, 4)
            self.text(p, bar.x(), bar.bottom() + 18, f"{lo:.0f}°", 11, INK3, still=True)
            self.text(p, bar.right(), bar.bottom() + 18, f"{hi:.0f}°", 11, INK3, align=Qt.AlignRight, still=True)
            return
        at_limit = d <= lo + 0.05 or d >= hi - 0.05
        self.text(p, r.right() - 16, r.y() + 28, f"{d:.1f}°", 20, INK, QtGui.QFont.DemiBold, align=Qt.AlignRight)
        f = max(0.0, min(1.0, (d - lo) / (hi - lo)))
        p.setPen(Qt.NoPen)
        p.setBrush(C(SERIOUS if at_limit else ACCENT))
        p.drawRoundedRect(QRectF(bar.x(), bar.y(), max(8.0, bar.width() * f), bar.height()), 4, 4)
        if at_limit:
            self.text(p, bar.center().x(), bar.bottom() + 18, "▲ at its limit", 11.5, INK, QtGui.QFont.DemiBold,
                      align=Qt.AlignHCenter)

    # ---- charts ----
    def chart_frame(self, p, r, lo, hi, ticks, unit, span):
        """Static: grid, y labels and the time axis. Returns the plot's rectangle."""
        plot = QRectF(r.x() + 48, r.y() + 44, r.width() - 64, r.height() - 72)
        if not self.still:
            return plot
        for v in ticks:
            y = plot.bottom() - (v - lo) / (hi - lo) * plot.height()
            p.setPen(QtGui.QPen(C(GRID), 1))
            p.drawLine(QPointF(plot.x(), y), QPointF(plot.right(), y))
            self.text(p, plot.x() - 8, y + 4, f"{v:g}", 10.5, INK3, align=Qt.AlignRight, still=True)
        for s in range(int(span) + 1):
            if s % (2 if span > 5 else 1):
                continue
            x = plot.right() - s / span * plot.width()
            self.text(p, x, plot.bottom() + 18, "now" if s == 0 else f"−{s} s", 10.5, INK3,
                      align=Qt.AlignHCenter if s else Qt.AlignRight, still=True)
        return plot

    def line(self, p, xy, col, width=2.0, alpha=1.0):
        """A polyline of an (n, 2) array (NaN rows break it), width in screen pixels.

        Wide anti-aliased strokes are slow in Qt's software painter (3 ms for a
        240-point line); 1-pixel ones are 30 times faster, so a wide line is a few
        1-pixel lines side by side."""
        pen = QtGui.QPen(C(col, alpha), 1)
        pen.setCosmetic(True)
        p.setPen(pen)
        p.setBrush(Qt.NoBrush)
        o = 0.8 / self.k
        offs = ((0, 0),) if width <= 1.2 else ((0, 0), (o, 0), (0, o)) if width <= 2.4 else \
            ((0, 0), (o, 0), (0, o), (-o, 0), (0, -o))
        for run in runs(np.asarray(xy, np.float64)):
            for dx, dy in offs:
                p.drawPolyline(poly_from(run + (dx, dy)))

    def series(self, plot, lo, hi, span, t, v):
        """Chart points for times t and values v (NaN: no value)."""
        now = self.st.get("t", 0.0)
        v = np.clip(v, lo, hi)
        return np.stack([plot.right() - (now - t) / span * plot.width(),
                         plot.bottom() - (v - lo) / (hi - lo) * plot.height()], 1)

    def faded(self, p, xy, ages, keep, col, width):
        """A trail that fades with age: a few alpha steps, one polyline each."""
        if len(xy) < 2:
            return
        steps = 5
        b = np.minimum(steps - 1, (ages / keep * steps).astype(int))
        for i in range(steps):
            sel = np.flatnonzero((b[1:] == i) | (b[:-1] == i))
            if len(sel) == 0:
                continue
            seg = np.full((len(xy), 2), np.nan)
            seg[sel] = xy[sel]
            seg[sel + 1] = xy[sel + 1]
            self.line(p, seg, col, width, 0.8 * (1 - i / steps))

    def draw_position_chart(self, p, r):
        self.card(p, r, "Position against the target, mm", f"last {POS_S:.0f} s")
        if self.still:
            self.legend(p, r.right() - 110, r.y() + 26, [("Ball", BALL), ("Target", TARGET)])
        half = (r.width() - 12) / 2
        ext = 70.0 * self.cfg.get("unit_scale", 1.4)
        lim = 25 * math.ceil(ext / 25)
        a = np.array(self.pos, np.float64).reshape(-1, 5)
        for i, axis in enumerate(("X", "Y")):
            sub = QRectF(r.x() + i * (half + 12), r.y(), half, r.height())
            plot = self.chart_frame(p, sub, -lim, lim, (-lim, -lim / 2, 0, lim / 2, lim), "mm", POS_S)
            self.text(p, plot.x() + 6, plot.y() + 14, axis, 13, INK, QtGui.QFont.DemiBold, still=True)
            if len(a) and not self.still:
                self.line(p, self.series(plot, -lim, lim, POS_S, a[:, 0], a[:, 3 + i]), TARGET)
                self.line(p, self.series(plot, -lim, lim, POS_S, a[:, 0], a[:, 1 + i]), BALL)

    def draw_height_chart(self, p, r):
        bs = self.st.get("bs")
        narrow = r.width() < 560
        self.card(p, r, "Height, mm" if narrow else "Ball height, mm", None if narrow else f"last {HEIGHT_S:.0f} s")
        if self.still:
            items = [("Ball", BALL), ("Plate", PLATE), ("Set", INK2)]
            if narrow:
                self.legend(p, r.right() - 16, r.y() + 26, items, dashed=("Set",))
            else:
                self.legend(p, r.right() - 110, r.y() + 26, items, dashed=("Set",))
        if not bs:
            return
        hmax = self.hmax()
        step = 20 if hmax <= 100 else 50 if hmax <= 300 else 100
        plot = self.chart_frame(p, r, 0, hmax, range(0, int(hmax) + 1, step), "mm", HEIGHT_S)
        a = np.array(self.heights, np.float64).reshape(-1, 4)
        if len(a) and not self.still:
            # the set height, above the plate's mean level (its rhythm swings about it)
            y = self.series(plot, 0, hmax, HEIGHT_S, a[-1:, 0], a[-1:, 3] + a[:, 2].mean())[0, 1]
            p.setPen(QtGui.QPen(C(INK2), 1.5, Qt.DashLine))
            p.drawLine(QPointF(plot.x(), y), QPointF(plot.right(), y))
            self.text(p, plot.right() - 4, y - 6, f"set {a[-1, 3]:.0f}", 11, INK2, align=Qt.AlignRight)
            self.line(p, self.series(plot, 0, hmax, HEIGHT_S, a[:, 0], a[:, 2]), PLATE)
            self.line(p, self.series(plot, 0, hmax, HEIGHT_S, a[:, 0], a[:, 1]), BALL)

    # ---- bounce panels ----
    def draw_bounce_status(self, p, r, bs):
        self.card(p, r)
        hy = r.y() + 117
        hist = QRectF(r.x() + 16, hy + 52, r.width() - 32, r.bottom() - 52 - (hy + 52))
        if hist.height() >= 60:
            self.draw_launches(p, hist, bs)
        self.text(p, r.x() + 18, hy + 21, "hops this launch", 12, INK3, still=True)
        cols = ("best", "time", "launch")
        for i, lab in enumerate(cols):
            self.text(p, r.x() + 196 + i * 68, hy - 25, lab, 11, INK3, QtGui.QFont.DemiBold, still=True)
        if self.still:
            return r.bottom()
        name = BOUNCE_STATES[bs["state"]] if bs["state"] < len(BOUNCE_STATES) else "?"
        col, what = STATE_INFO.get(name, (INK2, ""))
        self.pill(p, r.x() + 14, r.y() + 14, name, col, filled=True)
        self.text(p, r.x() + 16, r.y() + 60, what, 13, INK2)
        bouncing = bs["state"] == 2
        self.text(p, r.x() + 16, hy, f"{bs['hops']}", 52, INK if bouncing else INK2, QtGui.QFont.Bold)
        vals = (f"{bs['best']}", f"{bs['bounce_s']:.1f} s" if bouncing else "–", f"{bs['launches']}")
        for i, val in enumerate(vals):
            self.text(p, r.x() + 196 + i * 68, hy - 1, val, 18, INK, QtGui.QFont.DemiBold)
        # locked to the plate's rhythm: the real sign it flies as high as set
        rate = self.st.get("rate")
        y = r.bottom() - 24
        if bouncing and rate:
            locked = abs(rate[0] - rate[1]) <= 0.12 * rate[1]
            self.pill(p, r.x() + 14, y - 13, "LOCKED TO THE PLATE" if locked else "NOT LOCKED",
                      GOOD if locked else WARN, filled=True, px=11)
            self.text(p, r.right() - 16, y + 4, f"{rate[0]:.1f} hops/s · plate {rate[1]:.1f}", 12, INK2,
                      align=Qt.AlignRight)
        elif bs["stop"] and not bouncing:
            stop = BOUNCE_STOPS[bs["stop"]] if bs["stop"] < len(BOUNCE_STOPS) else "?"
            self.pill(p, r.x() + 14, y - 13, f"LAST STOP: {stop.upper()}", SERIOUS, filled=True, px=11)
        return r.bottom()

    def draw_launches(self, p, r, bs):
        """Hops of the recent launches, the one under way last (lighter)."""
        self.text(p, r.x(), r.y() + 10, "RECENT LAUNCHES, HOPS", 10.5, INK3, QtGui.QFont.DemiBold, spacing=1.0,
                  still=True)
        if self.still:
            return
        vals = list(self.launches) + ([bs["hops"]] if bs["state"] == 2 else [])
        plot = QRectF(r.x(), r.y() + 28, r.width(), r.height() - 46)
        if not vals:
            self.text(p, plot.x(), plot.center().y(), "none yet", 12, INK3)
            return
        top = max(1, max(vals))
        n = self.launches.maxlen + 1
        bw = plot.width() / n
        p.setPen(QtGui.QPen(C(GRID), 1))
        p.drawLine(QPointF(plot.x(), plot.bottom()), QPointF(plot.right(), plot.bottom()))
        p.setPen(Qt.NoPen)
        live = bs["state"] == 2
        for i, v in enumerate(vals):
            h = max(2.0, v / top * plot.height())
            x = plot.x() + i * bw
            p.setBrush(C(ACCENT, 0.45 if live and i == len(vals) - 1 else 1.0))
            p.drawRoundedRect(QRectF(x + 1, plot.bottom() - h, bw - 3, h), 3, 3)
        # selective labels: the longest and the latest
        ib = int(np.argmax(vals))
        for i in sorted({ib, len(vals) - 1}):
            x = plot.x() + i * bw + bw / 2
            self.text(p, x, plot.bottom() + 16, f"{vals[i]}", 11, INK2 if i != ib else INK, align=Qt.AlignHCenter)

    def draw_height_control(self, p, r, bs):
        lo, hi, step = self.cfg.get("bounce_h", (15.0, 140.0, 5.0))
        self.card(p, r, "Bounce height")
        x0, x1, y = r.x() + 22, r.right() - 22, r.y() + 106
        self.slider = (x0, x1, y, lo, hi, step)

        def sx(h):
            return x0 + (max(lo, min(hi, h)) - lo) / (hi - lo) * (x1 - x0)

        if self.still:
            for i, (key, sym) in enumerate((("[", "−"), ("]", "+"))):
                b = QRectF(r.right() - 16 - 40 * (2 - i) - 6 * (1 - i), r.y() + 40, 40, 36)
                hov = self.hover == ("k", key)
                p.setPen(QtGui.QPen(C(EDGE), 1))
                p.setBrush(C(CARD_HI if not hov else "#2c2c2c"))
                p.drawRoundedRect(b, 8, 8)
                self.text(p, b.center().x(), b.center().y() + 7, sym, 20, INK, align=Qt.AlignHCenter, still=True)
                self.hits.append((b, ("k", key)))
            p.setPen(Qt.NoPen)
            p.setBrush(C(GRID))
            p.drawRoundedRect(QRectF(x0, y - 3, x1 - x0, 6), 3, 3)
            for t in (lo, 50, 100, hi):
                self.text(p, sx(t), y + 26, f"{t:.0f}", 10.5, INK3, align=Qt.AlignHCenter, still=True)
            self.hits.append((QRectF(x0 - 14, y - 16, x1 - x0 + 28, 32), ("slider",)))
            return r.bottom()
        want = self.drag_h if self.drag_h is not None else self.st.get("bh", 40.0)
        now = bs.get("h_now", 0.0)
        wv = self.text(p, r.x() + 16, r.y() + 70, f"{want:.0f}", 34, INK, QtGui.QFont.Bold)
        self.text(p, r.x() + 22 + wv, r.y() + 70, "mm", 14, INK2)
        if now > 0 and abs(now - want) > 0.5:
            self.text(p, r.x() + 70 + wv, r.y() + 70, f"gliding · now {now:.0f}", 12, INK2)
        if now > 0:
            p.setPen(Qt.NoPen)
            p.setBrush(C(ACCENT))
            p.drawRoundedRect(QRectF(x0, y - 3, sx(now) - x0, 6), 3, 3)
        p.setPen(QtGui.QPen(C(CARD), 3))
        p.setBrush(C(INK))
        p.drawEllipse(QPointF(sx(want), y), 10 if self.dragging else 9, 10 if self.dragging else 9)
        apex, z = bs.get("apex", 0), bs.get("z_scale", 0)
        note = f"height scale {z:.2f}" if z > 0 else "not calibrated yet"
        if bs["state"] == 2 and apex > 0:
            note = f"camera reads {apex:.0f} mm (rough) · scale {z:.2f}"
        self.text(p, r.right() - 16, r.y() + 26, note, 11, INK3, align=Qt.AlignRight)
        return r.bottom()

    def draw_bounce_view(self, p, r, bs):
        st = self.st
        self.card(p, r, "Top view")
        size = min(r.width() - 32, r.height() - 46)
        box = QRectF(r.center().x() - size / 2, r.y() + 36, size, size)
        c = box.center()
        lim = 100.0
        stray = self.cfg.get("stray_mm", 85.0)
        k = (size / 2 - 4) / lim

        def at_np(x, y):
            return np.stack([c.x() + np.clip(x, -lim, lim) * k, c.y() + np.clip(y, -lim, lim) * k], 1)

        def at(x, y):
            q = at_np(np.array([x]), np.array([y]))[0]
            return QPointF(q[0], q[1])

        if self.still:
            self.legend(p, r.right() - 16, r.y() + 26, [("Ball", BALL), ("Tilt", TILT)])
            p.setBrush(Qt.NoBrush)
            p.setPen(QtGui.QPen(C(GRID), 1))
            p.drawLine(QPointF(box.x(), c.y()), QPointF(box.right(), c.y()))
            p.drawLine(QPointF(c.x(), box.y()), QPointF(c.x(), box.bottom()))
            p.drawEllipse(c, 10 * k, 10 * k)
            pen = QtGui.QPen(C(CRIT, 0.8), 1.4, Qt.DashLine)
            p.setPen(pen)
            p.drawEllipse(c, stray * k, stray * k)
            self.text(p, c.x() + stray * k * 0.71 + 4, c.y() - stray * k * 0.71 - 2, "stray limit", 10.5, INK3,
                      still=True)
            return
        tx, ty = bs.get("tilt_x", 0.0), bs.get("tilt_y", 0.0)
        if abs(tx) + abs(ty) > 0.05:
            tip = at(tx / 6.0 * stray, ty / 6.0 * stray)
            p.setPen(QtGui.QPen(C(TILT), 2.5, Qt.SolidLine, Qt.RoundCap))
            p.drawLine(c, tip)
            ang = math.atan2(tip.y() - c.y(), tip.x() - c.x())
            p.setPen(Qt.NoPen)
            p.setBrush(C(TILT))
            p.drawPolygon(QtGui.QPolygonF([
                tip, QPointF(tip.x() - 10 * math.cos(ang - 0.45), tip.y() - 10 * math.sin(ang - 0.45)),
                QPointF(tip.x() - 10 * math.cos(ang + 0.45), tip.y() - 10 * math.sin(ang + 0.45))]))
        self.trail_path(p, self.path, at_np, st.get("t", 0.0), PATH_S)
        if st.get("found"):
            self.dot(p, at(st["x"], st["y"]), BALL, 7)
        self.text(p, r.x() + 16, r.bottom() - 14, f"tilt {tx:+.1f}°, {ty:+.1f}°", 12, INK2)

    # ---- input ----
    def hit(self, pos):
        q = self.to_canvas(pos)
        for rect, act in reversed(self.hits):
            if rect.contains(q):
                return act, q
        return None, q

    def slide_to(self, q):
        x0, x1, _, lo, hi, step = self.slider
        h = lo + (q.x() - x0) / (x1 - x0) * (hi - lo)
        h = min(hi, max(lo, step * round(h / step)))
        if h != self.drag_h:
            self.drag_h = h
            self.send("h", f"{h:g}")
        self.drag_until = time.monotonic() + 1.5

    def mousePressEvent(self, e):
        if e.button() != Qt.LeftButton:
            return
        act, q = self.hit(e.pos())
        if act and act[0] == "k":
            self.send("k", ord(act[1]))
        elif act and act[0] == "slider" and self.slider:
            self.dragging = True
            self.slide_to(q)
        self.update()

    def mouseMoveEvent(self, e):
        act, q = self.hit(e.pos())
        if self.dragging and self.slider:
            self.slide_to(q)
        hov = act if act and act[0] == "k" else None
        if hov != self.hover:
            self.hover = hov
            self.setCursor(Qt.PointingHandCursor if act else Qt.ArrowCursor)
        elif act and act[0] == "slider":
            self.setCursor(Qt.PointingHandCursor)

    def mouseReleaseEvent(self, e):
        self.dragging = False

    def keyPressEvent(self, e):
        if e.key() == Qt.Key_Escape:
            self.send("k", 27)
        elif e.text().lower() == "f" and self.toggle_full:
            self.toggle_full()
        elif len(e.text()) == 1:
            self.send("k", ord(e.text()))

    def closeEvent(self, e):
        e.ignore()                # Esc quits the tracker; the window stays with it
