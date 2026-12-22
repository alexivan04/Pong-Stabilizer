#!/usr/bin/env python3
"""The tracker's window, in a process of its own.

The tracking loop has 16.7 ms a frame and draws nothing: it leaves each camera
frame in shared memory (GuiWindow.show, a copy) and sends one line of state
(GuiWindow.state). This process paints the dashboard from them (gui_ui.py, Qt)
as often as it can without taking more than half a core, so a big window shows
fewer frames instead of slowing the tracking. Keys, clicks and the bounce
height slider come back over a pipe.

The window can be resized and made full screen (f); both are remembered.

    win = GuiWindow("Ball Tracking", 640, 480, cfg)
    win.show(frame); win.show_mask(mask or None); win.state(dict)
    key = win.poll(on_height); win.close()

Without PyQt5 it falls back to a plain OpenCV window with the camera picture.
"""
import json
import mmap
import os
import select
import subprocess
import sys
import tempfile
import time

import numpy as np

HEADER = 64                      # u32 frame count, u32 mask count, u32 mask shown
SLOTS = 3                        # the writer never touches the slot being read
STATE_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "window_state.json")
NO_KEY = 255
STATS = bool(os.environ.get("GUI_STATS"))   # paint times on stderr
RELAY = ("127.0.0.1", 5005)      # tools/mirror_relay.py, if it runs
MAX_LINE = 4000                  # under PIPE_BUF: a line is written whole or not at all


class _Shared:
    def __init__(self, path, w, h):
        self.f = open(path, "r+b")
        self.mm = mmap.mmap(self.f.fileno(), size(w, h))
        self.head = np.frombuffer(self.mm, np.uint32, 3)
        n = w * h * 3
        self.frames = [np.frombuffer(self.mm, np.uint8, n, HEADER + i * n).reshape(h, w, 3) for i in range(SLOTS)]
        self.masks = [np.frombuffer(self.mm, np.uint8, w * h, HEADER + SLOTS * n + i * w * h).reshape(h, w)
                      for i in range(SLOTS)]


def size(w, h):
    return HEADER + SLOTS * w * h * 4


class GuiWindow:
    """The tracking loop's side; nothing here waits for the screen."""

    def __init__(self, title, w, h, cfg=None):
        fd, self.path = tempfile.mkstemp(prefix="ball_gui_", dir="/dev/shm")
        os.ftruncate(fd, size(w, h))
        os.close(fd)
        self.sh = _Shared(self.path, w, h)
        self.args = [sys.executable, os.path.abspath(__file__), self.path, title, str(w), str(h)]
        self.cfg = cfg or {}
        self.dropped = 0
        self.spawned = 0.0
        self._spawn()

    def _spawn(self):
        """Starts the window process; it ends by itself when this process does (its stdin closes)."""
        self.keys, self.buf, self.closed = [], b"", False
        self.spawned = time.monotonic()
        self.proc = subprocess.Popen(self.args, stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        os.set_blocking(self.proc.stdout.fileno(), False)
        self.proc.stdin.write(("c " + json.dumps(self.cfg) + "\n").encode())
        self.proc.stdin.flush()
        self.fd_in = self.proc.stdin.fileno()
        os.set_blocking(self.fd_in, False)

    def _lost(self):
        """The window process has ended: start another (at most every 5 s)."""
        if not self.closed:
            self.closed = True
            print("the window process has ended; tracking goes on, a new window follows", flush=True)
        if time.monotonic() - self.spawned > 5.0:
            try:
                self.proc.stdin.close()
            except OSError:
                pass
            self.proc.wait()
            self._spawn()

    def _put(self, slots, i, img):
        n = int(self.sh.head[i]) + 1
        np.copyto(slots[n % SLOTS], img)
        self.sh.head[i] = n

    def show(self, frame):
        self._put(self.sh.frames, 0, frame)

    def show_mask(self, mask):
        """mask, or None to hide it"""
        if mask is not None:
            self._put(self.sh.masks, 1, mask)
        self.sh.head[2] = mask is not None

    def state(self, st):
        """This frame's state for the dashboard; dropped if the window is behind."""
        line = ("s " + json.dumps(st, separators=(",", ":")) + "\n").encode()
        if len(line) > MAX_LINE or self.closed:
            return
        try:
            os.write(self.fd_in, line)
        except BlockingIOError:
            self.dropped += 1
        except OSError:
            pass                                     # it has ended: poll() starts another

    def poll(self, on_height=None):
        """Passes height requests on; returns the next key, NO_KEY without one."""
        if self.closed or self.proc.poll() is not None:
            self._lost()
            return NO_KEY
        try:
            data = os.read(self.proc.stdout.fileno(), 65536)
            if not data:
                self._lost()
                return NO_KEY
            self.buf += data
        except BlockingIOError:
            pass
        *lines, self.buf = self.buf.split(b"\n")
        for line in lines:
            p = line.split()
            if len(p) == 2 and p[0] == b"k":
                self.keys.append(int(p[1]))
            elif len(p) == 2 and p[0] == b"h" and on_height:
                on_height(float(p[1]))
        return self.keys.pop(0) if self.keys else NO_KEY

    def close(self):
        try:
            os.set_blocking(self.fd_in, True)
            self.proc.stdin.close()
            self.proc.wait(2)
        except (OSError, subprocess.TimeoutExpired):
            self.proc.kill()
        if os.path.exists(self.path):
            os.unlink(self.path)


# ------------------------------------------------------------ window process --
def _load_state():
    try:
        with open(STATE_FILE) as f:
            s = json.load(f)
        return int(s["w"]), int(s["h"]), bool(s["full"])
    except (OSError, ValueError, KeyError, TypeError):
        return 1280, 800, False


def _save_state(w, h, full):
    try:
        with open(STATE_FILE, "w") as f:
            json.dump({"w": w, "h": h, "full": full}, f)
    except OSError:
        pass


class _Input:
    """The tracker's lines on stdin, without blocking; EOF ends this process."""

    def __init__(self):
        self.buf = b""
        os.set_blocking(0, False)

    def lines(self):
        while True:
            try:
                data = os.read(0, 1 << 16)
            except BlockingIOError:
                break
            if not data:
                os._exit(0)
            self.buf += data
        *lines, self.buf = self.buf.split(b"\n")
        return lines


def _read_config():
    line = b""
    while not line.endswith(b"\n"):
        c = os.read(0, 1)
        if not c:
            os._exit(0)
        line += c
    return json.loads(line[2:]) if line.startswith(b"c ") else {}


def _main_qt(sh, title, send, cfg):
    from PyQt5 import QtCore, QtWidgets
    import gui_ui
    app = QtWidgets.QApplication([sys.argv[0]])
    app.setApplicationName("OctoBouncer")
    dash = gui_ui.Dashboard(send, cfg, title)
    ww, wh, full = _load_state()
    scr = app.primaryScreen().availableGeometry()
    k = min(1.0, 0.95 * scr.width() / ww, 0.92 * scr.height() / wh)   # it may be a smaller display now
    dash.resize(max(640, int(ww * k)), max(400, int(wh * k)))
    state = {"full": full, "changed": 0.0}

    def toggle_full():
        state["full"] = not state["full"]
        dash.showFullScreen() if state["full"] else dash.showNormal()
        _save_state(ww, wh, state["full"])

    dash.toggle_full = toggle_full
    dash.showFullScreen() if full else dash.show()
    inp = _Input()
    seen = [0]
    free_at = [0.0]
    import socket
    relay = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)   # a copy for tools/mirror_relay.py
    relay.setblocking(False)
    stats, stats_t = [], [time.monotonic()]

    def tick():
        nonlocal ww, wh
        for line in inp.lines():
            if line.startswith(b"s "):
                try:
                    relay.sendto(line, RELAY)
                except OSError:
                    pass                      # no relay running
                try:
                    dash.feed(json.loads(line[2:]))
                except ValueError:
                    pass
        now = time.monotonic()
        n = int(sh.head[0])
        if n != seen[0] and now >= free_at[0]:
            seen[0] = n
            frame = sh.frames[n % SLOTS].copy()
            mask = sh.masks[int(sh.head[1]) % SLOTS].copy() if sh.head[2] else None
            dash.set_frame(frame, mask)
            dash.repaint()
            end = time.monotonic()
            free_at[0] = end + (end - now)    # at most half of one core
            if STATS:
                stats.append(end - now)
                if len(stats) == 120:
                    stats.sort()
                    print(f"window: median paint {stats[60] * 1000:.1f} ms, worst {stats[-1] * 1000:.1f} ms,"
                          f" {120 / (end - stats_t[0]):.0f} paints/s", file=sys.stderr, flush=True)
                    stats.clear()
                    stats_t[0] = end
        if not state["full"] and dash.isVisible() and (dash.width(), dash.height()) != (ww, wh):
            ww, wh = dash.width(), dash.height()
            state["changed"] = now
        elif state["changed"] and now - state["changed"] > 1.0:       # done dragging
            state["changed"] = 0.0
            _save_state(ww, wh, state["full"])

    timer = QtCore.QTimer()
    timer.timeout.connect(tick)
    timer.start(3)
    app.exec_()


def _main_cv(sh, title, send):
    """No Qt: the camera picture alone, keys still work."""
    import cv2
    cv2.namedWindow(title, cv2.WINDOW_AUTOSIZE)
    inp = _Input()
    seen = 0
    while True:
        inp.lines()
        n = int(sh.head[0])
        if n != seen:
            seen = n
            cv2.imshow(title, sh.frames[n % SLOTS])
        key = cv2.waitKey(5)
        if key >= 0:
            send("k", key & 0xFF)


def _main():
    import signal
    signal.signal(signal.SIGINT, signal.SIG_IGN)     # Ctrl-C: the tracker closes us
    try:
        os.nice(5)                                   # the tracking loop goes first
    except OSError:
        pass
    path, title, w, h = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
    sh = _Shared(path, w, h)                         # the tracker removes it when it ends
    out = os.fdopen(os.dup(1), "w", buffering=1)
    os.dup2(2, 1)                                    # nothing else may write into the pipe

    def send(*v):
        try:
            print(*v, file=out)
        except BrokenPipeError:
            os._exit(0)

    cfg = _read_config()
    while int(sh.head[0]) == 0:                      # the first frame
        if select.select([0], [], [], 0.02)[0] and not os.read(0, 1 << 16):
            return
    try:
        import PyQt5  # noqa: F401
    except ImportError:
        _main_cv(sh, title, send)
        return
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    _main_qt(sh, title, send, cfg)


if __name__ == "__main__":
    try:
        _main()
    finally:
        os._exit(0)                                  # Qt can hang on a normal exit
