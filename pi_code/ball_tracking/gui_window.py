#!/usr/bin/env python3
"""The tracker's window, in a process of its own.

Drawing an enlarged picture takes 10-20 ms a frame on the Pi, most of the 16.7 ms
the tracking loop has. The loop instead leaves each finished frame in shared
memory (GuiWindow.show, a copy) and this process shows the newest one, scaled to
the window, as fast as it can. Keys and mouse events come back over a pipe.

The window can be resized and made full screen (f); both are remembered.

    win = GuiWindow("Ball Tracking", 640, 480)
    win.show(frame); win.show_mask(mask or None); key = win.poll(on_mouse); win.close()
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

    def __init__(self, title, w, h):
        fd, self.path = tempfile.mkstemp(prefix="ball_gui_", dir="/dev/shm")
        os.ftruncate(fd, size(w, h))
        os.close(fd)
        self.sh = _Shared(self.path, w, h)
        self.keys, self.buf, self.closed = [], b"", False
        # it ends by itself when this process does (its stdin closes)
        self.proc = subprocess.Popen([sys.executable, os.path.abspath(__file__), self.path, title, str(w), str(h)],
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        os.set_blocking(self.proc.stdout.fileno(), False)

    def _put(self, slots, i, img):
        n = int(self.sh.head[i]) + 1
        np.copyto(slots[n % SLOTS], img)
        self.sh.head[i] = n

    def show(self, frame):
        self._put(self.sh.frames, 0, frame)

    def show_mask(self, mask):
        """mask, or None to hide the mask window"""
        if mask is not None:
            self._put(self.sh.masks, 1, mask)
        self.sh.head[2] = mask is not None

    def poll(self, on_mouse=None):
        """Passes the mouse events on; returns the next key, NO_KEY without one."""
        try:
            data = os.read(self.proc.stdout.fileno(), 65536)
            if not data and not self.closed:
                self.closed = True
                print("the window process has ended; tracking goes on without it", flush=True)
            self.buf += data
        except BlockingIOError:
            pass
        *lines, self.buf = self.buf.split(b"\n")
        for line in lines:
            p = line.split()
            if len(p) == 2 and p[0] == b"k":
                self.keys.append(int(p[1]))
            elif len(p) == 5 and p[0] == b"m" and on_mouse:
                on_mouse(*(int(v) for v in p[1:]), None)
        return self.keys.pop(0) if self.keys else NO_KEY

    def close(self):
        try:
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
        return 1280, 960, False


def _main():
    import signal
    import cv2
    signal.signal(signal.SIGINT, signal.SIG_IGN)     # Ctrl-C: the tracker closes us
    try:
        os.nice(5)                                   # the tracking loop goes first
    except OSError:
        pass
    path, title, w, h = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
    sh = _Shared(path, w, h)
    os.unlink(path)                                  # both have it open: gone when both end
    out = os.fdopen(os.dup(1), "w", buffering=1)
    os.dup2(2, 1)                                    # nothing else may write into the pipe
    try:
        from PyQt5 import QtCore, QtWidgets
    except ImportError:
        QtWidgets = None                             # fixed size then

    def send(*v):
        try:
            print(*v, file=out)
        except BrokenPipeError:
            os._exit(0)

    ww, wh, full = _load_state()
    top = None

    def open_window():
        nonlocal top
        cv2.namedWindow(title, cv2.WINDOW_AUTOSIZE if QtWidgets is None else
                        cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO | cv2.WINDOW_GUI_NORMAL)
        cv2.imshow(title, sh.frames[int(sh.head[0]) % SLOTS])
        cv2.waitKey(1)
        cv2.setMouseCallback(title, lambda e, x, y, fl, p: send("m", e, x, y, fl))
        if QtWidgets is None:
            return
        for t in QtWidgets.QApplication.instance().topLevelWidgets():
            views = t.findChildren(QtWidgets.QGraphicsView)
            if t.windowTitle() == title and views:
                top = t
                # OpenCV centres the picture at its own size: let it fill the window
                t.layout().setAlignment(views[0], QtCore.Qt.Alignment())
        scr = QtWidgets.QApplication.primaryScreen().availableGeometry()
        k = min(1.0, 0.92 * scr.width() / ww, 0.88 * scr.height() / wh)   # it may be a smaller display now
        cv2.resizeWindow(title, max(160, int(ww * k)), max(120, int(wh * k)))
        if full:
            cv2.setWindowProperty(title, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)

    def save_state():
        if top is None:
            return
        try:
            with open(STATE_FILE, "w") as f:
                json.dump({"w": ww, "h": wh, "full": full}, f)
        except OSError:
            pass

    while int(sh.head[0]) == 0:                      # the first frame
        if select.select([0], [], [], 0.02)[0]:
            return
    open_window()
    seen = seen_mask = 0
    mask_on = False
    free_at = changed_at = 0.0
    while not select.select([0], [], [], 0)[0]:      # the tracker closes the pipe (or ends)
        now = time.monotonic()
        n = int(sh.head[0])
        if n != seen and now >= free_at:
            seen = n
            cv2.imshow(title, sh.frames[n % SLOTS])
            if sh.head[2] and int(sh.head[1]) != seen_mask:
                seen_mask = int(sh.head[1])
                cv2.imshow("Mask", sh.masks[seen_mask % SLOTS])
                mask_on = True
            elif mask_on and not sh.head[2]:
                cv2.destroyWindow("Mask")
                mask_on = False
            key = cv2.waitKey(1)
            # at most half of one core: a big window shows fewer frames instead
            end = time.monotonic()
            free_at = end + (end - now)
        else:
            key = cv2.waitKey(2)
        if key >= 0:
            key &= 0xFF
            if key == ord("f") and QtWidgets is not None:
                full = not full
                cv2.setWindowProperty(title, cv2.WND_PROP_FULLSCREEN,
                                      cv2.WINDOW_FULLSCREEN if full else cv2.WINDOW_NORMAL)
                save_state()
            else:
                send("k", key)
        if top is not None:
            if not full and top.isVisible() and (top.width(), top.height()) != (ww, wh):
                ww, wh = top.width(), top.height()
                changed_at = time.monotonic()
            elif changed_at and time.monotonic() - changed_at > 1.0:   # done dragging
                changed_at = 0.0
                save_state()
            if not top.isVisible():                  # closed with its X: back again, Esc quits
                cv2.destroyWindow(title)
                open_window()


if __name__ == "__main__":
    try:
        _main()
    finally:
        os._exit(0)                                  # Qt can hang on a normal exit
