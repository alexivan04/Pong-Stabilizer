"""
fake_rig.py - a simulated rig that talks like tools/mirror_relay.py, to test mirror.py.

    python fake_rig.py [--port 5006] [--bounce-at 20] [--seconds 120]
    python mirror.py --pi 127.0.0.1 --port 5006          # (in another terminal)

The full twin (firmware, camera emulation, the tracker's code) runs in real
time. It sends what the Pi's relay sends (the step pulses the firmware writes
to USB, each camera frame's state as the GUI makes it) and also the true plate
and ball poses ("T" lines), so mirror.py shows its error against the truth.
It starts in CENTER and switches to BOUNCE after --bounce-at s.
"""
import argparse
import json
import math
import socket
import struct
import time

import numpy as np

from twin import Twin, UartLink

STATUS_FIELDS = ("state", "stop", "launches", "hops", "best", "bounce_s", "apex",
                 "tilt_x", "tilt_y", "zc_ref", "z_scale", "plate_mm", "h_want", "h_now")


class Rx:
    """The Teensy's UART packets, as the GUI parses them."""

    def __init__(self):
        self.buf = b""
        self.bs = None
        self.pat = 0

    def feed(self, data):
        self.buf += data
        while True:
            i = self.buf.find(b"\xaa")
            if i < 0 or len(self.buf) < i + 3:
                self.buf = self.buf[i:] if i >= 0 else b""
                return
            n = self.buf[i + 2]
            if len(self.buf) < i + 5 + n:
                self.buf = self.buf[i:]
                return
            typ, pay = self.buf[i + 1], self.buf[i + 3:i + 3 + n]
            self.buf = self.buf[i + 5 + n:]
            if typ == 6 and n == 44:
                self.bs = dict(zip(STATUS_FIELDS, struct.unpack("<BBHHHfffffffff", pay)))
            elif typ == 4 and n >= 1:
                self.pat = pay[0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=5006)
    ap.add_argument("--bounce-at", type=float, default=20.0)
    ap.add_argument("--seconds", type=float, default=120.0)
    a = ap.parse_args()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", a.port))
    sock.setblocking(False)
    subs = set()

    def out(data):
        for s in subs:
            try:
                sock.sendto(data, s)
            except OSError:
                pass

    tw = Twin()
    lnk = UartLink(tw)
    tw.fw.usb_capture(True)
    rx = Rx()
    tw.place_ball(0, 0)
    lnk.send(3, b"")
    usb = b""
    p, cam = tw.p, tw.cam
    wall0 = time.monotonic()
    bounced = False
    last_truth = 0.0
    print(f"fake rig on 127.0.0.1:{a.port}: run  python mirror.py --pi 127.0.0.1 --port {a.port}")
    while tw.d.time < a.seconds:
        while True:
            try:
                data, addr = sock.recvfrom(4096)
                if data.strip() == b"hello" and addr not in subs:
                    subs.add(addr)
                    print("mirror subscribed")
            except BlockingIOError:
                break
        if not bounced and tw.d.time > a.bounce_at:
            lnk.send(4, struct.pack("<B", 7))
            bounced = True
            print(f"{tw.d.time:.0f} s: BOUNCE")
        for _ in range(int(0.01 / tw.dt)):
            for t_send, ts, b in tw.step():
                lnk.ball(b, t_send, ts)
                hz = None
                bs = rx.bs
                if b.found and b.r > p["radius_bias_px"] + 1 and bs and bs["zc_ref"] > 0 and rx.pat == 7:
                    dd = math.hypot(b.u - cam.cx, b.v - cam.cy)
                    zc = cam.fx * p["ball_radius_mm"] * math.sqrt(1 + (dd / cam.fx) ** 2) / (b.r - p["radius_bias_px"])
                    hz = (zc - bs["zc_ref"]) * (bs["z_scale"] or 1.0)
                st = {"t": wall0 + ts, "found": int(b.found), "x": float(b.x), "y": float(b.y), "z": float(b.z),
                      "vx": float(b.vx), "vy": float(b.vy),
                      "pat": rx.pat, "pat_name": "BOUNCE" if rx.pat == 7 else "CENTER", "bs": bs, "hz": hz}
                out(b"s " + json.dumps(st).encode())
            rx.feed(tw.fw.read())
        usb += tw.fw.usb_read()
        *lines, usb = usb.split(b"\n")
        now = time.monotonic()
        for line in lines:
            if line.startswith(b"A "):
                out(b"A %.4f %s" % (now, line[2:]))
        if tw.d.time - last_truth >= 0.01:
            last_truth = tw.d.time
            d = tw.d
            pc = d.site("plate_centre").xpos
            n = d.body("plate").xmat.reshape(3, 3)[:, 2]
            bp = d.xpos[tw.bid]
            v = np.r_[pc, n, bp]
            out(("T %.4f " % (wall0 + d.time) + " ".join(f"{x:.6f}" for x in v)).encode())
        # real time: the sim runs ahead otherwise
        lead = (wall0 + tw.d.time) - time.monotonic()
        if lead > 0:
            time.sleep(lead)
    print("done")


if __name__ == "__main__":
    main()
