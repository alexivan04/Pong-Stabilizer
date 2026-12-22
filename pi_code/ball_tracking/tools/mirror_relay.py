#!/usr/bin/env python3
"""Relays the live rig to the digital twin's mirror (digital_twin/mirror.py).

Runs next to the tracker, touching neither it nor the Teensy's UART:

  - the tracker's window process sends each frame's state here (UDP, localhost)
  - the Teensy's USB port carries the arms' step pulses, "A <ms> <M0..M3>" every
    5 ms (uartComm.cpp streamArms), and its log lines
  - a PC subscribes by sending "hello" to UDP port 5005 every second; it gets
        s {json}                      a frame's state (gui_window.GuiWindow.state)
        A <pi_t> <ms> <M0> .. <M3>    the step pulses, with the Pi's time on arrival
        L <pi_t> <text>               a Teensy log line (also appended to --log)

    python3 tools/mirror_relay.py [--usb /dev/ttyACM0] [--log ~/teensy_usb.log]

Starts at boot (~/.config/autostart/mirror_relay.desktop). Stop it before flashing
the Teensy (it holds the USB port open): pkill -f "^/usr/bin/python3 tools/mirror_relay.py"
"""
import argparse
import os
import select
import socket
import time

PORT = 5005
SUB_S = 5.0                  # a subscriber that stops saying hello is dropped after this


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--usb", default="/dev/ttyACM0")
    ap.add_argument("--log", default=os.path.expanduser("~/teensy_usb.log"))
    a = ap.parse_args()
    import serial

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", PORT))
    sock.setblocking(False)
    subs = {}
    usb, usb_retry, buf = None, 0.0, b""
    log = open(a.log, "a", buffering=1)
    log.write(f"--- mirror_relay started {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
    sent = 0
    report = time.monotonic()

    def out(data):
        nonlocal sent
        now = time.monotonic()
        for addr, seen in list(subs.items()):
            if now - seen > SUB_S:
                del subs[addr]
                print(f"{addr[0]} left", flush=True)
                continue
            try:
                sock.sendto(data, addr)
                sent += 1
            except OSError:
                pass

    while True:
        now = time.monotonic()
        if usb is None and now >= usb_retry:
            try:
                usb = serial.Serial(a.usb, 115200, timeout=0)
                print(f"reading {a.usb}", flush=True)
            except (OSError, serial.SerialException):
                usb, usb_retry = None, now + 2.0
        r = [sock] + ([usb] if usb is not None else [])
        ready, _, _ = select.select(r, [], [], 0.5)
        if sock in ready:
            while True:
                try:
                    data, addr = sock.recvfrom(65536)
                except BlockingIOError:
                    break
                if data.startswith(b"s "):
                    out(data)
                elif data.strip() == b"hello":
                    if addr not in subs:
                        print(f"{addr[0]} subscribed", flush=True)
                    subs[addr] = time.monotonic()
        if usb is not None and usb in ready:
            try:
                data = usb.read(65536)
            except (OSError, serial.SerialException):
                print(f"{a.usb} gone (Teensy reset or flashing?)", flush=True)
                usb, usb_retry, buf = None, time.monotonic() + 2.0, b""
                continue
            t = time.monotonic()
            buf += data
            *lines, buf = buf.split(b"\n")
            for line in lines:
                line = line.rstrip(b"\r")
                if line.startswith(b"A "):
                    out(b"A %.4f %s" % (t, line[2:]))
                elif line:
                    log.write(f"{t:.3f} {line.decode('utf-8', 'replace')}\n")
                    out(b"L %.4f %s" % (t, line))
        if time.monotonic() - report > 60 and subs:
            report = time.monotonic()
            print(f"{len(subs)} subscriber(s), {sent} packets sent", flush=True)


if __name__ == "__main__":
    main()
