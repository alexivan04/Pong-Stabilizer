"""Controller switching mid-run, and BOUNCE with a model controller selected."""
import sys, struct, math, numpy as np
sys.path.insert(0, "/home/biban/Pong-Stabilizer/digital_twin")
from twin import Twin, UartLink
tw = Twin(); lnk = UartLink(tw); tw.fw.usb_capture(True)
rx = bytearray(); usb = bytearray()
def run(secs, rec=None):
    t_end = tw.d.time + secs
    while tw.d.time < t_end:
        for t_send, ts, ball in tw.step():
            lnk.ball(ball, t_send, ts)
        if rec is not None and int(tw.d.time / tw.dt) % 5 == 0:
            p = tw.camera_coords(tw.d.xpos[tw.bid])[:2]
            rec.append((tw.d.time, p[0], p[1], *tw.arm_deg()))
        if int(tw.d.time / tw.dt) % 20 == 0:
            d = tw.fw.read(); rx.extend(d or b"")
            u = tw.fw.usb_read(); usb.extend(u or b"")
def ctrl(n): lnk.send(10, bytes([n]))
def echoes():   # controller packets the Teensy sent (0xAA, 10, 1, mode)
    out = []; i = 0
    while True:
        i = rx.find(bytes([0xAA, 10, 1]), i)
        if i < 0: return out
        if i + 3 < len(rx): out.append(rx[i + 3])
        i += 1
case = sys.argv[1]
tw.place_ball(0, 0); lnk.send(3, b""); run(1)
if case == "switch":
    for pat, name in ((0, "CENTER"), (1, "CIRCLE")):
        lnk.send(4, bytes([pat])); ctrl(0); run(12)
        for frm, to in ((0, 1), (1, 2), (2, 0), (0, 2), (2, 1), (1, 0)):
            pre = []; run(1.0, pre); ctrl(to); post = []; run(2.0, post)
            pre, post = np.array(pre), np.array(post)
            da = np.abs(np.diff(np.r_[pre[-1:, 3:], post[:, 3:]], axis=0)).max()   # largest arm move per 25 ms
            da_pre = np.abs(np.diff(pre[:, 3:], axis=0)).max()
            if pat == 0:
                e_pre = np.hypot(pre[:, 1], pre[:, 2]).max(); e_post = np.hypot(post[:, 1], post[:, 2]).max()
                print(f"{name} {frm}->{to}: ball max {e_pre:.1f} mm before, {e_post:.1f} mm in the 2 s after; arm step max {da_pre:.2f} before, {da:.2f} deg after")
            else:
                r_pre = np.hypot(pre[:, 1], pre[:, 2]); r_post = np.hypot(post[:, 1], post[:, 2])
                print(f"{name} {frm}->{to}: radius {r_pre.min():.0f}-{r_pre.max():.0f} before, {r_post.min():.0f}-{r_post.max():.0f} after; arm step max {da_pre:.2f} before, {da:.2f} deg after")
    print("on plate", tw.ball_on_plate(), "lost steps", tw.lost_steps, "echoes", sorted(set(echoes())))
elif case.startswith("bounce"):
    n = int(case[-1]); lnk.send(4, b"\x00"); ctrl(n); run(6)
    lnk.send(4, bytes([7])); rec = []; run(30, rec)
    rec = np.array(rec)
    h = np.array([tw.camera_coords(tw.d.xpos[tw.bid])[2]])
    print(f"ctrl {n} BOUNCE 30 s: on plate {tw.ball_on_plate()}, ball xy max {np.hypot(rec[:,1], rec[:,2]).max():.0f} mm, "
          f"arm range {rec[:,3:].min():.1f}-{rec[:,3:].max():.1f} deg, lost steps {tw.lost_steps}")
    lnk.send(4, b"\x00"); run(10)
    p = tw.camera_coords(tw.d.xpos[tw.bid])[:2]
    print(f" back to CENTER: {math.hypot(*p):.1f} mm, on plate {tw.ball_on_plate()}, echoes {sorted(set(echoes()))}")
lines = [l for l in usb.decode(errors="replace").splitlines() if l.startswith(("ctl", "false", "bounce", "BOUNCE", "Bounce"))]
print("USB:", lines[-8:])
