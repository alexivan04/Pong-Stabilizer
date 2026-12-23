"""Designs the model-based controllers (LQR, MPC) and their state estimator, and
writes their constants to teensy_code/include/controlGains.h.

The model, per axis, identified on the twin (experiments/control/sysid.py):

    x'' = -b * p + d          ball position x (mm), p the plate's real tilt in the
                              PID's output units (deg of arm share), d an unknown
                              constant acceleration (the plate's level error, friction)
    p'  = (u(t - dead) - p) / tau     the arms follow the command u

    python experiments/control/design.py [--qx 1 --qv 0.02 --r 1 ...]   # weights below

Everything is in the firmware's units: mm, s, degrees of tilt command.
"""
import argparse
import math
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
HEADER = os.path.join(HERE, "..", "..", "..", "teensy_code", "include", "controlGains.h")

# identified on the twin, 2026-12-23 (sysid.py: x and y agree within 1 %)
B0 = 106.0          # mm/s^2 of ball acceleration per deg of tilt command
TAU = 0.034         # s, the arms' first-order lag behind the command
DEAD = 0.005        # s, plus one control tick of dead time
TS = 0.005          # s, the control loop
MEAS_DELAY = 0.035  # s, from the middle of a frame's exposure to the packet at the Teensy
MEAS_PERIOD = 1 / 60.0


def expm(M):
    """Matrix exponential (scaling and squaring, Taylor)."""
    n = max(0, int(math.ceil(math.log2(max(1e-12, np.abs(M).sum(axis=1).max())))) + 1)
    A = M / 2 ** n
    E, term = np.eye(len(M)), np.eye(len(M))
    for k in range(1, 20):
        term = term @ A / k
        E = E + term
    for _ in range(n):
        E = E @ E
    return E


def c2d(A, Bm, dt):
    n, m = A.shape[0], Bm.shape[1]
    M = np.zeros((n + m, n + m))
    M[:n, :n], M[:n, n:] = A, Bm
    E = expm(M * dt)
    return E[:n, :n], E[:n, n:]


def dare(A, Bm, Q, R, iters=20000):
    P = Q.copy()
    for _ in range(iters):
        K = np.linalg.solve(R + Bm.T @ P @ Bm, Bm.T @ P @ A)
        Pn = Q + A.T @ P @ (A - Bm @ K)
        if np.max(np.abs(Pn - P)) < 1e-10 * max(1.0, np.max(np.abs(P))):
            P = Pn
            break
        P = Pn
    K = np.linalg.solve(R + Bm.T @ P @ Bm, Bm.T @ P @ A)
    return P, K


def plant(dt, tau):
    """[x, v, p] continuous, input u, disturbance d; discretized at dt."""
    A = np.array([[0, 1, 0], [0, 0, -B], [0, 0, -1 / tau]], float)
    Bu = np.array([[0], [0], [1 / tau]], float)
    Bd = np.array([[0], [1], [0]], float)
    Ad, Bud = c2d(A, np.c_[Bu, Bd], dt)
    return Ad, Bud[:, :1], Bud[:, 1:]


def design(a):
    global B
    B = B0 * a.b      # (b != 1: a deliberately wrong model, for the robustness tests)
    out = {}
    # ---- LQR at the loop rate: [x, v, p, q] with q the command one tick old ----
    Ad, Bu, _ = plant(TS, TAU)
    A4 = np.zeros((4, 4)); A4[:3, :3] = Ad; A4[:3, 3:] = Bu
    B4 = np.array([[0], [0], [0], [1.0]])
    Q4 = np.diag([a.qx, a.qv, a.qp, 0.0])
    _, K = dare(A4, B4, Q4, np.array([[a.r]]))
    out["K"] = K.ravel()
    cl = np.linalg.eigvals(A4 - B4 @ K)
    cl = cl[np.abs(cl) > 1e-9]          # (the dead-time tick has its pole at 0)
    out["lqr_poles_hz"] = np.abs(np.log(cl.astype(complex))) / TS / (2 * np.pi)

    # ---- estimator: [x, v, d] with p known; steady-state Kalman gain at the frame rate ----
    m = max(1, round(MEAS_PERIOD / TS))
    T = m * TS
    F = np.array([[1, T, T * T / 2], [0, 1, T], [0, 0, 1]])
    G = np.array([[T * T / 2], [T], [0]])
    Qk = G @ G.T * a.acc_noise ** 2 + np.diag([0, 0, (a.d_drift * T) ** 2])
    C = np.array([[1.0, 0, 0]])
    P, _ = dare(F.T, C.T, Qk, np.array([[a.meas_noise ** 2]]))
    L = P @ C.T / (C @ P @ C.T + a.meas_noise ** 2)
    out["L"] = L.ravel()

    # ---- MPC: [x, v, p] at DT_MPC, horizon N ----
    N, dtm = a.horizon, a.mpc_dt
    Am, Bm, Em = plant(dtm, TAU + DEAD)
    nx = 3
    Sx = np.zeros((N * nx, nx)); Su = np.zeros((N * nx, N)); Sd = np.zeros((N * nx, 1))
    Ap = np.eye(nx)
    for j in range(N):
        Ap = Am @ Ap
        Sx[j * nx:(j + 1) * nx] = Ap
        for i in range(j + 1):
            Su[j * nx:(j + 1) * nx, i:i + 1] = np.linalg.matrix_power(Am, j - i) @ Bm
            Sd[j * nx:(j + 1) * nx] += np.linalg.matrix_power(Am, j - i) @ Em
    Qs = np.diag([a.qx, a.qv, a.qp]) * (dtm / TS)        # the same weights per second as the LQR
    Pt, _ = dare(Am, Bm, Qs, np.array([[a.r * dtm / TS]]))
    Qb = np.kron(np.eye(N), Qs)
    Qb[-nx:, -nx:] = Pt                                  # terminal cost: the infinite-horizon one
    Rb = np.eye(N) * a.r * dtm / TS
    D = np.eye(N) - np.eye(N, k=-1)
    Sb = np.eye(N) * a.slew
    H = Su.T @ Qb @ Su + Rb + D.T @ Sb @ D
    out.update(N=N, dtm=dtm, Sx=Sx, Sd=Sd.ravel(), M1=Su.T @ Qb, H=H, Hinv=np.linalg.inv(H),
               Lip=float(np.max(np.linalg.eigvalsh(H))), r_mpc=a.r * dtm / TS, slew=a.slew)
    return out


def fl(x):
    """A C float literal."""
    t = f"{float(x):.7g}"
    return (t if any(c in t for c in ".en") else t + ".0") + "f"


def arr(name, v, per_line=8):
    v = np.asarray(v, float).ravel()
    body = ",\n    ".join(", ".join(fl(x) for x in v[i:i + per_line]) for i in range(0, len(v), per_line))
    return f"static const float {name}[{len(v)}] = {{\n    {body}\n}};\n"


def write_header(o, a, path=HEADER):
    with open(path, "w") as f:
        f.write(f"""// Generated by digital_twin/experiments/control/design.py; do not edit by hand.
// Design b scale {a.b:g}. Weights: qx {a.qx:g}, qv {a.qv:g}, qp {a.qp:g}, r {a.r:g}, slew {a.slew:g}; tilt cap {a.u_norm:g} deg, rate {a.u_rate:g} deg/s;
// estimator: accel noise {a.acc_noise:g} mm/s^2, d drift {a.d_drift:g} mm/s^3, meas {a.meas_noise:g} mm.
// Model (per axis): x'' = -CTL_B * p + d, p' = (u(t - {DEAD * 1000:g} ms) - p) / CTL_TAU.
#ifndef CONTROL_GAINS_H
#define CONTROL_GAINS_H

const float CTL_B          = {fl(B)};
const float CTL_TAU        = {fl(TAU)};
const float CTL_TS         = {fl(TS)};
const float CTL_MEAS_DELAY = {fl(MEAS_DELAY)};
const float CTL_U_MAX      = {fl(a.u_max)};    // deg, the MPC's limit (the PID's is -12..15)
const float CTL_U_RATE     = {fl(a.u_rate)};    // deg/s, how fast the LQR / MPC command may move (0: no limit)
const float CTL_U_NORM     = {fl(a.u_norm)};    // deg, limit on |(roll, pitch)| of the LQR / MPC command (0: none)

// LQR on [x - r, v - r', p - p_ref, q - p_ref] (q: last tick's command); u = p_ref - K e
{arr("LQR_K", o["K"])}
// Kalman gain on [x, v, d] for one frame
{arr("KF_L", o["L"])}
// MPC: horizon MPC_N steps of MPC_DT, states [x, v, p]
const int   MPC_N   = {o["N"]};
const float MPC_DT  = {fl(o["dtm"])};
const float MPC_R   = {fl(o["r_mpc"])};
const float MPC_S   = {fl(o["slew"])};
const float MPC_LIP = {fl(o["Lip"])};   // largest eigenvalue of MPC_H (the gradient step is 1/this)
{arr("MPC_SX", o["Sx"], 3)}
{arr("MPC_SD", o["Sd"], 3)}
{arr("MPC_M1", o["M1"])}
{arr("MPC_H", o["H"])}
{arr("MPC_HINV", o["Hinv"])}
#endif
""")


def args(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--qx", type=float, default=1.0, help="per mm^2 of position error")
    ap.add_argument("--qv", type=float, default=0.01, help="per (mm/s)^2 of velocity error")
    ap.add_argument("--qp", type=float, default=0.0, help="per deg^2 of tilt off the feed-forward")
    ap.add_argument("--r", type=float, default=20.0, help="per deg^2 of command off the feed-forward")
    ap.add_argument("--slew", type=float, default=2.0, help="MPC: per deg^2 of command change a step")
    ap.add_argument("--horizon", type=int, default=25)
    ap.add_argument("--mpc-dt", type=float, default=0.02)
    ap.add_argument("--u-max", type=float, default=12.0)
    ap.add_argument("--u-rate", type=float, default=0.0, help="deg/s limit on the command's rate (lost steps); 0 = none")
    ap.add_argument("--u-norm", type=float, default=10.0, help="deg limit on the tilt vector's length; 10 ended the lost steps in the twin (NOTES); 0 = none")
    ap.add_argument("--acc-noise", type=float, default=300.0)
    ap.add_argument("--d-drift", type=float, default=1000.0, help="how fast the level-error estimate may change; 1000 chosen in the twin (rolling resistance)")
    ap.add_argument("--meas-noise", type=float, default=1.0)
    ap.add_argument("--b", type=float, default=1.3, help="design for this times the identified b; 1.3 centres the twin's mismatch margin (NOTES)")
    ap.add_argument("--out", default=HEADER)
    return ap.parse_args(argv)


if __name__ == "__main__":
    a = args()
    o = design(a)
    write_header(o, a, a.out)
    print("LQR K", np.round(o["K"], 4), " (the PID: Kp %.3f, Kd %.3f)" % (0.149 / 1.4, 0.068 / 1.4))
    print("LQR closed-loop poles, Hz:", np.round(np.sort(o["lqr_poles_hz"]), 2))
    print("KF L", np.round(o["L"], 4))
    print("MPC H cond %.0f, Lipschitz %.3g" % (np.linalg.cond(o["H"]), o["Lip"]))
    print("wrote", os.path.relpath(a.out))
