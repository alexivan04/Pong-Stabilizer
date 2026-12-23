#!/usr/bin/env python3
"""Analysis of a rig_suite.py session: tracking accuracy of PID / LQR / MPC on
the patterns, measured on the rig.

    python3 rig_analyse.py SESSION_DIR [--fig FIG_DIR] [--json OUT.json]

SESSION_DIR holds frames.csv (or frames.csv.gz) and events.csv (rig_suite.py). Metrics use the same
definitions as docs/report/tests/analyze_tests.py (its helpers are imported):
error = distance from the ball to the target the Teensy sends, over the steady
part of each pattern (from 20 s to the end), lag = the time shift that best lines
the ball up with the target, amplitude = mean ball radius / mean target radius,
shape = mean distance from the ball to the ideal path (lag-free).

Figures: rig_tracking.png (bars, rounds as dots), rig_error_cdf.png,
rig_paths.png, rig_timeline.png, rig_vs_twin.png.
"""
import argparse
import csv
import gzip
import importlib.util
import json
import os
import re
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPORT = os.path.dirname(os.path.dirname(HERE))
spec = importlib.util.spec_from_file_location("analyze_tests", os.path.join(REPORT, "tests", "analyze_tests.py"))
AT = importlib.util.module_from_spec(spec)
spec.loader.exec_module(AT)

COL = {"pid": "#E69F00", "lqr": "#0072B2", "mpc": "#009E73"}     # Okabe-Ito, as in the twin figures
CTRL = ["pid", "lqr", "mpc"]
PATS = ["CIRCLE", "STAR", "FIGURE 8"]
STEADY_FROM = 20.0
CENTER_FROM = 5.0
INK, MUTED = "#222", "#666"


def style(ax):
    for k in ("top", "right"):
        ax.spines[k].set_visible(False)
    ax.spines["left"].set_color("#999")
    ax.spines["bottom"].set_color("#999")
    ax.tick_params(colors=MUTED, labelsize=8)
    ax.grid(axis="y", alpha=0.25, lw=0.6)


def load(path):
    if not os.path.exists(path) and os.path.exists(path + ".gz"):
        path += ".gz"
    rows = list(csv.DictReader(gzip.open(path, "rt") if path.endswith(".gz") else open(path)))
    num = lambda k: np.array([float(r[k]) if r[k] not in ("", "None") else np.nan for r in rows])
    d = {k: num(k) for k in ("t", "t_frame", "found", "x", "y", "tgt_x", "tgt_y", "pat", "ctrl", "estop", "round", "block")}
    d["ctrl_set"] = np.array([r["ctrl_set"] for r in rows])
    d["phase"] = np.array([r["phase"] for r in rows])
    d["found"] = d["found"] > 0.5
    return d


def segments(d, events):
    """(block, round, ctrl, phase, a, e) for each phase the suite finished."""
    done = defaultdict(int)
    for t, kind, text in events:
        if kind == "phase_done":
            c, ph = text.split(" ")[:2]
            done[(c, ph)] += 1
    out, a = [], 0
    key = lambda i: (d["block"][i], d["phase"][i])
    n = len(d["t"])
    for i in range(1, n + 1):
        if i == n or key(i) != key(a):
            ph = d["phase"][a]
            if ph and ph != "WAIT":
                dur = d["t"][i - 1] - d["t"][a]
                out.append(dict(block=int(d["block"][a]), round=int(d["round"][a]), ctrl=d["ctrl_set"][a],
                                phase=ph, a=a, e=i, dur=float(dur)))
            a = i
    # a block cut short (ball lost) is run again from its start: of each block,
    # keep what came after its last loss; the earlier attempts are listed as excluded
    lost_t = [t for t, kind, _ in events if kind == "lost"]
    last_loss = {}
    for sg in out:
        t_a, t_e = d["t"][sg["a"]], d["t"][sg["e"] - 1]
        for t in lost_t:
            if t_a - 1 <= t <= t_e + 1:
                last_loss[sg["block"]] = max(last_loss.get(sg["block"], 0), t)
    keep = [sg for sg in out if d["t"][sg["a"]] > last_loss.get(sg["block"], 0)]
    dropped = [sg for sg in out if sg not in keep]
    return keep, dropped


def lag_free_err(tt, x, y, tx, ty, lag):
    """Distance to the target shifted by the best lag (how well the ball follows
    the path, whatever its delay)."""
    sx = np.interp(tt - lag, tt, tx)
    sy = np.interp(tt - lag, tt, ty)
    return np.hypot(x - sx, y - sy)


def analyse(d, segs, expect_s):
    res = []
    for s in segs:
        a, e, ph = s["a"], s["e"], s["phase"]
        tt = d["t_frame"][a:e] - d["t_frame"][a]
        if np.isnan(tt).any():
            tt = d["t"][a:e] - d["t"][a]
        f = d["found"][a:e]
        x, y, tx, ty = d["x"][a:e], d["y"][a:e], d["tgt_x"][a:e], d["tgt_y"][a:e]
        err = np.hypot(x - tx, y - ty)
        r = dict(s, found=float(f.mean() * 100),
                 ctrl_ok=float(np.mean(d["ctrl"][a:e][f] == CTRL.index(s["ctrl"])) * 100) if f.any() else 0.0)
        if ph in PATS:
            if s["dur"] < expect_s - 1.0:
                continue
            st = (tt >= STEADY_FROM) & f
            px, py = AT.ideal_path(AT.PATTERNS[ph])
            lag = float(AT.best_lag(tt[st], x[st], y[st], tx[st], ty[st]))
            lf = lag_free_err(tt[st], x[st], y[st], tx[st], ty[st], lag)
            r.update(mean=float(err[st].mean()), rms=float(np.sqrt(np.mean(err[st] ** 2))),
                     p95=float(np.percentile(err[st], 95)), max=float(err[st].max()),
                     lag=lag, lagfree_mean=float(lf.mean()),
                     amplitude=float(np.mean(np.hypot(x[st], y[st])) / np.mean(np.hypot(tx[st], ty[st]))),
                     shape=float(np.mean(AT.distance_to_path(x[st][::3], y[st][::3], px, py))),
                     _err=err[st], _x=x[st], _y=y[st], _tx=tx[st], _ty=ty[st])
        elif ph == "CENTER":
            st = (tt >= CENTER_FROM) & f
            if st.sum() < 100:
                continue
            r.update(mean=float(err[st].mean()), p95=float(np.percentile(err[st], 95)),
                     max=float(err[st].max()), _err=err[st])
        else:
            continue
        res.append(r)
    return res


def table(res):
    out = {}
    for c in CTRL:
        out[c] = {}
        for ph in ["CENTER"] + PATS:
            rs = [r for r in res if r["ctrl"] == c and r["phase"] == ph]
            if not rs:
                continue
            keys = [k for k in rs[0] if k in ("mean", "rms", "p95", "max", "lag", "lagfree_mean", "amplitude", "shape", "found")]
            out[c][ph] = {k: dict(mean=float(np.mean([r[k] for r in rs])), sd=float(np.std([r[k] for r in rs])),
                                  runs=[round(r[k], 3) for r in rs]) for k in keys}
            out[c][ph]["n"] = len(rs)
            allerr = np.concatenate([r["_err"] for r in rs])
            out[c][ph]["pooled_p95"] = float(np.percentile(allerr, 95))
    return out


def fig_tracking(res, T, path):
    phs = ["CENTER"] + PATS
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.0), gridspec_kw=dict(width_ratios=[1, 3]))
    w = 0.26
    for ax, group in zip(axs, (["CENTER"], PATS)):
        xs = np.arange(len(group))
        for i, c in enumerate(CTRL):
            m = [T[c].get(p, {}).get("mean", {}).get("mean", np.nan) for p in group]
            bars = ax.bar(xs + (i - 1) * w, m, w - 0.04, color=COL[c], label=c.upper(), zorder=2)
            for j, p in enumerate(group):
                runs = T[c].get(p, {}).get("mean", {}).get("runs", [])
                ax.scatter(np.full(len(runs), xs[j] + (i - 1) * w), runs, s=14, color="white",
                           edgecolor=INK, lw=0.7, zorder=3)
            for j, (b, v) in enumerate(zip(bars, m)):
                runs = T[c].get(group[j], {}).get("mean", {}).get("runs", [v])
                top = max([v] + list(runs))
                ax.text(b.get_x() + b.get_width() / 2, top + 0.02 * ax.get_ylim()[1] + 0.1, f"{v:.1f}",
                        ha="center", va="bottom", fontsize=8, color=INK)
        ax.set_xticks(xs, ["CENTER (holding)"] if group == ["CENTER"] else group, fontsize=9, color=INK)
        style(ax)
    axs[0].set_ylabel("mean distance from target, mm", color=INK, fontsize=9)
    axs[1].legend(frameon=False, fontsize=9, loc="upper left", ncol=3)
    n = max([T[c][p]["n"] for c in CTRL for p in PATS if p in T[c]] or [0])
    fig.suptitle(f"Rig: tracking error by controller (bars: mean of {n} runs; dots: each run)",
                 fontsize=11, color=INK, x=0.01, ha="left")
    plt.tight_layout()
    plt.savefig(path, dpi=130, bbox_inches="tight")
    plt.close(fig)


def fig_cdf(res, path):
    fig, axs = plt.subplots(1, 4, figsize=(14, 3.6), sharey=True)
    for ax, ph in zip(axs, ["CENTER"] + PATS):
        for c in CTRL:
            rs = [r for r in res if r["ctrl"] == c and r["phase"] == ph]
            if not rs:
                continue
            e = np.sort(np.concatenate([r["_err"] for r in rs]))
            ax.plot(e, np.linspace(0, 100, len(e)), color=COL[c], lw=2, label=c.upper())
            p50 = np.percentile(e, 50)
            ax.plot([p50], [50], "o", ms=5, color=COL[c], mec="white", mew=1.2)
        ax.set_title(ph, fontsize=10, color=INK)
        ax.set_xlabel("distance from target, mm", fontsize=8, color=MUTED)
        ax.set_xlim(left=0)
        style(ax)
        ax.grid(axis="x", alpha=0.25, lw=0.6)
    axs[0].set_ylabel("% of frames at or below", fontsize=9, color=INK)
    axs[0].legend(frameon=False, fontsize=8, loc="lower right")
    fig.suptitle("Rig: share of frames within a given distance of the target (dot: median)",
                 fontsize=11, color=INK, x=0.01, ha="left")
    plt.tight_layout()
    plt.savefig(path, dpi=130, bbox_inches="tight")
    plt.close(fig)


def fig_paths(res, path):
    fig, axs = plt.subplots(3, 3, figsize=(11, 10.5))
    for j, ph in enumerate(PATS):
        px, py = AT.ideal_path(AT.PATTERNS[ph])
        for i, c in enumerate(CTRL):
            ax = axs[i, j]
            rs = sorted([r for r in res if r["ctrl"] == c and r["phase"] == ph], key=lambda r: r["mean"])
            if not rs:
                ax.axis("off")
                continue
            r = rs[len(rs) // 2]                                   # the median run
            ax.plot(px, py, color="#bbb", lw=5, solid_capstyle="round", zorder=1)
            ax.plot(r["_x"], r["_y"], color=COL[c], lw=0.8, alpha=0.85, zorder=2)
            ax.set_aspect("equal")
            ax.set_xlim(-80, 80); ax.set_ylim(-80, 80)
            ax.text(0.02, 0.98, f"{c.upper()}   mean {r['mean']:.1f} mm, lag {r['lag'] * 1000:.0f} ms",
                    transform=ax.transAxes, va="top", fontsize=8.5, color=INK)
            for k in ("top", "right"):
                ax.spines[k].set_visible(False)
            ax.tick_params(colors=MUTED, labelsize=7)
            if i == 0:
                ax.set_title(ph, fontsize=11, color=INK)
    fig.suptitle("Rig: ball path over the steady part of the median run (grey: the pattern's path), mm",
                 fontsize=11, color=INK, x=0.01, ha="left")
    plt.tight_layout()
    plt.savefig(path, dpi=130, bbox_inches="tight")
    plt.close(fig)


def fig_timeline(d, segs, dropped, cause, path):
    t0 = d["t"][0]
    fig, ax = plt.subplots(figsize=(14, 3.9))
    err = np.hypot(d["x"] - d["tgt_x"], d["y"] - d["tgt_y"])
    k = 120                                                       # 2 s mean
    for s in segs + dropped:
        a, e = s["a"], s["e"]
        t = (d["t"][a:e] - t0) / 60
        f = d["found"][a:e]
        ee = np.where(f, err[a:e], np.nan)
        if len(ee) >= k:
            m = np.convolve(np.nan_to_num(ee), np.ones(k) / k, "valid")
            m[np.convolve(~f, np.ones(k), "valid") > 0] = np.nan
            ax.plot(t[k - 1:], m, color=COL.get(s["ctrl"], "#999"), lw=1.3,
                    alpha=0.35 if s in dropped else 1.0)
        if s["phase"] in PATS and s not in dropped:
            ax.text(t[len(t) // 2], -1.8, {"CIRCLE": "C", "STAR": "S", "FIGURE 8": "8"}[s["phase"]],
                    ha="center", fontsize=7, color=MUTED)
    # ball not seen for over 1 s: shaded
    miss = ~d["found"]
    i, n, spans = 0, len(miss), []
    while i < n:
        if miss[i]:
            j = i
            while j < n and miss[j]:
                j += 1
            if d["t"][j - 1] - d["t"][i] > 1.0:
                spans.append(((d["t"][i] - t0) / 60, (d["t"][j - 1] - t0) / 60))
            i = j
        else:
            i += 1
    for x0, x1 in spans:
        ax.axvspan(x0 - 0.05, x1 + 0.05, color="#d9d9d9", zorder=0)
        ax.text((x0 + x1) / 2, ax.get_ylim()[1] if False else 0, "", fontsize=7)
    for c in CTRL:
        ax.plot([], [], color=COL[c], lw=2, label=c.upper())
    if spans:
        ax.fill_between([], [], color="#d9d9d9", label=f"ball not seen ({cause})" if cause else "ball not seen")
    ax.set_ylim(bottom=-3)
    ax.set_xlabel("session time, min   (C circle, S star, 8 figure 8; between them CENTER; pale: attempt cut short, not counted)",
                  fontsize=8, color=MUTED)
    ax.set_ylabel("distance from target, mm\n(2 s mean)", fontsize=9, color=INK)
    ax.legend(frameon=False, fontsize=8, ncol=4, loc="upper right")
    style(ax)
    fig.suptitle(f"Rig: the whole session, {len(set(s['block'] for s in segs))} blocks of PID / LQR / MPC "
                 f"in rotated order, {(d['t'][-1] - t0) / 60:.0f} min",
                 fontsize=11, color=INK, x=0.01, ha="left")
    plt.tight_layout()
    plt.savefig(path, dpi=130, bbox_inches="tight")
    plt.close(fig)


def fig_vs_twin(T, path):
    twin = json.load(open(os.path.join(REPORT, "controllers", "data", "summary_nominal.json")))
    keys = {"CIRCLE": "circle_mean", "STAR": "star_mean", "FIGURE 8": "fig8_mean"}
    fig, axs = plt.subplots(1, 3, figsize=(12, 3.8), sharey=True)
    for ax, ph in zip(axs, PATS):
        xs = np.arange(len(CTRL))
        tw = [twin[c][keys[ph]] for c in CTRL]
        rg = [T[c].get(ph, {}).get("mean", {}).get("mean", np.nan) for c in CTRL]
        sd = [T[c].get(ph, {}).get("mean", {}).get("sd", 0.0) for c in CTRL]
        ax.bar(xs - 0.19, tw, 0.34, color=[COL[c] for c in CTRL], alpha=0.35, label="twin (nominal)", zorder=2)
        ax.bar(xs + 0.19, rg, 0.34, color=[COL[c] for c in CTRL], yerr=sd, capsize=3,
               error_kw=dict(ecolor=INK, lw=0.8), label="rig", zorder=2)
        for xi, v in zip(xs, tw):
            ax.text(xi - 0.19, v + 0.2, f"{v:.1f}", ha="center", fontsize=7.5, color=MUTED)
        for xi, v, s in zip(xs, rg, sd):
            ax.text(xi + 0.19, v + s + 0.2, f"{v:.1f}", ha="center", fontsize=8, color=INK)
        ax.set_xticks(xs, [c.upper() for c in CTRL], fontsize=9, color=INK)
        ax.set_title(ph, fontsize=10, color=INK)
        style(ax)
    axs[0].set_ylabel("mean distance from target, mm", fontsize=9, color=INK)
    from matplotlib.patches import Patch
    axs[0].legend(handles=[Patch(color="#888", alpha=0.35, label="twin, nominal (pale)"),
                           Patch(color="#888", label="rig, mean of runs, bar: sd (solid)")],
                  frameon=False, fontsize=8, loc="upper left")
    fig.suptitle("Twin prediction vs rig measurement", fontsize=11, color=INK, x=0.01, ha="left")
    plt.tight_layout()
    plt.savefig(path, dpi=130, bbox_inches="tight")
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("session")
    ap.add_argument("--fig", default=os.path.join(REPORT, "controllers", "figures"))
    ap.add_argument("--json", default=None)
    ap.add_argument("--pattern-s", type=float, default=90.0)
    ap.add_argument("--lost-cause", default="", help="note stored with each ball loss (e.g. room light switched off)")
    a = ap.parse_args()
    d = load(os.path.join(a.session, "frames.csv"))
    events = [(float(r["t"]), r["kind"], r["text"]) for r in csv.DictReader(open(os.path.join(a.session, "events.csv")))]
    segs, dropped = segments(d, events)
    res = analyse(d, segs, a.pattern_s)
    T = table(res)
    solve = defaultdict(list)
    for t, kind, text in events:
        m = re.match(r"ctl (\w+): longest (\d+) us", text)
        if kind == "teensy" and m:
            solve[m.group(1)].append(int(m.group(2)))
    other = [text for t, kind, text in events if kind in ("teensy",) and not text.startswith("ctl ")]
    meta = dict(session=os.path.basename(os.path.normpath(a.session)), frames=int(len(d["t"])),
                minutes=float((d["t"][-1] - d["t"][0]) / 60), found_pct=float(d["found"].mean() * 100),
                lost_events=[dict(t_min=round((t - d["t"][0]) / 60, 2), text=text,
                                  cause=a.lost_cause) for t, kind, text in events if kind == "lost"],
                excluded_attempts=[dict(block=sg["block"], ctrl=sg["ctrl"], phase=sg["phase"],
                                        dur_s=round(sg["dur"], 1)) for sg in dropped],
                estop_events=sum(1 for _, k, _ in events if k == "estop"),
                solve_us_max={k: max(v) for k, v in solve.items()},
                teensy_other=other[:50])
    out = dict(meta=meta, table=T,
               runs=[{k: v for k, v in r.items() if not k.startswith("_") and k not in ("a", "e")} for r in res])
    os.makedirs(a.fig, exist_ok=True)
    fig_tracking(res, T, os.path.join(a.fig, "rig_tracking.png"))
    fig_cdf(res, os.path.join(a.fig, "rig_error_cdf.png"))
    fig_paths(res, os.path.join(a.fig, "rig_paths.png"))
    fig_timeline(d, segs, dropped, a.lost_cause, os.path.join(a.fig, "rig_timeline.png"))
    fig_vs_twin(T, os.path.join(a.fig, "rig_vs_twin.png"))
    if a.json:
        json.dump(out, open(a.json, "w"), indent=1)
    print(json.dumps(meta, indent=1))
    print(f"{'':10s}" + "".join(f"{c.upper():>22s}" for c in CTRL))
    for ph in ["CENTER"] + PATS:
        for k in ("mean", "p95", "lag", "lagfree_mean", "amplitude", "shape"):
            if k not in T["pid"].get(ph, {}):
                continue
            cells = "".join(f"{T[c][ph][k]['mean']:>14.3f} ± {T[c][ph][k]['sd']:5.3f}" if k in T[c].get(ph, {})
                            else f"{'-':>22s}" for c in CTRL)
            print(f"{ph[:8]:8s} {k:12s}{cells}")


if __name__ == "__main__":
    main()
