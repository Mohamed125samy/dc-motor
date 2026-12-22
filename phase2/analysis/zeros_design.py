#!/usr/bin/env python3
"""
zeros_design.py - PID design by placing the two zeros and sweeping Kd.

    python3 phase2/analysis/zeros_design.py

C(s) = Kd (s + z1)(s + z2) / s   ->   Kp = Kd (z1 + z2),   Ki = Kd z1 z2
  1. z1 = 30  : twice the motor pole (2 x 14.95), so the damping ratio of the main
                poles never drops below sqrt(14.95/30) = 0.71, whatever Kd is;
  2. z2 = 0.5 : slow zero that nearly cancels the pole of the integral action;
  3. Kd       : swept with both zeros fixed, tested on the full simulation.
Prints the comparison tables and writes report/figures/fig_zeros_design.pdf and
report/generated/zeros_sweep_rows.tex. The simulation is dcmotor.py; the MATLAB
script zeros_design.m repeats the sweep in Simulink.
"""
from __future__ import annotations

import math

import numpy as np
import matplotlib.pyplot as plt

import dcmotor as m
import make_report_figures as rep          # figure style and folders
import tune_pid as t                       # margins, specification, robustness

Z1, Z2, N, DZC = 30.0, 0.5, 250.0, m.FINAL_DZC
KD_FINAL = 0.30
g, a = m.G_DEG_PER_PWM, m.A_POLE


def gains(kd, z1=Z1, z2=Z2, n=N):
    return m.PIDGains(kd * (z1 + z2), kd * z1 * z2, kd, n)


def evaluate(gn, plant="linear"):
    """Worst value over the four steps, margins, and whether everything is met."""
    ms = t.matrix(gn, DZC, plant)
    pm, gm, wc = t.margins(gn)
    ts = max(x.ts if math.isfinite(x.ts) else math.inf for x in ms)
    ok = t.meets_spec(ms) and pm >= t.MIN_PM and gm >= t.MIN_GM
    return dict(os=max(x.os_pct for x in ms), ts=ts, ess=max(abs(x.ess) for x in ms),
                pm=pm, gm=gm, wc=wc, ok=ok, spec=t.meets_spec(ms))


def line(label, gn):
    r = evaluate(gn)
    print(f"  {label:10s} Kp={gn.kp:5.2f} Ki={gn.ki:5.2f} Kd={gn.kd:.2f}  PM={r['pm']:4.1f} GM={r['gm']:4.1f}  "
          f"worst OS={r['os']:4.1f}% ts={r['ts']:4.2f}s |ess|={r['ess']:4.2f}  {'meets all' if r['ok'] else '-'}")


def closed_loop_poles(kd):
    gn = gains(kd)
    return np.roots([1, a + g * kd, g * gn.kp, g * gn.ki])


def figure(kds, res):
    lo, hi = min(k for k, r in zip(kds, res) if r["ok"]), max(k for k, r in zip(kds, res) if r["ok"])
    fig = plt.figure(figsize=(rep.W, 3.0))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.15, 1], hspace=0.25, wspace=0.28)
    ax = fig.add_subplot(gs[:, 0])
    grid = np.concatenate([np.linspace(1e-5, 0.02, 1500), np.linspace(0.02, 1.2, 3000), np.geomspace(1.2, 60, 1500)])
    p = np.array([closed_loop_poles(k) for k in grid]).ravel()
    ax.plot(p.real, p.imag, ".", ms=1.3, color=rep.NAVY)
    ax.plot([0, -34], [0, 34], [0, -34], [0, -34], color=rep.GREY, lw=0.8, ls="--")
    ax.text(2, 26, r"dashed: $\zeta$ = 0.707", fontsize=7.5, ha="center", color="#1b2631")
    ax.plot([0, -a], [0, 0], "x", ms=7, mew=1.6, color="#1b2631")
    ax.plot([-Z1, -Z2], [0, 0], "o", ms=7, mfc="white", mew=1.4, color="#1b2631")
    for x, txt in ((-Z1, "zero\n−30"), (-a, "pole\n−14.95"), (3.5, "2 poles at 0\nzero −0.5")):
        ax.annotate(txt, (x, 0), xytext=(0, -9), textcoords="offset points", ha="center", va="top", fontsize=7)
    for kd, dx, dy in ((0.13, 9, 4), (KD_FINAL, -12, 8)):
        q = closed_loop_poles(kd); q = q[np.argmax(q.imag)]
        ax.plot([q.real, q.real], [q.imag, -q.imag], "o", ms=6, color=rep.ORANGE, mec="white", mew=1)
        ax.annotate(f"$K_d$ = {kd:.2f}", (q.real, q.imag), xytext=(dx, dy), textcoords="offset points",
                    fontsize=7.5, ha="left" if dx > 0 else "center")
    ax.set_xlim(-57, 14); ax.set_ylim(-31, 31); ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("real axis [1/s]"); ax.set_ylabel("imaginary axis [1/s]")
    ax.set_title("(a) closed-loop poles as $K_d$ grows")
    for k, (key, lim, lab, ttl, ylim) in enumerate((
            ("pm", t.MIN_PM, "phase margin [deg]", "(b) margin sets the upper limit", (30, 70)),
            ("ts", t.SPEC_TS, "worst $t_s$ [s]", "(c) settling time sets the lower limit", (0, 3)))):
        ax = fig.add_subplot(gs[k, 1])
        ax.axvspan(lo - 0.005, hi + 0.005, color=rep.GREEN, alpha=0.13, lw=0)
        ax.axhline(lim, color="#1b2631", lw=0.8, ls="--")
        y = [min(r[key], ylim[1] * 1.5) for r in res]
        ax.plot(kds, y, color=rep.NAVY, marker="o", ms=2.2, lw=1.2)
        j = int(np.argmin(np.abs(np.array(kds) - KD_FINAL)))
        ax.plot(kds[j], y[j], "o", ms=6, color=rep.ORANGE, mec="white", mew=1, zorder=5)
        ax.set_ylim(*ylim); ax.set_xlim(kds[0], kds[-1]); ax.set_ylabel(lab); ax.set_title(ttl)
        ax.text(kds[-1] - 0.005, lim, "minimum 45°" if key == "pm" else "maximum 0.5 s", fontsize=7,
                ha="right", va="bottom")
        if key == "pm":
            ax.annotate(f"chosen $K_d$ = {KD_FINAL:.2f}", (kds[j], y[j]), xytext=(-3, 10),
                        textcoords="offset points", fontsize=7.5)
        ax.tick_params(labelbottom=(k == 1))
    ax.set_xlabel("$K_d$ (zeros fixed at −30 and −0.5)")
    rep.save(fig, "fig_zeros_design")
    return lo, hi


def main():
    print(f"motor pole a = {a:.2f} 1/s, 2a = {2 * a:.1f};  minimum damping with z1 = 30: {math.sqrt(a / Z1):.3f}")
    print(f"\nBig zero (z2 = 0.5, Kd = {KD_FINAL})")
    for z in (10, 15, 20, 25, 30, 35, 40, 50):
        line(f"z1 = {z}", gains(KD_FINAL, z1=z))
    print(f"\nSmall zero (z1 = 30, Kd = {KD_FINAL})")
    for z in (0.1, 0.25, 0.5, 0.75, 1, 2, 3):
        line(f"z2 = {z:g}", gains(KD_FINAL, z2=z))
    print("\nSweep of Kd (z1 = 30, z2 = 0.5)")
    kds = [round(0.05 + 0.01 * k, 2) for k in range(46)]
    res = [evaluate(gains(k)) for k in kds]
    rows = []
    for k, r in zip(kds, res):
        line(f"Kd = {k:.2f}", gains(k))
        if k in (0.10, 0.20, 0.25, 0.26, 0.27, 0.28, 0.29, 0.30, 0.31, 0.32, 0.40, 0.50):
            gn = gains(k); b = (lambda s: f"\\textbf{{{s}}}") if k == KD_FINAL else (lambda s: s)
            rows.append(" & ".join(b(x) for x in (f"{k:.2f}", f"{gn.kp:.2f}", f"{gn.ki:.2f}", f"{r['pm']:.1f}",
                        f"{r['gm']:.1f}", f"{r['os']:.1f}", f"{r['ts']:.2f}", f"{r['ess']:.2f}",
                        "yes" if r["ok"] else "no")) + " \\\\")
    print("\nDerivative filter (final Kd)")
    for n in (50, 100, 150, 200, 250, 400, 1000):
        line(f"N = {n}", gains(KD_FINAL, n=n))
    lo, hi = figure(kds, res)
    (rep.GEN / "zeros_sweep_rows.tex").write_text("\n".join(rows) + "\n")
    both = [k for k in kds if evaluate(gains(k))["ok"] and evaluate(gains(k), "hw")["spec"]]
    print(f"\nKd that meets everything on the Phase 1 model: {lo:.2f} to {hi:.2f}")
    print("... and also the specification on the data-driven model:", both)
    f = gains(KD_FINAL)
    print(f"Chosen: Kd = {f.kd:.2f}  ->  Kp = 30.5 Kd = {f.kp:.2f},  Ki = 15 Kd = {f.ki:.2f}")


if __name__ == "__main__":
    main()
