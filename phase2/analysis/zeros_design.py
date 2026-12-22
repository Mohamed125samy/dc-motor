#!/usr/bin/env python3
"""
zeros_design.py - how the PID constants were chosen: two zeros and a sweep of Kd.

    python3 phase2/analysis/zeros_design.py

C(s) = Kd (s + z1)(s + z2) / s   ->   Kp = Kd (z1 + z2),   Ki = Kd z1 z2

Every step prints the limit calculated from the linear model and then the values that
pass in the full simulation (saturation, dead zone, compensation, encoder counts, 10 ms
sampling; dcmotor.py):
  1. z1 <= a / 0.690^2 = 31.4   enough damping of the main poles for every Kd   -> 30
  2. z2 <= 0.60                 overshoot tail of the integral term in the band -> 0.5
  3. Kd = 0.27 ... 0.31         settling time (below), phase margin (above)     -> 0.28
  4. derivative filter N, sampling period Ts, dead-zone compensation
Writes report/figures/fig_zeros_design.pdf and report/generated/zeros_sweep_rows.tex.
Report text: report/section_zeros_design.tex.  Same sweep in Simulink: matlab/zeros_design.m
"""
from __future__ import annotations

import math
from concurrent.futures import ProcessPoolExecutor

import matplotlib.pyplot as plt
import numpy as np
from scipy import signal
from scipy.optimize import brentq

import dcmotor as m
import make_report_figures as rep          # figure style and folders
import tune_pid as t                       # margins and specification

Z1, Z2, KD, N, DZC = 30.0, 0.5, m.FINAL_KD, m.FINAL_N, m.FINAL_DZC
g, a = m.G_DEG_PER_PWM, m.A_POLE           # plant g / (s (s + a)), angle in deg, input in PWM
COUNT = 1 / m.ks_counts_per_deg(4)         # one encoder count [deg]
NEED = m.DZ_HI - DZC[0] + 0.5              # PID output that moves the shaft (whole PWM steps)


def gains(kd=KD, z1=Z1, z2=Z2, n=N):
    return m.PIDGains(kd * (z1 + z2), kd * z1 * z2, kd, n)


# --------------------------------------------------------------- full simulation
def evaluate(gn, plant="linear"):
    """Worst value of the four steps, margins, and whether every requirement is met."""
    ms = t.matrix(gn, DZC, plant)
    pm, gm, wc = t.margins(gn)
    ts = max(x.ts if math.isfinite(x.ts) else math.inf for x in ms)
    ok = t.meets_spec(ms) and pm >= t.MIN_PM and gm >= t.MIN_GM
    return dict(g=gn, os=max(x.os_pct for x in ms), ts=ts, ess=max(abs(x.ess) for x in ms),
                pm=pm, gm=gm, wc=wc, ok=ok, spec=t.meets_spec(ms))


def show(label, r):
    print(f"  {label:10s} Kp={r['g'].kp:5.2f} Ki={r['g'].ki:5.2f} Kd={r['g'].kd:.2f}  PM={r['pm']:4.1f} GM={r['gm']:4.1f}  "
          f"worst OS={r['os']:4.1f}% ts={r['ts']:4.2f}s |ess|={r['ess']:4.2f}  {'meets all' if r['ok'] else '-'}")


def wider_dead_zone(args, extra=5.0):
    """|error| after 3 s and 6 s, single steps from rest, real dead zone `extra` PWM wider than measured."""
    z2, (r0, r1) = args
    gn = gains(z2=z2) if z2 else m.PIDGains(KD * Z1, 0, KD, N)
    old = m.DZ_LO, m.DZ_HI
    m.DZ_LO, m.DZ_HI = old[0] - extra, old[1] + extra
    try:
        r = m.simulate(gn, m.step_ref(r0, r1), 6.1, theta0_deg=r0, dzc=DZC)
    finally:
        m.DZ_LO, m.DZ_HI = old
    return abs(r1 - r.y[310]), abs(r1 - r.y[-1])


def hunting(comp):
    """Encoder counts passed during the last second of the four holds."""
    r = m.run_performance_matrix(gains(), plant="linear", sequential=True, dzc=comp)[0][2]
    return sum(int((np.diff(r.y[(r.t >= 2.1 + 3 * k) & (r.t < 3.1 + 3 * k)]) != 0).sum()) for k in range(4))


# --------------------------------------------------------------- phase margin
def loop(gn, w, ts):
    """(controller, plant with sample-and-hold) at frequency w."""
    nd, dd, _ = signal.cont2discrete(([g], [1, a, 0]), ts, method="zoh")
    z = np.exp(1j * w * ts)
    c = gn.kp + gn.ki * ts / (z - 1) + gn.kd * gn.n * (1 - 1 / z) / ((1 + gn.n * ts) - 1 / z)
    return c, np.polyval(nd.ravel(), z) / np.polyval(dd, z)


def crossover(gn, ts):
    w = np.linspace(5, 0.95 * math.pi / ts, 3000)
    c, p = loop(gn, w, ts)
    k = np.nonzero((np.abs(c * p)[:-1] > 1) & (np.abs(c * p)[1:] <= 1))[0][-1]
    return brentq(lambda x: abs(np.prod(loop(gn, x, ts))) - 1, w[k], w[k + 1])


def phase_margin(gn, ts=m.TS):
    c, p = loop(gn, crossover(gn, ts), ts)
    return (math.degrees(np.angle(c * p)) + 360) % 360 - 180


# --------------------------------------------------------------- figure
def closed_loop_poles(kd):
    gn = gains(kd)
    return np.roots([1, a + g * kd, g * gn.kp, g * gn.ki])


def figure(kds, res):
    lo, hi = min(k for k, r in zip(kds, res) if r["ok"]), max(k for k, r in zip(kds, res) if r["ok"])
    ink = "#1b2631"
    fig = plt.figure(figsize=(rep.W, 3.0))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.15, 1], hspace=0.25, wspace=0.28)
    ax = fig.add_subplot(gs[:, 0])
    grid = np.concatenate([np.linspace(1e-5, 0.02, 1500), np.linspace(0.02, 1.2, 3000), np.geomspace(1.2, 60, 1500)])
    p = np.array([closed_loop_poles(k) for k in grid]).ravel()
    ax.plot(p.real, p.imag, ".", ms=1.3, color=rep.NAVY)
    ax.plot([0, -34], [0, 34], [0, -34], [0, -34], color=rep.GREY, lw=0.8, ls="--")
    ax.text(2, 26, r"dashed: $\zeta$ = 0.707", fontsize=7.5, ha="center", color=ink)
    ax.plot([0, -a], [0, 0], "x", ms=7, mew=1.6, color=ink)
    ax.plot([-Z1, -Z2], [0, 0], "o", ms=7, mfc="white", mew=1.4, color=ink)
    for x, txt in ((-Z1, "zero\n−30"), (-18, "pole\n−14.95"), (3.5, "2 poles at 0\nzero −0.5")):
        ax.annotate(txt, (x, 0), xytext=(0, -9), textcoords="offset points", ha="center", va="top", fontsize=7)
    for kd, dx, dy in ((a / g, 9, 4), (KD, -17, -15)):
        q = closed_loop_poles(kd)
        q = q[np.argmax(q.imag)]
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
        ax.axhline(lim, color=ink, lw=0.8, ls="--")
        y = [min(r[key], ylim[1] * 1.5) for r in res]
        ax.plot(kds, y, color=rep.NAVY, marker="o", ms=2.2, lw=1.2)
        j = int(np.argmin(np.abs(np.array(kds) - KD)))
        ax.plot(kds[j], y[j], "o", ms=6, color=rep.ORANGE, mec="white", mew=1, zorder=5)
        ax.set_ylim(*ylim); ax.set_xlim(kds[0], kds[-1]); ax.set_ylabel(lab); ax.set_title(ttl)
        ax.text(kds[-1] - 0.005, lim, "minimum 45°" if key == "pm" else "maximum 0.5 s", fontsize=7,
                ha="right", va="bottom")
        if key == "pm":
            ax.annotate(f"chosen $K_d$ = {KD:.2f}", (kds[j], y[j]), xytext=(2, 12),
                        textcoords="offset points", fontsize=7.5)
        ax.tick_params(labelbottom=(k == 1))
    ax.set_xlabel("$K_d$ (zeros fixed at −30 and −0.5)")
    rep.save(fig, "fig_zeros_design")


def main():
    pool = ProcessPoolExecutor()
    f, up = gains(), math.degrees

    print("STEP 1  large zero z1 (integral term left out)")
    z5 = -math.log(0.05) / math.hypot(math.pi, math.log(0.05))
    zmin = math.sqrt(a / Z1)
    print(f"  5 % overshoot of a pole pair <-> zeta = {z5:.3f}   ->  z1 <= {a:.2f} / {z5:.3f}^2 = {a / z5**2:.1f}")
    print(f"  z1 = 30 (2a = {2 * a:.1f}): zeta_min = {zmin:.3f} at Kd = {a / g:.3f} (overshoot of the pair "
          f"{100 * math.exp(-math.pi * zmin / math.sqrt(1 - zmin**2)):.1f} %),  circle radius {math.sqrt(Z1 * (Z1 - a)):.1f}")
    print(f"  braking from top speed: z1 <= {a * (1 + 210 / 200):.1f} (forward), {a * (1 + 200 / 210):.1f} (reverse)")
    zs = list(range(20, 42))
    for z, r in zip(zs, pool.map(evaluate, [gains(z1=float(z)) for z in zs])):
        show(f"z1 = {z}", r)
    small = [m.simulate(f, m.step_ref(0, x), 3.1, dzc=DZC).y.max() - x for x in range(5, 11)]
    print(f"  small steps (5 to 10 deg, PWM hardly saturated) overshoot by {min(small):.1f} to {max(small):.1f} deg")

    print("\nSTEP 2  small zero z2")
    print(f"  the shaft moves when the PID output exceeds {NEED:.1f} PWM;  P term: 2 counts ({2 * COUNT:.2f} deg) "
          f"{f.kp * 2 * COUNT:.1f}, 3 counts ({3 * COUNT:.2f} deg) {f.kp * 3 * COUNT:.1f} PWM")
    area, two = a / (g * KD * Z1), 100 * 2 * COUNT / 45
    print(f"  error area on the way up {area:.4f} s  ->  tail {100 * area:.2f} % x z2;  2 counts = {two:.2f} % of 45 deg")
    print(f"  {100 * area:.2f} z2 + {two:.2f} <= 2   ->  z2 <= {(2 - two) / (100 * area):.2f}"
          f"   (Kd = 0.27: {(2 - two) * 0.27 / KD / (100 * area):.2f},  Kd = 0.31: {(2 - two) * 0.31 / KD / (100 * area):.2f})")
    print(f"  phase cost at crossover {up(math.atan(Z2 / crossover(f, m.TS))):.1f} deg;  poles without / with integral term: "
          f"{np.round(np.roots([1, a + g * KD, g * KD * Z1]), 2)[0]:.2f} / {closed_loop_poles(KD)[0]:.2f}, {closed_loop_poles(KD)[2].real:.3f}")
    print(f"  phase margin 45 deg reached at z2 = {brentq(lambda z: phase_margin(gains(z2=z)) - 45, 0.5, 6):.1f}")
    zs = [1e-9] + [round(0.05 * k, 2) for k in range(1, 21)] + [1.25, 1.5, 1.75, 2.0, 2.25, 2.5, 3.0]
    for z, r in zip(zs, pool.map(evaluate, [gains(z2=z) for z in zs])):
        show(f"z2 = {z:.2f}", r)
    steps = [(r0, r1) for r0, r1 in m.PERF_TESTS]
    print("  dead zone 5 PWM wider than measured, largest error of the four steps after 3 s / 6 s:")
    for z in (0, 0.1, 0.25, 0.5):
        e = np.array(list(pool.map(wider_dead_zone, [(z, s) for s in steps])))
        print(f"    z2 = {z:<4}  {e[:, 0].max():.2f} / {e[:, 1].max():.2f} deg" + ("   (P and D only)" if z == 0 else ""))

    print("\nSTEP 3  sweep of Kd (z1 = 30, z2 = 0.5)")
    kds = [round(0.05 + 0.01 * k, 2) for k in range(46)]
    res = list(pool.map(evaluate, [gains(k) for k in kds]))
    rows = []
    for k, r in zip(kds, res):
        show(f"Kd = {k:.2f}", r)
        if k in (0.10, 0.20, 0.25, 0.26, 0.27, 0.28, 0.29, 0.30, 0.31, 0.32, 0.40, 0.50):
            b = (lambda s: f"\\textbf{{{s}}}") if k == KD else (lambda s: s)
            rows.append(" & ".join(b(x) for x in (f"{k:.2f}", f"{r['g'].kp:.2f}", f"{r['g'].ki:.2f}", f"{r['pm']:.1f}",
                        f"{r['gm']:.1f}", f"{r['os']:.1f}", f"{r['ts']:.2f}", f"{r['ess']:.2f}",
                        "yes" if r["ok"] else "no")) + " \\\\")
    good = [(r["ts"], k) for k, r in zip(kds, res) if r["ok"]]
    print(f"  meets everything: {min(k for _, k in good):.2f} to {max(k for _, k in good):.2f};  "
          f"shortest settling time: Kd = {min(good)[1]:.2f} ({min(good)[0]:.2f} s)")
    lo = gains(0.26)
    r = m.simulate(lo, m.step_ref(0, 45), 3.1, dzc=DZC)
    i0, p4 = r.i[27], lo.kp * 4 * COUNT                    # shaft stopped 0.17 s after the step
    print(f"  Kd = 0.26, 0->45 deg: stopped 4 counts too far: friction {NEED:.1f} + integral term {i0:.1f} PWM > P term {p4:.1f} PWM;"
          f"  integral term falls {lo.ki * 4 * COUNT:.2f} PWM/s -> moves again 0.17 + {(NEED + i0 - p4) / (lo.ki * 4 * COUNT):.2f} s after the step")
    wc = crossover(f, m.TS)
    c, p = loop(f, wc, m.TS)
    print(f"  phase at wc = {wc:.1f} rad/s: plant integrator -90, motor pole {-up(math.atan(wc / a)):.1f}, hold {-up(wc * m.TS / 2):.1f}, "
          f"PID {up(np.angle(c)):+.1f} (ideal PID {up(math.atan(wc / Z1) + math.atan(wc / Z2)) - 90:+.1f})  ->  PM = {phase_margin(f):.1f} deg")

    print("\nSTEP 4  the other constants")
    print(f"  N:  45 deg margin needs N >= {brentq(lambda n: phase_margin(gains(n=n)) - 45, 100, 250):.0f} rad/s;  one count makes the D term jump "
          f"{KD * N * COUNT / (1 + N * m.TS):.1f} PWM (N = 250), {KD * COUNT / m.TS:.1f} PWM without filter")
    print(f"  Ts: 45 deg margin needs Ts <= {1e3 * brentq(lambda x: phase_margin(f, x) - 45, 0.005, 0.02):.1f} ms;  "
          f"PM = {phase_margin(f, 0.005):.0f} deg at 5 ms, {phase_margin(f, 0.02):.0f} deg at 20 ms")
    print("  compensation, counts passed during the last second of the four holds: "
          + ",  ".join(f"{x:.0f}/{y:.0f}: {hunting((x, y))}" for x, y in ((50., 40.), (55., 45.))))

    figure(kds, res)
    (rep.GEN / "zeros_sweep_rows.tex").write_text("\n".join(rows) + "\n")
    assert abs(f.kp - m.FINAL_KP) < 1e-9 and abs(f.ki - m.FINAL_KI) < 1e-9, "dcmotor.py holds different final gains"
    print(f"\nRESULT  Kp = {KD} x 30.5 = {f.kp:.2f},  Ki = {KD} x 15 = {f.ki:.1f},  Kd = {KD}")
    print("\nCHECK   the values that pass, on the data-driven motor model (same zeros)")
    kds = [0.27, 0.28, 0.29, 0.30, 0.31]
    for k, r, rob in zip(kds, pool.map(evaluate, [gains(k) for k in kds], ["hw"] * 5), pool.map(t.robustness, [gains(k) for k in kds])):
        show(f"Kd = {k:.2f}", r)
        print(f"             {sum(ok for _, _, ok in rob)} of {len(rob)} motors with changed parameters meet OS, ts and |ess|")


if __name__ == "__main__":
    main()
