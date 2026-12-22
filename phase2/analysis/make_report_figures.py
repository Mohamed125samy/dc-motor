#!/usr/bin/env python3
"""
make_report_figures.py - figures, tables and numbers for the Phase 2 report.

    python3 phase2/analysis/make_report_figures.py

Writes phase2/report/figures/*.pdf and phase2/report/generated/*.tex.

Simulation results come from dcmotor.py, which has the same blocks, parameters and
discrete PID as the Simulink model built by phase2/matlab/build_closed_loop_model.m.
The MATLAB scripts run the same tests in Simulink; compare the two before submitting.

Hardware results: save the GUI exports in phase2/data/hardware/ as
    hw_matrix.csv  - "Export matrix data (CSV)" after "Run matrix test"
    hw_trials.csv  - "Export trials (CSV)" after the four tuning trials (presets 1-4)
    hw_final.csv   - "Export trials (CSV)" after one trial with the final gains
                     (e.g. 0 -> 120 deg)
then re-run this script and recompile the report: the hardware figures, the
trial table and the side-by-side performance matrix are filled in automatically.
"""
from __future__ import annotations

import logging
import math
import pathlib
import shutil
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from scipy import signal

logging.getLogger("fontTools").setLevel(logging.ERROR)

HERE = pathlib.Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
import dcmotor as m  # noqa: E402
import tune_pid  # noqa: E402

FIG = ROOT / "phase2" / "report" / "figures"
GEN = ROOT / "phase2" / "report" / "generated"
HWD = ROOT / "phase2" / "data" / "hardware"
FIG.mkdir(parents=True, exist_ok=True)
GEN.mkdir(parents=True, exist_ok=True)

# ----------------------------------------------------------------- style
for f in (ROOT / "phase2" / "report" / "fonts").glob("*.ttf"):
    font_manager.fontManager.addfont(str(f))
plt.rcParams.update({
    "font.family": "Noto Sans",
    "font.stretch": "semi-condensed",
    "font.size": 8.5,
    "axes.titlesize": 9,
    "axes.labelsize": 8.5,
    "legend.fontsize": 7.5,
    "xtick.labelsize": 7.5,
    "ytick.labelsize": 7.5,
    "axes.grid": True,
    "grid.color": "#dfe5ec",
    "grid.linewidth": 0.6,
    "axes.edgecolor": "#5a6877",
    "axes.linewidth": 0.7,
    "lines.linewidth": 1.5,
    "figure.dpi": 150,
    "savefig.bbox": "tight",
    "savefig.pad_inches": 0.02,
    "mathtext.fontset": "cm",
    "pdf.fonttype": 42,
})
NAVY, ORANGE, GREEN, RED, PURPLE, GREY = "#0d3b66", "#e8811a", "#1b7f3b", "#b3261e", "#6b4fa0", "#8592a0"
W = 6.3  # text width [in]

G = m.PIDGains(m.FINAL_KP, m.FINAL_KI, m.FINAL_KD, m.FINAL_N)
DZC = m.FINAL_DZC
KS = m.ks_counts_per_deg(4)
TRIALS = [  # name, gains, compensation
    ("Trial 1: P only", m.PIDGains(9, 0, 0, 250), (0, 0)),
    ("Trial 2: PD", m.PIDGains(9, 0, 0.28, 250), (0, 0)),
    ("Trial 3: PID", m.PIDGains(9, 5, 0.28, 250), (0, 0)),
    ("Trial 4: PID + dead-zone comp. (final)", m.PIDGains(9, 5, 0.28, 250), (50, 40)),
]
FINAL_STEP = (0.0, 120.0)
TRIAL_STEP = (0.0, 90.0)

macros: dict[str, str] = {}


def mac(name: str, value, fmt: str = "{}"):
    if not name.isalpha():
        raise ValueError(name)
    if isinstance(value, float) and not math.isfinite(value):
        macros[name] = "--"
    else:
        macros[name] = fmt.format(value)


def fnum(x, d=2):
    return "--" if x is None or (isinstance(x, float) and not math.isfinite(x)) else f"{x:.{d}f}"


def save(fig, name):
    fig.savefig(FIG / f"{name}.pdf")
    plt.close(fig)
    print("  figure", name)


# ======================================================================== numbers
def design_numbers():
    a, b, g = m.A_POLE, m.B_GAIN, m.G_DEG_PER_PWM
    mac("plantA", a, "{:.2f}"); mac("plantB", b, "{:.2f}"); mac("plantG", g, "{:.2f}")
    kp, ki, kd, n = G.kp, G.ki, G.kd, G.n
    mac("Kp", kp, "{:g}"); mac("Ki", ki, "{:g}"); mac("Kd", kd, "{:g}"); mac("Nf", n, "{:g}")
    mac("DZCf", DZC[0], "{:g}"); mac("DZCr", DZC[1], "{:g}")
    mac("Ulim", 255 - DZC[0], "{:g}"); mac("Llim", 255 - DZC[1], "{:g}")
    num = g * np.array([kd, kp, ki])
    den = np.array([1.0, a + g * kd, g * kp, g * ki])
    for nm, v in zip(("Tnumtwo", "Tnumone", "Tnumzero"), num):
        mac(nm, v, "{:.2f}")
    for nm, v in zip(("Tdentwo", "Tdenone", "Tdenzero"), den[1:]):
        mac(nm, v, "{:.2f}")
    poles = np.roots(den)
    zeros = np.roots(num)
    cp = poles[np.abs(poles.imag) > 1e-9][0]
    rp = poles[np.abs(poles.imag) <= 1e-9].real[0]
    wn, zeta = abs(cp), -cp.real / abs(cp)
    mac("pRe", -cp.real, "{:.2f}"); mac("pIm", abs(cp.imag), "{:.2f}"); mac("pReal", -rp, "{:.3f}")
    mac("zOne", -zeros.real.max(), "{:.3f}"); mac("zTwo", -zeros.real.min(), "{:.2f}")
    mac("wn", wn, "{:.1f}"); mac("zetaCL", zeta, "{:.2f}")
    # filtered PID (4th order)
    # C(s) = (Kp s(s+N) + Ki (s+N) + Kd N s^2) / (s (s+N))
    c_num = np.array([kp + kd * n, kp * n + ki, ki * n])
    c_den = np.array([1.0, n, 0.0])
    l_num = g * c_num
    l_den = np.polymul(c_den, [1.0, a, 0.0])
    t_den = np.polyadd(l_den, l_num)
    p4 = np.roots(t_den)
    mac("pFilt", -p4.real.min(), "{:.1f}")
    cp4 = p4[np.abs(p4.imag) > 1e-9][0]
    mac("pFiltRe", -cp4.real, "{:.2f}"); mac("pFiltIm", abs(cp4.imag), "{:.2f}")
    # margins: continuous and discrete (ZOH, FE integrator, BE filter)
    w = np.logspace(-1, np.log10(math.pi / m.TS * 0.999), 20000)
    sw = 1j * w
    Lc = (kp + ki / sw + kd * n * sw / (sw + n)) * g / (sw * (sw + a))
    nd, dd, _ = signal.cont2discrete(([g], [1, a, 0]), m.TS, method="zoh")
    z = np.exp(1j * w * m.TS)
    Gd = np.polyval(nd.ravel(), z) / np.polyval(dd, z)
    Cd = kp + ki * m.TS / (z - 1) + kd * n * (1 - 1 / z) / ((1 + n * m.TS) - 1 / z)
    Ld = Cd * Gd

    def margins(L):
        mag = np.abs(L); ph = np.unwrap(np.angle(L))
        k = np.nonzero((mag[:-1] >= 1) & (mag[1:] < 1))[0][-1]
        pm = 180 + np.degrees(ph[k])
        j = np.nonzero(np.diff(np.sign(np.degrees(ph) + 180)))[0]
        gm = 20 * np.log10(1 / mag[j[0]]) if j.size else float("inf")
        wg = w[j[0]] if j.size else float("nan")
        return pm, w[k], gm, wg
    pmc, wcc, _, _ = margins(Lc)
    pmd, wcd, gmd, wgd = margins(Ld)
    mac("PMc", pmc, "{:.1f}"); mac("wcc", wcc, "{:.1f}")
    mac("PMd", pmd, "{:.1f}"); mac("wcd", wcd, "{:.1f}"); mac("GMd", gmd, "{:.1f}"); mac("wgd", wgd, "{:.0f}")
    return dict(a=a, b=b, g=g, num=num, den=den, w=w, Lc=Lc, Ld=Ld, pmd=pmd, wcd=wcd, gmd=gmd, wgd=wgd,
                c_num=c_num, c_den=c_den, t_den=t_den, l_num=l_num)


# ======================================================================== figures
def fig_driver_model():
    """Why the hardware will differ: Phase 1 linear model vs data-driven model vs logs."""
    p2, rep = m.fit_hw_like_model(("est1", "val2"))
    p4, rep4 = m.fit_hw_like_model(m.PHASE1_LOGS)
    mac("hwAtwo", p2[0], "{:.2f}"); mac("hwWtwo", p2[1], "{:.2f}"); mac("hwCtwo", p2[2], "{:.1f}")
    mac("hwA", p4[0], "{:.2f}"); mac("hwW", p4[1], "{:.2f}"); mac("hwC", p4[2], "{:.1f}")
    fits = {n: v for n, v in rep.items()}
    mac("hwFitMin", min(v[2] for v in fits.values()), "{:.1f}")
    mac("hwFitVal", min(v[2] for n, v in fits.items() if not v[3]), "{:.1f}")
    lin_fit = {}
    fig, axs = plt.subplots(1, 2, figsize=(W, 2.45))
    pw = np.linspace(40, 255, 300)
    ax = axs[0]
    D = pw / 255
    wl = m.B_GAIN / m.A_POLE * m.KDR * np.array([m.dead_zone(x) for x in pw])
    wh = np.where(p2[1] - p2[2] / (p2[0] * D) > 0, p2[1] - p2[2] / (p2[0] * D), 0)
    ax.plot(pw, wl * 60 / (2 * np.pi), color=NAVY, label="Phase 1 linear model")
    ax.plot(pw, wh * 60 / (2 * np.pi), color=ORANGE, label="average-current model")
    for n in m.PHASE1_LOGS:
        tt, th, pwm_ = m.load_phase1_log(n)
        msk = tt > tt[-1] - 1.0
        wss = np.polyfit(tt[msk], th[msk], 1)[0]
        ax.plot(pwm_, wss * 60 / (2 * np.pi), "o", color=RED, ms=4.5, zorder=5,
                label="measured (Phase 1 logs)" if n == "est1" else None)
        e = m.phase1_linear_open_loop(pwm_, tt[tt >= 0]) - th[tt >= 0]
        lin_fit[n] = 100 * (1 - np.linalg.norm(e) / np.linalg.norm(th[tt >= 0] - th[tt >= 0].mean()))
    ax.set_xlabel("PWM command"); ax.set_ylabel("steady output speed [rpm]")
    ax.set_title("(a) speed vs PWM"); ax.legend(loc="lower right"); ax.set_xlim(40, 255); ax.set_ylim(0, 270)
    ax = axs[1]
    cols = {"est1": NAVY, "val1": GREEN, "est2": PURPLE, "val2": RED}
    for n in ("est1", "val1", "est2", "val2"):
        tt, th, pwm_ = m.load_phase1_log(n)
        msk = tt >= 0
        ax.plot(tt[msk], th[msk], color=cols[n], lw=2.2, alpha=0.35)
        ax.plot(tt[msk], m.hw_like_open_loop(p2, pwm_, tt[msk]), color=cols[n], lw=1.0, ls="--")
        ax.plot(tt[msk], m.phase1_linear_open_loop(pwm_, tt[msk]), color=cols[n], lw=0.9, ls=":")
        ax.text(tt[msk][-1] + 0.03, th[msk][-1] + {"val2": 1.2, "est2": -1.2}.get(n, 0), f"{pwm_:.0f}",
                color=cols[n], fontsize=7, va="center")
    ax.plot([], [], color=GREY, lw=2.2, alpha=0.5, label="measured")
    ax.plot([], [], color=GREY, ls="--", lw=1, label="average-current model")
    ax.plot([], [], color=GREY, ls=":", lw=1, label="Phase 1 linear model")
    ax.set_xlabel("time since step [s]"); ax.set_ylabel(r"$\theta_o$ [rad]")
    ax.set_title("(b) open-loop steps (PWM labelled)"); ax.legend(loc="upper left"); ax.set_xlim(0, 2.6)
    fig.tight_layout()
    save(fig, "fig_driver_model")
    rows = []
    names = {"est1": "est1.csv", "val1": "val1.csv", "est2": "est2.csv", "val2": "val2.csv"}
    for n in ("est1", "val1", "est2", "val2"):
        pwm_, rmse, fit, used = rep[n]
        rows.append(f"\\texttt{{{names[n]}}} & {pwm_:.0f} & {'fit' if used else 'validation'} & "
                    f"{lin_fit[n]:.1f} & {fit:.1f} \\\\")
    (GEN / "driver_fit_rows.tex").write_text("\n".join(rows) + "\n")


def fig_cl_verify(d):
    """Linear-mode block diagram (replica) vs reduced T(z) and T(s)."""
    amp, t_end, t0 = 90.0, 1.0, 0.1
    # step at t0 > 0 (controller at rest before it), exactly as cl_transfer_function.m
    res = m.simulate(G, m.step_ref(0, amp, t0), t0 + t_end, 0.0, plant="linear",
                     quantize=False, linear_actuator=True)
    keep = res.t >= t0 - 1e-9
    t_bd, th_bd = res.t[keep] - t0, res.theta[keep]
    a, g = d["a"], d["g"]
    # T(z) with ZOH plant and the discrete PID
    nd, dd, _ = signal.cont2discrete(([g], [1, a, 0]), m.TS, method="zoh")
    nd = nd.ravel()
    kp, ki, kd, n, Ts = G.kp, G.ki, G.kd, G.n, m.TS
    # C(z) = Kp + Ki Ts/(z-1) + Kd N (z-1)/((1+N Ts) z - 1)
    c1 = np.polymul([kp], np.polymul([1, -1], [1 + n * Ts, -1]))
    c2 = np.polymul([ki * Ts], [1 + n * Ts, -1])
    c3 = np.polymul([kd * n], np.polymul([1, -1], [1, -1]))
    cn = np.polyadd(np.polyadd(c1, c2), c3)
    cdn = np.polymul([1, -1], [1 + n * Ts, -1])
    ln_ = np.polymul(cn, nd); ld_ = np.polymul(cdn, dd)
    tz = signal.dlti(ln_, np.polyadd(ld_, ln_), dt=Ts)
    k = np.arange(int(t_end / Ts) + 1)
    _, yz = signal.dstep(tz, n=len(k))
    yz = amp * np.squeeze(yz[0])
    ts_ = signal.lti(np.polymul([1.0], d["l_num"]), d["t_den"])
    tc = np.linspace(0, t_end, 2001)
    _, yc = signal.step(ts_, T=tc)
    yc *= amp
    nn = min(len(th_bd), len(yz))
    err = np.abs(th_bd[:nn] - yz[:nn]).max()
    mant, expo = f"{err:.0e}".split("e")
    mac("verifyErr", f"{mant}\\times10^{{{int(expo)}}}")
    # linear (unsaturated) step metrics of the reduced loop
    mz = m.step_metrics(k * Ts, yz, 0.0, amp, 0.0)
    mc = m.step_metrics(tc, yc, 0.0, amp, 0.0)
    mac("linOSz", mz.os_pct, "{:.1f}"); mac("linTsz", mz.ts, "{:.2f}")
    mac("linOSc", mc.os_pct, "{:.1f}"); mac("linTsc", mc.ts, "{:.2f}")
    # largest step that keeps the first PID output unsaturated: (Kp + Kd N/(1+N Ts)) dtheta < 255 - comp
    kick = G.kp + G.kd * G.n / (1 + G.n * m.TS)
    mac("linMaxStep", (255 - DZC[0]) / kick, "{:.0f}")
    mac("kickGain", kick, "{:.1f}")
    fig, ax = plt.subplots(figsize=(W * 0.62, 2.3))
    ax.plot(t_bd, th_bd, color=NAVY, lw=2.6, alpha=0.55, label="full block diagram, linear mode")
    ax.step(k * Ts, yz, where="post", color=ORANGE, lw=1.1, ls="--", label=r"reduced $T(z)$ (ZOH, $T_s$ = 10 ms)")
    ax.plot(tc, yc, color=GREEN, lw=1.0, ls=":", label=r"reduced $T(s)$ (continuous)")
    ax.set_xlabel("time since step [s]"); ax.set_ylabel(r"$\theta$ [deg]"); ax.set_xlim(0, t_end)
    ax.legend(loc="lower right")
    save(fig, "fig_cl_verify")


def fig_bode(d):
    w, Lc, Ld = d["w"], d["Lc"], d["Ld"]
    fig, axs = plt.subplots(2, 1, figsize=(W * 0.62, 3.1), sharex=True)
    axs[0].semilogx(w, 20 * np.log10(np.abs(Lc)), color=GREY, lw=1, ls="--", label="continuous $C(s)G(s)$")
    axs[0].semilogx(w, 20 * np.log10(np.abs(Ld)), color=NAVY, label=r"discrete $C(z)G_{zoh}(z)$")
    axs[0].axhline(0, color="k", lw=0.6)
    axs[0].set_ylabel("magnitude [dB]"); axs[0].legend(loc="upper right"); axs[0].set_ylim(-40, 80)
    axs[1].semilogx(w, np.degrees(np.unwrap(np.angle(Lc))), color=GREY, lw=1, ls="--")
    axs[1].semilogx(w, np.degrees(np.unwrap(np.angle(Ld))), color=NAVY)
    axs[1].axhline(-180, color="k", lw=0.6)
    axs[1].set_ylabel("phase [deg]"); axs[1].set_xlabel(r"$\omega$ [rad/s]"); axs[1].set_ylim(-300, -60)
    axs[1].annotate(f"PM = {d['pmd']:.1f}° at {d['wcd']:.0f} rad/s", xy=(d["wcd"], -180 + d["pmd"]),
                    xytext=(0.13, -265), fontsize=7.5, arrowprops=dict(arrowstyle="->", lw=0.6))
    axs[0].annotate(f"GM = {d['gmd']:.1f} dB at {d['wgd']:.0f} rad/s", xy=(d["wgd"], -d["gmd"]),
                    xytext=(0.13, -32), fontsize=7.5, arrowprops=dict(arrowstyle="->", lw=0.6))
    axs[1].plot([d["wcd"], d["wcd"]], [-180, -180 + d["pmd"]], color=ORANGE, lw=2)
    axs[1].set_xlim(0.1, math.pi / m.TS)
    fig.tight_layout()
    save(fig, "fig_bode")


def annotate_metrics(ax, met, loc="lower right"):
    txt = (f"$e_{{ss}}$ = {fnum(met.ess)}°\n$t_r$ = {fnum(met.tr, 3)} s\n"
           f"OS = {fnum(met.os_pct, 1)} %\n$t_s$ = {fnum(met.ts)} s")
    x, ha = (0.97, "right") if "right" in loc else (0.03, "left")
    y, va = (0.05, "bottom") if "lower" in loc else (0.95, "top")
    ax.text(x, y, txt, transform=ax.transAxes, ha=ha, va=va, fontsize=7.5,
            bbox=dict(boxstyle="round,pad=0.3", fc="white", ec="#c9d2dc", lw=0.6))


def fig_sim_trials():
    th0, th1 = TRIAL_STEP
    fig, axs = plt.subplots(2, 2, figsize=(W, 4.0), sharex=True, sharey=True)
    rows = []
    for k, ((name, g, dzc), ax) in enumerate(zip(TRIALS, axs.ravel())):
        r = m.simulate(g, m.step_ref(th0, th1, 0.1), 3.1, th0, plant="linear", dzc=dzc)
        met = m.step_metrics(r.t, r.y, th0, th1, 0.1, min_band=1 / KS)
        ax.plot(r.t - 0.1, r.r, color=GREY, lw=1, ls="--")
        ax.plot(r.t - 0.1, r.y, color=NAVY)
        ax.axhspan(th1 - met.band, th1 + met.band, color=GREEN, alpha=0.10, lw=0)
        ax.set_title(f"{name}\n$K_p$ = {g.kp:g}, $K_i$ = {g.ki:g}, $K_d$ = {g.kd:g}, comp. {dzc[0]:g}/{dzc[1]:g}")
        annotate_metrics(ax, met)
        ax.set_xlim(-0.05, 1.5); ax.set_ylim(-5, 125)
        if k >= 2: ax.set_xlabel("time since step [s]")
        if k % 2 == 0: ax.set_ylabel(r"$\theta$ [deg]")
        rows.append(f"{k + 1} & {g.kp:g} & {g.ki:g} & {g.kd:g} & {dzc[0]:g}/{dzc[1]:g} & {fnum(met.ess)} & "
                    f"{fnum(met.tr, 3)} & {fnum(met.os_pct, 1)} & {fnum(met.ts)} \\\\")
        mac("simTrialOS" + "ABCD"[k], met.os_pct, "{:.1f}")
        mac("simTrialEss" + "ABCD"[k], met.ess, "{:.2f}")
        mac("simTrialAbsEss" + "ABCD"[k], abs(met.ess), "{:.2f}")
        mac("simTrialTs" + "ABCD"[k], met.ts if math.isfinite(met.ts) else float("nan"), "{:.2f}")
    fig.tight_layout()
    save(fig, "fig_sim_trials")
    (GEN / "sim_trials_rows.tex").write_text("\n".join(rows) + "\n")


def sim_matrix():
    res = m.run_performance_matrix(G, plant="linear", sequential=True, dzc=DZC)
    resh = m.run_performance_matrix(G, plant="hw", sequential=True, dzc=DZC)
    r = res[0][2]
    fig, axs = plt.subplots(2, 1, figsize=(W, 3.1), sharex=True, gridspec_kw=dict(height_ratios=[2.2, 1]))
    axs[0].step(r.t, r.r, where="post", color=GREY, lw=1, ls="--", label="set-point $r$")
    axs[0].plot(r.t, r.y, color=NAVY, label=r"measured angle $\theta$ (encoder)")
    axs[0].set_ylabel(r"$\theta$ [deg]"); axs[0].legend(loc="upper left"); axs[0].set_ylim(-10, 195)
    axs[1].step(r.t, r.u, where="post", color=PURPLE, lw=1)
    axs[1].set_ylabel("PWM"); axs[1].set_xlabel("t [s]"); axs[1].set_ylim(-280, 280); axs[1].set_xlim(0, r.t[-1])
    fig.tight_layout()
    save(fig, "fig_sim_matrix")
    fig, axs = plt.subplots(1, 4, figsize=(W, 2.0), sharey=True)
    for k, ((th0, th1, rr, met), (_, _, rh, meth), ax) in enumerate(zip(res, resh, axs)):
        tk = 0.1 + 3.0 * k
        sel = (rr.t >= tk - 0.05) & (rr.t < tk + 0.6)
        norm = lambda y: (y - th0) / (th1 - th0)
        ax.axhspan(1 - met.band / abs(th1 - th0), 1 + met.band / abs(th1 - th0), color=GREEN, alpha=0.12, lw=0)
        ax.plot(rr.t[sel] - tk, norm(rr.y[sel]), color=NAVY, label="Phase 1 model")
        ax.plot(rh.t[sel] - tk, norm(rh.y[sel]), color=ORANGE, ls="--", lw=1.2, label="avg-current model")
        ax.set_title(f"{th0:.0f}°$\\to${th1:.0f}°\nOS {met.os_pct:.1f} %, $t_s$ {met.ts:.2f} s")
        ax.set_xlabel("t − t$_{step}$ [s]"); ax.set_xlim(-0.03, 0.6)
        if k == 0:
            ax.set_ylabel(r"$(\theta-\theta_0)/(\theta_1-\theta_0)$"); ax.legend(loc="lower right", fontsize=6.5)
    fig.tight_layout()
    save(fig, "fig_sim_steps")
    rows, rows_h = [], []
    for k, ((th0, th1, _, met), (_, _, _, meth)) in enumerate(zip(res, resh)):
        lab = "ABCD"[k]
        mac("simOS" + lab, met.os_pct, "{:.1f}"); mac("simTs" + lab, met.ts, "{:.2f}")
        mac("simTr" + lab, met.tr, "{:.3f}"); mac("simEss" + lab, met.ess, "{:.2f}")
        mac("hwmOS" + lab, meth.os_pct, "{:.1f}"); mac("hwmTs" + lab, meth.ts, "{:.2f}")
        rows_h.append(f"${th0:.0f}^\\circ\\!\\to\\!{th1:.0f}^\\circ$ & {met.os_pct:.1f} & {met.ts:.2f} & "
                      f"{meth.os_pct:.1f} & {meth.ts:.2f} \\\\")
    (GEN / "model_compare_rows.tex").write_text("\n".join(rows_h) + "\n")
    mac("simOSmax", max(x[3].os_pct for x in res), "{:.1f}")
    mac("simTsmax", max(x[3].ts for x in res), "{:.2f}")
    return res


def fig_final_sim():
    th0, th1 = FINAL_STEP
    r = m.simulate(G, m.step_ref(th0, th1, 0.1), 3.1, th0, plant="linear", dzc=DZC)
    met = m.step_metrics(r.t, r.y, th0, th1, 0.1, min_band=1 / KS)
    fig, axs = plt.subplots(1, 2, figsize=(W, 2.3))
    for ax, xl in zip(axs, (2.5, 0.4)):
        ax.step(r.t - 0.1, r.r, where="post", color=GREY, lw=1, ls="--", label="set-point")
        ax.plot(r.t - 0.1, r.y, color=NAVY, label="measured angle")
        ax.axhspan(th1 - met.band, th1 + met.band, color=GREEN, alpha=0.12, lw=0, label="±2 % band")
        ax.set_xlim(-0.05, xl); ax.set_xlabel("time since step [s]")
    axs[0].set_ylabel(r"$\theta$ [deg]"); axs[0].legend(loc="center right"); axs[0].set_title(r"(a) final gains, 0°$\to$120°")
    axs[1].set_ylim(th1 - 6, th1 + 4); axs[1].set_title("(b) zoom on the arrival")
    annotate_metrics(axs[1], met)
    fig.tight_layout()
    save(fig, "fig_final_sim")
    mac("finOS", met.os_pct, "{:.1f}"); mac("finTs", met.ts, "{:.2f}"); mac("finTr", met.tr, "{:.3f}"); mac("finEss", met.ess, "{:.2f}")


def rest_and_robustness():
    """What the controller does at rest, and how the design copes with a different motor."""
    u, pwm, move = [], [], []
    for plant in ("linear", "hw"):
        r = m.run_performance_matrix(G, plant=plant, sequential=True, dzc=DZC)[0][2]
        for k in range(len(m.PERF_TESTS)):
            t0 = 0.1 + 3.0 * k
            s = (r.t >= t0 + 2.5) & (r.t < t0 + 3.0)          # last 0.5 s of each hold
            u.append(r.p[s] + r.i[s] + r.d[s]); pwm.append(np.abs(r.u[s])); move.append(np.ptp(r.y[s]))
    u, pwm = np.concatenate(u), np.concatenate(pwm)
    mac("restUlo", float(u.min()), "{:.0f}"); mac("restUhi", float(u.max()), "{:.0f}")
    mac("restPWMlo", float(pwm.min()), "{:.0f}"); mac("restPWMhi", float(pwm.max()), "{:.0f}")
    mac("restMove", float(max(move)), "{:.2f}")
    rob = tune_pid.robustness()
    steps = [x for _, ms, _ in rob for x in ms]
    mac("robTotal", len(rob)); mac("robMeet", sum(ok for *_, ok in rob))
    mac("robOSmax", max(x.os_pct for x in steps), "{:.1f}")
    mac("robEssMax", max(abs(x.ess) for x in steps), "{:.1f}")
    mac("robTsMax", max(x.ts for x in steps if math.isfinite(x.ts)), "{:.1f}")
    mac("robNever", sum(not math.isfinite(x.ts) for x in steps))


# ======================================================================== hardware
def read_gui_csv(path: pathlib.Path):
    meta, cols, rows = {}, None, []
    for ln in path.read_text(encoding="utf-8", errors="replace").splitlines():
        ln = ln.strip()
        if not ln:
            continue
        if ln.startswith("#"):
            body = ln[1:].strip()
            if body.startswith("source:"):
                meta["source"] = body[7:].strip()
            elif body.startswith("gains:"):
                for tok in body[6:].split():
                    if "=" in tok:
                        k, v = tok.split("=", 1)
                        try:
                            meta[k] = float(v.lstrip("x"))
                        except ValueError:
                            pass
            elif body.startswith("hold_s="):
                for tok in body.split():
                    k, v = tok.split("=")
                    meta[k] = float(v)
            continue
        if cols is None:
            cols = ln.split(",")
            continue
        rows.append([float(x) if x not in ("", "NaN") else math.nan for x in ln.split(",")])
    data = np.array(rows)
    return meta, {c: k for k, c in enumerate(cols)}, data


def hardware(sim_res):
    flags = {"hwmatrix": False, "hwtrials": False, "hwfinal": False}
    simulated_source = False
    # remove figures/tables left over from a previous run whose CSV is gone
    for csv, outs in (("hw_matrix.csv", ["figures/fig_hw_matrix.pdf"]),
                      ("hw_trials.csv", ["figures/fig_hw_trials.pdf", "generated/hw_trials_rows.tex"]),
                      ("hw_final.csv", ["figures/fig_hw_final.pdf"])):
        if not (HWD / csv).exists():
            for o in outs:
                (FIG.parent / o).unlink(missing_ok=True)
    f = HWD / "hw_matrix.csv"
    if f.exists():
        meta, c, d = read_gui_csv(f)
        simulated_source |= "SIMULATED" in meta.get("source", "")
        minband = 360.0 / meta.get("CPR", 1496)
        band = meta.get("band_pct", 2.0)
        gh = m.PIDGains(meta.get("Kp", G.kp), meta.get("Ki", G.ki), meta.get("Kd", G.kd), meta.get("N", G.n))
        dzh = (meta.get("comp_fwd", DZC[0]), meta.get("comp_rev", DZC[1]))
        hold = meta.get("hold_s", 3.0)
        sres = m.run_performance_matrix(gh, plant="linear", sequential=True, dzc=dzh, t_hold=hold)
        fig, axs = plt.subplots(2, 2, figsize=(W, 4.0))
        rows = []
        for k, ax in enumerate(axs.ravel()):
            sel = d[:, c["step"]] == k + 1
            th0, th1 = d[sel, c["theta0_deg"]][0], d[sel, c["theta1_deg"]][0]
            t, y = d[sel, c["t_since_step_s"]], d[sel, c["angle_deg"]]
            mh = m.step_metrics(t, y, th0, th1, 0.0, band_pct=band, min_band=minband)
            _, _, rs, ms = sres[k]
            tk = 0.1 + hold * k
            ss = (rs.t >= tk - 1e-9) & (rs.t < tk + hold - 1e-9)
            ax.axhspan(th1 - mh.band, th1 + mh.band, color=GREEN, alpha=0.12, lw=0)
            ax.plot(rs.t[ss] - tk, rs.y[ss], color=NAVY, label="simulation")
            ax.plot(t, y, color=ORANGE, lw=1.4, label="hardware")
            ax.set_xlim(-0.02, min(1.2, hold)); ax.set_xlabel("time since step [s]"); ax.set_ylabel(r"$\theta$ [deg]")
            ax.set_title(f"{th0:.0f}°$\\to${th1:.0f}°: OS {ms.os_pct:.1f} / {mh.os_pct:.1f} %, "
                         f"$t_s$ {fnum(ms.ts)} / {fnum(mh.ts)} s")
            if k == 0:
                ax.legend(loc="lower right")
            lab = "ABCD"[k]
            mac("hwOS" + lab, mh.os_pct, "{:.1f}"); mac("hwTs" + lab, mh.ts, "{:.2f}")
            rows.append(f"${th0:.0f}^\\circ\\!\\to\\!{th1:.0f}^\\circ$ & {ms.os_pct:.1f} & {fnum(ms.ts)} & "
                        f"{mh.os_pct:.1f} & {fnum(mh.ts)} & {fnum(mh.tr, 3)} & {fnum(mh.ess)} \\\\")
        fig.tight_layout()
        save(fig, "fig_hw_matrix")
        (GEN / "matrix_rows.tex").write_text("\n".join(rows) + "\n")
        flags["hwmatrix"] = True
    f = HWD / "hw_trials.csv"
    if f.exists():
        meta, c, d = read_gui_csv(f)
        ids = sorted(set(d[:, c["trial"]].astype(int)))[:4]
        fig, axs = plt.subplots(2, 2, figsize=(W, 4.0))
        rows = []
        for k, (tid, ax) in enumerate(zip(ids, axs.ravel())):
            sel = d[:, c["trial"]] == tid
            dd = d[sel]
            th0, th1 = dd[0, c["theta0_deg"]], dd[0, c["theta1_deg"]]
            t, y = dd[:, c["t_since_step_s"]], dd[:, c["angle_deg"]]
            mh = m.step_metrics(t, y, th0, th1, 0.0, min_band=1 / KS)
            kp, ki, kd = dd[0, c["Kp"]], dd[0, c["Ki"]], dd[0, c["Kd"]]
            cf, cr = dd[0, c["comp_fwd"]], dd[0, c["comp_rev"]]
            ax.step(t, dd[:, c["setpoint_deg"]], where="post", color=GREY, lw=1, ls="--")
            ax.plot(t, y, color=ORANGE)
            ax.axhspan(th1 - mh.band, th1 + mh.band, color=GREEN, alpha=0.12, lw=0)
            ax.set_title(f"Hardware trial {tid}: $K_p$ = {kp:g}, $K_i$ = {ki:g}, $K_d$ = {kd:g}, comp. {cf:g}/{cr:g}")
            annotate_metrics(ax, mh)
            ax.set_xlabel("time since step [s]"); ax.set_ylabel(r"$\theta$ [deg]")
            rows.append(f"{tid} & {kp:g} & {ki:g} & {kd:g} & {cf:g}/{cr:g} & {fnum(mh.ess)} & {fnum(mh.tr, 3)} & "
                        f"{fnum(mh.os_pct, 1)} & {fnum(mh.ts)} \\\\")
        for ax in axs.ravel()[len(ids):]:
            ax.set_visible(False)
        fig.tight_layout()
        save(fig, "fig_hw_trials")
        (GEN / "hw_trials_rows.tex").write_text("\n".join(rows) + "\n")
        flags["hwtrials"] = True
    f = HWD / "hw_final.csv"
    if f.exists():
        meta, c, d = read_gui_csv(f)
        tid = int(d[:, c["trial"]].max())
        dd = d[d[:, c["trial"]] == tid]
        th0, th1 = dd[0, c["theta0_deg"]], dd[0, c["theta1_deg"]]
        t, y = dd[:, c["t_since_step_s"]], dd[:, c["angle_deg"]]
        mh = m.step_metrics(t, y, th0, th1, 0.0, min_band=1 / KS)
        gh = m.PIDGains(dd[0, c["Kp"]], dd[0, c["Ki"]], dd[0, c["Kd"]], G.n)
        rs = m.simulate(gh, m.step_ref(th0, th1, 0.0), t[-1], th0, plant="linear",
                        dzc=(dd[0, c["comp_fwd"]], dd[0, c["comp_rev"]]))
        fig, axs = plt.subplots(1, 2, figsize=(W, 2.3))
        for ax, xl in zip(axs, (t[-1], 0.5)):
            ax.step(t, dd[:, c["setpoint_deg"]], where="post", color=GREY, lw=1, ls="--", label="set-point")
            ax.plot(rs.t, rs.y, color=NAVY, lw=1.1, label="simulation")
            ax.plot(t, y, color=ORANGE, label="hardware")
            ax.axhspan(th1 - mh.band, th1 + mh.band, color=GREEN, alpha=0.12, lw=0)
            ax.set_xlim(-0.05, xl); ax.set_xlabel("time since step [s]")
        axs[0].set_ylabel(r"$\theta$ [deg]"); axs[0].legend(loc="center right")
        axs[0].set_title(f"(a) hardware, final gains, {th0:.0f}°$\\to${th1:.0f}°")
        axs[1].set_ylim(th1 - 6, th1 + 4); axs[1].set_title("(b) zoom on the arrival")
        annotate_metrics(axs[1], mh)
        fig.tight_layout()
        save(fig, "fig_hw_final")
        mac("hwfinOS", mh.os_pct, "{:.1f}"); mac("hwfinTs", mh.ts, "{:.2f}")
        mac("hwfinTr", mh.tr, "{:.3f}"); mac("hwfinEss", mh.ess, "{:.2f}")
        flags["hwfinal"] = True
    if simulated_source:
        print("  WARNING: hardware files were recorded in GUI demo mode (SIMULATED).")
    if not flags["hwmatrix"]:
        rows = []
        for th0, th1, _, met in sim_res:
            rows.append(f"${th0:.0f}^\\circ\\!\\to\\!{th1:.0f}^\\circ$ & {met.os_pct:.1f} & {met.ts:.2f} & "
                        f"\\hwcell & \\hwcell & \\hwcell & \\hwcell \\\\")
        (GEN / "matrix_rows.tex").write_text("\n".join(rows) + "\n")
    lines = [f"\\newif\\if{k}\\{k}{'true' if v else 'false'}" for k, v in flags.items()]
    (GEN / "hwflags.tex").write_text("\n".join(lines) + "\n")
    print("  hardware data:", ", ".join(f"{k}={'yes' if v else 'no'}" for k, v in flags.items()))


def copy_code():
    """The report folder keeps its own copy of the listed code so that it compiles on its own."""
    src = ROOT / "phase2"
    dst = src / "report" / "code"
    dst.mkdir(exist_ok=True)
    for f in ("arduino/dc_motor_pid/dc_motor_pid.ino", "gui/motor_gui.html", "matlab/phase2_params.m",
              "matlab/build_closed_loop_model.m", "matlab/cl_transfer_function.m"):
        shutil.copyfile(src / f, dst / pathlib.Path(f).name)


def main():
    print("Generating report figures and numbers ...")
    d = design_numbers()
    fig_driver_model()
    fig_cl_verify(d)
    fig_bode(d)
    fig_sim_trials()
    res = sim_matrix()
    fig_final_sim()
    rest_and_robustness()
    rows = [f"${th0:.0f}^\\circ\\!\\to\\!{th1:.0f}^\\circ$ & {met.os_pct:.1f} & {met.ts:.2f} & {met.tr:.3f} & "
            f"{met.ess:.2f} \\\\" for th0, th1, _, met in res]
    (GEN / "sim_matrix_rows.tex").write_text("\n".join(rows) + "\n")
    hardware(res)
    copy_code()
    with open(GEN / "numbers.tex", "w") as fh:
        fh.write("% generated by phase2/analysis/make_report_figures.py - do not edit\n")
        for k, v in macros.items():
            fh.write(f"\\newcommand{{\\{k}}}{{{v}}}\n")
    print(f"  {len(macros)} numbers -> generated/numbers.tex")


if __name__ == "__main__":
    main()
