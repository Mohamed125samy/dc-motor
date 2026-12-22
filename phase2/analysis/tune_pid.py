#!/usr/bin/env python3
"""
tune_pid.py - how the PID gains of Phase 2 were chosen.

    python3 phase2/analysis/tune_pid.py            search + robustness table (uses all CPU cores)
    python3 phase2/analysis/tune_pid.py --check    only the robustness table of the final gains

Method (a numerical search on dcmotor.py, the Python replica of the closed loop):
  1. every combination of the grid below is kept only if the sampled linear loop
     (Phase 1 model, zero-order hold, Ts = 10 ms) has PM >= 45 deg and GM >= 10 dB;
  2. the four steps 0->45->90->180->30 deg are simulated on the Phase 1 model with
     saturation, dead zone and encoder counts; designs with more than 5 % overshoot
     are dropped;
  3. the rest are ranked by settling time and final error on the Phase 1 model, and
     on the data-driven motor model with its parameters perturbed (see variants()).

The ranking weights in score() are a judgement, not a standard: several designs near
the top are practically equivalent. The final gains were first in the initial search;
after the PID output limits were refined (room for the compensation) they are second.
Nothing here is a hardware result: the gains must be confirmed on the bench.
"""
from __future__ import annotations

import argparse
import itertools
import math
import pathlib
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

import numpy as np
from scipy import signal

import dcmotor as m

# specification used in the report
SPEC_OS, SPEC_TS, SPEC_ESS = 5.0, 0.5, 0.5      # [%], [s], [deg]
MIN_PM, MIN_GM = 45.0, 10.0                     # [deg], [dB]

GRID = dict(kp=(6, 7, 8, 9, 10, 12), ki=(5, 10, 15, 20, 30),
            kd=(0.20, 0.22, 0.25, 0.28, 0.30, 0.35), n=(150, 200, 250),
            dzc=((50, 40), (47, 38)))

FINAL = m.PIDGains(m.FINAL_KP, m.FINAL_KI, m.FINAL_KD, m.FINAL_N)
TEX = pathlib.Path(__file__).resolve().parents[1] / "report" / "generated" / "tuning.tex"


# ------------------------------------------------------------------ frequency domain
_W = np.logspace(-1, math.log10(math.pi / m.TS * 0.999), 4000)
_Z = np.exp(1j * _W * m.TS)
_ND, _DD, _ = signal.cont2discrete(([m.G_DEG_PER_PWM], [1, m.A_POLE, 0]), m.TS, method="zoh")
_G = np.polyval(_ND.ravel(), _Z) / np.polyval(_DD, _Z)


def margins(g: m.PIDGains):
    """(phase margin [deg], gain margin [dB], crossover [rad/s]) of C(z) G_zoh(z)."""
    c = g.kp + g.ki * m.TS / (_Z - 1) + g.kd * g.n * (1 - 1 / _Z) / ((1 + g.n * m.TS) - 1 / _Z)
    loop = c * _G
    mag, ph = np.abs(loop), np.degrees(np.unwrap(np.angle(loop)))
    k = np.nonzero((mag[:-1] >= 1) & (mag[1:] < 1))[0][-1]
    j = np.nonzero(np.diff(np.sign(ph + 180)))[0]
    gm = min(20 * math.log10(1 / mag[i]) for i in j) if j.size else math.inf
    return 180 + ph[k], gm, _W[k]


# ------------------------------------------------------------------ time domain
def matrix(g, dzc, plant="linear", hw=None):
    return [r[3] for r in m.run_performance_matrix(g, plant=plant, sequential=True, hw_params=hw, dzc=dzc)]


def meets_spec(ms) -> bool:
    return all(x.os_pct <= SPEC_OS and math.isfinite(x.ts) and x.ts <= SPEC_TS
               and abs(x.ess) <= SPEC_ESS for x in ms)


def variants():
    """Data-driven motor model: nominal, eight corners and a lower top speed."""
    b = m.HwLikeParams()
    out = [("nominal", b)]
    for a, c, k in itertools.product((0.8, 1.2), (0.7, 1.3), (0.85, 1.2)):
        out.append((f"drive x{a}, friction x{c}, breakaway x{k}",
                    replace(b, A=b.A * a, c_kin=b.c_kin * c, brk_fwd=b.brk_fwd * k, brk_rev=b.brk_rev * k)))
    out.append(("top speed x0.9", replace(b, w_max=b.w_max * 0.9)))
    return out


def score(ms) -> float:
    """Sum over the four steps of ts (4 s if it never settles), +2 if |ess| > 3 counts."""
    return sum((x.ts if math.isfinite(x.ts) else 4.0) + (2.0 if abs(x.ess) > 0.75 else 0.0) for x in ms)


def evaluate(design):
    """Row (total score, gains, compensation, metrics, margins), or None if not feasible."""
    g, dzc = design
    pm, gm, wc = margins(g)
    if pm < MIN_PM or gm < MIN_GM:
        return None
    lin = matrix(g, dzc)
    if max(x.os_pct for x in lin) > SPEC_OS:
        return None
    hw = [score(matrix(g, dzc, "hw", v)) for _, v in variants()]
    return 2 * score(lin) + float(np.mean(hw)) + 0.3 * max(hw), g, dzc, lin, (pm, gm, wc)


def search():
    designs = [(m.PIDGains(kp, ki, kd, n), dzc) for kp, ki, kd, n, dzc in
               itertools.product(GRID["kp"], GRID["ki"], GRID["kd"], GRID["n"], GRID["dzc"])]
    with ProcessPoolExecutor() as pool:
        rows = [r for r in pool.map(evaluate, designs, chunksize=8) if r]
    rows.sort(key=lambda r: r[0])
    return rows, len(designs)


def robustness(g=FINAL, dzc=m.FINAL_DZC):
    """[(name, metrics of the four steps, meets full spec)] for every plant variant."""
    out = []
    for name, v in variants():
        ms = matrix(g, dzc, "hw", v)
        out.append((name, ms, meets_spec(ms)))
    return out


def fmt(ms):
    return " | ".join(f"OS {x.os_pct:4.1f} ts {x.ts:4.2f} e {x.ess:+.2f}" for x in ms)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true", help="skip the search")
    if not ap.parse_args().check:
        rows, tried = search()
        print(f"{tried} designs tried, {len(rows)} meet PM >= {MIN_PM:g} deg, GM >= {MIN_GM:g} dB "
              f"and OS <= {SPEC_OS:g} % on the Phase 1 model\n\nBest ten (0->45 | 45->90 | 90->180 | 180->30):")
        for k, (tot, g, dzc, lin, (pm, gm, wc)) in enumerate(rows[:10], 1):
            print(f"{k:3d}. score {tot:5.2f}  {g.label()}, N={g.n:g}, comp {dzc[0]}/{dzc[1]}  "
                  f"PM {pm:.1f} GM {gm:.1f}\n       {fmt(lin)}")
        rank = next((k for k, r in enumerate(rows, 1)
                     if r[1] == FINAL and tuple(r[2]) == tuple(int(x) for x in m.FINAL_DZC)), None)
        print(f"\nFinal design ({FINAL.label()}, N={FINAL.n:g}, comp {m.FINAL_DZC[0]:g}/{m.FINAL_DZC[1]:g}): "
              + (f"rank {rank} of {len(rows)}" if rank else "not in the list"))
        TEX.write_text("% generated by phase2/analysis/tune_pid.py - do not edit\n"
                       f"\\newcommand{{\\tuneTried}}{{{tried}}}\n"
                       f"\\newcommand{{\\tuneFeasible}}{{{len(rows)}}}\n"
                       f"\\newcommand{{\\tuneRank}}{{{rank or '--'}}}\n")
    print("\nRobustness of the final design on the data-driven model "
          f"(full spec: OS <= {SPEC_OS:g} %, ts <= {SPEC_TS:g} s, |ess| <= {SPEC_ESS:g} deg)")
    rob = robustness()
    for name, ms, ok in rob:
        print(f"  {'meets ' if ok else 'MISSES'}  {name:44s} {fmt(ms)}")
    print(f"{sum(ok for *_, ok in rob)} of {len(rob)} cases meet the full specification")


if __name__ == "__main__":
    main()
