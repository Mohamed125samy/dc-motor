#!/usr/bin/env python3
"""
Compile dc_motor_pid.ino for the PC (Arduino API stubs + simulated motor and
quadrature encoder) and check it against the Python replica of the loop.

    python3 phase2/arduino/host_test/run_host_test.py

Checks
  1. Phase 1 plant: firmware telemetry == dcmotor.py simulation (angle and PWM,
     sample by sample) for the performance-matrix sequence 0->45->90->180->30.
  2. Command set: S, K, C, E0/E1, Z, T0/T1, B, ?, bad input, set-point clamping.
Needs g++ and numpy.
"""
import subprocess, sys, tempfile, pathlib
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "analysis"))
import dcmotor as m  # noqa: E402

SEQ = "95:S45;3095:S90;6095:S180;9095:S30"


def build(out, *defines):
    cmd = ["g++", "-O2", "-std=c++17", "-Wall", "-Wextra", "-I", str(HERE),
           *[f"-D{d}" for d in defines], str(HERE / "host_sim.cpp"), "-o", str(out)]
    subprocess.run(cmd, check=True)


def run(exe, plant, t_end, script):
    res = subprocess.run([str(exe), plant, str(t_end), script], check=True,
                         capture_output=True, text=True, timeout=120)
    return res.stdout.splitlines()


def telemetry(lines):
    rows = [l.split(",")[1:] for l in lines if l.startswith("D,")]
    return np.array(rows, dtype=float)


def main():
    ok = True
    with tempfile.TemporaryDirectory() as td:
        exe = pathlib.Path(td) / "host_sim"
        build(exe)
        g = m.PIDGains(m.FINAL_KP, m.FINAL_KI, m.FINAL_KD, m.FINAL_N)

        # 1. firmware vs Python replica on the Phase 1 model
        fw = telemetry(run(exe, "linear", 12.1, SEQ))
        res = m.run_performance_matrix(g, plant="linear", sequential=True, dzc=m.FINAL_DZC)
        sim = res[0][2]
        t = fw[:, 0] / 1000.0
        idx = np.searchsorted(sim.t, t - 1e-9)
        keep = idx < len(sim.t)
        d_ang = np.abs(fw[keep, 2] - sim.y[idx[keep]]).max()
        d_pwm = np.abs(fw[keep, 3] - sim.u[idx[keep]])
        print(f"[1] firmware vs replica: max angle diff {d_ang:.3f} deg, "
              f"PWM samples differing: {(d_pwm > 0).sum()} (max {d_pwm.max():.0f})")
        ok &= d_ang < 0.01 and d_pwm.max() <= 1 and (d_pwm > 0).sum() <= 5
        for (th0, th1), tk, (_, _, _, ms) in zip(m.PERF_TESTS, (0.1, 3.1, 6.1, 9.1), res):
            sel = (t >= tk - 1e-9) & (t < tk + 3.0 - 1e-9)
            mf = m.step_metrics(t[sel], fw[sel, 2], th0, th1, tk, min_band=1 / m.ks_counts_per_deg(4))
            print(f"    {th0:5.0f}->{th1:<5.0f} firmware OS={mf.os_pct:4.1f}% ts={mf.ts:.2f}s | "
                  f"replica OS={ms.os_pct:4.1f}% ts={ms.ts:.2f}s")
            ok &= abs(mf.os_pct - ms.os_pct) < 0.05 and abs(mf.ts - ms.ts) < 0.011

        # 2. command handling
        script = ("95:?;200:S90;1500:K12,8,0.3;1600:C45,35;2000:E0;2500:S0;3000:E1;"
                  "4000:Z;4100:S200;5000:T0;5500:XYZ;5600:S;5700:K1,2;6000:T1;6100:B")
        lines = run(exe, "hw", 12.0, script)
        info = [l for l in lines if l.startswith("I,")]
        errs = [l for l in lines if l.startswith("E,")]
        brk = [l for l in lines if l.startswith("B,")]
        d = telemetry(lines)
        checks = {
            "READY banner": lines[0].startswith("READY,dc_motor_pid"),
            "K updates gains": any(l.startswith("I,12.0000,8.0000,0.3000") for l in info),
            "C updates compensation": any(",45.0,35.0," in l for l in info),
            "E0 disables (enabled=0)": any(l.split(",")[10] == "0" for l in info),
            "S200 clamped to 180": d[(d[:, 0] > 4500) & (d[:, 0] < 5000), 1].max() == 180.0,
            "T0 stops stream": not np.any((d[:, 0] > 5100) & (d[:, 0] < 6000)),
            "bad commands rejected": len(errs) == 3,
            "breakaway test ~55/45": len(brk) == 1 and abs(int(brk[0].split(",")[1]) - 55) <= 3
                                      and abs(int(brk[0].split(",")[2]) - 45) <= 3,
            "PWM is 0 while disabled": np.all(d[(d[:, 0] > 2010) & (d[:, 0] < 3000), 3] == 0),
        }
        for k, v in checks.items():
            print(f"[2] {'PASS' if v else 'FAIL'}  {k}")
            ok &= v
    print("ALL PASS" if ok else "SOME CHECKS FAILED")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
