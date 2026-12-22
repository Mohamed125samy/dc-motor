# Phase 1 – open-loop model of the geared DC motor

| File | Content |
|---|---|
| `Phase1_Report.pdf` | the Phase 1 report |
| `dc_motor_model.slx` | open-loop Simulink model (R2024b); it calls `init_motor.m` when opened |
| `init_motor.m` | bench constants, **initial** parameter guesses, loading of the CSV logs |
| `est1.csv`, `est2.csv`, `val1.csv`, `val2.csv` | step responses recorded with the Arduino |
| `dc_motor_model_spesession_theta.mat`, `..._OMEGA.mat` | Parameter Estimator sessions (position / speed) |
| `All/All.ino` | Lab 5 tests and the step-response logger (mode 4) |
| `figures/` | response plots used in the report |

Keep the files together: `init_motor.m` reads the CSV logs from its own folder.

**Final parameters** (report, Table 3): Ra = 4.0571 Ω, K = 0.007420, J = 1.0527×10⁻⁶ kg·m²,
B = 2.1671×10⁻⁶ N·m·s/rad, N = 34, Kdr = 10/255 V/PWM, dead zone [−45, 55] PWM.
`init_motor.m` contains the initial guesses, not these values.

## Two things to know

**Two log names differ from the report.** The files and the report label the PWM 200 and
PWM 230 runs the other way round:

| File | PWM in the file | Name in the report |
|---|---|---|
| `est1.csv` | 120 | est1 |
| `val1.csv` | 150 | val1 |
| `est2.csv` | 200 | **val2** |
| `val2.csv` | 230 | **est2** |

**The pins differ from the report.** `All.ino` drives the L298N from D6/D4/D5 (ENA/IN1/IN2); the
report's wiring diagram shows D9/D7/D8. The Phase 2 program uses the report's pins.
