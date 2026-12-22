# Position control of a geared DC motor — CSE 481 / CSE 371 (Fall 2026)

Arduino UNO + L298N + geared DC motor with Hall encoder. The pointer on the output
shaft is driven to any set-point between 0° and 180° entered in a GUI.

| Phase | Content | Status |
|---|---|---|
| **1** – open-loop model | `phase1/`: Simulink model, parameter estimation, logs, report | done |
| **2** – closed-loop PID + GUI | `phase2/`: firmware, GUI, Simulink closed loop, analysis, report | software written and tested without hardware; **Simulink run and hardware tests to do** |

## Folder map

```
phase1/                         Phase 1 files, unchanged (model, init_motor.m, CSV logs, All.ino, report)
phase2/
  arduino/dc_motor_pid/         Arduino PID position controller (upload this)
  arduino/host_test/            runs the same .ino on a PC against a simulated motor + encoder
  gui/motor_gui.html            GUI: open in Chrome or Edge, no install
  gui/test/                     end-to-end GUI test (Playwright)
  matlab/                       Simulink closed loop (build script), TF reduction, tuning,
                                performance matrix, simulation-vs-hardware comparison
  analysis/                     Python simulation of the loop, PID design (zeros_design.py), report figures
  hardware/protractor.pdf       printable visual sensor (protractor + pointer), 2 directions
  data/hardware/                put the GUI exports here (hw_matrix.csv, hw_trials.csv, hw_final.csv)
  report/Phase2_Report.pdf      Phase 2 report (LuaLaTeX source next to it)
  GUIDE.md / GUIDE.pdf          step-by-step instructions for the remaining work
Project_Description.pdf         the assignment
```

## Final design (simulated with Python on the validated Phase 1 model)

Discrete PID, Ts = 10 ms, x4 quadrature decoding (0.24°/count):
**Kp = 8.54 PWM/deg, Ki = 4.2 PWM/(deg·s), Kd = 0.28 PWM·s/deg, N = 250 rad/s**,
dead-zone compensation 50/40 PWM, clamping anti-windup.

The gains follow from two PID zeros and a sweep of Kd (report Section 4.5, `phase2/analysis/zeros_design.py`):
C(s) = Kd (s + 30)(s + 0.5)/s, so Kp = 30.5 Kd and Ki = 15 Kd.

| Step | OS [%] | ts (2 %) [s] |
|---|---|---|
| 0° → 45° | 1.6 | 0.11 |
| 45° → 90° | 1.6 | 0.12 |
| 90° → 180° | 1.1 | 0.15 |
| 180° → 30° | 1.1 | 0.18 |

These are simulation results, not measurements, and they still have to be confirmed in Simulink.
On a second motor model, fitted to the Phase 1 recordings, the 90° → 180° step ends 0.72° from the target
(our limit is 0.5°). With its parameters changed by 10–30 %, overshoot stayed ≤ 2.7 % but only 2 of 10
cases met the whole specification (`tune_pid.py`), so expect to adjust Kd on the bench (guide, Part 7).

Discrete loop: phase margin 47.3° at 41.5 rad/s, gain margin 13.2 dB.
Closed loop (ideal PID): T(s) = (32.15 s² + 980.5 s + 482.2) / (s³ + 47.10 s² + 980.5 s + 482.2).

## Bench procedure (what is left to do)

**Full step-by-step instructions (hardware, GUI tests, Simulink, report, oral questions,
troubleshooting): [`phase2/GUIDE.md`](phase2/GUIDE.md)** (printable: `phase2/GUIDE.pdf`). Short version:

1. **Wiring check.** The pins at the top of `dc_motor_pid.ino` follow the Phase 1 report
   (ENA = D9, IN1 = D7, IN2 = D8, encoder A/B = D2/D3). The Phase 1 sketch `All.ino` used
   D6/D4/D5 — make the sketch match the board.
2. **Visual sensor.** Print `phase2/hardware/protractor.pdf` at 100 % (check the 100 mm bar),
   use page 1 or 2 depending on the rotation direction, fix the pointer on the output shaft.
3. **Upload** `phase2/arduino/dc_motor_pid/dc_motor_pid.ino` (Arduino IDE, board "Arduino Uno").
   Do not open the Serial Monitor at the same time as the GUI.
4. **GUI.** Open `phase2/gui/motor_gui.html` in Chrome/Edge → *Connect Arduino* → choose the
   port. If the motor runs away at the first set-point, the encoder counts the wrong way: swap
   encoder A/B (or the motor wires).
5. **Zero.** *Disable motor* → turn the pointer to 0° by hand → *Set zero here* → *Enable motor*.
   Optional: *Breakaway test* re-measures the dead zone (set the compensation to ~90 % of it).
6. **Tuning trials** (*Tuning trial* tab): presets 1–4, 0° → 90°, *Run trial* each →
   *Export trials (CSV)* → save as `phase2/data/hardware/hw_trials.csv`.
7. **Final response:** one trial 0° → 120° with the final gains → export →
   `phase2/data/hardware/hw_final.csv`.
8. **Performance matrix** (*Performance matrix* tab) → *Run matrix test* →
   *Export matrix data (CSV)* → `phase2/data/hardware/hw_matrix.csv`.
9. **Photos** into `phase2/report/photos/` (names in `phase2/report/photos/README.md`) and a GUI
   screenshot during the test as `photos/gui.png`.
10. **Report:** `python3 phase2/analysis/make_report_figures.py`, then in `phase2/report/`
    `latexmk -lualatex Phase2_Report.tex`. Hardware figures and tables fill in automatically;
    complete the orange *To complete* boxes, the student names/IDs and the contribution table.

In MATLAB (R2024b, run from `phase2/matlab/`): `build_closed_loop_model` once, then
`cl_transfer_function`, `tuning_trials_sim`, `run_performance_matrix`, and with the hardware
CSVs `compare_hw_sim` and `plot_hw_trials`. See `phase2/matlab/README.md`.

## How it was checked

- The firmware is compiled for the ATmega328P (official Arduino AVR core). It is also built for
  the PC and run against a simulated motor and quadrature encoder:
  `python3 phase2/arduino/host_test/run_host_test.py`. That run agrees with the Python simulation
  to within 0.01° at every sample and exercises every serial command.
- The GUI is tested in headless Chromium, both in demo mode and through a mocked Web Serial port
  connected to the PC build of the firmware: `node phase2/gui/test/gui_e2e_test.js <host_sim_rt>`.
- The MATLAB scripts that do not need Simulink were run in Octave. The Simulink build script
  could not be executed in this environment, so run `build_closed_loop_model` first and read its
  printed warnings, if any.
- **No hardware measurements are included.** Every hardware number in the report is a
  placeholder until the CSV exports from the bench are added.
