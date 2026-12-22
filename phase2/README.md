# Phase 2 – closed-loop position control

**Start with [`GUIDE.md`](GUIDE.md)** (printable: [`GUIDE.pdf`](GUIDE.pdf)): what is left to do, step by step.

| Folder | Content | How to use it |
|---|---|---|
| [`arduino/dc_motor_pid/`](arduino/dc_motor_pid) | PID position controller for the Arduino UNO | open in the Arduino IDE and upload |
| [`gui/`](gui) | `motor_gui.html`: set-point, live plots, gain tuning, step tests, CSV export | open in Chrome or Edge |
| [`matlab/`](matlab) | scripts that build and run the Simulink closed loop | run `build_closed_loop_model` first |
| [`analysis/`](analysis) | Python simulation (`dcmotor.py`), gain search (`tune_pid.py`), design by zero placement (`zeros_design.py`), report figures (`make_report_figures.py`) | `pip install numpy scipy matplotlib` |
| [`hardware/`](hardware) | printable protractor and pointer | print at 100 % |
| [`data/hardware/`](data/hardware) | **empty: put the bench measurements here** | three CSV files exported by the GUI |
| [`report/`](report) | report (PDF and LuaLaTeX source), figures, fonts | `latexmk -lualatex Phase2_Report.tex` |

`arduino/host_test/` and `gui/test/` are automatic tests that run the program and the GUI
against a simulated motor; they are not needed on the bench.

## Not in this folder yet

- `matlab/dc_motor_closed_loop.slx`: created by `build_closed_loop_model.m` in MATLAB. Commit it after building.
- `data/hardware/hw_trials.csv`, `hw_final.csv`, `hw_matrix.csv`: the hardware measurements.
- `report/photos/`: photos of the set-up and components, and the GUI screenshot.
