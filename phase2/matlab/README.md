# Phase 2 – MATLAB / Simulink files

Developed for MATLAB **R2024b** with Simulink and the Control System Toolbox
(the same release as the Phase 1 model). Run everything from this folder.

| Order | File | What it does | Report item |
|---|---|---|---|
| 1 | `build_closed_loop_model.m` | Builds **`dc_motor_closed_loop.slx`** block by block (PID, dead-zone compensation, driver saturation, PWM resolution, driver dead zone, Kdr, motor 1/R–Kt–1/(Js+B)–Kb, gear 1/N, integrator, encoder Ks + quantization, input transducer). Runs a smoke-test simulation and exports `simulink_closed_loop.png`. | 9 |
| 2 | `cl_transfer_function.m` | Block-diagram reduction to T(s) (ideal PID by hand, then with the derivative filter), poles/zeros/damping, continuous and discrete margins, and a check of the full block diagram in *linear mode* against the reduced T(z) and T(s) (`cl_tf_verification.png`). | 9 |
| 3 | `tuning_trials_sim.m` | The four tuning trials (P, PD, PID, PID + dead-zone compensation) for a 0→90° step, with e_ss, t_r, OS, t_s (`tuning_trials_sim.png`). | 6, 9 |
| 4 | `run_performance_matrix.m` | Simulated performance matrix 0→45→90→180→30° (`sim_matrix.csv/.tex/.png`). | 8 |
| 5 | `compare_hw_sim.m` | Reads the GUI export *Export matrix data (CSV)* (default `../data/hardware/hw_matrix.csv`), re-runs the simulation with the gains that were active on the Arduino, and prints/plots simulation vs hardware side by side (`compare_matrix.tex`, `compare_hw_sim.png`). | 8 |
| 6 | `plot_hw_trials.m` | Reads the GUI export *Export trials (CSV)* (default `../data/hardware/hw_trials.csv`) and plots each hardware trial with its gains and metrics (`hw_trials.png`). | 6 |
| – | `zeros_design.m` | Alternative PID design: zeros placed at −30 and −0.5, root locus, then a sweep of Kd on the Simulink model. The matching report text is `../report/section_zeros_design.tex`. | 6, 9 |

Helpers: `phase2_params.m` (all parameters and the final gains: edit here),
`init_phase2.m` (copies them to the base workspace; the model's PreLoadFcn),
`simulate_closed_loop.m`, `perf_reference.m`, `step_metrics.m`,
`matrix_metrics.m`, `print_matrix.m`, `read_gui_csv.m`.

`step_metrics.m` uses the same definitions as the GUI and
`phase2/analysis/dcmotor.py`: OS% relative to the step size; t_s = last exit
from a ±2 % band (never narrower than one encoder count); t_r = 10–90 %;
e_ss = mean error over the last 0.3 s of the window.

**Linear mode** (used for the transfer-function check): set
`DZ_lo = DZ_hi = 0`, `DZC_fwd = DZC_rev = 0`, `PWM_max = Inf`,
`q_cnt = q_pwm = 1e-9`. The diagram then reduces exactly to T(z).

If `build_closed_loop_model` prints a warning that a PID parameter could not
be set (parameter names occasionally change between releases), open the PID
block and set it by hand: Discrete-time, Parallel, P = `Kp`, I = `Ki`, D = `Kd`,
N = `Nf`, Ts = `Ts`, integrator *Forward Euler*, filter *Backward Euler*,
output limits `PWM_max - DZC_fwd` / `-(PWM_max - DZC_rev)`, anti-windup *clamping*.
