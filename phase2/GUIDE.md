# Phase 2 – step-by-step guide to finish the project

This guide takes you from the files in this repository to a finished Phase 2:
hardware working, measurements taken, Simulink done, report complete and ready for the
oral discussion. Follow the parts in order; each step says exactly what to click or type.

**Already done (in this repository)**

| Item | Where |
|---|---|
| Arduino PID program (compiled and tested against a simulated motor) | `phase2/arduino/dc_motor_pid/dc_motor_pid.ino` |
| GUI (set-point, live plots, gain tuning, automatic step tests, CSV export) | `phase2/gui/motor_gui.html` |
| MATLAB scripts that build and run the Simulink closed loop (**not run in MATLAB yet**, see Part 8) | `phase2/matlab/` |
| PID design and simulation in Python (source of the simulation numbers in the report) | `phase2/analysis/` |
| Printable protractor and pointer (visual sensor) | `phase2/hardware/protractor.pdf` |
| Report draft with the simulation results | `phase2/report/Phase2_Report.pdf` |

**Still to do (needs your hardware, MATLAB and names)**

1. Build the mechanical set-up (motor fixed, pointer, protractor).
2. Upload the Arduino program and check direction, encoder and zero.
3. Run the hardware tests from the GUI and export three CSV files.
4. Run the Simulink scripts in MATLAB (and keep the Simulink screenshot).
5. Take the photos and the GUI screenshot.
6. Regenerate the report figures, fill in names and comments, compile the PDF.
7. Prepare the oral discussion.

> **Ask your instructor before the hardware tests.** The assignment says the motor should
> settle because the PID output itself goes to zero. Here the PID output at rest is small
> but not zero, and the dead-zone compensation holds about 40–55 PWM (too little to move the
> shaft). There is no "stop if the error is small" rule, but whether the compensation is
> accepted is the instructor's decision. If it is not, use preset 3 (compensation 0/0) as the
> final design. It is worse: in the 0→90° simulation it needs about 2.6 s to settle instead of
> 0.15 s, and it is still about 1.5° off after 3 s.

Marking (Phase 2): simulation vs hardware 10 %, simulation performance matrix 30 %,
hardware performance matrix 30 %, oral 20 %, report 10 %. The hardware matrix is worth as
much as the simulation: do Part 6 carefully.

---

## Part 1 – Get the files

Everything is on the `main` branch of `Mohamed125samy/dc-motor`.

**Option A – download.** On GitHub open the repository, then **Code → Download ZIP**.
Unzip it somewhere without special characters in the path, e.g. `C:\Projects\dc-motor`.

**Option B – git.**

```bash
git clone https://github.com/Mohamed125samy/dc-motor.git
```

Files you will actually use:

| File | You use it to |
|---|---|
| `phase2/arduino/dc_motor_pid/dc_motor_pid.ino` | upload to the Arduino |
| `phase2/gui/motor_gui.html` | control the motor and run all hardware tests |
| `phase2/hardware/protractor.pdf` | print the visual sensor |
| `phase2/matlab/*.m` | build and run the Simulink closed loop |
| `phase2/analysis/make_report_figures.py` | turn your CSV files into the report figures and tables |
| `phase2/report/Phase2_Report.tex` | the report (LuaLaTeX) |

You can ignore `phase2/arduino/host_test/`, `phase2/gui/test/` and `phase2/analysis/dcmotor.py`
(they are the verification tools; mention them in the oral only if asked how the code was tested).

---

## Part 2 – Software to install

| Software | Why | Notes |
|---|---|---|
| Arduino IDE 2.x | upload the program | the Phase 1 setup already works; clones with a CH340 chip need the CH340 USB driver on Windows |
| Google Chrome or Microsoft Edge (desktop) | run the GUI | Firefox and Safari do **not** support Web Serial |
| MATLAB R2024b + Simulink + Control System Toolbox | Simulink part | same release as the Phase 1 model |
| Python 3 with `numpy scipy matplotlib` | generate the report figures from your CSV files | `pip install numpy scipy matplotlib` |
| LuaLaTeX (MiKTeX or TeX Live) | compile the report | fonts are included in `phase2/report/fonts/`; see Part 9 |

Nothing extra is needed for the Arduino program (no libraries).

---

## Part 3 – Build the hardware

### 3.1 Motor and base

1. Fix the motor **rigidly** to the base (bracket, clamp or screws). When the controller reverses
   at full PWM the motor body must not move, otherwise the measured response is wrong.
2. Keep the output shaft horizontal (or vertical) and free; nothing should touch it.

### 3.2 Protractor and pointer (visual sensor)

1. Measure the output-shaft diameter with a caliper. If it is not 4 mm, change
   `SHAFT_D = 4.0` in `phase2/hardware/make_protractor.py` and run
   `python phase2/hardware/make_protractor.py` to regenerate the PDF.
2. Print `protractor.pdf` at **100 % / Actual size** (not "fit to page"). Check the
   100 mm bar on the page with a ruler.
3. Glue the protractor and the pointer on stiff card or foam board and cut them out.
4. Mount the protractor so that the shaft passes exactly through the red cross, with the
   0°–180° base line horizontal. Put the pointer close to the scale (less parallax).
5. Fix the pointer on the shaft so it **cannot slip** (tight hole on the D-flat, plus a drop
   of glue, or a small shaft hub). Slipping makes the protractor disagree with the encoder.
6. Page 1 of the PDF increases counter-clockwise, page 2 clockwise. You will choose the right
   one in Part 5.3 (print both now).

### 3.3 Wiring (same as Phase 1)

| From | To | Notes |
|---|---|---|
| Arduino **D9** (PWM) | L298N **ENA** | **remove the ENA jumper** |
| Arduino **D7** | L298N **IN1** | |
| Arduino **D8** | L298N **IN2** | |
| Arduino **D2** | encoder **A** | interrupt INT0 |
| Arduino **D3** | encoder **B** | interrupt INT1 |
| Arduino **5V** | encoder VCC | |
| Arduino **GND** | encoder GND **and** L298N GND | **common ground is required** |
| 12 V supply + / − | L298N +12V / GND | supply ≥ 1.5 A |
| L298N OUT1 / OUT2 | motor terminals | |

> **Pin check.** The program uses D9/D7/D8, as in the Phase 1 report's wiring figure.
> Your Phase 1 sketch `All.ino` used **D6/D4/D5**. Look at your board: if the wires are on
> D6/D4/D5, open `dc_motor_pid.ino` and change the three lines near the top to
> `PIN_ENA = 6`, `PIN_IN1 = 4`, `PIN_IN2 = 5` (D6 is also a PWM pin).

Keep the encoder wires short and away from the motor wires (electrical noise gives false counts).

---

## Part 4 – Upload the Arduino program

1. Open `phase2/arduino/dc_motor_pid/dc_motor_pid.ino` in the Arduino IDE (the folder name
   must stay `dc_motor_pid`).
2. **Tools → Board → Arduino AVR Boards → Arduino Uno**, **Tools → Port →** your COM port.
3. Click **Upload**. "Done uploading" means it worked (the sketch uses about 10 kB of flash).
4. Quick test with the **Serial Monitor**: baud **115200**, line ending **Newline**.
   You should see `READY,dc_motor_pid,1.0`, an `I,...` line, then many `D,...` lines.
   - Type `T0` + Enter to stop the stream, `T1` to resume.
   - Switch on the 12 V supply. Type `S20` → the pointer moves to about 20° and stops.
     Type `S0` → back to 0.
   - If the motor **keeps spinning** instead of stopping: switch off the 12 V immediately and
     go to Part 5.2.
5. **Close the Serial Monitor** before opening the GUI (only one program can use the port).

Default settings in the program (you normally do not change them): Kp = 8.54, Ki = 4.2,
Kd = 0.28, N = 250, compensation 50/40, Ts = 10 ms, ×4 encoder decoding (1496 counts per revolution).

---

## Part 5 – First run with the GUI

### 5.1 Connect

1. Open `phase2/gui/motor_gui.html` with **Chrome or Edge** (right-click → Open with).
2. Click **Connect Arduino**, pick the port (e.g. "USB-SERIAL CH340 (COM5)") → Connect.
3. Wait about 2 s (the Uno restarts when the port opens). The pill turns green
   ("Connected"), *Active on Arduino: Kp=8.54 …* appears and the plots start moving.

> Every time the GUI connects, the Uno restarts and **the current shaft position becomes 0°**.
> Always zero the pointer (5.4) after connecting.

Do **not** use *Demo (no hardware)* for any measurement: it simulates a motor, and all its
files are marked `SIMULATED`.

### 5.2 Encoder and direction check

1. Click **Disable motor**. Turn the output shaft slowly by hand one full turn: the *Angle θ*
   must change smoothly and come back near 360° (or 0° after a turn the other way).
   - Does not change (or only flickers by ±0.24°) → one encoder channel is missing: check
     A → D2, B → D3, encoder 5V and GND (both channels are needed).
   - Jumps or counts while the shaft is still → noise or a loose wire.
2. Click **Enable motor**, then the **30°** button. The pointer must go to 30° and stop.
3. If the motor **runs away** (keeps turning), click **Disable motor** and swap the two
   encoder signal wires A and B (or swap the two motor wires), then repeat step 2.

### 5.3 Choose the protractor page
Type 10, 90 and 170 in the *Degrees* box (Send after each). If the pointer moves the way the
numbers on page 1 increase, use page 1;
otherwise use page 2 and tick **mirror (0° on the left)** in the GUI so the dial matches.

### 5.4 Zero

1. **Disable motor** → turn the pointer by hand exactly onto the 0° mark.
2. **Set zero here** → OK → **Enable motor**. The pointer now holds 0°.

### 5.5 Dead-zone check (recommended)

1. **Breakaway test** → OK. The shaft turns slowly forward, then backward, a few degrees.
2. The serial log shows e.g. `forward PWM = 56, reverse PWM = 47 → suggested compensation ≈ 50 / 42`.
3. Type the suggested values into *Dead-zone comp. fwd / rev* → **Apply comp.**
   (Phase 1 measured 55 / 45, so 50 / 40 is the default.)
4. Re-zero (5.4) afterwards.

---

## Part 6 – Hardware measurements

Do every test with the 12 V supply on, the motor enabled and the pointer zeroed.

### 6.1 Tuning trials – four graphs (report item 6)

1. Select the **Tuning trial** tab. Set *From* **0**, *To* **90**, *Record* **3** s.
2. Click **Clear trials**.
3. For each preset in turn: open **Presets…** and choose it, wait until the *Active on
   Arduino* line shows the new values, then click **Run trial** and wait for
   "Trial n finished". The motor goes to 0°, waits 2 s, steps to 90° and records 3 s.

   | Preset | Kp | Ki | Kd | Comp. | What to expect (prediction from the models) |
   |---|---|---|---|---|---|
   | Trial 1 · P only | 8.54 | 0 | 0 | 0/0 | ≈ 30 % overshoot, oscillates, stops 3–5° off |
   | Trial 2 · PD | 8.54 | 0 | 0.28 | 0/0 | 1–6 % overshoot, then stops 1–5° past 90° (dead zone) |
   | Trial 3 · PID | 8.54 | 4.2 | 0.28 | 0/0 | similar, then creeps back slowly (still ≈ 1.5° off after 3 s) |
   | Trial 4 · PID + comp. | 8.54 | 4.2 | 0.28 | 50/40 | < 2 % overshoot, settles in ≈ 0.2 s, error ≤ 0.5° |

4. **Export trials (CSV)** → the browser downloads `trials_<date>.csv`. Rename it to
   **`hw_trials.csv`** and put it in `phase2/data/hardware/`.

The report plots the **first four** trials in that file, so keep exactly these four (use
*Clear trials* and repeat if one went wrong).

### 6.2 Final response (report item 7)

1. Choose the final gains (preset 4, or your tuned values from Part 7).
2. **Clear trials**, set *From* **0**, *To* **120**, *Record* **3** s → **Run trial**.
3. **Export trials (CSV)** → rename to **`hw_final.csv`** → `phase2/data/hardware/`.

### 6.3 Performance matrix (report item 8 – 30 % of the mark)

1. Final gains active, pointer zeroed.
2. Select the **Performance matrix** tab. *Hold per step* **3** s, *Settling band* **2** %.
3. **Run matrix test**. The motor goes to 0°, then 0→45→90→180→30, holding 3 s each
   (about 15 s). The table fills with OS %, ts, tr, tp and ess.
4. Take a screenshot of the whole GUI now (Windows: Win + Shift + S) and save it as
   `phase2/report/photos/gui.png`.
5. **Export matrix data (CSV)** → rename to **`hw_matrix.csv`** → `phase2/data/hardware/`.
6. Repeat the matrix test two more times (re-zero first). Keep the most representative run as
   `hw_matrix.csv` and write the spread of the three runs in the report discussion.

If a step is still moving at the end of the hold (ts shows "—"), increase *Hold per step* to 4–5 s.

### 6.4 Visual sensor check (recommended, takes 5 minutes)
Send 0, 45, 90, 135 and 180°. For each, read the protractor by eye and note the GUI angle.
Put the five pairs in a small table in report Section 2.3; the difference shows the pointer
alignment and gear backlash (the encoder is on the motor shaft, before the gearbox).

### 6.5 Photos and video
Save the photos in `phase2/report/photos/` with these names. The report picks them up by name,
and any file that is missing falls back to a crop of the Phase 1 photo or a placeholder box.

`setup.jpg` (whole system with pointer and protractor), `arduino.jpg`, `driver.jpg`,
`motor.jpg`, `power.jpg`, `protractor.jpg`, `laptop.jpg`, `gui.png`.

Also record a 30-second phone video of the matrix test: useful in the oral if the hardware misbehaves.

---

## Part 7 – If the hardware needs retuning

Change values in the GUI and click **Apply gains** / **Apply comp.** (no re-upload needed).
Change one thing at a time and repeat the 0→90 trial.

**First change only Kd and keep the zeros at −30 and −0.5**, so that the design in report Section 4.5
stays valid. Take a whole row of this table:

| Kd | Kp = 30.5 · Kd | Ki = 15 · Kd |
|---|---|---|
| 0.27 | 8.24 | 4.05 |
| **0.28** | **8.54** | **4.2** |
| 0.29 | 8.85 | 4.35 |
| 0.30 | 9.15 | 4.5 |
| 0.31 | 9.46 | 4.65 |

| What you see | What to change |
|---|---|
| Stops more than 0.5° from the target, or creeps slowly | Kd = 0.30 or 0.31 (row above), then compensation closer to breakaway (e.g. 52/43) |
| Overshoot > 5 %, pointer swings past the target | Kd = 0.31 (row above); if that is not enough, Kp −1 to −2 |
| Slow, smooth approach, no overshoot | Kp +1 |
| Buzzing or hunting by ±1–2 counts at rest | compensation lower (e.g. 45/36) |
| High-frequency chatter while moving | Kd = 0.27 (row above), or N = 200 |
| Small set-point changes do nothing | compensation too low: run the breakaway test again |

The first two rows were tested in simulation on motors that differ from the model: with Kd = 0.31
instead of 0.28, 5 of 10 instead of 2 of 10 met the specification. A larger Ki did not help
there: with Ki = 8 to 12 most of these motors settled more slowly.

If you change Kp or Ki alone, the zeros move. Calculate them again as the roots of
Kd·s² + Kp·s + Ki = 0 and write in report Section 5.1 which gains you used on the motor and why.

If you change the final gains, use the **same** gains for 6.2, 6.3 and the simulation
(`compare_hw_sim.m` and `make_report_figures.py` read the gains from the CSV header, so the
simulation column is automatically recomputed with your hardware gains).

---

## Part 8 – Simulink (MATLAB R2024b)

> The simulation numbers in the report come from a Python program with the same equations
> (`phase2/analysis/dcmotor.py`). These MATLAB scripts have never been run in Simulink, and the
> assignment requires Simulink, so this part is **not optional**: run it, compare the numbers,
> and commit the generated `dc_motor_closed_loop.slx` to GitHub.

### 8.1 Build and run the model

1. Start MATLAB and change to the folder:
   ```matlab
   cd('C:\Projects\dc-motor\phase2\matlab')   % your path
   ```
2. Build the model (once):
   ```matlab
   build_closed_loop_model
   ```
   Expected output: `Saved ...dc_motor_closed_loop.slx`, then
   `Smoke test OK: ... samples, final angle ...` (about 1210 samples, final angle within
   0.5° of the 30° set-point) and `Diagram exported to simulink_closed_loop.png`.
   If a **WARNINGS** list appears, open the named block and set the listed parameter by hand
   (8.4 gives every value).
3. The model opens. Tidy it if the automatic lines look messy: **Format → Auto Arrange**, or
   drag blocks. Then export the picture again:
   ```matlab
   print('-sdc_motor_closed_loop', '-dpng', '-r200', 'simulink_closed_loop.png')
   ```
   Copy `simulink_closed_loop.png` to `phase2/report/figures/`; the report then uses this real
   screenshot instead of its drawing.
4. Click **Run**. Double-click **Scope r and theta**: you see the staircase 0→45→90→180→30
   and the measured angle following it.

### 8.2 Scripts to run, in this order

| Command | Produces | Report |
|---|---|---|
| `cl_transfer_function` | T(s) coefficients, poles, zeros, ωn, ζ, margins; `cl_tf_verification.png` (full diagram vs reduced TF) | 4.4 |
| `zeros_design` | the PID design: limits of the two zeros, root locus, sweep of Kd (18 simulations), final gains | 4.5 |
| `tuning_trials_sim` | the four simulated trials + table; `tuning_trials_sim.png` | 4.6 |
| `run_performance_matrix` | simulated matrix; `sim_matrix.csv/.tex/.png` | 4.7 |
| `compare_hw_sim` | sim vs hardware table and figure from `../data/hardware/hw_matrix.csv` | 5.3 |
| `plot_hw_trials` | hardware trial graphs from `../data/hardware/hw_trials.csv` | 5.1 |

Expected simulated matrix (the numbers in the report):

| Step | OS [%] | ts [s] |
|---|---|---|
| 0→45 | 1.6 | 0.11 |
| 45→90 | 1.6 | 0.12 |
| 90→180 | 1.1 | 0.15 |
| 180→30 | 1.1 | 0.18 |

`cl_transfer_function` should print `PM = 47.3 deg at 41.5 rad/s, GM = 13.2 dB`, and `zeros_design`
should end with `Kd = 0.28`, `Kp = 8.54` and `Ki = 4.20`. If your
Simulink numbers differ slightly (solver tolerance), use the Simulink numbers in the report
(edit `phase2/report/generated/sim_matrix_rows.tex` after your last run of
`make_report_figures.py`, which overwrites that file) or tell me and I will update the report.

### 8.3 Useful things to do live (also good for the oral)
```matlab
init_phase2                        % reload all parameters into the workspace
Kp = 12; Kd = 0.3;                 % change gains, then press Run
ref_data = [0 0; 0.095 90]; t_stop = 3;   % single step 0 -> 90 deg, then Run
init_phase2                        % back to the defaults
```
*Linear mode* (used for the transfer-function check): `DZ_lo = 0; DZ_hi = 0; DZC_fwd = 0;
DZC_rev = 0; PWM_max = Inf; q_cnt = 1e-9; q_pwm = 1e-9;` then Run.

Two pitfalls:

- Do **not** use the *Tune…* button (PID Tuner) on the full model: the dead zone has zero slope
  at 0, so the linearised plant is zero. Tune with the scripts or in linear mode.
- The Phase 1 script `init_motor.m` uses the same variable names (R, K, J, B) with the
  *initial guesses*. If you ran it, run `init_phase2` again before pressing Run.
  (The scripts above always use the right values.)

### 8.4 Building the model by hand (only if the script fails)
New model, then add these blocks (Library Browser path → parameters):

| Block (name in model) | Library | Parameters |
|---|---|---|
| Setpoint r | Sources / From Workspace | Data `ref_data`; Sample time `Ts`; Interpolate data **off**; Form output after final data value: *Holding final value* |
| Input transducer Ks | Math Operations / Gain | `Ks` |
| Setpoint counts | Discontinuities / Quantizer | Quantization interval `q_cnt` |
| Error sum | Math Operations / Sum | Icon shape round, signs `\|+-` |
| Counts to degrees | Math Operations / Gain | `1/Ks` |
| PID Controller | Discrete / Discrete PID Controller | Controller PID, Form Parallel, Sample time `Ts`, Integrator method *Forward Euler*, Filter method *Backward Euler*, P `Kp`, I `Ki`, D `Kd`, Use filtered derivative: on, N `Nf`; Output Constraints (Output Saturation) tab: Limit output: on, Upper `PWM_max - DZC_fwd`, Lower `-(PWM_max - DZC_rev)`, Anti-windup method *clamping* |
| Dead-zone compensation | User-Defined Functions / Fcn | `u(1) + DZC_fwd*(u(1) > 0) - DZC_rev*(u(1) < 0)` |
| Driver saturation | Discontinuities / Saturation | Upper `PWM_max`, Lower `-PWM_max` |
| PWM resolution | Discontinuities / Quantizer | `q_pwm` |
| Driver dead zone | Discontinuities / Dead Zone | Start `DZ_lo`, End `DZ_hi` |
| Driver gain Kdr | Gain | `Kdr` |
| Armature sum | Sum | round, `\|+-` |
| Electrical part | Gain | `1/R` |
| Torque constant Kt | Gain | `K` |
| Mechanical part | Continuous / Transfer Fcn | Numerator `[1]`, Denominator `[J B]` |
| Back-EMF Kb | Gain (flip it: right-click → Rotate & Flip) | `K` |
| Gear ratio | Gain | `1/N` |
| Integrator | Continuous / Integrator | Initial condition `theta0_deg*pi/180` |
| rad to deg | Gain | `180/pi` |
| Encoder Ks | Gain (flipped) | `Ks` |
| Encoder counts | Quantizer (flipped) | `q_cnt` |
| Measured angle | Gain | `1/Ks` |
| log r / log theta / log theta_meas / log pwm | Sinks / To Workspace | Variable names `r_log`, `theta_log`, `theta_meas_log`, `pwm_log`; Save format *Structure With Time*; Sample time `Ts` |
| Mux (2 inputs) + Scope | Signal Routing / Mux, Sinks / Scope | |

Connections: Setpoint r → Input transducer Ks → Setpoint counts → Error sum (+) → Counts to
degrees → PID → Dead-zone compensation → Driver saturation → PWM resolution → Driver dead zone →
Kdr → Armature sum (+) → Electrical part → Torque constant → Mechanical part → Gear ratio →
Integrator → rad to deg. Branches: Mechanical part output → Back-EMF Kb → Armature sum (−);
rad to deg → Encoder Ks → Encoder counts → Error sum (−); Encoder counts → Measured angle →
log theta_meas and Mux input 2; Setpoint r → log r and Mux input 1; PWM resolution → log pwm;
rad to deg → log theta; Mux → Scope.

Model settings (**Modeling → Model Settings → Solver**): variable-step `ode45`, Stop time
`t_stop`, Max step size `1e-3`, Relative tolerance `1e-6`. **Modeling → Model Properties →
Callbacks → PreLoadFcn**: `init_phase2;`. Save as `dc_motor_closed_loop.slx` in `phase2/matlab/`.

---

## Part 9 – Finish the report

### 9.1 Regenerate figures and tables
After the three CSV files are in `phase2/data/hardware/` (and the photos in `photos/`), from the
repository folder:
```bash
pip install numpy scipy matplotlib
python phase2/analysis/make_report_figures.py
```
It must print `hardware data: hwmatrix=yes, hwtrials=yes, hwfinal=yes`. This creates the hardware
figures, fills the hardware columns of the performance matrix and the trial table, and writes
all numbers used in the text.

### 9.2 Compile
Locally (recommended, one LuaLaTeX pass takes about 12 s):
```bash
cd phase2/report
latexmk -lualatex Phase2_Report.tex
```
With MiKTeX on Windows you can instead run `lualatex Phase2_Report.tex` three times (MiKTeX
installs missing packages automatically on the first run).

On Overleaf: upload the **whole repository** as a ZIP (the report includes the code from
`../arduino`, `../gui` and `../matlab`), set the main document to
`phase2/report/Phase2_Report.tex` and **Menu → Compiler → LuaLaTeX**. The free plan's compile
time limit may be too short for this 46-page report; compile locally if it times out.

### 9.3 Edit by hand

1. **Names and IDs**: title page table and Table "Contribution of each student" (search for
   `Student 1`).
2. **Orange "To complete" boxes** (search for `\todo{`): replace each box with your own text:
   - 2.1: delete it once the pin numbers match your wiring;
   - 4.2: delete it once the instructor has accepted the dead-zone compensation;
   - 4.3 and 4.5: delete them after Part 8; if the Simulink values differ, use them in the text and tables;
   - 5.1: one or two sentences per trial and which gains are most suitable;
   - end of 5.4: compare the hardware and simulation matrix step by step and explain the
     differences (the bullet points above it give the reasons: top speed, coasting, static
     friction, backlash);
   - 9 (Conclusion): add the hardware result.
   - The boxes in 5.2/5.3 that ask for the CSV files disappear by themselves once the files exist.
3. Replace the GUI screenshot and the photos if you did not use the file names of 6.5.
4. Read the whole PDF once: every orange dot (●) in a table means a missing hardware value.

### 9.4 Checklist against the 13 required items

| # | Required item | Report section | Your action |
|---|---|---|---|
| 1 | objective and how it works | 1 | – |
| 2 | closed-loop block diagram | 3.1 | – |
| 3 | control action, actuator, sensor, controlled variable | 3.2 | – |
| 4 | photo of the whole set-up | 2.1 | `photos/setup.jpg` |
| 5 | photo, name and function of each component | 2.2 | component photos |
| 6 | four tuning graphs with gains, ess, tr, OS, ts | 4.6 (sim), 5.1 (hw) | 6.1 + text |
| 7 | final response graph | 5.2 | 6.2 |
| 8 | performance matrix sim vs hardware | 5.3 | 6.3 + comments |
| 9 | Simulink diagram, reduction, simulated responses | 4.3, 4.4, 4.7 (PID design: 4.5) | screenshot from 8.1 |
| 10 | GUI screenshot and how it sends the set-point | 6 | `photos/gui.png` |
| 11 | complete Arduino and GUI code | Appendices A–C | – |
| 12 | flow chart | 7.1 | – |
| 13 | contribution of each student | 8 | names, IDs, tasks |

---

## Part 10 – Block-diagram reduction (be ready to do it on paper)

Parameters: Ra = 4.0571 Ω, K = 0.00742, J = 1.0527×10⁻⁶, B = 2.1671×10⁻⁶, N = 34,
Kdr = 10/255 V/PWM, Ks = 1496/360 = 4.156 counts/deg.

1. **Motor inner loop.** Forward G1 = (1/Ra)·K·1/(Js+B), feedback H1 = K:
   ωm/Va = K / (Ra J s + Ra B + K²).
2. **Cascade** with 1/N and 1/s: θo/Va = K / (N s (Ra J s + Ra B + K²)) = **51.10 / (s(s + 14.95))** rad/V.
3. **Plant seen by the PID** (× Kdr × 180/π): **G(s) = 114.81 / (s(s + 14.95))** deg/PWM.
4. **Feedback path.** Input transducer Ks and encoder Ks are equal and the error is divided by
   Ks → move 1/Ks through the summing point → **H = 1** (unity feedback in degrees).
5. **Closed loop** with C(s) = Kp + Ki/s + Kd s:

   T(s) = g(Kd s² + Kp s + Ki) / (s³ + (a + g Kd) s² + g Kp s + g Ki), with g = 114.81, a = 14.95.

   With Kp = 8.54, Ki = 4.2, Kd = 0.28:
   **T(s) = (32.15 s² + 980.5 s + 482.2) / (s³ + 47.10 s² + 980.5 s + 482.2)**.
   Poles −23.30 ± j20.35 (ωn = 30.9 rad/s, ζ = 0.75) and −0.504; zeros −30 and −0.5.
   T(0) = 1 → zero steady-state error to a step.

---

## Part 11 – Oral discussion: likely questions

| Question | Short answer |
|---|---|
| Controlled variable, actuator, sensor? | Output-shaft angle; L298N + motor (actuator); Hall quadrature encoder (sensor); protractor = visual sensor. |
| Why not P only? | P alone stops inside the dead zone (up to 55/Kp ≈ 6° error) and overshoots ≈ 30 %. D brakes before the target; I removes the friction error. |
| Effect of Kp, Ki, Kd? | ↑Kp: faster, more overshoot, smaller error. ↑Ki: removes ess, more overshoot, slower settling. ↑Kd: less overshoot, more damping, more noise. |
| Is the dead-zone compensation bang-bang? | It adds a fixed offset in the direction of the PID output to cancel the driver's dead zone. There is no threshold on the error and nothing switches the motor off. The offset does flip sign with the PID output, but at 90 % of breakaway it is too small to move the motor by itself. (Agree this with the instructor beforehand: see the note at the top of this guide.) |
| Why anti-windup? | During large steps the PWM saturates; the integrator would accumulate and cause overshoot. Clamping freezes it while saturated in the same direction. |
| Why a derivative filter (N = 250)? | The encoder moves in 0.24° steps; a raw derivative at 100 Hz jumps 24°/s per count. The filter (time constant 4 ms) limits that noise. |
| Why Ts = 10 ms? | Same as the Phase 1 logs, far faster than the loop (crossover 41.5 rad/s ≈ 7 Hz); the margins are computed with the sampling included. A phase margin of 45° needs Ts ≤ 11.2 ms. |
| Stability margins? | Discrete loop: PM 47.3° at 41.5 rad/s, GM 13.2 dB. |
| Why does the linear loop predict ≈ 24 % overshoot but the matrix shows 1–2 %? | T(s) is valid only for small steps (< ≈ 7°) where the PWM does not saturate. In the large steps the motor runs at full speed and the PID brakes it before the target. Small steps do overshoot: about 1.5° for a step of 5–10° in the simulation. |
| Steady-state error? | Plant integrator + PID integrator: type 2, zero for steps and ramps in the linear model; on hardware friction and quantization leave an error: 1–2 counts (≤ 0.5°) on the Phase 1 model, up to 3 counts (0.7°) on the data-driven model and up to 1.3° with changed parameters. Quote your measured value. |
| Why ×4 decoding? Ks? | Four times the resolution (0.24° instead of 0.96°); Ks = 1496/360 = 4.156 counts/deg. |
| Why round the set-point to counts? | So the error can be exactly zero; otherwise a set-point like 30° (124.67 counts) makes the integrator hunt between two counts. |
| How does the GUI send the set-point? | Chrome's Web Serial API, 115200 baud, text line `S90`; the Arduino clamps it to 0–180°, converts to counts and echoes it in the telemetry. |
| Why do hardware and simulation differ? | The L298N lets the motor coast when ENA is off (no electrical braking) and its speed saturates with PWM (top speed ≈ 190 rpm, model 256 rpm); static friction 55 > kinetic ≈ 47 PWM; backlash; quantization. A data-driven driver model fitted to the Phase 1 logs (99 % fit) shows this. |
| Encoder direction reversed? | Positive feedback → the motor runs away. Swap A/B or the motor wires. |
| Why is PWM ≈ 40–55 while the motor stands still? | The PID output is a few PWM (integral term), not exactly zero, and the compensation adds its offset. The total does not exceed the breakaway PWM (55 forward, 45 reverse), so friction holds the shaft. |
| How were the gains chosen? | We wrote the PID as Kd(s + z1)(s + z2)/s, so Kp = Kd(z1 + z2) and Ki = Kd·z1·z2. The zeros 30 and 0.5 follow from two calculations, Kd = 0.28 from a sweep in the simulation. Then Kp = 0.28·30.5 = 8.54 and Ki = 0.28·15 = 4.2. The derivation is in report Section 4.5: practise it on paper. |
| Why is z1 = 30? | Damping. Without the I term, ζ = (a + gKd)/(2√(gKd·z1)) is never less than √(a/z1). An overshoot of 5 % needs ζ ≥ 0.69, so z1 ≤ 14.95/0.69² = 31.4. We take it as large as allowed because Kp grows with it, and Kp has to overcome friction. |
| Why is z2 = 0.5? | The I term must be zero at rest, so what it collects on the way up comes back as an overshoot tail of 1.55 %·z2. The tail plus two encoder counts (1.07 % of 45°) must fit in the ±2 % band, so z2 ≤ 0.60. We take it as large as allowed because Ki removes the friction error faster. |
| Why is Kd = 0.28? | With both zeros fixed, only 0.27 to 0.31 meets everything. Below it the shaft stops 4 counts too far and needs more than 0.5 s to settle; above it the phase margin is less than 45°. 0.28 settles fastest (0.18 s). |
| Where do 5 %, 0.5 s, 0.5° and 45° come from? | The assignment gives no limits, so we set them. 5 % of 45° is 2.3° on the protractor; 0.5 s is about three times the shortest possible time for 150° (0.18 s); 0.5° is two encoder counts; 45° allows 19 ms of additional delay in the loop. |
| The closed loop also has zeros. Is the 5 % formula still valid? | Not exactly: it counts only the poles, so small steps overshoot more. The four large steps saturate the PWM, and there the braking limit decides: z1 ≤ 2a = 29.9, the same value. The simulation confirms 1–2 % overshoot for these steps. |
| Did you check the result another way? | Yes. A numerical search over 1080 gain combinations (`phase2/analysis/tune_pid.py`), which knows nothing about our zeros, ends close to them: its best design (Kp = 8, Ki = 5, Kd = 0.25) has zeros at −31.4 and −0.64. |
| How robust is the design? | In simulation, with drive, friction, breakaway and top speed changed by 10–30 %, overshoot stayed ≤ 2.7 %, but only 2 of 10 cases met the whole specification (settling up to 2.2 s, one step not settled in 3 s, error up to 1.3°). That is why Kd is checked on the real motor (Part 7). |

---

## Part 12 – Troubleshooting

| Problem | Fix |
|---|---|
| GUI: "Web Serial is not available" | use Chrome/Edge on a computer; or in `phase2/gui` run `python -m http.server 8000` and open `http://localhost:8000/motor_gui.html` |
| GUI: port busy / failed to open | close the Arduino Serial Monitor / Plotter and other GUI tabs |
| Connected but no data | wrong board program (upload again) or a bad USB cable; the baud is fixed at 115200 |
| Motor never moves | ENA jumper still on; ENA not on the pin in the sketch; 12 V off; common ground missing |
| Motor runs away | encoder direction: swap A/B (Part 5.2) |
| Angle does not change when the shaft is turned by hand | an encoder channel is missing: check A → D2, B → D3, 5V, GND |
| Angle jumps while still | encoder noise: shorter wires, away from motor wires, good ground |
| Pointer and GUI disagree | pointer slipping on the shaft, protractor off-centre, gear backlash (≈ 1°) |
| Zero is wrong after reconnecting | the Uno restarts on connect: re-zero (5.4) |
| Hunting / buzzing at rest | lower the compensation (Part 7) |
| `build_closed_loop_model` warnings | set those PID parameters by hand (8.4) |
| `simulate_closed_loop: Model not found` | run `build_closed_loop_model` first, from `phase2/matlab` |
| LaTeX font error | compile with **LuaLaTeX** (not pdfLaTeX) from inside `phase2/report` |

Phase 1 resolution instead of ×4: in `dc_motor_pid.ino` set `#define ENC_DECODING 1` and in
`phase2_params.m` set `P.ENC_DEC = 1` (0.96° per count, slower settling; both channels are still needed).

---

## Part 13 – Suggested split for 5 students

| Student | Tasks | Explains in the oral |
|---|---|---|
| 1 | mechanics, pointer and protractor, wiring check, photos | hardware set-up, visual sensor |
| 2 | Arduino upload, encoder/direction/zero checks, breakaway test | Arduino code, PID equations, anti-windup, compensation |
| 3 | hardware tests in the GUI, CSV exports, screenshot, video | GUI and serial protocol, performance matrix |
| 4 | Simulink: build, scripts, screenshot, reduction on paper | Simulink model, T(s), margins, simulated results |
| 5 | report: figures, compile, text, contribution table | simulation vs hardware differences |

Timeline: **Session 1** (≈ 2 h): Parts 3–5 and a first matrix run. **Session 2** (≈ 1.5 h):
Part 6 (trials, final, three matrix runs, photos, video). In parallel: Part 8 in MATLAB.
**Final day**: Part 9, then rehearse Part 11 together with the hardware running.

Bring to the oral: the assembled hardware, 12 V supply, USB cable, a laptop with Chrome and the
GUI, MATLAB with `dc_motor_closed_loop.slx` open, the printed report and the video.

---

## Appendix – what the code does (for the oral)

**Arduino (`dc_motor_pid.ino`)**

- `setup()`: pins, encoder interrupts on A and B (CHANGE), serial 115200, prints `READY` and `I`.
- `loop()`: reads serial characters (`pollSerial`) and every 10 ms calls `controlStep()`.
- `isrEncA()/isrEncB()`: quadrature decoding; +1 or −1 per edge (1496 counts per output turn).
- `controlStep()`: error in counts → degrees, `pidUpdate()`, `setMotor()`, sends the `D` line.
- `pidUpdate()`: P, filtered D, clamped I, output limits, dead-zone compensation, rounding.
- `setMotor()`: sign → IN1/IN2, magnitude → `analogWrite(ENA)`.
- `handleCommand()`: `S`, `K`, `C`, `E`, `Z`, `T`, `B`, `?`.

**GUI (`motor_gui.html`)**

- `SerialTransport`: opens the port with the Web Serial API and splits incoming text into lines.
- `handleLine()`: stores `D` lines (time, set-point, angle, PWM) and reads `I` lines (active gains).
- `sendSetpoint()`: clamps to 0–180 and sends `S<deg>`.
- `runMatrix()` / `runTrial()`: send the steps, wait on telemetry time, cut the data, `stepMetrics()`.
- `stepMetrics()`: OS %, ts (2 % band, at least one count), tr (10–90 %), tp, ess.
- Export functions: CSV files with the gains in the header.

**MATLAB (`phase2/matlab`)**

- `phase2_params.m`: every parameter and gain; `init_phase2.m` loads them.
- `build_closed_loop_model.m`: creates the Simulink model.
- `simulate_closed_loop.m`: runs it with a parameter struct (`Simulink.SimulationInput`).
- `step_metrics.m`: the same metric definitions as the GUI.

**Need help?** Put the three CSV files and the photos in `phase2/data/hardware/` and
`phase2/report/photos/` (or send them in the chat) and the figures, tables and report can be
regenerated for you.
