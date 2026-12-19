# Hardware data (GUI exports)

Save the files exported by `phase2/gui/motor_gui.html` here **with these names**, then run
`python3 phase2/analysis/make_report_figures.py` and recompile the report:

| File | How to get it in the GUI | Used for (report item) |
|---|---|---|
| `hw_trials.csv` | *Tuning trial* tab → presets 1–4, 0° → 90°, *Run trial* for each → *Export trials (CSV)* | 4 tuning graphs + table (6) |
| `hw_final.csv` | one more trial with the final gains, e.g. 0° → 120° → *Export trials (CSV)* (clear the trials first) | final response (7) |
| `hw_matrix.csv` | *Performance matrix* tab → *Run matrix test* → *Export matrix data (CSV)* | performance matrix sim vs hardware (8) |

Files recorded in the GUI **demo mode** start with `SIM_` and contain `SIMULATED` in
their header — they are not hardware data and must not be used here.
