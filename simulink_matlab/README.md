# Maglev PID Control — MATLAB & Simulink Package

Calibrated behavioral Simulink models and classical control analysis suite for the Arduino Uno / SS49E / 24 V electromagnet Magnetic Levitation system.

## Quick Start (Single Command)

Open MATLAB, navigate to this folder, and run:

```matlab
run_all            % Runs full analysis & generates all 5 report figures + CSV table
run_all('open')    % Same + opens both Simulink models
run_all('all')     % Force-rebuilds .slx models, regenerates figures, and opens models
```

## Included Files

| File | Purpose |
| :--- | :--- |
| `run_all.m` | Single-command entry point for the whole project |
| `Maglev_Behavioral_PID.slx` | Standard-block closed-loop behavioral Simulink model (with Simulink `PID Controller` block) |
| `Maglev_Controller_Comparison.slx` | Parallel comparison of Lead, Lead-Lag, PD, and PID into one combined Scope |
| `maglev_params.m` | Physical plant & hardware presets (`'best_3'`, `'best_2'`, `'stable_ball'`, `'best_1'`, `'best_3_pid'`) |
| `design_controllers.m` | Linearized transfer function \(G(s)\) and Lead / Lead-Lag / PD / PID controller designs |
| `build_behavioral_models.m` | Programmatically builds both `.slx` models using standard Simulink blocks |
| `run_professor_analysis.m` | Generates all 5 publication-ready report PNGs and `controller_metrics_table.csv` |
| `plot_experimental_vs_sim.m` | Overlays real Arduino serial log (`ON P=... U=...`) against `Maglev_Behavioral_PID.slx` |
| `Maglev_PID_Simulink.slx` | Bonus: bit-exact 1 kHz discrete Arduino firmware simulation (LUT, Median-3, Safety FSM) |

## Overlaying Real Hardware Logs

Save a serial log snippet from `adjust_PID.py` into a text file (e.g. `hover_log.txt`) and run:

```matlab
plot_experimental_vs_sim('hover_log.txt', 'best_3')
```
