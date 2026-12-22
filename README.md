# EPE342 — Closed-Loop 2-DOF PID Magnetic Levitation (Maglev) System

**Suez University — Faculty of Engineering | Course: `EPE342` (Control Systems Engineering)**

A complete end-to-end hardware, modeling, classical control design, Simulink validation, and visualization project for a **24 V Arduino Uno 2-DOF PID Electromagnetic Levitation Platform**.

![Maglev Hardware Testbed](simulink_matlab/report_figures/maglev_hero.png)

---

## Key Project Highlights

| Metric | Value | Notes |
|---|---|---|
| **Control Loop / PWM** | `1.0 kHz` / `31.25 kHz` | Arduino Uno Timer1 Mode 14 Fast PWM (`IRLZ44Z` MOSFET) |
| **Identified Plant Poles** | `-77.96`, `-16.10`, **`+13.85 rad/s`** | Unstable RHP pole; static stability bound $K_{p,\min} = 30.12\text{ V/V}$ |
| **Deployed Controller (`best_3_ki1`)** | `Kp=70`, `Ki=1.0`, `Kd=4.0`, `τf=16 ms` | 2-DOF Derivative-on-Measurement ($c=0$) + `V_FF = 8.8 V` + `coilScale = 0.43` |
| **Stability Margins** | **PM = `+23.6°`**, **GM = `8.4 dB`** | Nyquist: 1 CCW encirclement ($P=1, N=-1 \Rightarrow Z=0$, Stable) |
| **Setpoint Step Validation** | **MAE = `0.45 counts` (`0.31 mm`)** | `SP: 86.0 → 81.5` vs. `Maglev_Behavioral_PID.slx` (`< 1 ADC bit`) |
| **Push Disturbance Recovery** | **MAE = `0.91 counts` (`0.63 mm`)** | `0.18 s` catch; reproduces `13.0 V → 7.6 V → 8.6 V` braking profile |

---

## Repository Structure

```text
EPE342-Maglev-Control-System/
├── firmware/
│   └── Maglev_Original_Stable_Diagnostic/
│       └── Maglev_Original_Stable_Diagnostic.ino   # 1 kHz Arduino 2-DOF PID + safety state machine
├── host_gui/
│   └── adjust_PID.py                               # Live 19-parameter serial tuner, plotter & 1-click CSV export
├── simulink_matlab/
│   ├── maglev_params.m                             # Calibrated physical plant & controller presets
│   ├── build_behavioral_models.m                   # Builds standard-block Simulink models
│   ├── build_maglev_simulink.m                     # Builds 1 kHz bit-exact discrete firmware Simulink model
│   ├── design_controllers.m                        # Lead, Lead-Lag, Filtered-PD & PID design
│   ├── run_professor_analysis.m                    # Full Bode, step, disturbance & nonlinear analysis
│   ├── generate_nyquist_and_rlocus.m               # Compensated Root Locus & Nyquist stability plots
│   ├── plot_experimental_vs_sim.m                  # Hardware CSV vs. Simulink validation overlays
│   ├── run_all.m                                   # One-click full MATLAB/Simulink pipeline
│   ├── Maglev_Behavioral_PID.slx                   # Nonlinear behavioral Simulink model (2-DOF PID)
│   ├── Maglev_Controller_Comparison.slx            # 4-controller parallel comparison model
│   ├── Maglev_PID_Simulink.slx                     # 1 kHz discrete firmware Simulink model
│   └── report_figures/                             # Exported plots, Simulink diagrams & metrics CSV
├── experimental_data/
│   ├── a86toa81.5_expirement.csv                   # Logged hardware setpoint step telemetry (50 Hz)
│   └── push_expiremnt.txt                          # Logged external downward push recovery telemetry
├── documentation/
│   ├── Maglev_Technical_Report.pdf                 # Full 17-page Technical Project Report
│   ├── Maglev_Technical_Report.tex                 # Report LaTeX source
│   ├── Maglev_System_Datasheet.pdf                 # 1-page Suez University Product Datasheet + 4-view CAD drawing
│   ├── generate_datasheet.py                       # Datasheet & vector orthographic/isometric generator
│   └── Maglev_Video_Script_5Speakers.pdf           # Timed 5-speaker Egyptian Arabic voiceover script
└── explainer_video/
    ├── Maglev_Final_Narrated_1080p.mp4             # Complete 1080p30 narrated Manim project explainer (4m 06s)
    ├── scene01_hardware_architecture.py            # Manim Part 1: Hardware architecture & live closed-loop
    ├── maglev_explainer.py                         # Manim Parts 2–6: Modeling, ID, PID/Stability & Validation
    ├── ArduinoUno.svg                              # Vector Arduino Uno board asset
    ├── prepare_audio.py                            # Silence trimming & -16 LUFS audio normalization pipeline
    └── assemble_narrated_video.py                  # Frame-accurate audio-video sync & FFmpeg muxer
```

---

## Quick Start

### 1. Run MATLAB / Simulink Analysis & Validation
```matlab
cd simulink_matlab
run_all
```

### 2. Run Live Hardware Diagnostics GUI
```bash
pip install pyserial matplotlib
python host_gui/adjust_PID.py
```

---

## Project Team (`EPE342`)
- **Ali Sayed Ibrahim**
- **Muhammad Sayed Hasan**
- **Mazen Ismael Ali**
- **Ziad Morsy Muhammad**
- **Ahmed Mahmoud Helmy**
- **Abdelrahman Osama Fahim**
- **Badr Hesham Abdul-Fattah**
