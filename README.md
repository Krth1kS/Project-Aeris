# Project AERIS

**An independent UAV dynamics, control and autonomy learning project.**

Project AERIS is a simulation-first engineering sandbox exploring how a simplified quadrotor responds to feedback, modelling error, sensor noise and degraded actuation. It combines reproducible Python models with a visual interactive course and experiment workspace.

The project is motivated by a question: **how can an autonomous aerial system maintain reliable behaviour when its model or measurements are wrong?**

## Research milestone · fault-tolerant quadrotor control

AERIS now includes a **six-degree-of-freedom 3D quadrotor simulation** with a bias-aware Kalman filter and effectiveness-aware rotor allocation. A paired 120-run study (five scenarios, two control configurations, twelve seeds) evaluates noisy measurements, GNSS bias and partial rotor degradation.

![Fault-tolerant tracking benchmark](docs/fault-study/combined.png)

| Combined fault condition (10–30 s) | Baseline | Fault-aware |
| --- | ---: | ---: |
| Mean 3D trajectory RMSE | 1.175 m | 0.157 m |
| Mean 3D position estimation RMSE | 0.328 m | 0.065 m |
| Recovery within 0.30 m for one second | 0/12 | 12/12 |
| Median recovery time, successful runs | Not recovered | 1.92 s |

These are **simulation-only** results using assumed independent visual position and noisy rotor-thrust proxy measurements. The estimator and allocator have not been validated on an aircraft. The noise-only case slightly favours baseline control.

[Technical report and assumptions](docs/fault-study/report.md) · [Experiment data](docs/fault-study/summary.csv) · [Research code](research/fault_tolerance.py)

Reproduce the study with `python -m research.run_study --seeds 12`.

## Demonstration · altitude control under uncertainty

![Altitude tracking comparison under 20 percent mass increase](docs/altitude-comparison.png)

This experiment compares a PD and PID altitude controller on a simplified vertical double-integrator plant. Both use identical proportional and derivative gains and a nominal hover feedforward term calculated using 1.4 kg. The simulated vehicle has an actual mass of 1.68 kg.

| Metric at 12 seconds | PD | PID |
| --- | ---: | ---: |
| Absolute altitude tracking error | 0.549 m | 0.027 m |
| Endpoint error reduction relative to PD | — | 95.1% |

Integral feedback compensates for a persistent thrust bias caused by the mass mismatch. This is a **deterministic simulation result**, not a measured flight-test result or a guarantee of robustness. See [the model and experiment notes](docs/engineering-notes.md) for assumptions and limitations.

## Implemented models

| Lab | Method | Experiment |
| --- | --- | --- |
| Hover | Vertical Newtonian dynamics | Thrust imbalance and body tilt |
| Altitude control | PD / PID with saturation and anti-windup | Mass mismatch and step tracking |
| Classical control | Bode magnitude and phase | Actuator lag and crossover |
| Attitude control | Planar pitch PD | Torque-limited angular tracking |
| State feedback | Analytic pole placement | Double-integrator eigenvalues and force limits |
| State estimation | Scalar Kalman filter | Noisy altitude measurements and dropout |
| Failure response | Aggregate thrust-effectiveness model | Persistent acceleration residual |
| Mission supervision | Explicit finite-state machine | Takeoff, hold, descend and completion |

The interactive workspace includes labelled force and coordinate-frame diagrams, derivations, simulation sliders, plotting, Python downloads, quizzes, experiment logging and learning checkpoints. It is a companion to the code, rather than a flight stack.

## Quick start

Requires Python 3.10+; the numerical models use only the standard library. Matplotlib is required for plots.

```bash
python -m venv .venv
# macOS/Linux:
source .venv/bin/activate
# Windows PowerShell: .venv\Scripts\Activate.ps1

python -m pip install -r requirements.txt
python aeris_lab.py pid --mass 1.68 --ki 0.8
```

Reproduce the comparison above (PNG and CSV):

```bash
python examples/compare_controllers.py
```

Run all regression tests after installing the requirements:

```bash
python -m unittest discover -s tests -v
```

Launch the visual lab locally:

```bash
python -m http.server 8000 --directory web
```

Open [http://localhost:8000](http://localhost:8000). All learner notes are browser-local; no accounts, private credentials or external service are required.

## Repository structure

```text
project-aeris/
├── aeris_lab.py          # Reproducible numerical models and CLI
├── examples/             # Benchmark comparison and plot generation
├── research/             # 3D fault-tolerance model and paired study
├── tests/                # Physics and numerical regression checks
├── docs/                 # Model assumptions, evidence and roadmap
├── web/                  # Standalone visual course and simulation lab
└── .github/workflows/    # Automated checks on pushes and pull requests
```

## Engineering scope

The introductory labs use simplified vertical and planar models; the research milestone includes a six-degree-of-freedom rigid-body simulator. Neither is a validated or certified autonomy system. The estimation lab assumes a known nominal velocity; the failure lab represents aggregate thrust loss rather than individual motor failures. Pole placement, coupled 3D dynamics and basic effectiveness-aware allocation are implemented. LQR, EKF and constrained optimal allocation remain future work.

The purpose is to learn through prediction, reproducible simulation, validation against analytic cases and critical evaluation of assumptions. The code and companion workspace were developed with AI assistance as part of the learning project. The repository does not claim independently completed coursework, operational flight testing or production-ready autonomy.

Maintained as an independent learning project by Karthik Subramani.
