# Project AERIS | Fault-tolerant quadrotor control under sensor and actuator uncertainty

**Technical report · version 0.2 · 22 December 2026**

## Abstract

This simulation study compares nominal feedback control against bias-aware state estimation and fault-aware actuator allocation on a six-degree-of-freedom quadrotor model. The vehicle follows a three-dimensional circular trajectory under sensor noise, a GNSS position bias, and a 20% loss of effectiveness in one rotor. Across 12 paired noise seeds in the combined case, the fault-aware configuration reduced mean post-injection trajectory RMSE from 1.175 m to 0.157 m, and position-estimation RMSE from 0.328 m to 0.065 m. It recovered within the specified tolerance in 12/12 cases (median 1.92 s), versus 0/12 for baseline. These are model-level findings under explicitly assumed sensor availability, not flight validation.

## 1. Model and control architecture

The quadrotor is a rigid body of mass 1.4 kg, principal inertia (0.025, 0.025, 0.045) kg·m², and rotor arm radius 0.23 m. World z points upward; body z is the thrust direction. Attitude uses ZYX Euler angles and body-frame angular rates. Each rotor has a 0–8 N command bound, with a nominal first-order thrust actuator time constant of 0.06 s.

```text
Top view, body frame; each rotor thrust points out of page (+z_b)

                         +x_b (forward)
                              ↑
                   1 ●        │        ● 4
                     ╲        │       ╱
              +y_b ←──────────⊙──────────
                     ╱                ╲
                   2 ●                 ● 3

Side view: R maps body thrust into world axes;
           gravity acts downward in world z.
                  ↑ T along +z_b
                 [vehicle] ----→ +x_b
                  ↓ mg in world -z
```

For world position p, velocity v, body angular velocity ω, attitude angles q, rotation R, thrust T and body torque τ:

- ṗ = v; m v̇ = R [0, 0, T]ᵀ − mg e₃ − 0.12 v.
- I ω̇ = τ − ω × Iω; q̇ = E(q) ω, where E is the ZYX Euler-rate map.
- Wrench [T, τx, τy, τz]ᵀ = A diag(η) f, where A maps the four rotor forces f into collective thrust and moments, and η denotes actuator effectiveness.
- Motor thrust follows a first-order lag; the plant uses semi-implicit Euler with Δt = 0.02 s.

A cascaded position/velocity PD controller generates a desired force vector from reference acceleration and estimated position/velocity. A PD attitude loop tracks the desired roll and pitch with zero yaw. Baseline allocation uses A⁻¹. Fault-aware allocation uses diag(η̂)⁻¹ A⁻¹ and clips individual commands. This is not a constrained optimal allocator.

```mermaid
flowchart LR
    R[3D trajectory] --> C[Cascaded position and attitude control]
    C --> A[Effectiveness-aware allocation]
    A --> P[6-DOF dynamics and motor lag]
    P --> S[GNSS, vision, acceleration and attitude sensors]
    S --> K[Position / velocity / bias Kalman filter]
    K --> C
    P --> H[Noisy individual thrust proxy]
    H --> O[Filtered effectiveness estimate]
    O --> A
    F[Injected sensor bias and rotor degradation] --> P
    F --> S
```

## 2. Estimation and fault accommodation

Each translation axis has a linear Kalman filter state x = [position, velocity, GNSS measurement bias]ᵀ. Prediction uses world-frame acceleration measurements as a known noisy input; the bias follows a random walk. GNSS observes position + bias at 10 Hz, while an independent unbiased visual position measurement at 5 Hz anchors the absolute position. The baseline fixes bias at zero. Both configurations use the same sensor types and comparable noise draws. Attitude and angular rates are directly measured with noise, not estimated by this filter.

An independent simulated thrust proxy measures each rotor’s achieved thrust with additive noise. Dividing this measurement by the nominal commanded motor state (including lag) produces an effectiveness observation, which is low-pass filtered with a 0.65 s time constant. The controller sees the estimate, not the injected effectiveness. This intentionally isolates the control allocation question; an operational rotor-health estimator would need validated sensors or residual-based identification.

## 3. Experimental design

- Reference trajectory: radius 1.5 m, angular frequency 0.35 rad/s, altitude 2 + 0.25 sin(0.5t) m.
- Duration 30 s; metrics over 10–30 s; 12 paired pseudorandom seeds per scenario (120 runs).
- Noise standard deviations: GNSS 0.12 m, visual position 0.07 m, preprocessed world acceleration 0.18 m/s², attitude 0.003 rad, gyro 0.012 rad/s, thrust proxy 0.09 N.
- At 10 s, bias scenarios add GNSS bias [0.45, −0.35, 0.55] m; degradation scenarios reduce rotor 1 effectiveness from 1.0 to 0.8.
- Recovery: after the largest post-injection excursion, first time tracking error returns to ≤0.30 m for at least 1 s, measured from injection; zero means the tolerance was never exceeded. No recovery means the criterion was not met by 30 s. This is not a guarantee of sustained stability.

## 4. Results

Mean per-run post-injection 3D RMSE (m), across 12 seeds. Recovery counts apply only to injected-bias or actuator scenarios.

| Scenario | Estimation baseline | Estimation aware | Tracking baseline | Tracking aware | Recovery baseline | Recovery aware |
|---|---:|---:|---:|---:|---:|---:|
| Nominal | 0.0003 | 0.0004 | 0.013 | 0.013 | — | — |
| Noise only | 0.054 | 0.063 | 0.073 | 0.086 | — | — |
| GNSS bias | 0.328 | 0.065 | 0.340 | 0.088 | 11/12 | 12/12 |
| Rotor loss | 0.054 | 0.063 | 1.131 | 0.156 | 0/12 | 12/12 |
| Combined | 0.328 | 0.065 | 1.175 | 0.157 | 0/12 | 12/12 |

![Representative paired run, seed zero](combined.png)

For the combined case, tracking RMSE decreased by 86.7%, estimation RMSE by 80.2%; mean peak tracking error fell from 1.637 m to 0.611 m. Tracking RMSE sample standard deviations were 0.017 m and 0.015 m respectively. Median recovery among successful fault-aware runs was 1.92 s; none of the baseline runs recovered. The noise-only condition exposes a trade-off: estimating an unnecessary bias state and responding to noisy thrust-health estimates slightly worsens tracking when no fault exists. No controller in these tested conditions hit rotor command saturation.

## 5. Limitations and next tests

The benchmark does not establish aircraft-level robustness. It assumes an independently anchored visual position measurement, preprocessed world-frame acceleration, directly measured attitude, and a noisy independent per-rotor thrust proxy. It uses a diagonal inertia model, simplified translational drag, Euler attitude coordinates (valid away from the singularity), and omits wind, ground interaction, battery limits, sensor delay, model mismatch, complete motor failure and fault isolation. Results depend on tuning, injected fault magnitudes and the test trajectory. Twelve seeds quantify limited noise sensitivity, not statistical assurance or certification.

**Next investigations:** perform estimator-only and allocation-only ablations in combined conditions; sweep effectiveness and bias magnitudes; test sensor dropout and delay; replace thrust proxy with a residual-driven observer; validate time-step convergence; test constrained allocation near saturation. The present model represents a simulation study, not an autonomous flight stack.

## Reproduction

From the repository root:

```bash
python -m pip install -r requirements.txt
python -m research.run_study --seeds 12
python -m unittest discover -s tests -v
```

See [per-seed metrics](metrics.csv), [aggregate metrics](summary.csv) and [model source](../../research/fault_tolerance.py). Background reading: [MIT Underactuated Robotics](https://underactuated.mit.edu/), [Feedback Systems](https://fbsbook.org/), [Python Control Systems Library](https://python-control.readthedocs.io/en/stable/). This benchmark and report were developed with AI assistance as part of the ongoing AERIS learning project.
