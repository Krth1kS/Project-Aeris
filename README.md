# Project AERIS

**Fault-tolerant quadrotor control under sensor and actuator uncertainty**

I started AERIS to explore a question that grew out of my experience in aircraft flight testing and avionics: how can an aircraft maintain controlled flight when its measurements are unreliable or its actuators no longer respond as expected?

This is an ongoing personal engineering project using Python simulations to study flight dynamics, feedback control, state estimation and control allocation.

## Quadrotor fault study

The current model simulates six-degree-of-freedom rigid-body dynamics and compares a baseline controller with a bias-aware Kalman filter and rotor-effectiveness-aware allocation. The benchmark comprises five scenarios, two configurations and 12 paired seeds (120 runs).

![Combined GNSS bias and rotor degradation](docs/fault-study/combined.png)

For the combined GNSS bias and 20% rotor effectiveness loss, injected at 10 s:

| Metric (10–30 s) | Baseline | Fault-aware |
| --- | ---: | ---: |
| Mean trajectory RMSE | 1.175 m | 0.157 m |
| Mean position estimation RMSE | 0.328 m | 0.065 m |
| Runs meeting recovery criterion | 0/12 | 12/12 |
| Median recovery time (successful runs) | — | 1.92 s |

The noise-only case slightly favours the baseline. The fault-aware configuration assumes independent visual position measurements and a noisy per-rotor thrust proxy; it does not demonstrate fault isolation from ordinary onboard sensors alone. No physical flight testing has been performed.

[Technical report](docs/fault-study/report.md) · [Results CSV](docs/fault-study/summary.csv) · [Simulation source](research/fault_tolerance.py)

## Altitude control

An earlier, simpler experiment compares PD and PID altitude control with a 20% mass increase relative to the nominal model (1.4 to 1.68 kg). At 12 s, absolute tracking error falls from 0.549 m to 0.027 m with integral action, a 95.1% reduction for this particular simulation.

[Comparison plot](docs/altitude-comparison.png) · [Model and experiment notes](docs/engineering-notes.md)

## Reproduce the results

Python 3.10+ is required. From the repository root:

```bash
python -m pip install -r requirements.txt
python examples/compare_controllers.py
python -m research.run_study --seeds 12
python -m unittest discover -s tests -v
```

## Repository guide

- `research/` — 3D dynamics, estimation, allocation and benchmark runner.
- `examples/` and `aeris_lab.py` — introductory numerical experiments.
- `tests/` — physics and numerical regression checks.
- `docs/` — assumptions, results and technical report.
- `web/` — companion learning workspace covering dynamics, control and estimation. Launch locally with `python -m http.server 8000 --directory web` and open http://localhost:8000.

## Next investigation

Determine how much individual rotor degradation can be accommodated before actuator limits prevent balanced hover or trajectory tracking. Compare the analytical hover boundary with simulated tracking performance, then investigate the limitations of the assumed thrust measurements.

## Scope and authorship

AERIS is a personal learning project, not a validated flight stack. The code, documentation and learning workspace have been developed with AI assistance. The results are simulation-only, and the model parameters are illustrative rather than derived from proprietary aircraft data.

Karthik Subramani
