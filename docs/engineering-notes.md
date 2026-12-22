# Model and experiment notes

## Coordinates and assumptions

For the vertical model, world-frame altitude z is positive upward, thrust T is the magnitude of the aggregate rotor thrust, and pitch θ tilts the thrust vector away from the vertical. Gravity acts downward. In the planar model:

- Vertical acceleration: a = T cos(θ) / m − g.
- Pitch acceleration: θ̈ = τ / I, where I = 0.035 kg·m² is the assumed pitch inertia.
- Nominal mass: 1.4 kg; standard acceleration of gravity used: 9.81 m/s².
- Fixed integration interval: 0.02 s; semi-implicit Euler (update velocity, then position).
- No wind, drag, ground effect, gyroscopic coupling or battery dynamics, except the explicitly modelled first-order actuator lag in the Bode exercise.

All parameters are illustrative, not taken from proprietary aircraft or flight-test records.

## Experiment A: altitude controller and mass uncertainty

**Question:** Can integral feedback compensate for a persistent force bias in the vertical model?

**Baseline:** Kp = 5 N/m; Kd = 5 N·s/m; Ki = 0. Nominal mass = 1.4 kg; simulated mass = 1.68 kg (20% increase), target = 2 m. Controller thrust is nominal hover thrust plus proportional, derivative-on-measurement and integral terms. Thrust is clipped to 0–26 N and integral accumulation is conditional to avoid windup.

**Variant:** Change only Ki to 0.8 N/(m·s).

**Evidence:** At t = 12 s, baseline absolute endpoint error = 0.549360 m and variant error = 0.026688 m. The reduction is 100 × (1 − 0.026688/0.549360) ≈ 95.1%. Results are reproducible using the comparison script and checked by the numerical test suite.

**Interpretation:** A PD loop uses proportional error to supply the steady additional thrust required by the heavier vehicle. Integral action generates that offset without persistent error. The finite-time endpoint metric is not a steady-state proof. Increasing integral gain can increase overshoot and compromise stability or create windup.

**Next tests:** sweep Ki and mass ratios, plot overshoot and settling time, verify time-step convergence, vary actuator effectiveness, and compare controller effort.

## Experiment B: thrust degradation

The fault example injects aggregate thrust effectiveness η = 0.65 at 4 s. The residual is actual acceleration minus predicted nominal acceleration. A persistent threshold crossing (10 consecutive samples at dt = 0.02 s) yields a detection timestamp of 4.18 s for the default deterministic condition. Hover margin at maximum thrust is 0.65 × 24 − 1.4 × 9.81 = 1.866 N.

This idealized detector uses noise-free acceleration and known command, not a sensor-based fault isolation algorithm. The residual could also arise from model mismatch or external disturbance; it cannot identify a particular failed rotor. A positive thrust margin is necessary but not sufficient for safe flight.

## Verification and limitations

The automated tests verify hover equilibrium, integration against the discrete constant-acceleration solution, tracking, actuator bounds, filter determinism, sensor dropout, residual behaviour, supervisory transition order and finite numerical output. They do not validate a physical airframe, demonstrate flight safety, or prove stability for all parameter combinations.

## References and further study

- Russ Tedrake, [Underactuated Robotics](https://underactuated.mit.edu/): planar and 3D quadrotor models; controllability; LQR.
- Karl J. Åström and Richard M. Murray, [Feedback Systems](https://fbsbook.org/): feedback, stability, frequency response and PID.
- [Python Control Systems Library](https://python-control.readthedocs.io/en/stable/): state-space models, frequency response, design and estimation.

## Roadmap (not implemented)

1. Coupled nonlinear 6-DOF rigid-body dynamics with a documented reference-frame convention and rotor mixer.
2. Linearise at hover; derive controllability and observability; implement LQR against pole-placement baseline.
3. Multistate estimator (position, velocity, attitude and sensor biases) with uncertainty and innovation consistency checks.
4. Sensor and actuator fault injection, detector false-alarm assessment and constrained control allocation.
5. Guidance and trajectory tracking with regression-test acceptance criteria.
6. Software-in-the-loop capstone with a documented test matrix and reproducible evidence.
