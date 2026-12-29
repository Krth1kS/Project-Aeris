# Model review

29 December 2026 — AI-assisted analytical review of the [simulation](../research/fault_tolerance.py) and [introductory models](../aeris_lab.py).

## Physics

The model uses right-handed body axes (forward, left, up) and a world frame with positive z upwards.

- Translation: m p̈ = R e₃ T − mg e₃ − cv.
- Rotation: I ω̇ = τ − ω × (Iω).
- Rotor moments: τₓ = yT, τᵧ = −xT, with alternating yaw reaction moments.

The equations and mixer signs are consistent. At level hover, each rotor produces 3.4335 N. Maximum nominal thrust-to-weight ratio is 2.33.

## Analytical checks

- **Altitude control:** PD equilibrium error under a 20% mass increase is (1.68 − 1.4)g/Kp = 0.54936 m, matching the reported simulation endpoint to the displayed precision.
- **PID stability:** Kd Kp > m Ki for the unsaturated linear model. Default gains satisfy this condition.
- **Pole placement:** The introductory double-integrator gains give the intended poles −a and −b.
- **Estimation:** GNSS alone cannot distinguish absolute position from constant GNSS bias (observability rank 2/3). Independent absolute position measurements restore full observability.
- **Allocation:** Inverse mixing reproduces the requested wrench with exact effectiveness and no clipping. Once a rotor saturates, this is no longer guaranteed.

## Limitations and next steps

| Finding | Action |
| --- | --- |
| Euler-angle singularity and local attitude feedback | Flag invalid attitudes; consider quaternions and yaw wrapping. |
| No ground-contact model | Treat ground crossing as flight failure. |
| Only upper thrust limits logged | Monitor both bounds and wrench error. |
| Effectiveness estimate bounded below at 0.4 | Separate observer and allocation limits. |
| Idealised world-frame acceleration and rotor thrust measurements | Investigate realistic sensor and fault-observer models. |
| Different plant and filter discretisations | Check convergence at 20, 10 and 5 ms with consistent sensor timing and noise. |
| Estimator and allocator changed together | Run separate ablation tests. |
| Recovery measured using a one-second dwell | Check subsequent excursions and sustained recovery. |
| Introductory mission logic uses true effectiveness | Retain as a teaching example only. |

The parameters and sensor statistics are illustrative. Rotor gyroscopic effects and aerodynamic moments are omitted. The review checks mathematical consistency, not coupled-loop stability or physical flight performance. No simulations were rerun and no benchmark results were changed.
