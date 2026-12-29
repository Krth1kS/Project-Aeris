# Physics and mathematical model audit

29 December 2026 — AI-assisted source review; analytical checks only. No simulation rerun or aircraft validation in this review.

## 1. Rigid-body model

Source: [fault_tolerance.py](../research/fault_tolerance.py).

Body axes are forward, left, up (right-handed); world z is up. R = Rz(yaw) Ry(pitch) Rx(roll) maps body vectors to world vectors. The implemented rotation matrix and ZYX Euler-rate mapping agree with these conventions away from the pitch singularity.

Translational dynamics: m p̈ = R e3 T − mg e3 − c v, with c = 0.12 kg/s.
Rotational dynamics: I ω̇ = τ − ω × (Iω).
Both agree with the implemented rigid-body equations for constant mass and inertia. Rotor gyroscopic effects and aerodynamic moments are omitted.

For a rotor at (x_i, y_i, 0), r_i × F_i = (y_i T_i, −x_i T_i, 0). The mixer uses these signs correctly; alternating yaw reaction moments are an assumed linear thrust relationship. Equal thrust gives zero net moment and 3.4335 N per rotor at level hover. The nominal maximum thrust-to-weight ratio is 32/13.734 = 2.33. Parameters are illustrative, not identified from hardware.

## 2. Feedback and stability

The introductory vertical model uses m z̈ = T − mg at zero tilt. With nominal hover feedforward and PD feedback, equilibrium error for the 20% mass increase is (1.68 − 1.4) × 9.81 / 5 = 0.54936 m. This agrees with the reported endpoint error to the displayed precision.

For the unsaturated PID model, the characteristic polynomial is m s³ + Kd s² + Kp s + Ki. Positive coefficients and Kd Kp > m Ki are sufficient for cubic Hurwitz stability. Default gains satisfy 25 > 1.344. This is a local linear result, not a proof for saturation or anti-windup.

The introductory pole-placement gains m ab and m(a+b) give poles −a and −b for the unsaturated double integrator. The Bode model includes first-order actuator lag; the ideal derivative and separate lag model should not be confused with the nonlinear research simulation.

The research controller uses a desired force direction and zero desired yaw. Its roll/pitch decomposition is correct for that yaw convention when the arcsine is not clipped. The Euler-angle error and body-rate damping are a local attitude-control approximation, not a globally valid geometric controller. Yaw wrapping and large-angle behaviour require investigation.

## 3. Estimation and allocation

Per-axis filter state is [position, velocity, GNSS bias]. F and B match constant-acceleration kinematics; the Joseph covariance update is appropriate. With GNSS alone, H = [1,0,1], the observability matrix has rank 2: a constant position offset cannot be distinguished from GNSS bias. Adding independent absolute position H = [1,0,0] gives rank 3 over the measurement sequence. The assumed visual measurement therefore matters fundamentally.

The plant uses semi-implicit Euler while the filter uses exact constant-acceleration discretisation. Their position increments differ by 0.5 a dt² per step for identical acceleration and initial state. This is a small but real model inconsistency; quantify it in a time-step convergence study before changing the benchmark.

The acceleration input is simulated world-frame translational acceleration, not raw accelerometer specific force. Real IMU processing would require attitude transformation, gravity compensation and bias handling. Q and R are illustrative tuning values, not calibrated sensor statistics.

Allocation uses diag(eta_hat)^−1 A^−1 w followed by clipping. Without clipping and with exact effectiveness it reproduces the requested wrench. Once a command clips, that equality no longer holds; thrust and moments are not prioritised. The thrust proxy and nominal motor state are available directly in simulation; this is not a demonstrated onboard fault-identification method.

## 4. Issues to resolve before severe-fault experiments

| Priority | Finding | Proposed action |
| --- | --- | --- |
| High | Euler-rate denominator is silently clamped near pitch ±90 degrees; equations cease to represent exact rigid-body kinematics there. | Flag out-of-domain trajectories or implement quaternion attitude propagation; do not interpret singular-region results as valid. |
| High | No ground-contact model in research simulator; altitude can become negative. | Record first ground crossing and classify as failure; do not treat subsequent motion as physical flight. |
| High | Saturation metric counts only upper command limits, not zero-thrust clipping or wrench error. | Log both limits and requested versus achieved wrench. |
| High | Effectiveness estimate is bounded below at 0.4. | Separate observer limitations from allocation feasibility in severity sweep. |
| Medium | Baseline versus aware changes both estimator and allocation simultaneously. | Add estimator-only and allocation-only ablations. |
| Medium | Recovery metric uses a one-second dwell after the largest excursion, not sustained tracking. | Report later excursions or sustained recovery separately. |
| Medium | No demonstrated integration convergence or coupled-loop stability margins. | Compare dt = 0.02, 0.01 and 0.005 s with consistent physical sensor rates and noise assumptions. |
| Medium | Introductory mission supervisor uses true effectiveness and idealised ground reset. | Keep labelled as an illustrative state machine, not autonomous fault detection or landing validation. |

## 5. Verification status

The core equations are internally consistent within the stated operating assumptions. This is a source-level assessment, not a proof of numerical correctness, stability or real-aircraft performance. Existing benchmark outputs and source code are unchanged. Next: implement targeted verification tests and instrumentation before the rotor degradation sweep.
