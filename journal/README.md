# Engineering journal

This journal records investigations from 29 December 2026 onward. It complements the existing technical report rather than reconstructing the earlier development history.

Entries distinguish analytical predictions, simulation results and interpretation. Proposed tests are marked as such until executed. AI-assisted derivations and implementation are identified; personal hypotheses and observations should be recorded by the author as the work progresses.

## 01 — Rotor degradation and control authority

**Opened:** 29 December 2026  
**Status:** Proposed investigation; simulations not yet run.

### Question

At what rotor effectiveness does conventional balanced hover become infeasible, and how does that limit compare with the ability to track a moving reference?

### Model

Use the existing [six-degree-of-freedom simulator](../research/fault_tolerance.py). Its nominal mass is 1.4 kg, gravitational acceleration is 9.81 m/s², and each rotor has a maximum nominal thrust command of 8 N. Rotor 1 has effectiveness eta; the remaining three are healthy.

### Analytical starting point (AI-assisted)

For stationary, level hover with zero roll, pitch and yaw moments, the symmetric allocation matrix in the current model requires equal achieved thrust from all four rotors.

- Required collective thrust: mg = 13.734 N.
- Required achieved thrust per rotor: mg/4 = 3.4335 N.
- Maximum achieved thrust of rotor 1: 8 eta N.
- Maximum balanced collective thrust: 32 eta N.
- Necessary effectiveness for balanced hover: eta >= mg/(4 × 8) = 0.4291875 (approximately 42.9%).

At 75% effectiveness, the maximum balanced collective thrust is 24 N and the margin above weight is 10.266 N. This is an analytical example, not a simulation result.

The boundary assumes steady hover, the existing symmetric geometry and yaw moment model, and no external disturbance. It does not establish dynamic stability, recovery, or the ability to track a trajectory. At the boundary the degraded rotor has no upward thrust-command reserve.

### Proposed experiment

1. Isolate actuator degradation initially: use the existing trajectory, nominal sensor noise and no injected GNSS bias.
2. Sweep rotor 1 effectiveness from 100% to 30% in 10 percentage-point steps, adding finer samples around the analytical hover boundary.
3. Compare baseline and effectiveness-aware allocation using identical noise seeds, controller gains and initial conditions.
4. Record post-fault tracking RMSE, peak error, recovery time, minimum altitude and rotor command saturation (including lower and upper bounds).
5. Inspect achieved wrench versus requested wrench near saturation. Distinguish failure to track from failure to maintain altitude.

The existing observer clips its effectiveness estimate to a minimum of 0.4. Interpret results below that value accordingly; a separate ideal-known-effectiveness allocation comparison may help isolate this limitation.

### Author's hypothesis

Pending: record a prediction before running the sweep, including whether trajectory tracking will deteriorate before the static hover boundary and why.

### Results and interpretation

Pending. No new numerical results are claimed in this entry.
