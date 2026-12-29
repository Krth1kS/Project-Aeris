"""Run from repository root: python -m research.rotor_sweep."""
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from .fault_tolerance import Scenario, run, COLUMNS, FAULT_TIME, M, G, MAX_THRUST

def main():
    fig, ax = plt.subplots()
    for aware in (False, True):
        errors = []
        for eta in (1., .8, .6, .4):
            s = Scenario("rotor sweep", sensor_noise=True, degradation=True,
                         rotor_effectiveness=eta)
            d = run(s, aware, seed=0)
            invalid = (~np.isfinite(d).all(axis=1) |
                       (d[:, COLUMNS.index("ground_crossing")] > 0) |
                       (d[:, COLUMNS.index("euler_clamp_region")] > 0))
            post = d[:, 0] >= FAULT_TIME
            rmse = np.nan if invalid.any() else np.sqrt(np.mean(d[post, 10]**2))
            errors.append(rmse)
            print(f"aware={aware}, eta={eta:.2f}, RMSE={rmse:.3f} m, invalid={invalid.any()}")
        ax.plot([100, 80, 60, 40], errors, "o-", label="Fault-aware" if aware else "Baseline")
    ax.axvline(100*M*G/(4*MAX_THRUST), linestyle="--", color="grey", label="Balanced hover limit")
    ax.set(xlabel="Rotor effectiveness (%)", ylabel="Post-fault tracking RMSE (m)")
    ax.invert_xaxis()
    ax.legend()
    fig.tight_layout()
    fig.savefig(Path(__file__).resolve().parents[1]/"journal"/"rotor-sweep.png", dpi=150)

if __name__ == "__main__":
    main()
