"""Run the paired numerical fault-tolerance study and write artifacts.
From repository root: python -m research.run_study --seeds 12
"""
import argparse
import csv
from pathlib import Path
import numpy as np
from .fault_tolerance import SCENARIOS, run, metrics, FAULT_TIME, TOL, COLUMNS

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "docs" / "fault-study"


def main(seeds=12):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    OUT.mkdir(parents=True,exist_ok=True)
    records, representative = [], {}
    for s in SCENARIOS:
        for seed in range(seeds):
            for aware in [False,True]:
                d=run(s,aware,seed)
                m=metrics(d,s)
                records.append(dict(scenario=s.name,controller="fault-aware" if aware else "baseline",seed=seed,**m))
                if s.name=="combined" and seed==0:
                    representative[aware]=d
    with (OUT/"metrics.csv").open("w",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=records[0].keys());writer.writeheader();writer.writerows(records)
    summaries=[]
    for s in SCENARIOS:
        for controller in ["baseline","fault-aware"]:
            r=[x for x in records if x["scenario"]==s.name and x["controller"]==controller]
            recovery=[x["recovery_s"] for x in r if np.isfinite(x["recovery_s"])]
            summaries.append(dict(scenario=s.name,controller=controller,seeds=seeds,
                est_rmse_mean_m=np.mean([x["est_rmse_m"] for x in r]),
                track_rmse_mean_m=np.mean([x["track_rmse_m"] for x in r]),
                track_rmse_sd_m=np.std([x["track_rmse_m"] for x in r],ddof=1) if seeds>1 else 0,
                peak_error_mean_m=np.mean([x["peak_error_m"] for x in r]),
                recovery_successes=len(recovery) if s.measurement_bias or s.degradation else "",
                recovery_median_s=np.median(recovery) if recovery else "",
                saturation_mean_pct=np.mean([x["saturation_pct"] for x in r])))
    with (OUT/"summary.csv").open("w",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=summaries[0].keys());writer.writeheader();writer.writerows(summaries)
    for row in summaries:
        print(row)
    plt.rcParams.update({"font.size":10,"axes.spines.top":False,"axes.spines.right":False})
    fig, ax = plt.subplots(2,2,figsize=(10,7.2))
    fig.suptitle("AERIS  /  Combined sensor bias and rotor degradation",fontsize=15,fontweight="bold",x=.08,ha="left")
    b,a=representative[False],representative[True]
    for data,label,color in [(b,"Baseline","#b45b33"),(a,"Fault-aware","#087e80")]:
        ax[0,0].plot(data[:,0],data[:,10],label=label,color=color,lw=1.7)
        ax[0,1].plot(data[:,0],data[:,11],label=label,color=color,lw=1.3)
        ax[1,0].plot(data[:,4],data[:,5],label=label,color=color,lw=1.5)
    ax[0,0].axhline(TOL,color="#6c7a80",ls=":",label="0.30 m tolerance")
    ax[0,0].set(title="3D trajectory tracking error",ylabel="Euclidean error (m)",xlabel="Time (s)")
    ax[0,1].set(title="3D position estimation error",ylabel="Euclidean error (m)",xlabel="Time (s)")
    ax[1,0].plot(a[:,1],a[:,2],"--",color="#172f3a",label="Reference",lw=1.4)
    ax[1,0].set(title="Horizontal path",xlabel="World x (m)",ylabel="World y (m)",aspect="equal")
    ax[1,1].plot(a[:,0],a[:,12],"--",color="#172f3a",label="Injected effectiveness")
    ax[1,1].plot(a[:,0],a[:,13],color="#087e80",label="Estimated effectiveness")
    ax[1,1].set(title="Rotor 1 effectiveness",xlabel="Time (s)",ylabel="Effectiveness (ratio)",ylim=(.65,1.08))
    for axis in [ax[0,0],ax[0,1],ax[1,1]]:
        axis.axvline(FAULT_TIME,color="#75858b",ls="--",lw=1)
        axis.grid(alpha=.15)
    for axis in ax.flat: axis.legend(frameon=False,fontsize=8)
    fig.text(.08,.018,"Seed 0 · nominal GNSS bias step and 20% rotor effectiveness loss at 10 s · illustrative simulation",fontsize=9,color="#526a76")
    fig.tight_layout(rect=[0,.045,1,.94])
    fig.savefig(OUT/"combined.png",dpi=135)
    plt.close(fig)

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--seeds",type=int,default=12)
    args=p.parse_args()
    if args.seeds<1: p.error("seeds must be positive")
    main(args.seeds)
