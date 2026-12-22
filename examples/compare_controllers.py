"""Reproduce the README comparison: python examples/compare_controllers.py."""
from pathlib import Path
import sys
import csv

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from aeris_lab import DEFAULTS, simulate


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    pd = simulate("pid", {**DEFAULTS["pid"], "ki": 0})
    pid = simulate("pid", DEFAULTS["pid"])
    error = lambda rows: abs(rows[-1][2]-rows[-1][1])
    epd, epid = error(pd), error(pid)
    improvement = 100*(1-epid/epd)

    plt.rcParams.update({"font.size":11,"axes.spines.top":False,
                         "axes.spines.right":False,"axes.labelcolor":"#233d4b",
                         "xtick.color":"#536b78","ytick.color":"#536b78"})
    fig, ax = plt.subplots(1, 2, figsize=(11,4.35), gridspec_kw={"width_ratios":[2.15,1]})
    fig.patch.set_facecolor("#ffffff")
    fig.suptitle("AERIS  /  Altitude tracking under a 20% mass increase",
                 x=.08, y=.98, ha="left",fontsize=16,fontweight="bold",color="#193746")
    fig.text(.08,.89,"Nominal mass 1.4 kg · actual mass 1.68 kg · 2 m step · 12 s simulation",
             color="#536b78",fontsize=10)
    ax[0].plot([r[0] for r in pd],[r[1] for r in pd],color="#b65f2c",lw=2.2,label="PD (Ki = 0)")
    ax[0].plot([r[0] for r in pid],[r[1] for r in pid],color="#007f78",lw=2.5,label="PID (Ki = 0.8)")
    ax[0].axhline(2,color="#667780",linestyle="--",lw=1.2,label="2 m command")
    ax[0].set(xlabel="Time (s)",ylabel="Altitude (m)",xlim=(0,12),ylim=(0,2.2))
    ax[0].legend(frameon=False,loc="lower right")
    ax[0].grid(alpha=.18)
    ax[1].bar(["PD","PID"],[epd,epid],color=["#b65f2c","#007f78"],width=.55)
    for i,val in enumerate([epd,epid]):
        ax[1].text(i,val+.017,f"{val:.3f} m",ha="center",fontweight="bold",color="#193746")
    ax[1].set(ylabel="Absolute endpoint error (m)",ylim=(0,epd*1.35),title=f"{improvement:.0f}% lower endpoint error")
    ax[1].grid(axis="y",alpha=.18)
    fig.subplots_adjust(left=.08,right=.96,top=.79,bottom=.20,wspace=.31)
    fig.text(.08,.055,"Illustrative model only · semi-implicit Euler, Δt = 0.02 s · no flight data",
             fontsize=9,color="#536b78")
    out=ROOT/"docs"/"altitude-comparison.png"
    fig.savefig(out,dpi=180,bbox_inches="tight")
    plt.close(fig)
    with (ROOT/"docs"/"altitude-comparison.csv").open("w",newline="") as f:
        writer=csv.writer(f)
        writer.writerow(["time_s","command_m","pd_altitude_m","pid_altitude_m","pd_thrust_N","pid_thrust_N"])
        writer.writerows((a[0],a[2],a[1],b[1],a[4],b[4]) for a,b in zip(pd,pid))
    print(f"PD endpoint error: {epd:.6f} m; PID: {epid:.6f} m; reduction: {improvement:.2f}%")

if __name__ == "__main__":
    main()
