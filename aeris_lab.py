#!/usr/bin/env python3
"""AERIS educational numerical laboratory. Python 3; matplotlib optional for plots.
Run: python aeris_lab.py pid --mass 1.68 --ki 0.8
Models are deliberately simplified, not suitable for real aircraft operation.
"""
import argparse
import csv
import math
from pathlib import Path

DEFAULTS = {
    "hover": dict(mass=1.4, thrust=13.734, tilt=0),
    "pid": dict(kp=5, ki=.8, kd=5, mass=1.68, target=2),
    "bode": dict(kp=5, kd=5, lag=.12),
    "attitude": dict(kp=.8, kd=.2, target=15, limit=.3),
    "state": dict(a=1.5, b=2, limit=8, target=2),
    "kalman": dict(noise=.35, q=.003, r=.12, drop=2),
    "fault": dict(eff=.65, threshold=1, limit=24),
    "mission": dict(eff=.8, target=2, hold=4),
}

def clip(x, low, high):
    return min(high, max(low, x))

def simulate(mode, p):
    """Return rows (time/frequency, response, reference, extra, effort, mode)."""
    if mode == "bode":
        rows = []
        for j in range(241):
            w = 10 ** (-1+j*3/240)
            L = (p["kp"]+1j*p["kd"]*w)/(1.4*(1j*w)**2*(1+1j*p["lag"]*w))
            phase = math.degrees(math.atan2(p["kd"]*w,p["kp"]))-180-math.degrees(math.atan(p["lag"]*w))
            rows.append((w,20*math.log10(abs(L)),0,phase,None,""))
        return rows
    dt, duration = .02, 22 if mode == "mission" else 12
    z = v = integral = x = 0.0
    P = 1.0
    seed = 42
    def rand():
        nonlocal seed
        seed = (1664525*seed+1013904223) % 2**32
        return seed / 2**32
    rows = []
    mission, hold_start = "TAKEOFF", 0
    persist = 0
    detected = None
    for j in range(round(duration/dt)+1):
        time = j*dt
        command = p.get("target",2)
        extra = None
        u = 0.0
        eta = 1.0
        if mode == "hover":
            command = 0
            u = p["thrust"]
            acceleration = u*math.cos(math.radians(p["tilt"]))/p["mass"]-9.81
        elif mode == "kalman":
            z = .25*time
            noise = math.sqrt(-2*math.log(max(rand(),1e-10)))*math.cos(2*math.pi*rand())
            y = z+p["noise"]*noise
            xp = x + (.25*dt if j else 0)
            Pp = P+p["q"]
            if 4 <= time < 4+p["drop"]:
                x, P, measurement = xp, Pp, None
            else:
                K = Pp/(Pp+p["r"])
                x, P, measurement = xp+K*(y-xp), (1-K)*Pp, y
            rows.append((time,x,z,measurement,None,""))
            continue
        elif mode == "attitude":
            command = math.radians(command)
            u = clip(p["kp"]*(command-z)-p["kd"]*v,-p["limit"],p["limit"])
            acceleration = u/.035
        elif mode == "state":
            u = clip(1.4*p["a"]*p["b"]*(command-z)-1.4*(p["a"]+p["b"])*v,-p["limit"],p["limit"])
            acceleration = u/1.4
        else:
            mass = p["mass"] if mode == "pid" else 1.4
            kp,kd,ki = (p["kp"],p["kd"],p["ki"]) if mode == "pid" else (5,5,.8)
            limit = p.get("limit",26)
            if mode == "fault" and time >= 4:
                eta = p["eff"]
            if mode == "mission":
                eta = p["eff"] if time >= 5 else 1
                if mission == "TAKEOFF" and z >= p["target"]*.92:
                    mission, hold_start = "HOLD", time
                if mission != "COMPLETE" and ((mission == "HOLD" and time-hold_start >= p["hold"]) or (time >= 5 and eta < .7)):
                    mission = "DESCEND"
                if mission == "DESCEND" and z <= .05 and time > 1:
                    mission = "COMPLETE"
                command = 0 if mission in ("DESCEND","COMPLETE") else p["target"]
                if mission == "COMPLETE":
                    z = v = 0
            e = command-z
            raw = 1.4*9.81+kp*e+ki*integral-kd*v
            u = clip(raw,0,limit)
            if raw == u or raw > limit and e < 0 or raw < 0 and e > 0:
                integral += e*dt
            acceleration = eta*u/mass-9.81
            if mode == "fault":
                extra = acceleration-(u/1.4-9.81)
                persist = persist+1 if abs(extra)>p["threshold"] else 0
                if persist >= 10 and detected is None:
                    detected = time
        scale = 180/math.pi if mode=="attitude" else 1
        rows.append((time,z*scale,command*scale,extra,u,mission if mode=="mission" else ""))
        if mode == "mission" and mission == "COMPLETE":
            continue
        v += acceleration*dt
        z += v*dt
        if mode == "mission" and z < 0:
            z = v = 0
    if mode == "fault":
        print("Detection time:", detected, "s; remaining hover margin:", p["eff"]*p["limit"]-1.4*9.81,"N")
    return rows

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode",choices=DEFAULTS)
    for key in sorted(set().union(*(d.keys() for d in DEFAULTS.values()))):
        parser.add_argument("--"+key,type=float)
    parser.add_argument("--no-plot",action="store_true")
    args=parser.parse_args()
    p={k:getattr(args,k) if getattr(args,k) is not None else value for k,value in DEFAULTS[args.mode].items()}
    rows=simulate(args.mode,p)
    path=Path("aeris-"+args.mode+".csv")
    with path.open("w",newline="") as f:
        writer=csv.writer(f)
        writer.writerow(["x","response","reference","extra","effort","mode"])
        writer.writerows(rows)
    print("Parameters:",p, "\nData:",path, "\nFinal response:",rows[-1][1])
    if args.no_plot:
        return
    import matplotlib.pyplot as plt
    x,y,ref,extra,effort,mission=zip(*rows)
    has_secondary=args.mode!="kalman" and (any(v is not None for v in extra) or any(v is not None for v in effort))
    fig, axes=plt.subplots(2 if has_secondary else 1,1,figsize=(10,7 if has_secondary else 4),squeeze=False,sharex=True)
    ax=axes[0,0]
    ax.plot(x,y,label="Response",color="#007f78")
    ax.plot(x,ref,"--",label="Reference / truth",color="#b85d28")
    if args.mode=="kalman":
        ax.plot(x,extra,alpha=.45,label="Measurement")
    ax.set_ylabel("Magnitude (dB)" if args.mode=="bode" else "Angle (deg)" if args.mode=="attitude" else "Altitude (m)")
    if args.mode=="bode": ax.set_xscale("log")
    if has_secondary:
        secondary=axes[1,0]
        secondary.plot(x,extra if args.mode in ("bode","fault") else effort,color="#287bba")
        secondary.set_ylabel("Phase (deg)" if args.mode=="bode" else "Residual (m/s²)" if args.mode=="fault" else "Torque (N·m)" if args.mode=="attitude" else "Force (N)")
    axes[-1,0].set_xlabel("Frequency (rad/s)" if args.mode=="bode" else "Time (s)")
    for a in axes.flat: a.grid(alpha=.25)
    ax.legend()
    fig.suptitle("Project AERIS | "+args.mode.upper())
    fig.tight_layout()
    fig.savefig("aeris-"+args.mode+".png",dpi=150)
    plt.show()

if __name__=="__main__":
    main()
