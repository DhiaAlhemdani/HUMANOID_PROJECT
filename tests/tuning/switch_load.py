#!/usr/bin/env python3
"""Load transfer around one planned contact switch, from a run_case.sh data.npz: the plan's fz / fx / my on
both feet, plan vs observed base vx / x / pitch at -20 .. +150 ms, and each foot's lead on the base at the switch.

usage: switch_load.py <case_dir> <t_sim> [<t_sim> ...]      (times from fall_anatomy's "-- mode switches" block)
"""
import sys, numpy as np
case, times = sys.argv[1], [float(x) for x in sys.argv[2:]]
d = np.load(case.rstrip("/") + "/data.npz", allow_pickle=False)
TN = list(d["track_names"]); TR = d["track"]; col = {n: i for i, n in enumerate(TN)}
t = TR[:, col["t"]]; o = np.argsort(t); TR, t = TR[o], t[o]
feet = sorted({n.split("/")[1] for n in TN if n.startswith("obs_foot/")})
S = lambda n: TR[:, col[n]] if n in col else None
mode = S("plan_mode") if "plan_mode" in col else S("mode")
offs = (-0.02, 0.0, 0.02, 0.06, 0.10, 0.15)
for T in times:
    k = int(np.searchsorted(t, T))
    print(f"== {case.split('/')[-1]} @ {t[k]:.3f} s" + (f" mode {int(mode[k-1])}->{int(mode[k])}" if mode is not None else ""))
    for name in ("fz", "fx", "my"):
        row = []
        for off in offs:
            i = int(np.searchsorted(t, T + off)); i = min(max(i, 0), len(t) - 1)
            row.append(f"{1000*off:+4.0f}ms " + "/".join(f"{S(f'plan_wrench/{f}/{name}')[i]:+5.0f}" for f in feet))
        print(f"   plan {name} {'/'.join(feet)}: " + ", ".join(row))
    for name in ("vx", "x", "pitch"):
        p, ob = S(f"plan_base/{name}"), S(f"obs_base/{name}")
        row = []
        for off in offs:
            i = min(max(int(np.searchsorted(t, T + off)), 0), len(t) - 1)
            row.append(f"{1000*off:+4.0f}ms {p[i]:+6.3f}/{ob[i]:+6.3f}")
        print(f"   base {name} plan/obs: " + ", ".join(row))
    bx = S("obs_base/x")
    print("   foot x - base x at the switch [cm]: " + ", ".join(f"{f} {100*(S(f'obs_foot/{f}/x')[k]-bx[k]):+5.1f}" for f in feet))
