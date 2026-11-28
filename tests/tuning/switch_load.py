#!/usr/bin/env python3
"""Load transfer around one planned contact switch, from a run_case.sh data.npz: the plan's fz / fx / my on
both feet, plan vs observed base vx / x / pitch / z / vz / pitch rate at -20 .. +150 ms, each foot's lead on the base at the switch, then
every policy in force from -100 to +80 ms (its solve time, the landing sole's observed height / descent and planned
height when it arrived, the landing / other foot fz it commanded when it arrived and when it was replaced, and the
contactSync events of its solve) and the solver's merit / constraint residuals at those solves.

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
    for name in ("vx", "x", "pitch", "z", "vz", "dpitch"):
        p, ob = S(f"plan_base/{name}"), S(f"obs_base/{name}")
        row = []
        for off in offs:
            i = min(max(int(np.searchsorted(t, T + off)), 0), len(t) - 1)
            row.append(f"{1000*off:+4.0f}ms {p[i]:+6.3f}/{ob[i]:+6.3f}")
        print(f"   base {name} plan/obs: " + ", ".join(row))
    bx = S("obs_base/x")
    print("   foot x - base x at the switch [cm]: " + ", ".join(f"{f} {100*(S(f'obs_foot/{f}/x')[k]-bx[k]):+5.1f}" for f in feet))
    # which policy was in force, and did contactSync move this touchdown (solver counters are cumulative)
    p0 = S("policy_t0")
    if p0 is not None:
        print(f"   policy in force at the switch solved at {p0[k]:.3f} s ({1000*(t[k]-p0[k]):.0f} ms old)")
    if "solver_names" in d.files and d["solver"].size:
        SN = [str(n) for n in d["solver_names"]]; SV = d["solver"]; st = SV[:, SN.index("t")]
        cols = [c for c in ("contact_sync/advanced", "contact_sync/held", "contact_sync/blocked", "contact_sync/descending") if c in SN]
        sel = np.flatnonzero((st >= T - 0.08) & (st <= T + 0.12))
        rows = []
        for j in sel:
            dif = {c: SV[j, SN.index(c)] - (SV[j - 1, SN.index(c)] if j > 0 else 0) for c in cols}
            flags = " ".join(f"{c.split('/')[1]}+{int(v)}" for c, v in dif.items() if v > 0)
            rows.append(f"{st[j]:.3f}" + (f"[{flags}]" if flags else ""))
        print(f"   solves around the switch (contactSync events in brackets): " + " ".join(rows))
    # The policies in force around the switch, one row each. The landing foot is the one the plan had unloaded
    # just before the switch. fz "arrive -> leave" is the same policy sampled when it came into force and at the
    # last tick before the next one replaced it: the in-plan ramp over the policy's first node or two.
    if p0 is None:
        continue
    fz = {f: S(f"plan_wrench/{f}/fz") for f in feet}
    land = min(feet, key=lambda f: fz[f][k - 1]); other = [f for f in feet if f != land][0]
    oz, ovz, pz = S(f"obs_foot/{land}/z"), S(f"obs_foot/{land}/vz"), S(f"plan_foot/{land}/z")
    win = np.flatnonzero((t >= T - 0.10) & (t <= T + 0.08))
    print(f"   policies in force -100..+80 ms (landing foot {land}; sole height is above the other sole):")
    print(f"      {'solved':>8} {'in force [ms]':>14} {'mode':>4} | sole z[mm] vz[cm/s] plan z[mm] at arrival | fz land arrive->leave | fz other | sum | solve")
    flags_at = {}
    if "solver_names" in d.files and d["solver"].size:
        for j in range(len(st)):
            dif = {c: SV[j, SN.index(c)] - (SV[j - 1, SN.index(c)] if j > 0 else 0) for c in cols}
            flags_at[j] = " ".join(f"{c.split('/')[1]}+{int(v)}" for c, v in dif.items() if v > 0)
    i = 0
    while i < len(win):
        a = win[i]; j = i
        while j + 1 < len(win) and p0[win[j + 1]] == p0[a]:
            j += 1
        b = win[j]
        oz_ref = S(f"obs_foot/{other}/z")[a]
        tag = ""
        if flags_at:
            m = int(np.argmin(np.abs(st - p0[a])))
            tag = (flags_at[m] or "-") if abs(st[m] - p0[a]) < 0.006 else "?"
        print(f"      {p0[a]:8.3f} {1000*(t[a]-T):+6.0f}..{1000*(t[b]-T):+5.0f} {int(mode[a]):>4} | "
              f"{1000*(oz[a]-oz_ref):+6.1f} {100*ovz[a]:+6.1f} {1000*(pz[a]-oz_ref):+6.1f}           | "
              f"{fz[land][a]:+5.0f} -> {fz[land][b]:+5.0f}      | {fz[other][a]:+5.0f} -> {fz[other][b]:+5.0f} | "
              f"{fz[land][a]+fz[other][a]:+4.0f} | {tag}")
        i = j + 1
    # What the solver reported for those solves: the merit and the constraint residuals of the accepted step (a
    # line search that took a short step leaves the warm start's violations in place), and the worst equality term.
    if "solver_names" in d.files and d["solver"].size:
        have = [c for c in ("merit", "cost", "dyn_sse", "eq_sse", "ineq_sse", "eq_sse_near") if c in SN]
        terms = [n for n in SN if n.startswith("eq_sse/")]
        print(f"   solver at those solves ({' '.join(have)} | worst eq_sse term):")
        for j in np.flatnonzero((st >= T - 0.10) & (st <= T + 0.08)):
            vals = " ".join(f"{SV[j, SN.index(c)]:9.3g}" for c in have)
            worst = ""
            if terms:
                tv = [(SV[j, SN.index(n)], n) for n in terms]
                v, n = max(tv)
                worst = f"{n[7:]} {v:.3g}"
            print(f"      {st[j]:8.3f} {vals} | {worst}" + (f"  [{flags_at[j]}]" if flags_at.get(j) else ""))
