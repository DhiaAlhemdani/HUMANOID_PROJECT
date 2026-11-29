#!/usr/bin/env python3
"""The low tail of the plan's double-support total vertical force over a whole run.

usage: ds_load_tail.py <case_dir> [<case_dir> ...] [--floor 245] [--window 0.06]

A floor on the planned double-support Σ fz (run 30 B, removed after it failed the slope gate) only acts when a
plan tries to carry the body on less than `floor` N while both feet are down; a run where no plan tried shows
nothing at the switches (Σ ≥ 289 N at all six 0.8 → 0.5 touchdowns in a quiet run). This looks at every
double-support phase of a run instead (run 31 used it to dose the double-support vz cost): the commanded plan Σ fz (plan_wrench/*/fz, the policy in
force) in the first `window` s after each touchdown switch, its minimum per phase, and the run-wide
distribution of Σ over all double-support samples. A floor that is active truncates the low tail at
≈ floor + delta; a baseline run extends it to 170 N at its bad touchdowns.

Per case: number of double-support phases in the walking window, the share whose first-`window` minimum is
below `floor` / below 300 N, the five lowest phases (time, min Σ, the landing / other foot fz at that
minimum, TRUE pitch change over the following 100 ms when ground truth is there), and the run-wide
percentiles of Σ in double support.
"""
import argparse
import math
import os
import sys

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("cases", nargs="+")
ap.add_argument("--floor", type=float, default=245.0)
ap.add_argument("--window", type=float, default=0.06)
a = ap.parse_args()

STANCE = 3


def load(case):
    npz = case if case.endswith(".npz") else os.path.join(case, "data.npz")
    d = np.load(npz, allow_pickle=False)
    TN = list(d["track_names"]) if "track_names" in d.files else []
    TR = d["track"] if TN and d["track"].size else None
    if TR is None:
        sys.exit(f"{npz}: no tracking stream (run with diagnostics.trackingRate > 0)")
    col = {n: i for i, n in enumerate(TN)}
    t = TR[:, col["t"]]
    o = np.argsort(t)
    TR, t = TR[o], t[o]
    keep = np.concatenate([[True], np.diff(t) > 1e-6])
    TR, t = TR[keep], t[keep]
    S = lambda n: TR[:, col[n]] if n in col else None
    gt = d["gt"] if "gt" in d.files and d["gt"].size else None
    return t, S, TN, gt


for case in a.cases:
    if not os.path.exists(case if case.endswith(".npz") else os.path.join(case, "data.npz")):
        print(f"== {os.path.basename(case.rstrip('/'))}: no data.npz (case not run) - skipped")
        continue
    t, S, TN, gt = load(case)
    name = os.path.basename(case.rstrip("/"))
    feet = sorted({n.split("/")[1] for n in TN if n.startswith("plan_wrench/")})
    mode = S("plan_mode") if S("plan_mode") is not None else S("mode")
    if mode is None or len(feet) != 2:
        print(f"== {name}: no plan_mode / plan_wrench columns")
        continue
    fz = {f: S(f"plan_wrench/{f}/fz") for f in feet}
    total = fz[feet[0]] + fz[feet[1]]
    walking = np.flatnonzero(mode != STANCE)
    if walking.size == 0:
        print(f"== {name}: never left double support")
        continue
    w0, w1 = walking[0], walking[-1]
    ds = (mode == STANCE)
    ds[:w0] = False
    ds[w1 + 1:] = False
    # double-support phases: contiguous STANCE runs that start with a touchdown (previous mode single support)
    starts = np.flatnonzero(ds & ~np.concatenate([[False], ds[:-1]]))
    phases = []
    for s in starts:
        e = s
        while e + 1 < len(t) and ds[e + 1]:
            e += 1
        win = np.flatnonzero((t >= t[s]) & (t <= min(t[s] + a.window, t[e])))
        if win.size == 0:
            continue
        j = win[int(np.argmin(total[win]))]
        land = min(feet, key=lambda f: fz[f][max(s - 1, 0)])
        other = [f for f in feet if f != land][0]
        dpitch = float("nan")
        if gt is not None:
            p0 = np.interp(t[s], gt[:, 0], gt[:, 9])
            p1 = np.interp(t[s] + 0.10, gt[:, 0], gt[:, 9])
            dpitch = math.degrees(p1 - p0)
        phases.append((t[s], total[j], fz[land][j], fz[other][j], land, dpitch, t[e] - t[s]))
    if not phases:
        print(f"== {name}: no double-support phases in the walking window")
        continue
    mins = np.array([p[1] for p in phases])
    tot_ds = total[ds]
    print(f"== {name}: {len(phases)} double-support phases in {t[w0]:.1f}..{t[w1]:.1f} s; "
          f"first {1000*a.window:.0f} ms minimum of plan Σfz: < {a.floor:.0f} N in {int((mins < a.floor).sum())}, "
          f"< 300 N in {int((mins < 300).sum())}, median {np.median(mins):.0f} N, lowest {mins.min():.0f} N")
    print(f"   all double-support samples ({tot_ds.size}): p1 {np.percentile(tot_ds, 1):.0f}  p5 {np.percentile(tot_ds, 5):.0f}  "
          f"p50 {np.percentile(tot_ds, 50):.0f}  min {tot_ds.min():.0f} N; share < {a.floor:.0f} N {100*np.mean(tot_ds < a.floor):.1f} %")
    print(f"   lowest phases (touchdown t | min Σ in first {1000*a.window:.0f} ms | landing / other fz there | landing foot | "
          f"TRUE pitch change over +100 ms | phase length):")
    for p in sorted(phases, key=lambda p: p[1])[:5]:
        print(f"     {p[0]:8.3f} | {p[1]:4.0f} N | {p[2]:4.0f} / {p[3]:4.0f} | {p[4]} | "
              + (f"{p[5]:+5.1f} deg" if np.isfinite(p[5]) else "    -   ") + f" | {1000*p[6]:4.0f} ms")
