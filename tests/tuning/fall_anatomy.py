#!/usr/bin/env python3
"""Anatomy of a fall (or of any window) from a run_case.sh data.npz: what went wrong first.

usage: fall_anatomy.py <case_dir | data.npz> [--at T_SIM | --segment 'hold vx +0.0' | --peak pitch] [--before 2.5] [--after 0.3] [--step 0.05]
                       [--model description/mujoco/robots/g1/g1_29dof.xml] [--config <controllers.yaml>]

Prints, for the window before the fall (data.npz `fell`, or --at):
  1. first-anomaly table: the sim time at which each signal first leaves its band
     (base pitch / roll 10 deg, base height error 5 cm, foot height error 3 cm, estimator error vs ground
     truth, joint tracking error 0.3 rad, torque beyond 90 % of the MJCF actuator range);
  2. a timeline at --step resolution: plan mode, base pitch / roll / z (obs - plan), per-foot
     obs z and contact, the three largest |meas_tau| joints and the three largest tracking errors;
  3. peak torque per joint over the window against its limit;
  3b. terrain at every touchdown (the kink read, run 31): the plane the foot references follow
     (terrain/slope, the rise along the heading), the planned next-touchdown height, the landing
     sole's obs - plan height at the switch and 50 ms after, and - with `mujoco` and ground truth -
     the sole's toe-up angle in the world (meas_q under the TRUE base attitude) at -50 / 0 / +50 ms
     against the plane's angle: a sole pitched for the ramp that lands on the flat tier (or a flat
     sole on the ramp) rests on its heel or toe edge by (sole length) x sin(mismatch);
  4. optional: the arm-vs-body sphere clearance per sample from the controller config
     (constraints.armSelfCollision spheres) if `mujoco` is importable and a model is given — the
     minimum over the window and the time it is reached (a clearance inside minimumDistance + delta
     means the polynomial penalty is active).
Reads only the tracking stream (500 Hz) and the MJCF; works on any case, falls or not.
"""
from __future__ import annotations

import argparse
import math
import os
import re
import sys
import xml.etree.ElementTree as ET

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("path")
ap.add_argument("--at", type=float, default=None, help="centre of the window [sim s]; default: the recorded fall")
ap.add_argument("--segment", default=None,
                help="instead of --at: analyse the last suite.json segment whose label contains this text (e.g. 'hold vx +0.0')")
ap.add_argument("--peak", choices=["pitch", "roll"], default=None,
                help="instead of --at: centre on the largest TRUE |pitch| or |roll| of the run (ground truth; the estimate "
                     "when there is none) - finds a recovered stumble without knowing its time")
ap.add_argument("--before", type=float, default=2.5)
ap.add_argument("--after", type=float, default=0.3)
ap.add_argument("--step", type=float, default=0.05)
ap.add_argument("--model", default=None, help="MJCF for torque limits and the sphere clearance")
ap.add_argument("--config", default=None, help="controllers yaml (armSelfCollision spheres); default: <case>/config.yaml")
a = ap.parse_args()

P = a.path
case_dir = P if os.path.isdir(P) else os.path.dirname(P)
npz = os.path.join(P, "data.npz") if os.path.isdir(P) else P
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


def tc(name):
    return TR[:, col[name]] if name in col else None


fell = float(d["fell"]) if "fell" in d.files and np.isfinite(float(d["fell"])) else None
gt = d["gt"] if "gt" in d.files else None
seg = None
if a.segment is not None:
    import json
    sj = os.path.join(case_dir, "suite.json")
    if not os.path.exists(sj):
        sys.exit(f"--segment needs {sj} (score_suite.py output)")
    hits = [x for x in json.load(open(sj))["segments"] if a.segment in x["label"]]
    if not hits:
        sys.exit(f"no segment label contains {a.segment!r}")
    seg = hits[-1]
if seg is not None:
    T = seg["t1"]
    a.before, a.after = seg["t1"] - seg["t0"] + 0.5, 0.0
elif a.at is not None:
    T = a.at
elif a.peak is not None:
    gcol = 9 if a.peak == "pitch" else 8
    if gt is not None and gt.size:
        k = int(np.nanargmax(np.abs(gt[:, gcol])))
        T = float(gt[k, 0])
        print(f"-- peak TRUE |{a.peak}| {math.degrees(abs(gt[k, gcol])):.1f} deg at {T:.3f} s sim")
    else:
        est = tc(f"obs_base/{a.peak}")
        if est is None:
            sys.exit("--peak needs ground truth or the obs_base tracking signal")
        k = int(np.nanargmax(np.abs(est)))
        T = float(t[k])
        print(f"-- peak estimated |{a.peak}| {math.degrees(abs(est[k])):.1f} deg at {T:.3f} s sim")
elif fell is not None:
    # `fell` is on the probe wall clock; gt maps wall -> sim
    T = float(np.interp(fell, gt[:, 1], gt[:, 0])) if gt is not None else fell
else:
    T = float(t[-1])
w = (t >= T - a.before) & (t <= T + a.after)
if w.sum() < 10:
    sys.exit(f"window [{T - a.before:.2f}, {T + a.after:.2f}] has {w.sum()} samples (t in [{t[0]:.2f}, {t[-1]:.2f}])")
tw = t[w]
print(f"== {os.path.basename(case_dir.rstrip('/'))}: window {tw[0]:.2f} .. {tw[-1]:.2f} s sim"
      + (f" (fell at {T:.2f} s sim)" if fell is not None and a.at is None and seg is None else "")
      + (f" (segment: {seg['label']})" if seg is not None else ""))

joints = [n.split("/", 1)[1] for n in TN if n.startswith("meas_tau/")]
feet = sorted({n.split("/")[1] for n in TN if n.startswith("obs_foot/")})
MODE = {0: "FLY", 1: "RF", 2: "LF", 3: "STANCE"}  # LF = left foot in contact (right swings), RF = right in contact
SWINGING = {1: "l", 2: "r"}                        # mode -> side of the swinging foot

# ---- torque limits from the MJCF ------------------------------------------------------------------
limits = {}
model_path = a.model
if model_path is None:
    here = os.path.dirname(os.path.abspath(__file__))
    cand = os.path.join(here, "..", "..", "description", "mujoco", "robots", "g1", "g1_29dof.xml")
    model_path = cand if os.path.exists(cand) else None
if model_path and os.path.exists(model_path):
    try:
        root = ET.parse(model_path).getroot()
        defaults = {}
        for cls in root.iter("default"):
            m = cls.find("motor")
            if m is not None and cls.get("class"):
                defaults[cls.get("class")] = m.get("ctrlrange") or m.get("forcerange")
        for m in root.iter("motor"):
            rng = m.get("ctrlrange") or m.get("forcerange") or defaults.get(m.get("class"), None)
            j = m.get("joint")
            if rng and j:
                lo, hi = (float(x) for x in rng.split())
                limits[j] = max(abs(lo), abs(hi))
        for jn in root.iter("joint"):  # Unitree MJCFs put the limit on the joint
            rng, j = jn.get("actuatorfrcrange"), jn.get("name")
            if rng and j and j not in limits:
                lo, hi = (float(x) for x in rng.split())
                limits[j] = max(abs(lo), abs(hi))
    except Exception as e:  # noqa: BLE001
        print(f"(torque limits: could not parse {model_path}: {e})")

# ---- signals ----------------------------------------------------------------------------------------
def sig(name):
    x = tc(name)
    return x[w] if x is not None else None


pitch, roll = sig("obs_base/pitch"), sig("obs_base/roll")
zo, zp = sig("obs_base/z"), sig("plan_base/z")
xo, xp, pp = sig("obs_base/x"), sig("plan_base/x"), sig("plan_base/pitch")
# Base ahead of the feet's midpoint along the heading [m] (+ = body in front of the feet in body terms).
base_ahead = None
if xo is not None and sig("obs_base/y") is not None and sig("obs_base/yaw") is not None and feet and \
        all(sig(f"obs_foot/{f}/x") is not None for f in feet):
    yaw_ = sig("obs_base/yaw")
    mx = np.mean([sig(f"obs_foot/{f}/x") for f in feet], axis=0)
    my = np.mean([sig(f"obs_foot/{f}/y") for f in feet], axis=0)
    base_ahead = (xo - mx) * np.cos(yaw_) + (sig("obs_base/y") - my) * np.sin(yaw_)
# Planned centre of pressure along the sole from the planned wrench (-my / fz, the moment about the
# contact frame's origin); nan while the foot carries < 20 N.
cop = {}
for f in feet:
    fz_, my_ = sig(f"plan_wrench/{f}/fz"), sig(f"plan_wrench/{f}/my")
    cop[f] = np.where(np.abs(fz_) > 20.0, -my_ / np.where(np.abs(fz_) > 20.0, fz_, 1.0), np.nan) if fz_ is not None and my_ is not None else None
mode = sig("plan_mode")
if mode is not None:
    mode = np.where(np.isfinite(mode), mode, -1.0)  # NaN before the first policy / after a fall
foot_z = {f: (sig(f"obs_foot/{f}/z"), sig(f"plan_foot/{f}/z")) for f in feet}
foot_v = {f: np.hypot(sig(f"obs_foot/{f}/vx"), sig(f"obs_foot/{f}/vy")) if sig(f"obs_foot/{f}/vx") is not None else None for f in feet}
def side(name):
    n = name.lower()
    return "l" if ("left" in n or "_l_" in n or n.endswith("_l") or n.startswith("l_")) else "r"


contact = {}
for f in feet:
    cands = [n for n in TN if n.startswith("meas_contact/") and n.endswith("/contact") and side(n.split("/")[1]) == side(f)]
    contact[f] = sig(cands[0]) if cands else None
tau = {j: sig(f"meas_tau/{j}") for j in joints}
err = {j: (sig(f"meas_q/{j}") - sig(f"cmd_q/{j}")) for j in joints if sig(f"cmd_q/{j}") is not None and sig(f"meas_q/{j}") is not None}

# ground truth (100 Hz: t_sim, t_wall, x, y, z, vx, vy, vz, roll, pitch, yaw) interpolated onto the window
gtw = None
if gt is not None and gt.shape[1] >= 10:
    g = gt[np.argsort(gt[:, 0])]
    g = g[np.concatenate([[True], np.diff(g[:, 0]) > 1e-6])]
    gtw = {k: np.interp(tw, g[:, 0], g[:, c]) for k, c in (("z", 4), ("vz", 7), ("roll", 8), ("pitch", 9))}

# ---- 1. first anomaly -------------------------------------------------------------------------------
def first(cond, label, detail=""):
    idx = np.flatnonzero(cond)
    return (tw[idx[0]], label, detail) if idx.size else None


events = []
if pitch is not None:
    events.append(first(np.abs(pitch) > math.radians(10), "base pitch > 10 deg", f"peak {math.degrees(np.nanmax(np.abs(pitch))):.1f}"))
if roll is not None:
    events.append(first(np.abs(roll) > math.radians(10), "base roll > 10 deg", f"peak {math.degrees(np.nanmax(np.abs(roll))):.1f}"))
if zo is not None and zp is not None:
    events.append(first(np.abs(zo - zp) > 0.05, "base height error > 5 cm", f"peak {100 * np.nanmax(np.abs(zo - zp)):.1f} cm"))
for f in feet:
    zz, zpp = foot_z[f]
    if zz is not None and zpp is not None:
        events.append(first(np.abs(zz - zpp) > 0.03, f"{f} height error > 3 cm", f"peak {100 * np.nanmax(np.abs(zz - zpp)):.1f} cm"))
    # no stance-slip check: obs_foot velocities are not world-frame (a stance foot reads ~ -vx), so a
    # threshold on them only measures the walking speed
for j, e in err.items():
    ev = first(np.abs(e) > 0.3, f"tracking error > 0.3 rad: {j}", f"peak {np.nanmax(np.abs(e)):.2f} rad")
    if ev:
        events.append(ev)
for j, x in tau.items():
    if x is not None and j in limits:
        ev = first(np.abs(x) > 0.9 * limits[j], f"torque > 90 % of limit: {j}", f"peak {np.nanmax(np.abs(x)):.0f} / {limits[j]:.0f} Nm")
        if ev:
            events.append(ev)
if gtw is not None:
    events.append(first(np.abs(gtw["pitch"]) > math.radians(10), "TRUE base pitch > 10 deg (gt)", f"peak {math.degrees(np.nanmax(np.abs(gtw['pitch']))):.1f}"))
    if pitch is not None:
        events.append(first(np.abs(pitch - gtw["pitch"]) > math.radians(3), "estimator pitch error > 3 deg", f"peak {math.degrees(np.nanmax(np.abs(pitch - gtw['pitch']))):.1f}"))
    if roll is not None:
        events.append(first(np.abs(roll - gtw["roll"]) > math.radians(3), "estimator roll error > 3 deg", f"peak {math.degrees(np.nanmax(np.abs(roll - gtw['roll']))):.1f}"))
    height_note = None
    if zo is not None:
        # The estimator's z is in the plan frame (the ground height under the feet is subtracted, see
        # adaptToCurrentGroundHeight); the ground truth is world z. On the flat the two agree, on terrain they
        # differ by the tier height (a 52 cm "error" on the 5 deg course's plateau is the plateau) - there the
        # band says nothing about the estimator, so it is reported as the offset it is and not as an anomaly.
        off = zo - gtw["z"]
        fin = off[np.isfinite(off)]
        if fin.size and (abs(np.median(fin)) > 0.02 or np.ptp(fin) > 0.10):  # a tier, not a drift
            height_note = f"estimator height vs world z: plan-frame offset median {100 * np.median(fin):+.1f} cm, range {100 * np.ptp(fin):.1f} cm (terrain; band not applied)"
        else:
            events.append(first(np.abs(off) > 0.02, "estimator height error > 2 cm", f"peak {100 * np.nanmax(np.abs(off)):.1f} cm"))
events = sorted(e for e in events if e)
print("\n-- first anomalies (sim s | signal | peak in window)")
if gtw is not None and zo is not None and height_note:
    print(f"  note: {height_note}")
if not events:
    print("  none of the bands was left in this window")
for tt, label, detail in events[:14]:
    print(f"  {tt:8.2f} | {label:<46} | {detail}")

# ---- 2. timeline --------------------------------------------------------------------------------------
search, calpha = sig("wbc/search"), sig("wbc/contact_alpha")
print(f"\n-- timeline (every {a.step:.2f} s): t | mode | wbc search (L/R) fade alpha | est pitch roll [deg] | TRUE pitch roll [deg] | plan pitch [deg] | x, z obs-plan [cm] | "
      f"planned cop_x per foot [cm] (-my/fz) | base ahead of feet [cm] | feet z [cm] (c=contact) | top |tau| [Nm] | top |q err| [rad]")
times = np.arange(tw[0], tw[-1] + 1e-9, a.step)
for tq in times:
    i = int(np.argmin(np.abs(tw - tq)))
    parts = [f"{tw[i]:7.2f}", MODE.get(int(mode[i]), "?") if mode is not None else "?"]
    if search is not None:
        sv = search[i] if np.isfinite(search[i]) else -1
        parts.append(f"{'LR'[int(sv) - 1] if sv in (1, 2) else ('LR' if sv == 3 else '-'):>2} "
                     f"{calpha[i]:4.2f}" if calpha is not None and np.isfinite(calpha[i]) else f"{'-':>2}   - ")
    parts.append(f"{math.degrees(pitch[i]):6.1f} {math.degrees(roll[i]):6.1f}" if pitch is not None and roll is not None else "   -   -")
    parts.append(f"{math.degrees(gtw['pitch'][i]):6.1f} {math.degrees(gtw['roll'][i]):6.1f}" if gtw is not None else "   -   -")
    parts.append(f"{math.degrees(pp[i]):6.1f}" if pp is not None else "   -")
    parts.append((f"{100 * (xo[i] - xp[i]):6.1f}" if xo is not None and xp is not None else "   -") +
                 (f"{100 * (zo[i] - zp[i]):6.1f}" if zo is not None and zp is not None else "   -"))
    parts.append(" ".join(f"{100 * cop[f][i]:5.1f}" if cop[f] is not None and np.isfinite(cop[f][i]) else "   - " for f in feet))
    parts.append(f"{100 * base_ahead[i]:5.1f}" if base_ahead is not None and np.isfinite(base_ahead[i]) else "   - ")
    fz = []
    for f in feet:
        zz = foot_z[f][0]
        c = contact[f]
        fz.append(f"{100 * zz[i]:5.1f}{'c' if c is not None and c[i] > 0.5 else ' '}" if zz is not None else "  -  ")
    parts.append(" ".join(fz))
    top_tau = sorted(((abs(x[i]), j) for j, x in tau.items() if x is not None), reverse=True)[:3]
    parts.append(" ".join(f"{j.replace('_joint', '')[:14]}={v:4.0f}" for v, j in top_tau))
    top_err = sorted(((abs(e[i]), j) for j, e in err.items()), reverse=True)[:3]
    parts.append(" ".join(f"{j.replace('_joint', '')[:14]}={v:4.2f}" for v, j in top_err))
    print(" | ".join(parts))

# ---- 2a. touchdown searches in the window (run 29: wbc/search 1 = left, 2 = right) ---------------------
if search is not None and np.isfinite(search).any():
    on = np.nan_to_num(search) > 0
    edges = np.flatnonzero(np.diff(on.astype(int)))
    starts = edges[on[edges + 1]] + 1
    ends = edges[~on[edges + 1]] + 1
    if on[0]:
        starts = np.concatenate([[0], starts])
    if on[-1]:
        ends = np.concatenate([ends, [len(on) - 1]])
    print(f"\n-- touchdown searches in the window: {len(starts)} (start -> end, duration, foot, plan mode at the end, "
          f"TRUE pitch at start/end | the searching foot: obs z - plan z [cm] and obs vz [m/s] at start -> end | "
          f"base vz at the end: estimated / TRUE [m/s] - a foot the search drives 'down' for long with the base vz "
          f"estimate off is on the ground with the kinematics lying, not in the air)")
    g_vz = gtw["vz"] if gtw is not None else None
    for s0, s1 in zip(starts, ends):
        foot = "L" if search[s0] == 1 else "R"
        m_end = MODE.get(int(mode[min(s1 + 1, len(mode) - 1)]), "?") if mode is not None else "?"
        pitches = (f"{math.degrees(gtw['pitch'][s0]):5.1f} -> {math.degrees(gtw['pitch'][s1]):5.1f}" if gtw is not None else "-")
        fz_txt = "-"
        names = [f for f in feet if side(f) == foot.lower()]
        if names:
            zz, zp = foot_z[names[0]]
            vz = sig(f"obs_foot/{names[0]}/vz")
            if zz is not None and zp is not None:
                fz_txt = f"dz {100 * (zz[s0] - zp[s0]):5.1f} -> {100 * (zz[s1] - zp[s1]):5.1f}"
            if vz is not None:
                fz_txt += f"  vz {vz[s0]:5.2f} -> {vz[s1]:5.2f}"
        bvz = sig("obs_base/vz")
        b_txt = (f"{bvz[s1]:5.2f}" if bvz is not None else "  -  ") + " / " + (f"{g_vz[s1]:5.2f}" if g_vz is not None else "  -  ")
        print(f"  {tw[s0]:8.3f} -> {tw[s1]:8.3f}  {1000 * (tw[s1] - tw[s0]):5.0f} ms  {foot}  then {m_end:<6}  pitch {pitches} | "
              f"{fz_txt} | base vz {b_txt}")

# ---- 2b. reference and policy continuity ------------------------------------------------------------
# A fall that starts as a 10 deg pitch step within 50-100 ms is either an impact or a reference jump the
# whole-body controller tracked; the two look the same in the base signals and different here.
print("\n-- reference continuity: largest |delta cmd_q| between consecutive 2 ms samples (rad) and when")
dt_med = float(np.median(np.diff(tw)))
jumps = []
for j in joints:
    c = sig(f"cmd_q/{j}")
    if c is None:
        continue
    dq = np.abs(np.diff(c))
    k = int(np.argmax(dq))
    jumps.append((dq[k], tw[k + 1], j))
for v, tt, j in sorted(jumps, reverse=True)[:6]:
    print(f"  {j:<28} {v:6.3f} rad/sample ({v / dt_med:6.1f} rad/s) at {tt:.3f}")
pv, pt0 = sig("policy_valid"), sig("policy_t0")
if pt0 is not None:
    starts = np.flatnonzero(np.diff(pt0) > 1e-9) + 1
    if starts.size > 1:
        gaps = np.diff(tw[starts])
        k = int(np.argmax(gaps))
        print(f"  policies: {starts.size} new policies, median interval {1000 * np.median(gaps):.0f} ms, "
              f"longest {1000 * gaps[k]:.0f} ms ending at {tw[starts[k + 1]]:.3f}")
    if pv is not None and (pv < 0.5).any():
        print(f"  policy_valid == 0 for {100 * np.mean(pv < 0.5):.0f} % of the window, first at {tw[np.flatnonzero(pv < 0.5)[0]]:.3f}")
pbp = sig("plan_base/pitch")
if pbp is not None and pitch is not None:
    gap = np.abs(pbp - pitch)
    if np.isfinite(gap).any():  # the plan is nan after a fall (policy invalid): ignore those samples
        k = int(np.nanargmax(gap))
        print(f"  plan_base/pitch: range {math.degrees(np.nanmin(pbp)):.1f} .. {math.degrees(np.nanmax(pbp)):.1f} deg; "
              f"largest obs-plan gap {math.degrees(gap[k]):.1f} deg at {tw[k]:.3f}")

if gtw is not None and pitch is not None:
    e_p, e_r = np.abs(pitch - gtw["pitch"]), np.abs(roll - gtw["roll"]) if roll is not None else None
    kp = int(np.argmax(e_p))
    msg = f"  estimator vs ground truth: pitch error max {math.degrees(e_p[kp]):.1f} deg at {tw[kp]:.3f}"
    if e_r is not None:
        kr = int(np.argmax(e_r))
        msg += f", roll {math.degrees(e_r[kr]):.1f} deg at {tw[kr]:.3f}"
    if zo is not None:
        e_z = np.abs(zo - gtw["z"]); kz = int(np.argmax(e_z))
        msg += f", height {100 * e_z[kz]:.1f} cm at {tw[kz]:.3f}"
    print(msg)
    dp = np.gradient(gtw["pitch"], tw)
    kd = int(np.argmax(np.abs(dp)))
    print(f"  TRUE pitch rate max {math.degrees(dp[kd]):.0f} deg/s at {tw[kd]:.3f}")

# mode switches: how the landing foot arrived
if mode is not None:
    print("\n-- mode switches: landing foot height / vertical speed 50 ms before the switch, planned fz 20 ms after")
    sw = np.flatnonzero(np.diff(mode) != 0) + 1
    for k in sw:
        m0, m1 = int(mode[k - 1]), int(mode[k])
        landing = None
        if m0 in (1, 2) and m1 == 3:
            landing = [f for f in feet if side(f) == SWINGING[m0]]
        label = f"{tw[k]:7.2f}  {MODE.get(m0, '?'):>6} -> {MODE.get(m1, '?'):<6}"
        if landing:
            f = landing[0]
            zz, vz = foot_z[f][0], sig(f"obs_foot/{f}/vz")
            kb = max(0, k - int(round(0.05 / dt_med)))
            ka = min(len(tw) - 1, k + int(round(0.02 / dt_med)))
            fz = sig(f"plan_wrench/{f}/fz")
            label += (f"  {f}: z {100 * zz[kb]:5.1f} cm, vz {vz[kb]:+5.2f} m/s at -50 ms; z {100 * zz[k]:5.1f} cm at switch"
                      if zz is not None and vz is not None else "")
            label += f"; plan fz {fz[ka]:5.0f} N at +20 ms" if fz is not None else ""
        if pitch is not None:
            ka = min(len(tw) - 1, k + int(round(0.1 / dt_med)))
            label += f"; est pitch {math.degrees(pitch[k]):5.1f} -> {math.degrees(pitch[ka]):5.1f} deg over +100 ms"
            if gtw is not None:
                label += f" (true {math.degrees(gtw['pitch'][k]):5.1f} -> {math.degrees(gtw['pitch'][ka]):5.1f})"
        print("  " + label)
        # load transfer: the plan's fz on the landing foot and on the other foot through the double support, the
        # landing foot's lead on the base and the base speed, plan vs observed (a front foot the plan loads late
        # at 0.8 m/s leaves the CoP on the rear foot behind the body - the deceleration fall signature)
        if landing and sig(f"plan_wrench/{landing[0]}/fz") is not None:
            f = landing[0]
            other = [g for g in feet if g != f]
            fz_f = sig(f"plan_wrench/{f}/fz")
            fz_o = sig(f"plan_wrench/{other[0]}/fz") if other else None
            offs = (-0.02, 0.0, 0.02, 0.06, 0.10, 0.15)
            def at(x, o):
                i = min(len(tw) - 1, max(0, k + int(round(o / dt_med))))
                return x[i]
            cells = [f"{1000 * o:+4.0f} ms {at(fz_f, o):4.0f}" + (f"/{at(fz_o, o):4.0f}" if fz_o is not None else "") for o in offs]
            fx, bx = sig(f"obs_foot/{f}/x"), sig("obs_base/x")
            pvx, ovx = sig("plan_base/vx"), sig("obs_base/vx")
            extra = ""
            if fx is not None and bx is not None:
                extra += f"; foot ahead of base {100 * (fx[k] - bx[k]):+5.1f} cm"
            if pvx is not None and ovx is not None:
                extra += f"; base vx plan {pvx[k]:+5.2f} obs {ovx[k]:+5.2f} m/s"
            print(f"           plan fz landing/other [N]: " + ", ".join(cells) + extra)
            fx_f, fx_o = sig(f"plan_wrench/{f}/fx"), (sig(f"plan_wrench/{other[0]}/fx") if other else None)
            if fx_f is not None:
                cells = [f"{1000 * o:+4.0f} ms {at(fx_f, o):+4.0f}" + (f"/{at(fx_o, o):+4.0f}" if fx_o is not None else "") for o in offs]
                print(f"           plan fx landing/other [N] (negative = braking): " + ", ".join(cells))

# ---- 3b. terrain at the touchdowns ----------------------------------------------------------------------
# The kink read (run 31): what plane the foot references followed, where the next touchdown was planned, and
# how the landing sole actually met the ground. The sole angle needs FK: the MJCF, meas_q and the TRUE base
# attitude (the estimator's is within 0.5 deg of it in every case so far, but the truth is what the sole met).
def sole_angle_fn():
    """Returns f(sample index, foot name) -> toe-up angle of that sole in the world [rad], or None."""
    try:
        import mujoco
    except Exception:  # noqa: BLE001
        return None
    if not (model_path and os.path.exists(model_path)) or gt is None or gt.shape[1] < 11:
        return None
    try:
        m = mujoco.MjModel.from_xml_path(model_path)
    except Exception:  # noqa: BLE001
        return None
    dd = mujoco.MjData(m)
    if m.njnt == 0 or m.jnt_type[0] != mujoco.mjtJoint.mjJNT_FREE:
        return None
    qcols = {j: col[f"meas_q/{j}"] for j in joints if f"meas_q/{j}" in col}
    jadr = {j: m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)] for j in qcols
            if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j) >= 0}
    bodies = {}
    for f in feet:
        hit = [b for b in range(m.nbody) if "ankle_roll" in (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or "")
               and side(mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b)) == side(f)]
        if hit:
            bodies[f] = hit[0]
    if not bodies:
        return None
    g = gt[np.argsort(gt[:, 0])]
    g = g[np.concatenate([[True], np.diff(g[:, 0]) > 1e-6])]

    def euler_to_quat(yaw, pitch, roll):  # ZYX -> (w, x, y, z)
        cy, sy, cp, sp, cr, sr = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2), math.cos(roll / 2), math.sin(roll / 2)
        return np.array([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy])

    def angle(i, f):
        if f not in bodies:
            return float("nan")
        mujoco.mj_resetData(m, dd)
        ti = t[i]
        rpy = [float(np.interp(ti, g[:, 0], g[:, c])) for c in (8, 9, 10)]
        dd.qpos[3:7] = euler_to_quat(rpy[2], rpy[1], rpy[0])
        for j, adr in jadr.items():
            dd.qpos[adr] = TR[i, qcols[j]]
        mujoco.mj_kinematics(m, dd)
        R = dd.xmat[bodies[f]].reshape(3, 3)
        return math.asin(max(-1.0, min(1.0, R[2, 0])))  # z-component of the sole's forward axis: + = toe up

    return angle


# The terrain telemetry is in the solver stream (one row per solve), not the tracking stream: hold each
# solve's value until the next one and sample that onto the window.
S = d["solver"] if "solver" in d.files and d["solver"].size and "solver_names" in d.files else None
scol = {n: i for i, n in enumerate(d["solver_names"])} if S is not None else {}


def ssig(name):
    if S is None or name not in scol or "t" not in scol:
        return None
    st = S[:, scol["t"]]
    o = np.argsort(st)
    st, x = st[o], S[o, scol[name]]
    idx = np.searchsorted(st, tw, side="right") - 1
    out = np.full(tw.shape, np.nan)
    ok = idx >= 0
    out[ok] = x[idx[ok]]
    return out


terrain_slope, terrain_next, terrain_cap = ssig("terrain/slope"), ssig("terrain/next_touchdown"), ssig("terrain/cap")
if mode is not None and (terrain_slope is not None or feet):
    sole = sole_angle_fn()
    print("\n-- terrain at the touchdowns: plane the foot references follow (angle along the heading, + = rising ahead; 'none' = the feet"
          " do not agree on one) | planned next touchdown height 50 ms before the switch | landing sole obs - plan z at the switch / +50 ms [cm]"
          + (" | sole toe-up angle in the world at -50 / 0 / +50 / +100 ms [deg], landing foot then stance foot"
             if sole else " (sole angle: needs mujoco, the MJCF and ground truth)")
          + ("" if S is not None else "  [no solver stream in this npz: plane / next td unavailable]"))
    sw = np.flatnonzero(np.diff(mode) != 0) + 1
    widx = np.flatnonzero(w)
    for k in sw:
        m0, m1 = int(mode[k - 1]), int(mode[k])
        if not (m0 in (1, 2) and m1 == 3):
            continue
        landing = [f for f in feet if side(f) == SWINGING[m0]]
        if not landing:
            continue
        f = landing[0]
        kb = max(0, k - int(round(0.05 / dt_med)))
        ka = min(len(tw) - 1, k + int(round(0.05 / dt_med)))
        kc = min(len(tw) - 1, k + int(round(0.10 / dt_med)))
        line = f"  {tw[k]:7.2f}  {f}:"
        plane_ok = terrain_slope is not None and np.isfinite(terrain_slope[kb])
        if plane_ok and abs(terrain_slope[kb]) >= 0.01:
            line += f" plane {math.degrees(math.atan(terrain_slope[kb])):+5.1f} deg"
        elif plane_ok:
            line += " plane   none  "
        else:
            line += " plane     n/a "
        if terrain_cap is not None and np.isfinite(terrain_cap[kb]):
            line += f" (cap {terrain_cap[kb]:.2f})" if terrain_cap[kb] > 0 else " (cap none)"
        if terrain_next is not None:
            line += f" | next td {100 * terrain_next[kb]:+5.1f} cm" if np.isfinite(terrain_next[kb]) else " | next td  flat "
        zz, zpf = foot_z[f]
        if zz is not None and zpf is not None:
            line += f" | obs-plan z {100 * (zz[k] - zpf[k]):+5.1f} / {100 * (zz[ka] - zpf[ka]):+5.1f} cm"
        if sole:
            angs = [sole(widx[i], f) for i in (kb, k, ka, kc)]
            line += " | sole " + " / ".join(f"{math.degrees(x):+5.1f}" for x in angs)
            other = [g for g in feet if g != f]
            if other:
                line += " ; stance " + " / ".join(f"{math.degrees(sole(widx[i], other[0])):+5.1f}" for i in (kb, k, ka, kc))
            ref = math.atan(terrain_slope[kb]) if plane_ok and abs(terrain_slope[kb]) >= 0.01 else 0.0
            mis = angs[1] - ref
            line += f"  (landing sole vs plane {math.degrees(mis):+4.1f} deg: edge gap ~{1000 * 0.2 * abs(math.sin(mis)):3.0f} mm over a 20 cm sole)"
        print(line)

# ---- 3. torque peaks ------------------------------------------------------------------------------------
print("\n-- peak |meas_tau| per joint in the window (limit from the MJCF if known)")
rows = sorted(((np.nanmax(np.abs(x)), j) for j, x in tau.items() if x is not None), reverse=True)
for v, j in rows:
    lim = limits.get(j)
    print(f"  {j:<28} {v:6.1f}" + (f"  / {lim:5.0f} ({100 * v / lim:3.0f} %)" if lim else ""))

# ---- 4. arm-body clearance (optional) -------------------------------------------------------------------
cfg_path = a.config or os.path.join(case_dir, "config.yaml")
try:
    import mujoco  # noqa: F401
    import yaml

    if not (model_path and os.path.exists(model_path) and os.path.exists(cfg_path)):
        raise RuntimeError("model or config missing")
    cfg = yaml.safe_load(open(cfg_path))
    ros = cfg["humanoid_whole_body_inverse_dynamics_mpc_controller"]["ros__parameters"]
    asc = ros["ocs2"]["constraints"]["armSelfCollision"]
    arms = {n: asc["arms"][n] for n in asc["arms"]["names"]}
    bodies = {n: asc["bodies"][n] for n in asc["bodies"]["names"]}
    m = mujoco.MjModel.from_xml_path(model_path)
    dd = mujoco.MjData(m)
    alias = {"left_rubber_hand": "left_wrist_yaw_link", "right_rubber_hand": "right_wrist_yaw_link"}
    body_ok = lambda name: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, alias.get(name, name)) >= 0
    arms = {n: s for n, s in arms.items() if body_ok(s["linkName"])}
    bodies = {n: s for n, s in bodies.items() if body_ok(s["linkName"])}
    qcols = {j: col[f"meas_q/{j}"] for j in joints if f"meas_q/{j}" in col}
    jadr = {j: m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)] for j in qcols
            if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j) >= 0}

    def pos(link, c):
        b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, alias.get(link, link))
        return dd.xpos[b] + dd.xmat[b].reshape(3, 3) @ np.asarray(c, float)

    thr = float(asc.get("minimumDistance", 0.0)) + float(asc.get("delta", 0.0))
    idx = np.flatnonzero(w)[:: max(1, int(round(a.step / 2 / np.median(np.diff(t)))))]
    best = (9.0, None, None)
    inside = 0
    for i in idx:
        mujoco.mj_resetData(m, dd)
        for j, adr in jadr.items():
            dd.qpos[adr] = TR[i, qcols[j]]
        mujoco.mj_kinematics(m, dd)
        dmin, pair = 9.0, None
        for an, s in arms.items():
            pa = pos(s["linkName"], s["center"])
            for bn, b in bodies.items():
                dist = np.linalg.norm(pa - pos(b["linkName"], b["center"])) - s["radius"] - b["radius"]
                if dist < dmin:
                    dmin, pair = dist, (an, bn)
        inside += dmin < thr
        if dmin < best[0]:
            best = (dmin, pair, t[i])
    print(f"\n-- arm-body sphere clearance (meas_q, {len(idx)} samples): min {1000 * best[0]:.1f} mm at {best[2]:.2f} s ({best[1][0]} vs {best[1][1]});"
          f" penalty active (< {1000 * thr:.0f} mm) in {inside} samples")
except Exception as e:  # noqa: BLE001
    print(f"\n(arm-body clearance skipped: {e})")
