# Step H — human gait template (increment 1, 2026-11-25)

Owner's target: the robot must mimic human movement — upper body, lower body, arms, legs. The
pelvis-smoothness campaign (steps A/B) cannot deliver that: its references are one fixed posture plus
a pelvis velocity, so the optimizer decides the limb motion by effort alone.

## What the shipped reference does to the kinematics

| | human | shipped G1 reference |
|---|---|---|
| stance knee | ~5–10° at mid stance | nominal 1.6 rad (92°) with weight 0.1 — the height reference (0.795 m ≈ straight leg) and the posture disagree, the robot walked at 0.747 m (knee ~40°) |
| hip range | ~40° at 1.3 m/s, ~30° at 0.5 | unreferenced (weight 0.05) |
| swing knee | ~60° | unreferenced |
| arms | swing opposite to the legs, ±15–25° | fixed posture (elbow 1.2 rad = 69° bend), weight 5; `armSwing` generator shipped **off** |
| trunk | counter-rotates the pelvis by a few degrees | waist weight 2, no reference |
| pelvis | ±4° obliquity, ±2 cm vertical | flat height reference |

## Built

- `reference.humanGait.*` (`SwitchedModelReferenceManager::addHumanGaitTemplate`, default off):
  normative sagittal hip / knee / ankle curves (Winter-type, 5 % tables), pelvis roll / height /
  pitch, waist yaw, shoulder / elbow swing. Each leg gets its own gait-cycle phase from the planned
  mode schedule (`getLegStridePhase`: heel strike → other toe-off → other heel strike → toe-off map
  to 0 / 0.10 / 0.50 / 0.60 of the human cycle), so the curves follow whatever step and
  double-support timing the gait law plans. Leg amplitude scales with commanded step length / leg
  length (0.65 m on the G1) over the human 0.78; arm amplitude with speed / 1.3 m/s. Standing, or
  backward / lateral / turning commands: the static stance posture (hip −k/2, knee k, ankle −k/2
  with `kneeOffset` k = 0.3 rad as the singularity margin; matching pelvis height 0.785 m).
- Human-likeness score in `score_suite.py` for forward-walking holds (`hl_leg`, `knee_ms`,
  `hip_rom`, `knee_sw`, `arm_amp`, `arm_ph`), shown by `compare_suite.py`; the Python phase port is
  tested against the C++ logic on synthetic schedules (`tests/tuning/human_gait.py`).
- `make_wrench_configs.sh … human`: template on, leg weights hip 10 / knee 10 / ankle 3 (running
  cost only; the terminal costs track the raw posture), elbow −0.4 rad, pelvis 0.785 m.

## First candidates

`humanH` = `human,arms,waist` on the 1e-4 / scale 1.0 force-rate setting (the step A winner), and
`humanHF` = the same on 1e-3 / scale 0.05 (best pelvis numbers, lagging). Gate: no falls,
`hl_leg` and `knee_ms` move toward the human, arm swing visible (`arm_amp`, `arm_ph` ≈ 0), owner's
video verdict on the whole body.

Known limits of increment 1: flat-foot contact (no heel-to-toe roll yet), the stance knee is a
0.3 rad margin away from the human, the swing-foot task (5 cm clearance) and the leg curves are
two references the weights have to reconcile, and the curves are at human proportions — a
mocap-retargeted clip is the next data source if the owner wants a specific gait.

## Run 1 — `humanHV` (2026-11-26, owner's machine)

`humanHV` = `0.0001 1.0 human,arms,waist,vel`, HEIGHT 0.785, leg weights 10 / 10 / 3, pelvis template on.
(A first attempt was invalid: the generated yaml had a mixed int/double list, which the rcl YAML
parser rejects, so the simulator never started — `make_config.py` now refuses such files.)

| hold | knee_ms ° | hip_rom ° | knee_sw ° | arm_amp ° | arm_ph % | step_l m | v_err | jerk | pitch_pp ° |
|---|---|---|---|---|---|---|---|---|---|
| 0.2 m/s | 19.8 (base 33.7) | 36.7 (42) | 53 (57) | 4.7 (1.1) | 6 | 0.24 (0.25) | 0.155 (0.10) | — | 9.3 (first ramp) |
| 0.5 m/s | 23.2 (36.4) | 40.7 (50) | 55 (60) | 5.8 (1.2) | 7 | 0.28 (0.29) | 0.116 (0.12) | — | — |
| 0.8 m/s | 31.6 (42.4) | 48.8 (62) | 58 (62) | 8.4 (1.6) | 6 | 0.39 (0.38) | 0.171 (0.16) | 248 (88.7) | 33.7 |
| stop | | | | | | | | 32 (0.2) | 4.2 |

Speeds suite survived; the omni suite fell at 22.5 s on `ramp → vx 0.2 vy 0.1` right after the
0.6 m/s hold (pitch_pp already 33.7°, MPC equality SSE mean 62 / max 3000; the speeds run had
0.18 / 5.1). Reading: up to 0.5 m/s the template does what it should — stance knee halved, arm
swing ×4 with the right phase, step length and tracking kept — but from 0.6 m/s the pelvis pitches
±17° and the solver's constraints stop being met.

First diagnosis (commit `3000088`, wrong): "the hip curve's +13° mean is a trunk lean, remove it".
Run 2 (`humanHV2`: mean removed, leg weights 5/5/2, pelvis template off, swing 7–9 cm) was worse —
fell at 10.8 s on the ramp to 0.5 m/s and at 20.2 s in omni; 0.2–0.3 m/s still good (knee_ms 16–17°,
arm_amp 4.7°). The mean is not a trunk lean: during flat-foot stance (10–40 % of the cycle) the raw
curves satisfy hip − knee + ankle ≈ 0 to within 2°, i.e. they are already consistent with a level
pelvis and a flat foot; removing 13°·scale of hip flexion broke that closure in every stance and the
pelvis had to pitch to make up for it. Reverted.

What actually conflicts (planar FK of the G1 leg, 0.3366 / 0.300 m, pelvis level):

| phase | human foot | raw template asks the stance foot to pitch | implied pelvis height vs standing |
|---|---|---|---|
| 0–10 % (heel strike → foot flat) | heel only | −14° (scale 0.57) … −22° (0.87) | −2.8 … −6.1 cm |
| 15–40 % (foot flat) | flat | < 3° | −2 … −0.3 cm |
| 45–60 % (heel off → toe off) | heel up | +6 … +28° (0.57), +10 … +43° (0.87) | −2 … −7 cm |

A flat-foot robot cannot pitch the stance foot (6-row contact constraint), and the base-height cost
holds a fixed 0.785 m. So around every heel strike and every toe-off the hip/knee/ankle references,
the contact constraint and the height reference disagree by tens of degrees and several cm — growing
with scale, i.e. with speed. That is the speed-dependent pitch oscillation of run 1.

## Increment 2 (commit after `2084f8b`)

- `stanceAnkleClosure` (default on): in stance the ankle reference is −hip − knee (sole flat under a
  level pelvis); the stance knee is capped so the closed ankle stays within `maxStanceDorsiflexion`
  (0.44 rad: the trailing leg stays straighter instead of flexing 45° with the heel down). Blended
  over the first and last 10 % of swing, so references are continuous at contact changes.
- `heightFromLegs` (default on, with `base`): the pelvis height reference is the stance legs' template
  through planar FK, as an offset from the standing posture, weighted over both legs in double
  support with the same fades. p-p 2 cm at scale 0.57, 3.6 cm at 0.87, lowest in double support,
  highest at mid stance — the human pattern, and now what the legs ask for.
- Recipe defaults back to leg weights 10/10/3, pelvis template on; swing clearance knots
  0.06/0.065/0.09/0.11 m = the ankle height the swing-leg curves imply at 0/0.45/0.8/1.15 m/s.
- Python mirror: `human_gait.leg_template_rad(..., stance_ankle_closure, max_stance_dorsiflexion)`,
  `leg_height`, `pelvis_height_offset`.

Run 3 = `humanHV3`, same recipe string. Gate as before; the specific expectation is pitch_pp at
0.6–0.8 m/s back under 10° and no fall in omni.

## Run 3 — `humanHV3` (increment 2)

Omni **survived** throughout (0.3 m/s, turn, 0.6 m/s, diagonal, backward, stops); speeds fell at
15.4 s on the ramp to 0.8 m/s. The low end is now better than the baseline on every axis:

| hold | jerk (base) | acc_hf (base) | knee_ms | hip_rom | arm_amp | v_err |
|---|---|---|---|---|---|---|
| 0.2 m/s | 42.7 (47.0) | 0.61 (0.94) | 18.9 (33.7) | 40 (42) | 4.7 (1.1) | 0.15 (0.10) |
| 0.3 m/s | 41.1 (47.8) | 0.65 (0.90) | 18.8 (34.0) | 39 (42) | 4.6 (1.1) | 0.08 (0.11) |
| 0.5 m/s | 142.7 (56.6) | 1.38 (1.02) | 19.1 (36.4) | 42 (50) | 5.8 (1.2) | 0.14 (0.12) |
| 0.6 m/s | 96.5 (65.6) | 1.06 (1.04) | 26.8 (38.6) | 49 (56) | 6.8 (1.4) | 0.13 (0.14) |
| 0.2/0.1 after 0.6 | 198 (48) | 2.36 (0.90) | | | | 0.18 (0.16) |

Pattern: the template is a clear win up to 0.3 m/s, costs smoothness from 0.5 m/s, and does not
survive the ramp to 0.8. The segment after the 0.6 m/s hold stays rough (leg jerk 2925, the robot is
still recovering through the following stop), as in run 1 where that ramp was the fall. Next: two
isolation runs on the speeds script — `HUMAN_MAXSCALE=0.6` (amplitude frozen at the 0.45 m/s value)
and `HUMAN_LEGS=false` (arms / waist / pelvis only) — to attribute the high-speed loss to the leg
amplitude before designing a speed taper.

## Isolation runs (speeds script)

| run | legs | leg cap | swing knots [cm] | 0.2 hold jerk | 0.5 hold jerk | 0.8 m/s |
|---|---|---|---|---|---|---|
| baseline `human` | – | – | 5/5/5/6 | 47.0 | 56.6 | 88.7, survives |
| HV3 | on | 1.2 | 6/6.5/9/11 | 42.7 | 142.7 | fell on the ramp |
| HV3s | on | 0.6 | 6/6.5/9/11 | 52.1 | 78.2 | fell in the hold |
| HV3n | off | – | 6/6.5/9/11 | 38.6 | 46.3 | fell in the hold |
| **HV3nw** | off | – | **5/5/5/6** | **43.2 / 37.1** | 187.6* / **43.7** | **66.4, survives** |

\* one stumble-and-recover episode in the first 0.5 m/s hold (step_l 0.37, leg jerk 2546); the
second 0.5 m/s hold of the same run is 43.7.

The 0.8 m/s falls were the swing clearance I raised to match the swing-leg curves (9 cm apex in a
0.43 s swing), not the template: with the shipped 5 cm knots the upper-body template (arms, waist,
pelvis) survives the whole speeds script and is smoother than the baseline at every hold, 0.8 m/s
included (66 vs 89), with arm swing 4.8° at 0.2 m/s to 8.5° at 0.8 m/s. The recipe default is back
to the shipped knots. Solve rate in that run was 38.5 Hz (baseline 45.9) — to be checked on a repeat;
the other variants were at 43–44 Hz.

Open: `humanHV3w` (full template, shipped swing) decides whether the leg curves can ride along at
0.8 m/s or need a speed taper; A vs HV3 at 0.5 m/s (78 vs 143) suggests the amplitude matters there,
but the run-to-run spread at 0.5 m/s (HV3nw: 188 then 44 within one run) is as large as that gap.

`humanHV3w` (full template, shipped swing): 0.2 hold 52.1 (base 47.0, knee_ms 19.8, arm 4.7°),
0.5 hold 79.1 (56.6, knee_ms 23.5), fell in the 0.8 m/s hold (270, v_err 0.59). With the stance
side made consistent (increment 2), what is left to disagree is the swing side: the human swing knee
implies a foot clearance of 5.3 cm at scale 0.57 (0.3 m/s) — the planner's 5 cm, hence the clean
low-speed runs — but 7.5 cm at 0.71 (0.5 m/s) and 10.4 cm at 0.87 (0.8 m/s), against a hard 5 cm
swing-foot constraint; and the planner cannot be raised (the isolation runs).

## Increment 3

`swingClearance` (0.05 m, default on): the swing-knee curve is scaled down (bisection on the planar
FK, four swing phases) so the template's own clearance peaks at the planner's value. No change below
0.4 m/s (factor 0.97 at scale 0.57); 0.83 at 0.5 m/s, 0.68 at 0.8 m/s — the swing knee peaks at 54°
instead of 71°. Run 4 = `humanHV4`, speeds + omni.

`humanHV4`: worse, not better — fell on the 0.8 ramp again and, new, in the omni turning hold
(0.3 m/s + 0.4 rad/s, jerk 367) which HV3 passed at 60; 0.2 hold 67.7 (HV3 42.7, HV3w 52.1) although
the swing-knee factor is 0.97 there; solve rate 37.3 Hz (HV3 42.0, baseline 45.5). Two readings:
(1) the swing-knee solve ran a 16-step bisection inside the per-node reference evaluation — moved
into a 65-entry table built once in `setHumanGaitSettings`; (2) the leg template with weights
10/10/3 is marginal even at 0.3 m/s once the MPC has to deviate from the forward pattern (turn,
diagonal), and the spread between repeats at the same speed (42.7 / 52.1 / 67.7 at 0.2 m/s;
188 → 44 inside one run at 0.5) is now as large as the effects being tested. Stiff posture weights
leave the solver no room to place feet for recovery; the human curves should bias the posture, not
dictate it.

Plan: validate the upper-body template alone across omni (`humanUB` = `HUMAN_LEGS=false`, the D
configuration, already 0 falls and −18 % jerk on speeds), and repeat the full template with soft leg
weights (`humanHV4L` = `HUMAN_LEGW="3 3 1"`).

## Run 5 — `humanUB` and `humanHV4L`

**`humanUB` (arms / waist / pelvis template, no leg curves): 0 falls in speeds and omni, smoother than
the baseline on every walking segment** — 0.2 m/s 39.5 (47.0), 0.3 m/s 34.8 (47.8), turning 35.9
(51.1), 0.5 m/s 42.6 (56.6), 0.6 m/s 65.3 (65.6), 0.8 m/s 67.6 (88.7), diagonal 44.1 (48.1), backward
42.6 (48.5); transitions likewise (max 69.0 vs 73.6); acc_hf −25 % to −35 %; tracking equal or better
(v_err max 0.195 vs 0.267); arm swing 4.7° (0.2 m/s) to 8.5° (0.8 m/s), in phase; 41.8 Hz. One
defect: the stop holds are not quiet (jerk 51 / 17 / 33 against 0.2 / 1.0 / 0.3 for the baseline;
`humanHV3nw`, the same configuration, had 0.8 once). Cause in the reference: at the last heel strike
`getLegStridePhase` went invalid in one step, so the arm swing (cos = ±1 at that moment, 0.1 rad at
weight 50), waist yaw and pelvis roll snapped to zero; the same step happened at the first toe-off.
Fix: `StridePhase::fade` — amplitude ramps in over the first 0.4 step times of the first swing and out
over 0.4 step times after the last heel strike (posture held), applied to legs, arms, waist and pelvis.

**`humanHV4L` (full template, leg weights 3/3/1): 2 falls** — 0.8 m/s ramp and the 0.6 m/s ramp in
omni, with the 0.3 m/s hold after the turn already at 234. Softer weights did not help the legs; the
low-speed knee is at 17–22° as before. Decision: the leg curves stay experimental (opt-in,
`HUMAN_LEGS=true`), the recipe default becomes the upper body (`HUMAN_LEGS=false`). The human-like
lower body needs a different mechanism than a joint-space reference against a flat-foot MPC —
heel-to-toe contact or a learned residual — and is parked as the next design item.

## Run 6 — `humanUB2` + repeats

`humanUB2` (fade in): stops quiet again (3.8 / 4.0; baseline 1 / 0.3), omni as before, **but the
0.8 m/s hold fell** (192, v_err 0.58). Repeats of the same yaml on the speeds script: `humanUB2r1`
survived (0.8 hold 73.6, stop 33.8), `humanUB2r2` survived (0.8 hold 67.5, stop 8.4).
`humanUBnb` (pelvis template off) fell on the ramp to 0.8 (430). Tally for the upper-body template at
0.8 m/s: 4 survived (66, 68, 74, 68) / 1 fell; the pelvis part is not the margin. Stops: 3.8, 4.0,
34, 8 — the fade removed the systematic snap, what is left varies run to run.

A 1-in-5 fall rate at the baseline's own roughest segment cannot be resolved by more A/B runs; the
next step is anatomy. `tests/tuning/fall_anatomy.py <case>` prints the first-anomaly table, a
timeline (mode, base pitch / roll / height error, feet, top torques and tracking errors), peak torque
per joint against the MJCF limits and, with `mujoco` importable, the arm-body sphere clearance
(the polynomial penalty is active below minimumDistance + delta = 25 mm; the nominal clearance of
the upper arm to the torso is 29 mm at shoulder pitch 0, i.e. 4 mm of margin before the arm swing
starts paying a 6000-curvature penalty — the current prime suspect).

### Run 6 anatomy: the 0.8 m/s falls are a controller defect, not a template effect

Tools: `tests/tuning/fall_anatomy.py` (window report), `touchdown_table.py` (one row per heel strike,
62 strides at 0.8 m/s over 7 runs), `extract_window.py` (CSV slices of five strides). Findings, in the
order they were established:

1. Not the estimator: estimate vs ground truth within 1.0 deg pitch / 0.3 deg roll / 0.5 cm through both
   onsets. The pitch step is real: TRUE pitch rate 354 and 665 deg/s (survivor max 66).
2. Not a reference jump, not a solve gap: the large `cmd_q` steps come 50-80 ms *after* the onset;
   policy intervals 22-24 ms median, 32-34 ms max, same as the survivors.
3. Not a hard landing: every 0.8 m/s stride lands at 0.15-0.18 m/s; the normal stride has the foot on
   the ground 49 +- 22 ms *before* the planned switch (baseline 67 ms).
4. The three strides that pitched >= 16 deg (UB2 35.25, UBnb 33.15 - both fell - and UB2r2 38.62, a
   near-miss) share two features no harmless stride combines: the foot still airborne at the planned
   switch (`lead_ms` 0-4) *and* a 38-45 Nm waist-roll torque spike in the 80 ms before it. Either alone
   is harmless (5 late strides, 3 spike strides, pitch max <= 5.7 deg).
5. The CSV slices show what the spike is. In the 30 ms fade before the switch (`wbc/contact_alpha`
   -> 0) the command is the plan's torque. Within the torque window that is the MPC policy torque and
   `cmd_tau == plan_tau` (HV3nw 39.25: the MPC itself planned -40 Nm waist roll, the robot executed it,
   nothing happened). But `torqueConstraintNodes: 3` with `dt 0.02` gives a window of (3-0.5)*dt = 50 ms
   that the interpolation check can only honour up to 40 ms of policy age, and at 41-42 Hz solve rate
   (the template costs 3-4 Hz) the policy is 43-60 ms old on roughly a third of the ticks. On those the
   feedforward is the fallback: the plan's inverse dynamics at the planned state, with planned joint
   accelerations that no joint row bounds beyond the window. Across a late touchdown that RNEA reaches
   the actuator limits - waist roll 50/50, right hip roll 139/139, hip pitch 88/88 - and the fade hands
   exactly that to the robot. In UB2 the next policy arrives at 35.241 (age 32 ms) and the command
   collapses from +50 to -1.7 Nm within one tick; the pelvis was already pitching at 350 deg/s.

Fix (`control.wholeBody.holdOnTorqueWindowOverrun`, default true, shipped on): on a torque-window
overrun tick the contact fade is skipped and the whole-body layer's torque is kept - it is contact- and
limit-consistent at the measured state. Alternative knob for comparison: `torqueConstraintNodes: 4`
(window 70 ms, effective 60) makes the fallback rare at the cost of one more constrained node.
The baseline `human` run is exposed to the same defect (its ages are shorter at 45.5 Hz), which is
consistent with its 0.8 m/s hold being its roughest segment (jerk 88.7).

## Run 7 — `humanUB3` x3: hold on torque-window overruns (`d2dc4f8`)

Same upper-body yaml, speeds script, three repeats. **0 falls in 3** (before: 1 fall in 5 holds plus the
pelvis-off ramp fall). Hold jerk 0.2 / 0.5 / 0.8: 35.4 / 47.0 / 81.8, 36.7 / 47.3 / 84.6, 36.2 / 46.3 / 79.8;
final stops 0.18 / 3.7 / 1.6; solve 43.7 / 40.5 / 41.5 Hz; v_err 0.19. UB3 had one rough ramp to 0.8
(91.0 / tau-rate 481, a guard fail); r2 is a clean winner (62.4 ramp, 79.8 hold).

The price: the 0.8 m/s hold is ~15 % rougher than the surviving pre-fix runs (80-85 vs 66-74; baseline
88.7). On overrun ticks the fade is now skipped entirely, so the support transient the fade was added
for (2.B sweep 3) comes back on those ticks. The hold removes the fall; it does not remove the cause,
which is the policy being older than the 40 ms the window honours on ~12 % of ticks (5574 overruns in
the UB2 log). Next: `torqueConstraintNodes: 4` (window 70 ms, effective 60) on top of the hold, so the
fade sees the real policy torque on most ticks and the hold only catches the rest.

## Run 8 — `humanUB3n4` x2: hold + `torqueConstraintNodes: 4`

| | n4 | n4r1 | UB3 (hold only, x3) | pre-fix survivors | baseline |
|---|---|---|---|---|---|
| hold 0.2 / 0.5 | 34.5 / 40.0 | 35.1 / 42.5 | 35-37 / 46-47 | 38-39 / 41-49 | 47.0 / 56.6 |
| hold 0.8 | **66.5** | 77.0 | 80-85 | 66-74 | 88.7 |
| ramp -> 0.8 | 71.7 | 63.2 | 62-91 | 60-125 | 73.6 |
| final stop | 0.88 | 0.19 | 0.2-3.7 | 3.8-34 | 0.2 |
| steady_jerk_mean | 36.2 | 38.4 | 41.3-43.5 | 41-44 | 48.0 |
| solve Hz | 39.7 | 43.3 | 40.5-43.7 | 41-42 | 45.5 |
| falls | 0 | 0 | 0 | 1 in 5 | 0 |

The fourth constrained node gives the fade the real policy torque on most ticks again: 0.8 hold back
to the high 60s / 70s, 0.5 hold 40-42 (the best so far, -27 % vs baseline), stops quiet, 0 falls.
The solve-rate guard tripped once (39.7 Hz, the other run 43.3) - run-to-run spread, not a cost of the
node. Shipped: `torqueConstraintNodes: 4` in `config/g1/ros2_controllers.yaml` (comment explains the
(N-1)*dt effective window), `holdOnTorqueWindowOverrun: true`. Both apply to the baseline too; a
`human4` baseline run with the shipped config is the pending comparison.

## Run 9 — fixed-controller baseline `humanC4` and `humanUB4` (speeds + omni)

`humanC4` = shipped config (nodes 4 + hold) + `gait.continuous.enabled=true`, HEIGHT 0.795 — the
`human` baseline rerun on the fixed controller. (A first attempt used `default`, i.e. the shipped
four-rung ladder: not comparable, but it measured the ladder at 0.8 m/s for the first time — hold
jerk **270.8** / acc_hf 5.66 / tau-rate 1062 against 88.7 for the continuous law, and 7 cm trot steps
at jerk 69 at 0.2 m/s against 47. The law is a large win on its own and should ship on.)

**Controller fix on the baseline: neutral.** humanC4 vs human: steady 43.5 / 0.799 / 214 vs
43.0 / 0.802 / 216; 0.8 hold 88.6 vs 88.7; the only guard fail is the 0.8 ramp 83.2 vs 73.6
(ramp spread across repeats is +-15, see runs 7/8). The baseline never fell before the fix and is
not smoother after it: the fallback mechanism cost the *template* runs their 0.8 m/s hold, it is not
what makes the baseline rough at 0.8. humanC4 solved at 64.1 Hz against 45.5 for `human`, with no
config change that could explain it (shipped yaml diff since `9754d1b`: new keys, all off) — the
machine load differs between sessions, so solve rates are only comparable within a session.

**Template on the fixed controller: ~20 % smoother everywhere but the turn, 0 falls.**

| | humanC4 (baseline) | humanUB4 | delta |
|---|---|---|---|
| steady jerk / acc_hf / tau-rate | 43.5 / 0.80 / 214 | **34.9 / 0.58 / 189** | -20 % / -27 % / -12 % |
| transition max jerk / acc_hf / tau-rate | 83.2 / 1.22 / 399 | **67.2 / 1.05 / 362** | -19 % |
| speeds hold 0.2 / 0.5 / 0.8 | 49.3 / 55.5 / 88.6 | **35.4 / 44.2 / 69.7** | -28 / -20 / -21 % |
| speeds 0.5 / 0.2 on the way down | 54.4 / 47.2 | 42.0 / 37.8 | -23 / -20 % |
| omni 0.3 / +turn 0.4 / 0.3 | 49.7 / 49.9 / 48.9 | 32.8 / **53.7** / 39.9 | -34 / +8 / -18 % |
| omni 0.6 / diag / back | 67.7 / 45.2 / 48.0 | 51.5 / 39.4 / 38.7 | -24 / -13 / -19 % |
| stops (speeds; omni x2) | 3.6; 0.2 / 0.3 | 0.15; 1.1 / 2.3 | quiet both |
| v_err max | 0.172 | 0.193 | |
| arm swing pp (0.5 / 0.8) | 1.1 / 1.5 deg | 5.9 / 8.5 deg | template |
| solve Hz | 64.1 | 40.6 | **-37 %, guard fail** |

The turn (+8 %, ~4 units) is the one segment the template does not improve; the arm / waist
template is phase-locked to the stride and the yaw-rate command is not in it. The solve-rate drop is
the open cost: the recipe carries the wrench-state layout (+12 states, +12 inputs) and the
per-node template; earlier sessions measured both at a few percent (44.1 / 42.0 vs 45.5) when
everything ran near 45 Hz, which now looks like a load-bound number. To be split before shipping:
a `humanC4W` run (humanC4 + wrench state 1e-4, no template) in the same session as a `humanUB4`
repeat, and `[MPC_TIMING] average advance` from both sim.logs.

Decision: nodes 4 + hold stay shipped (robustness, neutral on the baseline). Continuous law:
ship on. Template: suite says ship for 0.2-0.8 m/s + omni; owner's video verdict and the solve-rate
split are the two gates left.

## Run 10 — splitting the recipe: `humanC4W` (layout only) and `humanUB4r1` (speeds, vs humanC4)

Speeds-only numbers (humanC4 speeds: steady 49.8 / 0.88 / 246, transition max 83.2):

| | humanC4 | humanC4W (wrench state 1e-4 + vel, no template) | humanUB4r1 | humanUB4 |
|---|---|---|---|---|
| steady jerk / acc_hf / tau-rate | 49.8 / 0.88 / 246 | 39.5 / 0.68 / 209 (-21 %) | 37.4 / 0.62 / 203 (-25 %) | 36.4 / 0.63 / 207 |
| transition max | 83.2 | 72.2 | 67.0 | 67.2 |
| hold 0.2 / 0.5 / 0.8 | 49.3 / 55.5 / 88.6 | - | 34.8 / 42.8 / 66.3 | 35.4 / 44.2 / 69.7 |
| stop ramp / hold | 32.3 / 3.6 | - | **62.8** / 2.3 | 25.5 / 0.15 |
| solve Hz | 64.1 | (vs file pending) | 42.8 | 40.6 |

Reading: most of the pelvis smoothing is step A's wrench-rate layout (-21 %, matching the sweep's
humanW_1e-4); the template adds ~5 % on top and the human look (arm swing 6-8 deg, waist). The
template's holds are consistent across the two repeats (0.8: 66-70). The one blemish repeats too:
UB4r1's final stop ramp is 62.8 (UB3 r1 33.8, UB4 25.5) - the 1-in-3 noisy stop is still open.
The solve-rate split needs humanC4W's rate (compare file / `[MPC_TIMING]`), not in the suite line.

**Solve-rate split (same session, speeds):**

| | average advance | solve Hz | torque-window overruns / run |
|---|---|---|---|
| humanC4 (law only) | 15.6 ms | 64.1 | 0 |
| humanC4W (+ wrench state 1e-4) | 24.3 ms | 41.1 | 738 |
| humanUB4 (+ template) | 24.1 ms | 40.6 | 1156 |
| humanUB4r1 | 23.3 ms | 42.8 | 1279 |

The whole cost is the wrench-state layout (+56 % per solve: x 58 -> 70, u 64 -> 76; the Riccati
pass scales ~nx^3, (70/58)^3 = 1.76); **the template is free**. The MPC target is 100 Hz and no
configuration has met it (31-64 Hz across sessions). With `torqueConstraintNodes 4` the overruns
at 41 Hz are ~2 % of ticks (nodes 3 at the same rate: 5574, 12 %) and the hold keeps them harmless:
0 falls in 7 layout runs on the fixed controller. If 41 Hz is not acceptable the one cheap lever is
a force-only wrench state (6 instead of 12 rate states, ~(64/58)^3 -> ~20 ms, ~48 Hz), at the price
of unpriced moment rates - untested.

## Shipped (2026-11-27) — owner's video verdict: `humanUB4_speeds_side` is the best run so far

`config/g1/ros2_controllers.yaml` is now parameter-for-parameter the `humanUB4` recipe
(`make_wrench_configs.sh … 0.0001 1.0 human,arms,waist,vel`, verified by a key-by-key diff against
the generated yaml; the only difference is the suite's `diagnostics.trackingRate`):
`gait.continuous.enabled` on, `model.wrenchState` on with `contactWrenchRates` 1e-4, base velocity
weights 100 / 50, waist 20 / 1.0, arm positions x10 (q only) with arm velocities 0.6 / 0.2 and
arm accelerations 0.05, `humanGait.enabled` on with `legs: false` and `elbowMean -0.4`,
`defaultBaseHeight 0.785`. The suite's default HEIGHT follows (0.785). `run_suite.sh <tag> default`
is therefore the humanUB4 configuration from here on; a straight-leg / ladder baseline needs the
old values set explicitly.

Next: push it (owner: "can it be pushed to the maximum performance"). Config-only candidates on
the new default, in order of expected payoff: the leg curves (`HUMAN_LEGS=true`, run 3-5 falls were
the torque-window fallback, now held), wrench-rate 2e-4 / 5e-4 (1e-3 made the arms shake before
the arm template existed), template amplitude (`HUMAN_MAXSCALE`), then the C++ items: force-only
wrench state for the solve rate, yaw rate into the waist template for the turn, the 1-in-3 noisy stop.

## Run 11 — pushing the shipped config: leg curves and the wrench-rate weight (speeds, vs humanUB4)

| | humanUB4 | humanL5 (legs on) | humanW2 (2e-4) | humanW5 (5e-4) |
|---|---|---|---|---|
| steady jerk / acc_hf / tau-rate | 38.2 / 0.64 / 210 | 155 / 2.77 / 287, **fell** (0.8 ramp) | 37.8 / 0.61 / 205 | 38.9 / 0.59 / 193 |
| transition max jerk / tau-rate | 67.2 / 362 | 290 / 713 | 65.5 / 327 | 64.8 / 309 |
| hold 0.2 / 0.5 / 0.8 | 35.4 / 44.2 / 69.7 | 55.7 / 67.4 / - | 36.5 / 43.2 / 70.0 | 37.5 / 45.3 / **60.4** |
| final stop | 0.15 | - | 0.10 | 5.9 |
| solve Hz | 41.4 | 44.0 | 43.5 | 37.8 |

- **Leg curves: dead.** On the fixed controller the template's hip / knee / ankle reference still
  falls at the 0.8 ramp and is 55 % rougher at 0.2 and 0.5 before it (arm acc x3: the arms work
  against the leg reference). The falls of runs 3-5 had two causes, the fallback and the reference
  itself; the fix removed one. `legs: false` is the shipped value with that note.
- **Wrench-rate weight: on its plateau.** 2e-4 is a wash. 5e-4 buys the 0.8 hold (-13 %), acc_hf
  (-7 %) and tau-rate (-8 / -15 %) and pays at 0.2 (+6 %), the stop (5.9) and the solve rate
  (-9 %). Pelvis jerk is flat from 1e-4 to 5e-4: the force-rate pricing has given what it can; 1e-4
  stays shipped (5e-4 is the choice if high-speed smoothness is worth 4 Hz).

What is left is not a weight. The remaining jerk sits at the events of the stride; the normal
0.8 m/s stride lands 49 +- 22 ms before the planned contact switch (run 6), i.e. for ~9 % of each
step the robot stands on a foot the plan still treats as airborne. `tests/tuning/jerk_attribution.py`
(new) measures how much of a hold's jerk energy lies within +-40 ms of the measured touchdowns, the
planned switches and the lift-offs, and the energy profile over the stride phase - the input for
deciding between contact-triggered schedule adaptation (switch when the foot lands) and a
touchdown-aware swing end.

## Run 12 (analysis) — where the jerk is: the lift-off dump

`jerk_attribution.py` on humanUB4 / humanC4 / humanW5 speeds (holds 0.2-0.8, +-40 ms windows):

| hold 0.2 / 0.5 | planned lift-off: energy share, concentration | measured touchdown | phase bins 3-4 (end of DS) |
|---|---|---|---|
| humanC4 | 45-55 %, **4.0-4.5x** | 5-10 %, 0.5-0.9x | 50-60 % |
| humanUB4 | 37-49 %, **3.5-3.9x** | 14-23 %, 1.3-1.9x | 40-55 % |
| humanW5 | 19-26 %, 2.0x | 28-34 %, 2.5x | 25-30 % |

The early touchdown is a constant 50 +- 2 ms at 0.2 / 0.5 (C4 58-62), not the jerk source. The
jerk sits at the **lift-off**. `switch_profile.py` (event-aligned means, 0.2 m/s hold, planned fz of
the lifting foot in the last 80 ms and the jerk peak):

| | fz at -80 / -40 / -10 ms | step at the switch | jerk peak | az swing |
|---|---|---|---|---|
| humanC4 | 194 / 223 / **260** N (rising) | 260 N | 168 | +2.6 -> -2.3 m/s^2 |
| humanUB4 | 189 / 174 / 113 | 113 N | 104 | +1.0 -> -1.6 |
| humanW5 | 162 / 125 / 75 | 75 N | 80 | +0.5 -> -1.2 |

The plan drops the lifting foot's force to zero in one node; the other foot ramps (priced), so the
planned total force dips and the pelvis is *planned* to accelerate downward 1-2 m/s^2 right after
lift-off. The wrench-rate layout only prices the dump indirectly (in swing the state copy decays
with no physical consequence), which is why 5x the weight halves the step instead of removing it.
At the touchdown switch the landing foot is loaded 129 N in one node the same way, 50 ms after it
physically landed.

The lever already exists: `costs.contactLoadShareWeight` (`WbIdContactLoadShareCost`, D2/D3,
2026-11-24) pulls the vertical split in double support onto a smoothstep - landing foot 0 -> 1,
lifting foot 1 -> 0 - so both switches are force-continuous; total-invariant, so it does not fight
the dynamics. Its sweep then (1e-6..1e-3, old layout, trot, `cmd_tau_jump_at_switch` as primary)
shipped nothing; with the rate-priced layout and pelvis jerk at lift-off as the target it is the
first candidate, at weights 10-1000x the old sweep.

## Run 13 — whole-DS load share (`contactLoadShareWeight` 0.01 / 0.1 / 1.0, speeds, vs humanUB4)

All three **fell on the 0.8 m/s hold**; at 0.2 / 0.5 the hold jerk is unchanged (36.3 / 46.3 vs
35.4 / 44.2) although the lift-off energy is gone:

| 0.2 hold | lift-off share, conc | touchdown share, conc | bin 0 | lift-off fz at -10 ms / step |
|---|---|---|---|---|
| humanUB4 | 37-49 %, 3.5-3.9x | 14-23 %, 1.3-1.9x | 15-18 % | 113 N / 113 N |
| LS 0.1 | **4 %, 0.4x** | 33 %, 2.9x | **47 %** | 5.7 N / ~0 (ramp 224 -> 0 over 150 ms) |

The jerk moved: lift-off energy 540 -> 53 (units of jerk^2 share), touchdown 250 -> 435-620. The
profile shows why. The foot is physically down at -45 ms while the plan still drives it to -2 mm;
the body is pushed up (az +1.6 at -10 ms, jerk 84), then the plan starts loading the landed foot
from **zero** at the planned switch (5 N at +10 ms, 35 N at +50, 105 N at +90) - before, it put
129 N on it at once, which was closer to the physics. At 0.8 m/s (DS 0.12 s) a landing foot that
reaches half load only 60 ms after the switch is a fall; the whole-DS shape also takes the split,
the optimizer's balance lever in double support, away at every weight tried.

Built: end windows for the cost (`costs.contactLoadShareLiftOffWindow`, `...TouchDownWindow`, s):
the weight ramps up as (1 - tau/window)^2 towards the switch and is zero elsewhere in the DS, so
the lifting foot's force reaches zero continuously (the dump) while the mid-DS split and the
touchdown loading stay as they are. Same CppAD function (the scale goes in through the parameter),
no codegen. Run 14 = lift-off window only: (0.1, 0.06), (0.1, 0.04), (0.01, 0.06).

Touchdown is the next item once the dump is gone: the plan reaches the ground 50 ms after the foot
(20-40 ms of it by construction - touchDownVelocity -0.05 and offset -1 mm cross z = 0 before the
switch - plus the tracking lead). Candidates: the 2.C-timing set A winners (offset 0 / +1 mm,
acc_hf -16 / -25 %, never shipped because of a noisy stop metric), then a contact-triggered switch.

## Run 14 — lift-off end window (speeds, vs humanUB4) → shipped

| | humanUB4 | **LO 0.1 / 60 ms** | LO 0.1 / 40 ms | LO 0.01 / 60 ms |
|---|---|---|---|---|
| steady jerk / acc_hf / tau-rate | 38.2 / 0.64 / 210 | **33.1 / 0.59 / 213** (-13 / -9 %) | 35.8 / 0.61 / 217 | 37.3 / 0.63 / 220 |
| hold 0.2 / 0.5 / 0.8 / 0.5 / 0.2 | 35.4 / 44.2 / 69.7 / 42.0 / 37.8 | **27.8 / 39.6 / 62.8 / 39.6 / 28.5** | 31.6 / 35.3 / 74.6 / 43.1 / 30.3 | 32.1 / 36.4 / 83.7 / 41.3 / 29.8 |
| transition max | 67.2 | 73.4 (0.8 ramp) | 60.8 | 79.4 (fail) |
| final stop | 0.15 | 0.10 | 0.22 | 0.47 |
| falls / solve Hz | 0 / 41.4 | **0** / 45.8 | 0 / 43.9 | 0 / 40.3 |
| lift-off conc (0.2 / 0.5) | 3.7-3.9 / 3.1-3.5 | 1.1-1.5 / 1.4-1.6 | 1.7-2.3 / 1.5-1.8 | 1.1-1.2 / 1.5-2.0 |

Profile at 0.2 m/s: the lifting foot's planned force 164 N at -90 ms -> 6.5 N at -10 ms -> 0
(was 113 -> 0 in one node); jerk at the switch 26-41 (was 104). At 0.8 m/s a 16 N residual and the
whole-body motion remain (jerk 90 around the switch, az -2.5 at -10 ms). Touchdown unchanged
(139 N step at the planned switch, 50 ms after the foot) and now the dominant event everywhere
(sw_td concentration 3.0-3.6).

**Shipped: `contactLoadShareWeight 0.1`, `contactLoadShareLiftOffWindow 0.06`.** -21 / -10 / -10 %
at the 0.2 / 0.5 / 0.8 holds, -25 % on the way down, 0 falls, no solve-rate cost (the cost was
already compiled). Against the fixed-controller baseline humanC4 (49.3 / 55.5 / 88.6) the holds
are now **-44 / -29 / -29 %**.

Next: the touchdown. The plan reaches the ground 50 +- 2 ms after the foot at every step at 0.2 /
0.5 (20-40 ms of it by construction: `touchDownVelocity -0.05` with `touchDownHeightOffset -1 mm`
crosses z = 0 before the switch, then presses to -2 mm). Config candidates first (2.C-timing set A:
offset 0 / +1 mm gave acc_hf -16 / -25 % in steady walk; `touchDownVelocity` 0 / -0.02), then a
contact-triggered switch.

## Run 15 — shipped repeat (speeds + omni) and the touchdown reference knobs

**Repeat of the shipped config (`humanLO`, speeds + omni, vs humanUB4).** Steady jerk 31.6 vs 34.9
(-9 %), 0 falls. Speeds holds 29.7 / 33.8 / 72.0 / 37.4 / 36.1 (UB4 35.4 / 44.2 / 69.7 / 42.0 / 37.8);
omni holds 0.3 27.9 vs 32.8, turn 0.3+0.4 rad/s 36.1 vs 53.7 (-33 %), 0.3 35.5 vs 39.9, 0.6 66.3 vs
51.5, 0.2/0.1 35.1 vs 39.4, -0.2 32.9 vs 38.7. Across the two LO runs the 0.2 / 0.5 holds repeat to
+-2 (27.8-29.7 / 33.8-39.6) while the 0.8 hold spans 62.8-72.0 and the 0.6 hold 51-66: **the
lift-off window is a repeatable -16..-24 % at 0.2-0.5 m/s and a wash within noise at >= 0.6**,
where the stride-level balance motion dominates. Decision stands.

**Touchdown reference knobs (speeds, vs the humanLO repeat), all 0 falls:**

| | humanLO | o0 (offset 0) | op1 (offset +1 mm) | v0 (vel 0, offset 0) |
|---|---|---|---|---|
| steady jerk / acc_hf | 34.8 / 0.59 | 31.9 / 0.57 | 33.3 / 0.59 | 35.8 / 0.68 |
| hold 0.2 / 0.5 / 0.8 / 0.5 / 0.2 | 29.7 / 33.8 / 72.0 / 37.4 / 36.1 | 26.1 / 37.9 / 62.5 / 34.7 / 28.9 | 28.7 / 37.0 / 60.6 / 43.1 / 29.4 | 32.3 / 35.9 / 78.5 / 39.7 / 28.5 |
| transition max / 0.8 ramp | 67.4 | 65.9 | **93.1** (fail) | 78.1 (fail) |
| touchdown lead ms (0.2 / 0.5 / 0.8) | 50 / 51 / 39+-24 | 46 / 48 / 44 | 40 / 43 / 45 | 56 / 58 / -2+-29 |
| sw_td concentration (0.2) | 2.8-3.4 | 3.1-3.3 | 2.6-3.1 | 3.5-5.3 |

The reference knobs barely move the lead (50 -> 46 -> 40 ms; zero approach velocity makes it
*longer*) and none moves the touchdown concentration: the earliness is not in the spline. The
profiles say where it is: with the spline ending at **+1 mm** the plan's foot (`plan_foot`, FK of
the optimized state) is at +0.7 mm 30 ms before the switch, **-1.0 mm at -10 ms**, +0.4 mm after
it; with the spline ending at 0 at zero velocity it is -0.9 / -1.9 / -2.2 / -1.6 mm at -40..-10 ms.
The plan runs **~2 mm below its own spline in the last 40 ms of every swing** and the real foot
(0.3-0.5 mm, on the ground) lands when the plan crosses it, 25-35 ms before the switch. This is
the sag of `docs/results/touchdown_timing_sweep.md` (acceleration-level swing equality, poles
-4.4 / -45.6 rad/s at kp 200 / kd 50, zero-order-held node accelerations on a decelerating spline)
measured again on the human gait, where it was last seen "gone" on the trot. 2 mm at the 37 mm/s
approach is the 50 ms.

Next: the swing gain, config only (`constraints.footMotionEquality.swingPositionErrorGain_z`
is a CppAD parameter): 400 (poles -10 / -40) and 600 (-20 / -30) on the shipped config, plus
600 with offset 0. Watch `lead_ms` and `plan_z` at -30..-10 ms; a result is only real if the plan
stays on its spline *and* the 0.2 / 0.5 holds move (the 0.8 hold is noise-bound). Stops and the
0.8 ramp are the guards (sweep 2 saw a 1.33x stops pitch regression at a shared 400).

## Run 16 — swing height gain 400 / 600 (speeds, vs the humanLO repeat): not the lever

| | humanLO | SK 400 | SK 600 | SK 600 + offset 0 |
|---|---|---|---|---|
| steady jerk / acc_hf | 34.8 / 0.59 | 27.9 / 0.50 | 34.2 / 0.50 | 29.8 / 0.58 |
| hold 0.2 / 0.5 / 0.8 / 0.5 / 0.2 | 29.7 / 33.8 / 72.0 / 37.4 / 36.1 | 30.7 / 38.9 / 62.4 / 34.2 / 27.6 | 29.6 / 38.2 / **154.4** / 38.4 / 26.9 | 27.7 / 35.3 / 62.5 / 34.0 / 28.7 |
| solve Hz | 45.1 | 43.4 | 40.3 (fail) | **33.6** (fail) |
| lead ms (0.2 / 0.5) | 50 / 51 | 46 / 48 | 44 / 44 | 37 / 37 |
| sw_td concentration (0.2 / 0.5) | 2.8-3.4 / 2.2-2.4 | 3.1-3.4 / 2.6-2.8 | 3.4-3.5 / 2.5-2.8 | 2.8-3.0 / 2.6-2.8 |
| plan_z at -30 / -20 / -10 / 0 ms (0.2) | +0.7 / -0.2 / -1.0 / -0.8 (op1) | | -0.1 / -1.0 / -1.5 / -0.8 | +1.1 / +0.3 / -0.4 / -0.8 |

kp 600 halves the sag (the plan ends ~0.8 mm under its spline instead of ~2) and the lead follows
by only 6-13 ms, because the spline itself spends its last 27 ms inside the last millimetre
(37 mm/s approach) and the sole sits on the ground at 0.25 mm: the real foot is down from
-30..-20 ms with the plan exactly on its reference. The touchdown concentration does not move at
all (2.5-3.5 everywhere), the 0.2 / 0.5 holds are a wash (SK_400's "winner" verdict is the
noise-bound 0.8 hold), the stiffer equality costs 4-25 % solve rate, and SK_600 stumbled at 0.8
(hold 154, no fall). **Not shipped; `swingPositionErrorGain_z` stays 200.**

What the profiles say the touchdown jerk is: the real foot is already resting on the ground when
the plan flips its contact flag and loads it **0 -> 123 N in one node** (then 130 / 142 / 167 /
180 N at +10..+40 ms) while the WBC's contact alpha fades 0.2 -> 1.0 over +0..+30 ms; the pelvis
jerk peaks 54-62 at -30 and +20..+30 ms, exactly as it peaked at the lift-off switch before the
lift-off window. The lead is now 20-40 ms of an unloaded foot on the ground, not the cause of the
step. Two levers, in order: (1) `contactLoadShareTouchDownWindow` 0.03 / 0.04 on top of the
shipped lift-off window (config only; the cost ramps the landing foot's force from 0 over the
window; the whole-DS smoothstep fell at 0.8 so the window must leave the middle of the 120 ms
double support free - 0.06 + 0.04 is the most that fits); (2) if the window helps at 0.2 / 0.5
but costs 0.8, the contact-triggered switch, which loads the foot when it lands instead of
20-40 ms later.

## Run 17 — touchdown end window 0.03 / 0.04 (speeds, vs the humanLO repeat): rejected

| | humanLO | TW 0.03 | TW 0.04 |
|---|---|---|---|
| steady jerk / acc_hf | 34.8 / 0.59 | 51.6 / 0.77 | 83.1 / 1.16 |
| hold 0.2 / 0.5 / 0.8 | 29.7 / 33.8 / 72.0 | 46.5 / 42.7 / 126.4 | 42.4 / 50.9 / 156.1 |
| falls | 0 | 0 | **1** (0.8 -> 0.5 ramp, jerk 304) |
| sw_td concentration (0.2) | 2.8-3.4 | 3.4-3.5 | 4.3 |

Worse at every speed from the first hold, and worse the longer the window. The profile at 0.2 shows
the mechanism: the landing foot's planned force stays 1.7 / 4.8 / 15 N for the first 20 ms after
the switch and only reaches 66 / 104 / 129 N at +30..+50 ms, while the pelvis jerk runs 85-111
from -20 ms on (the plan keeps the other foot at 288 N and the body falls onto a leg it is not
allowed to load); at 0.8 the plan keeps the "landing" foot 1-8 mm above the ground (measured 5 mm)
through the whole switch, i.e. it never lands. A touchdown ramp is not the mirror of the lift-off
ramp: at lift-off the foot is still on the ground and the body has already moved off it, so
unloading late costs nothing; at touchdown the body arrives with the foot and needs the force the
moment it lands. **Touchdown shaping of any kind (whole-DS run 13, end window run 17) stays off.**

The remaining touchdown lever is timing, not shaping: load the foot *when it lands*. That is the
contact-synchronised switch (planner side: when the swing foot's measured sole height reaches the
ground inside a window before its planned touchdown, move that event to now; when the planned
touchdown passes with the foot still in the air, hold the event until it lands, capped) - the same
mechanism also removes the late-touchdown half of the run-6 fall anatomy at 0.8. Config-only
levers on the touchdown are exhausted (runs 15-17).

## Run 18 — contact-synchronised touchdown (`gait.contactSync`, speeds, vs the humanLO repeat)

| | humanLO | CS (early 60 ms, 2 mm) | CS_t1 (1 mm) | CS_late (+ late 40 ms) |
|---|---|---|---|---|
| steady jerk / acc_hf | 34.8 / 0.59 | 31.9 / 0.60 | 31.1 / 0.59 | 33.5 / 0.61 |
| hold 0.2 / 0.5 / 0.8 / 0.5 / 0.2 | 29.7 / 33.8 / 72.0 / 37.4 / 36.1 | 28.6 / 34.8 / 67.1 / 33.4 / 25.7 | 24.9 / 33.1 / 64.7 / 32.5 / 28.1 | 26.1 / 33.3 / 80.3 / 33.7 / 27.0 |
| transition max | 67.4 | 57.9 | 61.2 | 79.4 (fail) |
| falls / solve Hz | 0 / 45.1 | 0 / 39.9 | 0 / 38.8 | 0 / 39.7 |
| lead ms (0.2 / 0.5 / 0.8) | 50+-2 / 51+-1 / 39+-24 | 30+-4 / 38+-5 / 32+-18 | 37+-1 / 38+-7 / 37+-25 | 31+-5 / 32+-7 / 19+-25 |
| td concentration (0.2 / 0.5) | 1.9-2.1 / 2.0-2.2 | 1.3-1.6 / 1.4-1.7 | 1.3-1.8 / 1.5 | 1.5-1.8 / 1.3-1.7 |
| sw_td concentration (0.2 / 0.5) | 2.8-3.4 / 2.2-2.4 | 2.7 / 2.1-2.8 | 2.7-3.1 / 2.4-2.5 | 3.0-3.3 / 1.9-2.5 |

The rule fires as designed and its limit is the one predicted: the lead drops 50 -> 30-38 ms and
its spread grows from +-1 to +-5 ms, i.e. the landing is caught at the next solve and the policy
carrying the moved event arrives one solve period later. The profile at 0.2 confirms it: the sole
is down at -20 ms (was -30), the plan loads it 0 -> 102 N at the switch, `alpha` goes 0.96 -> 0.00
in one step (the fade is one-sided now: an event the controller did not see coming) and back to
1.0 by +30 ms. The jerk before the switch is lower (25 vs 31-35 at 0.2) but the peak **after** it
is unchanged in shape and size (59 / 72 / 64 at +20..+40 ms, LO 46-62): the foot has been down for
40 ms by then, so this is the weight transfer itself - the new foot 102 -> 169 N and the old one
256 -> 185 N over 40 ms, pelvis az -1.2 -> +0.75 - not the landing. The touchdown concentration
drops by a quarter (1.9-2.2 -> 1.3-1.8); the holds follow at 0.2 (-4 / -29 %, -16 / -22 % with the
1 mm threshold) and are a wash at 0.5 / 0.8. Steady jerk -8 / -11 %. 0 falls.

Late half: the 0.8 hold is worse (80 vs 72) and the 0.8 ramp fails the guard: holding the event
while the foot is still up at 0.8 m/s costs balance, exactly as loading it early did in run 13.
**`lateWindow` stays 0.**

Not shipped from this run: the one guard it fails is the solve rate (39-40 vs 45 Hz), which is
only comparable within a session, and the 0.2 gain is of the order of the repeat spread. An
in-session pair decides it: `humanLO` again and `humanCS` (early 60 ms, threshold 2 mm; the 1 mm
threshold is within noise of it and trips 7 ms later), speeds + omni + stops. Ship if the solve
rate is within the guard against the same-session baseline, 0 falls, and the 0.2 / 0.5 holds are
not worse.

What is left of the touchdown after this is the double-support weight transfer (the post-switch
peak above), the mirror image of the lift-off dump the end window removed - and run 13 / 17 showed
that shaping the landing force costs balance at 0.8. That is the floor of this lever family on the
touchdown side; the next step change is elsewhere (lead 0 at 0.8 remains part of the run-6 anatomy
and the late half does not fix it).

**In-session pair (`humanLOr2` vs `humanCSr1`, speeds + omni + stops, same session):** steady
jerk 30.2 -> 24.0 (-20 %), acc_hf 0.505 -> 0.462, tau-rate 180 -> 159, transition max 62.8 -> 62.9,
0 falls in all six suites, solve rate 43.4 -> 40.9 (-6 %, inside the guard). Speeds holds
27.6 / 48.9 / 65.3 / 41.1 / 33.6 -> 26.8 / 33.8 / 66.4 / 32.6 / 26.8; every omni hold better
(0.3: 45.8 -> 25.9, turn 32.2 -> 27.1, 0.6: 63.0 -> 49.9, 0.2+0.1 lateral 42.2 -> 28.4, -0.2:
33.0 -> 28.2); stops holds 46.2 / 36.2 / 36.2 -> 33.6 / 34.6 / 35.2 and the baseline's one noisy
final stop (17.8) does not recur (1.55). **Shipped: `gait.contactSync.enabled: true`** (early
window 60 ms, threshold 2 mm, late half off). Shipped G1 = humanUB4 + lift-off end window +
contact-synchronised touchdown.

## Run 19 — backward (shipped config, `backward` suite = the speeds ladder in reverse)

| | forward (`humanCSr1__speeds`) | backward (`humanCSr1__backward`) |
|---|---|---|
| steady jerk / acc_hf / tau-rate | 31.4 / 0.61 / 204 | 30.0 / 0.48 / 180 |
| hold 0.2 / 0.5 / 0.8 / 0.5 / 0.2 (|vx|) | 26.8 / 33.8 / 66.4 / 32.6 / 26.8 | 29.6 / 32.9 / 54.7 / 32.8 / 28.0 |
| transition max | 62.9 | 61.5 |
| falls / final stop | 0 / 1.9 | 0 / 2.1 |
| arm swing pp (deg) | 9.6 / 12.4 / 18.4 | 1.9 / 2.9 / 3.4 |
| touchdown lead ms | 28-35 | 33-36 |
| sw_td concentration (0.2 / 0.5 / 0.8) | 2.7-2.9 / 2.0-2.2 / 2.0 | 4.0-4.6 / 3.8 / 2.7 |

Backward is as smooth as forward by the pelvis numbers (0.8 even better, 54.7 vs 66.4, with less
roll: 1.85 vs 3.5 deg pp) and survives the whole ladder. Two differences, both visible in the
video: **the arms do not swing** (1.9-3.4 deg pp vs 10-18: the human-gait arm and trunk templates
were clamped to forward speed >= 0 in the reference manager), and the touchdown is a larger share
of the stride's jerk (concentration 4.0-4.6 vs 2.7-2.9 at 0.2) at the same lead - the plain gait
without the templates puts more of its jerk at the switch.

**Change (this commit):** the templates carry the direction of travel. Backward walking is the
forward cycle in reverse, so the arm swing and the waist counter-rotation keep their coupling to
the legs with the sign flipped (at a foot's contact the own arm is back going forward, forward
going backward); the obliquity and the height oscillation depend only on which leg swings and use
the magnitude; the leg curves (off in the shipped config) stay forward-only - they are angles, not
time-reversible. Lateral and turning commands are unchanged (stance posture). Needs a rebuild and
the backward run again (`humanBW`): expect arm pp back to ~10-18 deg at 0.2-0.8 and no change in
falls; the pelvis numbers decide whether the templates help backward as they did forward.

**Result (`humanBW`, `backward` + `speeds`, same session as the second `humanCSr1`):** the arms swing
backward with the forward amplitude - arm pp 10.4 / 13.2 / 18.2 deg at -0.2 / -0.5 / -0.8 (was
1.9 / 2.9 / 3.4; forward 9.8 / 12.9 / 18-21), the user confirmed the phase in the video. Pelvis numbers
backward are unchanged within the repeat spread (holds 27.5 / 33.2 / 57.4 / 31.8 / 27.4 vs
29.6 / 32.9 / 54.7 / 32.8 / 28.0) and the worst ramp is better (-0.8 ramp 49.8 vs 61.5, acc_hf
0.82 vs 1.17), falls 0, final stop 0.10. Forward is a no-op by construction (all three scales equal the
old ones for forwardSpeed >= 0) and by the data at 0.2 / 0.5 (27.2 / 35.1 / 33.4 / 27.5 vs
26.8 / 33.8 / 32.6 / 26.8, arm pp equal); the 0.8 hold came out at 112 vs 66 with a v_err spike to
0.17 - one recovery step inside the hold, the known 0.8 hold-to-hold spread, not the change (the
candidate gate flags it, read it against the per-segment table). Shipped as is: the templates are
part of the G1 config, backward now gets them.

## Run 20 — commanded height: does the gait hold up away from 0.785 m?

Question: the GUI slider commands the pelvis height; the whole tuning (runs 1-19) was done at
`HEIGHT=0.785`. What depends on it, and can the performance be the same at any height?

**What the height can be.** Straight leg = 0.793 m pelvis (MJCF, flat sole). The shipped
`defaultJointState` (hip -0.8, knee 1.6, ankle -0.8) is the symmetric posture of **0.600 m**, not of
0.785: the posture cost (knee weight 0.1) and the height cost (weight 50) pull against each other and the
walking height is their compromise (`knee_ms` 35-41 deg at mid stance = a pelvis around 0.76 m, not the
commanded 0.785). The old slider range 0.395-1.195 m was generic: above 0.793 the height is unreachable
and the knee is singular, below ~0.60 the robot is in a deep crouch no part of the stack was designed for.

**What is independent of it** (nothing to do): step timing / double support / swing clearance (the gait
law and the swing planner work above the ground, not below the pelvis), contactSync (sole height),
the arm / waist / pelvis templates, the capture point (uses the measured CoM height: omega = sqrt(g/z)).

**Changes (this commit):**
- `minBaseHeight 0.60`, `maxBaseHeight 0.79` (slider ends = the leg's range), height slew 0.5 -> 0.2 m/s
  (a slider move while walking is a ramp over a few stride fractions, not a 0.1 s kick in one single
  support).
- `score_suite.py` reports `z_m`, the pelvis height actually walked at (per segment, also in the
  `compare_suite.py` limbs table).
- `config/g1/compute_posture_table.py`: the symmetric flat-foot posture of every height in the range from
  the real MJCF kinematics (0.60: knee 1.600, 0.70: 1.095, 0.75: 0.739, 0.785: ~0.30, 0.79: 0.194 rad),
  printed as `postureHeights / postureJointStates` or written into a candidate config. With the table the
  joint reference is the posture of the commanded height (the mechanism the Upkie ships), so the only
  height-dependent term in the reference is the height itself.
- `run_height_ladder.sh <tag> <config> [heights]`: the `speeds` ladder at several heights, compared
  against the first.

**Plan.** (1) Ladder on the shipped config: 0.785 / 0.75 / 0.72 / 0.68 (`humanH`). Read `z_m` (where it
really walks per commanded height), falls, the 0.8 hold, `knee_ms`. (2) If the numbers hold to ~0.70 the
answer is "the same within the slider range" and the slider range stays as set; if they fall off, the
posture-table candidate (`humanPT`, same ladder) is the structural fix to test - note it also changes the
0.785 operating point (the posture reference becomes knee ~0.3 instead of 1.6, the robot will walk
higher / straighter), so its 0.785 entry must be read against the shipped run before anything else.
(3) Only after that: per-height scaling of the gait timing (Froude: step time ~ sqrt(h)) if a trend
remains.

**Result, shipped config (`humanH`, `speeds` at commanded 0.785 / 0.75 / 0.72 / 0.68):**

| commanded | walked `z_m` 0.2 / 0.5 / 0.8 / standing | steady jerk | 0.8 hold | trans max | falls | knee_ms 0.2 / 0.8 |
|---|---|---|---|---|---|---|
| 0.785 | 0.740 / 0.735 / 0.722 / 0.743 | 31.6 | 72.0 | 67.4 | 0 | 35.8 / 40.8 |
| 0.75  | 0.733 / 0.731 / 0.720 / 0.718 | 31.0 | 66.3 | 59.1 | 0 | 39.4 / 41.4 |
| 0.72  | 0.726 / 0.727 / 0.719 / 0.695 | 31.3 | 68.3 | 72.1 | 0 | 43.1 / 43.6 |
| 0.68  | 0.720 / 0.722 / 0.715 / 0.664 | 33.4 | 82.1 | 63.3 | 0 | 46.3 / 43.3 |

The performance is flat over the slider (steady 31.0-33.4 = the repeat spread; the 0.8 hold 66-82 inside
its known spread; 0 falls; step length, arm swing, hip range identical) - **because the walking height
barely follows the command**: a 10.5 cm command range moves the walked height 2 cm (0.740 -> 0.720 at
0.2 m/s, 0.722 -> 0.715 at 0.8). The slider sets the standing height (0.743 -> 0.664, tracked within
the posture compromise) and the knee bend; walking, the optimizer settles at 0.72-0.74 m whatever is
asked, and that is the operating point every run since Run 9 was tuned at. The only trend is at the low
end: at 0.68 the 0.8 hold is the worst of the four (82, arm acc 4.4) - a deeper crouch at top speed
costs a little.

**Result, posture-table candidate (`humanPT`, same ladder):** at 0.785 the robot walks at 0.753 m with
an 11.7 deg mid-stance knee and **falls in the 0.2 m/s hold** (steady jerk 197 before the fall); at 0.75
it falls on the ramp to 0.5 (walked 0.745, knee 32). At 0.72 and 0.68 it survives with the same numbers
as the shipped config (29.7 / 32.3 steady, walked 0.733 / 0.723, knee 39 / 44). The straight-leg regime
(walked > ~0.745, knee < ~30 deg) is where this controller falls - the same finding as the human leg
template (runs 3-5, 11): the gait needs the bent knee. **Rejected.** The crouch posture reference is not
a defect to remove: it is what keeps the knee in the band the gait works in.

**Conclusion.** The goal "the same performance at any height" is met by the shipped controller over the
slider range by construction of its cost compromise: walking, the height is the gait's own. The slider
range 0.60-0.79 stays (0.60-0.68 untested walking; standing it is fine). Do not raise the walked height
above ~0.745 (posture table, higher `q.basePose[2]`, straight-leg `defaultJointState`) without
re-tuning the whole stack. If a crouched walk at the low end matters (0.68 at 0.8 m/s), the lever is the
height weight, not the posture.

**`height` script, shipped config (`humanCSr1__height`):** walking at 0.5 m/s the command 0.785 -> 0.70
moves the walked height 0.734 -> 0.725 m (9 mm for an 85 mm command), transitions 29.8 / 32.4 = the
steady level, no visible change in the video; standing, 0.740 -> 0.661 -> 0.741, tracked. So the slider
is a standing-height control; walking, the gait keeps its own height. If the walk is to follow the slider,
the lever is `q.basePose[2]` (50) with the range capped at the natural walking height (`defaultBaseHeight`
0.735, `maxBaseHeight` 0.745) so a stiffer height cost can never push the walk into the straight-leg
regime: `humanHZ200` / `humanHZ400` (z weight 200 / 400, Q and Qf), `height` + `speeds` against
`humanCSr1` - the cost is vertical stiffness at touchdown (acc_hf, jerk), the ladder decides.

**`humanHZ200` / `humanHZ400` (z weight 200 / 400, defaultBaseHeight 0.735, maxBaseHeight 0.745; `height`
+ `speeds` vs `humanCSr1`, one session):**

| | walked at 0.5 m/s, cmd 0.745 -> 0.700 | standing 0.66 | speeds steady jerk / acc_hf | 0.8 hold | trans max acc_hf | falls |
|---|---|---|---|---|---|---|
| shipped (50) | 0.734 -> 0.725 (9 mm of 45) | 0.661 | 24.8 / 0.49 | 66.4 | 1.03 | 0 |
| z 200 | 0.734 -> 0.717 (17 mm) | 0.659 | 23.5 / 0.47 | 58.9 | 0.97 | 0 |
| z 400 | 0.737 -> 0.713 (24 mm) | 0.660 | 25.1 / 0.49 | 73.4 | 1.18 (guard fail) | 0 |

Eight times the height weight buys half of the commanded 4.5 cm. The walking height is set by the
dynamics (the stance-leg vault, the torque cost of a crouch), not by the reference weight: the slider
is a standing-height control with a small walking effect, and no reference weight makes it otherwise.
z 200 is free within one session (every speeds number equal or better, no falls) and gives ~2 cm of
visible dip; z 400 starts to cost at the 0.8 ramp down (acc_hf 1.18, tau rate 362). Decision pending
(ship 200 with the honest range 0.60-0.745 / default 0.735, or keep 50 and document the slider as the
standing height). The lever beyond this is the knee torque cost in R, at the price of knee heat.

**Backward check (`humanHZ200` `backward` + `height_back` vs `humanBW`):** backward the shipped config
already follows the slider three times better than forward - at -0.5 m/s the command 0.785 -> 0.70
moves the walked height 0.716 -> 0.688 (28 mm; forward 9 mm) - and z 200 adds nothing to it
(0.723 -> 0.694, 29 mm of a 45 mm clamped command) while costing a little: -0.2 / -0.5 holds 30.3 / 34.9
vs 27.5 / 33.2, acc_hf 0.56 / 0.59 vs 0.43 / 0.50, the -0.8 ramp acc_hf 0.91 vs 0.82 (guard fail);
arms unchanged (10-18 deg), 0 falls. **Decision: keep z weight 50 (option 2).** The slider is the
standing height; walking, it moves the pelvis ~1 cm forward and ~3 cm backward and that is the
controller's property, not a tuning target. Run 20 closed.

## Run 21 (planned) — a 10 cm crouch on command while walking

Target (user): the slider must move the walking pelvis ~10 cm, not 3. That is a crouch gait, not a
height offset: 0.74 -> 0.64 m means the knee at ~80-90 deg through stance instead of 35-40, roughly
twice the knee torque, and - the hard part - the **ankle dorsiflexion limit** (-0.873 rad = 50 deg).
With a flat foot and an upright trunk a 0.64 m pelvis needs a shank inclination of ~38 deg at mid
stance and 55-60 deg by toe-off: beyond the joint limit, so the late-stance posture has to come from
more knee / hip flexion (and the `jointPositionLimits` barrier, mu 1200 / delta 0.1 rad, is active the
whole time) or from a forward trunk pitch, which the pitch weight 100 forbids. That is why eight times
the height weight bought 2 cm (Run 20): the optimizer is not ignoring the slider, it is paying a barrier.

Step 1 (measurement, references only): `crouch` script (0.3 and 0.5 m/s, 0.72 -> 0.62 -> 0.72) on the
shipped config and on `humanCR` = posture table (legs referenced at the crouch) + z weight 400 +
defaultBaseHeight / maxBaseHeight 0.72 (the table's safe top: 0.72 walked in Run 20, 0.75 fell). Reads:
`z_m` in the 0.62 holds (how much of the 10 cm the walk delivers), `knee_ms`, falls, jerk; `speeds`
for the regression. Step 2, if the ankle limit is the wall: a trunk-pitch reference that follows the
commanded height (e.g. 0 at 0.74, 12 deg at 0.62) and the step length / cadence scaled with the height
(Froude). Step 3: touchdown re-tune at the crouch. Each step is a run cycle; the use case decides how far
to go (ducking under an obstacle at 0.3 m/s is a much smaller target than a crouch gait at 0.8).

## Run 22 (planned) — the same walk on uneven ground, one terrain at a time, then the combined scene

Goal: keep the flat-ground forward / backward performance (humanCSr1 forward holds 26.8 / 33.8 / 66.4 /
32.6 / 26.8, humanBW backward 27.5 / 33.2 / 57.4 / 31.8 / 27.4, 0 falls) on terrain, without changing the
flat-ground walk the user accepted. Plan agreed with the user: work the terrain families individually,
then combine what passes into one scene (`TERRAIN=course`) as the new simulation scene.

What the controller knows about the ground: nothing. The MPC references every foothold at z = 0
(`ocs2.reference.groundHeight.useEstimate false`; `true` uses the stance-foot FK height, limited to
`maxStepPerSolve` 0.01 m per solve), the swing template clears `swingHeight` 0.05 m above that plane, and
touchdown is detected by contactSync (`heightThreshold` 0.002 m, `earlyWindow` 0.06 s): a step that lands
early on higher ground is accepted up to 60 ms before the schedule; lower ground means the foot reaches
the planned height in the air and the schedule switches to stance with no contact under it until the
swing extension (`touchDownVelocity` -0.05 m/s) finds the ground. The estimator pins the stance foot to
its last height, so on a tile the estimated pelvis height is the true height minus the tile. Those are the
three mechanisms the terrain stresses; everything else (load share, blend, templates) is the flat walk.
Each terrain family stresses them differently, which is why they are run apart:

| rung | `TERRAIN` | stresses | tooling |
|---|---|---|---|
| 1 uneven | `suite_mild` (1-2 cm steps, tops to 5 cm), `suite_rough` (2-4 cm, to 10 cm) | random early / late touchdowns every step | 40 x 6 m strips, `config/terrains/uneven_suite_*_params.yaml` |
| 2 slope | `slope_5`, `slope_10` (6 m up, 2 m plateau, 6 m down) | a continuous z-reference error (every foothold is referenced at z = 0 while the ground rises step x tan): `useEstimate` is the lever, pitch posture and ankle range on the descent | `config/terrains/g1/slope_*.yaml` |
| 3 curb | `curb_4`, `curb_8` (3 m plateaus, six curbs per direction) | one isolated step up (toe clearance vs swingHeight 0.05) and down (late touchdown, lateWindow 0 -> falls into stance with no contact) | `config/terrains/g1/curb_*.yaml` |
| 4 stairs | `stairs_3x10` (3 x 10 cm x 0.30 m up, landing, down) | three curbs in a row with a 0.30 m tread the blind foothold may straddle | `config/terrains/g1/stairs_3x10.yaml`; the stair_climbing planner is the non-blind alternative |
| 5 combined | `course` | everything in sequence, the final scene | `config/terrains/g1/course.yaml` (draft) |

All courses are mirrored at -x (`speeds` and `backward` meet the same features); they are generated by
`description/mujoco/terrains/generate_course.py` and verified by `tests/test_g1_courses.py`.

Per rung: Phase A = measure the shipped config (`SCRIPTS="speeds backward"`, compared to humanCSr1 flat):
falls and where, steady jerk, holds, `z_m`, touchdown lead histogram. Phase B = one lever per run, each
re-run on flat `speeds` + `backward`: `groundHeight.useEstimate true`; `swingHeight` 0.05 -> 0.07 / 0.08;
contactSync `earlyWindow` 0.06 -> 0.10 and `lateWindow` 0 -> 0.04 (Run 15 rejected lateWindow 0.04 on
flat ground for jerk, so it is a terrain-only candidate unless the flat rerun is clean); `touchDownVelocity`
-0.05 -> -0.10. Whatever passes a rung's easy level goes to its hard level; the accepted set must leave the
flat `speeds` / `backward` numbers within the Run 19 / 20 spread. The combined course is composed from the
levels that pass (a rung that does not pass blind is left out of the scene or kept at its passing level).

### Run 22 A — rung 1 measured (shipped config, `suite_mild` / `suite_rough`, vs humanCSr1 flat)

(An earlier pair of humanTM / humanTR runs was flat: the user's checkout predated the `TERRAIN` passthrough.
`run_case.sh` now stamps `TERRAIN <module> <file>` into the console and `summary.txt`; `z_m` is the tell:
on the mild strip the pelvis sits 0.746-0.771 m absolute, flat is 0.724-0.741.)

| case | forward | backward |
|---|---|---|
| humanTM `suite_mild` | 0.8 reached; steady jerk 32 / 45 / 109 / 50 vs 27 / 34 / 66 / 33 flat; tau_rate 523 at 0.8; v_err 0.17-0.20 in the holds (0.09-0.12 flat: the robot is slower than commanded); **fell in the second 0.2 hold** (x ~ 14 m, after a 127-jerk ramp with arm_acc 7.4) | survived; steady jerk 42 / 98 / 71 / 61 / 60 vs 30 / 33 / 55 / 33 / 28; v_err 0.17-0.18 at 0.2 / 0.5 |
| humanTR `suite_rough` | **fell in the first 0.5 hold** (x ~ 3 m, as the field reaches full height; z_m 0.787 just before) | **fell in the ramp to -0.5** |

Reading. The estimator in the loop is the linear KF with `footHeightSensorNoise 0.01`: every stance foot is
pulled toward z = 0, so the estimated frame follows the terrain with a lag of a few hundred ms. In that frame
the z = 0 foothold reference is "the tile I am standing on"; each new tile is an error of one neighbour step
(1-2 cm mild, 2-4 cm rough) in the swing's end point, plus whatever the KF has not yet absorbed (the knee at
mid-stance opened from 35 to 25 deg in the 0.5 return hold on mild: the estimate was below the true height and
the body was raised to compensate). A tile that is lower by 2 cm is found by the `touchDownVelocity -0.05`
extension in 400 ms; the schedule has switched to stance long before (`lateWindow 0`) and the load is shared
onto a foot in the air. A tile that is higher meets the foot in the fast part of the descent, more than the
`earlyWindow 0.06` before schedule, and the swing tracking presses the foot into the ground until the switch
(tau_rate 523 at 0.8). Both are touchdown-timing failures, not clearance failures (5 cm swing over 1-2 cm
steps), which puts the touchdown levers first and `swingHeight` last.

Phase B on `suite_mild` (one lever per run, baseline humanTM): humanTV `touchDownVelocity -0.15`; humanTC
contactSync `earlyWindow 0.12`, `lateWindow 0.10`; humanTVC both; humanTE `groundHeight.useEstimate true`
(the stance-foot FK height, i.e. the part of the tile the KF has not absorbed yet, becomes the swing's ground
reference; `maxStepPerSolve 0.002`). Then the flat regression of whatever passes.

### Run 22 B — rung 1 single levers on `suite_mild` (baseline humanTM): none passes

| candidate | forward (`speeds`) | backward | verdict |
|---|---|---|---|
| humanTV `touchDownVelocity -0.15` | **fell in the first 0.5 hold** (x ~ 3-5 m; humanTM got to 14 m) | clearly better: steady 28 / 57 / 68 / 46 / 47 vs 42 / 98 / 71 / 61 / 60 | the only lever that helped anything |
| humanTC contactSync `earlyWindow 0.12`, `lateWindow 0.10` | 0.2 hold jerk 76 (32), 0.5 ramp 163, **fell in the 0.5 hold** | worse everywhere (tau_rate 350-450) | rejected: the windows are not the mechanism |
| humanTVC both | 0.2 hold 149, **fell in the ramp to 0.5** | worse than TM | rejected |
| humanTE `groundHeight.useEstimate true` | the only one to walk the whole ladder (0.8 hold 106 vs 109, last 0.2 hold 71 vs TM's fall); **fell in the final stop ramp** (jerk 426, tau_rate 1023) | mixed: 0.5 holds 57 / 82 vs 98 / 61, 0.8 worse (93 vs 71) | closest, still 2x flat jerk and a fall |

Reading. The falls are position-locked, not speed-locked: TV / TC / TVC / humanTR all fell in the 0.5 hold at
x ~ 3-5 m, TM at x ~ 14 m, TE at the stop near x ~ 15.5 m, while the same speeds are walked elsewhere on the
strip. That is what tile features do, not touchdown timing: the G1 sole is 0.17 m long (collision spheres at
-0.05 / +0.12 m from the ankle) on 0.5 m tiles, so roughly a third of all landings straddle a tile edge and rest
on the heel pair or the toe pair with a 1-3 cm gap under the other end. The WBC loads both contact points as
scheduled, the foot rocks onto the lower tile and the body pitches - no touchdown window or descent speed
changes that, which is why TC made it worse (the switch is held while a rocking foot "searches"). Next:
`tests/tuning/terrain_strides.py` (new) ray-casts the case's own scene under the four sole corners at every
touchdown and classifies landings (edge / step up / step down) against the pitch excursion that follows, on
the existing humanTM / TE / TV / TR cases - no new simulation - to confirm the edge mechanism before the
terrain or the controller is changed. If confirmed: the "uneven ground" rung becomes a continuous heightfield
(the blind walker's realistic rough ground; edge landings are the curb rung's problem, dealt with there), and
the blocks keep their place as a stepping-stone benchmark for a perceptive foothold planner.

### Run 22 C — `terrain_strides.py` on the rung-1 cases: steps, not edges

`tuning_results/terrain_strides.txt` (humanTM / TE / TV / TR `speeds`, TM / TV `backward`). Edge landings are
~half of all landings (47-55 %; 27-38 % for TV) and are **not** followed by larger pitch excursions than
full-sole landings (TM 1.7 vs 4.2 deg, TE 2.3 vs 2.1, TM backward 1.4 vs 2.5): the edge hypothesis is
dropped for walking. The falls line up with the **largest terrain step of each run**, which is a per-stride
quantity (stance and swing foot are 1-2 cells apart in x and often one in y, so it reaches 2-3x the adjacent
bound): TV fell on a +3.1 cm step-up (pitch 33 deg; its largest), TR on a -6.1 cm step-down (14 deg, then
-3.0 and over), TM on a +1.5 after the run's largest edge (2.8 cm) under the push-off foot, TE - the only run
to meet +3.3 / -2.9 cm steps and survive them (pitch 2.6 / 1.9) - fell **in the stop**, with both feet on
1.4-1.5 cm edges and no terrain event (user: "performing great and suddenly fell"). Routine +-1.3-1.7 cm steps
are walked by every config. TE and TR also drift laterally (y -1.85 m over 10 m; 0.5 m over 3 m) where the
flat runs track y = 0: a heading / estimator effect of the terrain to watch.

So the blind walk's tolerance is ~+-1.7 cm per stride on the shipped config and ~3 cm with
`useEstimate true`; 6 cm is out of reach blind. Next: fall anatomy of the TE stop (double support on two
edges is the suspect: the WBC plans the CoP over a full sole that is resting on a line) and of the TM fall;
humanTEV = `useEstimate true` + `touchDownVelocity -0.15` (TE took the big steps, TV took the step-downs
backward; TVC failed because of the windows, not the descent); and the rung ladder re-based on the
per-stride step (`suite_fine`: adjacent 0.5-1.0 cm so the per-stride step stays under ~2 cm).

### Run 22 D — fall anatomy (humanTM, humanTE) and humanTEV: first config to walk `suite_mild` both ways

**humanTM's fall (38.8 s, 0.2 m/s, left landing on a +1.5 cm tile).** The left sole stops at z = 1.5-2.0 cm
in the estimated frame (vz ~ 0 from -50 ms before the switch) - it is standing on the higher tile - but
contactSync only knows "landed" as *sole within 2 mm of the support plane*, so the foot is never accepted as
down; the swing equality keeps driving it to z = 0 against the tile, left_hip_roll goes 27 -> 74 Nm in
50 ms, roll 0.7 -> 13 -> 30 deg, pitch 12 -> 45 deg, over in 250 ms. The mirror case is the lower tile: the
sole passes z = 0 in the air, counts as landed, and the plan loads it (the `touchDownVelocity -0.05`
extension finds the tile 300-400 ms later). The height-only rule is exactly wrong in both directions on
terrain, which is also why the window changes of humanTC could not help. **humanTE's fall (40.6 s, the
stop)**: right single support at ~0 m/s on a foot whose heel pair sits on the x-edge at 10.0 m (1.5 cm
step under the heel); as the weight moves back the foot rocks about the toe line, right_hip_roll 30 -> 139
Nm (limit) in 150 ms, pitch -1 -> -34 deg (backward), pitch rate -627 deg/s. The 4-sphere G1 sole on an
edge is a line support; walking passes over it, standing on it is a balance task the stack does not do.

**humanTEV** (`useEstimate true` + `touchDownVelocity -0.15`, vs humanTE on `suite_mild`): **0 falls both
ways**. Forward steady 48 / 53 / 109 / 35 / 73 (flat humanCSr1 27 / 34 / 66 / 33 / 27), clean stop 22 / 0.2;
backward 34 / 50 / 76 / 44 / 42 (flat 30 / 33 / 55 / 33 / 28), noisy stop (59 / 17). 1.3-1.8x the flat jerk,
v_err_max 0.25. Next: the flat regression of humanTEV (`speeds backward` vs humanCSr1) before it is
adopted; `terrain_strides.py` on it (largest steps, lateral drift); and Run 23 = a terrain-correct touchdown
in ContactSync: landed = within heightThreshold of the plane **or blocked** (sole at least `blockedHeight`
above the planned swing height while the plan descends and the measured vertical speed has stalled), and the
late half holds the switch while the foot is still descending instead of "while above the plane".

### Run 22 E — humanTEV on flat (`humanTEVf` vs humanCSr1) and its strides on `suite_mild`

**Flat regression (`SKIP_BUILD=1 SCRIPTS="speeds backward" run_suite.sh humanTEVf tuning_results/humanTEV.yaml
humanCSr1`): 0 falls, modest.** Steady jerk 33.3 vs 30.7, acc_hf 0.544 vs 0.546, tau_rate 189 vs 192,
leg_jerk 481 vs 494, transition_jerk_max 61.2 vs 62.9, v_err_max 0.192 vs 0.178. Forward holds 35.5 / 44.5 /
60.9 / 41.0 / 34.8 vs 26.8 / 33.8 / 66.4 / 32.6 / 26.8: the **0.2 / 0.5 m/s holds are +30 %**, 0.8 is better;
backward holds 30.5 / 35.2 / 56.1 / 33.1 / 28.2 vs 29.6 / 32.9 / 54.7 / 32.8 / 28.0: equal. Clean stops both
ways (0.09, 0.21). Guards: `steady_arm_acc_mean 1.21 -> 1.50 (limit 1.39)` FAIL, `solve_hz 43.7 -> 39.3
(limit 39.36)` borderline and session-dependent. The low-speed forward holds and the arm acceleration are the
`touchDownVelocity -0.15` signature (humanTV showed the same shape on terrain); `useEstimate true` alone has
not been measured on flat - do that before adopting either half.

**Strides on `suite_mild` (`terrain_strides.py humanTEV__speeds humanTEV__backward`).** Forward 37 landings,
edge 32 % (same as every run: edges are not the driver), largest steps **-4.3 cm** (t 39.3, vx 0.2, pitch
5.6 deg), +2.9, +1.7, +1.7; pitch after step-downs 3.8 deg, after step-ups 1.4 deg. Backward 38 landings,
largest -3.0 (t 32.7, vx -0.8, pitch 12 deg), +1.7, -1.7, -1.6. So the tolerance moved from ~1.7 cm
(shipped) to ~3 cm (TE) to **4.3 cm per stride** (TEV) - the `-0.15` descent finds the lower tile before
the plan loads the foot, the estimate then follows. **But the forward run drifts y = +3.96 m over
x = 10.5 m** (backward y = 0.3 m over 11.3 m; TE drifted -1.85 m). That is a 20 deg course error and
would walk off a 2 m wide course: it is the next thing to diagnose, with `tests/tuning/lateral_drift.py
<case>` (new; data.npz only): per metre of travel it prints ground-truth yaw, the path heading and their
difference (crab angle), body-frame lateral speed and the body-frame lateral offset of each landing foot,
and decomposes the final y into a turning part (integral of v sin yaw) and a crabbing part (integral of
body-frame vy). Turning = yaw drift (yaw-rate tracking / foothold yaw on the tiles); crabbing = lateral
foothold bias or stance slip.

## Run 23 — terrain-correct "landed" in ContactSync (`descentVelocity`, `blockedHeight`)

Run 22 D showed the height-only rule wrong both ways on tiles. `ContactSync` now takes per-foot
observations (`ContactSyncFootObservation`: measured sole height and vertical velocity, the previous
solve's planned swing height and velocity at the solve time) and decides `contactSyncLanded`:

- sole within `heightThreshold` of the plane **and not descending faster than `descentVelocity`** ->
  landed (a sole passing the plane at the touchdown speed towards a lower tile is in the air);
- sole stopped (slower than `descentVelocity`) **at least `blockedHeight` above the planned swing height
  while the plan descends or has finished** -> landed (standing on a higher tile);
- both knobs 0 (shipped default): the height-only rule of runs 12-18, bit for bit.

The reference manager computes the sole velocities from the state's generalized velocities
(`computeFeetVerticalVelocities`, pinocchio `getFrameVelocity` as in the tracking stream) and reads the
swing planner's previous plan (`hasTrajectory` guard for the first solve); both only when a knob is set.
The late half keeps its rule but with the new "landed": with `lateWindow > 0` a foot still descending past
its planned switch is held, a foot stopped on a lower tile (plane estimate not caught up) is released.
Unit-tested (`tests/contact_sync_test.cpp`: default rule unchanged, lower / higher tile, lagging foot,
rising plan, no plan, through the schedule with and without the late half; contract test pins the plumbing).

Proposed first measurements (all need a `colcon build`), `suite_mild`, `speeds backward`, baseline humanTEV:

- humanT23a: humanTEV + `contactSync.descentVelocity 0.05` `blockedHeight 0.01` (TEV's -0.15 descent is well
  above 0.05; the shipped -0.05 descent would need 0.03);
- humanT23b: humanT23a + `lateWindow 0.1` (the late half becomes meaningful only with the velocity rule);
- humanT23c: shipped flat config (`touchDownVelocity -0.05`, `useEstimate true`) + `descentVelocity 0.03`
  `blockedHeight 0.01` - does the velocity rule replace the -0.15 descent, which is what costs the flat
  0.2 / 0.5 holds?

Pass = 0 falls both ways, largest survived step >= TEV's 4.3 cm, holds no worse than TEV, and the flat
`speeds backward` of the winner within the humanCSr1 guards.

### Run 23 A — humanT23c (shipped descent `-0.05` + `useEstimate true` + velocity rule 0.03 / 0.01, `suite_mild`, vs humanTEV): FAIL

Only the T23c comparison came back (T23a / T23b not run). **1 fall, forward 0.8 hold** (TEV survives it at
jerk 109); forward 0.2 / 0.5 holds 34.6 / 58.5 vs TEV 48.2 / 52.6; v_err_max 0.63. Backward 0 falls but
every hold worse: 44.8 / 67.1 / 82.4 / 70.3 / 51.1 vs 34.0 / 50.4 / 75.7 / 44.2 / 41.8 (+20-60 %), clean stop
(0.17 vs TEV's noisy 16.6). So the velocity-aware "landed" with the shipped -0.05 descent does **not**
replace the -0.15 descent: it is no better than humanTE (`useEstimate` alone walked the forward ladder and
fell in the stop). Whether the rule fired at all could not be read from the run - the stream had no
contactSync telemetry - so the solver row now carries cumulative `contact_sync/advanced`, `held`,
`blocked`, `descending` counters (`plot_tracking.py` prints the per-window deltas in its DIAG line and
`diag.json` -> `solver.contact_sync`). Re-run T23c once with the counters before drawing a conclusion
about the rule itself; T23a / T23b (on top of TEV) remain the configs to measure.

### Run 23 B — humanT23a / humanT23b on `suite_mild` vs humanTEV: late half closed for good, early rule has a dead band

**humanT23a** (TEV + `descentVelocity 0.05`, `blockedHeight 0.01`): forward **1 fall in the ramp to 0.8**
(jerk 210 / tau_rate 720 in the ramp, leg_jerk 3091, arm_acc 12.4 - a violent 2-3 s, not a trip); before it
the 0.2 / 0.5 holds were *better* than TEV (31.4 / 44.6 vs 48.2 / 52.6). Backward 0 falls, holds 41.1 /
47.1 / 84.7 / 47.9 / 38.9 vs 34.0 / 50.4 / 75.7 / 44.2 / 41.8 (equal within noise), clean stop (0.8 vs 16.6).
**humanT23b** (T23a + `lateWindow 0.1`): **2 falls**, both in the ramp to 0.5, with the 0.2 holds already
at jerk 152 / 208 (3-4x) - the late half is destructive on tiles, as in Run 22 B (humanTC) and Run 18 on
flat. Mechanism: with `heightThreshold 0.002` and `blockedHeight 0.01` the rule has a **dead band**: a
sole stopped 2-10 mm above the plane (a slightly higher tile, or any tile before the estimate catches up)
is neither "on the plane" nor "blocked". In the early half that only means no advance (the shipped
behaviour); in the late half it means the switch is pushed back 20 ms per solve for up to 100 ms while the
foot stands pressed on the tile and the re-stretched swing spline lifts it again. `lateWindow` stays 0 -
third and last time.

The dead band is also the most likely reason T23a is not better than TEV: on `suite_mild` most tiles
differ by < 1 cm, exactly the band the early rule ignores. Fix without a new mechanism: with the descent
test active, an airborne sole cannot be "stopped" near the plane, so `heightThreshold` can be opened to
~1 cm -> landed = stopped and within 1 cm of the plane, or stopped and >= `blockedHeight` above a descending
plan. Next: **humanT23d** = T23a + `heightThreshold 0.01`; the `contact_sync` counters (new in Run 23 A)
and `fall_anatomy.py` on `humanT23a__speeds` to see whether the 0.8 ramp fall involved the rule at all.

### Run 23 C — humanT23d, T23a fall anatomy, TEV lateral drift: the 0.8 m/s segment on tiles is the problem

**humanT23d** (T23a + `heightThreshold 0.01`, vs humanTEV): forward 0.2 hold **32.5** (TEV 48.2), 0.5 hold 61.1
(52.6), 0.8 hold 146 (109), then **fell in the ramp down to 0.5** (jerk 329, tau_rate 756). Backward every
hold equal or better (33.1 / 51.6 / 73.7 / 47.3 / 37.9 vs 34.0 / 50.4 / 75.7 / 44.2 / 41.8), clean stop
(1.5 vs 16.6), but the file counts 2 falls with no backward segment marked - to be checked in the
backward summary. `contact_sync_counts.txt` came back empty: the solver stream of these runs has no
`contact_sync/*` columns, so either the telemetry commit was not built or `plot_tracking` did not reach
its DIAG line; check `solver_names` in `data.npz` before the next run.

**humanT23a fall anatomy (29.87 s, ramp to 0.8).** 28.63: left lands on a +1.4 cm tile, sole stopped
(vz 0.00 at -50 ms, z 1.4 cm at the switch) and is accepted at once - the blocked rule working as
designed - with plan fz 71 N at +20 ms; within 100 ms pitch 3.5 -> 7.2 deg, roll -2 -> +4 deg. The next
right swing goes wrong: both hip pitches at the 88 Nm limit at 28.92-28.97, right ankle pitch tracking
error 0.32 rad, the right foot rises to 9 cm and is **loaded 8.4 cm in the air, still moving up** at its
scheduled switch (29.20, plan fz 272 N) - the late case `lateWindow 0` cannot hold and the velocity rule
cannot help (the foot is neither near the plane nor stopped). Roll 16 -> 44 deg over the next 300 ms. So
the velocity rule accepted the right landing; what killed the run is the body's response to the +1.4 cm
step-up at ~0.65 m/s (forward pitch, saturated hips, a swing that never comes down).

**TEV lateral drift (`lateral_drift.py`, gt only - the first version mis-read the odom twist as world
velocity, fixed: velocities now come from the positions; the landing table needs `plan_mode` + two
`obs_foot` streams and now says which is missing).** Forward: y +3.88 m, yaw **+43.5 deg**, of which
**22 deg in one metre (x 4.5-5.5 m, the 0.8 m/s hold)** with body-frame vy -0.5 m/s - a yaw slip, not a
bias; before it yaw 1-8 deg, after it crab ~0 (the robot walks straight along its new heading, yaw
30 -> 44 deg over 5 m). Backward: y +0.24 m, yaw -4.8 deg, no event (the 34 deg heading in the last bin
is the stop). So TEV's drift is one near-fall at 0.8 m/s on the tiles, the same segment where T23a /
T23c / T23d fell.

**Reading.** The velocity-aware "landed" delivers what it was built for - the 0.2 / 0.5 m/s forward holds
on tiles go from 48 / 53 (TEV) to 31-35 / 45-61 (T23a / T23d), stops are clean, backward is equal - but
**no configuration is robust at 0.8 m/s on `suite_mild`**: TEV survives with a 22 deg yaw slip, the
others fall within 1-2 strides of a step-up at that speed, with hip pitch torques at the limit. At 0.8 the
stride is 0.40 m over 2-3 cells (step time 0.55 s, DS 0.12 s): the per-stride step reaches 3-4 cm and
the body has 0.12 s of double support to absorb it. Options, in order of cost: (a) **acceptance per rung
= 0.5 m/s on tiles**, 0.8 on flat (the blind walk's envelope); (b) a terrain speed cap: when the ground
estimate has moved more than ~1 cm within the last few strides, clamp the commanded speed to 0.5 until it
settles (blind, adaptive, cheap); (c) a 0.8-on-tiles study (fall anatomies of T23a / T23c / T23d at the
step-up, hip-pitch saturation; the humanTEV yaw slip at 28-30 s) to find a lever at speed.

## Run 24 — blind terrain speed cap (`reference.terrainSpeedCap`): walk the tiles at the speed they allow

Decision after Run 23 C: option (b). The walk is blind; the one terrain signal it has is what the feet
report. `TerrainSpeedCap` (`mpc/common/gait/TerrainSpeedCap.h`): when both feet are in contact, the
difference of their sole heights is the step the last stride took - frame-independent (same instant,
same estimator frame), so it works with `height.source kinematic` and with `useEstimate` on or off. A step
of at least `stepThreshold` (0.01 m) marks the ground as uneven for `holdSeconds` (3.0 s, 4-5 strides);
while that holds the commanded planar speed is capped at `maxSpeed` (0.5 m/s), direction and yaw rate
untouched. The cap is applied to the scaled command *before* the filter and slew limiter
(`WalkingVelocityTarget::scaleCommand`), so `velocityCommandRateLimits` (0.5 m/s^2) turns it into a 0.6 s
ramp; it releases the same way. Flat ground never trips it (both soles on one plane within mm); a foot
loaded in the air (the T23a right foot at 8 cm) does, which is the right response. Updated on the
solver thread in `modifyReferences` after contactSync (an advanced touchdown counts as double support at
once), flat-ground modes only; the motion manager reads it before conditioning the command. Off by
default; unit-tested (`tests/terrain_speed_cap_test.cpp`) and wired (`terrain_speed_cap_contract_test.py`).

Telemetry: solver row `terrain/cap` (cap in force, 0 = none), `terrain/steps` (double supports that
tripped it), `terrain/last_step`; `score_suite.py` adds `cap_frac` / `terrain_steps` per segment and the
cumulative `contact_sync` / terrain counters to the SUITE line and `suite.json` (the DIAG line of
`plot_tracking.py` is not produced for suite cases - that is why `contact_sync_counts.txt` was empty);
`compare_suite.py` shows the per-segment cap share.

**Reading the comparison:** with the cap active the 0.8 m/s segments run at 0.5, so `v_err_max` (script
command vs actual) reads ~0.3 by construction and the `v_err_max` guard fails - expected; judge those
segments by falls / jerk / tau_rate and by `cap` = 100 %. On flat the cap must never engage (cap 0 %
everywhere, metrics identical to the baseline).

Plan (`suite_mild`, `speeds backward`): humanT24a = humanT23d + `terrainSpeedCap.enabled true`
(defaults), vs humanTEV; humanT24b = humanTEV + cap (is the velocity rule still needed once the speed is
right?); then the flat check of the winner vs humanCSr1 (`speeds backward`, cap must read 0 %), then
`suite_rough` and the next rungs with the same config.

### Run 24 A — humanT24a / humanT24b on `suite_mild` vs humanTEV: **both walk, T24a wins**

Build picked up the telemetry (SUITE lines carry the counters). **0 falls both ways for both.** The only
guard that fails is `v_err_max` (0.42 / 0.44 vs limit 0.33): the 0.8 m/s segments ran at 0.5 under the
cap, by construction. (`score_suite.py` now tracks min(|command|, cap) in `v_err` and keeps the script
value as `v_err_raw`, so the next comparisons judge the effective command.)

| segment | humanTEV | **humanT24a** (T23d + cap) | humanT24b (TEV + cap) |
| --- | --- | --- | --- |
| fwd holds 0.2 / 0.5 / 0.8 / 0.5 / 0.2 | 48 / 53 / 109 / 35 / 73 | **37.5 / 46.9 / 64.3 / 36.5 / 61.1** | 30.0 / 69.9 / 55.1 / 45.5 / 35.0 |
| fwd stop | 0.2 | 0.1 | 15.8 (noisy) |
| bwd holds | 34 / 50 / 76 / 44 / 42 | **27.5 / 47.5 / 45.8 / 45.5 / 42.0** | 28.2 / 69.2 / 49.2 / 47.6 / 51.1 |
| bwd stop | 16.6 (noisy) | 25.6 | 0.2 |
| steady jerk / acc_hf / tau_rate | 48.4 / 0.76 / 250 | **40.0 / 0.73 / 218** | 41.4 / 0.71 / 216 |
| transition jerk max / tau_rate max | 96 / 428 | **69 / 339** | 70 / 344 |
| cap share (speeds / backward) | - | 61 % / 71 % | 55 % / 58 % |
| contactSync blocked / descending | - | 9 / 64, 6 / 70 | 0 / 0 |

Cap behaviour as designed: 0 % in the first 0.2 ramp (no tile step yet), 21-25 % in the first 0.2 hold
(first steps), ~100 % from the 0.5 ramp on, released during the stops; 8-13 double supports tripped it
per run. With the speed right, the 0.8 "hold" (at 0.5) is the quietest fast segment any config has
produced on tiles (64 vs 109), and the ramp down from it no longer spikes (T23d fell there). The
velocity-aware "landed" still earns its keep on top of the cap: T24a's 0.5 holds are 47 / 48 vs T24b's
70 / 69 both ways and its forward stop is clean. T24a's remaining soft spots: the 0.5 -> 0.2 ramp
forward (jerk 69, acc_hf 1.67) and the backward stop (25.6).

**Adopt humanT24a as the terrain candidate.** Next: its flat regression vs humanCSr1 (cap must read 0 %
everywhere; the expected cost is the `-0.15` descent's +30 % on the flat 0.2 / 0.5 holds, Run 22 E),
`terrain_strides.py` on the T24a cases (largest steps survived), then `suite_rough` (vs humanTR, the
shipped config's 2-fall run) and the slope rung with the same config.

### Run 24 B — humanT24a flat regression, strides, `suite_rough`: the cap is a schedule, not a switch

**Flat (`humanT24af` vs humanCSr1, `speeds backward`):** 0 falls, **cap 0 % in every segment** (the
step signal never fires on a plane). Cost as known from Run 22 E: forward 0.2 / 0.5 holds 34.2 / 44.6 vs
26.8 / 33.8 (+28 / +32 %), 0.8 hold 63.0 vs 66.4, backward within noise (30.6 / 35.4 / 60.2 / 31.0 / 26.7
vs 29.6 / 32.9 / 54.7 / 32.8 / 28.0); steady 34.2 vs 30.7 (primary fails at 1.11x), `steady_arm_acc` 1.74
(guard 1.39, the TEVf finding). That is the `touchDownVelocity -0.15` descent paying on the flat 0.2 / 0.5
holds, not the cap; the terrain signal is now available to make it conditional (see below).

**Strides on `suite_mild` (`terrain_strides.py`, T24a):** 34 / 35 landings, 29 / 37 % on an edge, steps up
to +-1.8 cm at 0.5-0.8 m/s and -2.8 cm at 0.2, all survived; pitch excursion after landing 1.1-1.5 deg,
height excursion 2.4-4.4 cm (down-steps the largest). Nothing in the mild field is near the limit any more.

**`suite_rough` (`humanT24aR` vs humanTR, 2-4 cm adjacent cells, mode 3 cm):** 2 falls at the same places
as the shipped config - forward in the first 0.5 hold at x ~ 3 m as the field reaches full height, backward
in the ramp to -0.5 - with the cap at 100 % both times. Of course: the cap is 0.5 and the command is 0.5,
so on this field it changes nothing. Before the falls the 0.2 holds are fine both ways (45 / 37 vs 44 / 43).
So the picture is a schedule, from Runs 22-24 together: **1-2 cm steps are walked at 0.5 m/s and lost at
0.8; 2-4 cm steps are walked at 0.2 and lost at 0.5.**

**Implemented (this commit):** the cap is now tiered. `terrainSpeedCap.stepKnots [0.01, 0.025]` /
`speedKnots [0.5, 0.25]`: a step of at least `stepKnots[i]` holds tier i for `holdSeconds`, the cap is the
smallest `speedKnots` of the tiers that hold, so the lower tier releases first and the walk speeds up in
stages (unit test covers the release order; validation requires increasing steps and non-increasing
speeds). The single-tier T24a / T24b configs keep `[0.01] -> [0.5]` for reproducibility;
**humanT24c = humanT23d + the two-tier cap** is the `suite_rough` candidate (on `suite_mild` the second
tier would only have tripped at the single -2.8 cm step during the 0.2 hold, so T24c ~ T24a there).

Open after the rough result: the first 2.5 cm step is taken *before* the cap knows about it, in the 0.5
ramp (the field's 2 m blend lets the step sizes grow from x ~ 0.5 m on). If T24c still falls at the entry,
the next lever is the hold / threshold of tier 2 (0.02) or a terrain-conditional `touchDownVelocity`
(-0.05 on flat, -0.15 once the cap is active), which would also recover the flat 0.2 / 0.5 holds.

### Run 24 C — humanT24c (two-tier cap) on `suite_rough` vs humanT24aR: 3 m further, then an edge

Still 2 falls, but a different run. **Forward:** the 0.5 hold that killed every config so far is walked
(74 vs fall), the 0.8 segments go by at the tier-2 cap (strides: 0.25-0.33 m/s from x ~ 2.7 m, jerk 24 /
48), ten landings at full field height with +-3.3-3.5 cm steps and 2.5-3.3 cm edges survive with 0.4-2.8 deg
pitch (one -3.3 cm step at 0.44 m/s, just before the cap took hold, cost 11.6 deg) - and then at 33.95 s /
x 4.95 m the left foot lands straddling a **5.6 cm edge** (no height step between the feet, the sole half
on a cell 5.6 cm higher), pitch 29 deg in one stride, fall. The cap was at 100 %, the actual speed 0.25.
**Backward:** fell at 22.6 s / x -1.5 m, same place as T24a and the shipped config: the +2.5 cm step at
21.1 s did not register as tier 2 (the estimator saw a hair under 0.025; forward the same step did not trip
it either - tier 2 engaged only at the +3.5 cm step at 24.0 s), so the ramp to -0.5 went ahead and the
next two landings sat on 2.4 / 2.5 cm edges at 0.3-0.4 m/s; pitch 56 deg.

Two readings. (1) **Tier 2 is a hair late and a hair fast**: 0.025 misses the field's typical first
step; 0.02 catches it (the field's adjacent differences start at 2 cm), and 0.2 is the speed at which 2.5
cm edges were taken calmly in the 0.2 holds of every rough run. (2) **Edge landings, not height steps, are
what end the rough runs** (45 % of T24c's landings were on an edge > 4 mm; the two fatal ones were 5.6 and
2.4 / 2.5 cm with *zero* step between the feet). The cap cannot see an edge until the foot is on it; the
walk needs to be slow enough when it happens, which is what the tiers buy. Beyond that the lever is the
foot itself (partial / line contact instead of the flat-sole assumption) - a different piece of work.

Run 24 D (config only, no build): **humanT24d** = T24c with `[0.01, 0.02] -> [0.5, 0.2]`; **humanT24e** =
three tiers `[0.01, 0.02, 0.035] -> [0.5, 0.2, 0.1]` (a 3.5 cm step says "the big edges are here").
Pass: 0 falls both ways on `suite_rough`; then `suite_mild` and flat must be unchanged (tier 2 at 0.02 may
now trip on mild's -2.8 cm step; watch the cap column). Lateral drift forward on rough (y +0.98 m at x 5 m)
is noted for the drift work.

### Run 24 D — humanT24d / humanT24e on `suite_rough`: the speed cap has done what it can

| | humanT24c `[.01,.025]->[.5,.25]` | humanT24d `[.01,.02]->[.5,.2]` | humanT24e `[.01,.02,.035]->[.5,.2,.1]` |
| --- | --- | --- | --- |
| forward | fell x 4.95 m (33.9 s), 5.6 cm edge at 0.25 m/s | fell x 2.35 m (23.9 s): +6.5 cm step onto a 3.5 cm edge in the 0.5 ramp, cap only 36 % in the 0.2 hold (different cells, different timing) | **whole speed ladder walked** (0.5 hold 32, "0.8" at 0.1-0.2: 231 with one +3.3 cm step at 8.8 deg, 0.2 hold 40) - **fell in the stop**, x 4.72 m, standing on a 2.7 cm edge at zero speed |
| backward | fell x -1.48 m | fell x -1.48 m | fell x -1.61 m |
| backward anatomy | right foot on a 2.4 cm edge, left lands on a 2.5 cm edge, 0.25-0.3 m/s actual, pitch 22-56 deg | same | same |

Three for three backward at the same two cells, forward every run ends on an edge - T24e's while standing
still. **Speed is no longer the variable**: the fatal landings have no height step between the feet
(the cap cannot see them) and the last one happened at 0 m/s. The rough field's 0.5 m cells with 2-4 cm
differences put 45-67 % of landings on an edge; a sole half on a cell 2.5 cm higher is a line contact,
and the MPC plans every stance as a full 18 x 6 cm support polygon (`contactGeometry.rectangle`
[0.09, -0.09, 0.03, -0.03], the contactMomentXY CoP constraint) while the whole-body controller clips the
CoP to 10 x 4 cm half-extents. On an edge that ankle authority does not exist; the foot rocks, the
torque rates go to 1200-1400 and the body follows.

**Decisions.** (1) The tiered cap stays as implemented, defaults `[0.01, 0.025] -> [0.5, 0.25]` pending
the `suite_mild` / flat re-check of T24e's tiers (those are the terrain rung's values if the rough
problem is solved by something else). (2) `suite_rough` is the first rung the blind flat-foot walk does
not pass; one cheap mechanism left to try before parking it: plan with the support the foot can count on
on an edge. **humanT24f** = humanT24e + `contactGeometry.rectangle [0.05, -0.05, 0.02, -0.02]` (CoP within
+-5 x +-2 cm of the sole centre, about the human 60 % of the foot) and the WB-ID clip 0.06 / 0.025 to
match. Less planned ankle torque means the MPC leans on step placement and the hips instead - the
strategy an edge allows. Risk: flat 0.8 m/s, where the CoP travels heel to toe; the flat re-check decides.
(3) Slopes next regardless: on a slope the two stance feet differ in height by stride x sin(angle)
(5 deg, 0.4 m: 3.5 cm), so the cap will read a slope as rough and settle around tier 2 - acceptable for
the rung, and the signal to make the cap slope-aware (consistent sign of the step along the direction of
travel) if the slope rung needs the speed.

### Run 24 E — humanT24f (smaller planned support polygon) on `suite_rough`: worse. `suite_rough` parked

2 falls, earlier and harder than T24e: forward at x 2.34 m in the 0.5 hold (+3.5 cm step onto a 3.5 cm
edge, pitch 30 deg), backward at x -1.47 m - the same two cells as every rough run (right foot on a 2.4
cm edge, left onto +2.4 cm). Where it did walk, it walked worse: steady jerk 151 vs 104, acc_hf 2.7 vs
1.6, the 0.2 holds the same. So the CoP constraint was not the mechanism: taking ankle authority away
from the plan costs on every stride and buys nothing on the edge, where the foot rocks whatever the plan
assumed. humanT24f is kept in `config/tuning/` as the record; `contactGeometry.rectangle` stays +-0.09 /
+-0.03.

One more thing the strides tables settle: **an edge landing halves the step the cap can see.** The
estimator reads the sole-frame height, and a sole straddling a 2.5 cm edge sits about 1.2 cm up; that is
why the field's +2.5 cm first steps never engaged tier 2 at 0.025 or at 0.02, in four runs, and the ramp
to 0.5 went ahead each time. Lowering tier 2 to 0.015 would catch them but would also put `suite_mild`
(1-2 cm tiles, walked cleanly at 0.5) at 0.2 - not a trade worth making for a field the walk cannot stand
still on (T24e fell in the stop).

**`suite_rough` is parked behind the foot.** What it needs is a stance that tolerates a line contact: an
edge signal (stance sole tilt from FK against the other foot) feeding either a re-step or a toe/heel
contact mode - a different piece of work, listed with the lateral drift. The ladder goes on with
**humanT24e** (`[0.01, 0.02, 0.035] -> [0.5, 0.2, 0.1]`): `suite_mild` re-check vs T24a (tier 2 at 0.02
may now trip on mild's larger steps - the cap column tells; acceptable if mild stays at 0 falls and the
0.5 segments keep their speed most of the time), flat re-check vs humanT24af (cap must stay 0 %), then
`slope_5`.

### Run 24 F — humanT24e re-checks (`suite_mild`, flat) pass; `slope_5` fails forward, passes backward

**`suite_mild` (humanT24eM vs humanT24a):** 0 falls; steady 36.7 vs 40.0, transition max 60 vs 69; the
tiers cap *less* than T24a's single tier did (0.5 hold 47 % vs 90 %, the last 0.2 hold 31 at 0 % vs 61 at
100 %) - the holds release in stages instead of one 3 s blanket. **Flat (humanT24ef vs humanT24af):** 0
falls, cap 0 % in every segment, steady 34.5 vs 34.2, segment by segment within noise. **The three tiers
`[0.01, 0.02, 0.035] -> [0.5, 0.2, 0.1]` are now the schema and G1 defaults of the block** (still off).

**`slope_5` (humanT24eS5, 6 m up at 5 deg from x 1.5 m, 2 m plateau, 6 m down; mirrored for -x):**
forward fell in the first 0.5 hold - on the first metres of the up-ramp - at cap 100 % (jerk 141, then
389); backward walked the whole ladder *up the mirrored ramp and down the other side* with cap 100 % from
the 0.5 ramp on, holds 34 / 47 / 46 / 47 / 42 - the slope is read as rough, as predicted (two stance feet
on a 5 deg slope differ by stride x sin 5 deg, 2-3 cm, tier 2), and the ramp is walked at 0.2. The
forward / backward asymmetry on the same incline is new. Hypothesis: the blind swing targets the current
support height, so going up a slope the foot lands early and toe-first (the ground rises under the toe),
going backward up the same slope it lands early heel-first - and the heel-first early landing is the one
contactSync's early window handles. Needs the anatomy before anything is built.

`score_suite` / `compare_suite` now print the cap *value* next to the share (`100%@0.20`), so the tier in
force is visible per segment.

Next: `fall_anatomy.py` + `terrain_strides.py` on `humanT24eS5__speeds`. The likely build is a slope-aware
touchdown: the same two-foot signal, signed and divided by the feet's separation along the travel
direction, is a slope estimate; the swing landing height becomes support height + slope x step length and
the cap stops reading a consistent incline as roughness (Run 25).

### Run 24 G — `slope_5` anatomy: the cap's own feedback loop, not the landing

The strides table (ground under each landing, 5 deg ramp from x 1.5 m): forward the walk shortened on
the ramp - strides of 0.11-0.13 m every 0.72 s (0.16 m/s) from 27.4 s, steps of 0.9-1.1 cm between the
feet, pitch 0.3-0.6 deg, nothing wrong - and then one stride of **0.42 m** at 31.0 s, +2.6 cm under the
foot, pitch 1.3 -> 28.6 deg within 100 ms of the scheduled switch, both hip pitches and the waist at
their limits, fall. Mode-switch detail: the right foot was 2.4 cm above the planned ground and moving
*up* (vz +0.01) when the schedule said contact, i.e. loaded in the air on a rising ramp (the T23a
anatomy again).

Why the long stride: on a ramp the stance feet differ in height by stride x slope, so at a 0.12 m stride
the step reads 1.0 cm - **below tier 2 (0.02)**. Tier 2 expired 3 s after the last 2 cm step (27.4 +
3.0 = 30.4 s), the cap jumped from 0.2 to 0.5, the slew limiter ramped the command up and the next swing
was planned 0.42 m ahead on a flat-ground height; the ramp was 3.7 cm higher there. The cap, on a slope,
has a feedback loop: slow -> short strides -> small steps -> release -> long stride -> trip; forward the
release came mid-ramp. Backward it never released (strides of 0.17-0.28 m kept the steps at 1.5-2.6 cm)
and the ramp was walked at 0.2, up and down, with pitch excursions below 1.2 deg at 44 landings.

So the slope itself is walkable at 0.2-0.3 as the stack stands; what is not is reading a slope as
roughness. **Run 25 A (this commit): slope-aware cap.** The signed step between the stance feet divided
by their separation along the heading (`feet xy . [cos yaw, sin yaw]`) is a slope sample, one per double
support; when the last three agree within `slopeConsistency` (0.03, about 1.7 deg) the ground is a plane:
the roughness step becomes the residual out of that plane (zero on a ramp, so no tier flapping), and the
incline gets its own tiers, `slopeKnots [0.05, 0.12] -> slopeSpeedKnots [0.3, 0.2]` (3 deg -> 0.3 m/s,
7 deg -> 0.2), held `holdSeconds` after the last consistent double support (standing on a ramp keeps it;
walking onto the flat ends the agreement at the first flat sample and the flat plane follows two strides
later). Tile fields never agree stride to stride (random sign), so they keep the raw step and the
roughness tiers exactly as before; flat ground reads slope 0, consistent, no cap. Unit test covers the 5
deg ramp (tier 2 for the first two strides, then the incline cap at 0.3 and the roughness residual 0), 10
deg up and down (0.2), the tile sequence (raw step, no incline), flat with the projection, and the
validation. Telemetry row `terrain/slope`; `score_suite` prints the mean slope per segment.

Expected on `slope_5` forward: 100 % cap at 0.3 from the third ramp stride, no release until the plateau,
0.2 strides, no 0.42 m stride. Then `slope_10` (second incline tier, 0.2 m/s; the 10 deg ramp also lands
the swing foot 3.5 cm early per 0.2 m stride, which is where Run 25 B - the slope in the swing touchdown
height - would come in if it is needed).

### Run 25 A — slope-aware cap on `slope_5`: **pass, both ways**

humanT25aS5 (humanT24e config + the slope tiers, rebuilt) vs humanT24eS5: **0 falls**, steady jerk 29.4
(T24e's surviving backward run: 41.4), tau_rate 153, every guard green. The slope telemetry reads
**+0.086 forward / -0.086 backward** on the ramp (tan 5 deg = 0.0875) and 0.000 on the flat; the cap sits
at `100 % @ 0.30` from the third ramp stride to the plateau, with `0.36` in the ramp-up segment (the two
raw-step strides at 0.2 before the plane is agreed, then 0.3), and releases on the plateau (the last 0.2
hold: 41-48 %, slope back to ~0). Forward holds 37.5 / 30.4 / 30.7 / 36.9 / 29.9 at 0.2-0.3 m/s actual,
backward 36.3 / 30.3 / 41.6 / 41.1 / 37.4; 46 landings each way, **pitch excursion 0.45-0.6 deg at every
ramp landing**, strides a steady 0.17-0.18 m, steps 1.4-1.6 cm, no 0.42 m stride anywhere. The roughness
counter stays at 0 on the ramp (residual out of the plane ~0): the cap no longer flaps.

One oddity to keep an eye on: the very first landing of the forward run (standing start, flat) shows a
20.6 deg pitch excursion (segment `ramp -> 0.2`: jerk 59.7, pitch_pp 21). It recovered by the next
stride and no other run of this series shows it; if it repeats, it is a start-up transient of the
estimator / contactSync at the first step and gets its own anatomy.

Rung status: `suite_mild` pass (T24e), `suite_rough` parked (foot), `slope_5` pass (T25a). Next:
`slope_10` (second incline tier, 0.2 m/s; the swing foot lands 3.5 cm early per 0.2 m stride going up and
3.5 cm late going down - this is where the touchdown height may need the slope, Run 25 B), the
`suite_mild` re-check with the slope code in (the slope must never go consistent on tiles), then
`curb_4`.

### Run 25 B — `slope_10`, `curb_4`, and the `suite_mild` re-check with the slope code in

**`curb_4` (humanT25aC4 vs T25aS5): 0 falls both ways - rung 4 passes.** Six 4 cm curbs per direction
(up and down, between 3 m plateaus). The cap reads each curb as a tier-3 step (`43-62 % @ 0.10-0.14` in
the segments with a curb, back to 0 % on the plateaus - exactly the design: a curb is one big step, then
flat), the strides table shows the curb landings at 2.8-3.9 deg pitch forward and one 14.4 deg excursion
backward (the -4 cm curb down at 0.8 m/s, 33.8 s) that recovered. Guards: `tau_rate` max 384 (263 on the
5 deg ramp), transition jerk 75.6 at the curbs; `v_err` by construction. The blind swing (5 cm swing
height) clears a 4 cm curb it does not know about.

**`slope_10` (humanT25aS10): walks the whole ladder both ways at the second incline tier (`100 % @
0.15-0.28`, slope +-0.17 read correctly), then falls in the stop - both ways.** 46 / 47 landings on the
ramp at 0.3-1.5 deg pitch; forward it stalled for 1.5 s mid-ramp (strides of 0.01 m at x 4.66-4.69,
command 0.2, cap 0.15) and recovered. The stop: the last stride steps *back down* (-3.3 cm forward,
-2.4 cm backward), pitch 15 deg, fall. The strides table has the reason in its `edge` column: **3.0 cm at
every landing on the 10 deg ramp** (1.5 on the 5 deg one) - the flat sole on a 10 deg incline rests on
its heel or toe edge (0.2 m x tan 10 deg = 3.5 cm), because the foot orientation reference is flat
(task-space foot cost, orientation weights 1000, and the stance orientation feedback). Walking tolerates
it at 0.2; standing on two edges, with the weight shifting to stop, does not (the `suite_rough` lesson
again). The slope estimate now exists to fix this: a foot pitch reference that follows the plane (swing
orientation target and the stance orientation feedback both), with the touchdown height = support
height + slope x step along the heading. That is **Run 25 C**, a real piece of work in the foot
references; `slope_10` is parked behind it, as a pass-with-a-caveat (walks, cannot stop).

**`suite_mild` re-check (humanT25aM vs T24eM): 1 fall and `solve_hz` 45.5 -> 35.7.** No segment carries
the F marker, so the fall is after the last script segment or in a transition the segmenter does not
own; the cap column reads `@0.50` in every capped segment (tier 1 only - the slope logic never went
consistent on tiles, as intended, but T24eM's tier-2 episodes are gone too, which may just be the
different landing cells of a different run). The holds are T24eM's within noise (33 / 53 / 36 / 49 / 60
vs 31 / 36 / 59 / 50 / 31 forward; backward 28 / 56 / 41 / 44 / 36 vs 38 / 42 / 42 / 43 / 65). The solve
rate drop is the first thing to rule out (the slope code is a handful of flops per solve; three suites
running concurrently on one machine is the likely cause) - a 36 Hz solver changes the walk. Anatomy
requested before any conclusion.

### Run 25 B′ — `suite_mild` re-check anatomy: a standing fall on two tile edges, 5 s after the last step

**Forward (humanT25aM): 0 falls; the anatomy window (45-47.5 s) shows nothing** (height error 2.9 cm is
the only flag). Backward: **1 fall at 44.43 s, standing, in the final 0 m/s hold, 5.2 s after the last
landing (39.18 s).** `plan_mode` is STANCE for the whole window - no swing, no step, no recovery step
possible (the stance rung cannot step; the command is 0). The estimator is not involved (estimated vs
TRUE pitch agree to 0.1 deg until the collapse, the height error appears only after it). There is no
reference discontinuity before 44.3 (largest cmd_q jump is the waist pitch *during* the collapse), the
cap read `@0.50` only and the slope never went consistent - so the slope code is not in the loop.

The timeline is a slow lean and a sudden collapse. 41.9-43.7 s: pitch drifts 1.3 -> 2.7 deg and roll
-0.1 -> -2.0 deg with `right_ankle_pitch` torque rising 15 -> 24 Nm (far from its 50 Nm limit) and
nothing else moving; 43.73-43.98: `right_hip_roll` jumps 12 -> 27 Nm, roll -2.0 -> -3.7 (weight shifting
to the left foot); 44.03-44.18: pitch 3.7 -> 12 deg in 150 ms (TRUE pitch rate ~ 585 deg/s) while both
feet still read z ~ 0; 44.28: both hip pitches at the 88 Nm limit, knees 0.27 rad off their reference;
44.43: `policy_valid` 0, plan nan, 39 deg pitch. The feet: the strides table's last three landings are
`r 37.74 step +1.7 edge 1.7`, `l 38.46 step 0 edge 1.7`, `r 39.18 step -1.7 edge 1.7` - the robot
stopped with the right foot 1.7 cm lower than the left and **both soles across a 1.7 cm tile edge**. A
sole on an edge has a line of support in one axis, so the ankle torque the WBC asks for is not fully
realizable; the foot rocks, the base leans, the lean grows until the weight shift pushes the other foot
over its own edge. That is the `suite_rough` failure class (T24eR: fell in the stop on a 2.7 cm edge)
one tier down, and the same thing that ends `slope_10` (3.0 cm `edge` every landing, falls in the stop).
Walking survives edges because the next step replaces the foot; standing on them has to hold.

Why this run and not T24eM: the edge column is 45 % of landings in both runs; which cells the *final
two feet* land on is a function of the whole stride history, and T24eM stopped on flat cells. The
`solve_hz` drop (45.5 -> 35.7) is the only systematic difference and it moves the history (a 36 Hz
solver re-plans later, the strides shift by millimetres, the stop lands elsewhere). It is almost
certainly the three concurrent suites, not the slope code (a handful of flops per solve). A clean solo
mild re-run (`humanT25aM2`) settles the solve rate; the standing-on-edges mechanism it cannot fix, and
no speed cap can either - the cap is a walking tool and this happened at 0 m/s. Fix lives in the foot:
either the foot orientation follows the local support (Run 25 C's foot pitch to the plane handles ramps
but not a tile edge under the mid-sole), or standing on a rocking foot is detected (ankle torque
drifting against a flat-foot reference while in stance) and answered with a weight shift / a corrective
step. Logged as a watch item; `suite_mild` keeps its pass with the caveat "stops on an edge 1 in 4".

SUITE lines for the record: backward steady jerk 36.8 / tau_rate 179 / v_err 0.117, transition jerk
max 60.2; forward steady 38.7 / 223, transitions 46.4 / 282 (T24eM: 36.7 forward steady).

Rung status unchanged: `suite_mild` pass (1 standing-edge fall in 4 T25a/T24e legs), `suite_rough`
parked (foot), `slope_5` pass, `slope_10` walks / falls in the stop (25 C), `curb_4` pass, `curb_8` not
worth running until the swing height follows the cap tier.

### Run 25 C — foot references on the incline the cap reads (`groundHeight.followSlope`, humanT25c)

**What the flat-ground references do wrong on a ramp.** The swing update gives both feet one support
height - `computeGroundHeightEstimate`, the *mean* of the stance soles - and the stance equality
constraint tracks it with `positionZ` gain 200: on a 10 deg ramp the stance feet differ by 3.5 cm, so
the rear foot is pulled up and the front foot down by 1.75 cm, all the time. Every foot orientation term
- the task-space foot cost (orientation weight 1000), the stance orientation feedback
(`orientationErrorGain` 20), the friction cone and the initializer - reads
`SwitchedModelReferenceManager::getContactNormal()`, which is the world vertical outside the terrain
modes: the sole is held level on a 10 deg plane and rests on its heel or toe edge. That is the
`edge` 3.0 cm at every `slope_10` landing (1.5 on 5 deg), and standing on two edges is how both
`slope_10` runs ended (run 25 B). The swing touchdown height is the same mean, so the foot lands
3.5 cm early going up and late going down per 0.2 m stride, which contactSync has been absorbing.

**Change** (`SlopeFootReference.h/.cpp`, `reference.groundHeight.followSlope`, default off; the G1
file off, `config/tuning/humanT25c.yaml` = T24e / T25a + the flag):
- while the cap's slope samples agree (`terrainSlope() != 0`), the flat-ground branch of
  `modifyReferences` plans per-foot support heights instead of the single mean: **a stance foot's
  reference is its own measured sole height** (no pull, whatever the plane fit); the plan is anchored at
  the leading stance foot (furthest along the travel direction - the one that landed last) and the
  n-th touchdown in the horizon is planned at `anchor height + slope x v x (t_touchdown - t_anchor)`
  (footfalls of a periodic gait at speed v are v x elapsed time apart), the lift-off height of the
  foot in the air from the same rule at its lift-off time; below 0.05 m/s the anchor is the feet's
  midpoint and every touchdown is planned at its height (a first step from standing lands next to the
  feet). `touchDownHeightOffset` is applied as on the flat path. Base height adaptation is unchanged
  (still the mean, rate-limited).
- `getContactNormal()` returns the plane's normal, `normalize(-slope x heading, 1)`, published by
  `updateTerrainSpeedCap` as a world-frame gradient (zero while flat or when the flag is off), so the
  foot cost, the stance orientation feedback, the cone and the initializer all pitch the sole to the
  ramp without touching their code.
- Gates: `useEstimate` (the heights are measured) and `terrainSpeedCap.enabled` (the slope); the
  builder refuses the flag without them. Flat ground and tile fields never read a consistent slope
  (`slopeConsistency` 0.03), so `suite_mild` / flat are unchanged by construction; the plane is dropped
  at the first double support whose sample disagrees (plateau after a ramp: one step of lag, same as
  the cap, and that step lands as it does today).
- Telemetry `terrain/next_touchdown` (the planned plane height of the next touchdown, NaN while flat).
  Tests: `tests/slope_foot_reference_test.cpp` (up / down / standing / flat / flight / normal),
  `tests/slope_foot_reference_contract_test.py` (plumbing, candidate = T24e + the flag).

**Expectation.** `slope_10`: `edge` 3.0 -> < 1 cm at the landings, the stop survivable (both soles flat
on the ramp), pitch per landing lower; `slope_5` at least unchanged. Not addressed: a tile edge under
the mid-sole (`suite_mild` stop fall, `suite_rough`) - a plane has no edges.

Run (the slope_10 pair first, then slope_5 and the mild re-check for no regression):

```bash
TERRAIN=slope_10 SCRIPTS="speeds backward" tests/tuning/run_suite.sh humanT25cS10 config/tuning/humanT25c.yaml humanT25aS10
SKIP_BUILD=1 TERRAIN=slope_5 SCRIPTS="speeds backward" tests/tuning/run_suite.sh humanT25cS5 config/tuning/humanT25c.yaml humanT25aS5
SKIP_BUILD=1 TERRAIN=uneven_suite_mild SCRIPTS="speeds backward" tests/tuning/run_suite.sh humanT25cM config/tuning/humanT25c.yaml humanT25aM
~/.venvs/replay/bin/python tests/tuning/terrain_strides.py tuning_results/humanT25cS10__speeds tuning_results/humanT25cS10__backward
```

### Run 25 C′ — first humanT25c results: `slope_10` forward walks *and stops*, backward stalls; two bugs fixed

**Numbers (solver telemetry in these runs is misaligned, see bug 1: the `cap` / `slope` columns, the
`v_err` guard and the SUITE contactSync / terrain counters are garbage; jerk, tau_rate, falls, z_m,
step_l are from the tracking and ground-truth topics and valid).**

- **`slope_10` forward (humanT25cS10): 0 falls - the ladder and the stop.** The stop that ended T25aS10
  (jerk 310 / tau 484, fall) is a 25.6 / 131 transition and a 0.33-jerk hold: both soles flat on the
  10 deg ramp, standing. Holds 32 / 35 / 37 / 31 / 32 jerk vs T25a's 41 / 40 / 47 / 27 / 41, tau_rate
  201 / 182 / 200 / 176 / 187 vs 226 / 189 / 223 / 140 / 180. The base reached z 1.47 (5.6 m up the
  ramp) vs 1.30.
- **`slope_10` backward: fell** in the stop again, and the walk degraded from the -0.5 ramp on:
  z_m 0.87 -> 0.93 at the -0.8 ramp, then 0.88 / 0.89 / 0.87 / 0.85 / 0.84 - the robot stopped climbing
  about 0.85 m up the ramp (T25a climbed to 1.14) and stood fighting for 30 s (jerk 45-74, tau_rate
  214-462, leg jerk 1282-1492 in the transitions, step_l 0.06-0.08) before the stop toppled it.
  Forward and backward are the same geometry (mirrored ramp, both uphill), so the asymmetry is in the
  walk, not the terrain. Anatomy and strides requested before any conclusion.
- **`slope_5` (humanT25cS5): 0 falls both ways**, holds within noise or better (backward 28-37 jerk vs
  30-42, forward 27-38 vs 30-37; tau_rate 150-220 vs 162-217). The only guard that failed is `v_err`,
  which is bug 1.

**Bug 1 - solver telemetry tail (fixed).** `publish_solver_metrics` wrote the row's tail (mesh,
contactSync, terrain) from `k = row.size() - 12`, a hard-coded count; run 25 C added a 13th tail
column (`terrain/next_touchdown`), so every tail value landed one column late - `terrain/cap` read the
contactSync `descending` counter (hence `100 % @ 3..65`), `v_err` saw no cap and compared the robot's
0.2 m/s with the 0.5 / 0.8 commands - and the last `put` wrote one double past the vector's end. Now
the tail starts at the recorded column of `grid_nodes` (`solver_tail_start_`), whatever its length.
Only runs built from `5fd1ed5` are affected (the three humanT25c suites).

**Bug 2 - the air foot's lift-off height (fixed).** `planSlopeFootReference` put the swinging foot's
lift-off at the plane height of its *lift-off time* under the footfall rule; the rule maps *touchdown*
times to positions (the foot stood still from touchdown to lift-off). Lift-off 0.25 s after the
anchor landed was planned 0.9 cm *above* the anchor instead of one stride x slope *below* it (-2.5 cm
on 10 deg at 0.2 m/s): the swing spline's start node sat 3.4 cm above the real foot, so the swing
height constraint (gain 200) yanked the foot up at every lift-off. Now the air foot's height is the
plane at its own last touchdown (from the schedule, else one period before the anchor's); the unit
test asserts it is below the anchor going up and covers the in-schedule case. Symmetric in direction,
so it does not by itself explain the backward stall, but it is 3.4 cm of error at every lift-off and
had to go before the re-run.

Re-run both `slope_10` legs from the fixed build (`humanT25c2S10`); the `suite_mild` re-check
(`humanT25cM`) is still outstanding (its SUITE file came back empty).

### Run 25 C″ — `slope_10` re-run from the fixed build (humanT25c2S10): forward solved, the *backward stop* still falls

Both legs of `slope_10` with humanT25c from `2528503`, against the T25a baseline (humanT25aS10). The
telemetry tail is right this time (cap 0.12-0.28 m/s on the ramps, 100 % under cap there, contactSync
counters plausible), so the numbers below are the first valid read of `followSlope` on 10 deg.

- **Forward (`speeds`): 0 falls including the stop.** Holds 35.5 / 29.7 / 36.0 / 40.3 / 36.5 jerk vs
  T25a 40.7 / 39.7 / 47.0 / 27.3 / 40.5; the ramp-to-stop transition 28.3 (T25a fell there), the stop
  hold 3.39 at z 1.374 (the top plateau). Steady jerk 30.2, acc_hf 0.47, tau_rate 172; contactSync
  advanced 26 / held 0 / blocked 20 / descending 14; 24 terrain steps, 75 % of the run under cap.
- **Backward: FELL at 36.5 s, in the stop** - the same place as T25a and as the buggy T25c run. The
  walk itself is now *better* than T25a: hold z 0.867 / 1.029 / 1.200 / 1.228 / 1.221 vs
  0.863 / 1.006 / 1.104 / 1.079 / 1.143 (it climbs further at every speed, no stall), hold jerk
  37.5 / 32.7 / 32.4 / 34.8 / 44.3 vs 28-55. But the -0.2 m/s *return* hold is already poor (step_l
  0.06, v_err 0.24, leg_jerk 541) and the ramp-to-stop transition peaks at jerk 424 / tau_rate 509 with
  arm_pp 59.4 deg; the stop hold ends at z 0.364 (on the ground). `descending` counted 45 vs 14 forward.

So `followSlope` fixed what it was built for - the references on the incline - and forward 10 deg is a
pass. What it did not fix is **stopping on the incline while facing downhill**, which fails identically
with or without the slope references. Two things differ between the two stops: (1) the trailing foot
at the stop is the *uphill* one going backward (the robot keeps facing +x and walks −x onto the ramp
mirrored at −x: the rear foot in travel terms is the front foot in body terms); below `standingSpeed`
the plan anchors at the feet's midpoint
with v = 0, so both stance references move to the plane at the midpoint - fine for the sole heights,
but the plane *normal* keeps the heading's sign, and the swing-free stance has nothing to correct a
reference that is tilted the wrong way about the body's y; (2) the backward `descending` count is
3x forward, i.e. contactSync had many more "foot still descending at the switch" events - landings on
the toe (the uphill corner going backward) that never settle. Which of the two it is cannot be read
from the SUITE tables; the strides table decides it.

`terrain_strides.py` now prints a **`tilt` column**: the sole's pitch relative to the ground under it
0.2 s after each touchdown (the ground-truth base pose plus the measured joint angles posed in the
scene, the ankle-roll link's x axis against the ramp's heel-to-toe rise; positive = toe up / resting on
the heel, negative = on the toe). On a ramp `edge` is just the ramp's own 3.0 cm rise under the sole and
says nothing about the foot; `tilt` does. Checked on a synthetic case: a level sole on the +10 deg
up-ramp reads −10.0, the same ankle pitched 10 deg nose-down reads −20.0.

Next: `terrain_strides.py tuning_results/humanT25c2S10__backward tuning_results/humanT25c2S10__speeds`
and `fall_anatomy.py tuning_results/humanT25c2S10__backward` - if backward landings carry a consistent
non-zero `tilt` where forward ones do not, the stop fails because the feet never sat flat on the ramp
(contactSync / touchdown-velocity territory); if `tilt` is small on both and the fall starts after the
last step, it is the standing reference (the midpoint anchor and the normal's sign) and the fix is in
`planSlopeFootReference`'s standing branch and `getContactNormal`. `followSlope` stays off in the
shipped config until this is settled; humanT25cM (`suite_mild`) is still outstanding.

**Strides and anatomy of the backward stop (humanT25c2S10__backward).** The `tilt` column answers the
question: **the feet sit flat on the ramp both ways** — mean |tilt| 0.15 deg backward (max 0.87) and
0.09 deg forward (max 2.2), 0 % of landings over 3 deg, 44 landings each. Cause 2 (toe landings that
never settle) is out; `descending` 45 vs 14 is not a landing-quality signal here. What the table shows
instead is that **the slow backward climb had already stopped before the stop**: in the −0.2 m/s
return hold (t 44-51 s, 2.7 m up the ramp at ground 47 cm) the feet alternate at x −4.3 … −4.1 without
progressing and the pair drifts *downhill* (r landings −1.0 / −1.2 / −1.3 / −2.3 cm below the
previous l, x of r −4.25 → −4.05), with a 9.1 deg pitch excursion and 6.4 cm dz at 49.8 s; that is the
`v_err 0.24` and `leg_jerk 541` of the hold (commanded −0.2 uphill, moving ~+0.02 downhill). Forward
at +0.2 on the same ground climbs at 0.14 m/s with 0.5 deg excursions. The faster rungs were fine
backward: −0.5 at 0.115 m/s vs forward 0.13, −0.8 at 0.16 vs 0.16, the −0.5 return at 0.2.

The fall itself is a clean tip-over from a quiet stance, not an impact: last touchdown 51.93 s, then
STANCE with pitch −0.3 deg; from 52.1 s the true pitch climbs monotonically 0.1 → 0.6 → 1.5 → 3.5 →
8 → 18 → 34 deg (nose-down, i.e. downhill), *while the ankle-pitch torques fall* (right 13 → 9 Nm,
left 11 → 6 Nm up to 52.41 s) - the controller is not pushing the CoP toward the toes to arrest it.
Hip pitch / waist / shoulders saturate at 52.68 s, the estimator matches ground truth throughout
(pitch error 0.4 deg, obs-plan z 0). An inverted pendulum that the whole-body controller is tracking,
not fighting, points at the *reference* (base pitch / position, or the contact wrench the plan asks
for), which the anatomy did not print: its `plan_base/pitch` line was nan-poisoned by the post-fall
samples (fixed: nan-aware), and the timeline now carries the planned base pitch, the x and z obs-plan
gaps and the planned centre of pressure per foot (−my/fz) so the next read shows whether the plan
asked for the tip.

Two scripts to separate the hypotheses without guessing (`tests/tuning/suite/`): `slope_about_face`
walks forward onto the ramp, stops, turns ~180 deg in place, stands 6 s facing downhill, then walks
0.2 m/s downhill and stops - if the stand after the turn falls, standing on the incline facing
downhill is the problem (the reference); if it survives, the slow backward gait leaves the robot in a
state the stop cannot hold. `slope_back_slow` is −0.2 m/s for 20 s and a stop - whether the slow
backward climb stalls on its own at this height or only after the faster rungs.

### Run 25 C‴ — the two scripts and the anatomy with the plan columns: the 10 deg stop fails *both ways*; the plan saturates the CoP from the first stance instant

- **`slope_about_face` fell at the forward stop, before the turn** (19.4 s of script, 0.4 → 0 m/s at
  x 2.9, 25 cm up the ramp). The walk under the cap was fine (jerk 35.5, cap 77 % @ 0.21, robot at
  ~0.17 m/s); the last landing of the stop step (l at 35.59 s) went 16 cm *downhill* of the other
  foot (step −2.7 cm) with a 10 deg pitch excursion, then the stop hold tipped (pitch_pp 83,
  roll_pp 154). The turn and the stand facing downhill were never reached, so the script's question
  is still open - but the premise changed: **the forward stop on 10 deg is not solved either**; the
  `speeds` run's forward stop (0.2 → 0 at 63 cm up, robot at 0.14 m/s) is the one that happened to
  hold (its planned CoP sat at −0.5 … +0.8 cm, dead centre, the whole stance).
- **`slope_back_slow` fell at the stop too** (23.4 s), after a *clean* −0.2 m/s climb: 0.15 m/s over
  2.2 m, v_err 0.13, jerk 38.6, no stall - so the stall of the `backward` script's return hold is not
  required for the backward stop to fail. Stop transition jerk 467 / tau 446, roll_pp 148.
- **Anatomy of the backward stop (humanT25c2S10__backward) with the plan columns.** From the first
  stance sample (51.96 s, pitch −0.2 deg, feet flat, obs−plan x and z = 0) the **planned CoP of both
  feet is at +5.6 / +6.4 cm and climbs to +8.5 / +9.0 cm by 52.4 s - the toe edge of the modelled
  rectangle (±9 cm)** - while the robot is still upright and quiet; during the preceding single
  support the stance foot's planned CoP was already +7.4 cm. The plan's own pitch then *follows* the
  real one (1.9 / 2.0 at 52.46, 4.4 / 5.3 at 52.71, 10.6 / 17.8, 19.2 / 27.0, 25.4 / 30.9): the MPC's
  optimal trajectory *is* the tip-over - with the CoP constraint saturated downhill it has no input
  that keeps the body up, and the hip-pitch / waist / shoulder saturation at 52.68 s is its hip
  strategy, not a tracking failure. The forward stop that survived never asked for more than 0.8 cm.
  So at the backward stop the body is left further downhill of the feet than the sole can hold, and
  nothing in the stance phase brings it back: the base x reference is re-anchored at the *current*
  base pose every solve (`commandedVelocityToTargetTrajectories`), so once the command is 0 the plan
  has no pull toward the support centre - benign on flat ground, fatal on an incline where the last
  steps were placed for a speed the body did not have.

Two places this is made, both in the stop's last steps rather than in the stance itself:
1. `planSlopeFootReference` takes `velocityAlong` from the *measured* base velocity. When the body is
   slower than the command (the stall at −0.2: 0 vs −0.2; the about_face stop: 0.17 under a 0.4
   command ramping down) the feet are still placed per the command while the footfall rule plans them
   at the measured speed - below `standingSpeed` 0.05 every footfall is at the midpoint height, so a
   foot stepping 14 cm uphill is told to land 2.5 cm low and meets the ground early (`descending` 45
   vs 14, the stall sustaining itself). The commanded (conditioned) velocity is the right input: it is
   what places the feet.
2. The stance phase needs the base pulled over the feet on an incline (a base x reference at the
   feet's midpoint, or the capture-point logic that already exists for footholds), since the
   re-anchored reference will hold whatever offset the last step left.

Before touching either, two columns were added to measure them on the existing bags:
`terrain_strides.py` now prints per landing `v` (measured velocity along the heading - the value the
footfall rule used), `base` (base ahead of the feet's midpoint along the heading, cm) and `tdref`
(planned `terrain/next_touchdown` minus the foot's settled height - negative = reference below the
landing, early contact), with a summary line for landings at |v| < 0.05; `fall_anatomy.py`'s timeline
carries `base ahead of feet`. If `tdref` is ≈ −2.5 cm on the stalled landings and ≈ 0 on the clean
ones, (1) is confirmed; if `base` at the last landing before each failed stop is beyond ~+8 cm
(downhill of the feet) and inside ±3 cm for the forward `speeds` stop, (2) is what the stop has to
undo.

### Run 25 D — found: the plane dropped out at every failed stop; the slope estimate now keeps the last agreed plane

The `v` / `base` / `tdref` columns on the four `slope_10` cases (humanT25c2S10 speeds + backward,
humanT25c2X about_face + back_slow):

- **`base` clears hypothesis (2).** At the last landing before each stop the base is within
  −4.6 … +1.7 cm of the feet's midpoint (speeds fwd −4.2, backward +1.7, about_face −4.6, back_slow
  −2.3 / +0.7); the anatomies show the offset *developing during* the tip (about_face −4.7 → −16 cm,
  back_slow −2.3 → +7 cm), not before it. The body was over the feet when the gait stopped.
- **`tdref` = nan is the finding.** `terrain/next_touchdown` is nan only in the flat branch
  (`slopeNextTouchDownHeight_` is stored nan there), so a blank `tdref` means that solve ran *without*
  the plane: level swing targets, mean-height stance pull, contact normal (0, 0, 1) - humanT25a. On the
  one stop that survived (speeds forward) `tdref` is present on every landing from 47.6 s to the stop.
  On the three that fell it is blank through the stop: backward from 44.0 s (the whole −0.2 return hold
  and the stop), back_slow on the three closing steps (39.0-40.4 s), about_face from 30.6 s. **All
  three failed stops ran in the flat branch; T25a, which never has the plane, fell in both stops.**
  Over the ramps the plane was present on only ~1/3 of landings.
- Why it drops: one slope sample per double support, `dz / dd`, accepted down to `dd` = 8 cm, and the
  ramp gait alternates long / short steps (19 / 8 cm along x). On an 8 cm base ±4 mm of sole height is
  ±0.05 of slope, more than the 0.03 consistency band, so every other triple disagrees - and the code
  then *zeroed the plane* (`slopeConsistent ? slope : 0`) until three clean samples lined up. The stop's
  closing steps are short, so a stop almost always landed in the flat branch.
- `tilt` stays ~0 everywhere (max 0.9 deg backward, 3.6 deg on one about_face landing): the feet sit
  flat whichever branch runs; it is the references and the normal in stance that tip the robot.

**Change (code, no config):** `TerrainSpeedCap::update` keeps the last plane three samples agreed on
when a later triple disagrees; the plane changes only when three new samples agree on something else
(three ~0 samples on the plateau return it to flat). While a kept plane and the current triple
disagree, a step counts as roughness only if neither level ground nor the plane explains it
(`min(|dz − slope·dd|, |dz|)`), so the plateau after a ramp does not read as 2.6 cm steps and the
incline cap lifts as before. Unit test: 10 deg plane, two noisy 8 cm samples (0.226 / 0.126) keep
0.176, three flat samples return 0; the walk-off-the-ramp case keeps `stepCount == 2`. Contract test
pins the rule. This also touches humanT24e / T25a (the cap's incline tier now holds through a noisy
triple instead of lapsing for three strides), which is the intended behaviour there too.

`terrain_strides.py` `tdref` is now the planned *rise* over the stance foot minus the true rise (the
estimator frame re-references at touchdown, so planned-minus-landed heights carried that shift), and
the summary prints the share of landings with the plane active - on an incline that number should
be ~100 % after this change.

Rebuild (no `SKIP_BUILD`) and re-run the four `slope_10` cases with humanT25c (`speeds backward
slope_about_face slope_back_slow`); then `slope_5` both ways and `suite_mild` as regression. Expect: plane
active ~100 % on the ramps, all four stops standing. Still open after that: `tdref` on the ramp (the
footfall rule uses the instantaneous base velocity), humanT25cM.

**Run 25 D results (humanT25c3S10, rebuilt with the kept plane; baseline humanT25c2S10).** The plane is
active on 93-96 % of landings (the rest are the flat approach before the ramp), and the footfall rule
is accurate once it is: planned minus true rise mean −0.12 / +0.26 / +0.29 cm, mean |err| 0.4-0.6 cm
(the +1.5-3 cm of run 25 C‴ was the estimator-frame artefact).

| case | before | now |
|---|---|---|
| speeds (fwd ladder + stop) | survived, stop hold jerk 3.39, top z 1.374 | **survived**, stop hold **0.57**, top z 1.464 (climbs further), steady 30.0 / 0.49 / 161 |
| backward (bwd ladder + stop) | **fell** in the stop (424 / 509), −0.2 return hold stalled (v_err 0.24, leg_jerk 541) | **survived**, stop hold **1.10**, z 1.693 (vs 1.221 - no stall), steady **26.4** / 0.37 / 132, v_err 0.09 on every rung, contactSync advanced 2 / blocked 2 (vs 26 / 20), terrain steps 3 (vs 24) |
| slope_back_slow (−0.2 x 20 s + stop) | **fell** in the stop (467 / 446) | **survived**, stop hold 6.5, steady 21.4 / 0.27 / 103 |
| slope_about_face | **fell** at the forward 0.4 → 0 stop | the stop **stands** (hold 0.87) - then **fell in the turn in place** on the ramp (hold w 0.5: jerk 406, roll_pp 145, 44.25 s sim) |

Four stops on 10 deg, four standing, both directions; the backward ladder is now the *smoother* of
the two. The incline cap settles at 0.20 and the roughness tiers stop firing on the ramp (steps 3 vs
24), which is also why the −0.2 return hold no longer stalls: the cap had been pushed to 0.12 by false
roughness steps and the gait was placing feet for a command the body was not given.

**The turn in place is the next limit, and it is by construction.** The plane is a scalar slope *along
the heading* and its gradient is re-oriented with the current heading every solve
(`slopeGradient = slope x heading`); a turn in place takes no samples (the feet are side by side
along the heading, `dd` ~ 0), so the kept +0.19 is swung round with the body - after 90 deg the plane
tilts sideways across the real ramp, after 180 deg it is upside down. The estimate has to become a
world-frame gradient: each double support gives one component, `dz = g . dp` along the feet's
separation vector `dp`, and the separation vector rotates with the robot during a turn, so a small
least-squares window over recent double supports observes both components (walking straight leaves
the across-track component unobserved: regularise it towards its previous value). That is a design
step (run 26), not a tweak. Whether the turn itself is survivable on 10 deg with level references is
the control: run T25a on `slope_about_face` - if it falls in the turn too, the gait is the limit there,
not the plane.

Status of `followSlope`: ready for the regressions (`slope_5` both ways, `suite_mild`, flat `speeds`),
since the kept-plane change also touches the cap under humanT24e / T25a. Then ship as humanT25c.

**Run 25 E: regressions of the kept plane (humanT25c3S5 / M / F; T25aS10X not run).** Flat and
suite_mild are unchanged (humanT25c3F vs humanT24ef: steady 38.6 / 0.63 / 214 vs 38.4 / 0.66 / 219,
0 falls, cap 0 %; humanT25c3M vs humanT24eM: 0 falls, steady 35.2 / 0.59 / 202 vs 36.7 / 0.68 / 206,
"no gain" - the roughness path is untouched). **slope_5 regressed at the crest.** The course is
6 m up, a 2 m plateau, 6 m down; at 5 deg the robot reaches the plateau inside the 0.2 return hold
(z_m 1.27). Forward survived but the last three segments went 43 / 35 / 23 → **79 / 55 / 73** jerk with
pitch_pp 8 / 5 / 10.5 deg, and the stop landed 6 cm down the far ramp (z 1.206 - the candidate is
~0.5 m ahead of the baseline all the way up). Backward **fell at the stop** (39.4 s; ramp → −0.2 at
the crest: jerk 28 → **80**, pitch_pp 15 deg; hold 0 roll_pp 170) where humanT25cS5 stood. The
telemetry says why: `slope` reads +0.086 at 100 % of solves through the ramp → 0.2 transition (the
crest), +0.002 / −0.052 only in the hold after it. That is the kept plane doing on the plateau what it
was meant to prevent on the ramp: `12ed6f4` keeps the plane until three *new* samples agree, so for
three more double supports past the crest the footfall rule plans the feet to keep rising
(0.086 x 0.26 = 2.2 cm per step into the air over level ground, 5 cm per step would be the figure
on slope_10) and the contact normal stays tilted. Before `12ed6f4` the first flat sample zeroed the
plane and the crest was benign (the baseline crossed it at jerk 28-43 both ways) - the two failure
modes are the same rule read from opposite sides: a disagreeing *slope* sample is noise on a short
base and evidence on a long one.

**Fix: agreement in height, not in rise / run.** A standing plane now falls only to a sample whose
rise is off by more than `max(slopeConsistency x run, slopeHeightTolerance)` (new key, 0.01 m): the
4 mm of sole noise on a stop's 8 cm closing step (0.05 of slope - what dropped the plane in run 25 C)
stays inside it, the first full stride on the plateau (2.6 cm off at 0.3 m on 5 deg, 2.5 cm at the
0.14 m strides of the slope_10 cap) contradicts it and drops the plane at once, as before `12ed6f4`.
Building a plane still needs three samples that agree in rise / run (short bases scatter in slope and
cannot fake one; a height-only triple test let three closing steps agree on a slope of 0.23, caught
by the unit test). The roughness step is the plane residual while a plane stands and the raw step
otherwise (`planeFresh_` and the `min(plane, level)` residual are gone). The incline cap keeps the
last slope for its hold after a contradiction (the references read `slopeConsistent()`), as it did
before. Unit test: the walk-off case asserts the drop at the first flat stride; the "plane stands /
falls" block adds a 1.2 cm short-base contradiction, the rebuild, and the crest. Contract test
renamed to `test_plane_falls_only_to_a_contradiction_in_height`; the key is in the schema, the
builder, the G1 block and every tracked tuning config.

Rebuild (no `SKIP_BUILD`) and re-run: `slope_5` both ways (the crest, baseline humanT25cS5),
`slope_10` all four (`speeds backward slope_about_face slope_back_slow`, baseline humanT25c3S10 -
the stops must still stand: this is the check that the closing steps' residuals are under 1 cm on
10 deg), and the T25a control on `slope_about_face`. `terrain_strides` on the slope_5 runs shows the
crest directly: `tdref` should go to ~0 within one landing of the plateau instead of +2 cm for three.

**Run 25 F: height-tolerance plane (humanT25c4, `bf757e2`).** slope_5 now stands both ways (backward
fell in 25 E) and the slope_10 ladder stands both ways with the stops (speeds 29.1 / 0.48 / 153, backward
26.7 / 0.39 / 136 - the best slope_10 numbers so far; slope_back_slow stop hold 1.2), but two things are
wrong. (1) **The crest is still rough**: slope_5 forward ramp → 0.2 / hold 0.2 at jerk 73 / 75 with
pitch_pp 6-9 deg, backward hold −0.2 at 73 with pitch_pp **24.5** deg and a 2.7 cm step down the far ramp
at 24 deg of pitch. `terrain_strides` shows the plane did not drop at the first flat stride: `tdref`
(planned minus true rise) on the plateau runs +1.9, +2.7, +1.2, +1.2, +1.2, +0.8, +0.6, +0.2 over eight
landings forward, +1.4 … +2.9 over ten backward, every one of them with the plane active and a
4-5 deg pitch excursion after the landing. The plane decayed geometrically (0.087 → ~0.05 → ~0.03 →
~0.01) instead of being contradicted. The mechanism is a feedback loop in the sample itself: the
sample is read at the *first* solve of the planned double support, and a foot planned 2 cm above the
ground is still 1-2 cm in the air at the planned touchdown (the schedule says double support from the
plan; contactSync advances early feet, late ones hang) - so the sample reads the foot where the plane
put it, within the height tolerance, and confirms the plane. Going *up* a ramp the loop does not
exist (a foot planned low meets the ground early and is down when sampled), which is why the plane
forms promptly on the way up and dies slowly on the way off. (2) **slope_about_face fell at the stop
again** (19.4 s) - but with `slope −0.000` through the whole 0.4 hold and 10 roughness steps: the plane
never formed on that run (humanT25c3 formed it and stood the stop), so the references were flat at
the stop, the 25 C failure. The same sample timing is the likely cause: with the plane dropped by one
in-air reading, rebuilding needs three *agreeing* 0.13 m samples, and in-air readings do not agree.
The T25a control (`humanT25aS10X`) also fell at the stop (19.0 s), as T25a always has on slope_10, so
it says nothing about the turn; the turn is still unreached with a standing plane.

**Fix: read the sample when the double support ends.** `TerrainSpeedCap` keeps the last (dz, dd) of the
current double support and takes the slope sample at the solve that leaves it - by then the landing
foot carries load and is down (`takeSlopeSample`; unit test with a foot that hangs 2.6 cm up at the
first solve and is down at the last; the other blocks re-timed to lift-off). Known cost: during the
first flat double support the standing plane still reads the landed foot as a 2.6 cm residual, one
tier-2 roughness trip (0.2 m/s for 3 s) at every crest; the roughness path is otherwise untouched
(per solve, max over the double support, as tuned in run 24). `terrain_strides` gains `air0` / `air1`:
the landing foot's measured height over the stance foot minus the true step at the first and the last
solve of the planned double support - what the sample sees at either timing. On the humanT25c4S5 bags
`air0` should be +1..+2 cm on the plateau landings and `air1` ~0; on the ramp both ~0.

Rebuild and re-run: `slope_5` both ways (baseline humanT25c4S5: the crest, `tdref` should be blank or
~0 from the second plateau landing, pitch_pp back to 1-2 deg), the four `slope_10` cases (baseline
humanT25c4S10: the plane must form in `slope_about_face` and the stops stand), and `terrain_strides`
on all of them (the `air0`/`air1` columns are the direct check of the mechanism). `suite_mild` is not
touched by the sample timing (no plane forms on tiles) but a flat `speeds` is cheap.

**Run 25 F′ results (`15ebee7`, humanT25c5 vs humanT25c4).** The sample timing did what it was meant
to on slope_5 - and uncovered the next two problems. (1) **The crest is fixed.** Forward ramp → 0.2 /
hold 0.2 jerk 36.8 / 31.4 (was 73.0 / 75.5), pitch_pp 4.3 / 1.0 (was 6-9); backward hold −0.5 / → −0.2 /
hold −0.2 at 29.2 / 36.0 / 27.6 (was 67.3 / 50.0 / 72.8), pitch_pp 1.2 / 4.0 / 1.3 (was up to 24.5).
`terrain_strides`: `tdref` is −0.1 from the second plateau landing on (was +1.2 … +2.7 over six to ten),
and the crest landing itself reads `air0` +0.8 / +0.5 against `air1` 0.1 / −0.0 - the in-air first-solve
reading the sample used to see, and the landed last-solve reading it sees now. Steady means 25.3 /
0.43 / 141 vs 34.7 / 0.52 / 163. (2) **Both slope_5 runs then fell standing**, 41 / 42 s after the
command, six seconds after the last landing. With the crest no longer capped, the 0.2 m/s leg carries
the stop 0.3 m further than c4's and the feet come to rest on the first 0.3 m of the down-ramp (base x
9.99 / −10.10, the last landings at step −1.0 / −1.9 cm forward with pitch 8.4 deg, −2.4 cm backward
with pitch 14.8 deg, `air0` +1.5 / +1.9). The stop-hold reports `slope +0.000`: the plane was dropped by
the first down-ramp stride (correct - it contradicts the level plateau plane by 2.6 cm) and *rebuilding*
it needs three agreeing samples, which a stop two strides later never supplies; the robot stands on a
5 deg descent with level references and a level contact normal and pitches over in six seconds. c4
stood only because its capped crest left the stop on the plateau. (3) **slope_10 lost its plane.** Read
at the end of the double support, the 0.10 m strides under the 0.20 cap did not build one: speeds ran
`slope +0.000` through the 0.5 and 0.8 rungs (c4's first-solve sample had it by the 0.5 rung), formed
it (+0.209) only at the last 0.2 rung and the stop, and survived with 21 roughness steps and steady
32.3 (c4 29.1); backward never formed it and fell at ramp → −0.8 (19.3 s, cap released to 0.44 with
nothing to hold it, v_err 0.40). By the end of a short double support the trailing foot is already
unloading (heel rising at 0.10 m separation the reading is a few millimetres off per solve, which on
a 0.10 m base is 0.03-0.05 of slope - exactly `slopeConsistency`). slope_about_face is the bright
spot: the plane formed (+0.205), **the stop stood for the first time** (ramp → 0 jerk 28.4, hold 0.67),
and the run fell 26.8 s in, in the w 0.5 turn in place (ramp → w jerk 93.9, pitch_pp 22.2; strides at
t 41.78 tilt −7.5 deg, t 42.5 step −4.1 cm with `tdref` +5.5) - the heading-frame gradient turning
with the robot, the known design limit, now actually reached → run 26. slope_back_slow was the best
yet (stop hold 0.58, slope −0.116 → −0.212).

**Run 25 G: a provisional plane, and the sample at the first settled solve.** Two changes in
`TerrainSpeedCap`, both tested in `terrain_speed_cap_test.cpp` and pinned by the contract test. (a) A
sample that contradicts the standing plane does not leave *nothing* behind - it becomes the plane,
provisionally (`slopeConsistent()` true, new `slopeConfirmed()` false): the references and the
contact normal follow the ground from the first stride onto it, not from the third. Three agreeing
samples confirm a plane as before, and only a confirmed plane drives the incline cap (`slopeTime_` is
refreshed only while confirmed), so a tile step - a provisional plane of 0.05 for one stride - is not
an incline; against a provisional plane the roughness step is the smaller of the raw step and the
plane residual, so the next tile step still reads as 1.5 cm, not 3. On slope_5 the first down-ramp
stride now plants a ~−0.08 plane and the stop stands on it; on slope_10 a plane exists from the first
double support with both feet on the ramp. (b) The sample is read at the first *settled* solve of the double support
- the feet's height difference unchanged within 0.5 mm from the previous solve (a foot descending at
the contactSync landing speed moves 1.2 mm per solve) - and only if none settles, at its end as in
`15ebee7`. A foot that landed is down and loaded at the first solves, which is the cleanest reading
and the one c4 had; a foot planned into the air is still descending there and is read only once it
has landed. One sample per double support; a standing double support still gives none.

Rebuild and re-run: `slope_5` both ways (baseline humanT25c5S5: the stops must stand - stop-hold
`slope` −0.08, not 0.000 - with the crest numbers of c5 kept), the four `slope_10` cases (baseline
humanT25c5S10: `slope` must be nonzero from the 0.5 rung in `speeds` and `backward` as in c4, the
stops stand, about_face reaches the turn), `terrain_strides` on all of them, and a flat `speeds` plus
`suite_mild` once (the provisional plane is new ground for tiles: the roughness trips should be
unchanged, and `plane active %` on tiles should be small).

**Run 25 G results (`186a2a5`, humanT25c6 vs humanT25c5).** Five of six runs survived, the stops stand
everywhere, and the one fall is the turn. slope_5: **both stops stand** on the first 0.3 m of the
down-ramp (forward stop-hold `slope −0.077`, backward `+0.090`; hold jerk 3.6 / 0.3), the crest kept
(ramp → 0.2 / hold 0.2 at 38.3 / 32.3 forward, pitch_pp 4.9 / 1.4), steady means 26.3 / 0.44 / 143.
The residual there is the first stride *down* off the plateau: it can only be planned at the
plateau's height, finds the ground 2-2.5 cm lower, and the foot descends at the contactSync landing
speed while the body goes on - forward t 51.93 step −2.0 cm with pitch 10.2 deg (stop transition
pitch_pp 10.7), backward t 51.43 step −2.5 with pitch 20.9 (the hold −0.2 segment at jerk 47,
pitch_pp 21.7, and the stop transition 19.4 - the same landing c5 took at 14.8 deg; the segment
boundary moved, not the event). The landings before and after it are clean (`tdref` −0.1, `air1`
0.0). slope_10 **speeds and backward both survived the whole script, backward for the first time**:
the plane from the first ramp stride (ramp → 0.5 `slope +0.144` / `−0.137`, confirmed +0.169…0.180 /
−0.174 from the hold), **one roughness step each** (c5 21), strides 0.13-0.14 m, steady 27.5 / 0.43 /
154 and 27.0 / 0.38 / 134 (c4 29.1 / 26.7), stops at hold 1.9 / 6.8 (the backward stand has a 0.14
lateral hf - watch), `tdref` mean +0.25 / +0.18, `air1` 0.00. slope_back_slow again the best (stop
hold 0.34, −0.173). slope_about_face: plane +0.142 → +0.185, **the stop stood** (hold 0.61), then the
turn in place at w 0.5 fell at 25.9 s exactly as c5 did (ramp → w jerk 123, pitch_pp 15; strides
t 41.28 r step +1.9 tilt −4.2 pitch 12.6, t 42.0 l step −7.3 `tdref` +8.1 `air0` +5.6 pitch 29.3). The
`guards-fail` verdict on S10 is that fall and the steady means it pollutes; against c5 it is falls
2 → 1. One thing to watch: the first transition out of the stand (ramp → ±0.2 on the flat approach)
is worse in five of six runs (42 vs 32, 41 vs 25, 34 vs 27, 39 vs 24, 26 vs 15) - the only change
there is that a flat stride's first (noise) sample now makes a provisional plane of millimetres, so
the flat approach takes the slope branch of the swing update instead of the flat one; run 26 gates
the branch on |gradient| ≥ 0.01, and a flat `speeds` against c4/c5 would settle it.

**Run 26: the plane in the world frame.** The slope was a scalar along the heading, sampled along the
heading, and the references planned every footfall on the track at one height: turning in place on
10 deg the feet straddle the slope sideways, the planned heights are wrong by ± stance width x
gradient (± 2 cm at 90 deg, the whole 3.5 cm at the landing t 42.0), the contact normal rotates with
the robot, and a sample taken sideways reads as a contradiction. Now (a) `TerrainSpeedCap` keeps a
2-D gradient (world xy): a sample is the feet's height difference over their planar separation
vector; three samples fit the gradient by least squares when their separations span the plane - the
two feet lead alternately left and right of the track, so straight walking does - and only the
component along their common line otherwise (a turn in place over a few degrees, the scalar unit
tests), keeping the rest of the standing plane; a single sample lays its provisional plane along the
heading when it has run along it (the stride's rise belongs to the stride, not the diagonal) and
along the separation otherwise; a standing plane is tested in height against any separation and the
incline cap reads the magnitude. Unit test: up a ramp, a 90 deg turn in place in six steps (plane,
cap and step count unchanged), across the slope (the plane unchanged), back down, off onto level
ground (one trip, provisional flat). (b) `planSlopeFootReference` takes the gradient, the base
velocity vector, the yaw rate and the base position: walking, the footfall is v x elapsed along the
anchor's track *plus the foot's own lateral offset from the anchor* (across a slope the two tracks
differ by stance width x gradient - new test, 3.5 cm on 10 deg); standing, each foot lands where it
is, swung about the base by the yaw rate until its touchdown (new test: a quarter turn by the
touchdown puts the foot on the plane's zero line, not at its current ± 1.76 cm). (c) The reference
manager feeds world sole positions and the heading to the cap, publishes the gradient itself for the
contact normal, keeps `terrain/slope` as the gradient along the heading (telemetry), gates the slope
branch on the gradient (nonzero across a slope where the heading component is zero) and treats a
gradient under 0.01 as flat (the flat-ground swing update; the first sample of a stand and the sole
noise of a flat stride no longer pick the slope branch). 25 contract tests OK; both C++ unit tests
pass with the bare compiler.

Rebuild and re-run: the four `slope_10` cases against humanT25c6S10 (**slope_about_face must survive
the turn**: strides during w 0.5 with `tdref` ~0, `tilt` < 3 deg, and `slope` turning from +0.18
through 0 to −0.18 across the about-face while `plane active` stays on), `slope_5` both ways against
humanT25c6S5 (unchanged numbers expected: straight walking is the same fit), and a flat `speeds`
against humanT25c4 or c5 (the first transition out of the stand; `terrain/slope` must stay 0.000).

**Run 26 results (`19847b5`, humanT26 vs humanT25c6).** **slope_about_face survived the whole script** -
the first time anything has turned in place on 10 deg: ramp → w 0.5 at jerk 29.8 (c6 123), the turn
hold 40.9 with pitch_pp 2.5 / roll_pp 2.1 (c6 fell at 572), `terrain/slope` sweeping +0.183 → +0.158
→ −0.009 → −0.164 → −0.168 as the heading turns through the fixed plane, the incline cap 100 % on
through the turn and only 2 roughness steps in the run; then back down at 0.2 (hold 38.2) and a
clean stop (0.10). Strides during the turn: `tdref` −1.0 … +0.9 against steps of −0.8 … −4.6 cm (the
feet moving across the slope as they turn), `tilt` ≤ 2.6 deg, pitch ≤ 2 deg - the yaw-rate footfall
is right to a centimetre. S10 overall: 0 falls, WINNER (steady 22.4 / 0.36 / 121 vs 57.2 / 0.97 /
178); speeds 26.0 (c6 27.5), backward 24.7 (27.0), back_slow 15.6. S5: 0 falls, steady 25.3 / 25.4 (c6
26.3 / 28.0), and the transitions out of the stand are back where they were (ramp → ±0.2 at 23.7 /
25.4 vs c6's 42.4 / 41.2) - the |gradient| < 0.01 gate was the right call; `plane active` on the
plateau is now blank (flat branch), as intended. slope_5 flat approach and the flat `speeds`
(humanT26F) run with `slope 0.000` and 0 terrain steps throughout (no flat baseline tag was found for
`compare_suite`; compare against an existing flat humanT24e / T25c tag).

Residuals, in order: (1) **the first stride down off a crest** - still the one event on slope_5:
forward t 51.43 step −1.4 pitch 3.2 (fine this time), backward t 51.43 step −2.6 with pitch 22.3
(stop transition 56.7 / 1.07, the `guards-fail` on S5). It cannot be planned blind, and with
`lateWindow 0` the foot goes into planned stance 2.5 cm above the ground and the body pivots onto it
(the run 23 B decision; the late half is destructive on tiles). A fix would have to be specific to
this case - a foot still > 1 cm in the air at its planned touchdown while the plane has just been
contradicted downwards - not a general late hold. (2) S10 `speeds` ramp entry took 4 roughness
trips at jerk 54 / roll_pp 5.5 (c6 1 trip, 34); the about_face entry took 2 at 32. Run-to-run so far;
watch. (3) The backward slope_10 stand has a slow lateral sway (stop hold jerk 5.4 / 6.8, lat_hf
0.12-0.14, both c6 and here). (4) The provisional plane and the 2-D fit have not been run on tiles
since `186a2a5`: `suite_mild` both ways against the humanT24e / T25c tile tags before anything ships.

**Run 26 M (`19847b5`, humanT26M on `suite_mild` vs humanT24eM): the plane does not belong on tiles.**
`speeds` survived (steady 35.1 / 0.58 / 190 vs T24e's 36.7 / 0.68 / 206) but `backward` **fell at 40.8 s** -
standing, 0.8 s after the script's last knot, trunk tilt 0.81 - and the transitions were worse (jerk max
78.5 vs 60.1, the −0.5 → −0.2 ramp). The `slope` column tells why: on a flat tile field `terrain/slope`
read +0.010 … +0.038 and −0.049 in nearly every segment, −0.058 in the `speeds` stand (with the incline
cap on, `100 % @ 0.30`), +0.023 in the stand that fell. Three things leaked: (1) every tile stride
contradicts the provisional plane the previous stride laid, and each contradiction laid a new one - a
0.05 plane per 1.5 cm step over 0.3 m, the references tilted 3 deg a new way at every landing; (2) three
samples against two parameters leave one residual degree of freedom, and with a centimetre of tolerance a
tile field passes that about every other stride - a replay of the suite's field through `TerrainSpeedCap`
(feet 0.2 m apart, 0.14 / 0.22 / 0.30 m strides, both directions, three lateral offsets against the 0.5 m
tile rows) had a plane of |g| ≥ 0.03 applied on 45-95 % of strides and *confirmed* on 15-27 of 40; (3) a
stop's closing step, 8 cm along the heading, turned a tile edge into a plane of 0.19 and the stand took
it. (Not tested on tiles since `186a2a5` made the first contradicting sample a plane - humanT25c3M, the
last tile run, still zeroed the plane on disagreement.)

### Run 27: rough ground has no plane

`TerrainSpeedCap` (no config change; humanT25c.yaml is the recipe):

- **Two contradictions in a row are rough ground**, not a second new plane: no plane (level references, the
  raw step as roughness - the run 24 E behaviour) until a sample agrees with the plane the one before it laid
  (two samples, at half the tolerance) or four confirm one. Leaving rough ground puts one contradiction on
  the count, so the next one is rough at once; agreeing samples work the count off one at a time. A crest
  is one contradiction and then agreement, so ramp → plateau → ramp costs nothing: the plateau and the
  down-ramp still get their provisional plane from the first stride on them.
- One contradiction is rough ground too when a raw step (a step on rough ground) was seen within
  `holdSeconds` before the double support, or when the sample's base along the heading is under 2 x
  `slopeMinSeparation` (0.16 m): a closing step or the feet side by side cannot lay a plane alone (they can
  still agree, contradict, pair and confirm). The 0.14 m strides under the 0.2 m/s cap are under that too:
  a ramp entered at 0.2 m/s gets its plane from the second stride, not the first.
- **Four samples confirm** (two residual degrees of freedom when walking straight), and the sample window
  restarts at a contradiction: with the old samples kept, the four-sample fit absorbed the first stride off
  a crest (1.4 cm over 0.26 m) into the lateral component and stood on the down-ramp with a "confirmed"
  −0.02 for −0.087.

Replay of the suite's tile field through the class, same 18 cases: a plane of |g| ≥ 0.03 applied on **5 %**
of strides (max 15 %, |g| ≤ 0.1, mostly one stride), confirmed ≥ 0.01 on 10 %, the rest rough or level.
Replay of a slope_5 profile: entry plane from the first ramp stride, confirmed at the fourth; plateau and
down-ramp planes from their first stride; a stop one stride onto the down-ramp stands on the provisional
plane (−0.054 … −0.087 depending on where the straddling stride fell) with the closing step agreeing.
Unit test blocks "Rough ground (run 27)" and "A stop on tiles (run 27)"; the run 25 / 26 blocks re-timed for
four samples.

What this costs on the slopes, to watch in the rerun: the incline cap arrives one stride later (fourth
sample); on slope_10 entered at 0.2 m/s (0.14 m strides) the references follow the ramp from the second
stride; a stop whose last full stride straddled the crest stands on that stride's plane rather than a
refit. Rerun: `suite_mild` `speeds` + `backward` (humanT27M vs humanT24eM: 0 falls, `slope` ±0.000 or
blank almost everywhere, holds within T24e's), then `slope_10` and `slope_5` all scripts against humanT26
(nothing should move but the cap timing), then flat `speeds`.

**Run 27 results (`9466193`, humanT27 vs humanT24eM / humanT26).** **Tiles: 0 falls** in `speeds` and
`backward` (humanT26M fell standing at 40.8 s). Walking on the field the slope read ±0.004-0.019 (T26M:
0.010-0.058) and the cap was the roughness cap at 0.50 / 0.20 - the T24e behaviour. The stands still
took a plane from the last stride, +0.032 (`speeds`) and +0.052 (`backward`, two consecutive 1.4 cm
up-steps over 0.27 m, paired at half tolerance; the closing step's predicted rise of 4 mm over 8 cm is
under the 1 cm floor, so it agrees with anything): both stands survived, the `backward` one with jerk
13.3 / acc_hf 0.11 against T24e's 2.0 / 0.005 - open. Guards: `v_err_max` 0.336 (limit 0.326) from the
+0.8 hold, which hit a 2 cm step and walked at 0.2 for the hold (T24e 72 % capped there too); arm acc
1.81 vs 1.46 - the same field, different footfalls, one run each. **slope_10: winner** against humanT26S10
(transition jerk max 54 → 41, everything else within noise; about-face +0.159 → +0.002 → −0.161 as
before; slope_back_slow 80 % @ 0.21, −0.131, same). **slope_5: 0 falls**; the plateau stand after
`speeds` is now flat (slope 0.000, cap 0 %: T26 held the ramp's confirmed 0.087 through it); the
`backward` stop one stride onto the down-ramp stands on the provisional plane +0.090 (true 0.087) with
jerk 27 / acc_hf 0.45 (T26: 57 / 1.07) - and the first down-ramp stride still pitches 22° (pitch_pp 22.1
in the −0.2 hold; T26 had it at the stop). The predicted cost shows: the incline cap lands one stride
later (`speeds` entry ramp → 0.5 at 0.23 mean vs 0.32). Guards: `solve_hz` 36.5 (machine load, MPC at
274 % utilisation) and arm acc 1.195 vs limit 1.193.
**Flat (humanT27F vs humanT26F):** slope 0.000 in every segment, cap 0 %, no terrain steps; "no gain",
all metrics within noise of T26F (steady jerk 38.3 vs 39.5, transition jerk max 57.0 vs 66.2).

That closes the ladder for the humanT25c recipe on `9466193`: flat unchanged, suite_mild 0 falls (the
T24e behaviour plus a plane in the stands), slope_5 0 falls, slope_10 0 falls and a winner. Open: the
crest-down first stride on slope_5 (22° pitch), the stand-on-a-tile plane (≤ 0.05, survived twice).

**Shipped (run 27).** `config/g1/ros2_controllers.yaml` now carries the humanT25c recipe:
`groundHeight.useEstimate true`, `followSlope true`, `terrainSpeedCap.enabled true` (the block's
tiers unchanged), `contactSync.heightThreshold 0.01 / descentVelocity 0.05 / blockedHeight 0.01`,
`swingTrajectory.touchDownVelocity -0.15`. Shipped G1 = humanUB4 + lift-off end window +
contact-synchronised touchdown + the terrain recipe. `config/tuning/humanT25c.yaml` is now identical to
the shipped file but for the suite's `diagnostics.trackingRate`; new candidates regenerate from the
shipped file as before. The flat suite baseline for later runs is humanT27F.

### Run 28: the probe - a foot that has not found the ground keeps looking

The one near-fall left on the ladder: the first stride down off the slope_5 crest, pitch 22° in both
humanT26S5 and humanT27S5 `backward` (and 3-22° forward, run to run). Mechanism, from the plan's side:
on the plateau the plane is flat, so the swing targets the plateau height; the ground is 1.4-2.6 cm
lower. The foot reaches its target at the planned touchdown still moving at the swing's end velocity
(−0.11 m/s) - contactSync's velocity rule correctly calls that `Descending`, not landed - and with
`lateWindow 0` the schedule switches anyway: the plan loads a foot 2.6 cm in the air and the body
pivots onto it until the foot hits. Tiles have the same event at 1-2 cm and survive it; the crest is
the same thing at the size that does not.

Why not the late half: run 23 B showed it destroying the tile gait, and the reason was a dead band -
a sole *stopped* 2-10 mm above the plane was neither landed nor blocked, so it was held while pressed
on the tile and the re-stretched spline lifted it again. `heightThreshold 0.01` (T23d, shipped) closed
the band: after the planned touchdown every stopped sole is now landed (on the plane within 1 cm, or
blocked ≥ 1 cm above the finished plan). What remains not-landed there is exactly a sole still going
down. The run 26 note asked for a rule "specific to a foot still in the air at its planned touchdown
while the plane has just been contradicted downwards"; the first half of that is the whole of it - the
contradiction comes from this very stride and cannot be known yet.

`contactSync.probeWindow` / `probeDescent` (candidate `humanT28.yaml`: 0.3 s, 0.15 m/s; off in the
shipped file):

- a foot past its planned touchdown that is still descending faster than `descentVelocity` has its
  touchdown held, `holdStep` at a time, up to `probeWindow` after the planned time - **only while it
  descends**; a stopped sole is landed or (velocity unknown) loaded where it is, never held;
- unlike the late half, which squeezes the following double support down to `minPhaseDuration`, a probe
  hold **slides the rest of the schedule** with the touchdown: the step simply takes longer, the double
  support and the other foot's swing keep their lengths (a 2.6 cm drop at 0.11 m/s needs 0.24 s; the
  0.2 m/s double support is 0.18 s);
- the reference manager lowers the held foot's touchdown target by `probeDescent × (hold so far)` in
  the planner update of the same solve (flat and incline paths), so the swing keeps going down instead
  of hovering at the plane the way a re-stretched spline alone would;
- the hold ends when the sole stops (landed on the lower ground - the plan loads it there, the ground
  estimate walks down at `maxStepPerSolve`) or when the window is used up (a hole: loaded where it is).

Telemetry: `contact_sync/probed` (solves held by the probe), `contact_sync/probe_depth` (the current
lowering [m]); the suite line gets `probed N probe_depth_max 0.0xx`. Unit tests in
`tests/contact_sync_test.cpp` ("Probe (run 28)": the crest, a stopped sole, unknown velocity, a hole,
and the late half proper still eating the double support).

Expected on the ladder: slope_5 `backward` crest-down pitch well under 22° with `probed` > 0 and
`probe_depth_max` ≈ 0.015-0.026 at that stride; slope_10 the same at its crest; tiles: `probed` > 0
on every lower-tile landing (1-2 cm, 0.1-0.15 s each) - the risk is there, the gait on tiles becomes
a gait of variable step time; flat: `probed 0` and nothing else moves. Run: `suite_mild` first.

**Run 28 A results (humanT28, code `3dd4fd7`).** slope_5 did what the probe was built for: `backward`
crest-down pitch_pp 22.08 → 5.0 (ramp → −0.2) / 2.44 (hold −0.2), `probed 8`, `probe_depth_max 0.009`,
steady unchanged (25.5 / 0.425 / 144 vs 27.6 / 0.441 / 147). It also made two things worse. **Tiles
(humanT28M suite_mild): two falls** - `speeds` at 13.5 s in "hold +0.5", `backward` at 22.9 s in
"ramp → −0.5" - `probed 12 / 17`, depth 0.021 / 0.014, and the decisive symptom: the plan's step clock
(`step_t` from `plan_mode`, single-support starts) read 0.40-0.45 s from the moment probing started
against the law's 0.72 s, step_l 0.17-0.20, jerk ≈ 50 for ten seconds of walking before the fall. A
probe can only lengthen a step; `plan_mode` showing *more* single-support starts means the published
mode flickered swing → stance → swing inside each probe. That is the hold's size: a held event is
pushed `holdStep` = 20 ms past the solve time, but the schedule a solve builds is published when the
solve ends and used until the next one is - on a solver at 50 Hz effective (the `solve_hz` guards fail
on this machine under load) the event is already in the past when the whole-body side reads it, so
the controller loads the foot the plan still swings, the next solve pushes it ahead again, and so on
every probe; on tiles every lower-tile landing is a probe. The late half of run 23 B had the same
20 ms push, which is at least part of why it "held and lifted". **slope_5 stop on the ramp:** the
final "ramp → +0.0" of `speeds` pitched 30.98 (jerk 66.5, tau_rate 269, `probe_depth_max 0.036`, i.e.
a 0.24 s hold), `backward` stop 8.33 - the last touchdown before the stand was probed, holding the
robot on one leg while it decelerated; guards failed on transition jerk 42.4 → 66.5 and tau_rate.

**Run 28 B (code, same `humanT28.yaml`):**

- a held event outlives the policy that carries it: the reference manager raises `holdStep` to three
  measured solve periods (capped at 0.1 s; 30 ms at 100 Hz, 60 ms at 50 Hz), and a held foot that
  lands is synchronised whatever its lead (the early window no longer caps it);
- on landing, the part of the push the foot did not use slides back, so the stride after a probed
  touchdown keeps its planned double support and swing (the step is longer by exactly the hold);
- a probe needs the sole **at the plane** and descending (the `Descending` landing - a sole still
  above the plane at its planned time is a late swing, loaded as before) and **a stride to follow**
  (the phase after the touchdown's double support is a single support): the last touchdown before a
  stand is loaded where it is;
- state is now `ContactSyncHold {origin, probing}` per foot; unit tests add the slow-solver landing
  (lead 0.065 > earlyWindow, the un-slide: DS 0.1 again), the unheld foot still bound by the early
  window, and the stop schedule.

Expected: tiles back to `step_t 0.72` with `probed` > 0 and no falls (if `step_t` still collapses
with `probed` > 0 the flicker has another source and `policy_t0` in the tracking stream will show
the policy age); slope_5 crest-down stays ≈ 5°, the stop segments back to T27S5 (transition jerk ≤
42, `probe_depth_max` ≈ 0.01-0.03 only mid-run). Order: `suite_mild`, then `slope_5`, then flat and
slope_10.

**Run 28 B results (humanT28, code `6bc5a6a`) - the probe is parked.** Four runs, four falls, all
inside a probe: tiles `speeds` at 3.2 s (the very first "ramp → +0.2", `probed 9`, depth 0.032),
tiles `backward` at 21.5 s (hold −0.8, `probed 11`), slope_5 `speeds` at 29.8 s and `backward` at
30.1 s - both at the **top** crest of the ramp (z ≈ 1.0-1.25, slope 0.068 → plateau), `probed 4 / 7`,
depth 0.028 / 0.032, leg_jerk 3800-4500 at the fall. Everything the probe did not touch is T27:
slope_5 steady 25.4 / 0.427 / 145 vs 27.6 / 0.441 / 147, tiles `backward` down to −0.5 within 10 % of
humanT27M. The MPC ran at 41-44 Hz (utilisation 230-245 %) in every run, as in the baselines.

Reading. The top crest is the probe's "right" case - the plane says +0.087 and the plateau is lower -
and T27 walks it at jerk 42 by simply loading the foot at the planned time; with the hold it falls. So
the mechanism is wrong, not the gate. Two reasons, both the loop's latency: (1) at 42 Hz a solve's
schedule reaches the whole-body side ≈ 25 ms after its initTime and is used for ≈ 25 ms more, so a
hold that stays ahead of the policy is ≥ 3 periods = 70 ms (what 28 B sets), i.e. heldBy starts at
0.07 s and the target is 1 cm below the plane in the first solve and 3 cm by the third; (2) the gate
"within 1 cm of the plane and still descending at the planned time" is the last 10-90 ms of *every*
swing (the real foot lags the spline by a few mm), so most probes fire on ordinary landings - the foot
touches within a few tens of ms, and until the pulled-back event has made it through the pipeline
(two more periods, ≈ 50 ms) the whole-body side tracks a swing spline 1-3 cm *below the ground* with
the plan's centre of mass in single support. That is the leg jerk and the fall; the 20 ms push of 28
A was half-wrong in the other direction (the WBC loaded the foot the plan swung) and half-worked. A
schedule-level probe cannot be made shorter than two solve periods, and at this solve rate two
periods are the whole event. Run 28 A's crest-down improvement (22° → 5°) is real but came with that
flicker, which is not a thing to ship.

Decision: `probeWindow` / `probeDescent` stay in the code and schema (off), `humanT28.yaml` is
retired, the shipped config remains the run 27 recipe (T25c + `trackingRate 500`). The run 28 B code
(hold ≥ 3 solve periods, un-slide, stride gate, `Descending`-only) is the correct form of the schedule
probe if it is ever revisited at a 100 Hz solver. What would address the crest residual without
touching the schedule: a whole-body-side rule at 500 Hz - a foot the plan has in contact whose
measured sole is still descending and above the estimated ground gets its wrench zeroed and its swing
reference continued downwards until contact, with the plan's schedule left alone (the body does not
pivot on a point in the air; nothing has to travel through the solver). That is a design for a later
run, not a tuning item.

### Run 29: the touchdown search - the probe moved to where the measurement is

The run 28 post-mortem left one fact: a foot that reaches its planned touchdown still moving down is not
on the ground, and the right reaction cannot travel through a 42 Hz solver. The whole-body layer runs at
500 Hz on the measured state and already decides, every tick, which feet are contacts. So the rule
moves there (`control.wholeBody.searchWindow`, candidate `humanT29.yaml` = the shipped recipe +
`searchWindow 0.3`; schema and shipped G1 block off):

- at the tick the plan switches a foot to contact, if its measured sole still descends faster than
  `searchLandedVelocity` (0.05 m/s, contactSync's `descentVelocity`), the layer **keeps it a swing
  foot**: no wrench, no stance rows, the base task realised on the other foot alone (the QP's
  dynamics rows are then true - no fictitious reaction, so the body does not pivot on a point in the
  air), and the swing task drives it **down at `searchDescentVelocity`** (0.15 m/s, the swing's own
  touchdown velocity; a velocity target, not a position below the ground to overshoot into) at the
  plan's horizontal foothold;
- the search ends when the sole stops (landed, on whatever it found - a lower tile, the ramp below
  the crest), or `searchWindow` after the switch (a hole: loaded where it is), or when the plan lifts
  the other foot (the body needs a foot); it never restarts within the same contact phase and never
  runs on both feet;
- while a foot searches the layer's torque carries the tick (`contact_alpha 1`: the plan's torque is
  the one that loads the airborne foot); when the search ends the **contact-switch fade restarts** at
  that tick - the real touchdown - so the plan's torque carries the landing over `contactBlendSeconds`
  as at every other switch;
- the estimator's contact flags get the searching foot as in the air;
- **the plan and its schedule are untouched**: contactSync's early half still pulls early landings,
  the probe stays off.

Ordinary touchdowns do not search: by the time the plan switches, the sole has stopped (the early half
pulled the event to the landing) or is within its last millimetres and stops within a tick or two -
a search of 2-10 ms, which is the layer not loading a foot 2 ms before it is down. The crest-down
stride (2.6 cm at 0.11-0.15 m/s) searches for ≈ 0.2 s on one leg; the question run 29 answers is
whether the layer can hold the body on the stance foot for that long with the plan's double-support
accelerations as the target. Telemetry: tracking `wbc/search` (0 none, 1 left, 2 right), solver
`wbc/search_ticks`; the SUITE line gets `search ticks N searches M longest X s`. Unit test
`testTouchdownSearch` in `tests/whole_body_feedback_core_test.cpp` (crest, ordinary landing, hole,
other foot lifted, unknown velocity, off, reset).

Expected: tiles - `searches` ≈ the number of lower-tile landings, `longest` 0.05-0.15 s, no change
to `step_t` (the plan is not touched) and jerk within T27M; slope_5 - crest-down `backward` pitch_pp
22 → < 10 with one search of ≈ 0.2 s there, the stop segments unchanged; flat - searches of a few ms
at most. Order: `suite_mild`, `slope_5`, then flat and slope_10.

**Run 29 A results (humanT29, code `abe4830`).** slope_5: 0 falls and **the crest residual is gone** -
`backward` crest-down pitch_pp 22.08 → 1.74 (ramp → −0.2) / 1.41 (hold −0.2), with 4-6 searches per
run of at most 0.034-0.054 s; steady identical to T27S5 (25.4 / 0.428 / 144 vs 27.6 / 0.441 / 147),
v_err_max 0.196. One guard a hair over: transition_tau_rate_max 192.7 → 221.9 (limit 221.6), from the
`speeds` stop, which this time fell on the down-ramp (slope −0.072, z 1.224) instead of the plateau
(T27: slope 0, z 1.265) - a different stop, not the search. Tiles: `backward` survived with better
numbers than T27M in most segments (steady jerk 33.5 vs 40.2; 14 searches, longest 0.046 s); `speeds`
walked the first three speeds *better* than T27M (hold +0.5: 39.3 / 0.743 vs 59.5 / 0.931) and fell
at 21.0 s in hold +0.8 (cap 0.44) with `searches 9 longest 0.232 s`. The long one is the fall: a
search that lasts 0.23 s is a foot that did not find a tile 1-2 cm down at 0.15 m/s (0.13 s); it was
hovering. The posture task explains it - during a search the layer's joint PD (jointKp 100 toward the
plan's configuration, and the plan has the leg in its *landed* pose) pulls the leg back up while the
swing task (weight 5, three rows) pushes it down; the foot creeps at 0.05-0.1 m/s just above the tile,
still "descending" by the rule, until the plan lifts the other foot, the search ends, and the foot is
loaded in the air - the old pivot.

**Run 29 B (code, same `humanT29.yaml`):** a searching leg is let go of by the posture task - its
joints (the chain between the base and the contact frame, found once from the model) track the plan's
acceleration only, at 1 % of their weight, so the swing task's descent is unopposed. Expected: tiles
`longest` ≤ 0.15 s and no fall at +0.8; slope_5 unchanged.

**Run 29 B results (humanT29, code `d1f85b0`).** The hover is gone: tiles `longest` 0.062 / 0.088 s
(was 0.232), slope_5 0.042 / 0.042 s. slope_5: 0 falls, crest-down 1.66 (`backward` ramp → −0.2),
steady identical to T27S5; the end of `backward` (hold −0.2 on the far plateau edge and the stop on the
down-ramp) pitched 11.9 (29 A: 1.4, T27: 22) and tau_rate 276 at the ramp → −0.2 transition - rougher
landings than 29 A. Tiles `speeds`: +0.2 to +0.8 all better than T27M (hold +0.8: 51.6 / 0.827 /
v_err 0.11 vs 75.9 / 1.393 / 0.34 - the first clean 0.5 m/s on tiles), then a fall at 28.8 s in the
deceleration "ramp → +0.2" (cap 0.24), no long search near it; `backward` survived, the middle segments
rougher than 29 A (hold −0.5: 60.5 / 0.978 / tau 331 vs 36.4 / 0.595 / 226).

The rougher landings are 29 B's own doing: with the leg freed from the posture task, the three linear
rows of the swing task leave the ankle (and the leg's sixth degree of freedom) unconstrained - the foot
reaches the ground on whatever orientation it drifted to, an edge first. **Run 29 C:** while a foot
searches, a sole-orientation task (the angular rows of the foot Jacobian, plan orientation and
angular velocity, `swingKp` / `swingKd`, weight `swingWeight`) is added, so the searching leg has six
task rows and the posture may be let go of without the foot rolling. `fall_anatomy.py` now shows
`wbc/search` and the fade alpha in the timeline and lists the searches in the window (start, end,
duration, foot, mode after, true pitch) - run it on `humanT29bM__speeds` to see whether the 28.8 s
fall sits at a search end, a fade restart, or neither.

**Run 29 C results (humanT29, code `02e0787`).** slope_5 is the cleanest run of the series: 0 falls,
steady 25.7 / 0.420 / 145 (T27S5 27.6 / 0.441 / 147), crest-down 2.26, the `backward` stop 1.42 (29 B:
11.9); the sole task did what it was for. The one guard is the down-ramp `ramp → −0.2` tau_rate 228
(limit 221.6). Tiles: `backward` landings recovered from 29 B (hold −0.5 36.6 / 0.603 / 233 vs 29 B's
60.5 / 0.978 / 331, T27M 47.5 / 0.739 / 197) - and then BOTH scripts fell, again on deceleration ramps
(`speeds` 24.0 s in ramp → +0.5 after hold +0.8, `backward` 28.4 s in ramp → −0.2), each with a
`longest` search of 0.23 s. Three runs, three tile falls, all on slow-downs: 29 A 21.0 s (0.232 s
search), 29 B 28.8 s, 29 C 24.0 / 28.4 s (0.234 / 0.230 s).

0.23 s is not a number the search chose: at 0.45–0.5 m/s the continuous gait's double support is
0.25 s (`doubleSupport: [0.25, 0.25, 0.12, 0.09]` at the speed knots). The longest searches ran the
whole double support and were ended by the "other foot lifts" rule - the foot was still coming down,
in the air, when it became the only support. At 0.15 m/s a search covers 3.5 cm in that time. Why
would a foot be that far up at the plan's switch? Slow-downs re-tile the gait to longer steps and a
longer double support from the next boundary: the switch to contact moves EARLIER relative to the
swing that is already in flight, so the foot is switched while still descending several centimetres
above the plane. Speed-ups move it later (the foot has landed: no search) - which is the asymmetry
behind "always on a deceleration ramp". And the search then BRAKED the foot: the `swingKd` target of
−0.15 m/s is slower than a mid-descent swing, so a foot that would have reached the ground on its own
was slowed to the search velocity. Without the search (run 27) the plan wrench slammed that airborne
foot down in a few tens of milliseconds - rough, but inside the double support.

**Run 29 D (code + `humanT29.yaml`).** The search's descent target is (a) never slower than the
sole's own velocity at the switch (latched when the search begins; parameter-free), and (b) grows with
`control.wholeBody.searchDescentAcceleration` (new, 0 = off and the shipped default; 1.5 m/s² in
humanT29.yaml): from 0.15 m/s the target is 0.30 after 0.1 s, 0.45 after 0.2 s, 7 cm covered inside a
0.23 s double support, 3 cm inside the 0.12 s one at 0.8 m/s. The 1–2 cm tile steps still get the
gentle 0.15 m/s (found in < 0.13 s). Expected: tiles no longer fall on the slow-downs, `longest`
well under the double support; slope_5 unchanged (its searches are 0.04–0.05 s). If a 0.23 s search
remains, the foot is not where the kinematics think it is - then `fall_anatomy.py` on the bag (search
list + the timeline's feet z) decides, not another parameter.

**Run 29 D results (humanT29, code `57cf035`).** Tiles `speeds` SURVIVED - the first full tiles ladder
with the search on: `longest` 0.024 s (18 searches), hold +0.8 62.1 / 1.236 / 338 vs T27M's 75.9 /
1.393 / 347, the slow-downs walked (ramp → +0.5 30.0 / 0.618 / 168 vs 36.5 / 0.595 / 208). slope_5
`speeds` is the cleanest run of the series (steady 24.6 / 0.422 / 149, one search of 0.03 s, stop 1.5°).
Two new falls: tiles `backward` at 34.5 s in `hold −0.2` after the −0.5 → −0.2 slow-down (`longest`
0.148 s), and slope_5 `backward` at 35.9 s in the final stop `ramp → 0.0` with a **0.25 s search**.
Tiles `speeds` also opened with a 39° pitch swing in the first `ramp → +0.2` (jerk 106, arm_acc 8.6)
that 29 C did not have (11.8°).

The 0.25 s search on slope_5 cannot be a foot looking for the ground: with the 1.5 m/s² ramp its target
reached 0.52 m/s and the "descent" integrates to 8 cm on a smooth 5° ramp whose plane the plan knew to a
centimetre. A sole that the kinematics report descending for a quarter second while it is on the ground
means the measured sole velocity is wrong - and the only thing in it that is not a joint encoder is the
estimator's base velocity, which during a search is anchored on the OTHER foot alone (the searching foot's
contact flag is cleared). The search then drives the "descending" leg into the ground at a growing
velocity target: the leg extends, levers the body up on that side, the anchor foot unloads, the estimate
drifts further, the "descent" continues - positive feedback that 29 D's acceleration made fatal where
29 C's constant 0.15 m/s had merely been rough (the 29 B/C stop pitches of 12°). The same loop is the
likely 29 D tiles `backward` fall (0.148 s) and the first-step 39° pitch.

So the search decision is unsafe whenever its own action can corrupt the measurement it is decided on.
The next change is not a parameter. Before choosing between (a) deciding "descending" on the foot's
velocity relative to the base plus the estimated base velocity only while the estimator's anchor foot
carries load, (b) a hard depth bound - the search ends, loaded where it is, once the measured sole is
more than N cm below the plan foothold, so the loop cannot run away - and (c) ending the search when the
estimator's base velocity disagrees with the plan's by more than the search velocity, the bags decide:
`fall_anatomy.py` now prints, per search, the foot's obs z − plan z and vz at start and end and the
estimated vs TRUE base vz at the end. Run it on `humanT29dS5__backward` and `humanT29dM__backward`.

**Run 29 D anatomy (the two `backward` bags).** slope_5, the 250 ms search: left foot, switched at
51.43 at z −0.3 cm - the height the right foot had landed at 0.7 s earlier and been "landed" in 16 ms.
It ran the whole double support and was ended by the right foot lifting. Through it the sole read vz
−0.20 → −0.14 while its target grew 0.20 → 0.57 m/s: the foot never followed the push. A free leg with
the posture released follows a `swingKd` 20 target in ~50 ms; one sitting at a third of it for 250 ms
is standing on something. The left leg never appears in the top-3 torques (all right knee / hip -
unloaded, not pushing) and the estimated base vz lagged the true one by 0.08 m/s at the end - more than
`landedVelocity` - which is how a sole on the ramp reads "descending" for a quarter second: the search's
own action (one leg unloaded, the body on the other) disturbs the estimate the search is decided on.
Tiles: zero searches in the window; the right foot stopped at z 3.3 cm 50 ms before the switch (a 3.3 cm
tile, not air) and the fall starts at the switch with the right ankle pitch saturated (50 Nm, 0.32 rad)
and a planned CoP 20 cm behind the foot - an edge landing, a tiles residual, not the search.

**Run 29 E (code, same humanT29.yaml).** A search is an experiment and its readout is whether the sole
follows the push: 60 ms into a search (three `swingKd` time constants) a sole achieving less than half
the descent target is blocked - landed where it is, whatever its velocity reads (`searchBlocked`,
`kBlockedAfter 0.06`, `kBlockedFraction 0.5`, no new parameters). On the 29 D stop this ends the search
at ~0.1 s (0.17 of 0.35 m/s) inside the double support; a foot truly in the air (the crest) follows the
push and keeps searching until the ground stops it. The 1.5 m/s² ramp stays: it is what makes "not
following" visible against a constant 0.15 m/s target.

**Run 29 E results (humanT29, code `86e7d7a`).** slope_5: both scripts survive with NO guard failure -
the first time with the search on. Steady 25.3 / 0.418 / 144 (T27S5 27.6 / 0.441 / 147), crest-down
`ramp → −0.5` pitch_pp 2.12 (T27 ~22), the `backward` stop 4.3°, `hold −0.2` on the far edge 27.7 /
0.475 / 171 vs T27's 51.4 / 0.841 / 218, `longest` 0.024 / 0.044 s; compare says "no gain" only because
the primaries are not 10 % better. The blocked rule did what the anatomy said it would.
Tiles: both scripts fell (hold +0.8 at 20.0 s, hold −0.5 at 27.8 s) - steady segments this time, short
searches (0.042 / 0.062 s) - and the segments before the falls were rougher than 29 D (hold +0.5 73.3 /
0.887 / tau_rate 428; 29 D 52.0 / 0.851 / 347; T27M 59.5 / 0.931 / 300; pitch_pp 11.9). Five search runs
on the tiles, five with falls, while the T25c/T26/T27 line walked them; hold +0.5 tau_rate across A–E:
300 (T27) → 323 → 342 → 347 → 428. The long search is gone, so what the tiles pay for is what a search
does on every touchdown it fires on (8–18 per script on tiles, 5–7 on the slope): the plan wrench
dropped on that foot, the estimator's contact cleared, the fade restarted when it ends. Which of the
three - or whether the falls are the tiles' edge-landing residual with the search only changing where
the feet land - is a bag question (`fall_anatomy.py` on `humanT29eM__speeds` and `humanT29eM__backward`),
not another code iteration.

**Run 29 E anatomy (the two tiles bags).** Neither fall is a search event. `speeds` hold +0.8: last
search 0.7 s earlier (38 ms, landed); the fall starts at the 31.49 landing - left foot switched at z
1.8 cm already stopped (a 1.8 cm tile, it stays there through the fall) and the plan gives it 44 N at
+20 ms, then under 20 N, while the body runs forward over it (base ahead −0.7 → 12.4 cm), the rear
foot's planned CoP out to 11.4 cm, its ankle pitch saturated, pitch 1.2 → 9.7° in 100 ms. Cap in the
segment 100 % at 0.36 (from 0.50). `backward` hold −0.5: one 26 ms search 1.4 s earlier; the fall
starts at the 37.26 landing - right foot at z 2.5 cm, stopped, and the plan's wrench on it at +20 ms is
−266 N with a 3.2 cm base-x plan jump and a 0.17 rad hip-yaw command step; the same picture as 29 D's
backward fall (3.3 cm tile, CoP −20 cm). Cap 100 % at 0.17.

The tiles falls are high-tile landings (1.8–3.3 cm) after which the plan's wrench on the new foot is
wrong - under-loaded forward at 0.8 m/s, negative / discontinuous backward - each with the terrain cap
stepping the command down hard at that moment. With 29 A–D's falls all on commanded deceleration ramps,
the series' tiles failure mode is "decelerating on tiles", not the search. Open: whether the search
makes these landings more likely (hold +0.5 tau_rate 300 → 323 / 342 / 347 / 428 across T27 and 29 B–E
says the search runs arrive at them rougher) or T27M's single clean tiles run was partly luck - a
search-off rerun on the tiles (humanT25c.yaml, the T27 recipe) calibrates that before anything else is
changed. Standing result: the search (29 E) passes every slope_5 guard and removes the crest residual;
it stays off in the shipped G1 config until the tiles question is settled.

**Calibration: humanT27Mb (the T27 recipe, search off, tiles).** `speeds` survived; `backward` FELL at
39.2 s - in the final `hold +0.0`, standing still after the stop (pitch_pp 65, roll_pp 129, cap 100 %
at 0.48): the stand-on-a-tile residual that took humanT26M at 40.8 s and that humanT27M "survived twice".
Pre-fall segments vs humanT27M: hold +0.5 46.3 / 0.893 / 278 (T27M 59.5 / 0.931 / 300), hold +0.8
59.4 / 1.031 / 339 (75.9 / 1.393 / 347), hold +0.8 → +0.5 62.1 / 1.224 / 294 (35.1 / 0.568 / 241) - the
same field, different footfalls, ±30 % between two runs of one recipe.

So the tiles are not a search problem: the search-off recipe falls there too (1 of 2 runs, at the stand),
in a third place. The tiles have two residuals of their own - the stand after stopping (plane from the
last stride; T26M, T27Mb) and the high-tile landing under a cap-driven deceleration (29 D/E) - and both
are plan-side. The search's tiles cost is real but modest and inside the run-to-run spread: hold +0.5
tau_rate 323 / 342 / 347 / 428 (29 B–E) vs 300 / 278 (T27M / T27Mb).

**Verdict on run 29 (A–E).** The touchdown search at 29 E - window 0.3 s, descent never slower than the
sole arrived and growing 1.5 m/s², the searching leg free of the posture task with its sole held at the
plan orientation, a sole that does not follow the push landed where it is - passes every slope_5 guard
and removes the crest-down residual (first down-ramp stride pitch 22° → 2°), and is no worse in kind on
the tiles than the recipe without it. To ship it in the G1 config the ladder has to close: flat
(humanT27F) and slope_10 (humanT27S10, `speeds backward slope_about_face slope_back_slow`) with
humanT29.yaml, 0 falls and inside the guards. Then `searchWindow 0.3` / `searchDescentAcceleration 1.5`
go into `config/g1/ros2_controllers.yaml` and humanT25c.yaml, and the tiles residuals are the next item.

**Ladder: slope_10 and flat with humanT29.yaml (29 E code).** slope_10 (humanT29eS10 vs humanT27S10):
0 falls in all four scripts, all guards pass, steady 24.0 / 0.365 / 128 vs 23.6 / 0.376 / 125, about-face
and slow back-down stand; one transition flagged (`about_face` ramp → w +0.5 acc_hf 0.57 → 0.73).
Searches are rare on the 10° ramp (1–3 per script, 11 in the about-face, longest 0.042 s). Closed.
Flat (humanT29eF vs humanT27F): 0 falls in six scripts, but the baseline has only `speeds` (speeds-only
since run 26), so the aggregate compare mixes the candidate's `stops` into a speeds-only limit. On
`speeds`: steady unchanged (33.6 / 46.7 / 62.7 vs 37.2 / 46.2 / 59.2 at +0.2 / +0.5 / +0.8); the
0.8 → 0.5 deceleration ramp worse, 76.2 / 1.152 / tau_rate 394 vs 57.0 / 0.852 / 271 with pitch_pp
22.6° - the `transition_tau_rate_max` guard (394 > 380) - one 16 ms search in the whole run. In the
scripts without a baseline and with ZERO searches: `stops`' second start from standing pitched 32.9°
(jerk 110, tau_rate 360), `omni` 16–22° on four transitions. The search is inert when not searching, so
those are either the T27 recipe's own behaviour on scripts not run since the terrain work or something
unseen; a like-for-like flat baseline (humanT25c.yaml, all six scripts) decides, plus `fall_anatomy`
on the 29eF `speeds` deceleration ramp to see whether the one search sat in it. Not closed; the
shipped default stays off until it is.

**Flat baseline humanT27Fb (search off, six scripts) - the search ships.** The like-for-like flat baseline
decided it the other way round: the shipped recipe (humanT25c, `searchWindow 0`) FELL on flat `speeds` at
23.1 s, in the very `ramp +0.8 → +0.5` deceleration the candidate had been flagged on (pitch_pp 76.5,
roll_pp 158, jerk 304, 0 searches, MPC 41 Hz; humanT27F walked the same ramp at 57.0 last time, 29eF at
76.2). Every other flat script is like for like within noise: turns 26.8 / 0.431 / 136 vs 29eF 31.7 /
0.469 / 143 (steady, per compare), lateral 23.6 vs 22.1, stops 25.7 vs 26.9, omni 30.8 vs 33.9, backward
30.7 vs 27.2; the start-from-stand pitches are the recipe's own - the search-off omni pitches 13.3° on
`ramp → +0.6`, 18.8° at hold +0.6, 15.2° / 12.5° / 10.8° on the three transitions after it, the
search-off stops 2.8° where 29eF's second start spiked 32.9° (a 0-search segment in both files;
`fall_anatomy --segment` on 29eF stops landed on the last `ramp → 0` instead, which is unremarkable:
pitch ≤ 2.4°, every landing 0.5–0.9 cm up at −0.25 m/s, fz 123–178 N). Verdict: the search is inert on
flat (one 16 ms search in six scripts), neutral on slope_10, fixes slope_5's crest, and the tiles fall
with or without it. Shipped: `control.wholeBody.searchWindow 0.3`, `searchDescentAcceleration 1.5` in
`config/g1/ros2_controllers.yaml`, `config/tuning/humanT25c.yaml` and the schema default in
`src/controller/parameters.yaml` (the layer itself is still off by default, so H2/Upkie are untouched);
`humanT29.yaml` is now the shipped recipe key for key and the contract test pins all three equal. New
baselines for later runs: humanT29eS5, humanT29eS10, humanT29eF (tiles: humanT29eM, 2 falls, plan-side).

New flat residual: **the 0.8 → 0.5 deceleration on flat ground falls 1 run in 3** at this solve rate
(T27F 57.0, T27Fb FELL, 29eF 76.2 - all three without a search in the ramp). It is the fastest
deceleration in the suite (0.3 m/s in 1.5 s from the 0.55 s stride) and the same kind of event as the
tiles' hold +0.8 → +0.5 (T27Mb 62.1 / 1.224, 29 D/E falls under the cap's step-down): decelerating out of
the 0.8 m/s gait is the residual that is now in front of the tiles work, and it is reachable on flat
ground - `fall_anatomy.py tuning_results/humanT27Fb__speeds` (it fell, so the default window is the
fall) is the first step.

**Anatomy: humanT27Fb flat `speeds`, the 0.8 → 0.5 deceleration fall (40.46 s).** No search (off in this
config), no policy stall (102 policies, longest 36 ms), no reference jump before the fall, estimator
exact (pitch error 0.5°). The last normal landing is the left foot at 39.72 (RF → STANCE): 0.5 cm up at
−0.27 m/s, textbook - but the plan puts **71 N** on it 20 ms later where the three landings before got
164 / 164 / 204 N. In the 40 ms after that switch the measured leg torques collapse to standing level
(right hip pitch 17, knees 9 / 8 Nm, against 30–40 Nm in the earlier double supports), the tracking
errors open on waist / hip pitch (0.11 → 0.34 rad), the base runs out over the feet (−0.0 → 4.0 → 6.3 →
8.7 → 11.7 cm ahead) and the TRUE pitch goes 2.5 → 7.0 → 25.5 → 36.4° in 150 ms; the planned CoP of the
new foot sits at −16.7 cm (behind a 10 cm sole) at 39.81 and the hip pitches reach their 88 Nm limit only
at 39.84 - too late; 450 °/s at the end. The switch is 0.86 s into the 1.5 s ramp (command ≈ 0.63 m/s,
body at 0.8), the same signature as the tiles' 29 E speeds fall (new foot under-loaded, 44 N, forward
at 0.8 m/s) with no tile and no cap: **the plan loads the front foot late during a deceleration from
0.8 m/s, the weight stays on the rear foot behind the body, and 0.8 m/s of momentum tips it over the
front foot before the torques come back.** Why that one landing got 71 N and the one before 204 N is
the question - the continuous gait re-tiles the stride while the command falls, so the double support
the plan has to transfer the load in may have shrunk, or the MPC's force regularisation starts every
new contact from zero and the shortened double support leaves it there. `fall_anatomy.py` now prints,
under every landing switch, the plan's fz on the landing and the other foot at −20 / 0 / +20 / +60 /
+100 / +150 ms, the landing foot's lead on the base and the plan-vs-observed base speed; rerun it on
humanT27Fb__speeds and, for the surviving references, `--segment 'ramp -> vx +0.5'` on humanT29eF__speeds
(76.2) and humanT27F__speeds (57.0) to see the same ramp's load transfer when it holds.

**The same ramp three times (humanT27Fb fell, humanT29eF 76.2, humanT27F 57.0).** Plan fz on the landing
foot 20 ms after the switch, stride by stride through the 0.8 → 0.5 ramp (ramp starts ≈ 38.9 s sim):

| run | 38.6 | 39.15 | 39.7 | 40.3 | 41.0 | 41.7 | outcome |
| --- | --- | --- | --- | --- | --- | --- | --- |
| humanT27F (57.0) | 156 | 178 | **124** | 156 | 163 | 141 | pitch ≤ 3.3° throughout |
| humanT29eF (76.2) | 196 | 210 | **124** | **127** | 115 | 147 | 40.32: pitch 2.0 → 23.6° in 100 ms, 324 °/s, hip pitch 73 Nm, right ankle at 50 Nm; recovered |
| humanT27Fb (fell) | 164 | 164 | 204 | — | | | 39.72: **71 N**, pitch 2.5 → 29.5° in 100 ms, 450 °/s, both hip pitches at 88 Nm, fell 40.46 |

(T27Fb's strides are half a cycle offset: its 39.72 landing is the ramp's first, the others' 39.7 landing.)
The under-load of the ramp's first landing is systematic (124 / 124 / 71 N against 156–210 N on the
stride before), its depth is run-to-run, and the outcome follows it only loosely - 124 N passed twice,
127 N nearly fell, 71 N fell - so the +20 ms number is a symptom; what decides is what the plan does
with the load in the next 100 ms. In both excursions the body pitches at 300–450 °/s within 40 ms of the
switch while every joint torque is at standing level (≤ 17–19 Nm; the quiet T27F double supports start
the same way, ≤ 15 Nm, so the torque dip itself is the normal double-support start), the plan's pitch
LAGS the body (2.8 vs 7.0° at +40 ms, 6.4 vs 16.1°) - the plan is not commanding the pitch - and the
base runs 1.7–2.4 cm ahead of the plan inside 90 ms (≤ 0.2 cm in the quiet ramp): the plan is braking,
the body is not, and the front foot it would brake with is not loaded. No search in any of the three
windows (0, 0 and the T27F bag predates the telemetry); the WBC fade at the switch is the normal 30 ms
blend (alpha 0.34 / 0.78 at the first sample after).

What is still missing is the plan's load transfer and braking force through the double support, not
just one sample of fz: `fall_anatomy.py` prints it now under every landing switch (fz and fx on the
landing and the other foot at −20 / 0 / +20 / +60 / +100 / +150 ms, the landing foot's lead on the base,
plan vs observed base vx) - the three outputs above came from the version before that line (merge the
branch and rerun; only the `-- mode switches` block is needed). The question it answers: does the plan
ask the REAR foot for the braking (fx negative on the other foot while the landing foot sits at 70–120 N)
- then the CoP is behind the body by construction and the fix is in how the MPC distributes force over a
double support while the reference decelerates (force-rate / regularisation or the double-support length
the continuous gait gives a falling command) - or does it ask the front foot and the front foot does not
deliver (fx on the landing foot large, measured base vx not falling) - then it is tracking at the switch.

**Load transfer at the switch (`switch_load.py`, six switches of the same ramp).** Plan fz on the
landing / other foot and the sum, plan − observed base vx, TRUE pitch:

| switch | fz land/other at 0 / +20 / +60 / +100 ms [N] | Σfz +0 / +20 / +60 | plan−obs vx +20 / +60 / +100 | pitch +60 ms | outcome |
| --- | --- | --- | --- | --- | --- |
| T27Fb 39.17 (quiet) | 221/145 · 218/205 · 198/216 · 141/271 | 366 / 423 / 414 | −0.13 / −0.03 / −0.02 | 3.0° | ok |
| T29eF 39.72 (quiet) | 126/195 · 141/190 · 188/190 · 212/173 | 321 / 331 / 378 | −0.03 / −0.01 / 0.00 | 2.9° | ok |
| T27F 39.69 (quiet) | 103/211 · 124/227 · 181/191 · 214/180 | 314 / 351 / 372 | −0.10 / +0.03 / +0.01 | 3.3° | ok |
| T27F 40.31 (quiet) | 210/118 · 181/156 · 185/159 · 204/165 | 328 / 337 / 344 | −0.05 / +0.02 / 0.00 | 2.9° | ok |
| T29eF 40.32 (near-fall) | 224/138 · **140/127** · 202/174 · 211/74 | 362 / **267** / 376 | +0.06 / **−0.19** / **−0.26** | 12.8° | pitch 23.6°, recovered |
| T27Fb 39.72 (fall) | **0/198 · 61/112 · 135/118** · 212/284 | **198 / 173 / 253** | −0.08 / 0.00 / **−0.33** | 13.3° | fell |

Neither of the two framed hypotheses: the plan does not brake with the rear foot (fx on it +37 / +20 N
at +20 / +60 ms in the fall, i.e. pushing forward; the quiet T27F switch brakes with both, −20 / −16 at
+60) and it does not over-ask the front foot. **It asks for almost nothing on either foot: the planned
support drops to half the weight (173–253 N against 330–420 N in every quiet switch) for 40–60 ms after
the switch, before the pitch.** In the fall the policy in force at the switch instant has the landing
foot at **0 N** (every quiet switch: 103–224 N already) and builds it up at ≈ 60 N per solve (0 → 61 →
135 → 212 N at 0 / +20 / +60 / +100 ms) while the rear foot has already unloaded (252 → 198 → 112 N);
in the near-fall the rear foot drops 224 → 140 N at +20 ms before the front one has risen. The body gets
neither support nor braking for a double-support's worth of time, runs 1.4 cm past the plan by +60 ms and
pitches at 300–450 °/s; the plan's vx then collapses to 0.24–0.35 m/s (it plans a hard brake from the
pitched state) and the hips saturate.

Reading (first pass, falsified below): the step-wise build-up 0 → 61 → 135 → 212 N over three solves
looked like what one SQP iteration per solve (`solver.sqp.sqpIteration 1`, 41 Hz) does to a contact
force whose warm start is zero, and the contactSync `advanced` path (a touchdown inserted at the solve
time) looked like the way to get one. `switch_load.py` now prints the age of the policy in force at the
switch (`policy_t0`) and the solves around it with their contactSync events.

**Checked: `advanced` does not discriminate.** All six switches - quiet and bad alike - run the same
sequence: `descending+1` in one or two solves before (the sole inside the 1 cm `heightThreshold`, still
falling faster than 5 cm/s) and `advanced+1` in the solve whose policy is in force at the switch, 18–31 ms
old. The early half is the normal touchdown path on flat ground, not a special case. Two descending solves
before the advance (the sole spent ~50 ms in the last centimetre, i.e. the foot arrived about on time, the
advance ≤ 10 ms) at the fall T27Fb 39.72 and the near-fall T29eF 40.32 - but also at the quiet T27F 40.31;
one descending solve (a slightly early foot, advance ≤ 35 ms) at the three other quiet switches. What
separates the fall is only the number itself: the advancing policy commands 0 N on the landing foot at
the switch instant where every quiet switch's advancing policy already commands 103–224 N, although all
of them start from the same anchor (`model.wrenchState`: the landing foot's wrench state is the last
policy's wrench at that foot, 0 for a foot the schedule had in swing - `build_observation`; the rate cost
is inactive at the first node, so the first node's step is free). The in-plan ramp of the advancing solve
is what differs, not its event. `switch_load.py` now also prints every policy in force from −100 to +80 ms
(the sole's observed height / descent and planned height when the policy arrived, the landing and rear
foot fz the policy commanded when it arrived and when it was replaced - its own first-node ramp - and
its solve's contactSync events) and the solver's merit / residuals at those solves (a line search that
took a short step leaves the warm start's violations in `eq_sse`): is the fall's advancing solve a
damped step, a sole still 5–10 mm up that the plan loads in the air, or a rear foot already in its
lift-off window?

**Policies in force around the six switches (`switch_load.py`, same bags).** One row per policy:
landing foot fz when the policy arrived → when it was replaced, rear foot the same, sum at arrival.

| switch | solve | landing fz | rear fz | Σ at arrival | note |
| --- | --- | --- | --- | --- | --- |
| T27Fb 39.17 quiet | 39.119 desc · 39.146 adv · 39.171 · 39.190 | 0→167 · 145→216 · 205→215 · 213→218 | 252→242 · 221→206 · 218→203 · 200→196 | 252 · 366 · 423 · 413 | |
| T29eF 39.72 quiet | 39.674 desc · 39.694 adv · 39.713 · 39.731 | 0→0 · 107→157 · 118→177 · 185→196 | 245→229 · 202→183 · 198→178 · 195→194 | 245 · 309 · 316 · 381 | |
| T27F 39.69 quiet | 39.654 desc · 39.673 adv · 39.690 · 39.706 | 0→0 · 103→153 · 103→167 · 177→179 | 241→228 · 211→195 · 227→221 · 210→215 | 241 · 314 · 330 · 387 | |
| T27F 40.31 quiet | 40.285 desc · 40.301 adv · 40.315 · 40.329 | 0→127 · 97→144 · 156→173 · 151→156 | 221→206 · 201→185 · 181→162 · 190→191 | 221 · 298 · 337 · 341 | |
| T29eF 40.32 near-fall | 40.290 desc · 40.312 adv · 40.330 · 40.351 | 0→149 · **82**→173 · **95**→134 · 188→131 | 240→209 · **146**→139 · **75**→97 · 194→207 | 240 · **228 · 170** · 382 | sole +1.3 / +3.6 mm at +33 / +55 ms |
| T27Fb 39.72 fall | 39.696 desc · 39.721 adv · 39.740 · 39.764 | 0→123 · **61**→159 · **108**→149 · 158→157 | **198**→164 · **112**→124 · **96**→124 · 240→256 | **198 · 174 · 205** · 397 | sole +2.5 / +4.1 mm at +45 / +71 ms |

What the rows settle:

- *The ramp is not slow.* Every policy whose first node contains the touchdown - the last `descending`
  one or the `advanced` one - builds the landing foot at 5–7 kN/s inside its own horizon (0 → 123–167 N
  by the time it is replaced), fall and quiet alike. `sqpIteration 1` is not the limit; neither is the
  rate cost (R = 1e-4 × rScaling 1e-3: a 150 N node step costs 0.05).
- *The handover loses the ramp.* The next solve anchors its first node to the previous policy's wrench at
  the solve time (`build_observation`: `last_policy_wrench_`), i.e. 25 ms up a 6 kN/s ramp = 100–150 N
  below what that policy is commanding when the new one arrives. The quiet switches re-climb within the
  first node (145 / 107 / 103 / 97 N at arrival, one drop of ≤ 50 N); the fall and the near-fall arrive
  at 61 / 82 N, then 108 / 95 N - **three consecutive handovers each reset the landing foot 60–90 N below
  where the previous policy had it.**
- *The rear foot is let go anyway.* In the quiet rows the rear foot settles at 180–220 N once the front
  carries 100+. In the bad rows the plan keeps unloading it - 198 → 112 → 96 N (fall), 146 → 75 N
  (near-fall) - while the front is still at 60–110, so Σfz sits at 170–230 N (half the weight) for two
  policies, ≈ 45 ms, and then snaps back to 380–400 N. Not the lift-off window (`contactLoadShareLiftOffWindow
  0.06` is active only in the last 60 ms of a 120–150 ms double support; the rear foot re-loads to 240–256 N
  at +71 ms before it finally unloads at +150).
- *The foot comes back up.* Only in the bad rows the landing sole rises 2.5–4 mm above the rear sole at
  +33..+71 ms (plan z follows: the plan takes the foot where it measures it). 1.6–2.5° of foot pitch
  about an edge, or a foot that is not being pressed into the ground.
- *Solver residuals do not discriminate.* `eq_sse_near` (first nodes' `rneaBaseDynamics`) jumps at every
  advancing solve: 444 at the quiet T27Fb 39.17 - the largest of the six - 408 at the fall, 379 near-fall,
  52–84 at the other quiet ones; the line search is not the difference. The merit blows up (8.7e3,
  980) only at +43..+55 ms, after the pitch has begun.
- *Landing speed does not either:* every sole reaches the last 2 mm at 2–27 cm/s and stops in it.

So the plan itself decides, at the advancing solve and the two after it, to carry the body on ≈ 190 N: a
planned downward acceleration of ≈ 4.5 m/s² for 45 ms, starting 20 ms before the real pitch (TRUE
0.051 → 0.232 rad between +20 and +60 ms, 4.5 rad/s - a pelvis/hip motion, not a whole-body topple: the
plan pitch stays at 0.057). Why a solve would want less than the weight is the next question and the
bags can answer part of it: `switch_load.py` now prints plan / observed base z, vz and pitch rate at the
switch offsets. Candidates: the measured base vz is positive at the switch (the estimator sees the
touchdown impact as an upward kick and the plan reduces support to bring the body "back down"), the plan
height reference drops with the re-tiled step, or the measured pitch rate makes the plan lean on the
front foot it cannot load across handovers.

**Base height at the six switches (`switch_load.py`, z / vz plan·obs at 0 / +60 / +100 / +150 ms).**

| switch | z obs at 0 | vz obs −20 / 0 / +20 | plan z 0 → +60 → +100 → +150 | plan vz +60 / +100 | Σ plan +0..+45 ms |
| --- | --- | --- | --- | --- | --- |
| T27Fb 39.17 quiet | 0.714 | −0.28 / −0.22 / −0.18 | 0.712 → 0.706 → 0.705 → 0.708 | −0.04 / +0.06 | 366–423 |
| T29eF 39.72 quiet | 0.737 | −0.09 / −0.09 / −0.09 | 0.736 → 0.730 → 0.730 → 0.732 | −0.06 / +0.03 | 309–381 |
| T27F 39.69 quiet | 0.737 | −0.14 / −0.15 / −0.13 | 0.736 → 0.731 → 0.729 → 0.731 | −0.08 / −0.01 | 314–387 |
| T27F 40.31 quiet | 0.749 | −0.17 / −0.14 / −0.16 | 0.747 → 0.742 → 0.737 → 0.735 | −0.12 / −0.09 | 298–341 |
| T29eF 40.32 near-fall | **0.768** | −0.07 / **+0.04** / −0.04 | 0.766 → 0.764 → 0.759 → 0.751 | −0.11 / +0.02 | **228–170** |
| T27Fb 39.72 fall | **0.766** | **+0.03 / +0.04 / +0.01** | 0.766 → 0.765 → 0.751 → 0.742 | −0.14 / −0.20 | **198–174–205** |

That is the discriminator. At every quiet switch the body arrives 1.5–5 cm lower and already descending at
0.09–0.28 m/s - the normal arc into the double-support low of the height reference (`heightFromLegs`: the
stance legs' template through FK, lowest in double support, highest at mid stance, p-p 2–3.6 cm). At the
two bad switches the body arrives at **0.767 m, flat or rising** (an upward kick of +0.04..+0.1 m/s at the
instant), and the plan then has to produce the dip from rest: 2.4 cm (fall) / 1.5 cm (near-fall) of
planned descent in the next 150 ms, i.e. −0.2 m/s to be reached in ~60 ms = −3.3 m/s² = **Σfz ≈ 230 N** -
exactly the 170–230 N the plan commands. A body already carrying −0.1..−0.2 m/s needs no acceleration and
the plan keeps Σ ≥ weight. The plan buys the heel-strike dip with the support it is handing over, during
the 45 ms the landing foot's force is being re-climbed across three handovers, and the pelvis pitches at
5.6–6.1 rad/s (obs `dpitch` at +60 ms; quiet: |dpitch| ≤ 0.1) while the plan's own pitch rate stays ≤ 0.15.

Why the body is high and flat at those two touchdowns is open (the plan carried Σ = 257–287 N through the
last 100 ms of swing - a planned −2 m/s² the body did not follow; in the quiet rows the same Σ went with a
body that did descend). The first lever is the plan's appetite for the 2 cm: `costs.q.basePose[2]` 50 → 10
(`config/tuning/humanT30a.yaml`, run 30 A). If that is not enough or hurts the height / slope suites, the
next is the dip itself (an amplitude on the `heightFromLegs` oscillation around its stride mean, a code
knob), and the last is a floor on planned double-support Σfz.

**Run 30 A (`humanT30a`, base height weight 50 → 10, three full suites against humanT29eF) - rejected.**

| run | falls | steady jerk / acc_hf / tau_rate | transition jerk_max / acc_hf_max / tau_rate_max | v_err_max |
| --- | --- | --- | --- | --- |
| humanT29eF (baseline) | 0 | 29.81 / 0.493 / 161.7 | 110.6 / 1.152 / 394.2 | 0.192 |
| humanT30a_1 | **1** - `omni` 20.1 s, `hold vx +0.6` right after the ramp (ramp pitch_pp 13.8°) | 33.89 / 0.550 / 161.4 | 78.2 / 2.054 / 347.0 | 0.628 |
| humanT30a_2 | **1** - `speeds` 17.9 s, `hold vx +0.8` (ramp → 0.8: jerk 131.6, pitch_pp 29.6°, tau_rate 483) | 34.2 / 0.575 / - | 131.6 / - / - | - |
| humanT30a_3 | 0 | 29.45 / 0.493 / 152.7 | 64.8 / 1.200 / 323.3 | 0.223 |

The decel transition it was aimed at did get better where the run survived (speeds `ramp → vx +0.5` from
0.8: jerk 76.2 → 46.5 / 44.2, acc_hf 1.152 → 0.842; the 0.5 hold 46.7 → 38.8), but the body now falls on
the way **into** 0.6–0.8 m/s - two falls in three suites at places the baseline has never fallen, and
steady jerk / acc_hf +10–15 % in the two runs that fell. Reading: with the height weight at 10 the plan no
longer holds the heel-strike dip against the leg template either, so on acceleration (longer steps, the
template's dip growing with `legScale`) the body sags and pitches where the stiffer reference used to keep
it up. The height weight is not the lever: it trades one dip for another. Do not lower it further.

**Run 30 B - a floor on the planned double-support Σfz (`ocs2.constraints.totalVerticalForce`, code).**
The dip is what the fall is made of, so bound the dip, not the appetite for it. New soft constraint
`WbIdTotalVerticalForceConstraint`: on every horizon node whose planned mode has both feet on the ground,
Σ_c fz_c ≥ `minTotalLoadRatio` · m g through a relaxed barrier (`mu 0.1`, `delta 20 N`; the flight / single
support nodes untouched - `doubleSupportOnly: true`, the template's mid-stance crest may still unload the
body in single support). With the ratio at 0.75 the floor is 0.75 × 327 N = 245 N: the plan can lower the
body no faster than 0.25 g = −2.45 m/s² in double support. In the table above the two bad rows sit at
170–230 N for their first 45 ms - inside the barrier - and all four quiet rows at 298–423 N - outside it
(their arrival node, 221–252 N, is the observation-anchored first node, which the barrier cannot move
and only prices). The constraint is linear in the input, so the SQP sees it exactly; the gradient falls on
the two fz columns, so the plan has to keep Σ up by (a) loading the landing foot faster across the
handover resets and/or (b) not unloading the rear foot so early - either is the fix the anatomy asks for -
and the height reference's 2 cm are then delivered over ~100 ms instead of 60. Shipped off
(`activate: false`); `config/tuning/humanT30b.yaml` = humanT29 + `activate: true` (ratio 0.75),
`humanT30c.yaml` = ratio 0.85 (278 N, −1.5 m/s², closer to the quiet rows' floor of 298 N) for the
case that 0.75 is not enough. Unit test `tests/wb_id_total_vertical_force_test.cpp`, wiring contract in
`tests/wb_id_constraint_activation_contract_test.py`. Watch in the suites: the decel switch (speeds
≈ 39.7–40.3 s, `switch_load.py` Σ plan +0..+45 ms should read ≥ 245), the acceleration ramps 30 A broke
(steady jerk must stay ≤ 30), and the slope / height suites, where a planned descent is legitimate and a
floor that bites would show as `v_err` or pitch on the way down.

**Run 30 B result (`humanT30b`, three full suites = 18 scripts against humanT29eF): 0 falls, the target
transition fixed, scored "no winner" on the solve-rate guard.**

| | steady jerk / acc_hf / tau_rate | transition jerk_max / acc_hf_max / tau_rate_max | v_err_max | solve Hz |
| --- | --- | --- | --- | --- |
| humanT29eF (baseline) | 29.81 / 0.493 / 161.7 | 110.6 / 1.152 / 394.2 | 0.192 | 40.8 |
| humanT30b_1 | 29.10 / 0.477 / 159.2 | 61.8 / 1.070 / 348.7 | 0.192 | 35.5 |
| humanT30b_2 | 29.80 / 0.479 / 160.8 | 153.4 / 1.922 / 492.6 (one event, below) | 0.207 | 32.0 |
| humanT30b_3 | 30.50 / 0.512 / 166.7 | 79.3 / 1.124 / 355.0 | 0.258 | 31.9 |

The segment the floor was built for, speeds `ramp → vx +0.5` from 0.8 (the T27Fb fall / T29eF near-fall
touchdowns): baseline 76.2 / 1.152 / 394 → **47.8 / 0.812 / 264, 52.6 / 0.865 / 276, 47.5 / 0.844 / 270** -
−35 % jerk, −27 % acc_hf, −31 % torque rate, three for three, and the segment is no longer the worst of
the script (the ramp into 0.8 is, as it should be). The stops `ramp → vx +0.5` that carried the baseline's
110.6 reads 40.0 / 40.2 / 44.5. Steady walking is unchanged (29.1 / 29.8 / 30.5 vs 29.8; the 0.8 hold
70.3 / 63.2 / 58.1 vs 62.7), the leg / arm template metrics identical, backward and lateral neutral.
Together with run 30 A (2 falls in 3 with the height weight) and the T27Fb history (1 fall in 6 flat
scripts for the search-off recipe), 18 flat scripts without a fall is the best flat record of any
candidate so far.

Two things kept it from a scored win:

- *Solve rate 32–36 Hz against the baseline's 40.8 (guard ≥ 36.7).* Inside run 1 the first script ran at
  42.6 Hz and the later ones at 36–38; runs 2–3 sat at 32–36 with utilisation 280–313 %. One extra
  one-row soft constraint on the double-support nodes cannot cost 20 % of a solve; the trend across the
  session says machine load. To be settled by re-running the baseline `speeds` script now (same machine
  state) - if it reads ≈ 33 Hz the guard is the machine, if it reads 41 the constraint is doing
  something to the SQP (more iterations on the barrier) and `mu` goes down.
- *One start-step stumble:* humanT30b_2 `omni`, the very first segment (`ramp → vx +0.3` from standing),
  jerk 153, TRUE pitch p-p 43°, roll p-p 14°, torque rate 493, two whole-body searches (35 ticks, longest
  26 ms) - recovered, the rest of the script normal. The same segment reads 29.5 / 28.3 in runs 1 / 3 and
  64.5 in the baseline, so the start step is noisy on its own; whether the floor had a hand in it
  (standing is double support: the floor is active on every node of the first plan) needs its anatomy:
  `fall_anatomy.py tuning_results/humanT30b_2__omni --peak pitch` (new option: centres the window on the
  run's largest TRUE |pitch|), then `switch_load.py` at the switches it lists.

Also to confirm the mechanism, not just the outcome: `switch_load.py` on humanT30b_1__speeds at the
touchdowns of its 0.8 → 0.5 ramp - the plan's Σ fz at +0..+45 ms should now read ≥ 245 N where T27Fb /
T29eF read 170–230, and the landing foot's handover resets should be climbed within one solve.

**Baseline re-run on the same machine state (`humanT29eF_now`, speeds only), two corrections.**
Solve rate 42.7 Hz - the same as humanT30b_1's first script (42.6) and well above the 32–36 of the later
T30b scripts, so a fresh process with the floor costs nothing; the decay is across a session (with
`sqpIteration 1` a one-row constraint cannot change the per-solve work). The guard verdict stays open
only for a back-to-back full baseline suite showing the same decay. More important: the baseline's
0.8 → 0.5 segment **without** its near-fall reads 49.1 / 0.827 / 270 - the same as T30b's 47.8 / 52.6 /
47.5. The "−35 %" above is the near-fall leaving the baseline number, not a smoother transition. What the
floor changes is the tail: in four baseline-recipe runs of that segment two had an event (T27Fb fell,
T29eF near-fall; T27F and this re-run quiet), in three T30b runs none. Suggestive at n = 3, not proof -
the mechanism check with `switch_load.py` (plan Σfz ≥ 245 N at +0..+45 ms on T30b's touchdowns) is what
turns it into evidence, and the thing to look for is whether the handover resets are still there and
simply priced away, or whether the plan now holds the rear foot longer.

**The two checks (user, 2026-11-28).** *omni run-2 start stumble* (`fall_anatomy --peak pitch`: 43.2° at
21.15 s): not the floor's anatomy. First step from standing, right foot lands at 20.97 s 15.9 cm ahead of
the base; plan Σfz through the touchdown 360 / 293 / 465 / 519 N at +0 / +20 / +60 / +100 ms - never near
the floor - no search, and 40 ms later the pelvis whips forward at 538 °/s (TRUE) with the plan's pitch
following the observation 16° behind, the just-landed sole rising 0.4 → 0.7 cm while the mode is STANCE
and the right knee 0.16 rad off its command at +30 ms; hips, waist and ankles then saturate. A
start-from-standing event: the baseline's two worst transitions (stops `ramp → 0.5` 110.6, omni
`ramp → 0.3` 64.5) are also first steps. A separate thread ("the first step"), not run 30 B's.
*humanT30b_1 speeds 0.8 → 0.5 ramp*, six touchdowns 39.29–42.32 s: Σ plan 373 / 400 / 411 / 370,
366 / 399 / 468 / 447, 312 / 328 / 419 / 417, 336 / 342 / 384 / 399, 351 / 345 / 346 / 365,
289 / 312 / 337 / 367 N at +0 / +20 / +60 / +100 ms; landing foot 102–159 N at the switch (bad rows:
61 / 82), rear foot held at 172–225 N through +60 ms (bad rows: 96–112); pitch +0.3..0.9° over +100 ms.
The floor's condition holds everywhere - but with margin: nothing sits at the barrier's edge
(245–265 N), so in this run the floor was never exercised; the plan never tried to dip, exactly as in
the quiet baseline rows. Whether it ever bites is a run-wide question: `tests/tuning/ds_load_tail.py`
(new) lists, per run, every double-support phase's minimum commanded Σfz in its first 60 ms, the share
below the floor / below 300 N and the five lowest phases with the TRUE pitch change after them, for
baseline and T30b runs side by side (and for the run 30 A falls, which answers whether those were
double-support dips at all). An active floor shows as a low tail truncated at ≈ floor + delta where the
baseline's reaches 170 N.

**Run-wide low tail (`ds_load_tail.py`, user, 2026-11-28) - the floor is active and biting.** Per run,
the minimum of the plan's Σfz in the first 60 ms of every double-support phase, over the walking window:

| run | phases | lowest first-60 ms Σ | < 245 / < 300 N | run-wide DS p1 / min | the low phase |
|---|---|---|---|---|---|
| humanT29eF speeds (baseline) | 47 | **170 N** | 1 / 8 | 273 / 126 | 40.32 s, 95 / 75 N, **+21.6°** (the near-fall) |
| humanT29eF_now speeds (baseline, quiet) | 49 | 266 N | 0 / 6 | 309 / 266 | 33.66 s, +0.3° |
| humanT27Fb speeds (search off, FELL) | 31 | **174 N**, 217 N | 2 / 6 | 242 / 174 | 39.72 s 61 / 112 **+27.0°**; 40.32 s 187 / 30 **+12.8°** |
| humanT30a_2 speeds (z weight 10, FELL) | 22 | **216 N** | 1 / 10 | 273 / 216 | 34.67 s, 78 / 138, **+27.3°** |
| humanT30a_1 omni (z weight 10, FELL) | 24 | **225 N** | 1 / 6 | 271 / 18 | 36.78 s, 142 / 82, **+25.3°** |
| humanT29eF omni (baseline) | 42 | 264 N | 0 / 9 | 293 / 216 | 20.47 s first step, 74 / 190, +15.3° |
| humanT30b_1 speeds | 48 | 276 N | 0 / 9 | 306 / 276 | 33.70 s, +1.5° |
| humanT30b_2 speeds | 41 | 278 N | 0 / 10 | 307 / 278 | 26.22 s, +1.0° |
| humanT30b_3 speeds | 38 | **247 N** | 0 / 8 | 305 / **247** | 30.87 s, 83 / 164, +2.4° |
| humanT30b_1 omni | 39 | 280 N | 0 / 9 | 300 / **245** | 35.41 s, 139 / 141, +5.7° |
| humanT30b_2 omni | 36 | 269 N | 0 / 7 | 273 / 13 | 34.55 s 108 / 162 +13.7°; 20.97 s first step 111 / 163 **+32.4°** |
| humanT30b_3 omni | 33 | 277 N | 0 / 8 | 299 / **245** | 34.56 s, 131 / 147, +12.5° |

Three things are settled by this table. *(i) The dip is the event.* Every baseline / 30 A touchdown with
a pitch excursion above 12° that is not a first step from standing has Σ < 245 N in its first 60 ms
(170, 174, 217, 216, 225 N); no touchdown with Σ ≥ 245 N ever exceeds 8° except first steps and the omni
"equal-split" landings below. The plan's dip precedes the pitch (it is the 60 ms minimum, the pitch is
the following 100 ms), and the dip is a plan quantity - the solver asked for it. The run 30 A falls were
the same dip (216, 225 N), which closes that thread: lowering the height weight made more of them.
*(ii) The floor truncates the tail where the baseline's extends.* Six T30b runs, 235 double-support
phases, none below 245 N in the first 60 ms; the run-wide minimum sits **on** the barrier (245, 245,
247 N) in three of them - the constraint being touched, not passed; the quiet baseline's first-60 ms
minimum never came within 20 N of it. Medians (311–318 N) and p50 (343–364 N) are identical to the
baselines': the floor costs nothing where the plan never dips. The 13 N minimum in T30b_2 omni is inside
the first-step stumble's 248 ms phase at 20.97 s with the body at 43°: a soft barrier (mu 0.1) out-weighed
by the tracking costs during a recovery, as it should be. *(iii) What is left is not a load dip.* The
residual T30b omni events (+12..14° at 31.96, 33.26, 34.55, 34.56 s, runs 2 and 3) and the baseline's
own +5.6..5.8° at 35.5–36.8 s share one signature: Σ 269–292 N above the floor, the two feet nearly
equally loaded (131 / 147, 118 / 165, 139 / 141), phase length 194 ms - the omni script's
diagonal / turning segment, where the plan hands over half the weight at the switch instead of a quarter.
With the first step from standing (baseline omni 20.47 s +15.3°, T30b_2 omni 20.97 s +32.4°) these are
the two threads beyond run 30 B; neither is the floor's.

Decision: mechanism confirmed, flat metrics neutral, tail 0 / 3 vs 2 / 4 - ship `activate: true` after the
slope suites (slope_5 and slope_10, the shipped recipe vs humanT30b) show no new fall and the guards hold;
the ramp is where a floor that is too high could fight the plan (Σ on a slope carries a tangential
component and the switch happens at a different height).

**Slope suites (user, 2026-11-28) - the floor fails on the ramps; `activate: true` is NOT shipped.**
slope_10, humanT30b vs humanT29eS10 (0 falls): speeds and backward survive and match the baseline
segment for segment (speeds 0.8 → 0.5 ramp jerk 29.6 → 31.3, tau_rate 168 → 178; lateral survives
too); **turns FELL at 23.0 s** (`hold vx 0.4 w 0.5`, slope +0.011, cap 100 % @ 0.16 - the ramp toe,
turning while entering, 0 searches), **stops FELL at 8.8 s** (first `ramp → 0`, slope 0.000, cap
100 % @ 0.10, terrain steps 4, searches 2 longest 62 ms - the toe again; the preceding `hold 0.5`
already shows roll p-p 11°, pitch p-p 9.9°), **omni FELL at 8.6 s** (`ramp → vx 0.3 w 0.4`, slope
+0.017, cap 85 % @ 0.13 - the toe, turning). slope_5, humanT30b vs humanT29eS5 (fresh, 0 falls):
five scripts survive and match (turns `hold 0.4 w +0.5` 35.0 → 48.5 jerk is the one worse steady
segment); **omni FELL at 24.6 s** in `ramp → vx 0.2 vy 0.1`, slope −0.061, cap 100 % @ 0.25 - the
crest / down-slope, where the baseline itself had its worst moment one segment earlier (`hold 0.6`
pitch p-p 26.7°, jerk 70.5). Four falls in twelve ramp scripts; the flat metrics said "neutral" because the plan never dips on the
flat except at the bad touchdowns. **Correction (same day):** the slope_10 baseline `humanT29eS10` holds
only `speeds` and `backward` (the ladder ran those two; the comparison's "falls 0" counts them) - turns,
stops and omni on slope_10 have no baseline yet, so of the four falls only the slope_5 omni one is
baselined (0 / 6 there, with the baseline's own 26.7° near-fall one segment earlier). A fresh six-script
slope_10 baseline (`humanT29eS10n`) decides whether the three slope_10 falls are new.

Where they happen is the reading: every one is at a terrain kink - the toe going up (three) or the
crest going down (one) - the places where a foot lands early or late on ground the plan did not
model, where the touchdown search runs and the terrain estimator flips tiers (cap 0.10–0.25 in the
fall segments). There the plan's Σfz dip in the first 60 ms of double support is not a fault: the body
is riding up a step it did not expect (early touchdown - the rear foot unloads early) or down onto a
lower sole (late touchdown - the weight cannot be carried until the sole is there). The floor forbids
exactly that: with Σ ≥ 245 N forced while one foot is still searching or has just landed high, the
rear foot carries the whole floor, and on a slope that rear foot is the lower / upper one - the moment
is what the run 30 B flat anatomy showed in miniature (the rear foot reloaded 221 → 148 → 358 N). A
floor on the plan's stance set is only right when the plan's stance set is right; on the flat it almost
always is, at a kink it is not.

Options, in order: (a) read the four falls (`ds_load_tail.py` on the eight slope cases - does the T30b
tail sit on 245 at the kinks where the baseline's dips legitimately? - and `fall_anatomy.py` on each
fall, `switch_load.py` at the last touchdown before it); (b) if (a) confirms, a run 30 D variant that
releases the floor where the plan's stance set is uncertain: off while any foot's terrain plane differs
from the other's by more than the flat gradient (the estimator already knows - `terrain steps`), or
while the whole-body search is active (needs a flag through the observation), or simply
`minTotalLoadRatio` lowered to 0.6 (196 N, below every slope dip but still above the 170–174 N of the
flat falls); (c) keep the floor flat-only and move on to the first-step / equal-split threads. Until
(b) is run and passes both ramps, the G1 config keeps `activate: false`.

**First anatomy of two of the falls (user, same day).** *slope_10 stops, 26.82 s:* a standing fall. The
stop completed at the toe (terrain steps 4, cap @ 0.10 while the base plane reads 0.000: one foot on the
flat, one on the ramp) and the robot stood in STANCE for 1.5 s with the floor trivially satisfied
(Σ = m g); over 25.3–26.1 s the plan and the body together (obs − plan 0.0 cm) drift the base backward
from 5.7 to 12.2 cm behind the feet, the planned CoP sliding to the heels (−4 / −6 → −8 / −8 cm), then at
26.17 s waist_yaw 29 Nm, roll −4 → −10 → −18 → −32° in 400 ms, over sideways. No touchdown, no load
dip: the plan's *reference* moved while standing on the kink - the slope foot / base reference at a
tier flip, not the floor's mechanism. *slope_5 omni, 38.60 s:* the seed is earlier than the default
window - at 37.10–37.15 s, in STANCE on the down-slope (−0.061), TRUE pitch −10 → −32° backward at
−546 °/s; a left step recovers it to −3° by 37.6 s; then the right foot lands at 37.75 s **2.0 cm below
the plan's ground** (downhill) with plan fz landing / other 184 / 210 → 229 / 134 → 255 / 126 →
280 / 206 → 74 / 371 N at +0 / +20 / +60 / +100 / +150 ms (Σ 363 at +20 ms - the floor not binding),
the rear foot unloaded to 126 N while the landing sole is still 2 cm short, pitch 7 → 32° forward in
200 ms, the next landing solved at 878 / −331 N - gone. Whether the floor shaped the 37.1 s event or
the 37.75 s handover needs the window before 37.1 s and the slope_10 baseline.

**Fresh slope_10 baseline `humanT29eS10n` (user, same day) - two of the three slope_10 falls are the
shipped recipe's own.** Six scripts, shipped recipe: speeds, turns, lateral, backward survive; **stops
FELL at 8.6 s** (T30b: 8.8 s) and **omni FELL at 9.4 s** (T30b: 8.6 s) - the same two places, the ramp
toe after the first stop and the toe entered turning. The ladder's "slope_10 0 falls" was `speeds` +
`backward`; the shipped recipe has never passed `stops` / `omni` on slope_10 - a pre-existing
limitation, now on the books as the "ramp-toe" thread (the stops one is the standing drift described
above: plan and body walk the base backward over the heels while standing on the kink). What the floor
is left answering for is **two falls at the two most marginal slope places**: slope_10 `turns`
`hold 0.4 w 0.5` (T30b fell at 23.0 s; the baseline's worst steady segment of the run - jerk 56, tau_rate
313, cap 89 % @ 0.20, searches 7 / 162 ticks) and slope_5 `omni` at the crest (T30b fell at 24.6 s; the
baseline's 26.7° pitch near-fall is one segment earlier). Elsewhere on both ramps the two configs match
segment for segment (speeds, lateral, backward within noise; T30b's slope_10 speeds 0.2 → 0.5 ramp is
*better*, 41.3 / 240 → 33.6 / 188). n = 1 at each of the two places; a repeat of exactly those two
scripts in both configs decides whether the floor costs anything on ramps at all. The floor stays off
in the G1 config until that is in; the flat verdict (tail 0 / 3 vs 2 / 4, mechanism confirmed) stands.

**Repeats (user, same day) - verdict: run 30 B is PARKED.**

| place | T30b run 1 | T30b run 2 | baseline run 1 | baseline run 2 |
|---|---|---|---|---|
| slope_10 turns | FELL 23.0 s (`hold 0.4 w +0.5`, toe, slope +0.011) | **FELL 34.3 s** (`hold 0.4 w −0.5`, slope +0.043, cap @ 0.10, roll p-p 121°) | ok (that segment jerk 56, pitch p-p 3.8) | ok (jerk 63, pitch p-p 7.5; its own first step 18.4° p-p) |
| slope_5 omni crest | FELL 24.6 s | ok (pitch p-p 30.5 / 24.2 there - a near-fall) | ok (pitch p-p 26.7 - a near-fall) | **FELL 26.2 s** (same place, pitch p-p 35.8 / 45.9) |

slope_5's crest is a marginal place for both configs - 1 / 2 each, with the surviving run a near-fall each
time: the shipped recipe's own, not the floor's. slope_10 turns is the floor's: **2 / 2 falls with it,
0 / 2 without**, at two different kinks, both while turning at 0.4 m/s, both ending in roll (41° and
121° p-p) - the body riding a step with one foot on the ramp and one on the flat while the plan is
held to Σ ≥ 245 N. Against that stands the flat result, which is a tail-only claim (0 events in 3 T30b
suites vs the baseline's one near-fall in 4; the medians identical). A reproducible loss on a ramp the
shipped recipe walks is not worth a tail on the flat; a kink-aware release (run 30 D) would need a
per-solve activation channel into the MPC and would be a day's work for a benefit that has not yet
been shown to be more than one near-fall. **Parked**: `activate: false` stays in the G1 config,
`humanT30b.yaml` / `humanT30c.yaml` remain as opt-ins, the constraint and its test stay in the tree,
`ds_load_tail.py` stays as the instrument that found the mechanism.

What this run bought, beyond the floor itself: (1) the plan's double-support Σfz dip in the first 60 ms
is **the** flat fall event (every baseline / 30 A fall or > 12° stumble that is not a first step has it,
170–225 N; nothing above 245 N exceeds 8°) - the next flat work targets that dip through the handover
(why the rear foot unloads before the landing foot carries), not through a barrier; (2) the shipped
recipe falls on slope_10 `stops` (standing drift at the toe after the first stop, 8.6 s) and `omni`
(toe, turning, 9.4 s), and is 1 / 2 at the slope_5 crest in `omni` - three ramp-kink events that are the
next thread; (3) first steps from standing are a thread of their own (baseline omni 20.47 s +15°,
T30b_2 omni 20.97 s +32°, baseline slope_10 turns run 2 `ramp → 0.4` 18° p-p).

## Run 31 - the handover (thread 1 of the post-run-30 plan)

**The target.** Run 30 B established the event: in the first 60 ms of double support the plan's Σfz
drops to 170–225 N (a_z ≈ −0.3..−0.5 g planned) at every flat fall or > 12° stumble that is not a first
step, and never below 245 N at a quiet touchdown. Σfz is pinned by the RNEA base rows, so the dip *is*
a planned downward acceleration of the body - the plan chooses to let the body drop while the weight
changes feet. Run 30 A's anatomy said why: the bad touchdown finds the body 1–2 cm *above* its
heel-strike height reference and not descending, and the plan buys the 2 cm with the support it is
handing over. Lowering the height weight (30 A) removed that dip and created others on acceleration
(the body below its reference, the plan not lifting it); a floor on the sum (30 B) removed it on the
flat and broke the ramp kinks. The handover rule we want - *do not dive for the height reference
while the weight is changing feet* - has to act on the dive, not on the height error or the sum.

**Instrument.** `tests/tuning/suite/handover.json` (opt-in, `SCRIPTS=handover`): the touchdowns where
the dip occurs, concentrated - a 0 → 0.5 start, three 0.4 → 0.8 → 0.4 cycles, then three stop / start
cycles; 12 transitions in 54 s, where the six-script suite offered the 0.8 → 0.5 decel once per run.
Scored by the suite metrics plus `ds_load_tail.py` (phases < 245 N, lowest first-60 ms Σfz, run-wide
p1). Two baseline runs first, to know the script's own event rate.

**31 A - vz damping** (`humanT31a` 5 → 30, `humanT31b` 5 → 100): the base vertical-velocity weight is
the one base-velocity weight sitting at 5 where vx / vy / rates sit at 100 / 50 / 30; a 2 cm height
error at weight 50 costs 0.02 and the −0.3 m/s dive that pays it costs 0.45 at vz weight 5 - the plan
is told the dive is nearly free. At 30 / 100 the dive costs 2.7 / 9 and the plan should pay the 2 cm
slower, across the whole double support, with the landing foot carrying its share by then. Expected
cost: a slower height response everywhere; the guard is the slope_5 suite once the flat says yes.
(Written before the result; the ramp remark that stood here was wrong - see the 31 A result below:
the velocity reference is vz = 0, so a vz weight does bias the slope descent.)

**31 A result (handover script, one run each; baselines `humanT29eH`, `humanT29eH_2`).** The script
produces the event: baseline run 1 had it once in 65 double supports (45.58 s, plan Σ 175 N with the
landing foot at 104 N and the rear at 70 N, +4.5° pitch over the next 100 ms); run 2 none (lowest
266 N). So the event rate is about one per two runs - enough to see a mechanism, not enough to count.

| run | phases | < 245 N | < 300 N | median | lowest (landing / rear fz) | p1 all DS | contact_sync advanced | knee_ms ° | hip_rom ° | z_m 0.5 | steady jerk | trans jerk max |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| humanT29eH | 65 | 1 | 9 | 315 | 175 (104 / 70) | 285 | 56 | 35.3 | 52.6 | 0.739 | 40.4 | 74.0 |
| humanT29eH_2 | 63 | 0 | 11 | 316 | 266 (90 / 176) | 294 | 55 | 35.3 | 52.7 | 0.739 | 37.8 | 64.9 |
| humanT31a (vz 30) | 63 | 0 | 8 | 319 | 258 (150 / 108) | 286 | 39 | 44.1 | 56.0 | 0.734 | 31.7 | 57.2 |
| humanT31b (vz 100) | 62 | 1 | 35 | 296 | 238 (142 / 97) | 279 | 30 | 45.8 | 57.4 | 0.734 | 29.6 | 52.7 |

Three things the table says. (1) The dive is cost-driven: with the vz weight up, the five lowest
double supports of each candidate all have the *landing* foot carrying 134-165 N at the minimum
(baseline: 90-117 N, or both feet unloaded at the event), the pitch response is within ±1°, and the
touchdowns come back onto the schedule - `contact_sync advanced` 56 → 39 → 30 per run, the double
supports a uniform 248 ms where the baseline's were 124-232 ms. The body dropping early is what
brings the foot down early; the early foot is what starts the handover before the body is ready.
(2) Weight 100 is too much: it pulls the whole double-support Σ distribution down (35 of 62 phases
under 300 N, median 296) - the body no longer decelerates its descent in DS at all, it just never
descends. (3) The cost is paid in the single support: `knee_ms` 35 → 44 / 46°, `hip_rom` +3.5 / +5°,
`z_m` −5 mm at 0.5 m/s. A global vz weight damps the vault - the body's rise over the stance leg and
its descent into the next double support, which is the human part of the stride - and the gait
becomes a flat-pelvis crouch. The template says humans walk at knee_ms 5-10°; 35 → 44 is the wrong
direction, and the suite's jerk wins (−20 %) are the same flattening. Not shippable as a yaml, but
the mechanism is confirmed and the lever is right in kind: the dive, not the height error or the sum.
A second thing the yaml route cannot fix: the base velocity reference is vz = 0 always
(`WbIdMpcTargetTrajectoriesCalculator::commandedVelocityToTargetTrajectories`), so on a ramp a vz
weight fights the slope descent (vx tan θ ≈ 0.09 m/s on 10° at 0.5 m/s) all the time, not only the
error rate - the docs line above about the terrain plane was wrong.

**31 C/D/E - double-support-only damping (code).** `WbIdDoubleSupportVerticalVelocityCost`
(`src/mpc/wb_id/cost/`, state cost, `tests/wb_id_double_support_vertical_velocity_test.cpp`):
0.5 w (vz − vz_ref)² on the nodes whose planned mode has both feet down, vz_ref from the target
trajectories (0 today), optional touchdown window with the load-share cost's (1 − τ/window)² shape.
Single support keeps the shipped weight 5, so the vault is free; the plan arrives at the switch with
its descent braked by the rear foot because the DS nodes ahead in the horizon price the velocity.
Keys `ocs2.costs.doubleSupportVerticalVelocityWeight` / `...Window`, shipped 0.0 (not registered; the
G1 yaml and the tuning recipes carry the keys at 0 so `make_config` can set them). `humanT31c` w 30
whole DS, `humanT31d` w 100 whole DS, `humanT31e` w 100 in the first 0.12 s after each planned
touchdown. Read: the handover script's `ds_load_tail` tail (lowest phase ≥ 258 with the landing foot
loaded, p1 ≥ 285, median ≥ 310) *and* `knee_ms` within 2° of 35 and `z_m` within 2 mm - the proof
that the damping stays out of the single support. Slope duty: the ramp bias is w (vx tan θ)² per DS
node only (0.23 at w 30), the slope_5 suite is the guard once the flat says yes.

**31 C/D/E result (handover script, one run each, baseline `humanT29eH`).**

| run | < 300 N | median | lowest (landing / rear) | p1 all DS | min all DS | advanced | knee_ms ° | hip_rom ° | z_m 0.5 / 0.8 | steady jerk | trans jerk max |
|---|---|---|---|---|---|---|---|---|---|---|---|
| humanT29eH (baseline) | 9 | 315 | 175 (104 / 70) | 285 | 175 | 56 | 35.3 | 52.6 | 0.739 / 0.723 | 40.4 | 74.0 |
| humanT29eH_2 | 11 | 316 | 266 (90 / 176) | 294 | 223 | 55 | 35.3 | 52.7 | 0.739 / 0.722 | 37.8 | 64.9 |
| humanT31a (global vz 30) | 8 | 319 | 258 (150 / 108) | 286 | 243 | 39 | 44.1 | 56.0 | 0.734 / 0.721 | 31.7 | 57.2 |
| **humanT31c (DS vz 30)** | **1** | **326** | **297 (163 / 134)** | **309** | **245** | 52 | 41.2 | 55.2 | 0.736 / 0.718 | 32.0 | 55.6 |
| humanT31d (DS vz 100) | 24 | 306 | 266 (116 / 150) | 294 | 265 | 43 | 44.1 | 56.8 | 0.734 / 0.717 | 31.4 | 55.5 |
| humanT31e (DS vz 100, window 0.12) | 24 | 306 | 246 (135 / 112) | 266 | 220 | 44 | 43.0 | 55.8 | 0.737 / 0.716 | 34.4 | 65.6 |

31 C is the cleanest handover tail of any configuration measured so far: no double support under
297 N in its first 60 ms (baselines 175 / 266, the floor of run 30 B was set at 245), p1 of all DS
samples 309 against 285-294, the median *up* (326 against 315: the plan decelerates the descent in
DS instead of letting the body drop), and at every one of its lowest phases the landing foot
carries 148-172 N with the rear at 134-158 - the equal-split handover the T30b omni events had, at
a healthy total. And it does it without putting the feet on schedule (`advanced` 52, baseline 56):
the early foot is still early, the plan simply no longer dives on it, so the schedule effect of
31 A was the single-support damping, not the cure. Weight 100 (31 D) overshoots like 31 B - median
down to 306, 24 phases under 300, the body never descending in DS - and the touchdown window (31 E)
is a dead end: concentrating weight 100 in the first 0.12 s makes a cliff at the window's end, p1
266 and a 220 N sample, worse than the baseline. Do not retry windows.

The cost 31 C still pays: `knee_ms` 35 → 41° (+5 at 0.4, +7 at 0.5, +6 at 0.8), `hip_rom` +2.6°,
`z_m` −3 mm at 0.5 and −5 mm at 0.8 m/s. Less than the global weight's +9°, but the same thing: with
vz priced through a double support that is 35 % of the stride at 0.5 m/s, the plan finishes the
vault's descent before the switch by vaulting less, and the pelvis rides flatter and lower. The
human pattern is not vz = 0 in double support - the body arrives descending and the landing foot
brakes it (Σ > m g, the loading-response peak); what the human never does is *accelerate* down in
DS, which is the 30 B floor's statement (acceleration), not this cost's (velocity). 30 B held the
flat tail with the template scores unchanged and was parked only for the slope falls, which were
never read with `fall_anatomy` and sit on the ramp kinks (thread 2) - a possibility to keep open:
the floor was right on the flat and the kink reference is what broke it on the ramps.

**Next: the dose ladder below 30** (`humanT31f` 8, `humanT31g` 15), one handover run each. Read:
the tail (lowest phase, p1, median) against knee_ms; the acceptance is p1 ≥ 300 with knee_ms within
2° of 35. If the curve does not offer that point, the velocity cost is the wrong statement and the
work moves to the floor's slope failure (thread 2's kinks) rather than to more vz weights.

**Dose ladder result (handover script, one run each).**

| DS vz weight | run | phases < 300 N | median | lowest (landing / rear) | p1 all DS | min all DS | knee_ms ° (0.4 / 0.5 / 0.8) | hip_rom ° | z_m 0.5 / 0.8 | steady jerk | trans jerk max |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | humanT29eH | 9 | 315 | 175 (104 / 70) | 285 | 175 | 35.3 (33.3 / 32.0 / 40.6) | 52.6 | 0.739 / 0.723 | 40.4 | 74.0 |
| 0 | humanT29eH_2 | 11 | 316 | 266 (90 / 176) | 294 | 223 | 35.3 | 52.7 | 0.739 / 0.722 | 37.8 | 64.9 |
| 8 | humanT31f | 3 | 326 | 284 (138 / 146) | 302 | 229 | 38.0 (35.2 / 35.2 / 42.5) | 53.8 | 0.738 / 0.721 | 34.3 | 64.9 |
| 15 | humanT31g | 1 | 332 | 285 (163 / 122) | 304 | 239 | 39.1 (36.1 / 36.8 / 44.3) | 54.2 | 0.737 / 0.721 | 34.0 | 59.6 |
| 30 | humanT31c | 1 | 326 | 297 (163 / 134) | 309 | 245 | 41.2 (37.9 / 38.9 / 46.7) | 55.2 | 0.736 / 0.718 | 32.0 | 55.6 |
| 100 | humanT31d | 24 | 306 | 266 (116 / 150) | 294 | 265 | 44.1 | 56.8 | 0.734 / 0.717 | 31.4 | 55.5 |

The curve is a log: the first 8 of weight buy most of the tail (phases under 300 N 9-11 → 3, p1
+8..+17, no first-60 ms minimum under 284 N in 63 phases) for +2.7° of knee at mid stance (+2 at
0.4 and 0.8, +3 at 0.5), the next 22 buy 13 N of p1 for another +3°, and 100 loses the tail again.
There is no point on it that meets the acceptance as written (p1 ≥ 300 *and* knee within 2° of 35):
the velocity statement always costs some vault. Weight 8 is the knee of the curve - z_m unchanged
(0.738 / 0.721 against 0.739 / 0.723), hl_leg 12.41 against 12.39, hip_rom +1.2°, steady jerk
−15 %, and its lowest phases include the rear-foot-carrying kind (89 / 204, 88 / 215, 96 / 211 N at
Σ 293-308): a late landing foot no longer makes the body drop, which is the handover rule in the
form the data asked for. One run of a one-per-two-runs event is not a fall-rate measurement - the
tail shift is the evidence, the full suite is the gate.

**Next: `humanT31f` through the full flat suite against `humanT29eF`** (six scripts; the template
scores come from the speeds holds there, with 0.2 / 0.5 / 0.8). Gate: 0 falls, the steady metrics
and `hl_leg` / `z_m` / `arm_amp` within noise, `knee_ms` no more than +3° (the handover script's
own reading, accepted as the price of the tail if the fall count and the omni stumbles come down),
`ds_load_tail` on the six cases with no phase under 245 N. Then slope_5 (the ramp guard, vz_ref = 0
on a slope). If knee_ms moves more than that on the suite, the velocity cost is parked and the
floor (acceleration statement, no vault cost on the flat) is re-examined on the kinks of thread 2.

**humanT31f, full flat suite, run 1 (`humanT31f_1` vs `humanT29eF`).** 0 falls in six scripts.
Steady jerk 27.5 against 29.8 (−8 %), acc_hf 0.456 / 0.493, tau_rate 156 / 162, transition jerk
mean 34.8 / 38.8 and max 57.9 / 110.6 (the baseline's spike is its second start in `stops`, 31f
41.7 there), v_err_max 0.195 / 0.192, solve_hz 43.6 / 40.8. Template: `hl_leg` 11.44 / 11.42,
`arm_amp` 5.52 / 5.50, `z_m` unchanged in every hold (0.744 / 0.738-0.739 / 0.725 against
0.745 / 0.739-0.740 / 0.723), `hip_rom` 49.7 / 48.8, **`knee_ms` 35.7 / 32.6 (+3.1°**: +2.2 at
0.2, +4 at 0.5, +2.7 at 0.8, +2.7 at 0.4 in turns, +5.7 in omni's 0.6 hold). The handover tail across
the 253 double supports of the six scripts: **no first-60 ms minimum under 245 N** (the baseline
and 30 A suites had 170-225 N at every pitch > 12° touchdown), lowest 282 N, medians 325-343, p1
294-318. The two 282 N phases are the run's two pitch events and neither is a dip: `lateral`
42.18 s, the first step of the standing → (0.3, 0.1) start, +12.8° with the landing foot at 103 N
and the rear at 179 N (the first-step-from-standing stumble, the separate thread), and `omni`
38.15 s, the 0.6 → (0.2, 0.1) deceleration, +4.3° (that transition's pitch_pp 12.4°, the 0.6 hold's
9.7°: the omni turning-while-decelerating stumbles persist at the T30b magnitude, with the sum
healthy - they were never the dip).

Against the gate: falls, steady metrics, hl_leg, z_m, arm_amp pass; knee_ms sits on the +3° line
(3.06). The reading of the knee: humans stand at 5-10° at mid stance, the recipe at 32.6, 31f at
35.7 - the recipe is 25° away from the template either way and the 3° is the vault the velocity
cost takes in exchange for a handover with no dive in 253 switches. Accepted as a candidate, not
yet as the recipe: the second flat run and the slope_5 suite (vz_ref = 0 on a slope, the cost's
known bias) decide.

**Flat run 2 (`humanT31f_2`)** repeats run 1 to the decimal: 0 falls, steady jerk 27.8 / acc_hf
0.442 / tau_rate 156, transition jerk mean 33.7 and max 58.1, hl_leg 11.43, arm_amp 5.52, z_m
0.744 / 0.738 / 0.721, **knee_ms 35.7 again** (+3.1° is the cost, not noise). Tail: 256 double
supports, none under 245 N in the first 60 ms, lowest 275 N (`stops` 39.90 s, the third start
from standing, +4.9° - the first-step family again), medians 325-344. The flat verdict holds on two
runs: the dive is gone, the steady metrics improve, the template pays 3° of knee.

**slope_5 (`humanT31f_S5` vs `humanT29eS5`): guards-fail.** One fall - `omni`, 19.6 s after the
command, the 0.6 m/s segment over the crest (the baseline's own 1-in-2 event: `humanT29eS5_2` fell
there at 26.2 s, `humanT29eS5` survived it at jerk 70.5), so one sample cannot say whether the cost
made it likelier. But the kinks are visibly worse in the surviving scripts: `backward`'s final stop
on the crest pitched 17.4° (baseline segment jerk 22.6 → 36.4, acc_hf 0.46 → 0.71, cap 1 → 84 %),
`turns`' climb onset while turning 39 / 35 → 67 / 60 (ramp / hold jerk, z_m 0.793 → 0.805), the
`speeds` stop on the lower kink 5.4° and 23 → 30. On the uniform ramp sections the candidate is
equal or better (speeds / stops / lateral holds 22-30 against 24-29, the vz_ref = 0 bias is
invisible at 5°). The reading: at a kink the height reference moves with the legs by centimetres
inside one or two steps; damping the vertical velocity in double support leaves that move to the
single support, where one foot pays it, and the kink stumbles grow. The flat handover rule and the
ramp kinks are coupled through the same reference - which is thread 2's subject, and the same
place run 30 B's floor failed.

**Decision:** `humanT31f` is held as the flat candidate (two runs, gate passed at knee_ms +3°),
not shipped: the slope guard fails. Thread 1 pauses here and thread 2 (the ramp kinks) starts,
because the kink reference is the shared root of the baseline's slope falls, 30 B's slope falls
and 31f's; the slope guard for 31f is re-run on top of the kink fix. Reads requested first:
`fall_anatomy` on the S5 omni fall and on backward's 17.4° stop, `ds_load_tail` on both cases (is
the dive back on the slope, or is this the kink's own mechanism with the sum healthy?).

**slope_5 `ds_load_tail` (31f): the sum is healthy, the dive is not back.** omni 24 DS phases
20.0..38.6 s, backward 46, turns 51; outside the fall itself none is below 245 N (lowest 290 N in
backward at 25.29 s, 297 N in turns at 36.38 s; medians 331-341 N, p1 302-311 N over all DS
samples, i.e. *higher* than the flat tail's 266-317). The crest kink steps in backward (the 17.4°
stop) and turns (the climb-onset-while-turning segment) all plan Σfz ≥ 290 N in the first 60 ms
with pitch change ≤ +2.1° over the next 100 ms. The only entry < 245 N is omni's 36.995 s phase
(129 N, other foot −58 N, +16.3° in 100 ms, 46 ms long): that is the fall, not its cause - the
previous touchdown at 35.585 s is clean (306 N, +0.3°), and the 1.4 s gap between the two (a
0.6 m/s step period is ~0.7 s) says a swing did not end in a planned touchdown over the crest.
So the kink stumbles are their own mechanism with the load sum intact; the anatomy read on
omni's last 2 s and on backward's final `ramp -> 0` segment decides whether it is the height
reference moving at the tier change or the swing foot meeting the crest at the wrong height.

**slope_5 `fall_anatomy` (31f): three touchdowns, three tier mismatches, no load dive.** The three windows
(omni's last 2 s, backward's final `ramp -> 0`, turns' `ramp -> (0.4, 0.5)`) each end at a touchdown whose
sole met the ground at a height the plan did not expect; the plan's load through them is ordinary
(landing / other 135-190 / 170-230 N at +20 ms), the DS vz cost is not in the chain.

- **omni, the fall (crest, uphill, 0.6 m/s): a late landing.** Right foot at the planned switch
  (36.31 s): 1.0 cm above the plan's ground, descending; the WBC touchdown search ran **102 ms**
  (every other search in the three windows is 10-32 ms) while the foot came down 1.0 -> -0.1 cm in
  the air; the plan already loaded it (135 -> 205 N) so the trailing foot on the ramp carried the base
  alone and the TRUE pitch went 1.6 -> 8.8 deg in that 100 ms; the impact at 36.41 snapped it to
  -5.3 deg (right knee 81 Nm); the left foot lifted at 36.56 with the base leaning back, and the
  pitch oscillation diverged through the single support (2 -> 21 deg in 300 ms, right ankle pitch at
  its 50 Nm limit from 36.55, base 15 cm ahead of the foot); the left foot landed 9 cm behind at
  37.00 (plan 187 / -58 N - the 129 N tail entry) and the robot fell at 37.06. Ground beyond an
  uphill crest is lower than the ramp's extension: the plane under the two ramp feet put the
  touchdown ~1 cm high, and `contactSync.lateWindow` is 0 (no hold for a foot still in the air at
  its planned event; the run 28 probe is off).
- **backward, the 17.4 deg stop on the crest: an on-time landing, then an impulse.** Right foot
  -0.2 cm at the switch, search 32 ms, pitch 0.3 deg at 52.68; **387 deg/s** TRUE pitch rate at
  52.72, 16.4 deg by 52.76, right ankle pitch at 50 Nm; the plan's 431 / 37 N and +214 N fx at
  +100 ms are its reaction to the 16 deg, not the cause. A 400 deg/s impulse 40 ms after a clean
  contact is a mechanical event at the foot - the candidate is a sole pitched for the ramp landing
  on the flat top (heel edge first, ~17 mm toe gap over a 20 cm sole at 5 deg) and rotating flat
  when loaded. The sole angle was not in the telemetry; `fall_anatomy` now prints it (below).
- **turns, the climb onset: early contacts, no searches.** Three touchdowns at 36.38 / 37.11 /
  37.83 with the sole **1.6-1.8 cm above the plan's ground** at the switch and vz only -0.08 to
  -0.13 (on the ground already, no search triggered): the ramp rises ahead of a plane that still
  reads flat, the foot meets it early while moving forward and turning; 37.83's touchdown put
  left hip roll at 124 Nm (90 %), hip pitch 85 Nm (97 %), waist roll at its limit - the kink
  stumble (segment jerk 66.8) is a trip, not a dive. Plan fz on those landings 81-164 N at +20 ms,
  pitch change <= 2 deg.

So the kink mechanism is the touchdown geometry, in both directions: the plane fitted under the stance
feet (`TerrainSpeedCap` gradient, `SlopeFootReference` heights and sole normal) cannot see the next
tier, so the first step onto it lands 1-2 cm early (lower kink) or 1 cm late with a 100 ms search
(crest), with the sole pitched for the tier it left. The base height reference moving at the kink
(`adaptToCurrentGroundHeight`: mean of the stance soles in double support, the single sole in
single support, slewed at `maxStepPerSolve` 2 mm per solve) is downstream of that and smooth; it
is not what the three windows show. **Tooling (this commit):** `fall_anatomy.py` section 3b prints,
per touchdown, the followed plane's angle, the planned next-touchdown height, the landing sole's
obs - plan height at the switch and +50 ms, and - with `mujoco` (`pip install mujoco` in the replay
venv), the MJCF and ground truth - the sole's toe-up angle in the world at -50 / 0 / +50 ms against
the plane, with the edge gap that mismatch implies. Next read: the same three commands; the decision
it makes is between (a) touchdown robustness - a late hold (`contactSync.lateWindow` > 0 /
the run 28 probe) for the crest and an earlier accepted contact for the lower kink - and (b) the
sole's orientation at a tier change, if the angle read shows the 5 deg mismatch.

**Sole-angle read, first pass (the plane column was read from the wrong stream - `terrain/*` is solver
telemetry, fixed in the next commit - so only the soles count here).** omni's crest landing (36.31, right
foot): sole +0.1 deg at -50 ms, **+2.7 at the switch, +7.2 at +50 ms** - the sole rotated toe-up 7 deg in
the 100 ms the search ran, i.e. it was pivoting, not resting: a sole across the crest line (toe on the top,
heel over the ramp, the planned CoP 2.3-2.6 cm behind centre) drops its heel toward the ramp exactly so.
backward's crest stop (52.65, right foot): landing sole **-1.0 deg and still -1.0 at +50 ms** through the
387 deg/s impulse - that sole did not slap; the next two landings read +3.5 -> +5.0 deg, so the stop
straddles the crest with one foot on each tier and the stance (left) foot, planned CoP -8.9 cm (its heel
edge), is the suspect for the impulse. turns' climb onset (36.38 / 37.11 / 37.83): soles **+2.8 -> +4.7,
+1.4 -> +3.1 -> +4.9, +4.2 -> +4.6 deg** - pitched toward the ramp before contact (the follow-slope
orientation was active), landing 1.6-1.8 cm above the plan's ground. `fall_anatomy` 3b now reads the
plane / next-touchdown / cap from the solver stream and prints both soles at -50 / 0 / +50 / +100 ms.

**31 B (code, if the ladder is inconclusive) - reference re-anchoring**: at every touchdown the height
reference restarts from the measured height and glides to the template's over the double support,
so a 2 cm surprise at the switch is zero error, not a dive. **31 C (code) - measured-contact gating**:
the plan's landing-foot load share conditioned on the whole-body layer's contact detection, the rule
"the rear foot stays loaded until the landing foot is measurably carrying weight" taken literally;
needs a contact flag through the observation. The order is by cost; A is a yaml.

## Run 32 - the ramp kinks (thread 2): the loaded sole is re-targeted when the plane changes

**The second sole read (plane / next-td from the solver stream, both soles at -50 / 0 / +50 / +100 ms;
`fall_anatomy` 3b, `e3bf4e2`):**

| case | touchdown | plane at -50 ms | next td | landing sole -50 / 0 / +50 / +100 ms | stance sole |
|---|---|---|---|---|---|
| omni | 35.59 L | none (cap 0.30) | -1.9 cm | -0.1 / -0.5 / -0.5 / -0.5 | -0.9 flat |
| omni | **36.31 R** (the fall's step) | **none** | +0.8 cm | **+0.1 / +2.7 / +7.2 / +6.9** | -0.5 flat |
| omni | 37.00 L | **-7.9 deg** (cap 0.10) | -6.3 cm | -0.5 / 0.0 / +0.8 / +0.4 | ~0 |
| backward | **52.65 R** (the 17.4 deg stop) | **none** (cap none) | -0.1 cm | **-0.9 / -1.0 / -1.0 / +5.0** | +5.0 throughout |
| backward | 53.37 L | +5.1 deg | -1.1 cm | +3.5 / +3.2 / +5.0 / +5.0 | +5.0 |
| backward | 54.09 R | +5.1 deg | +0.4 cm | +3.5 / +4.7 / +5.0 / +5.0 | +5.0 |
| turns | 34.24-35.68 | none | flat | ~0 | ~0 |
| turns | 36.38 L (first ramp step) | **none** | flat | +2.8 / +4.7 / +4.8 / +4.8 | +0.2 |
| turns | 37.11 R | +3.9 deg (cap 0.30) | +1.4 cm | +1.4 / +3.1 / +4.9 / +4.9 | +4.8 |
| turns | 37.83 L | +3.4 deg | +0.5 cm | +4.2 / +4.2 / +4.6 / +4.6 | +4.9 |

**The mechanism.** The plane the cap reads is one gradient for both feet (`slopeGradientX_/Y_`), and
`getContactNormal(foot, time)` hands it to the stance orientation equality (`footMotionEquality`,
`orientationErrorGain` 100, a hard constraint on the foot's angular acceleration), the friction cone and the
foot cost - for the foot already on the ground as much as for the one about to land. At a tier change the
plane reads `none` at the touchdown (the two soles disagree with the plane that stood) and flips to the new
plane one or two solves later, when the new double-support sample is taken. The loaded sole on the other
tier is then re-targeted by 5-8 deg and the equality rotates it onto its edge within 50 ms:

- backward's stop: the right foot landed on the flat tier level (-1.0 deg, on time, 32 ms search, plan
  `none`) and stayed level for 50 ms; between +50 and +100 ms the plane became +5.1 deg and **the sole on
  the flat tier went to +5.0 deg** - standing on its heel edge with its toe 17 mm in the air - and the
  TRUE pitch rate peaked at 387 deg/s at exactly that instant (52.72); the left foot on the ramp read
  +5.0 throughout (nothing moved there). The 431 / 37 N plan at +100 ms is the reaction.
- omni's fall: the right foot landed level (+0.1, plane `none`) and **rotated to +7.2 deg within 50 ms**
  of the switch; the plane that followed reads 7.9 deg (its sign, -7.9 "descending ahead", does not match
  a toe-up sole and is itself suspect - a plane fitted through a sole that is rotating is not a plane);
  the base pitched 7 deg in the same 100 ms, the impact at 36.41, the diverging single support, the fall.
- turns' first ramp steps: the soles reach +4.7 deg *before* the switch (the swing foot meets the ramp
  early, 1.6-1.8 cm above the flat plan) and the ground, not the plane, sets them; the plane follows
  (+3.9) one step later. No impulse, because the sole was already where the ground wanted it when the
  target moved to it. That is the difference between a kink that is walked and one that is not.

The touchdown height at a kink (1 cm high at the crest, 1.6-1.8 cm early at the onset, `lateWindow` 0) is
real but secondary: backward's foot landed on time and still took the impulse; turns' feet landed early and
did not. The base height reference (mean of the stance soles, slewed 2 mm / solve) is not in any of the
three chains.

**32 A (code, this commit): `reference.groundHeight.stanceNormalMeasured`.** On: for a foot in contact at
the solve start, the contact normal over its current contact phase is its measured sole normal at the solve
start (the contact frame's z axis - the quantity `rotationMatrixDistanceToPlane` compares, so the stance
tilt error is zero at the solve start by construction and the equality holds the sole where the ground put
it and damps it; the friction cone stands on the sole the foot actually has). A future contact phase - the
swing foot's landing - keeps the plane's normal (followSlope) or the vertical, so the landing orientation
is unchanged. A sole more than 60 deg from level is not held (plane normal). Off (default, G1, humanT25c,
humanT29): the run 25 C behaviour. Wiring: `SwitchedModelReferenceManager::updateStanceNormals` (after
contactSync and the cap, before the height / swing updates), `getContactNormal` consults it before the
plane; schema key, builder, interface config, G1 key off with the comment, the key in the tuning yamls
from T25c on, `StanceNormalMeasuredContractTest` in `tests/slope_foot_reference_contract_test.py`.
Candidate `config/tuning/humanT32a.yaml` = humanT29 (the shipped recipe) + the flag, on its own first -
the slope guard failed on the baseline too, so the kink fix is measured against humanT29, and 31f is
layered on afterwards.

What it changes on flat ground: a sole that lands a degree or two tilted is held, not levelled, for that
stance (the ground levels it; the equality only damps). The flat gate (0 falls, steady / hl_leg / z_m /
knee_ms within noise, tail clean) is the check on that. Expected on slope_5: backward's crest stop loses
the impulse (the right sole stays level), omni's crest step keeps its level sole through the search, turns
unchanged. Not expected to fix: the 1 cm-high crest touchdown and its 100 ms search (32 B, the late hold).

Runs: flat `tests/tuning/run_suite.sh humanT32a_1 config/tuning/humanT32a.yaml humanT29eF` (full build:
the reference manager changed), then `TERRAIN=slope_5 SKIP_BUILD=1 tests/tuning/run_suite.sh humanT32a_S5
config/tuning/humanT32a.yaml humanT29eS5`, then slope_10 vs `humanT29eS10`. Reads: `fall_anatomy` 3b on
`humanT32a_S5__backward --segment 'ramp -> vx +0.0 vy +0.0 w +0.0'` and on `humanT32a_S5__omni` (whole
crest crossing), `ds_load_tail` on the six flat dirs.

### Run 32 A′ - humanT32a measured: flat *fails* (speeds, the 0.8 → 0.5 brake), slope_5 no gain; the key becomes a mode

**Flat `humanT32a_1` vs `humanT29eF`: guards-fail, 1 fall.** `speeds` fell at 23.2 s in the second
`ramp -> vx +0.5` (the brake from 0.8: segment jerk 248, acc_hf 4.05, v_err 0.64, trunk tilt 0.80 at the
bring-up fault, equality SSE max 162, and `terrain steps 1 cap 7 %@0.32` - the plane fitter found a 0.3
incline on flat ground). The other five cases: 0 falls, steady jerk 31.4 vs 29.8, hl_leg 11.6 vs 11.4,
knee_ms 32.8 vs 32.6, z_m within noise; arm_acc 1.543 (guard 1.505), solve_hz 33.0 (guard 36.7, utilisation
240-300 %). **slope_5 `humanT32a_S5` vs `humanT29eS5`: 0 falls, "no gain".** Steady jerk 23.6 vs 24.7, trans
max 48.4 vs 47.9; omni's crest step survived (`hold vx +0.6` pitch_pp 27.6°, jerk 74.7 ≈ baseline 70.5);
backward's crest stop pitch_pp 6.05° (17.4° on 31f) but the segment still carries trans jerk 44.4 /
tau_rate 257 / ang_jrk 13 against the baseline's 22.6, with 2 terrain steps and cap 99 %@0.24.

**3b after the hold (backward crest stop):** R 52.65 plane +2.2° (cap 0.50) | sole −0.4 / −1.3 / +0.5 /
**+5.0**, stance +5.0; L 53.37 plane none | +0.9 / +1.5 / +2.4 / +5.0; R 54.09 plane +4.9° | +2.3 / +3.9 /
+5.0 / +5.0. omni 32.70-35.59 (flat approach) all soles ≈ −1°, plane none → −0.7° (the crest crossing
≥ 36 s was not in the pasted window). So the loaded sole on the flat tier *still* goes to +5° by +100 ms
with the measured hold on. That is what the mode does by construction: the hold is re-read every solve from
the sole the foot *has*, so once the orientation equality (or the ground) has rotated the sole a degree,
the next solve holds the rotated sole - the hold tracks, it does not anchor. On the ramp step it is also
what levels a heel-struck sole that is lost: on flat ground the plane normal is the vertical and the
equality pulls a sole that lands 2° tilted flat; measured holds the 2°. That is the brake fall: 0.8 → 0.5
is the hardest heel strike in the suite, the sole was held on its heel edge, the CoP had nowhere to go.

**Decision: 32 A (measured) is rejected; the key is replaced by a mode.** `reference.groundHeight.
stanceNormalMode: plane | latched | measured` (string, validated in the builder; default and shipped
`plane` = the run 25 C behaviour; `measured` kept for the record under `humanT32a`). **32 B = `latched`:
a foot keeps the *plane* normal that stood when its contact began, for the whole contact phase**
(`stanceNormalHeld_[foot]` remembers that the foot was in contact at the previous solve; out of contact it
forgets; the next landing is planned on the plane as read then). Flat ground is bit-identical to `plane`
(the latched normal is the vertical), so the levelling of a heel-struck sole is kept; on the ramp a sole
that landed under `none` stays under the vertical when the plane flips to +5° one or two solves later -
the re-targeting that made the 387°/s impulse cannot happen - and the foot that lands on the +5° plane is
held to +5°. The cost: a foot that latched a half-converged plane (R 52.65 latched +2.2°, the fit reached
+4.9° one step later) is held to that for its stance; the equality then disagrees with the ground by ~3°
for that step, which `plane` would have corrected (and which `plane` turns into the kink). The cap and the
landing orientation are untouched. Candidate `config/tuning/humanT32b.yaml` = humanT29 + `latched`;
`StanceNormalModeContractTest` replaces the 32 A test (schema default and one_of, both candidates equal
the shipped recipe up to the key, builder validation, interface mapping, the update after contactSync and
the cap, latch / forget / measured / until-end-of-phase in `updateStanceNormals`).

Runs: flat `tests/tuning/run_suite.sh humanT32b_1 config/tuning/humanT32b.yaml humanT29eF` (full build),
then `TERRAIN=slope_5 SKIP_BUILD=1 tests/tuning/run_suite.sh humanT32b_S5 config/tuning/humanT32b.yaml
humanT29eS5`, then slope_10 vs `humanT29eS10`. Reads: `fall_anatomy` 3b on `humanT32b_S5__backward
--segment 'ramp -> vx +0.0 vy +0.0 w +0.0'` (expect R 52.65's stance sole to stay ≈ −1°) and on
`humanT32b_S5__omni --segment 'ramp -> vx +0.6 vy +0.0 w +0.0' --before 2.0` (the crest crossing, 36-37 s).
Still owed from 32 A: `fall_anatomy` on `humanT32a_1__speeds` (23.2 s) - useful only as a record now.

### Run 32 B′ - humanT32b latched: flat gate passes (WINNER on the outlier, else noise), slope_5 0 falls / "no gain"; the kink moved, it did not go

**Flat `humanT32b_1` vs `humanT29eF`: 0 falls, verdict WINNER** on transition_jerk_max 65.8 vs 110.6 - that is the
baseline's one-off in `stops` (31f won on the same number); everything else is noise: steady jerk 28.6 vs 29.8,
acc_hf 0.470 vs 0.493, hl_leg 11.41 vs 11.42, knee_ms 32.7 vs 32.6, z_m equal, arm_acc 1.33 vs 1.31, solve_hz 43.3,
terrain steps 0 / cap 0 % in all six cases. As designed: on flat the latched normal is the vertical. The gate passes.

**slope_5 `humanT32b_S5` vs `humanT29eS5`: 0 falls, "no gain".** Steady jerk 24.0 vs 24.7, trans max 46.4 vs 47.9,
trans tau_rate max 237 vs 278, limbs equal. Per crest:
- **omni's crest (hold vx +0.6, the 31f fall): better.** Jerk 52.2 vs 70.5, acc_hf 0.80 vs 0.95, tau_rate 263 vs 304,
  leg_jerk 617 vs 884, arm_acc 2.2 vs 4.6, pitch_pp 3.7° (32 A: 27.6°). But the two segments after it are worse
  (`ramp -> 0.2/0.1` 46.4 vs 38.8 with pitch_pp 8.6°, `hold 0.2/0.1` 44.5 vs 31.5): part of the kink moved later.
- **backward's crest stop: not fixed, moved.** `hold vx -0.2` jerk 43.3 vs 31.6, ang_jrk 12.5, pitch_pp 6.9°,
  tau_rate 250 vs 210, cap 42 %@0.37 with a terrain step; `ramp -> 0` 34.6 vs 22.6, pitch_pp 6.7°; the run ends with
  the plane at +0.074 / +0.088 (cap 100 %@0.30) and z_m 1.210 vs the baseline's 1.269 - the robot stopped ~6 cm
  lower, i.e. on the ramp side of the crest rather than on the top (it came up short while wobbling). 8 touchdown
  searches, the longest 60 ms (a late landing at the crest, the omni-31f mechanism).

**Read.** `latched` removes the re-targeting *impulse* (the loaded sole is never rotated by a later plane flip - omni's
crest shows it) but it keeps the *wrong* normal for a whole stance when the foot lands on the new tier before the
plane has flipped: walking backward up the ramp, the first foot on the flat top latches the ramp's −5° (the plane
still reads the ramp at that touchdown) and the orientation equality (gain 100) holds that sole 5° off its tier
for ~0.7 s - an edge-stand instead of a 50 ms impulse, which is the sustained 6.9° pitch wobble in `hold -0.2` and
the late landings. `plane` corrects that within 50 ms (and makes the kink doing it); `latched` never corrects it.
Both are wrong because **one plane cannot be right for two feet on two tiers**; the information that *is* right
is the loaded sole itself - which `measured` (32 A) read, but read every solve (so it tracked the rotation) and read
on flat heel strikes (so it stopped the levelling).

**Decision: humanT32b HELD** (flat-neutral, slope-neutral, not shipped; `plane` stays the recipe). **32 C, next:
mode `tier`** = `plane`, except that a foot the plan has loaded (its wrench state fz ≥ ~0.4 mg - there is no force
sensing; the wrench state is the last plan's wrench, i.e. the force the WBC is pressing the foot down with) whose
measured sole disagrees with the plane normal by ≥ 2° *while the plane reads an incline* (|gradient| ≥ 0.05 ≈ 3°)
latches its measured sole normal **once** and keeps it for the rest of the contact phase. Flat ground: the plane
reads none → never latches → identical to `plane` (heel strikes still levelled). Ramp tier under a plane that still
reads none: no latch → plane mode → when the plane flips to +5° the sole is already at +5° (the ground put it
there) → re-target with no error, no kink. Flat tier under a plane that reads the ramp (backward's crest, omni's
crest): the loaded sole reads ≈ 0°, disagrees by 5° → latched level for the stance → no impulse, no edge-stand.
The race to settle: the latch is taken at load, which is before the plane flip in every 3b record so far
(31f backward: plane none at TD, flipped at +50 ms; 32a backward: plane +2.2° at TD, sole still −1° at +25 ms).
Needs a 3b read of 32b first to confirm the edge-stand (the stance sole of the first flat-top foot in backward
should sit at ≈ −5° for its whole stance).

Reads owed: `fall_anatomy` 3b on `humanT32b_S5__backward --segment 'ramp -> vx -0.2 vy +0.0 w +0.0'` and
`--segment 'ramp -> vx +0.0 vy +0.0 w +0.0'`, and on `humanT32b_S5__omni --segment 'ramp -> vx +0.6 vy +0.0 w +0.0'
--before 2.0` and `--segment 'ramp -> vx +0.2 vy +0.1 w +0.0'`.

### Run 32 B″ - the 3b read of humanT32b: the latch *did* remove the crest impulse; backward's 6.9° is a different crest the baseline never reached

The slope_5 course (`description/mujoco/terrains/g1_slope_5.xml`, mirrored for backward): 6 m ramp up 5°,
a **2 m plateau** at +0.525 m, 6 m ramp down. `fall_anatomy` 3b on the three windows:

**backward `ramp -> vx -0.2` (45.95-49.75 s, the climb crest = the 31f / 32 A kink).** 46.67 L: plane −4.6°
(cap 0.30) | landing sole −4.5 / −3.3 / −1.7 / **0.0**, stance R **−1.0 / −1.0 / −1.0 / −1.0**. The left foot
landed oriented for the ramp (the plane at that touchdown) onto the flat top, edge-first by 4.5°, and the
ground rolled it flat in 100 ms (60 ms search while the toe carried it); the loaded right sole on the flat top
*stayed* at −1° - no re-targeting (31f: −1 → +5° at +50..+100 ms, 387°/s; 32 A: the same). TRUE pitch rate
peak **60°/s**, pitch −0.6 → +0.8°. Then 47.39 / 48.11 / 48.83 / 49.55: plane none, all soles 0.0, 12-16 ms
searches, pitch rates < 30°/s. **The latched normal did what it was built for at the crest where 31f kinked.**

**backward `ramp -> vx +0.0` (52.24-56.77 s).** z_m 1.217 → 1.210 vs the baseline's 1.267 → 1.269: the baseline
stopped *on* the plateau (0.744 + 0.525 = 1.269), 32b walked over its far edge (x = −9.5 m mirrored) and stopped
~0.6 m down the far ramp (the baseline was capped harder on the climb: 0.20-0.28 vs 0.30 m/s, ≈ 0.5 m less
distance over the same command). **The backward comparison is confounded: the baseline never saw the second
crest.** On that far ramp: 52.43 L plane +2.9° (half-converged; the ramp is +5°) | sole −0.3 at TD → +2.9 → **+5.0**,
stance R +5.0 throughout; pitch 0.7 → 5.3° in 100 ms, **156°/s**, plan fx +61 / +34 N at +100 ms catching it;
53.15 R the same (sole 0.0 → +5.0, pitch 1.4 → 7.2°). 53.87 L (plane +2.9, landed at +2.9, base vx −0.07):
clean; 54.59 R (plane +4.2, sole +3.5 at −50 ms, +4.5 at TD): clean, pitch 1.1 → 1.0. So the kink there is a
**landing** kink: the swing sole arrives level (−0.3 / 0.0°) on a +5° incline the plane has only half-learned,
toe-edge first by ~17 mm, and the body pitches over the toe while the foot rolls down; once the plane has
converged and the sole lands on it (54.59) there is nothing. The stance foot is at +5.0 throughout - no
re-targeting here either. The latched −4.6° / +2.9° did not hold the soles off the ground (the ground won in
100 ms both times); its visible cost is ankle pitch at 56-60 % of its 50 Nm, the top joint in both windows.

**omni `ramp -> vx +0.6` (32.80-36.52 s, the 31f fall).** Five landings, plane −1.2…−1.4° (the plateau's end,
0.30 cap), soles −0.9…−2.0 and stance soles unchanged through every touchdown, searches 10-24 ms, pitch rate
peak 22°/s. 36.31 R - the touchdown that was +1.0 cm high with a 102 ms search and 1.6 → 8.8° in 31f - is
+0.5 cm at the switch, a 24 ms search, pitch 0.7 → 1.2°. Two early contacts (34.14 L −1.9 cm, 35.59 L −1.1 cm
below plan, the plan braking fx −34 / −42 N just before them) are the 0.6 m/s descent, not the crest.

**Corrected read.** 32 B removes the loaded-sole re-targeting at a tier change (both crests the baseline and
31f kinked on are clean), and is flat-neutral by construction. What is left on slope_5 is not a stance-normal
mechanism: (1) the first steps onto a new incline before the plane has converged, where the swing sole lands
level on a 5° surface (the 156°/s at 52.43 / 53.15; 31f's omni late landing is the same family); (2) the plane
needs one to two double supports on the new tier to converge (+2.9° → +4.2° → +5°). **32 C `tier` is dropped** -
nothing in the 3b calls for it. The next thread is the landing on an unconverged plane (the sole's landing
orientation and the fitter's convergence), after the gate.

**Decision: humanT32b goes to the slope_10 gate**, and ships as the recipe if it is not worse than
`humanT29eS10` there (the shipped recipe already falls on slope_10 stops / omni). Reads still owed: 3b on
`humanT32b_S5__backward --segment 'hold vx -0.2 vy +0.0 w +0.0'` (the far crest itself, 49.75-52.24 s, where the
6.9° pitch_pp is) and `humanT32b_S5__omni --segment 'ramp -> vx +0.2 vy +0.1 w +0.0'` (pitch_pp 8.6°).
Tooling note: the "estimator height error > 2 cm, peak 52.6 cm" first-anomaly line is the plateau height
(the estimator is in the plan frame), not an estimator fault - to be silenced on terrain.

### Run 32 B‴ - the slope_10 gate: humanT32b *fails* (3 falls, one of them new); the two owed slope_5 reads confirm the landing family

**The two slope_5 reads first** (`humanT32b_S5`, both pasted before the gate ran). backward `hold vx -0.2`
(48.85-52.74 s, the far crest, pitch_pp 6.9°): 49.55 / 50.27 / 50.99 plane none, soles ≤ 1°, nothing. 51.71 R
plane **none** (the plateau's end: the fitter has no tier yet), landing sole −1.0 / −1.0 / +1.8 / **+5.0** at
−50 / 0 / +50 / +100 ms, stance L 0.0 throughout; pitch −1.1 → 3.8°, **171°/s** at 51.787, plan fx on the
landing foot +80 N at +100 ms. 52.43 L plane +2.9°, sole → +5.0, pitch 0.7 → 5.3° - the touchdown 32 B″
already read. So the 6.9° is the *first* step onto the far ramp (51.71), before the plane has any tier at all,
and the second (52.43) on the half-converged plane; the stance sole sits still both times. Same family, one
step earlier: **a level sole landing on a +5° incline the plane has not learned.** omni `ramp -> vx +0.2 vy +0.1`
(37.97-41.84 s, pitch_pp 8.6°): all five touchdowns plane none, soles 0.0, no searches - the flat tier past the
descent. The kink is 38.47 L (pitch 1.2 → 7.8°, 90°/s, the *other* foot's plan fz 238 → 170 N, cmd_q knee
jump 0.060 rad/sample) and 39.16 R at base vx −0.06 (a stop-and-go step, foot −0.9 cm ahead of plan): a
flat-tier step-timing / load event, not terrain, not a stance normal. waist_pitch at 86 % and
left_shoulder_pitch at 100 % of limit at 41.54 are the arm-swing saturation the flat suite already shows at
this command. Neither read changes the 32 B″ verdict: on slope_5 the latch is clean and what remains is the
landing.

**The gate: `TERRAIN=slope_10 run_suite.sh humanT32b_S10 config/tuning/humanT32b.yaml humanT29eS10` → guards-fail,
3 falls.**

| script | humanT32b_S10 | shipped recipe on slope_10 |
|---|---|---|
| speeds | survived, steady jerk 27.5 | 27.7 (`humanT29eS10`) |
| lateral | survived, steady jerk 20.3 | - |
| backward | survived, steady jerk 24.8 | 27.7 (`humanT29eS10`) |
| **turns** | **FELL 36.5 s**, `ramp -> vx +0.4 w 0` after `hold 0.4 / w −0.5`, trunk tilt 0.80; the mirrored segment one block earlier (`ramp -> 0.4 / w 0` after `hold 0.4 / w +0.5`) survived with pitch_pp 29.7° / jerk 111; 5 searches, longest 60 ms | **no fall** in either baseline (`humanT29eS10` does not run turns; `humanT29eS10n` survived it) |
| **stops** | **FELL 2.6 s**, `ramp -> vx +0.5`, roll_pp 102°, cap 38 % @ 0.21, terrain steps 2 - the first ramp onset | `humanT29eS10n` fell at 8.6 s |
| **omni** | **FELL 8.9 s**, `ramp -> vx +0.3 w +0.4`, roll_pp 72° | `humanT29eS10n` fell at 9.4 s |

The comparison printout's "baseline falls 0" is `humanT29eS10`, which holds only `speeds` and `backward` (the
correction note under run 30 B); the like-for-like six-script baseline is `humanT29eS10n` (stops 8.6 s, omni
9.4 s, turns survived) - `python3 tests/tuning/compare_suite.py tuning_results humanT29eS10n humanT32b_S10 --scripts …`
is the honest table. Against it: omni is a wash (8.9 vs 9.4 s, the same segment), stops is **earlier** (2.6 vs
8.6 s - on the first ramp onset instead of the first stop on the ramp), and turns is **a fall the recipe does
not have**. The surviving scripts are within noise. **humanT32b does not pass "not worse than shipped": it
stays HELD, `plane` stays the recipe.** The v_err_max 0.700 / trans tau_rate 996 / steady_arm_acc 3.36 guards
are the falls, not separate findings.

**Why the latch that is right at a 5° crest is wrong at a 10° onset - a hypothesis the 3b must confirm.** The
latch holds the plane normal that stood at the touchdown. At a crest that is the right thing: the loaded sole
is on the old tier and the plane's flip describes the *other* foot's ground. At a ramp onset it is the wrong
thing: the first foot onto the ramp lands while the plane still reads none (every 3b so far: the plane learns
a tier one to two double supports *after* the first foot is on it), the ground rolls the sole onto the ramp
in ~100 ms, and the latch then holds the stance orientation equality (gain 100) to *level* for the whole
contact phase - 400-600 ms of the ankle pulling a loaded sole off a 10° incline. `plane` mode lets go of that
as soon as the fitter flips (≈ 100-300 ms); on 5° the ankle can carry the disagreement that long (slope_5
stops / omni did not fall), on 10° it cannot. stops at 2.6 s with "terrain steps 2" and a 102° roll is the
extreme case - the very first ramp step, the plane flipping during the stance, the latched foot still level.
turns at 36.5 s would be the same with yaw: a foot latched on one tier's plane while the body turns onto the
other. Reads to confirm: `fall_anatomy.py … humanT32b_S10__stops --segment 'ramp -> vx +0.5 vy +0.0 w +0.0'`
(expect: plane none → +10° during the first stance, the loaded sole at +10° by +100 ms, ankle pitch at or
near its 50 Nm, the body rolling as the sole is levered) and
`humanT32b_S10__turns --segment 'ramp -> vx +0.4 vy +0.0 w +0.0'` (second occurrence, 36.5 s).

**32 C reopened, as `tier` - but not the 32 B′ design.** 32 B″ dropped `tier` because the slope_5 3b showed no
stance-normal kink left; slope_10 shows the latch itself *is* one, at onsets. The 32 B′ design (`plane` + latch
the *measured* sole once under conditions) is not taken up: it puts the measured sole into the target, which is
what sank 32 A. The 32 C that is built (`humanT32c.yaml`, `stanceNormalMode: tier`) is **latched, with the
measured sole as the arbiter between two plane normals, never the target**: on every solve a held foot keeps
its latched normal unless the plane has moved by more than 1° since the latch; then, iff the foot's measured
sole is within 2° of the *new* plane, the foot adopts the new plane (the ground has already put it there, so
the re-target carries no error); a sole that still sits on the latched normal, or in between, or unreadable
(> 60° from level) keeps the latched normal (it is on the old tier). Cases: 31f's crest (loaded sole on the
flat top, plane flipping to +5°): sole 0° vs plane +5° → disagrees → keeps level - exactly 32 B. The 32 B″
climb crest (L lands at −4.5° planned on the ramp, rolled flat in 100 ms, plane then flips to none): sole 0°
agrees with none → adopts - no error because the sole is already there. The 10° onset (first foot lands under
plane none, rolled to +10°, plane flips +5 → +8 → +10°): the sole agrees once the plane is within 2° → adopts
the ramp - what `plane` does, one or two solves later. Flat ground: the plane never moves > 1° → identical to
`latched`, which is identical to `plane`. Cost: forward kinematics only on solves where a held foot's plane
has moved (none on the flat; a handful per tier change). The one-degree re-check hysteresis means an adopted
intermediate plane (+4.2°) is not refreshed to +5° - sub-degree, accepted.

**Gate for humanT32c:** flat vs `humanT29eF` (must be plane-identical: 0 falls, all within noise), slope_5 vs
`humanT29eS5` (the crests must stay as clean as 32 B: 3b on backward `ramp -> 0` and omni `ramp -> 0.6`), then
slope_10 vs `humanT29eS10n` (stops / omni not earlier than 8.6 / 9.4 s, turns survives). Order: the two
humanT32b_S10 3b reads first - if the stops read does *not* show the latched sole held level on the ramp, the
hypothesis is wrong and 32 C should not run. 31f is not layered on until 32 C has a verdict. Tooling: the
"estimator height error > 2 cm" first-anomaly band is now applied only when the estimator's plan-frame z and
the world z agree to a tier's worth (median offset ≤ 2 cm and range ≤ 10 cm in the window); on terrain
`fall_anatomy.py` prints the offset as a note instead (the 52.6 cm "peak" was the plateau).

### Run 32 B⁗ - the two slope_10 reads: turns *is* the latch (via a fitter that read none for 1.5 s while yawing on the ramp); stops is a first-step fall on the flat, 1.3 m before the ramp

(`fall_anatomy.py` defaults - the recorded fall; `score_suite` reports falls in script time = sim − settle,
`fall_anatomy` in sim time: 2.6 s script = 20.0 s sim, 36.5 s = 53.5 s.)

**stops (`ramp -> vx +0.5`, fell 20.0 s sim).** Not the ramp: the ramp starts at x = 1.5 m (`g1_slope_10.xml`
ramp_up centre 4.51, half-length 3.05) and the robot stood at x ≈ 0 from 17.1 to 19.0 s (soles 0.0, pitch 0.8°),
weight-shifted 19.0-19.5, swung the left foot at 19.50 and put the right foot down at 19.97 - its **first step**,
17.5 cm ahead, base vx 0.37 m/s (the command had ramped to 0.5 while it still stood). The touchdown is clean
(plane none, cap none, sole +0.4 → 0.0, z 0.0 at the switch, plan fz landing/other 149/248 → 143/133 at +20 ms),
and **60 ms later the TRUE pitch rate is 548°/s**: pitch 0.8 → 15 → 32 → 42° at +50 / +100 / +200 ms. At +50 ms
the top torques are 25 / 11 / 11 Nm with joint errors of 0.30 (waist pitch) / 0.20 (hip pitches) rad - the trunk
rotated 15° in 50 ms with the actuators barely loaded; the landing sole reads −1.1 / −3.7° (heel rising, the foot
rolling onto its toe), the stance sole stays 0.0. The plan then throws 360 N / +144 N fx at the rear foot
(+100 ms) and −9 N at +150 ms, the left foot lands at 20.69 on the ramp foot of nothing in particular (sole +5.2,
cap 0.20 - the "terrain steps 2" are this), 315 → 568 N, and it goes over (roll 66° at 20.7). **Nothing here is
a stance normal** - both latched normals were vertical on flat ground, identical to `plane` - and the same
script's first step is clean in `humanT32b_1` (flat scene) and in every flat run before it. A 548°/s impulse
60 ms after a clean landing with the joints unloaded is not something the controller produced; the replay
(`render_replay.py`, VIDEO) and a repeat of the single script decide whether it is a contact event in the
slope_10 scene or a one-off. Until then stops is **unexplained, not attributed** to 32 B.

**turns (`ramp -> vx +0.4 w 0` after `hold 0.4 / w −0.5`, fell 53.5 s sim).** The robot is on the 10° ramp,
turning: three consecutive touchdowns 51.05 R / 51.76 L / 52.49 R read **plane none (cap 0.20)** while every sole
sits at **+9.6 … +10.0°** (landing) and **+10.0 / +9.9 / +9.3°** (stance) - both feet on the ramp, the fitter
unable to agree on a plane for 1.5 s because the feet are at different heights along a heading that is swinging
(the sole angle "along the heading" falling 10.0 → 9.3 → 7.8° is the yaw: cos⁻¹(7.8/10) ≈ 39° off the ramp axis
by 53.2). Landings 1.9 / 1.6 cm high with slow loading (73 → 158 N over 100 ms; 57 → 99 N), "next td flat" on
a 10° slope. **Under `latched`, each of those feet latched the vertical** and was held to it for its whole
stance on a 10° surface. At 53.20 L the plane has converged to **+8.5°** (next td +2.6 cm) - the landing is
planned on the ramp while the right stance foot is still latched vertical: its sole rolls 9.3 → 7.8 → 7.5°
(the ankle pulling it off the ramp; right_ankle_pitch at **50 / 50 Nm** from 53.30), the plan puts **−43 / 1 / 1 /
10 N** on the new left foot at +20 / +60 / +100 / +150 ms and **320 → 466 → 580 N** on the right, hip roll 75 → 90
Nm, roll 2.4 → 5.2 → 15.9 → 29.7° at 53.23 / 53.28 / 53.33 / 53.38, pitch 0.6 → 21 → 42° - over the right foot
in 200 ms. Confirmed: **the latched normal held a loaded sole against the ramp at the moment the plane finally
read it**, and the recipe (`plane`) survives exactly this because it re-targets the stance foot to +8.5° at
that solve. Under `tier` the right sole at 7.8° is within 2° of the new +8.5° plane → it adopts the plane at
that solve → `plane`'s behaviour at the one solve that mattered, `latched`'s at the crests.

**Two findings, not one.** (1) The latch is wrong whenever the plane *catches up* under a loaded foot (onset,
or here a fitter that was blind for 1.5 s) - 32 C `tier` is the answer to that and goes to the gate. (2) The
plane fitter reads none while the robot yaws on a slope (three touchdowns, both soles at 10°): a defect of its
own, in `plane` mode too (landings 1.6-1.9 cm high with "next td flat" on a 10° ramp are the cost the recipe
pays). That is the thread after 32 C - the fitter under yaw (fit the plane in the world, not along the
heading; or keep the last agreed plane while the feet disagree instead of dropping to none).

**Gate for 32 C, amended.** Because stops is unattributed: `tier` is identical to `latched` and `plane` on the
flat, so if `humanT32c_S10` stops falls at 2.6 s again the event is systematic in the slope_10 scene and must be
read on its own (video); if it does not, it was a one-off. Either way it does not count against or for 32 C.
Pass: flat plane-identical; slope_5 crests clean (3b); slope_10 turns survives, omni not earlier than 9.4 s,
stops read against `humanT29eS10n`'s 8.6 s only if the first step is clean.

### Run 32 C′ - humanT32c `tier` at the gate: flat identical, slope_5 omni falls at the descent foot, slope_10 turns falls *earlier* than 32b → REJECTED; the stance-normal family is closed

**Flat `humanT32c_1` vs `humanT29eF`:** 0 falls, every segment within noise, "WINNER" on the baseline's `stops`
outlier only (transition_jerk_max 76.7 vs 110.6) - plane-identical by construction, as 32 B was. The `stops`
first step (45.1 vs 44.0) is clean.

**slope_5 `humanT32c_S5` vs `humanT29eS5`: guards-fail, 1 fall.** `omni` **FELL 24.0 s** in `ramp -> vx +0.2
vy +0.1` (z_m 0.721, slope −0.020, cap 59 % @ 0.36): the robot has turned on the plateau, come back down the
ramp at 0.6 m/s (`hold 0.6` pitch_pp 25.2°, jerk 62 - the segment the baseline itself rides at 26.7° / 70.5) and
is stepping off the ramp's foot onto the flat. The baseline and 32 B both survived that segment (38.8 / 31.5
jerk). Everything else is noise: speeds 24.3 vs 24.7 steady, turns 24.7 vs 24.7, lateral 22.1 vs 21.8, stops
21.3 vs 21.9 (the first `hold 0.5` 65.9 vs 51.1 is the ramp onset, 18 % capped in both), backward 27.2 vs
27.0 with the same far-ramp overshoot as 32 B (`ramp -> 0` z 1.221 vs 1.267, 40.6 vs 22.6).

**slope_10 `humanT32c_S10` vs `humanT29eS10n`: guards-fail, 3 falls.**

| script | humanT32c_S10 | humanT29eS10n (recipe) | humanT32b_S10 |
|---|---|---|---|
| speeds | survived, 25.1 | survived, 47.6 (its own `hold 0.2` 47.1 outlier) | survived |
| lateral | survived, 22.7 | survived | survived |
| backward | survived, 27.8 | survived | survived |
| **turns** | **FELL 24.1 s** - the *first* `ramp -> vx +0.4 w 0` after `hold 0.4 / w +0.5`; roll_pp 143.8°, cap 100 % @ 0.12, 6 terrain steps, longest search 82 ms | survived both (52.2 / 51.0 jerk, 100 % @ 0.20) | FELL 36.5 s, the *second* |
| stops | FELL 8.8 s, `ramp -> 0` | FELL 8.6 s, same segment | FELL 2.6 s (first step, flat) |
| omni | FELL 9.1 s, `hold 0.3 / w +0.4` | FELL 9.4 s, same segment | FELL 8.9 s, same |

stops and omni are the recipe's own falls to the tenth of a second - a wash. The 32 B `stops` 2.6 s first-step
event **did not recur** (first step clean at 40.7 / 64.1 vs 58.1 / 61.6): a one-off, closed. `turns` is a new
fall, and it comes *earlier* than under `latched`: the first turn-on-the-ramp segment, where 32 B still had
pitch_pp 29.7° / jerk 111 and survived. Verdict: **humanT32c REJECTED.** Against the amended gate it fails on
both counts that mattered (slope_5 crests clean; slope_10 turns survives).

**Reading, with the 32 B⁗ turns anatomy in hand.** Under yaw on the ramp the fitter read `none` for three
touchdowns with both soles at 10°; `tier` latches the vertical there exactly as `latched` does, and its
escape - adopt the plane once it comes back and the sole is within 2° of it - depends on the fitter coming
back *right*. Two feet at different heights along a heading that is swinging give a plane that is off by
more than 2° from the sole most of the time (the 3b soles 10.0 → 9.3 → 7.8° "along the heading" are the
yaw, the plane that finally came was +8.5° against a 10° ramp), so `tier` stays latched where `latched`
stays latched, and where it does adopt it adopts an intermediate plane - a 1–2° re-target under load that
`latched` never does. `plane` survives this because it never holds anything: when the fitter is blind it
targets the vertical, when it reads +8.5° it targets that, and the loaded sole follows the ground in
between. The slope_5 omni fall at the descent foot is the same shape in miniature (the plane walking −5° →
none while one foot is on each tier, each partial step inside or outside the 2° band by noise).

**Family verdict (32 A measured / 32 B latched / 32 C tier): closed, `plane` stays the recipe.** The one
thing all three had in common is that the stance normal was frozen (or arbitrated) from the plane *as it
was* at some instant, and the plane is wrong precisely at the instants that matter - the first step onto a
tier, the fitter blind under yaw, the half-converged values in between. 32 B earned its keep at the 5° crests
(the 387°/s re-target is real and the latch removes it), but it loses more at 10° onsets and under yaw than
it gains at 5° crests, and no threshold on the measured sole repairs that, because the sole is the thing
being pulled. What the holds were papering over is the fitter: (1) it drops to `none` when the feet
disagree instead of keeping the last agreed plane (hysteresis - a stale correct plane beats a vertical); (2)
it fits along the heading, so a yaw turns a 10° ramp into a 7.8° one; (3) it converges over one to two double
supports, so the first foot on a tier is always planned on the old one (the landing-on-an-unconverged-plane
kink of 32 B″). Those are the next thread - in that order, (1) first, because it is what killed `turns` under
both holds and it costs the recipe its 1.6–1.9 cm-high landings on the 10° ramp today. `stanceNormalMode`
stays in the schema as `plane` default with `latched` / `measured` / `tier` for the record; nothing ships.

**Reads to close the family post-mortem (optional, no build):** `fall_anatomy.py tuning_results/humanT32c_S10__turns`
(default window - does the fitter read none through the first turn, and does the sole ever come within 2°
of what it returns?) and `fall_anatomy.py tuning_results/humanT32c_S5__omni` (the descent foot: which foot
adopted what). Neither changes the verdict; both sharpen the fitter spec.

### Run 32 C″ - humanT32c post-mortem reads: both falls happen with the fitter at `none`; the family verdict stands, the fitter spec sharpens

Two `fall_anatomy.py` default-window reads of the humanT32c falls (no build). Neither changes the verdict;
both confirm that the fitter, not the hold, is what the robot stood on when it fell.

**`humanT32c_S10__turns`** (fell 41.07 sim; window 38.57–41.37). Every one of the four touchdowns in the window
reads **`plane none`** (cap 0.20 → 0.10, `next td flat`) while the stance soles sit at +8.8 / +7.3 / +3.9° and the
landing soles at +6.6 / +4.3 / −1.8 / +9.1° against the vertical the plane hands them (toe/heel edge gaps 23 / 15 /
6 / 32 mm). `tier` never escaped because the fitter never came back - exactly the 32 B⁗ turns shape, one turn
earlier. The fatal sequence: 40.26 right touchdown 16.6 cm *behind* the base, landing fz 58 N at +20 ms then
**−22 N at +60 ms** (the other foot 415 → 535 N: the back foot never took load); 40.51 STANCE → RF with true pitch
1.0 → 11.7° in 100 ms, right_hip_pitch at 88 / 88 Nm; pitch 22.5° by 40.77; 40.98 left lands 12.8 cm ahead at a
+9.1° sole, fz 710 / 749 / 999 N, fx −214 N, 82 ms search, `policy_valid 0` at 41.063, true pitch rate 565°/s.
Estimator clean (pitch error ≤ 0.6°; height band not applied, terrain). The sole was never within 2° of what the
fitter returned because the fitter returned nothing: a vertical normal on a 10° ramp under yaw, soles 7–9° off
the ground, and the heights those tilted soles report are what the fitter samples next - the loop closes on
itself (an edge gap of 23–32 mm is more than `slopeHeightTolerance` 10 mm, so every sample contradicts, and a
turn in place is a short base, so every contradiction is rough ground at once).

**`humanT32c_S5__omni`** (fell 41.33 sim; window 38.83–41.63). Pitch is already 9.6° at the window's start and
17.1° by 39.18 - stepping off the ramp foot after the 0.6 m/s descent - 29.7° at 39.93 and 34–39° through
40.3–41.2 *while the robot kept walking*: three more touchdowns, all clean (0.0–0.5 cm, fz 127–330 N). The plane
reads −0.7° (cap 0.50) → **`none` (cap none) at 39.82 and 40.56** → −5.4° (cap 0.10) at 41.27; `next td flat` at
40.56 while the stance sole went to −3.1°. True pitch rate −410°/s at 40.085 (STANCE → LF, left_hip_pitch 88 / 88,
waist 50 / 50). Estimator clean (≤ 0.7°, height 1.9 cm). Same shape in miniature: the fitter drops to `none` at
the ramp foot, `tier` hands the loaded foot the vertical, the base pitches forward over it and never recovers.
The recipe and 32 B both pass this segment - with `plane`, the fitter's blind moment re-targets the sole and
the robot rides it; with a hold it is a wrong normal held through the whole stance.

**What this fixes in the fitter spec.** Item (1) - hysteresis - is confirmed as the first change and is now
specified: when a *confirmed* plane (four agreeing samples) is contradicted on a short base (a turn in place,
a stop's closing step) or within `holdSeconds` of a raw step - the two cases `takeSlopeSample` already treats as
"not evidence of a new plane" - the foot references keep the last confirmed gradient for a bounded hold
instead of the vertical; two full-stride contradictions (ground that really changed, or a tile field) still
drop it at once, and a new consistent plane supersedes the held one. The incline cap is untouched (it already
keeps its own hold). Opt-in: `reference.terrainSpeedCap.slopeHoldSeconds` (0 = off, today's behaviour), so the
recipe and the G1 yaml do not move until it passes the flat gate and the slope guards.

## Run 33 - the plane fitter

### Run 33 A - `slopeHoldSeconds`: a confirmed plane outlives a short-base contradiction for the foot references (humanT33a, off by default)

**Change (opt-in, `reference.terrainSpeedCap.slopeHoldSeconds`, default 0 = today).** In `takeSlopeSample`, the
branch that turns a contradiction into rough ground (`++contradictions_ >= 2 || !calmBefore || !strideBase`) now
records the plane it is dropping when that plane was *confirmed* (four agreeing samples) and the contradiction
is one of the two kinds the fitter already treats as "not evidence of a new plane" - a short base (a turn in
place, a stop's closing step) or a sample within `holdSeconds` of a raw step. The record lives for
`slopeHoldSeconds` and is read only by `followedGradient()`: the standing plane while one stands, else the held
one, else flat. `updateTerrainSpeedCap` feeds `slopeGradientX_/Y_` (hence `getContactNormal`, the stance tilt
equality, the swing plan) and the `terrain/slope` telemetry from it, so a post-mortem shows the plane the feet
were actually planned on. Everything the cap reads - `gradient_`, `rough_`, `slopeConsistent_`, `slopeConfirmed_`,
`slopeTime_`, the roughness step against the plane - is untouched: the cap still sees rough ground and caps on
it. Two full-stride contradictions on calm ground (ground that changed, a tile field) drop the references at
once as before; a provisional plane (one sample) is never held; a new consistent plane supersedes the hold; the
hold expires on the solve; `reset()` clears it.

**Why this and not a longer tolerance.** The 32 C″ turns read is a loop: the vertical the fitter hands the feet
at `none` tilts the soles 7–9° off the 10° ramp, the tilted soles report heights 23–32 mm off the ground, and
every sample after contradicts (`slopeHeightTolerance` is 10 mm) - on a short base, so each is rough ground at
once. Widening the tolerance to swallow 3 cm would also swallow the tile edges the roughness tiers exist for
(run 24: 1–2 cm steps at 0.5 m/s, 2–4 cm at 0.2). Keeping the plane the feet were on breaks the loop at its
start: the soles stay on the ramp, their heights stay within tolerance, and the next full stride either agrees
(the plane is refreshed) or contradicts honestly (a crest - one contradiction on a stride base lays a
provisional plane and the hold is not consulted). The 3 s value is `holdSeconds` - the cap's own memory of
roughness, about 4–5 strides, long enough for the 1.5–3 s `none` windows seen under yaw and short enough that
a plane held into genuinely different ground is gone within the time the cap would still be capping on it.

**Unit tests (`tests/terrain_speed_cap_test.cpp`, built against the Eigen / ocs2 stubs here, pass):** a confirmed
10° plane contradicted by a turn-in-place sample 2.5 cm off - hold 0: references flat at once, cap tier 2 rough
in both cases; hold 2 s: `slopeHeld()`, `followedGradient` = the confirmed gradient to the solve before
expiry, flat at it; the hold superseded by a two-sample plane out of rough ground (the run 27 stop-on-tiles
sequence, then a stride that agrees with the tile edge's provisional plane: the references follow the new
plane, not the hold); two full strides off the ramp onto a tile field: nothing held, flat at once; validation
rejects a negative hold. Contract tests (`terrain_speed_cap_contract_test`, `slope_foot_reference_contract_test`)
pin the key in the schema (default 0.0), the G1 block (0.0), the builder, the header / `takeSlopeSample` /
`reset` shape, `followedGradient` as the reference manager's only read, and the hold's absence from `update()`.
`humanT25c` / `humanT29` / `humanT32a..c` carry the key at 0.0 so the recipe-equality tests hold.

**Candidate: `humanT33a` = humanT29 + `slopeHoldSeconds: 3.0`.** Gate as usual: flat vs `humanT29eF` (noise), then
`slope_5` vs `humanT29eS5` and `slope_10` vs `humanT29eS10n`. The read that decides it is `turns` on slope_10:
`fall_anatomy.py` on the first turn-on-ramp segment should show `plane` ≠ `none` with the soles within a degree
or two of the ramp through the turn, and no fall the recipe does not have; `stops` 8.6 s and `omni` 9.4 s are
the recipe's own falls and are not this change's to fix. If `turns` improves and nothing else moves, the next
items are (2) the world-frame single-sample plane and (3) faster convergence, in that order.

### Run 33 A′ - humanT33a flat gate passed; the two "slope" suites ran on flat ground (TERRAIN unset) and are void

**`humanT33a_1` vs `humanT29eF` (flat): 0 falls, WINNER on `transition_jerk_max` (77.4 vs 110.6 - the baseline's
`stops` outlier again), every other summary within noise (steady jerk 28.5 vs 29.8, tau_rate 160 vs 162, hl_leg
11.41 vs 11.42, arm_amp 5.49 vs 5.50). Expected: on flat ground the hold either never engages or holds a flat
plane, which is what `none` gives. Flat gate: PASS.**

**`humanT33a_S5` and `humanT33a_S10` are not slope runs.** Every log line reads `TERRAIN none`, `cap 0%`,
`slope ±0.000`, `terrain steps 0`, and `z_m` stays at 0.74 m for the whole suite where the slope baselines climb
to 1.27 / 1.57 m. The suite commands were written with the terrain as a trailing comment (`# TERRAIN=…`) instead
of an environment prefix, so `run_suite.sh` ran the flat course and scored it against the slope baselines - the
`guards-fail` on S5 (flat metrics against the capped 0.30 m/s slope baseline) and the `WINNER` on S10 (0 falls
against a baseline with 2) say nothing about the hold. Incidentally they are two more clean flat replicates: 12
runs, 0 falls, same numbers as `humanT33a_1`. Rerun with the variable set:
`TERRAIN=slope_5 tests/tuning/run_suite.sh humanT33a_S5 config/tuning/humanT33a.yaml humanT29eS5` and
`TERRAIN=slope_10 tests/tuning/run_suite.sh humanT33a_S10 config/tuning/humanT33a.yaml humanT29eS10n`.

### Run 33 A″ - humanT33a slope gates: slope_5 0 falls, slope_10 turns falls at the ramp onset → HELD; the held plane is the suspect, read pending

**slope_5 (`humanT33a_S5` vs `humanT29eS5`): 0 falls, guards-fail on one event that is not the hold.** The three
fails (`transition_jerk_max` 142.9 vs 47.9, `transition_acc_hf_max` 1.02 vs 0.73, `transition_tau_rate_max` 352 vs
278) are all the omni *first* segment `ramp -> vx +0.3` on the flat approach - `cap 0%`, `slope −0.000`, z 0.749 -
pitch_pp 29.3°, ang_jrk 31, arm_acc 6.7: the first-step stumble seen since run 30, this time nearly a fall and
survived. The hold cannot be engaged there (no plane has stood). Everything on the ramp is noise against the
baseline: speeds / turns / lateral / stops / backward climb at `100%@0.30` with the same z, step_l 0.20–0.21,
hl_leg 8.8–8.9, knee_ms 25, and the 5° crests are clean (climb-crest `ramp -> 0.2` 36.3 vs 35.5, turns crest
segments 29–37 vs 29–36). Two descent/crest stops are a little rougher than the baseline's: speeds' final `ramp
-> 0` on the down-ramp (39.4 vs 23.2, pitch_pp 8.5°, `79%@0.21`, plane −0.067 → −0.080 while standing) and
backward's `hold −0.2` / `ramp -> 0` past the crest (43.7 / 40.4 vs 31.6 / 22.6, pitch_pp 8.5 / 7.3°, roll 5.8°,
plane +0.008 → +0.067 → +0.085 with z 1.25 → 1.22). Both are places where the plane is changing under a stop,
i.e. where a held plane could be the stale one. Noted, not decisive.

**slope_10 (`humanT33a_S10` vs `humanT29eS10n`): 3 falls → guards-fail.** `stops` 6.9 s and `omni` 8.9 s are the
recipe's own falls in the recipe's own segments (8.6 / 9.4 s; same `ramp -> 0` with roll 70° / same `0.3 + w 0.4`).
**`turns` FELL 29.4 s** in `ramp -> vx +0.4 w −0.5`, the third segment of the turn-on-ramp sequence, and the
recipe survives all of them (`humanT29eS10n` turns: 0 falls; 32b fell in the second turn at 36.5 s, 32c in the
first at 24.1 s). roll_pp 126.6°, lat_hf 6.1: a lateral fall. The segments before it read: `hold 0.4 / w +0.5`
`100%@0.13`, plane +0.107 (tier-3 roughness - sole steps ≥ 3.5 cm - with a partial plane), `ramp -> 0.4 / w 0`
`100%@0.20`, plane +0.016, `hold 0.4 / w 0` `100%@0.23/2`, plane +0.030, z 0.75–0.79 throughout. The robot is
circling the *ramp onset* (x ≈ 1.46 m) - one foot on the flat, one on the 10° ramp - and the plane along the
heading never reaches 0.176: these are blended planes from samples straddling two tiers. speeds / lateral /
backward are the baseline's numbers or better (speeds `hold 0.8` 34.0 vs 31.6; backward 28–30 vs 27–31; lateral
onset 34.1 vs 36.9).

**Verdict: humanT33a HELD - fails the slope_10 gate on the one script it was built for.** This is the family
pattern once more: the change helps where the dropped plane was right (the yaw `none` windows mid-ramp) and
hurts where the dropped plane was wrong, and the fitter confirms wrong planes at exactly the places that matter.
**Working hypothesis for the turns fall:** at the ramp onset a plane "confirmed" by four samples with the feet
on two tiers is a blend (0.10 of 0.176); under `plane` a short-base contradiction drops it to the vertical, which
is half right there (one foot *is* on the flat); under the hold the blend persists for 3 s while the feet keep
landing on both tiers, so both soles are referenced 6° wrong in opposite senses. If that is what the read shows,
the fix is not a shorter hold but a hold that requires the confirmed plane to have been *stable* (refreshed, not
merely confirmed - e.g. two consecutive confirmations within `kTierAgreeCos`) and to be dropped by a short base
only - not by a sample within `holdSeconds` of a raw step, which is what an onset looks like. If the read shows
the hold never engaged in the window, the fall is a different mechanism and the hold is not acquitted either way
until a second slope_10 turns run says otherwise.

**Reads (no build):** `fall_anatomy.py tuning_results/humanT33a_S10__turns` (default window around 29.4 s: does
`plane` read a held value - non-`none` while `cap` shows roughness tiers - and what are the two soles' angles
against it?), and optionally `fall_anatomy.py tuning_results/humanT33a_S5__omni --peak pitch` for the 29° flat
first-step stumble (the run 30 B first-step event, now at its largest).

### Run 33 - closed. The fitter-policy thread is closed; the dead mechanisms are removed

Four candidates in a row (32 A `measured`, 32 B `latched`, 32 C `tier`, 33 A `hold`) failed the slope_10
gate at the same script (`turns`) while leaving the recipe's own two slope_10 falls (`stops`, `omni` at
the ramp toe) untouched. The mechanism is common to all four: at the ramp onset the feet are on two tiers
and a single plane fitted through both is a blend; every policy for which plane to hold a loaded foot to
is a choice between wrong answers, and the vertical that `plane` falls back to happens to be the least
wrong. A fifth policy variant was not run; neither was the `turns` fall_anatomy read, which could not
change the decision.

Pruned from the code, the schema, the G1 file and `config/tuning/` (one commit, behaviour of the shipped
config unchanged - every removed key was at its off value): the run 28 probe (`probeWindow` /
`probeDescent`), the run 30 B total vertical force floor (`constraints.totalVerticalForce`), the run 32
stance-normal modes (`groundHeight.stanceNormalMode`) and the run 33 plane hold (`slopeHoldSeconds`),
with their candidate files `humanT28`, `humanT30b/c`, `humanT32a/b/c`, `humanT33a` and the contract
tests that pinned them. Kept: the run 31 double-support vertical-velocity cost (weight 0; `humanT31f`
is the open candidate) and everything shipped.

The assessment of the whole simulation body of work - what is shipped, the scorecard by terrain, what
was tried, what the data established, what blind sensing cannot do and what that asks of perception -
is `docs/results/simulation_assessment.md`.

## Run 34 - the solve rate and the speed ceiling

### Run 34 A/B/C - the nonuniform prediction grid (humanT34a), the ceiling past 0.8 m/s (humanT34b), both (humanT34c)

**Why now.** The owner's verdict on the shipped recipe is *slow* - on flat ground as well as on terrain.
Three different numbers hide under that word, and the flat re-check of the pruned tree
(`chk_F` vs `humanT29eF`, 7355c30: 0 falls, every hold within noise, 42.96 Hz) separates them:

1. *The commanded speed is low.* The suite's top rung is 0.8 m/s because that is where the walk fell
   before run 6 and nothing has been gated above it since; the GUI's full stick is
   `maxDisplacementVelocityX 1.0`. The gait law's human regression reaches 1.15 m/s (0.48 s, 0.55 m
   steps) and is simply never asked for. For a 1.3 m robot 1.0 m/s is an adult at ~1.1 m/s - the slow end
   of normal walking - so the impression is right in absolute terms.
2. *The solver is at less than half its design rate.* 41-45 Hz against 100 Hz in every run since the
   wrench-rate state (run 9 split: humanC4 64.1 Hz → humanC4W 41.1; x 58 → 70, Riccati ∝ nx³). One SQP
   iteration, a 24 ms policy age, and a double support that is 0.09 s at 1.15 m/s - four solves to shift
   the weight. The 0.8 → 0.5 decel marginal, the handover dip, the run 28 probe's death ("two solve
   periods is already too slow") and the cap's 3 s hold are all sized by this rate. It does not set the
   speed on flat (v_err 0.12 at 0.8), but it is why 0.8 is the ceiling rather than 1.15.
3. *The simulation runs slower than the clock on the wall* when the viewer, RViz and the GUI share the
   laptop with a 232 %-utilisation MPC thread: everything in the viewer looks slowed while the data says
   0.8 m/s. Checked with `/clock` against wall time; not a controller property. Build type verified
   `Release` in every package (`CMakeCache.txt`) - not the cause.

On terrain the cap is the speed (0.1-0.3 m/s by tier, 3 s hold) and perception is the fix
(`simulation_assessment.md` §6); this run is about flat.

**The lever that was never pulled.** The nonuniform prediction grid
(`docs/humanoid_whole_body_inverse_dynamics_mpc.md` §3.4, `solver.sqp.timeGrid`) is implemented in the
controller and in OCS2 (`ca33b4dd8`, `2513e83ed`), shipped on the H2 at `{maxStep 0.035, growthFactor
1.4, fineHorizon 0.2}` (Codex.md: 71-77 → 93-96 Hz, 42 nodes vs 57, 3/3 upright on the H2's rough field
where the uniform grid was 1/3; the 50/60 ms caps were faster still and fell), and `activate: false` on
the G1 from the day it was written. On the G1's 1.0 s horizon at 0.02 s: 10 fine nodes through 0.2 s
(the 0.07 s torque window of `torqueConstraintNodes 4`, the 30 ms contactSync lead and the 60 ms handover
window all inside it), then 0.028, 0.035 … - ~33 nodes against 50, contact events still split the grid.
Expected ~1.4× per solve, i.e. ~60 Hz where the wrench state left 41. What the coarse tail costs is
preview resolution 0.2-1.0 s ahead: the second step's touchdown is planned on 35 ms nodes. The gate
decides whether the walk notices.

**Candidates** (`config/tuning/README.md`):

| file | on top of humanT29 | script | question |
|---|---|---|---|
| `humanT34a` | `timeGrid` on, H2 values | `speeds` (+ the default six) vs `humanT29eF` | does the grid keep the walk (0 falls, noise) and what is `solve_hz` |
| `humanT34b` | `maxDisplacementVelocityX 1.5`, law knot at 1.4 m/s (0.44 s / 0.07 s DS / 0.62 m) | `speeds speeds_fast` | where the uniform-grid walk stops above 0.8 (1.0? 1.15?) |
| `humanT34c` | both | `speeds speeds_fast` vs `humanT34b` | what the solve rate buys above 0.8 |

Both 34 B changes are invisible below 1.15 m/s by construction (the clamp only binds above 1.0; an
appended knot moves no earlier segment), so 34 B's `speeds` leg is a repeat of the shipped walk and
`speeds_fast` (0.5 → 0.8 → 1.0 → 1.15 → 0.8 → 0.5 → 0, 5 s holds, `tests/tuning/suite/speeds_fast.json`)
is the new ground. A fall there is read with `fall_anatomy.py` for the run 6 pattern (late touchdown,
the swing not back in time at a 0.48 s step) against a new one.

```bash
# the gate first: grid alone, flat
tests/tuning/run_suite.sh humanT34a config/tuning/humanT34a.yaml humanT29eF
# the ceiling on the shipped grid, then with the grid
SCRIPTS="speeds speeds_fast" tests/tuning/run_suite.sh humanT34b config/tuning/humanT34b.yaml
SCRIPTS="speeds speeds_fast" tests/tuning/run_suite.sh humanT34c config/tuning/humanT34c.yaml humanT34b
```

**Decision rule.** 34 A ships (the G1 yaml takes the grid) if the flat gate is noise with 0 falls and the
slope_5 / slope_10 gates hold - with the solve rate as the win, no smoothness gain required; the
`solve_hz` guard is then re-based. The ceiling moves to the highest `speeds_fast` rung that holds 0 falls
in two runs of whichever grid wins, and the GUI clamp follows it. If 34 A fails the gate at the H2 values,
the next cell is `maxStep 0.03` / `fineHorizon 0.3` before the force-only wrench state (run 9 note, a
code change).
