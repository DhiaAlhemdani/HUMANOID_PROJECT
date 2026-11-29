# Simulation assessment - the G1 whole-body MPC walk, runs 1-33

*Written after run 33 (2026-11-24), before the perception discussion. Everything here is from the
record in `human_gait_template.md` (3,600 lines of run notes) and `config/tuning/README.md`; the
numbers are quoted from there, not re-measured. Where a statement is a judgement rather than a
measurement it says so.*

## 1. One paragraph

The controller walks a simulated Unitree G1 blind - no terrain map - on flat ground at 0.2-0.8 m/s
forward, backward, sideways and turning, with 0 falls in the six-script command suite, and on a 5 deg
ramp with 0 falls and every smoothness guard met. It walks a 10 deg ramp but falls 2 scripts in 6 at the
ramp toe; it walks 1-2 cm tiles at up to 0.5 m/s but falls at 0.8 m/s or when it stops on a tile edge;
it steps 4 cm curbs it cannot see; 8 cm curbs, stairs and the combined course were never attempted
blind. Runs 22-29 built the terrain capability (eight shipped mechanisms); runs 30-33 tried eight more
candidates against the residual falls and shipped none of them. The last four (runs 32-33) all failed
at the same place for the same reason: a single plane fitted through the two soles cannot represent
the ground when the feet are on two different tiers, and that is exactly where the remaining falls
are. That is the limit of blind terrain sensing in this stack, and the case for perception.

## 2. What is shipped (the recipe `humanT29` = `config/g1/ros2_controllers.yaml`)

The stack, in the order the data flows (every item has a run that put it in and a gate it passed):

| layer | mechanism | run | what it bought |
|---|---|---|---|
| command | slew limiter + command-space scripts | 1-10 | the suite itself: holds and 1.5 s ramps the metrics are measured on |
| gait | human template (`humanUB4`), continuous gait law, lift-off end window | 1-14 | the flat walk the owner accepted on video (run 10 / 14); steady jerk 24-34 at 0.2-0.8 m/s |
| gait | `contactSync` early half (`earlyWindow 0.06`) | 18 | a foot that lands early is loaded when it lands: suite-wide win |
| gait | `contactSync` velocity-aware "landed" (`descentVelocity 0.05`, `blockedHeight 0.01`, `heightThreshold 0.01`) | 23 | tiles: a sole passing the plane towards a lower tile is not "landed"; one stopped on a higher tile is |
| reference | `groundHeight.useEstimate` (stance-foot FK height, 1 cm/solve) | 22 D | first config to walk `suite_mild` both ways |
| reference | `terrainSpeedCap` tiers `[0.01, 0.02, 0.035] m -> [0.5, 0.2, 0.1] m/s`, hold 3 s | 24 | `suite_mild` 0 falls at the speed the ground allows; a schedule, not a switch |
| reference | slope tiers `[0.05, 0.12] -> [0.3, 0.2]` with a world-frame plane fit (4 samples confirm, rough-ground exit) | 25 A, 26, 27 | `slope_5` pass both ways; the cap reads +-0.17 on the 10 deg ramp correctly |
| reference | `groundHeight.followSlope`: per-foot heights on the plane, the plane normal for the foot orientation terms | 25 C/D | `slope_10` walks *and stops* (a flat sole on 10 deg rests on a 3 cm edge; the stop fell until the sole followed the plane) |
| whole body | touchdown search (`searchWindow 0.3`, `searchDescentAcceleration 1.5`, 500 Hz) | 29 | the first stride down off a crest finds the ground: slope_5 crest pitch 22 -> 2 deg; inert on flat (one 16 ms search in six scripts) |

Contract tests pin `humanT25c.yaml == humanT29.yaml == config/g1/ros2_controllers.yaml` (but for the
suite's `diagnostics.trackingRate`) and the schema defaults of every block above.

## 3. Scorecard by terrain (shipped recipe, six-script suite unless noted)

| terrain | status | the residual |
|---|---|---|
| flat | **pass**: 0 falls in all six scripts, every run since 29 E (humanT29eF and every baseline leg of runs 30-33) | two marginal events: the 0.8 -> 0.5 deceleration (jerk 57-76, pitch 23 deg; fell once search-off, humanT27Fb) and the first step from standing (pitch 13-19 deg in `omni`, 33 deg once in `stops`, 29 deg on slope_5's flat approach in run 33) |
| `slope_5` | **pass**: 0 falls, all guards (29 E); fresh six-script baseline humanT29eS5 | `omni`'s descent-foot crest is a 1-in-2 near-fall / fall (26.7 deg pitch) - a "shipped-recipe marginal place" since run 30 B |
| `slope_10` | **walks, 2 falls in 6**: `stops` 8.6 s and `omni` 9.4 s, both standing / turning at the ramp toe before the plane has read the ramp; `speeds`, `backward`, `turns`, `lateral` 0 falls, guards pass | the ramp-toe falls (open thread since run 30 B); every candidate of runs 30-33 made `turns` fall as well |
| `suite_mild` (1-2 cm tiles) | **walks to 0.5 m/s**; 2 falls per leg at the 0.8 rung (humanT29eM: hold +0.8 forward, hold -0.5 backward) and a 1-in-4 standing fall on two tile edges | high-tile landings (1.8-3.3 cm) where the plan's wrench on the new foot is wrong; the cap's tier-3 step-down arrives in the same stride |
| `suite_rough` (2-4 cm) | **parked** at run 24 E | the foot, not the schedule: 10 cm tiles under a 0.2 x 0.1 m sole |
| `curb_4` | **pass** (humanT25a, 0 falls both ways; not re-run on the current recipe) | the blind 5 cm swing clears a 4 cm curb it does not know about - with 1 cm to spare |
| `curb_8`, `stairs_3x10`, `course` | **not attempted blind** | swing height does not follow the cap tier; a 0.30 m tread the blind foothold may straddle |

Smoothness, for the record: the suite gate is `falls == 0`, `v_err`, torque-rate, solve-rate and limb
guards, with transition jerk / high-frequency acceleration as the primaries (`compare_suite.py`). MPC
solve rate is 40-45 Hz on the owner's machine; 32-36 Hz (three suites concurrently) visibly changes the
walk and was a confound in runs 25 B and 30 B.

## 4. What was tried and did not ship (runs 28, 30-33)

| run | candidate | mechanism | flat | slope_5 | slope_10 | verdict |
|---|---|---|---|---|---|---|
| 28 | humanT28 | schedule-level probe: a still-descending foot holds its touchdown and slides the schedule | - | `speeds` / `backward` FELL at the top crest | - (tiles: `speeds` 3.2 s, `backward` 21.5 s) | retired: 4 falls in 4 runs, all inside a probe (a 42 Hz hold reaches the 500 Hz side two periods late); replaced by the run 29 search |
| 30 A | humanT30a | base height weight 50 -> 10 | 2 falls / 3 suites | - | - | rejected: trades one dip for another |
| 30 B | humanT30b | floor on planned double-support sum fz (0.75 m g) | 0 falls, decel jerk -35 % | omni crest fall 1/2 (= baseline) | `turns` falls 2/2 (baseline 0/2) | parked, then removed |
| 31 a-g | humanT31f | double-support vertical-velocity cost, weight 8 | **WINNER twice** (steady jerk -8 %, no DS phase under 245 N) | guards-fail: omni crest fall, kink stumbles grow | - | **HELD** - the one unshipped lever with a win |
| 32 A | humanT32a | stance normal = measured sole | `speeds` FELL (0.8 -> 0.5 brake) | 0 falls, no gain | - | rejected |
| 32 B | humanT32b | stance normal latched at touchdown | pass | 0 falls, crest impulse gone (387 -> 60 deg/s) | 3 falls incl. `turns` 36.5 s | held, then removed |
| 32 C | humanT32c | latched, re-latched when the sole agrees with a moved plane | pass (plane-identical) | omni FELL 24.0 s | `turns` 24.1 s | rejected |
| 33 A | humanT33a | plane hold 3 s after a short-base contradiction | WINNER (jerk 110 -> 77) | 0 falls | `turns` 29.4 s (roll 127 deg) | held, then removed |

The pattern in the last four rows is the finding of runs 32-33, not a run of bad luck: every policy for
*which plane to hold a loaded foot to* loses to the unmodified `plane` on slope_10 `turns`, and none of
them touched the two falls the recipe actually has (`stops`, `omni` at the toe, both before 10 s). The
anatomies agree on why: at the ramp onset one foot is on the flat and one on the 10 deg ramp; a plane
fitted through both is a blend (+0.10 of 0.176 in run 33) and the vertical that `plane` falls back to
is half right. `measured`, `latched`, `tier` and `hold` are four ways of choosing which wrong answer to
stand on. The surface is piecewise; the model is one plane.

## 5. What the data established (facts to carry forward)

These are measured, repeatable, and independent of which candidate is on:

1. **The handover dip.** Every flat touchdown with pitch > 12 deg has a planned sum fz < 245 N in the
   first 60 ms of double support (robot weight 327 N); the quiet ones carry >= 290 N. The plan dives for
   a height reference it finds itself 1-2 cm above at the switch (run 30 A / B, `ds_load_tail.py`). The
   DS-vz cost at weight 8 removes it on flat (run 31).
2. **The sole edge.** A flat sole on a 10 deg ramp rests on a 3 cm edge (0.2 m x tan 10 deg); walking
   tolerates it at 0.2 m/s, standing on two edges does not (runs 25 B, 25 B'). The same geometry is the
   tiles' standing fall. This is why the foot orientation must follow the ground - and why a wrong normal
   is worse than no normal.
3. **A loaded sole must not be re-targeted.** The stance orientation equality (gain 100) rotates a
   loaded sole to a new normal within 50 ms; a 5 deg change gave a 387 deg/s pitch impulse (31f slope_5
   crest). Any normal handed to a foot in contact has to be right when it lands (run 32).
4. **The fitter's self-closing loop.** With no plane the soles are vertical, 7-9 deg off a 10 deg ramp;
   the heights those tilted soles report contradict every sample after, so the fitter stays at `none`
   (run 32 C''). The fit needs 4 double supports (~2 s at the capped 0.2 m/s) to confirm; a turn in place
   on the ramp gives it a short base every stride.
5. **The 0.8 m/s rung is the hard rung everywhere.** Flat decel 0.8 -> 0.5, tiles hold +0.8, backward
   hold -0.5: the same fast-stride, under-loaded-new-foot event (run 29 E anatomy).
6. **Solve rate is a parameter.** 36 Hz vs 42 Hz moved results more than several candidates did.
   Anything that makes the solve heavier has to pay for itself at 40 Hz.

## 6. What this says about blind terrain sensing

The blind stack senses the ground only where a foot has already been: sole heights in double support,
one sample per stride. From that it recovers a single plane after four strides and a roughness tier from
step differences. Judgement, from the scorecard and section 5:

- It **cannot know the plane before the first foot is on it.** All four recipe slope_10 falls are at the
  toe, before 10 s. No fitter policy fixes a measurement that does not exist yet.
- It **cannot represent two tiers under the two feet** (the onset blend). Per-foot normals would need
  per-foot ground - which the soles can only report after landing, when it is too late to plan the
  swing.
- It **cannot choose a foothold.** Tile edges, curb lips and stair treads are met by chance; the 1-in-4
  standing fall on two tile edges and the parked `suite_rough` are foothold problems, not control
  problems.
- It **cannot raise the swing for what it cannot see** (`curb_8`, stairs): swing height 0.05 m is a
  constant.

Each of these is a map lookup at the planned foothold, one stride ahead. That is the perception
requirement in one line. The controller already has the hooks: the `terrain_walk` pipeline plans
footholds from a `GroundTruthTerrainModel` (`heightAt`, `normalAt`; today built from a stairs config -
`docs/terrain_walking.md`), `getContactNormal(foot, time)` and the per-foot lift-off / touchdown height
sequences are exactly what the plane fitter feeds (`updateSwingOnSlope`), and the speed cap's tiers can
take a roughness-ahead number as readily as a trailing sole difference. Touchdown detection
(`contactSync`, the search) stays proprioceptive whatever the map says.

Numbers the record puts on a map, for the discussion (derived, not tested):

| quantity | from | why |
|---|---|---|
| height at the planned foothold, ~1 cm | `slopeHeightTolerance 0.01`; the 2 cm reference error behind the handover dip; 3 cm = a standing fall on an edge | the plan references the foot height; errors become load dips or edges |
| normal at the foothold, ~2 deg | `kTierAgreeCos` (2 deg) in run 32 C; 5 deg re-target = 387 deg/s impulse | the stance equality holds the loaded sole to it at gain 100 |
| look-ahead, one stride (0.3-0.5 m) | the swing touchdown is planned on the plane "one stride further along" (run 25 C) | the swing spline is built when the swing starts |
| latency, well under a stride (~0.3-0.5 s); not an MPC period | the plan needs the foothold height at swing start, not at the solve | a map 100 ms old is fine; a map one stride old is the blind fitter |
| edge / step detection, 2-4 cm | `stepKnots` tiers; `suite_rough` parked at 2-4 cm steps | foothold choice and swing height |

### The full scene

`TERRAIN=course` (`config/terrains/g1/course.yaml`, `description/mujoco/terrains/g1_course.xml`) is now the
whole ladder in one course, easy to hard along +x and mirrored at -x: mild tiles (1-5 m), 4 cm curb
(6.5-9.5), 5 deg ramp with a 0.35 m plateau (11-21), 8 cm curb (22.5-25.5), 10 deg ramp with a 1.058 m
plateau (27-41), three 10 cm stairs up / landing / down (42.5-45.8), rough tiles (47.3-51.3), with at
least 1.5 m of level ground between features. It was composed from the rung files, not from what passes
blind: by the scorecard the shipped recipe walks the first three features and is expected to fall
somewhere from the 8 cm curb on. That is the point - it is the perception target, and the distance
reached (`SCRIPTS=course`, a 0.4 m/s traverse) is the one number that will track the perception work
from the first run. No blind run on it exists yet; the first one is the baseline.

## 7. Pruned in this commit

Kept: everything in section 2, the run 31 double-support vertical-velocity cost (weight 0 in G1, the open
candidate `humanT31f`), the tooling, the tracked recipe configs, the record.

Removed - code, schema, G1 keys, candidate files and their contract tests, because each failed its gate
reproducibly and a knob nobody should turn is a trap:

| mechanism | keys | files |
|---|---|---|
| run 28 probe | `gait.contactSync.probeWindow`, `probeDescent`; `contact_sync/probed`, `probe_depth` telemetry | `ContactSync.*`, `SwitchedModelReferenceManager.*` (`applyProbeOffsets`), `controller.cpp`; `humanT28.yaml` |
| run 30 B total vertical force floor | `constraints.totalVerticalForce.*` | `WbIdTotalVerticalForceConstraint.*`, its unit test; `humanT30b.yaml`, `humanT30c.yaml` |
| run 32 stance-normal modes | `reference.groundHeight.stanceNormalMode` (`latched` / `measured` / `tier`; `plane` is the only behaviour and no longer a key) | `updateStanceNormals`, the per-foot normal atomics; `humanT32a/b/c.yaml` |
| run 33 plane hold | `reference.terrainSpeedCap.slopeHoldSeconds` | `TerrainSpeedCap.*` (`followedGradient`, `slopeHeld`); `humanT33a.yaml` |

The G1 config, `humanT29.yaml` and `humanT25c.yaml` are unchanged in behaviour (every removed key was
at its off value). The run notes and the README rows stay as the record.

## 8. Open items, in the order the evidence ranks them

1. **The first step from standing** (flat, every suite, 13-33 deg pitch, nearly a fall in run 33). Flat,
   reproducible, cheap, and the robot's worst moment on every terrain. Not yet diagnosed.
2. **`humanT31f`** (DS-vz cost 8): a flat win on the shelf, held on a slope_5 guard whose events are the
   recipe's own marginal places. Decide it against the slope_5 baseline's 1-in-2 omni crest with repeats,
   not one run.
3. **The ramp-toe falls** (slope_10 `stops` / `omni`): a map problem - section 6. Blind, the only
   structural move left is a per-foot ground model, which still lacks the measurement before the first
   landing.
4. **Tiles at 0.8 m/s and standing on edges**: foothold choice - a map problem.
5. Fitter hygiene if the blind fitter stays in use alongside a map: world-frame single-sample plane,
   faster confirmation than four strides.

## 9. Caveats on the whole body of evidence

- Simulation only (MuJoCo, the G1 model, the project's own estimator pinning the stance foot). None of
  this has touched hardware.
- Single-run gates. Several decisive events are 1-in-2 or 1-in-3 (slope_5 omni crest, the flat decel
  fall, the tile-edge stand). The six-script suite is a good filter and a weak statistic; a verdict that
  rests on one script in one run (several in runs 30-33 did) is a hypothesis.
- Machine load moved the solve rate by 20 % between sessions and the solve rate moves the walk.
- The scorecard entries for `curb_4` and `suite_mild` are from the run 25 / 29 recipes respectively and
  were not re-run on the final recipe.
