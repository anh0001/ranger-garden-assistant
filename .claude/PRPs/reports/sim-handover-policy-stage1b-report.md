# Implementation Report: Stage 1b of the handover study (the evaluation fixed, retrained, re-evaluated)

## Summary

Stage 1b replaces Stage 1's primary measure with `delivery_outside_70_sec` (outside ±70° over
the whole delivery, from the first base pose within 2.0 m to the release; computed by the one
`EpisodeMetrics` class of the Gazebo recorder and the simulator), splits set A into an agreeing
set A (102) and a stress set A_stress (102), makes the stop rule relative to rule version 2
(`analyze_handover_results.py --stage1b`), fixes the causes of the stops and the missing routes
in the shared code (per-tick stop hold, MPC hold, a free-standoff re-choice with a 0.5 s hold,
fallback waypoint headings), checks the new measure against the only Gazebo trajectories (the
Stage 0.5 scan survey: within 2.0 s in all four episodes), versions the policy's path feature,
retrains five seeds on the new reward and re-evaluates 14 deciders on three sets. No Gazebo,
no ROS command, no hardware command.

**Verdict, in the kinematic simulator: the Stage 1b policy is not meaningfully better than any
rule version.** It fails one rule only, rule 3 on set A: four of its five seeds stop in the 3
repetitions of one condition (episode 33, the 45.8° facing change), where rule version 2 does
not stop; that is cause C, which the plan left as a known limit. Rules 1 and 2 hold against
every version on both sets (paired delivery measure against version 2: −17.1 s on A, −9.1 s
on B; success equal). **The Stage 1 policy, re-evaluated as it is under the Stage 1b protocol, is
meaningfully better than every rule version**, worse in the person's reach and in the share of
deliveries from outside ±70°. Numbers: `docs/sim_handover_policy.md` "Results (Stage 1b)";
tables: `~/.ros/handover_results/stage1b/stage1b_tables.md`.

## Assessment vs Reality

| Metric | Predicted (Plan) | Actual |
|---|---|---|
| Complexity | Large: 29 files (2 new, 27 updated); 2 to 6.5 h of training, about 15 min of evaluation | 32 files: 3 new (`tools/handover_survey.py`, the survey fixture, this report), 29 updated (27 code and test files in `b6613c2`, the two docs); training 2.3 to 3.4 h per seed, all five at once; evaluation about 10 min |
| Confidence | 6/10 whole plan, 8/10 Plan A | Plan A as planned except the clock of the bag replay and the 0.5 s hold (below) |
| Gate | `check` byte-identical after Tasks 1, 2, 6 | byte-identical after every change (checked 7 times) |
| Survey check | within 2.0 s in each of 4 episodes | −0.02, +1.84, +0.07, 0.00 s |
| Simulator cost | not estimated | set B with rule 2: 41 s at `--jobs 16` (Stage 1: 18 to 27 s); route searches about two thirds of it |

## Tasks Completed

| # | Task | Status | Notes |
|---|---|---|---|
| 0 | Precondition: Stage 1 committed | done | the user chose to commit it: `0fc555e` (40 paths and `docs/sim_handover_policy.md`, force-added; the three foreign edits and `.aris/`, `.claude/skills/` left out) |
| 1 | The new measure | done | `STAGE_0_5_COLUMNS`, `STAGE_1B_COLUMNS`, `DELIVERY_RADIUS_M`, `Limits.delivery_radius`, `_delivery_view`, `on_release`, `on_grasp_state(state, now)`; recorder parameter; `route_delivery_time`; `geometric_best_delivery` and two `view_table` columns |
| 2 | Causes of the stops and missing routes | done | per-tick hold on legs and the MPC move; free-standoff re-choice in both wait loops; `ROUTE_FALLBACK_YAWS`; `_plan_sec` for fallback routes |
| 3 | Survey replay and check | done | `survey-fixture`, `check-survey`; `tools/handover_survey.py`; the fixture (4 rows) |
| 4 | Test sets and `--label` | done | `A` (102, agreeing), `A_stress` (102), `B` unchanged; `row_label` |
| 5 | `--stage1b` | done | `Protocol`, families, relative stops, offer share, violation episodes, the stress set's headings |
| 6 | Reward and observation | done | `VIEW_COST_COLUMN`, `OBSERVATION_VERSION` 2, `observation_version` in `policy.npz`, `delivery_primary_mean_sec` |
| 7 | Retrain five seeds | done | 5 × 301056 steps in 8183 to 12158 s; no extension (the largest fall of `delivery_primary_mean_sec` between 250000 and 300000 steps: +0.55 s, seed 4; seed 2 rose by 1.68 s); the validation delivery measure flat at 11 to 13 s from 50000 steps on; commit `b6613c2`; `run.json` `dirty: true` because of the three foreign files only (`train/source_status.txt`, `train/source.diff`). Rate: 10 to 12 steps/s per seed over the first 2048 steps (Stage 1: 11 to 14), 16 to 20 cumulative at 20480 to 24576 steps (20:11, 1190 to 1240 s in) and rising; rescaled wall time 3 to 4.6 h per seed, all five at once (the plan: 2.1 to 6.4 h) |
| 8 | Re-evaluate, tables | done | 42 directories (14 × 1000, 28 × 102 rows); `stage1b_tables.md` with a sentence per family and rule version; the gate `diff` empty; `check-survey` exit 0 |
| 9 | Docs, report, review | done | `docs/sim_handover_policy.md` ("Stage 1b" with results, limitations, key files), `docs/sim_handover_baseline.md` (the 2026-11-28 changes, `--stage1b`, 50 columns); review below; README unchanged (no statement about build or launch became false) |

## Deviations from Plan

- **The free-standoff re-choice waits 0.5 s** (`core.NON_FREE_HOLD_SEC`): the user's decision of
  2026-11-28 after a measurement. As planned (re-choose at the first non-free poll), rule
  version 2 re-chose on noise in 51 of 855 no-turn episodes of set B (1 % at σ < 2.5 mm, 11 % at
  7.5 to 10 mm), and 7 handovers and 2 timeouts became `no_standoff` (the re-choice saw no usable
  standoff on its noisy sample; traced in episodes 194, 384, 702). With the hold: 3 such
  re-choices, none lost, the same outcomes in every real-turn target episode; a −3 cm margin
  variant was also measured and lost the same 9.
- **The bag replay's clock is the messages' header stamps** (sim time, the recorder's own
  clock), not the receive times: the self-check error is 0.008 / 0.018 s against 0.19 / 0.27 s.
  Phases (no stamp) take the last stamp plus the receive time since it.
- **A new file `tools/handover_survey.py`** (the bag decoding and the replay): with them,
  `fit_handover_sim.py` reached 838 lines, over the 800-line ceiling.
- **The fallback runs only when `ROUTE_FALLBACK_YAWS` is not empty**, so an empty tuple switches
  it off instead of repeating the default searches.
- **Five existing tests changed by design, not two**: the column count (50), set A's size (102),
  the rule-2 cap test of the two-waypoint search (the fallback would find a route at 135°; the
  test now pins the default searches, and a new test caps the fallback), the policy row test of
  set A (3 rows, not 6), and the env's return-of-a-row test (the view term reads the delivery
  measure).
- **The plan's test "`route_view_times` is 0 along a ±90° standoff's last leg" is not literally
  true**: the old twin counts every sample within 1.5 m, phase-blind. The tests check instead
  that a leg between 1.5 and 2.0 m counts for the new twin only, and that the (−90°, 0.9 m) leg
  counts more for the new twin than for the old.
- **A verdict set without rows fails the claim** under `--stage1b` (named as "set B (no rows)"):
  the plan's verdict is on sets A and B; a smoke run with set A only had claimed "better".
- **`on_release` skips a zero step**: the simulator releases on a tick, and a zero step resets
  the closing-speed reference (a test pins that the closing speeds do not change).
- **`save_weights` writes the layers only** (a loaded file's other arrays are written anew), so
  a loaded `policy.npz` can be saved again.

## Code review (Task 9)

A reviewer read commit `b6613c2`: no CRITICAL or HIGH finding. Fixed after the commit, in the
analysis and survey tools only (no simulator code, so the evaluation plays the training's code):

- MEDIUM: `--stage1b`'s rule 3 compared raw stop counts; a seed with another number of rows on
  the set than rule version 2 now fails it ("row counts differ").
- MEDIUM: a missing success rate counted as 0.0; under `--stage1b` it now fails rule 2 (a rule
  without feasible rows, or a seed without).
- MEDIUM (no change in behaviour): a seed without a paired primary already counted against the
  quorum (it was left out of the count); the code now says so, and a test pins it.
- LOW: the sentence named set B's worsening of a metric over set A's; it now names the largest.
- LOW: the survey replay ends the delivery at a detach after the bag's last message; the bag
  path goes into the sqlite URI escaped (`Path.as_uri()`).

Not fixed (shared simulator code, while the training ran on `b6613c2`): `on_phase(RETREAT)`
before the window opens would end the delivery measure (no phase order produces it), and
`_plan_sec` tells a fallback heading by float equality with the start's and the goal's yaw
(a fallback waypoint at exactly one of them costs the one-waypoint planning time).

## Issues Encountered

- `pytest` with `-p no:launch_testing` failed to collect in the training environment (the
  plugin is not installed there); the venv tests run without that option.

## Target episodes of set B (Task 2's check)

| Episode | Decider | Stage 1 | Stage 1b | Why |
|---|---|---|---|---|
| 76 | rule 2 | stopped | handover (1 re-choice) | causes A and B fixed |
| 286 | rule 2 | stopped | stopped | cause C, left as decided |
| 338, 464, 580, 752, 860 | rule 2 | stopped | no_standoff (1 re-choice) | the re-choice finds no usable standoff for the turned person |
| 562 | Stage 1 policy, seed 0 | stopped | handover (1 re-choice) | cause B fixed |
| 562 | Stage 1 policy, seeds 1 to 4 | stopped | handover, success 0 | the measured clearance flickers around 0.15 m in the retreat; 0.1 s of `viol_stop_distance_sec` |

## Results (Task 8), in the kinematic simulator

| | rule 2, A / B | Stage 1 policy, A / B | Stage 1b policy, A / B |
|---|---|---|---|
| success on feasible | 75/78 / 472/544 | 0.969 / 0.858 | 0.962 / 0.868 |
| `stopped` | 0 / 1 | 0 / 0 | 3,3,3,0,3 / 0 |
| episodes with a violation | 0 / 1 | 0 / 0 to 1 | 0 to 3 / 3 to 8 |
| `delivery_outside_70_sec` (primary, s) | 29.6 / 20.9 | 13.5 / 14.2 | 12.5 / 11.7 |
| `time_outside_70_sec` (Stage 1's primary, s) | 24.9 / 14.2 | 1.46 / 1.22 | 8.27 / 4.06 |
| deliveries from outside ±70° | 0.32 / 0.36 | 0.36 to 0.46 / 0.44 to 0.48 | 0.16 to 0.32 / 0.36 to 0.39 |
| `person_reach_m` | 0.391 / 0.394 | 0.430 / 0.422 | 0.363 / 0.398 |

The Stage 1b policy's 12 stops: episode 33 of set A in all three repetitions for seeds 0, 1, 2
and 4 (one condition repeated: set A has no noise, its repetitions give identical rows), in the
retreat (`back to the pre-standoff`, minimum clearance 0.149 m). Traced (seed 0, repetition 0):
OFFER at the first decision at the pre-standoff (65.6 s, the hand not yet out, standoff at 14°);
the MPC's reach from 66.05 s; the person's 45.8° turn at 66.30 s makes the standoff non-free;
the reach ends 0.149 m from the knees (cause C); without noise the base stands for the whole
drive timeout. With `NON_FREE_HOLD_SEC` patched to 0 the episode and seed 0's five set B
violation episodes (139, 338, 512, 562, 720) give identical rows: the user's 0.5 s hold plays
no part in them. Rule
version 2 and seed 3 re-choose there and end `no_standoff`; the Stage 1 policy hands over from
44°. On set B the same situation ends with the base moving on noisy ticks above the stop
distance: 3 to 8 episodes per seed with 0.05 to 0.35 s of `viol_stop_distance_sec`.

## Validation Results

| Level | Status | Notes |
|---|---|---|
| Static analysis | pass | `ament_flake8 src/ranger_sim`: 0; `ament_pep257` scripts, tools, launch, test: no problems |
| Unit tests (each file alone) | pass | system Python: analyze 45, recorder 61, core 91, baseline 50, launch 19, person 69, batch 52, rules v2 31, v3 19, episode 37, fidelity 6, sim batch 17, fit 18, policy 22; venv: env 22, train 7 (5.6 min) |
| Build and full suite | pass | `colcon build --packages-select ranger_sim`; `colcon test` without the four Gazebo tests: 1824 tests, 0 errors, 0 failures, 51 skipped (Stage 1: 1718, 47; the 4 new skips are venv-only tests) |
| The gate | pass | `check` exit 0, `diff` against Stage 1's `gate.md` empty after every change |
| `--stage1` | pass | reproduces `stage1_tables.md` byte for byte |
| Survey | pass | `check-survey` exit 0; the bag directories still hold only their `.db3` and `metadata.yaml` |
| Manual | pass | no `ign gazebo` process started by this work; `scan_survey/bag_4/` lists only `bag_4_0.db3` and `metadata.yaml`; `git status` shows no weights, logs or result CSVs, only the two fixtures |
| Training (Task 7) | pass | 5 × `run.json` (observation version 2), `policy.npz`, `validation.csv` with 6 lines; every log ends with "301056 steps in" |
| Evaluation (Task 8) | pass | 42 directories, `stage1b_tables.md`, the gate unchanged, `check-survey` exit 0 |

## Files Changed

| File | Action |
|---|---|
| `src/ranger_sim/scripts/handover_metrics.py`, `handover_recorder.py`, `config/handover.yaml` | UPDATED: the delivery measure, `delivery_radius` |
| `src/ranger_sim/scripts/handover_episode.py`, `handover_core.py`, `handover_baseline.py` | UPDATED: the holds, the debounced free-standoff re-choice, the fallback headings, `route_delivery_time` |
| `src/ranger_sim/scripts/handover_policy.py`, `handover_env.py`, `config/handover_sim.yaml` | UPDATED: observation version, the reward column |
| `src/ranger_sim/tools/analyze_handover_results.py`, `handover_stage1_tables.py` | UPDATED: `LOCKED_1B`, `--stage1b`, families, relative stops |
| `src/ranger_sim/tools/run_handover_sim_batch.py`, `train_handover_policy.py`, `fit_handover_sim.py` | UPDATED: sets, `--label`; validation column; survey commands |
| `src/ranger_sim/tools/handover_survey.py`, `test/data/handover_stage0_5_survey_delivery.csv` | CREATED |
| 12 test files (`test_handover_recorder`, `_episode`, `_core`, `_baseline`, `_policy`, `_env`, `_rules_v2`, `_episode_fidelity`, `test_run_handover_sim_batch`, `test_analyze_handover_results`, `test_fit_handover_sim`, `test_train_handover_policy`) | UPDATED |
| `docs/sim_handover_policy.md`, `docs/sim_handover_baseline.md`, this report | UPDATED / CREATED |

Committed: `0fc555e` (Stage 1, the precondition) and `b6613c2` (the Stage 1b code; the
training ran on it). Not committed: the review fixes in `tools/handover_stage1_tables.py`,
`tools/handover_survey.py` and their tests, both docs and this report (git-ignored: `git add -f`
when committed). `stage1b_tables.md` was rendered by the review-fixed
`handover_stage1_tables.py`, so the tables' code is in no commit yet; the simulator, the
policies and every row come from `b6613c2`.

## Tests Written

| Test file | New tests | Area |
|---|---|---|
| `test_handover_recorder.py` | 11 (+1 parameter) | the delivery measure's start, end (detach, `on_release`, RETREAT), zero case, closing reference, node parameter and detach time, 48-column files |
| `test_handover_episode.py` | 13 | the radius, the measure in episodes, `route_delivery_time`, the per-tick hold, the MPC hold, the debounced re-choice and noise flicker, the fallback's planning time |
| `test_handover_core.py` | 4 | the fallback headings, the 135° route of the shifted case, version 1 without it, the cap |
| `test_handover_baseline.py` | 4 | the Gazebo wait's re-choice, hold and flicker |
| `test_fit_handover_sim.py` | 8 | the detach offset, the fixture and its self-check, the survey rule, read-only bags, the replay against the fixture, a late release, URI characters |
| `test_handover_episode_fidelity.py` | 1 | the survey rule on the simulator |
| `test_run_handover_sim_batch.py` | 5 (7 cases) | sets A, A_stress, B, `--label` |
| `test_analyze_handover_results.py` | 18 | loading, the geometric best delivery, `view_table`, every `--stage1b` rule, families, the stress set, the review fixes |
| `test_handover_policy.py` | 4 | observation versions 1 and 2, round trip, re-saving |
| `test_handover_env.py`, `test_train_handover_policy.py` | 2, 2 | the reward column, the env's version; `run.json` and `policy.npz` versions, the validation column, re-exporting a Stage 1 model |

## Next Steps

- [ ] Commit the review fixes, the docs and this report (when asked; `git add -f` for `docs/` and `.claude/`)
- [ ] Decide how to handle cause C before more training: it causes every stop of the retrained policy and the violation episodes of both families
- [ ] Stage 2 in Gazebo with one policy file (`policy_weights:=`)
