# Implementation Report: Stage 2 of the handover study (Gazebo probe, held-out reaction delays)

Status: **complete** (2026-11-30). Tasks 0 to 12 done. Plan A committed as `d6ccf92`; Tasks 11
and 12 (one tool sentence, the docs, this report) are not committed yet.

## Summary
Plan A (Tasks 0 to 8) is committed as `d6ccf92`: the batch runner passes the occupied cue, a
learned policy (named copies) and records a bag per episode; the simulator batch has three
held-out reaction-delay sets; `analyze_handover_results.py --stage2` and
`handover_stage2_bags.py` are written and tested; the pre-stated readings are in
`docs/sim_handover_policy.md` and in `~/.ros/handover_results/stage2/prestated.md` (sha256
`f860d887623e8b4c78b1405a066b3c1bba5f3522e19fc98bd0ff90d1a98ef5d1`, told to the user in the chat
before any Gazebo run; `prestated.sha256` also hashes the code diff and the three simulator
prediction files and the two weights copies). The smoke run (Task 9) passed; the Gazebo batch
(Task 10) gave 114 episodes with a final row after one fill; the tables, the cause C trace and
the docs followed.

**Results in one paragraph** (details: `docs/sim_handover_policy.md`, Stage 2, "Results"). Q1: no
hard-limit value above 0 and no stop in 114 Gazebo episodes. Q2: outcomes agree in 34, 34 and 33
of 34 conditions (rule 2, Stage 1 seed 4, Stage 1b seed 1); five of 27 condition groups are off
by more than 2 s in the delivery measure; park positions differ by up to 0.07 m. Q3: **the
simulator's ordering does not hold in Gazebo on these 34 conditions**: Stage 1 seed 4 reads the
same in both, Stage 1b seed 1 differs in reading 3 only (its simulator stop in condition 33 is a
handover in Gazebo). Q4: **stop reproduced in 0 of 12** policy episodes; Stage 1b seed 1's
condition 33 reach stood 7 to 11 mm above the stop distance three times; Stage 1 seed 4's
condition 32 flipped order in 2 of 3. Rule version 2 against Stage 0.5: no outcome changed.
Held-out delays (simulator): both families robust on all three sets, Stage 1b a near miss on
`B_slow_limit`. Nothing is a verdict; the two options for cause C are written down, neither
implemented.

## Tasks

| # | Task | Status | Notes |
|---|---|---|---|
| 0 | Reference checks before any edit | done | gate exit 0; five diffs empty (`stage2/repro/before/`) |
| 1 | Runner: the cue and a policy | done | keys in `select_episodes` only; `check_policy` before any episode |
| 2 | Runner: a bag per episode | done | readiness wait on `Subscribed to topic '/odom'` added after review (M1) |
| 3 | Held-out delay sets | done | `B_fast` [0.0, 0.4], `B_slow` [4.5, 6.5], `B_slow_limit` [6.0, 8.0] s |
| 4 | `--stage2` tables | done | `Stage1(..., backend=)`; `--stage1`/`--stage1b` byte-identical |
| 5 | Cause C trace from bags | done | survey bags: traced min clearance equals the rows' `min_clearance_m` (4 of 4) |
| 6 | Checks, weights, build, review | done | see Validation; review fixes H1, H2, M1 to M4 applied |
| 7 | Readings before any run | done | doc section, `prestated.md`, `prestated.sha256` |
| 8 | Held-out sets in the simulator | done | 42 dirs x 1000 rows; the three probe deciders match the plan's probe table exactly |
| 9 | Safety check and smoke run | done | checklist below |
| 10 | Gazebo batch | done | 21:55 to 06:56 (9.0 h); summaries below |
| 11 | Fills, tables, traces | done | one fill (4 conditions); `stage2_tables.md`, `cause_c.md`; six bags of 32/33 checked against their logs |
| 12 | Docs and report | done | Results, cause C summary, How to run, limitations, key files; baseline doc |

## Task 9: the smoke run (2026-11-29, 21:34 to 21:53)

(a) Before Gazebo: no `ign gazebo`, no `ros2 launch`, no ranger_base / piper / CAN process, no CAN
interface listed by `ip -br link show type can`. 156 GB free on `/home`.

(c) Rows, column by column (all four): 50 columns; `episode_id`/`seed` 12 (14); facing 30.0;
right; `hand_extends` 1 (0); delay 0.5 to 1.0; facing change 0.0; twelve zero faults; rule version
2; repetition 0; attempt 0; scan check enforce; `occupied` 0 (1); `policy` empty / `stage1_seed4` /
`stage1b_seed1` / `stage1b_seed1`; backend gazebo; test set and feasible empty; scene shifts 0.0.
Outcomes handover, handover, handover, set_down (the simulator's). All five violation columns 0.
`delivery_outside_70_sec` / `delivery_window_sec`: 53.908 / 53.908, 20.36 / 20.36, 6.252 / 23.46,
91.012 / 100.312. `offer_bearing_deg` filled (−89.8, 89.9, 57.8, −84.0).

(d) Which decider ran (`standoff: bearing`): rule 2 −90°, Stage 1 seed 4 +90°, Stage 1b seed 1
+60° (the simulator's three bearings); condition 14 chose 60° then re-chose −90° (set-down).

(e) Bags: 15 topics each, none empty; phases PICK, AWAY, TRANSIT, APPROACH, OFFER (PLACE in 14),
WAIT, RELEASE, RETREAT, DONE (the latched PICK caught from its first message); MPC states IDLE,
TRACKING, REACHED; gate speed scale 2560 to 4739 messages; measured occupied all false in 12, all
true in 14; sizes 20.1, 13.4, 15.6, 26.4 MB. Trace: four rows, reading "no turn".

(f) `--stage2` on the smoke rows and set A: one Gazebo row per decider in condition 12, each paired
with its simulator row (three pairs for 12, one for 14); success denominator 1 per decider in
condition 12; paired delivery difference from one pair (−33.5 s Stage 1 seed 4, −47.7 s Stage 1b
seed 1); Stage 1b seed 1 reads "does not hold: row counts differ" on rule 3 (2 rows against rule
2's 1), as it must.

Rescaled: episode cycles 154 to 255 s without a retry (one bringup retry, "controllers not ready",
cost 445 s); bags about 19 MB each: **about 2.2 GB for 114 episodes; the batch about 7 to 8.5 h**.

## Task 10: the Gazebo batch (started 2026-11-29 21:55)

Chunk rule2 (finished about 02:00; runner summary, copied):
```
34 episodes, 46 rows
bringup retries: controllers not ready: 12, grasp_manager could not detach every object at startup: 11
prefix failures: attach object: 2, bringup_failed: 8, slow base: 2
retries that then delivered: 11
```
Every condition has a final row that is not a prefix failure. Bringup failures were spread over
many ROS domains (no single-domain discovery loss; no cleanup was needed). The flake rate is
higher than Stage 0.5's (3 to 7 extra rows per chunk), so the chunks take about 3.1 h, not 2.5 h.
`whole_body_mpc` prints a casadi `RuntimeError` traceback at shutdown in some episodes, after the
episode's DONE phase: teardown noise, not a decider error (the rows are valid).

Chunk stage1_seed4 (finished about 04:20; runner summary, copied):
```
34 episodes, 42 rows
bringup retries: controllers not ready: 10, grasp_manager could not detach every object at startup: 15
prefix failures: attach object: 4, bringup_failed: 8
retries that then delivered: 2
```
Conditions 22, 23, 32 and 33 failed before TRANSIT in both attempts (bringup_failed, attach
object): no final row yet; no outcome failure after TRANSIT.

Chunk stage1b_seed1 (runner summary, copied): all 34 conditions with a final row.
```
34 episodes, 44 rows
bringup retries: controllers not ready: 9, grasp_manager could not detach every object at startup: 6
prefix failures: attach object: 2, bringup_failed: 5, slow base: 3
retries that then delivered: 9
```
Repetitions 1 and 2 of conditions 32 and 33 (`gazebo_turn/`), 4 episodes per decider, all with a
final row:
```
rule2:          4 episodes, 4 rows; bringup retries: none; prefix failures: none
stage1_seed4:   4 episodes, 4 rows; bringup retries: none; prefix failures: none
stage1b_seed1:  4 episodes, 6 rows; bringup retries: controllers not ready: 2, grasp_manager
                could not detach every object at startup: 2; prefix failures: attach object: 1,
                bringup_failed: 1; retries that then delivered: 2
```
The chain ran from 2026-11-29 21:55 to 2026-11-30 06:56 (9.0 h); `ign gazebo` was gone at the end.
Bags: 1.7 GB (`gazebo/`) + 195 MB (`gazebo_turn/`).

Fills written into `stage2/reruns.md` before running (they run after the whole chain):
stage1_seed4 conditions 22, 23 (written 02:50) and 32, 33 (written 05:20), one
`stage1_seed4_fill` directory with `--only 22 23 32 33`.

## Task 11: fills, tables, traces

- Fill `gazebo/stage1_seed4_fill` (`--only 22 23 32 33`, written into `reruns.md` at 02:50 and
  05:20, run 07:20 to 07:36): `4 episodes, 4 rows; bringup retries: controllers not ready: 1;
  prefix failures: none`. Outcomes timeout, timeout, handover, handover.
- `stage2_tables.md`: six sections and the not-a-verdict line; `cause_c.md`: 150 rows (every
  attempt, not the plan's 114 final rows), a reading for each of the 12 policy episodes of
  conditions 32 and 33, the 22 missing bags all `bringup_failed` attempts (no recorder starts).
- Hand check of the six repetition-0 bags of conditions 32 and 33 against their episode logs:
  the phase order is identical; the phase edges agree within 0.1 to 0.2 s (policies) and 0.6 s
  (rule 2's longer episodes: the log is wall time, the bag sim time); no episode failed.
- Clock-independent check of the Stage 1b seed 1 condition 33 bags: the raw scale-reason strings
  never read `stop distance`; the rows have `safety_stops` 0 and `viol_stop_distance_sec` 0.
- Bags: 1.8 GB (`gazebo/`) + 195 MB (`gazebo_turn/`).

## Deviations from Plan
- `analyze_handover_results.py` and the trace tool are given result **directories** (`dir/*/`),
  not `dir/*`: a CSV file passed as an argument is read as rows (`load_rows`), so the trace's own
  `trace.csv` beside the smoke directories became a phantom decider `rule1`. No code change; the
  commands of Tasks 9 and 11 pass directories only.
- The `--stage2` tests live in `test_handover_stage2_tables.py` (not in
  `test_analyze_handover_results.py`).
- The turn time is when the true facing first moved half its largest change after TRANSIT (robust
  to a gradual turn), not the largest single step; a turn under 5° is "no turn".
- `t_approach` is the last APPROACH edge (the decision the offer followed; a re-choice starts
  another), with `approach_edges` reported.
- "Reach stays above" needs the clearance and the scale reason both recorded, else "not recorded"
  (review H1). Unstamped bag messages stay on the sim clock (review H2: rosbag2's receive times are
  wall clock).
- Stage 0.5 rows passed by path are left out of `--stage2` with a note (review M3).
- After `d6ccf92`, one sentence of `handover_stage2_tables.py` (the Q3 line) was reworded before
  `stage2_tables.md` was rendered ("does not hold" followed by the definition of "holds" read as a
  contradiction); no computation changed; recorded under the doc's "Notes after the runs".
- `cause_c.md` lists every attempt (150 rows), not only the 114 final ones.
- The bringups were flakier than in Stage 0.5 (23 to 25 bringup retries per 34-condition chunk),
  so the chain took 9.0 h, not 6.5 to 8 h; no single-domain discovery loss, no cleanup needed.
- Not done: the old `/dev/shm/fastrtps_*` files (1242, some from May) were left alone; they may
  raise the bringup flake rate.

## Validation (Plan A)

| Level | Status | Notes |
|---|---|---|
| Static analysis | pass | `ament_flake8 src/ranger_sim`, `ament_pep257`: zero findings |
| Unit tests | pass | batch 82, sim batch 22, analyze 49, stage2 tables 28, stage2 bags 20, fit 20, fidelity 6, recorder 61, launch 19, baseline 50, policy 22, episode 37, core 91, person 69, rules v2 31, v3 19 |
| Full suite | pass | `colcon test` ranger_sim: 1919 tests, 0 failures, 51 skipped (4 stale `ranger_description` failures of 2026-11-01 are another package's) |
| Reference checks | pass | before and after: gate exit 0, `gate.md`, `rule2_A`, `stage1b_seed1_A`, `stage1_tables.md`, `stage1b_tables.md` identical |
| Weights | pass | `7e551a92...1dde34`, `f8f94474...bef6e8` |
| Held-out sets | pass | `rule2_B_slow` 469; `stage1b_seed1_B_slow_limit` 406 with 68 timeouts |
| Smoke run | pass | Task 9 above |

## Files Changed

| File | Action |
|---|---|
| `src/ranger_sim/tools/run_handover_batch.py` | UPDATED (+151 / −17; 793 lines) |
| `src/ranger_sim/tools/run_handover_sim_batch.py` | UPDATED |
| `src/ranger_sim/tools/handover_stage1_tables.py` | UPDATED (`backend`) |
| `src/ranger_sim/tools/analyze_handover_results.py` | UPDATED (`--stage2`; 695 lines) |
| `src/ranger_sim/tools/handover_survey.py` | UPDATED (`bag_messages(path, types=None)`) |
| `src/ranger_sim/tools/handover_stage2_tables.py` | CREATED (463 lines) |
| `src/ranger_sim/tools/handover_stage2_bags.py` | CREATED (430 lines) |
| `src/ranger_sim/test/test_handover_stage2_tables.py`, `test_handover_stage2_bags.py` | CREATED (28 and 20 tests) |
| `src/ranger_sim/test/test_run_handover_batch.py`, `test_run_handover_sim_batch.py` | UPDATED (+30 and +5 tests) |
| `src/ranger_sim/CMakeLists.txt` | UPDATED (two test entries) |
| `docs/sim_handover_policy.md` | UPDATED (Stage 2 section, results, How to run, limitations, key files) |
| `docs/sim_handover_baseline.md` | UPDATED (runner options, Stage 2 regression note) |
| `.claude/PRPs/reports/sim-handover-policy-stage2-report.md` | CREATED |

No file under `scripts/`, `launch/` or `config/` changed. Not committed (by design): weights,
bags, logs, result CSVs under `~/.ros/handover_results/stage2/`.

## Held-out reaction delays (simulator only; readings rendered early, they need no Gazebo)
All families "robust" on `B_fast`, `B_slow` and `B_slow_limit`. Stage 1b on `B_slow_limit` is a
near miss: success difference against rule 2 per seed −0.059, −0.116, −0.066, −0.083, −0.081
(mean −0.081, margin 0.10; seed 1 alone fails), every seed losing 33 to 68 hand-extends episodes to
the take timeout where Stage 1 loses none (`stage2/sim/held_out_tables.md`).
