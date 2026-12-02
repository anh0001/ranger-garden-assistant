# Implementation Report: Stage 2b of the handover study (an offer lock in the simulator; the bringup failures)

Status: **complete** (2026-11-30). Tasks 0 to 9 done. The pre-stated readings are committed
(`6867aed`); everything else is not committed.

## Summary
Stage 2b adds a switch to the learned policy's waiting mask (`offer_lock`: `off` by default,
`hand`, `hand_and_place`), plays the ten existing policies (Stage 1 and Stage 1b, seeds 0 to 4)
with it in the kinematic simulator on sets A, B, `B_fast`, `B_slow` and `B_slow_limit` (100
runs), and reports readings (a), (b) and (c) pre-stated in `docs/sim_handover_policy.md` before
any lock code existed. No training, no Gazebo, no change to the hard layer, the training
environment or the configs. Separately, a read-only look at the Gazebo bringup failures of
Stage 0.5 and Stage 2 (Task 6).

The pre-stated readings were committed first: `6867aed` (docs only), before any lock code;
`~/.ros/handover_results/stage2b/prestated.md` sha256
`34d89452b3d3d6aac2fdd5f81e10d50ec4c57ea945792573f2fbb4778ab2552b`, told to the user in the
chat before Task 2; `prestated.sha256` also hashes the ten policies and the 55 reused row files
and records "offer_lock occurrences in src/ranger_sim: 0".

**Results in one paragraph** (details: `docs/sim_handover_policy.md`, Stage 2b, "Results";
tables `~/.ros/handover_results/stage2b/stage2b_tables.md`; all in the kinematic simulator, none a
verdict). (a) With either lock, Stage 1b's `B_slow_limit` timeouts go from 39, 68, 33, 51, 42 to 0
(removed; 219 of the 233 become handovers), its set B violation episodes from 5.6 to 0.8 (removed;
rule version 2: 1) and its set A stops from 2.4 to 0.6 (reduced: seed 1 still stops in condition
33); every Stage 1 count reads "absent without the lock"; the two variants give identical counts.
(b) Share of the delivery gain kept on A / B: Stage 1 0.61 / 0.81 (`hand`) and 0.91 / 0.93
(`hand_and_place`), Stage 1b 0.70 / 0.86 and 0.93 / 0.96; Stage 1 "would pass" with both, Stage 1b
"would not pass: rule 3 on A" with both; under `hand` one seed per family is worse than rule
version 2 on set A (+12.3 s, +2.93 s), under `hand_and_place` none. The lock turns some
handovers into set-downs and `no_standoff` and about doubles the re-choices. Deliveries per seed on
set B rise with `hand` (+5.8, +7.0: no-hand timeouts become set-downs) and fall with
`hand_and_place` (−11.2, −14.8: held no-hand set-downs often end as timeouts). (c) The lock changes
about half of every policy's rows (both families alike), outcomes in 0.8 % to 11 %. All six
families robust on the three held-out sets. The doc ends with the data for the two decisions (the
offer rule; the family) and one marked sentence of opinion; nothing is chosen or implemented.

## Assessment vs Reality

| Metric | Predicted (Plan) | Actual |
|---|---|---|
| Complexity | Medium (11 files: 3 new, 8 updated) | Medium: 11 files (3 new, 8 updated) and this report |
| Confidence | 8/10 | Held; one tool assumption (condition 4 in a test) and one float detail (the lock at 12.0 s) needed changes |
| `handover_stage2b_tables.py` | about 330 lines | 520 lines |
| Locked runs | 0.6 to 1.2 h | 45 min (17:37 to 18:22; 2674 s of run time, about 30 s per 1000-episode set) |

## Tasks

| # | Task | Status | Notes |
|---|---|---|---|
| 0 | Reference checks on the untouched tree | done | gate exit 0; 9 of 9 diffs empty (`stage2b/repro/before`) |
| 1 | Pre-stated readings | done | doc section, `prestated.md`, `prestated.sha256` (66 files OK); committed as `6867aed` on the user's choice |
| 2 | The lock in the mask | done | deviated after review: a 1e-9 s tolerance at the unlock points (Deviations 3) |
| 3 | `--offer-lock` in the simulator batch | done | condition 16, not 4, in one test (Deviations 1) |
| 4 | `--stage2b` report | done | 40 tests |
| 5 | Checks after the code | done | lint clean; every test file green alone; venv tests unchanged and green; `colcon test` 0 failures in `ranger_sim`; 9 of 9 diffs empty again (`stage2b/repro/after`); a code review; a dry run of the report |
| 6 | Bringup failures (read-only) | done | cause not established; finding below and in `docs/sim_handover_baseline.md` |
| 7 | The 100 locked runs | done | 100 directories, 82040 rows; every `run.json` matches its name and Task 1's weights hashes; the code was byte-identical before and after (`runs_code.diff`); no run repeated |
| 8 | The tables | done | `stage2b_tables.md` in 24 s; the unlocked numbers equal the reference values and `stage1b_tables.md`; reading (c) recounted by hand for Stage 1b seed 1 on B (518 and 20 of 1000); a post hoc outcome cross-tab added (Deviations 11) |
| 9 | Docs and this report | done | Results and the data for the two decisions; the pre-stated text unchanged (`sed`-range diff empty, `prestated.sha256` OK) |

## Deviations from Plan

1. **Task 3, the forked-path test uses condition 16, not 4.** With the synthetic OFFER-bias
   weights of the test, the measured hand is already extended at the first waiting decision in
   condition 4 (and in every facing 0° and 30° hand condition of set A), so the lock changes
   nothing there; at facings 60° and 90° (conditions 16 to 29) it is not yet out. Found with the
   bias weights only; it says nothing about the trained policies (reading (c) does).
2. **Task 3, the set-down test compares `duration_sec`, not `waiting_sec`**: `waiting_sec` is the
   WAIT phase after the offer and stays 0.0 for a set-down; the held set-down shows in the
   duration (154.0 s against 160.5 s with the bias weights in condition 2).
3. **Task 2/5, the lock's unlock points compare with WaitClock's tolerance** (after the code
   review, before any locked run). The plan's exact code compares `waited_sec` with 12.0 s and
   3.0 s exactly; `waited_sec` is a difference of tick times (`now = ticks × 0.05`,
   `handover_episode.py:437`) and reads 11.999999999999998 s after 240 ticks from some starts.
   `WaitClock.due` counts that as the 12.0 s decision (1e-9 tolerance), the exact comparison
   kept OFFER (or, for `hand_and_place`, PLACE) masked there, and the policy's WAIT was then
   repeated for another 0.5 s. With `reached = waited_sec + 1e-9`, OFFER opens at the decision
   the clock takes at 12.0 s and PLACE at 3.0 s, as the pre-stated text says ("the wait has
   reached 12.0 s"). Inside the lock branch only: `off` is unchanged (nine reference diffs empty
   after the change); one of WAIT and OFFER is still always valid (`not wait_open` stays in the
   expression; tested for every combination, the two rounded values included). Told to the user
   in the chat before the runs and noted under "Results" in the doc.
4. **Task 5, more fixes from the review**: a family mean over fewer seeds than the family has is
   marked "(k of n seeds)", and the share kept uses the seeds with both values; `check_lock` also
   refuses a label with `_lock` after `_seed` (it failed only in the tables before) and a locked
   label with no family before its suffix (`_lock_seed1`). Not changed: a label is not checked
   against its weights (the review's LOW 3); Task 7 checks every `run.json`'s weights hash against
   the directory name instead.
5. **Task 5, a dry run of `--stage2b` before any locked row existed** (not in the plan): the 55
   reused directories, each policy row copied in memory as `<family>_lock_seed<k>` and
   `<family>_lockplace_seed<k>`, rendered to `stage2b/repro/rehearsal_tables.md` in 21 s. It gave
   45122 and 82040 rows, the unlocked gains −15.9, −6.5, −17.1, −9.1 s with the per-seed lists of
   `stage1b_tables.md`, the reference symptom counts, 469 of 544, reading (c) 0 everywhere and a
   share kept of 1. A tool bug would have been found before any locked number existed.
6. **Task 5, the first "after" reference run is kept** as `stage2b/repro/after_pre_review` (9 of
   9 empty, before the review fixes); `repro/after` is the run after them (9 of 9 empty).
7. **Task 4's test fixture has no infeasible hand-extends episode** (the 8 infeasible conditions
   of the 34 are no-hand ones), so the timeout test makes one explicitly.
8. **The report's limits are five sentences**, not four: the pre-stated "What limits every
   reading" names five (sets reused, no training with the lock, the park error, the held-out
   bands chosen after a probe, set A's stop race).
9. **The skill's `git pull --rebase` was not run**: the plan pins its line references to
   `3270d24` and five foreign modified files must stay as they are.
10. **Task 6 was done by a read-only subagent**; its counts were re-run and checked here before
    anything was written (the plan's own command reproduces every count of the Notes).
11. **Task 8, an outcome cross-tab after the tables** (post hoc, marked so in the doc): "success on
    feasible" counts a set-down as a delivery, so it hid that the `hand` lock turns handovers into
    set-downs (Stage 1 seed 1: 27 of 54 on set A). Two scratch scripts (`stage2b/crosstab.py`,
    `crosstab2.py`, outputs `.txt`) count unlocked → locked outcomes, the second in every episode
    group (hand / no hand × feasible / not) with the deliveries per seed; it showed that
    `hand_and_place` lowers deliveries on set B, which corrected two bullets of the first draft of
    "For the two decisions" and its opinion sentence before this report. The tool was not changed
    after the runs.
12. **The doc's "Locked against unlocked" list gives family means** (with [min, max] where it
    matters); Task 9 asked for every number per seed. The per-seed values are in
    `~/.ros/handover_results/stage2b/stage2b_tables.md`, outside the repository.

## Validation

| Level | Status | Notes |
|---|---|---|
| Static analysis | pass | `ament_flake8 src/ranger_sim`: 93 files, no problems; `ament_pep257`: no problems |
| Unit tests (each file alone) | pass | policy 98, simulator batch 44, Stage 2b tables 40, Stage 2 tables 28, analysis 49, Gazebo batch 82, fit 20, fidelity 6, episode 37, baseline 50, recorder 61, rules v2 31, rules v3 19, core 91 |
| Venv tests (training Python) | pass | `test_handover_env.py` 22, `test_train_handover_policy.py` 7, unchanged |
| Build | pass | `colcon build --packages-select ranger_sim` |
| Full suite | pass | `colcon test` (the four sim tests excluded): `ranger_sim` 2060 tests, 0 failures, 51 skipped (the four failures `colcon test-result` lists are `ranger_description` results of 2026-11-01, outside this plan) |
| Reference checks | pass | before, after the code, after the review fixes: gate exit 0 and 9 of 9 diffs empty each time |
| Untouched | pass | no diff in `handover_env.py`, `handover_baseline.py`, `handover_safety.py`, `config/`; both configs keep Stage 1b's hashes (`8ae9c22b…`, `7dc1cb3a…`) |

## Files Changed

| File | Action |
|---|---|
| `src/ranger_sim/scripts/handover_policy.py` | UPDATED: `OFFER_LOCKS`, the lock in `wait_mask`, `offer_lock` on `PolicyObserver` and `PolicyDecisions` |
| `src/ranger_sim/tools/run_handover_sim_batch.py` | UPDATED: `--offer-lock`, `check_lock`, `run.json` |
| `src/ranger_sim/tools/analyze_handover_results.py` | UPDATED: `--stage2b` |
| `src/ranger_sim/tools/handover_stage2b_tables.py` | CREATED: the Stage 2b report |
| `src/ranger_sim/test/test_handover_stage2b_tables.py` | CREATED: 40 tests |
| `src/ranger_sim/test/test_handover_policy.py` | UPDATED: the lock's masks, the default, never empty, the rounded steps, the decisions |
| `src/ranger_sim/test/test_run_handover_sim_batch.py` | UPDATED: the option, the label guard, `run.json`, the workers |
| `src/ranger_sim/CMakeLists.txt` | UPDATED: the new test |
| `docs/sim_handover_policy.md` | UPDATED: the Stage 2b section (pre-stated part committed as `6867aed`), How to run, Known limitations, Key files |
| `docs/sim_handover_baseline.md` | UPDATED: "Bringup failures: Stage 0.5 against Stage 2" |
| `.claude/PRPs/reports/sim-handover-policy-stage2b-report.md` | CREATED: this report |

## The bringup failures (Task 6; read-only)

Counts re-run with the plan's command and equal to its Notes: failed bringup attempts per chunk
16, 24, 10, 16, 15, 17 (Stage 0.5, v1_r0 to v2_r2) against 23, 25, 15 (Stage 2); twice-failed
3, 7, 1, 2, 3, 4 against 8, 8, 5; extra rows 5, 6, 4, 3, 5, 7 against 12, 8, 10. First attempts
failed equally often (70 of 225 against 42 of 132, domain 53 out); the retry right after a failed
attempt did not (14 of 70 against 21 of 42, z 3.3). Excluded on this evidence: the bag recorder
(all 128 Stage 2 bag logs end with `Recording stopped`; a retry never follows a recorder), a
shared-memory transport error, the bringup's committed code, and the two uncommitted launch
changes (both dated 2026-11-21, before both stages). New evidence the plan did not have: the
Stage 0.5 runner outputs, still in an earlier session's scratchpad, show three cleanup regimes
(none in v1_r0 and v2_r0; `ros2 daemon stop` only in v1_r1 to v2_r2, where `fastdds shm clean`
failed once per bringup; both in `faults_late_run2` and Stage 2). Retries failed 1 of 23, 13 of
47, 7 of 21 and 21 of 42 under them, but a third bringup in the same domain after the same step
failed 3 of 19 in Stage 2: the step alone does not predict a failed retry. **The cause is not
established**; every split beyond the first two rates was found post hoc and is confounded with
the nights. Options (none taken) are in `docs/sim_handover_baseline.md`. The full finding and its
scripts: `~/.ros/handover_results/stage2b/bringups/` (`finding.md`). `/dev/shm` held 1261 entries
with identical names before and after; no Gazebo ran.

*Correction (2026-11-30).* The Stage 2 report's "23 to 25 bringup retries per 34-condition chunk"
against Stage 0.5's "3 to 7" compared two different counts (failed attempts against extra rows)
and left out `stage1b_seed1`'s 15; the same-unit numbers are above. The Stage 2 report is not
edited.

## Tests Written

| Test file | Tests | Covers |
|---|---|---|
| `src/ranger_sim/test/test_handover_policy.py` | 98 (9 new test functions, parametrized) | `off` equal to a written-out oracle over every combination; the two locks; never empty; rounded steps; unknown locks; observation unchanged; locked decisions |
| `src/ranger_sim/test/test_run_handover_sim_batch.py` | 44 (10 new test functions, parametrized) | the label guard; `run.json`; the default run unchanged; refusal writes nothing; the lock reaches forked workers; the set-down hold |
| `src/ranger_sim/test/test_handover_stage2b_tables.py` | 40 (27 test functions, parametrized) | the five words; families and partners; readings (a), (b), (c); unpaired rows; missing seeds; left-out rows; the held-out section; the turn rows; the CLI |

## Next Steps
- [ ] The user decides the offer rule (`off`, `hand`, `hand_and_place`) and the family (Stage 1,
      Stage 1b) from "For the two decisions"; nothing is chosen.
- [ ] Commit when asked: `git add -f` for this report, the archived plan and the two new source
      files under ignored paths if any; never the five foreign files, `.aris/` or `.claude/skills/`;
      no attribution trailer.
- [ ] Optional, if a lock is carried forward: a retraining with it (one argument in
      `handover_env.py`), then Gazebo; and Task 6's options for the bringup retries.

## Not committed
Everything after `6867aed`: the code, the tests, the docs' later changes and this report. No
weights, logs or result CSVs are committed; nothing was written under `stage0_5/`, `stage1/`,
`stage1b/` or `stage2/`.
