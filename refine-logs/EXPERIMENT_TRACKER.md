# Experiment Tracker

Plan: `refine-logs/EXPERIMENT_PLAN.md`. Results root (proposed): `~/.ros/handover_results/stage4/`.
[kin] kinematic simulator, [gz] Gazebo Fortress. Status: TODO / RUNNING / DONE / BLOCKED / SKIPPED.
Rows marked *once* are never rerun for their numbers.

| Run ID | Milestone | Purpose | System / Variant | Split | Metrics | Priority | Status | Notes |
|--------|-----------|---------|------------------|-------|---------|----------|--------|-------|
| R001 | M0 | build | `handover_commitment.py`: record, `valid`, admission mask, continuation state machine, withdrawal legs | unit tests | tests pass | MUST | DONE | shared by both simulators' deciders; 2026-12-02: 47 unit tests; the Gazebo side (withdrawal legs' driver) is R005a; 2026-12-03: `recoverable` amended (no m_park at the base; the user's decision) |
| R002 | M0 | build | exogenous turn; generators for D, C, C_turn | unit tests | same turn for every decider | MUST | DONE | seeds to be fixed (open item 3); no decider runs on C or C_turn; 2026-12-02: seeds proposed (plan item 10), to be confirmed in the pre-stated record; specs built, none played; 2026-12-03: seeds approved by the user (D 20261206, C 20261204, C_turn 20261205), pinned in a unit test |
| R003 | M0 | build | paired delivery outcomes metric; withdrawal, abort, refresh counts | unit tests | tests pass | MUST | PARTIAL | two fixed denominators; 2026-12-02: the three counts are row columns; the paired-outcome metric is not built |
| R004 | M0 | sanity | contract off: rule 2 and one policy seed | set B [kin] | rows identical to disk | MUST | DONE | [plan] identity check; 2026-12-02: rule2 and stage1b_seed0, 1000 rows each, identical on the 50 earlier columns |
| R005 | M0 | build | G0 logging: `c_request`, `c_min`, hand-back latency, scale reaching the MPC | one dry Gazebo episode | columns present | MUST | DONE | 2026-12-03: `handover_withdrawal_log.py`, written by the recorder to `episodes.withdrawal.jsonl` (events, samples, measures per request); the CSV keeps 56 columns; the requested scale and the scale sent to the MPC are in every sample since the second dry episode (plan item 26) |
| R005a | M0 | build | Gazebo scripted-withdrawal driver: trigger early / middle / late, start from a governor pause, `cancel_withdrawal` per leg | one dry Gazebo episode | withdrawal starts on request | MUST | DONE | gates M1; 2026-12-03: `handover_withdrawal.py`, 31 unit tests; dry episode = baseline condition 12 (`~/.ros/handover_results/stage4_dry`), withdrawn in 10.9 s; condition 12 is not to be a G0 condition, its data not in the calibration; in Gazebo only `off` and `P-M`, no refresh after RETURNED (plan items 25, 27) |
| R005b | M0 | build | parametrised kinematic withdrawal + fit-and-check tool | unit tests | tests pass | MUST | TODO | gates M2 |
| R005c | M0 | build | mechanism (P0, P-A, P-M, P-AM), `m_park` and set (D, C, C_turn, held-out) options on `run_handover_sim_batch.py` and `run_handover_batch.py`; recorded in `run.json` | unit tests | tests pass | MUST | PARTIAL | gates M4, M7; 2026-12-02: done on run_handover_sim_batch.py (D, C, C_turn; C sets need --open-confirmation); 2026-12-03: `--mechanism` (off, P-M), `--m-park`, `--mpc-integration`, `--poll-script` on run_handover_batch.py; the held-out set and P0 / P-A / P-AM in Gazebo not yet |
| R005d | M0 | build | tables tool: family pass rule, margin eligibility, smaller-mechanism rule, paired outcomes | unit tests on synthetic rows | tests pass | MUST | TODO | gates M4 |
| R006 | M1 | pre-state | G0 acceptance and interruption checks; which 8 episodes are fitted and which 4 checked; which two start from a pause; written and checksummed | none | checksum | MUST | DONE | 2026-12-03: `refine-logs/G0_PRESTATED.md` + `.sha256`, approved by the user with two kinds of failure (hard: the method stops; latency-only: reported as failed, the user decides, no R008 on its own); the set `g0` of run_handover_batch.py holds the 16 episodes; before R007; open item 9; the `d_stop` + 0.02 m criterion stays as written: a withdrawal that starts inside the margin band is a kinematic claim only (the user, 2026-12-03, plan item 22) |
| R007 | M1 | gate G0 | scripted withdrawal, route "retarget while tracking" | 12 episodes [gz]: early / middle / late × conditions 32, 33, two static; two from a governor pause | latency ≤ 1.0 s; complete ≤ 15 s; clearance ≥ `d_stop` + 0.02 m and ≤ 0.05 m under the request's; no hard-layer stop; hard-limit columns 0; scale never above the hard layer's | MUST | TODO | about 50 min |
| R008 | M1 | gate G0 | same, route "pause, retarget, resume" | same 12 [gz] | same | MUST | TODO | only if R007 fails |
| R009 | M1 | gate G0 | interruption: cancel in HAND_BACK; cancel in BASE_BACK; cancel requested in CARRY; recovery from ABORT_WAIT at the carry pose | 4 episodes [gz] | stop within 0.5 s (two); CARRY duration and clearance; resumes at BASE_BACK | MUST | TODO | all four must hold |
| R010 | M1 | decision | G0 verdict, `mpc_integration`, `dc_G0_max` | none | pass / fail | MUST | TODO | fail: stop, user decision 6 |
| R010a | M2 | pre-state | calibration tolerances and the 8 / 4 split, as fixed in R006 | none | checksum | MUST | TODO | before R011 |
| R011 | M2 | calibration | kinematic withdrawal fitted on 8 G0 episodes, checked on 4 | G0 episodes | completion 4 of 4; latency ± 0.25 s; duration ± max(20 %, 1.0 s); clearance ± 0.03 m | MUST | TODO | fail: no [kin] claim until corrected |
| R011a | M3 | pre-state | what is read from the traced rows | none | checksum | MUST | TODO | before R012 |
| R012 | M3 | development | `stage3_lockplace` weights under P-A, P-M, P-AM × `m_park` 0, 0.03, 0.07 | the 13 traced rows [kin] | violating ticks, outcome per row | MUST | BLOCKED | open item 1 (which weights) |
| R013 | M3 | development | candidate families, same five episode specs | episodes 89, 240, 286, 562, 612 [kin] | same | NICE | BLOCKED | open item 1 |
| R014 | M4 | pre-state | family pass rule, margin eligibility with `dc_G0_max`, margin rule, tie-break, smaller-mechanism rule, the case "P0 passes" | none | checksum | MUST | TODO | before any run on D; open item 8 |
| R015 | M4 | baseline | rule versions 2 to 4 as they are | D [kin] | `stopped`, violations, primary, success on feasible, deliveries | MUST | TODO | rule 2 is the locked reference |
| R016 | M4 | baseline | rule versions 2 to 4 under P-A, P-M, P-AM × `m_park` 0, 0.03, 0.07 | D [kin] | same | MUST | TODO | 27 runs |
| R017 | M4 | development | `stage1` seeds 0 to 4: P0; P-A, P-M, P-AM × three margins | D [kin] | family pass rule; withdrawals in no-turn episodes | MUST | TODO | 50 runs; frozen weights |
| R018 | M4 | development | `stage1b` seeds 0 to 4: same grid | D [kin] | same | MUST | TODO | 50 runs; frozen weights |
| R019 | M4 | conditional | train `stage4_contract`, seeds 0 to 4, 300000 steps, Stage 1b's recipe, contract in the environment | training distribution | validation curve | MUST if R017 and R018 both fail | TODO | about 80 min CPU |
| R020 | M4 | conditional | `stage4_contract` seeds 0 to 4, same grid | D [kin] | family pass rule | MUST if R019 ran | TODO | nothing passes: stop before C |
| R021 | M5 | freeze | `selected_method` record + constants + metric code + readings, including the held-out sets' readings and whether they condition C1 | none | sha256 | MUST | TODO | before R022; open items 2, 6, 7 |
| R022 | M6 | confirmation, *once* | rule 2 as it is; rules 2 to 4 under the mechanism; selected weights × 5 seeds × P0, P-A, P-M, P-AM | C [kin], 1000 | family pass rule; paired delivery outcomes | MUST | TODO | 24 runs |
| R023 | M6 | confirmation, *once* | same | C_turn [kin], 1000 | same | MUST | TODO | 24 runs |
| R024 | M6 | robustness, *once* | `selected_method` × 5 seeds; rule 2 as it is | held-out reaction delays [0.0, 0.4], [4.5, 6.5], [6.0, 8.0] s [kin] | Stage 2's held-out reading | MUST | BLOCKED | open item 2 (which base set) |
| R025 | M6 | robustness, *once* | same | held-out timing law [kin] | family pass rule's quantities | MUST | TODO | size: open item 3 |
| R026 | M7 | pre-state | transfer criteria, six turn times, [kin] values for the same conditions and seed 0 | none | checksum | MUST | TODO | before R027 |
| R027 | M7 | transfer | rule 2 as it is | 34 conditions × 1 + 8 turn conditions × 3 [gz] | hard-limit columns, `stopped`, violations, success, primary | MUST | TODO | 58 episodes, about 4 h |
| R028 | M7 | transfer | rule 2 under the mechanism and margin | same [gz] | same + withdrawals | MUST | TODO | 58 episodes |
| R029 | M7 | transfer | `selected_method`, seed 0 | same [gz] | same + withdrawals, smallest clearance in a withdrawal | MUST | TODO | 58 episodes |
| R030 | M7 | analysis | two transfer statements; monitor exercised; [kin] against [gz] per condition group | R027 to R029 | pre-stated readings | MUST | TODO | |
| R031 | M8 | polish | figures: one traced row before and under the contract; a Gazebo withdrawal | existing rows and bags | none | NICE | TODO | |
| R032 | M8 | polish | verify the reviewer's citations | literature | none | MUST before paper text | TODO | not an experiment |
