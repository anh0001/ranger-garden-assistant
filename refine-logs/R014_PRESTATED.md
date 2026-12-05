# R014: the rules of Stage 4's development on set D, pre-stated

Written 2026-12-05, before any run on D (the test incident below played episode 0 of D four
times, unread). Its checksum is in `R014_PRESTATED.sha256`; both are committed with the code they
name before the first run on D. Everything in the kinematic simulator [kin] unless marked.

## Whose choices these are

- **The user's delegation, verbatim:** `/bmad-core-tools:bmad-party-mode` "non-interactive
  and mode agent-team. Guide and succesffully implement the plan idea till done. Provide the
  best decision." Read as: the choices written down *before* the data they govern are made
  here (open items 1, 2, 3, 7, 8 of `EXPERIMENT_PLAN.md`; the questions of plan item 38;
  R014's content and what R021 and R026 will hold). Anything decided *after* a result goes
  back to the user and stops the run: a deviation, a re-run, a changed criterion, a rescue.
  A gate that says "stop" is a finished task.
- The choices below were made after a round-table of four personas and an outside review;
  they are the author's under that delegation, not the user's words, and are named as such
  wherever they are reported.
- **The user's own decisions they rest on:** "ok saya pilih C+D" (the amendment of
  2026-12-05: Claim 1 [kin] for P0 and P-A only; P-M and P-AM run on D to select only,
  bracketed; monitor and withdrawal claims from Gazebo); "boleh mundur" (2026-12-03); the
  seeds of D, C, C_turn (2026-12-03); "Opsi A" (2026-12-03).

## What stands above this note

- **G0 failed** (2026-12-03, commit d5adc1b, both routes). **G0b failed**; the numbers of
  its episode 4 are the deviation **D1**'s, and every claim resting on them names D1. No D2.
- **R011 failed** (15 of 16 criteria). **R011b was not passed** (11 of 12 cells). No refit, no
  third check of the withdrawal model, no re-run of a check episode.
- **Claim 1 [kin] is claimed for P0 and P-A only.** Every P-M and P-AM number on D selects a
  candidate for Gazebo and is never a claim. The limit that goes with Claim 1: the park
  pose model's error against Gazebo (model nearer the person by up to 0.069 m, farther by up
  to 0.010 m at the park pose); between a middle request and the park pose the kinematic
  clearance is not measured against Gazebo (0.044 m in the model's favour was seen at a
  middle request, plan item 37).

## What was seen before this note

1. **The 36 Gazebo withdrawals** (G0b's 11 records, D1's episode 4, the repetition's 12, the
   12 `calib` cells of R011b): development data since plan item 37. The bracket below and
   `dc_G0_max` are read from them.
2. **G0's own clearance losses** (`stage4_g0/*/judgement.txt`, `episodes.withdrawal.jsonl`):
   `dc_G0_max` 0.0175 m (`retarget_while_tracking`) and 0.0195 m (`pause_retarget_resume`),
   and where they happened (below, under `dc_G0_max`).
3. **A dry run of the whole grid on set B** (episodes 0 to 39 only; set B is used material),
   to prove the tools end to end: 299 runs, the tables and a selection record written.
   - Seen: the outcome mix per run, and the tables tool's output on these 40 episodes. Its
     "selection" there (`stage1` P-A at 0; P-AM at 0.07) is not evidence and is not used.
   - The rules' P0 and P-A rows have the outcomes of their rows as they are. For the
     policies, P0 and P-A change them; that is the hand-mode protocol, which changes a
     policy's decisions.
   - 105 of the 234 P-M and P-AM runs end no episode `commit_aborted`, the others 1 to 5.
   - It found one bug in the tables tool: a rule's run.json has an empty label, so rules 2
     to 4 shared one key. Fixed and tested.
   - No rule of this note was changed after it.
   Before it, one run of 100 set B episodes (`stage1_seed0`, P-AM, `m_park` 0.03, the
   placeholder timing) was played to time the grid; its outcome mix was printed.
   After it, a check that `m_park` reaches admission: rule version 2 under P-A at 0 and at
   0.07 on all 1000 episodes of set B. 76 rows differ (standoff, approach time, clearance,
   delivery time); no outcome differs.
4. **A check of the metric code** on Stage 1b's set B rows on disk (contract off): the Stage 4
   code gives Stage 1b's published values exactly. Rule 2: 1 `stopped`, 1 violation episode,
   472 of 544 feasible. Paired primary against rule 2: `stage1` −6.10, −7.05, −5.70, −6.66,
   −6.97 s (mean −6.50); `stage1b` −9.33, −9.38, −8.33, −9.24, −9.19 s. Success differences,
   `stopped` (all 0) and violation episodes (`stage1` 0, 1, 1, 1, 1; `stage1b` 5, 6, 6, 3,
   8) are equal too.
5. **The test incident (the author's error, disclosed).** On 2026-12-05 the unit test
   `test_the_monitor_on_a_turn_set_needs_a_withdrawal_file` was run in its RED step, before
   the refusal it tests existed. Each run played episode 0 of D, C and C_turn under rule
   version 2 with P-M and with P-AM at `m_park` 0.03 and the placeholder withdrawal timing.
   That was 6 plays per run, and the test ran twice: 12 plays in all, 2 of each (set,
   mechanism).
   - What was seen: only the lines "1 episodes in 1.0 to 1.7 s -> <path>" of four plays
     (wall time). The output was filtered, so no outcome line was printed.
   - The rows were in pytest's temporary directories and were deleted unread.
   - Nothing of them is used.
   - Since then every test that reaches a turn set replaces the playing functions with a
     refusal (`never_play`), and the grid tool's tests replace the batch tool's main.
   - **Consequence:** D is opened for development as planned, since nothing of its outcomes
     was seen. Whether the opening of C and C_turn is still "once" is the user's to say: it
     was the user's rule, and those sets were played before the freeze. It is asked after
     R021 and before R022 (below).

## The grid on D (R015 to R018)

- **Command:** `python3 src/ranger_sim/tools/run_handover_stage4_grid.py --set D --root
  ~/.ros/handover_results/stage4/D --jobs 48`.
- **Runs:** 13 deciders × 23 contracts = 299 runs of 500 episodes. Each run is
  `run_handover_sim_batch.py` with one directory `<decider>/<contract>`.
  - Its run.json names the set, the decider, the label, the contract, the weights' sha256
    and, for the monitor, the withdrawal file with its sha256 and values.
  - A crashed run (rows without run.json) is deleted and re-run whole. A finished run is
    never re-run.
- **Deciders:**
  - Rule versions 2 to 4: R015 as they are, R016 under the contracts.
  - The frozen weights `~/.ros/handover_results/{stage1,stage1b}/train/seed{0..4}/policy.npz`
    (R017 `stage1`, R018 `stage1b`), labelled `<family>_seed<k>`.
- **Contracts per decider:**
  - as it is (`off`);
  - P0 at `m_park` 0;
  - P-A at 0, 0.03, 0.07;
  - P-M and P-AM at 0, 0.03, 0.07 under each of the bracket's three timings.
- **Not on D:**
  - `stage3_lockplace`: not a candidate (open item 1), and a lock with a contract is
    refused.
  - `stage4_contract`: conditional, R019.
- **The tracker's sizes** (27 and 50 runs, plan item 38) assumed one timing. The bracket
  triples the monitor runs: 69 runs for the rules, 115 per family.

## The bracket of the withdrawal's timing (P-M and P-AM only)

| file (`src/ranger_sim/config/handover_withdrawal_bracket/`) | values | sha256 |
|---|---|---|
| `nominal.json` | `handover_withdrawal_fit.json`'s values, unchanged | `563cbdbed82a58056226c0341ea117a8325092bebc6afd155c5b39dbe5a2a658` |
| `slow.json` | `advance_rate_mps` 0.154, `base_back_dwell_sec` 2.80, the rest nominal | `731da1455cb2cfb863abc92fdc0abed10f69831cc3088510ac90ae01e88cf36a` |
| `fast.json` | `advance_rate_mps` 0.094, `carry_sec` 0.835 (nominal 2.085 − 1.25), the rest nominal | `73e9caeebdc316a906667324caa0ee1b9416835b8be245287fd9efaaae71144d` |

- **The ends:**
  - **Advance.** The advance rates are the largest and smallest early advances measured in
    Gazebo: 0.154 m and 0.094 m in the first second, against the model's 0.108.
  - **The slow end's extra time** is put where Gazebo's was: in BASE_BACK. G0b's late cell
    of episode 8 took 6.79 and 6.84 s against the model's 4.00 s.
    - It is a stand at the start of BASE_BACK (`WithdrawalTiming.base_back_dwell_sec`, off by
      default), with BASE_BACK's budget and deadline extended by as much.
    - It could not go into CARRY: CARRY has a 5 s budget, and adding about 2.8 s to its
      2.085 s plus up to 0.90 s per unit of reach exceeds it. A first attempt of that kind
      left the kinematic withdrawal unfinished.
  - **The fast end's shorter time** is taken from CARRY. Gazebo's BASE_BACK was 0.00 s where
    the model's was 1.20 s (`calib` cell 7), and BASE_BACK's travel cannot be shortened
    without changing its speed.
- **The rule (stated before its last run):** the offsets are the smallest multiples of 0.05 s
  that cover every one of the 36 runs in request-to-`returned` duration.
  - Measured need with the two advance rates alone: slow +2.764 s, fast 1.238 s, giving
    2.80 and 1.25 s.
  - **Coverage:** 36 of 36. The tightest are the repetition's G0b episode 8 (14.06 s against
    the slow end's 14.10 s) and `calib` cell 7 (6.51 s against the fast end's 6.50 s).
- **Code:**
  - The dwell is a change to `scripts/handover_contract_episode.py` only;
    `handover_commitment.py` (shared with Gazebo) is unchanged.
  - Tested: the dwell lengthens BASE_BACK by itself within a tick and the withdrawal still
    returns.
  - Tested: P0 and P-A rows do not depend on the timing file at all.
- **What the bracket is not.** It was chosen knowing the 36 runs. It brackets duration, not
  clearance, and it is not a check or an error bound.

## The family pass rule, eligibility and selection (open item 8; plan item 38's questions)

- **Family pass rule** (`FINAL_PROPOSAL.md` step 4, unchanged; `tools/handover_stage4_tables.py`).
  - Scope: for a family under one contract (and, for the monitor, one timing).
  - Each criterion must hold for the mean over the five seeds and for at least four of the
    five:
    - `stopped` episodes at most rule version 2's as it is;
    - violation episodes (any violation column above 0) at most rule version 2's as it is;
    - the paired primary (`delivery_outside_70_sec`, hand-extends feasible episodes both
      deliver) at most −2.0 s against rule version 2 as it is;
    - the same against rule version 2 under the same contract and timing;
    - success on feasible at most 0.10 below rule version 2's as it is.
  - Counts are over all 500 episodes.
  - A seed without the run, or without a value, fails that criterion.
  - A seed whose episode count differs from its references' fails every criterion.
- **`dc_G0_max` = 0.009 m**: the largest clearance lost over the 36 Gazebo withdrawals of the
  driver as it stands after plan item 31.
  - G0 and G0b both failed, and episode 4's value is D1's.
  - G0's losses were located before choosing, over request to `returned`. On the kept
    route both losses that exceed 0.010 m fall inside HAND_BACK, the leg whose slide target
    plan item 31 changed (`hand_back_lead`):
    - episode 1 lost 0.0175 m, at 4.68 s after the request;
    - episode 7 lost 0.0117 m, at 4.45 s after the request.
    Both started from a pause (MPC PAUSED at the request).
  - G0b's runs of the same two cells lost less, also in HAND_BACK: 0.0011 and 0.0033 m.
    They have the same conditions (facing 0 left with the turn; facing 60 right) and also
    started from a pause.
  - That the change caused the difference is not established: there is one run per cell
    on each side.
  - G0's 0.0195 m is from the struck route.
  - Under G0's numbers (0.0117 m or more) only 0.07 m would be eligible for the monitor. The
    tables report the monitor candidate under G0's 0.0195 m beside the binding one (it
    selects nothing), and the choice is on the list for the user.
- **Margin eligibility:** `m_park >= dc_G0_max + 0.02` for P-M and P-AM.
  - 0 is ineligible.
  - 0.03 is eligible by 1 mm, on a sample maximum of 36.
  - 0.07 is eligible.
  - P0 and P-A have all three. Ineligible margins are run and reported.
- **The method (Claim 1's) is P-A only:**
  - It is the family's smallest `m_park` at which P-A passes.
  - Between families: the higher mean success on feasible, then the more negative paired
    primary against rule version 2. On a full tie, `stage1` (trained first).
  - **P0 is never the method.** If P0 passes, Block 2's pre-stated reading is reported: "the
    hand-mode protocol was sufficient there and the contract is not shown to be needed".
  - The smaller-mechanism rule has nothing to compare with one selectable mechanism and is
    not applied. P-M and P-AM are reported.
- **The monitor candidate** (for Gazebo, never a claim), if a method was selected:
  - P-AM, the method's family, the weights of seed 0.
  - It takes the smallest eligible `m_park` not below the method's at which the family passes
    under all three timings.
  - Passing under some timings only is a split: not selectable, and there is no fallback to
    P-M.
- **Branches:**
  - **No family passes under P-A:** the plan's retrain branch (R019), whatever the monitor
    did. A passing P-M or P-AM is reported, not used. This note does not pre-state the
    retraining, so reaching the branch **stops the run and goes to the user** with the
    tables.
    - The training environment has no contract yet (checked on 2026-12-05).
    - How admission enters training, whether training uses the exogenous turn law, and
      which margin it trains at would otherwise be decided after seeing D.
  - **No P-A passes in a retrained family either (R020):** the work stops before C and
    C_turn, and that is the result.

## The reading of every printed column

| column | reading |
|---|---|
| `stopped`, violation episodes, success on feasible, both paired primaries | the family pass rule |
| deliveries over all episodes | reported; moves nothing |
| paired delivery outcomes ("only mine / only rule2", feasible and hand-extends feasible; "(q)") | reported. "(q)", "only the rule" above "only the policy" by more than 0.05, changes how a primary is worded wherever it is reported ("a difference on a cohort the decider narrowed"); it moves no selection |
| withdrawals per episode; withdrawals in episodes without a turn | reported, the noise check; neither conditions the monitor candidate |
| violation episodes among the turning episodes | reported |
| the policies as they are (`off`) and rules 3 and 4 | reported; the reference is rule version 2 |
| the monitor candidate under G0's 0.0195 m | reported; selects nothing |

## R011a: the traced rows (R012) and the five specs (R013), open item 1

- **R012.** First reproduce, then replay under the contracts.
  - **Weights and rows.** `stage3_lockplace`'s weights replay the 13 (seed, episode) rows of
    Stage 3's set B:
    - (1, 89), (4, 89);
    - (1, 240), (3, 240), (4, 240);
    - (1, 286), (4, 286), (2, 286);
    - (0, 562), (3, 562), (2, 562);
    - (2, 612), (3, 612).
  - **The reproduction, first:** contract off, `--offer-lock hand_and_place`, label
    `stage3_lockplace_seed<k>`. Every column Stage 3's row has must equal it in
    `stage3/sim/stage3_lockplace_seed<k>_B/episodes.csv`. If one row differs, R012 stops
    there and is reported.
  - **The replay:** the 22 contracts (P0; P-A × 3 margins; P-M and P-AM × 3 margins × 3
    timings), lock off (the contract replaces it), label
    `stage3_lockplace_weights_seed<k>`.
  - **Read, per row and contract:**
    - the outcome;
    - violation episode yes or no;
    - violating ticks (`viol_stop_distance_sec` / 0.05 s);
    - withdrawals.
  - **The two kinds are counted apart:**
    - the 7 rows where the person turns during the reach: 89 in seeds 1 and 4, 240 in seeds
      1, 3 and 4, and 286 in seeds 1 and 4;
    - the 6 rows of a standoff chosen before a turn in transit: 286 in seed 2, 562 in seeds
      0, 2 and 3, and 612 in seeds 2 and 3.
  - **The hypothesis** (`EXPERIMENT_PLAN.md` Block 2) is that admission answers the 6 and
    the monitor the 7; the rows "need not split that way". No gate and no selection; it is
    the appendix table of the 13 rows.
- **R013:** rules 2 to 4, `stage1` and `stage1b` × 5 seeds, on set B's episodes 89, 240, 286,
  562 and 612, under the 23 contracts. Command: the grid tool with `--set B --only 89 240
  286 562 612`. Development only, read as R012.

## Decided now for R021 (C, C_turn and the held-out sets); frozen there

- **What C and C_turn are opened for (once):**
  - Claim 1 for the P-A method;
  - A1: rules 2 to 4 under P-A at the method's margin;
  - A3: P0 against P-A;
  - the held-out sets.
  - P-M and P-AM are not played on C or C_turn.
  - Per set: rule version 2 as it is; rules 2 to 4 under the method's contract; the
    selected family × 5 seeds under P0 and P-A at the method's margin. That is 14 runs.
- **A1's comparison:** the paired primary against rules 3 and 4 under the method's contract.
  It is added to the tables tool before R021's checksum.
- **Held-out reaction delays (open item 2):**
  - Three bands applied to C's specs: [0.0, 0.4], [4.5, 6.5] and [6.0, 8.0] s.
    - These sets are built before R021, and none is played before the freeze.
    - They are C's persons, so they are refused without `--open-confirmation` (in
      `CONFIRMATION_SETS`), as is the timing-law set below.
    - Their tests use `never_play`.
  - **Open item 7:** "robust" on each of the three bands is a condition of Claim 1, which is
    stricter than a reported limit. "Robust" is Stage 2's reading (`analyze_handover_results.py
    --stage2`, `handover_stage1_tables.py`'s verdict on that set alone). Stage 1b's three
    rules, against rule version 2 as it is:
    - the paired primary at most −2.0 s;
    - success on feasible at most 0.10 below;
    - `stopped` episodes not above rule version 2's.
    Each must hold for the mean over the seeds and for all seeds but at most one. Here the
    seeds are the method under P-A at its margin.
- **The held-out timing law (open item 3):**
  - C's 1000 specs with the old trigger: 1.0 s after the robot first stood still nearby.
  - The family pass rule's quantities are reported, not a condition. That law is
    in-distribution for frozen weights (open item 6).
  - If `stage4_contract` is selected, a fail there is reported as "the policy used the
    timing law".
- **The six Gazebo turn times (for R026):** the quantile midpoints of U(0, 40) s: 3.3, 10.0,
  16.7, 23.3, 30.0 and 36.7 s after the scripted end of AWAY. Reach-triggered turn times
  are the user's to decide.
- **"Opsi A"** (a withdrawal that starts inside the margin band) is now shown nowhere. It is
  a stated limit wherever withdrawals are reported.

## Back to the user (not decided here)

Asked after R021 and before R022:

1. Whether C and C_turn may still be opened once, given the test incident.
2. M7:
   - its size (the method beside a monitor candidate: about 290 episodes and 5 deciders)
     and Gazebo hours;
   - the C2 and Block 4 wording for the monitor;
   - the reach-triggered turn times;
   - whether a monitor-only M7 follows a Claim 1 fail.
3. Whether G0's own numbers (0.0117 to 0.0195 m, only 0.07 eligible) should bind instead of
   0.009 m.

Also stopping the run, and going to the user at once:
- the retrain branch;
- any judgement call on D outside this note;
- a reproduction in R012 that differs.
