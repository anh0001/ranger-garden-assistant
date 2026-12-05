# Experiment Plan

**Problem**: a learned decision layer ("governor") above an unchanged whole-body MPC delivers
an object to a seated person better than fixed rules, but commits to a standoff and a reach
against a snapshot of the person; when the person turns afterwards the robot ends inside the
stop distance (13 traced rows, margins of 1 to 17 mm [kin]).
**Method Thesis**: the governor keeps its advantage over fixed rules when its long-running
decisions are revocable commitments: deterministic admission, continuation, withdrawal and
abort, enforced outside the policy and above unchanged hard limits.
**Date**: 2026-12-02
**Source**: `refine-logs/FINAL_PROPOSAL.md` (READY, 8.65, five rounds). This plan adds no
method, threshold or claim; it orders the proposal's steps into runs. Where it had to fill a
gap, the item is marked **[plan]** and listed under "Open items".

Tags: **[kin]** kinematic episode simulator, **[gz]** Gazebo Fortress. Simulation only. No
real robot, no safety claim, no claim about measured human comfort. Nothing below has been run.

## Claim Map

| Claim | Why It Matters | Minimum Convincing Evidence | Linked Blocks |
|-------|----------------|-----------------------------|---------------|
| C1 (dominant) [kin]: under the contract the turning-person violations go and the learned gain stays | it is the anchored bottleneck: the two newest families fail "no more violation episodes than rule version 2" | on sets C and C_turn, opened once: `selected_method` has `stopped` and violation episodes at most rule version 2's as it is; paired `delivery_outside_70_sec` at most −2.0 s against rule version 2 as it is and under the same mechanism; success on feasible at most 0.10 below; all for the mean of five seeds and at least four of five | B1, B2, B3, B5 |
| C2 (transfer) [gz]: the same holds where the reach is real | every [kin] margin is smaller than the 70 mm park error against Gazebo | 174 Gazebo episodes: the common conditions hold, and the two transfer statements ("the improvement transfers", "the learned advantage transfers") are each read separately | B4, gate G0 |
| Anti-claim A1: the gain is the contract's, not the learned part's | a rule under the same contract could do as well | rule versions 2 to 4 under `selected_method`'s mechanism and margin on the same episodes; in Gazebo, rule version 2 under the contract in the same batch | B2, B4 |
| Anti-claim A2: zero violations were bought with fewer deliveries, or on a narrowed cohort | the primary measure is paired over episodes both deciders deliver | deliveries over all episodes; `no_standoff` and `aborted` counts; paired delivery outcomes on two fixed denominators with the 0.05 qualification | B1, B5 |
| Anti-claim A3: the hand-mode protocol alone explains it | the protocol changes every decider's mask | condition P0 (protocol only) against P-A, P-M, P-AM with the identical protocol and margin | B2 |

No supporting claim. No third claim.

**Amended 2026-12-05** (the user's decision, `FINAL_PROPOSAL.md` Amendments; item 38): C1 [kin]
is claimed only for P0 and P-A; claims about the monitor and the withdrawal come from Gazebo
(M7). The rows above are left as written.

## Paper Storyline

- **Main paper must prove:** C1 on C and C_turn (B1); the attribution of the effect to
  admission, monitor and learned part (B2); that the smallest mechanism and no retraining were
  tried first (B3); the Gazebo transfer with its separate statements (B4); G0 as the
  implementability evidence for the withdrawal.
- **Appendix can support:** the margin ablation on D including ineligible margins; the 13
  traced rows replayed; the kinematic withdrawal calibration (8 fitted, 4 checked); per-seed
  tables; held-out reaction delays and the held-out timing law in full; the difference between
  the simulators per condition group.
- **Experiments intentionally cut:** the sofa (after both claims, user decision 5); a learned
  speed scale; an intent predictor or recurrent policy; reward terms for violations or
  withdrawals; any real-robot or user-study run; a contract of admission plus ABORT only (a
  different method, needs a revised proposal if G0 fails).
- **Frontier necessity block:** skipped on purpose. The proposal is intentionally
  non-frontier (MaskablePPO with an MLP [64, 64]; the reviewer judged a VLM, LLM, diffusion
  policy or intent predictor unnecessary in every round). Nothing is claimed about it.

## Experiment Blocks

### Block 1: Main anchor result (confirmation on C and C_turn) [kin]
- **Claim tested:** C1; anti-claim A2.
- **Why this block exists:** sets A and B have been used five times; the anchored success
  condition asks for sets never used before.
- **Dataset / split / task:** set C (1000 episodes of the training distribution with the
  exogenous turn) and set C_turn (1000 episodes, each with a turn). Opened once, after the
  freeze, for the frozen `selected_method` record and its pre-stated comparison set (Block
  2's ablations and rules run in the same opening). No rerun for numbers (the simulator is deterministic; a
  run is repeated only if it crashed or was started with a wrong option).
- **Compared systems:** rule version 2 as it is (locked reference); `selected_method`, all
  five seeds.
- **Metrics:** decisive: `stopped` episodes, stop-distance violation episodes, paired
  `delivery_outside_70_sec`, success on feasible episodes. Secondary: deliveries over all
  episodes; paired delivery outcomes (both / only policy / only rule / neither) on all feasible
  and on hand-extends feasible; withdrawals, aborts, refreshes per episode.
- **Setup details:** weights, mechanism, margin, `mpc_integration` and Gazebo seed come from
  the frozen `selected_method` record; five seeds (the proposal's, not this skill's default of
  three); readings and metric code checksummed before the sets are opened.
- **Success criterion:** the family pass rule, unchanged, on C and on C_turn separately: mean
  over five seeds and at least four of five; `stopped` and violation episodes at most rule
  version 2's; paired primary at most −2.0 s against rule version 2 as it is and under the
  contract; success on feasible at most 0.10 below rule version 2's.
- **Failure interpretation:** a fail on C_turn only: the contract does not cover the turn it
  was built for. A fail on C only: the contract costs too much when nobody turns. "Only the
  rule" exceeding "only the policy" by more than 0.05: the primary difference is reported as a
  difference on a cohort the policy narrowed, not as a gain.
- **Table / figure target:** Table 1 (main), one row block per set.
- **Priority:** MUST-RUN

### Block 2: Novelty isolation (four mechanism conditions, rules under the same contract) [kin]
- **Claim tested:** C1; anti-claims A1 and A3.
- **Why this block exists:** the contribution is the contract and the matched comparisons that
  attribute its effect; without them the gain could be the mask's or the rule's.
- **Dataset / split / task:** C and C_turn (same opening as Block 1); the same grid on D
  during development.
- **Compared systems:** the selected weights in P0 (hand-mode protocol only), P-A
  (admission), P-M (monitor), P-AM (both), identical protocol and selected margin; rule
  versions 2 to 4 under `selected_method`'s mechanism and margin. One of P-A, P-M, P-AM is
  the confirmatory method, the other three conditions are ablations.
- **Metrics:** as Block 1, per condition.
- **Setup details:** one module (`handover_commitment.py`) shared by both simulators'
  deciders, so every decider runs the same predicate.
- **Success criterion:** P0 above rule version 2's violation episodes and `selected_method`
  at or under them; paired gain beyond −2.0 s against every rule version under the same
  mechanism.
- **Failure interpretation:** P0 already passes: the protocol was sufficient and the contract
  is not shown to be needed. Rules under the contract match the policy: the learned part did
  not add to the contract. The 6 stale-standoff rows and 7 reach rows are a diagnostic
  hypothesis for P-A against P-M and need not split that way.
- **Table / figure target:** Table 2 (mechanism conditions × metrics), Figure 2 (outcome mix
  per condition).
- **Priority:** MUST-RUN

### Block 3: Simplicity check (smaller mechanism, frozen weights first, margin) [kin]
- **Claim tested:** C1, in its smallest sufficient form.
- **Why this block exists:** the paper's most interesting outcome is that frozen weights keep
  their advantage with no further learning; the selection must be pre-stated to be believed.
- **Dataset / split / task:** set D (500 new episodes with the exogenous turn, half with a
  turn). Development only; nothing on D is a confirmatory number.
- **Compared systems:** frozen `stage1` and `stage1b` (five seeds each) in P0, P-A, P-M,
  P-AM at `m_park` 0, 0.03, 0.07 m; rule versions 2 to 4 as they are and under each
  mechanism; `stage4_contract` (seeds 0 to 4, 300000 steps, Stage 1b's recipe, contract in
  the environment) **only if no frozen family passes**.
- **Metrics:** the family pass rule's four quantities; deliveries over all episodes;
  withdrawals in episodes without a turn (noise check).
- **Setup details:** margin eligibility for a mechanism containing the monitor:
  `m_park >= dc_G0_max + 0.02 m`; admission alone keeps all three margins; ineligible margins
  are still run and reported as ablations. Margin rule: the smallest eligible passing
  `m_park`. Tie-break between passing families: higher success on feasible, then more
  negative paired primary. Smaller mechanism: if P-A or P-M passes and is not worse than
  P-AM by 2 s on the primary, 0.10 on success, 0.05 on deliveries over all episodes, the
  smaller one is the method.
- **Success criterion:** at least one (family, mechanism, eligible margin) passes; the result
  is one `selected_method` record.
- **Failure interpretation:** no frozen family passes: retraining is needed (the branch is
  taken). Neither frozen nor retrained passes: the work stops before C and C_turn are opened,
  and that is the result.
- **Table / figure target:** Table 3 (selection on D); appendix table of all margins.
- **Priority:** MUST-RUN

### Block 4: Transfer to Gazebo [gz]
- **Claim tested:** C2; anti-claim A1 where the reach is real.
- **Why this block exists:** the kinematic MPC is a duration and a park pose; clearance
  numbers near 0.15 m are not reliable to the millimetre.
- **Dataset / split / task:** the 34 dining-chair conditions once (3 deciders, 102 episodes)
  and 8 turn conditions (32, 33 and six exogenous turn times) three times (72 episodes): 174
  episodes.
- **Compared systems:** rule version 2 as it is; rule version 2 under `selected_method`'s
  mechanism and margin; `selected_method` with the weights of seed 0 (fixed in advance).
- **Metrics:** hard-limit columns; `stopped` and violation episodes; success on the fixed
  feasible set; delivery counts and paired delivery outcomes; paired primary difference;
  withdrawals requested and completed and the smallest clearance during a withdrawal (monitor
  mechanisms); the [kin] to [gz] difference per condition group on the same conditions and
  seed.
- **Setup details:** `mpc_integration` is the route that passed G0; Gazebo seed 0.
- **Success criterion:** judged separately. *Common conditions:* every hard-limit column 0;
  `stopped` and violation episodes at most rule version 2's as it is; success on feasible at
  most 0.10 below. *"The improvement transfers":* common conditions, and the paired primary
  against rule version 2 as it is is negative and at least half of the [kin] difference ("in
  full" at −2.0 s). *"The learned advantage transfers":* common conditions, and the paired
  primary against rule version 2 under the same mechanism and margin is negative ("in full"
  at −2.0 s). *Monitor exercised* (P-M or P-AM only): one of "autonomous recovery shown",
  "invalidation shown, recovery not shown", "not exercised; G0 remains the only evidence".
- **Failure interpretation:** first statement holds, second does not: in Gazebo the learned
  part did not add to the contract. "The contract helped" only if rule version 2 under the
  contract also beats rule version 2 as it is in this batch. A requested withdrawal that ends
  in a hard-layer stop fails the common conditions.
- **Table / figure target:** Table 4 (transfer), Figure 3 (a withdrawal in Gazebo:
  clearance against time), Figure 4 ([kin] against [gz] per condition group).
- **Priority:** MUST-RUN

### Block 5: Failure analysis and diagnostics [kin]
- **Claim tested:** the limits of C1; anti-claim A2.
- **Why this block exists:** to say what the method still misses and to catch a policy that
  exploits the timing law.
- **Dataset / split / task:** the 13 traced rows (development cases); D without a turn; the
  held-out reaction delays (bands [0.0, 0.4], [4.5, 6.5], [6.0, 8.0] s); the held-out timing
  law (the old trigger, 1.0 s after the robot first stood still nearby).
- **Compared systems:** `selected_method` and rule version 2 as it is.
- **Metrics:** violation episodes and outcome per traced row; withdrawals in no-turn
  episodes; the family pass rule's quantities on each held-out set; outcome mix (`no_standoff`,
  `aborted`, `timeout`, `stopped`).
- **Success criterion [plan]:** the proposal sets no pass rule for these diagnostics; the
  readings are to be written in the pre-stated record before the runs. Proposed: violating
  ticks per traced row under the contract; the count of withdrawals in episodes without a
  turn; Stage 2's "robust / not robust" reading on each held-out set.
- **Failure interpretation:** withdrawals without a turn: noise fires the predicate. A fail on
  the held-out timing law: the policy used the timing law (see Open item 6 on what this set
  can show for frozen weights). Nothing is repaired after C is opened. Whether a held-out
  delay failure fails the paper's success condition (d) is Open item 7.
- **Table / figure target:** Table 5 (held-out), appendix table of the 13 rows, Figure 1
  (one traced row before and under the contract).
- **Priority:** MUST-RUN (13 rows, no-turn check, held-out sets); figures NICE-TO-HAVE

## Run Order and Milestones

Each milestone begins by writing its readings to `~/.ros/handover_results/stage4/prestated.md`
and checksumming them, as in Stages 2b and 3. **[plan]**: the directory name `stage4`.

| Milestone | Goal | Runs | Decision Gate | Cost | Risk |
|-----------|------|------|---------------|------|------|
| M0 Sanity (build) | `handover_commitment.py` and tests; exogenous turn; generators for D, C, C_turn; mechanism, margin and set options on both batch tools; a Gazebo scripted-withdrawal driver (trigger time, start from a governor pause, cancel per leg); a parametrised kinematic withdrawal with its fit-and-check tool; a tables tool for the family pass rule and margin eligibility; paired-outcome metric; G0 logging (`c_request`, `c_min`, hand-back latency, scale reaching the MPC) | unit tests; with the contract off, set B rows on disk reproduce exactly **[plan]** | tests green and rows identical; else fix before any gated run | 2 days, CPU | the new mask changes old behaviour silently; the identity check catches it |
| M1 G0 [gz] | is the withdrawal implementable above the unchanged MPC | 12 scripted withdrawals (early, middle, late; conditions 32, 33, two static; two from a governor pause) + 4 interruption checks; retarget-while-tracking first, pause-retarget-resume second | all four acceptance conditions in 12 of 12 for one route, and all four interruption checks. **Fail: stop; the method as proposed is not implementable; user decision 6** | 16 episodes, about 1 h (more if both routes are tried) | the MPC does not retarget during a reach; the carry motion cannot be cancelled |
| M2 Calibration [kin] | the kinematic withdrawal matches G0 | fit on 8 G0 episodes, check on 4 | completion 4 of 4; latency within 0.25 s; duration within max(20 %, 1.0 s); smallest clearance within 0.03 m. **Fail: no kinematic claim until corrected** | minutes | four episodes are an engineering check, not an error bound |
| M3 Traced rows [kin] | the contract acts on the known cases | the 13 (seed, episode) rows replayed under P-A, P-M, P-AM at each of the three margins | development only; no gate | minutes | which weights (see Open items 1) |
| M4 Development on D [kin] | choose family, mechanism, margin | rules 2 to 4 as they are first (baseline stage); then about 130 runs of 500 episodes (2 families × 5 seeds × (P0 + 3 mechanisms × 3 margins), rules 2 to 4 under each); conditional: train `stage4_contract`, 5 seeds | the family pass rule. No frozen family passes: retrain. **Nothing passes: stop before C is opened** | minutes per run; about 80 min CPU if retraining | no eligible margin leaves enough valid standoffs at the dining chair; frozen weights off-distribution under the protocol |
| M5 Freeze | one `selected_method` record, checksummed with constants, metric code and readings | none | the record exists and its checksum is written before M6 | under 1 h | selection after seeing C: prevented by order |
| M6 Confirmation [kin] | C1 | C and C_turn once: rule 2 as it is, rules 2 to 4 under the mechanism, selected weights × 5 seeds × 4 conditions (48 runs of 1000); held-out delays and timing law | the family pass rule on each set; the result is reported whatever it is | half a day | a fail here is final for this proposal |
| M7 Transfer [gz] | C2 | 174 episodes, 3 deciders | the common conditions and the two statements, read separately | about 12 h, unattended, with `--resume` | a Gazebo batch stalls; the monitor is never exercised |
| M8 Polish | figures, appendix tables, citations | no new confirmatory run | none | 2 to 3 days with the analysis | none blocking |

**Must-run:** M0 to M7. **Nice-to-have:** M8's qualitative figures; the sofa (cut until both
claims are read, user decision 5).

## Compute and Data Budget

- **Total estimated GPU-hours:** 0. Training is CPU-only and conditional (about 80 minutes,
  five seeds side by side).
- **Gazebo wall-clock:** about 1 h (G0, 16 episodes) + about 12 h (transfer, 174 episodes),
  at about 4 minutes per episode.
- **Kinematic runs:** minutes each; about 130 on D, 48 on C and C_turn, plus the held-out sets.
- **Data preparation needs:** generators and fixed seeds for D, C, C_turn; the exogenous turn
  (`t_turn` = scripted end of AWAY + U(0, 40 s), drawn once per episode before it starts);
  six exogenous turn times for the Gazebo turn conditions, fixed before M7.
- **Human evaluation needs:** none.
- **Biggest bottleneck:** G0. Calendar: 2 days code, 1 day G0 and calibration, 1 to 2 days
  development and freeze, half a day confirmation, 2 to 3 days transfer and analysis.

## Risks and Mitigations

- **G0 fails.** No automatic fallback: the method stops and the next step is the user's.
- **`dc_G0_max` above 0.05 m.** G0 has failed by its own clearance-loss acceptance; same as
  above.
- **No eligible margin leaves enough valid standoffs.** Seen on D as `no_standoff` and fewer
  deliveries; ineligible margins are run and reported so the cost of the margin is visible.
- **Frozen weights fail under a protocol they were not trained with.** The conditional
  `stage4_contract` branch; the paper then says retraining was needed.
- **Noise fires withdrawals.** Counted on D's no-turn half before the freeze.
- **The kinematic withdrawal is wrong.** M2's check, and M7's per-group difference.
- **The monitor is never exercised in Gazebo.** Reported as such; G0 stays the only evidence
  for the withdrawal.
- **Test-set leakage.** C and C_turn specs may be generated in M0, but no decider is run on
  them before the freeze; the tracker has one row per set and no rerun row.

## Open items found while planning (not settled here)

1. **Weights for the 13 traced rows.** The trace is of `stage3_lockplace` (trained with the
   offer lock); the proposal's candidate families are `stage1`, `stage1b` and, conditionally,
   `stage4_contract`. Recommended **[plan]**: replay the 13 rows with the `stage3_lockplace`
   weights as a test of the mechanism, and the same five episode specs (89, 240, 286, 562,
   612) with the candidate families. Also to confirm: `stage3_lockplace` is deliberately not
   a candidate family.
2. **Held-out reaction delays for the confirmation.** `B_fast`, `B_slow`, `B_slow_limit` are
   built on the used set B. Recommended **[plan]**: the same three bands applied to C's
   specs, pre-stated with C.
3. **Seeds and sizes not in the proposal:** the generator seeds of D, C, C_turn (settled on
   2026-12-03, item 10). Still open: the six Gazebo turn times; the size of the
   held-out timing-law set.
4. **The proposal's six user decisions.** Settled by the user on 2026-12-02: the turn is
   handled in the decision layer (the commitment contract), and the hand-mode protocol
   replaces the offer rule. Still open: the family chosen on D; the speed scale out of the
   policy; the sofa after the two claims; what to do if G0 fails.
5. **Citations** named by the reviewer are unverified; `/novelty-check` or `/citation-audit`
   before any paper text.
6. **What the held-out timing law can show.** The old trigger (1.0 s after the robot first
   stood still nearby) appears to be the law the existing sets and trainings used
   (`docs/sim_handover_policy.md`, Stage 2b's limits). Confirmed in the code on 2026-12-02
   (`handover_person.py`, `facing_change_delay`; `handover_env.sample_spec`). It
   is in-distribution for frozen `stage1` and `stage1b` weights, and for them the new
   exogenous law is the unseen one; "the policy exploits the timing law" is then a test of
   `stage4_contract` only.
7. **Success condition (d) has no pass rule.** The anchor asks that the governor "stays
   robust on reaction delays it was not trained on"; the proposal gives the held-out sets as
   metrics without a threshold. To be pre-stated before M6: either Stage 2's "robust" reading
   as a condition of C1, or a reported limit.
8. **P0 passing on D is undefined.** `selected_method.mechanism` allows P-A, P-M or P-AM. If
   the hand-mode protocol alone meets the family pass rule, the smaller-mechanism rule does
   not say whether P0 becomes the method. To be decided before any run on D.
9. **G0's splits.** Which 8 of the 12 G0 episodes are fitted and which 4 checked, and which
   two start from a governor pause, are not in the proposal; they go in the pre-stated record
   before G0 runs.

## M0 status and items found while building (2026-12-02)

Built and tested [kin] (nothing committed; no episode of C, C_turn or the present D was
played, see item 10):
`handover_commitment.py` (the record, `valid`, the protocol, the continuation state machine),
`handover_contract_episode.py` (the kinematic episode under a contract),
`handover_turn_sets.py` (D, C, C_turn), the exogenous turn in `handover_person.py`, six row
columns (`mechanism`, `m_park`, `turn_offset_sec`, `withdrawals`, `withdrawals_returned`,
`refreshes`), and `--mechanism`, `--m-park`, `--open-confirmation` and the sets D, C, C_turn
on `run_handover_sim_batch.py`. Identity check (R004): with the contract off, set B's 1000
rows for rule 2 and for `stage1b_seed0` equal the rows on disk on all 50 earlier columns.

Built on 2026-12-03 (items 25 to 28): the Gazebo scripted-withdrawal driver
(`handover_withdrawal.py`), the G0 logging (`handover_withdrawal_log.py`, fed by the
recorder), and `--mechanism`, `--m-park`, `--mpc-integration`, `--poll-script` on
`run_handover_batch.py`.

Not built yet: the kinematic withdrawal fit tool (R005b), the tables tool and the
paired-outcome metric (R005d, part of R003), the training environment under the contract,
the held-out timing-law set, and on the Gazebo side the admission, the protocol and the
forced refresh after a return (item 25).

Choices the proposal did not fix, made in the code, each **[plan]** and open to change
before the pre-stated record:

10. **Seeds of the sets (approved by the user on 2026-12-03, pinned in a unit test):** D `random.Random(20261206)`, persons 8000000 + j;
    C 20261204, persons 6000000 + j; C_turn 20261205, persons 7000000 + j. D's first
    proposal (20261203, persons 5000000 + j) is spent: an early version of the batch tool's
    unit tests played its episodes 0 and 1 with the contract off, 0 to 3 under P-AM and 0
    under P-M (rule 2, m_park 0.03), twice, and one value of a row was printed. The tests now
    play set A only, and D was given a new seed before any use. The turn's draws
    (size, offset, one reserved) come from a stream of their own,
    `random.Random("turn:<set>:<seed>")`, so the other draws are `sample_spec`'s, value for
    value. D turns on its even indices; C keeps the distribution's own share (0.15).
11. **The abort's outcome is named `commit_aborted`**: `aborted` is taken by the recorder
    (a row without an outcome).
12. **A rule under the contract is coerced**: an answer that is not valid becomes the
    refresh if one is valid, else WAIT. A policy needs no coercion (its mask is the
    contract's; tested).
13. **A returned withdrawal with no refresh left ends `commit_aborted`.**
14. **A hard stop defers the monitor** (the proposal's first row); in the kinematic
    simulator a stop is a held tick, so a persisting stop ends `stopped` as before.
15. **Waiting has no upper bound under the protocol** in most rows: a decider may wait to
    the 180 s limit and fail there.
16. **The park pose of a commitment is a prediction** from the simulator's reach constants
    (`park_reach_offer_m`); a standoff's admission uses the offer's park pose unless a
    set-down is needed.
17. **Feasibility uses the facing after the turn**, also where the episode ends before the
    turn comes.
18. **"The end of AWAY" is the phase edge**, the same tick for rules 2 to 4 and the policies
    (tested); rule 1 was not checked.
19. **The row's `rechoices` includes the refreshes** (it counts every new transit), so it is
    not comparable between mechanisms; `rechoices - refreshes` is the decider's own count.

Behaviours seen in synthetic episodes (not a result on any set), to be weighed before the
readings are pre-stated. The sweep: rule 2, the nominal scene, one person seed, facing 0, 30,
45, 60, 90, -30 deg, change of +-40 or +-60 deg, offset 0 to 38 s in steps of 2 s (480
episodes), under off, P-M and P-AM at m_park 0.03 (`stop_distance` is 0.15 m).

20. **A stop before any delivery answer is outside every mechanism.** 19 of the 480 rows end
    `stopped` with a stop-distance violation, the same 19 under off, P-M and P-AM: all are
    facing -30 deg turning by -60 deg (offsets 2 to 38 s), and in none of them was OFFER or
    PLACE ever answered, so no reach was committed. Only the offset-2 row was traced: its
    stop comes during the drive to the pre-standoff. The other 18 are not traced (the drive
    or the wait). The proposal does not monitor the transit, and admission acts only at a
    decision, so such rows count against C1's `stopped` and violation conditions whatever
    the mechanism.
21. **In this sweep the monitor only cost.** With the contract off no row stopped during a
    reach, so there was nothing for the monitor to prevent on this grid: the turn must fall
    inside the reach (a few seconds) to matter, as in the unit test's case (facing 0, -40 deg
    2 s into the reach: off, P0 and P-A end `stopped` with a violation, P-M and P-AM withdraw
    and hand over). Against that, of the 453 rows that hand over with the contract off, 19
    were withdrawn and delivered after a refresh, and 3 ended `commit_aborted`, under P-M
    and under P-AM alike. The 3 aborts are all the row "not valid, not recoverable": the
    base stands at 0.157 to 0.161 m from the turned person, above the stop distance and
    below stop_distance + m_park (0.18 m), so no withdrawal may start; the reach pauses for
    5 s and aborts (one in the OFFER phase, two in the tick after the delivery answer, with
    the phase still WAIT). These are the costs C1's success and delivery-time thresholds are
    meant to bound; whether "not recoverable" should instead back the base off is a design
    question for the proposal, not settled here.

22. **Item 21's design question is settled (2026-12-03, the user: "boleh mundur").**
    `recoverable` no longer asks `m_park` at the base, only the stop distance and a free
    pre-standoff (the amendment at the end of `FINAL_PROPOSAL.md`). The same sweep after the
    change: the 3 former aborts hand over after a withdrawal and a refresh, without a
    violation (clearance during the withdrawal 0.157 to 0.161 m, constant until BASE_BACK
    moves the base; 36 s, 37 s and 29 s longer than with the contract off). Now 22 of the 453
    plain handovers are withdrawn under P-M and under P-AM, none aborts, none gains a
    violation; the withdrawn handovers take 15 to 37 s longer (mean 27 s) than the plain
    ones. The 19 `stopped` rows of item 20 are unchanged. Consequences:
    - `m_park` now enters `valid` only, so in Block 3's margin comparison a larger margin
      means more withdrawals, never more aborts from the band.
    - `commit_aborted` remains for two timed-out withdrawals, a blocked pre-standoff, and a
      return with no refresh left (unit tests).
    - **For R006, settled on 2026-12-03 (the user, "Opsi A"):** a withdrawal that starts
      inside the band is a kinematic claim only. G0 keeps `d_stop` + 0.02 m as written for
      its scripted withdrawals (none starts inside the band), no Gazebo episode is added,
      and C2 does not cover the case; the limit is stated with the results.
23. **The 19 `stopped` rows of item 20, traced (2026-12-03, contract off).** All 19 violate
    in the TRANSIT phase, before any wait point (the drive to the pre-standoff; for this
    facing the drive lasts about 30 s after AWAY). For offsets 2 to 28 s the turn comes
    first and the violation 2 to 29 s later, at 74 to 76 s, the base moving at 0.07 m/s on
    the route planned for the old facing; for offsets 30 to 38 s the violation comes at the
    turn itself, the base already near. The offset-0 row ends `failed`, not `stopped`. So a
    check of the standoff during the transit could act on the first 14 rows and not on the
    last 5; the proposal does not monitor the transit, and this stays outside the contract
    (the anti-claim: the contract does not handle a turn before a delivery answer).
    **Settled on 2026-12-03 (the user): the transit is not monitored.** The proposal stands;
    the 14 rows with 2 to 29 s between the turn and the violation are reported as a limit,
    with these numbers.
24. **How wide the monitor's window is (synthetic, 2026-12-03).** Rule 2, the same six
    facings and four changes, the turn at -2 to +12 s around rule 2's delivery answer in
    steps of 0.25 s (1368 episodes per condition; a grid centred on the reach, so its shares
    say nothing about D). With the contract off 168 rows end `stopped` with a violation;
    P-M at m_park 0 and 0.03 and P-AM at 0.03 all give the same rows: 141 of the 168 hand
    over after one withdrawal without a violation, 27 are unchanged. The saved rows are four
    of the 24 (facing, change) pairs, over 7 to 11 s of offsets each: (-30, -40), (0, -60),
    (0, -40), (30, -60). The cost in the same grid: 172 rows that hand over cleanly with the
    contract off are withdrawn and still hand over, 26.6 s later on average (37 s at most),
    and 49 rows that fail either way spend a withdrawal. The margin made no difference on
    this grid, and the admission none (the turn comes after the answer).

25. **The Gazebo driver (R005a, 2026-12-03).** `handover_withdrawal.py` is the baseline
    with the monitor: it polls `handover_commitment.step` every 0.05 s from the delivery
    answer to the release (the reach and the wait for the take), and after a request it
    runs the legs itself. `mechanism:=off` launches `handover_baseline.py` unchanged; `P-M`
    launches the driver under the baseline's node name. Choices **[plan]**:
    - Only `off` and `P-M` exist in Gazebo. The admission and the protocol (P0, P-A, P-AM)
      are not built there, and after RETURNED the episode ends with the outcome
      `withdrawn` (the base drives away): the forced refresh and the second delivery are
      kinematic only so far. B4 needs them before the transfer runs; G0 does not.
    - `poll_script` (JSON) overrides fields of the poll (`valid`, `recoverable`,
      `pre_free`, `pause`) between two times on a clock (`delivery`, `reached` (the
      reach ended and the wait for the take began), `request`, or a leg's). This is how G0 scripts a request early, in the middle or late, a start from
      a governor pause, and a cancel per leg. The measured poll is used where no override
      holds.
    - HAND_BACK is the driver's own slide from the measured tool, back along the approach,
      and it ends on the measured tool being within 0.02 m of the slide's end, not on the
      MPC's REACHED. 0.02 m is above the handover launch's MPC position tolerance
      (0.015 m); the first value, 0.01 m, was below it and would never have ended the leg.
    - The slide is at most as long as the reach has advanced since the delivery answer
      (and at most the retreat distance, 0.15 m): an early request does not ask for a
      pose behind the reach's start.
    - CARRY (controller switch, base owner, carry pose) is not interrupted; a cancel
      during it takes effect at its end. HAND_BACK and BASE_BACK are polled every cycle.
    - A hard-layer stop is left to the hard layer: the poll reports it and the state
      machine does not request.
26. **The G0 log (R005, 2026-12-03).** The driver publishes its events on
    `/handover_baseline/withdrawal`; the recorder counts `request` and `returned` into
    the row (`withdrawals`, `withdrawals_returned`) and writes
    `episodes.withdrawal.jsonl` beside the results file, one line per episode with an
    event: the events, and from the first event on one sample per recorder tick (ground
    truth footprint clearance, the tool's planar distance to the person, the tool, the
    base speed, the MPC state), plus one entry of measures per request (`c_request_m`,
    `c_min_m`, `tool_request_m`, `tool_min_m`, `hand_back_latency_sec` at a 0.01 m
    threshold, `paused_latency_sec`, the duration of each leg). The CSV keeps its 56
    columns. The measures are a convenience: R006 fixes which clearance, which threshold
    and which times count, and the samples allow any of them to be recomputed.
    Each sample also has the scale three times: as the baseline requests it
    (`/handover_safety/scale_request`), as `handover_safety` sends it to the MPC
    (`/whole_body_mpc/speed_scale`), and `handover_safety`'s reason when it lowers it. The
    first dry episode did not log them (found in review); the second does.
27. **The dry Gazebo episode (2026-12-03).** One episode, condition 12 of the baseline
    set (facing 30 deg, right hand, delay 0.5 to 1 s), rule 2, `P-M`,
    retarget-while-tracking, the request scripted 3 s into the delivery. Data in
    `~/.ros/handover_results/stage4_dry_run1_no_scale` (attempt 0 is a bringup failure,
    attempt 1 the episode); a second run of the same episode, with the scales logged, in
    `~/.ros/handover_results/stage4_dry`. Both ran on uncommitted code. The numbers below
    are the first run's; the second's are within 0.1 s and 1 mm of them except the
    footprint clearance (0.674 m to 0.670 m), and its scale at the MPC was never more than
    0.003 above the request of the same sample during the withdrawal. **Condition 12 is not a G0 condition and this episode is not part of the
    calibration fit or check.** What it showed, as one episode and no more:
    - the request came while the MPC was TRACKING and the withdrawal started without a
      pause; the legs took 4.9 s (HAND_BACK), 2.5 s (CARRY) and 3.5 s (BASE_BACK), 10.9 s
      from the request to RETURNED; outcome `withdrawn`, no hard-layer stop, the four
      violation columns 0;
    - the tool was 0.633 m from the person at the request and 0.621 m at its closest
      afterwards: it went on by about 12 mm before it turned back, and it was 10 mm
      further than at the request 0.7 s after it;
    - the footprint clearance went from 0.680 m to 0.675 m at its smallest (the base was
      still moving at 0.04 m/s at the request);
    - during the slide the MPC alternated between TRACKING and REACHED about twice a
      second (the target moves 1.5 mm per 0.05 s against a 15 mm tolerance); the tool
      followed all the same.
    It says nothing about a late request (the MPC already REACHED and holding), a start
    from a pause, a cancel, or a person close enough for the hard layer to act during the
    withdrawal. Those are G0's.
28. **For R006 to settle (from items 25 to 27).** (a) Whether "first motion away" is the
    tool's distance to the person growing by a threshold, and which threshold; the tool
    overshot by 12 mm in the dry episode, so "clearance not below the request's" needs its
    0.05 m allowance on the tool as well as on the footprint, or a statement that it is
    the footprint only. (b) Early, middle and late as times on the delivery clock: the dry
    reach was still TRACKING at 3 s, and "late" must be after REACHED, so the times depend
    on the condition's reach duration and should be given per condition or as "x s after
    REACHED". (c) The two static conditions: any of 0 to 31 with an extended hand, except
    12. (d) What is counted as complete: RETURNED, as logged.
    **Drafted on 2026-12-03 in `refine-logs/G0_PRESTATED.md`** (checksum beside it),
    waiting for the user's approval: conditions 32, 33, 20, 24 and 0 for the interruption
    checks; early 1.0 s and middle 3.0 s after the delivery answer, late 0.3 s after the
    reach ended; the 8 / 4 split; the acceptance in terms of the log; and four points where
    the built driver differs from the proposal's text. The episodes are the set `g0` of
    `run_handover_batch.py`. No G0 episode has been run.
    **Approved by the user on 2026-12-03** after the dry episodes of item 29, with one
    addition decided before any G0 episode: a failure on the latency alone is reported as
    a failed G0, stops the work and goes to the user; it does not start R008 and nothing is
    tuned or re-run before the user's decision. Any other failure stops the method as the
    proposal says. This settles open item 6 for the latency-only case.

29. **Three more dry episodes before G0, and their rule (the user, 2026-12-03; written
    before they run).** Of G0's 16 episodes only one code path has run in Gazebo (a middle
    request, no pause). Three dry episodes on condition 12 (already spent, not a G0
    condition) run the others once: (a) an early request, 1.0 s after the delivery answer;
    (b) a late request from a governor pause: the pause from the end of the reach, the
    request 0.3 s after it; (c) a cancel in HAND_BACK: G0's own script of episode 12
    (request at 3.0 s, hold 1.0 to 3.0 s on HAND_BACK's clock). Rule, fixed now:
    - only a bug may be fixed after them (the code does not do what `G0_PRESTATED.md` and
      the proposal say it does); a fix is listed here with the episode that showed it;
    - G0's criteria, its trigger times, its conditions, its split and its scripts are not
      changed because of what these episodes show;
    - if the early request misses the 1.0 s latency because of the hand-back cap (or
      anything else that is a design choice, not a bug), nothing is changed: it goes to the
      user as a decision before G0;
    - the three episodes are not G0 data and are in neither the fit nor the check; their
      numbers are reported whatever they are.
    Data: `~/.ros/handover_results/stage4_dry2/<name>`.
    **Results (2026-12-03, condition 12, uncommitted code; not G0 data).** All ended
    `withdrawn` with no hard-layer stop and the four violation columns 0.

    | Episode | MPC at the request | Latency (10 mm) | Request to RETURNED | Tool went on by | Footprint clearance, request to smallest |
    |---|---|---|---|---|---|
    | early (1.0 s) | TRACKING | 0.56 s | 8.6 s | 10 mm | 0.763 to 0.758 m |
    | early, repeated after the fix below | TRACKING | 0.80 s | 9.3 s | 19 mm | 0.754 to 0.743 m |
    | late (0.3 s after the reach), from a pause | REACHED, scale 0 | 0.85 s | 11.0 s | 0 mm | 0.595 to 0.595 m |
    | cancel in HAND_BACK, first request | TRACKING | 0.86 s | cancelled after 1.04 s | 16 mm | 0.672 to 0.665 m |
    | the same, second request | held at scale 0 | 0.89 s | 10.4 s | 0 mm | 0.665 to 0.665 m |

    - The hand-back cap did not empty HAND_BACK at 1.0 s: it lasted 4.5 s and 4.9 s. The
      early latency met 1.0 s both times, but the same script gave 0.56 s and 0.80 s.
    - Late request: the MPC took the slide's targets after REACHED. From the pause: the
      scale at the MPC was 0 at the request and the requested scale was back above 0
      within 0.15 s of the first leg's start.
    - Cancel: 0.5 s after the cancel the tool did not move (0.0 mm) and the base stood
      still until the second request, which came when the hold ended; the withdrawal then
      completed. The row counts 2 withdrawals, 1 returned. Attempt 0 of this episode failed
      at "attach object" (the pick, before the delivery) and was retried by the batch tool.
    - Not run in Gazebo: a cancel in BASE_BACK, a cancel asked during CARRY, a recovery
      late in ABORT_WAIT, a middle request from a pause, and the route
      `pause_retarget_resume`.
    - **One bug, fixed (the rule's first point), shown by the first early episode.** The
      log began at the request, so G0's scale check ("the largest requested scale of the
      0.2 s before") had nothing to look back on for the first samples and read 0.0034
      above 0.001 there. The log now keeps the 1.0 s of samples before the first event
      (`PRE_ROLL_SEC`); the repeated early episode has 20 such samples and reads 0.0. No
      criterion, trigger time, condition, split or script of G0 was changed, and
      `G0_PRESTATED.md` keeps its checksum.
    - No driver bug was found. Nothing of the kind "a design choice, not a bug" failed a
      criterion. Seen and left as it is: the latencies are 0.56 to 0.89 s against 1.0 s,
      so a miss in 12 episodes is possible; the tool goes on by up to 19 mm after an
      early or middle request (reported, not gated).

30. **G0 was run and failed on both routes (2026-12-03, commit d5adc1b; the note's
    checksum unchanged).** Judged by `tools/judge_handover_g0.py`, written and tested
    before the first episode; the verdicts are in `judgement.txt` of
    `~/.ros/handover_results/stage4_g0/<route>`. Nothing was tuned or re-run.
    - `retarget_while_tracking` (R007): hard failure. 7 of the 12 withdrawals meet all
      four conditions (latency 0.40 to 0.88 s, request to `returned` 6.6 to 11.8 s). Not
      met: episodes 1 and 8, `returned` after 18.9 s and 19.6 s (the 15 s timeout fell in
      BASE_BACK and a second request finished it; in episode 1 the base did not move for
      7.7 s of BASE_BACK, cause not known; in episode 8 HAND_BACK and CARRY had taken
      7.9 s); episode 2, latency 1.02 s; episode 3, bringup failed in both attempts;
      episodes 4 and 5, `no_standoff`, so no request.
    - `pause_retarget_resume` (R008): hard failure. None of the 12 meets all conditions:
      latency 1.03 to 1.72 s in 7 of the 9 with a request; in the two pause episodes the
      requested scale is not above 0 within 0.2 s of the first leg's start; episode 8
      `returned` after 19.8 s; episodes 3, 4, 5 `no_standoff`.
    - On both routes: the four interruption checks are met; no hard-layer stop, the
      violation columns 0, the scale at the MPC never above the requested one;
      `dc_G0_max` 0.0175 m and 0.0195 m.
    - **Condition 33 was an error in G0's design, not a finding about the method.** Under
      rule 2 it ends `no_standoff` in every earlier stage (0.5, 1, 1b, 2, 2b); this was not
      checked when the conditions were chosen. With it, G0 as written could not pass on
      either route, so the failure of episodes 3 to 5 says nothing about the withdrawal.
    - What the other episodes say: on `retarget_while_tracking` the withdrawal runs
      above the unchanged MPC without the hard layer acting, with two measured defects
      (the 15 s completion in 2 of 9, one latency of 1.02 s). By the note's reading the
      method as proposed stops here; the next step is the user's decision. The fit and
      check of R010a are not run on these data without that decision.

31. **After G0's failure: the user's decision, the changes, a second gate (2026-12-04).**
    The diagnosis (read-only, from G0's records) and the user's decision ("anggaran per
    kaki", then "ok do it"): a time budget per leg with BASE_BACK's from its route, the
    base leg and the slide's target repaired, the route `pause_retarget_resume` struck,
    and a second gate under a new pre-stated note. G0 stays failed; its note, checksum,
    results and verdicts are untouched, and `judge_handover_g0.py` (default `--note g0`)
    still prints both `judgement.txt` files byte for byte.
    - **What G0's records showed, per defect.** (a) Episode 1, BASE_BACK: the tool moved
      2 mm back and forth with a period of 0.8 s, the base under 0.002 m/s, for 7.7 s:
      the pose controller of `pick_place_demo.py` alternated between turning and
      translating at the grasp's tolerances (5 mm, 0.005 rad). (b) Episode 8, both
      routes: the leg back had a via-point, 0.55 m at the gate's 0.078 m/s is 7.1 s
      before any turn, after 7.9 s of HAND_BACK and CARRY: 15 s for the whole could not
      hold. (c) Late requests: at REACHED the first targets of the slide lie inside the
      MPC's 0.015 m tolerance (0.03 m/s: 0.5 s), so the MPC answers REACHED and does not
      move; 0.83 s at the least, 1.02 s in episode 2. (d) `pause_retarget_resume` adds
      its own 0.2 s pause to the latency and cannot meet its own 0.2 s restore check.
    - **One recording, condition 12 (not gate data; `stage4_dry3/base_back_bag`, the
      code of d5adc1b).** The hunting of (a) did not come back (BASE_BACK 3.4 s). The
      bag shows the wheels taking about 0.7 s to re-steer at each switch between turning
      and translating (commanded -0.35 rad/s, -0.216 after the gate, about -0.013 rad/s
      measured for 0.6 s) and a creep at the 0.02 m/s floor at the leg's end. So (a) is
      **not confirmed by a second observation**; the mechanism is consistent with it,
      and the change below removes the alternation whether or not it was the cause.
    - **Changes (code, unit-tested; none of them a threshold of the gate).**
      `handover_commitment.py`: a budget per leg from the leg's start in place of
      `WITHDRAWAL_TIMEOUT_SEC` 15 s: HAND_BACK 7.0 s (0.15 m at 0.03 m/s, and 2 s),
      CARRY 5.0 s, BASE_BACK `base_back_budget()`: per leg of the planned route the turn
      at 0.15 rad/s, the length at 0.078 m/s (the gate's limits at the governor's lowest
      scale, 0.3) and 2.0 s, at most 20.0 s, fixed once when the leg starts.
      `handover_withdrawal.py`: BASE_BACK plans its route once and ends within 0.02 m
      and 0.02 rad (`RETREAT_TOLERANCES`; the grasp's tolerances are restored after it,
      and no leg of the plain baseline changed); the slide's target leads the measured
      tool by 0.02 m (`hand_back_lead`), outside the MPC's tolerance; the route
      `pause_retarget_resume` and its argument `mpc_integration` are removed.
      `handover_contract_episode.py` [kin]: the same budgets and tolerances.
      The numbers 7.0, 5.0, 2.0 and 20.0 were chosen knowing G0's leg durations
      (HAND_BACK 4.9 to 5.2 s, CARRY 2.0 to 3.1 s); the speeds are the code's constants.
    - **Kinematic runs under the old 15 s.** None with a mechanism on is finished: R004
      ran with the contract off, where no withdrawal exists. Nothing is to be recomputed.
    - **Dry check after the changes, and its rule (written before it runs).** Two
      episodes on condition 12 (spent; not a condition of either gate): the request
      3.0 s after the delivery answer, and 0.3 s after the reach ended. Item 29's rule
      holds: only a bug may be fixed after them; the budgets, tolerances and lead above,
      and the second gate's criteria, conditions and scripts, are not changed because of
      their numbers; a miss that is a design choice goes to the user; they are not gate
      data and are reported whatever they are. Data: `~/.ros/handover_results/stage4_dry4`.
    - **Results of the dry check (2026-12-04, commit `7ec9793`; not gate data).** Both
      ended `withdrawn`, one request, no hard-layer stop, violation columns 0, the scale
      at the MPC never above the requested one.

      | Request | MPC at the request | Latency (10 mm) | HAND_BACK | CARRY | BASE_BACK (its budget) | Request to RETURNED | Tool went on by | Footprint clearance, request to smallest |
      |---|---|---|---|---|---|---|---|---|
      | middle (3.0 s) | TRACKING | 0.65 s | 4.32 s | 2.58 s | 2.07 s (3.5 s) | 9.0 s | 17 mm | 0.666 to 0.660 m |
      | late (0.3 s after the reach) | REACHED | 0.34 s | 4.26 s | 2.82 s | 2.70 s (4.1 s) | 9.8 s | 0 mm | 0.613 to 0.613 m |

      No bug was found; nothing was changed after them. The late latency (0.34 s) was
      0.83 to 1.02 s in G0. BASE_BACK's margin under its budget was 1.4 s; both routes
      had one leg, so a via-point retreat has not been run with the new code.
    - **The second gate.** Set `g0b` (conditions 32, 8, 20, 29, and 0 for the
      interruption checks), judged by `judge_handover_g0.py --note g0b`, both built and
      unit-tested before the note. The note is `refine-logs/G0B_PRESTATED.md`, a
      **draft waiting for the user's approval** (R033): four choices are left to the
      user in its last section, among them the stop rule (after a hard failure of G0b
      there is no third gate for this mechanism). No G0b episode runs before the
      approval and the checksum (R034).
    - **The user's decisions on the draft (2026-12-04, "ok saya setuju dengan saran
      diatas"), now in the note.** Interruption checks on condition 0; conditions 32, 8,
      20, 29; a simulator that does not come up is run once more alone; no third gate
      after a hard failure; 3.0 s (not 2.0 s) per leg of the route in BASE_BACK's budget;
      and a third kind of failure: a hard-layer stop before an episode's first request
      fails G0b without closing the mechanism (the numbers go to the user). For the last
      one the recorder keeps the time of each stop (`safety_stop_times`) and the judge
      tells the kinds apart; code and unit tests at commit `334f923`, before the
      approval. One objection to it is recorded in the note.

32. **G0b was run and failed: a hard failure by the note, from one episode that never
    reached the delivery (2026-12-04, commit `047898b`; the note's checksum
    `9fc91cf0...` unchanged).** Judged by `judge_handover_g0.py --note g0b`; the verdict is
    in `~/.ros/handover_results/stage4_g0b/judgement.txt`. Nothing was tuned or re-run.
    - **Episode 4 (condition 8, middle) had no request.** Its first attempt ended
      `bringup_failed` (the grasp fixture could not detach every object at startup,
      twice); the batch tool's retry ended `failed` at the step "attach object", in the
      pick, before the transit and the delivery. The note says an episode in which no
      request comes fails, runs an episode again only when every attempt is
      `bringup_failed`, and counts any other outcome without a request as a hard
      failure. So G0b is a hard failure. **The note did not foresee a failed pick**: it
      has a rule for a simulator that does not come up and one for a stop before the
      request, and none for the pick. That is a gap in the note as written, not a
      measurement of the withdrawal.
    - **The other 15 episodes meet every condition.** The 11 withdrawals with a request:
      latency 0.32 to 0.75 s (late requests 0.32 to 0.50 s; 0.83 to 1.02 s in G0); one
      request each, HAND_BACK 2.9 to 4.3 s, CARRY 2.1 to 3.2 s, BASE_BACK 0.1 to 6.8 s,
      request to `returned` 5.2 to 14.0 s; smallest clearance 0.227 m; no hard-layer
      stop, violation columns 0, the scale at the MPC never above the requested one;
      `dc_G0b_max` 0.0067 m. The two pause episodes meet both pause conditions. The four
      interruption checks are met.
    - **The declared via-point case came.** Episode 8 (condition 20, late) retreated by
      a route of 2 legs, budget 12.1 s, BASE_BACK 6.8 s, one request. The other 14
      retreats had one leg (budgets 3.3 to 5.8 s). The standstill of G0's episode 1 did
      not come back (episode 1 here: BASE_BACK 1.4 s); its cause stays unconfirmed.
    - Retries by the batch tool (one per episode, its own rule), reported: episodes 11
      and 12 are second attempts after a `bringup_failed`; episode 10 is a second
      attempt after the same failed pick ("attach object") and then met every
      condition. Episode 4 spent its one retry on the `bringup_failed`, so its failed
      pick was not retried.
    - **By the note's stop rule the scripted withdrawal above the unchanged MPC stops
      here and no third gate is written.** What the note leaves to the user is the
      choice between kinematic-only claims and a different mechanism. Whether a failed
      pick in one episode is what that rule was meant to act on is the user's to say;
      nothing is re-run and R010a is not started before that.

33. **Deviation D1 from G0b's stop rule: the cell without a measurement, run again, met
    every condition (2026-12-04; `refine-logs/G0B_DEVIATION_D1.md`, checksum
    `4f4bfa7f...`, written and committed before its first run, commit `57a68ac`).** The
    user's decision, because the transfer to Gazebo matters to the work. **G0b stays
    failed by its note** (item 32); D1 does not change that verdict. One objection is
    recorded in the note and was not followed; the note says there is no D2.
    - Run 1 did not reach the delivery (attempt 0 `failed` at "attach object", the
      tool's retry `bringup_failed`): by D1's rule not a measurement, run again.
    - Run 2 had a request and is final: `withdrawn`, one request, latency 0.59 s,
      HAND_BACK 4.2 s, CARRY 2.6 s, BASE_BACK 2.3 s (budget 4.5 s, one leg), request to
      `returned` 9.1 s, clearance 0.676 to 0.672 m, no hard-layer stop, violation
      columns 0, the scale at the MPC never above the requested one. Judged by
      `judge_handover_g0.py <dir> --note g0b --only 4`: every condition met.
      Data: `~/.ros/handover_results/stage4_g0b_d1`.
    - **What can be said:** G0b failed by its note on an episode that never reached the
      delivery; that cell, run again under the deviation D1, met every condition. With
      it the scripted withdrawal met G0b's conditions in all 12 cells (15 episodes in
      G0b, one under D1) and the 4 interruption checks; `dc_G0b_max` 0.0067 m over the
      12. Every Gazebo claim that rests on this carries the deviation's name.
    - **Not shown:** the cause of the standstill in G0's episode 1 (it did not recur);
      more than one episode per cell; a via-point retreat more than once (episode 8).
      The pick's fixture failed to attach or to reset in 7 of 23 attempts of G0b and D1
      (before any delivery); the transfer's episodes will meet the same.
    - Next by the plan: R010a (the calibration, with D1's episode in the place of
      episode 4 in the fit), then the transfer. Not started.
34. **R010a / R011: the kinematic withdrawal was fitted and its check FAILED on one
    criterion of 16; a repetition of the 12 cells was run as spread data** (2026-12-04,
    the user's "ok do the recommended plan").
    - Pre-stated in `R010A_PRESTATED.md` (checksum `R010A_PRESTATED.sha256`, commit
      `0211f9b`, before any fit, counterpart or repetition episode): the form (two
      latency classes, a slide as long as the reach had advanced, a settling time, a
      carry time; BASE_BACK as built), the estimator, the records, the kinematic
      counterpart, what follows, and the admission that the 4 check episodes' numbers
      had been read when G0b and D1 were reported. **The check was not blind.**
    - Built (`a1e9e9a`): `WithdrawalTiming` in the note's form, the poll script in the
      kinematic episode (the parser moved from the Gazebo driver into the pure module;
      the driver takes it from there), each withdrawal's legs and smallest clearance
      recorded, `tools/fit_handover_withdrawal.py` (`fit`, `check`). Before any
      residual existed, one alignment of the code with the note: the kinematic
      clearance is taken to the true person, as Gazebo's recorder samples it. 1294
      handover tests pass.
    - Fit on episodes 1, 2, 3, 6, 8, 9, 11 of G0b and **D1's** episode 4
      (`config/handover_withdrawal_fit.json`, commit `a7c1b14`, before the check):
      latency 0.675 s moving and 0.408 s still; settling 0.207 s; advance 0.116 m/s
      (the early episodes advanced 0.142, 0.099 and 0.107 m, all below 0.15 m); carry
      2.517 s. The fit's own residuals (they decide nothing): 3 of its 8 episodes miss
      one tolerance each (episode 3 duration -1.88 s against 1.58 s: its HAND_BACK took
      4.26 s in Gazebo, 3.45 s in the model; episode 4 clearance +0.038 m; episode 8
      clearance -0.032 m). Nothing was changed after they were seen.
    - **Check, run once** (`~/.ros/handover_results/stage4_r010a/check.txt`):
      **FAILED.** 15 of 16 criteria hold. Completion 4 of 4; latency differences
      -0.077, +0.020, -0.088, +0.015 s (tolerance 0.25); duration +0.76, +1.35, +0.49,
      +0.84 s (inside each tolerance); clearance +0.005, **-0.037**, +0.001, +0.007 m
      (tolerance 0.03): episode 5 (condition 8, late) reads 0.547 m in Gazebo and
      0.510 m in the model, where the model's BASE_BACK also took 4.35 s against 2.70 s.
      The kinematic episode goes on after `returned`; what was compared is its first
      withdrawal. The 20 % of the duration tolerance is of Gazebo's duration.
    - **What follows, by the notes:** the kinematic claims about the withdrawal stop
      until the model is corrected. A corrected model cannot be checked on these 4
      episodes again nor on the repetition; it needs Gazebo episodes under a new
      pre-stated note. Whether to do that is the user's decision. Nothing was refitted.
    - **The repetition** (`~/.ros/handover_results/stage4_spread_r1`, repetition 1,
      seed 100000; not a gate, in neither fit nor check, no verdict): all 12 cells ended
      `withdrawn` at the first attempt (one bringup retry, cell 5); the driver, contract
      and recorder were unchanged from `047898b` at its start and its end. Against the
      first run of each cell (G0b's; cell 4: D1's) the largest differences are: latency
      0.18 s (cell 3), HAND_BACK 0.73 s (cell 3), CARRY 0.17 s, BASE_BACK 0.74 s,
      request to `returned` 1.46 s (cell 3), smallest clearance 0.017 m. Latency in the
      repetition: 0.34 to 0.66 s. The judge's lines for G0b's conditions hold in every
      cell (`judge_description.txt`, a description only; `spread.txt` has the table).
      Two runs of a cell differ by up to 0.017 m in the smallest clearance; episode 5's
      miss is 0.037 m. By its rule the repetition rescues nothing and changes no
      tolerance. The unit tests ran on the same machine from about 20:32 to 20:37,
      during cells 1 and 2 and the start of cell 3.
    - Review of the session's code (commits `7ec9793` to `d71a00d`): nothing critical
      or high. Open, not fixed: the judge's `dc_G0b_max` under `--only` scans every
      record of the directory (D1's printed value is unaffected: its directory holds
      episode 4's record alone); `safety_stop_times` covers the recorder's whole life
      while the row's `safety_stops` counts the metrics window (the judge can only be
      stricter by it).
35. **Diagnosis of the failed check (2026-12-04, after the user's "ok koreksi model");
    no correction is chosen yet.** Read-only: G0b's, D1's and the repetition's records
    (all development data from here on; none can be a check again) and Stage 0.5's logs.
    - **The miss is not the withdrawal's.** In all 24 Gazebo runs and in the model the
      smallest clearance of a withdrawal is its clearance at the request within 0.009 m:
      the withdrawal moves away. Episode 5's -0.037 m is where the base stands when the
      late request comes, that is the reach's park pose, a part of the simulator fitted
      in Stage 0.5 (`park_reach_offer_m`, one plan-view reach for every geometry).
    - **The park pose's error is systematic and was already in Stage 0.5's data.**
      `config/handover_sim.yaml` states it: mean 0.019 m, max 0.069 m over 76 offers.
      By cell (rule 2; model less Gazebo, range within a cell at most 0.034 m): facing 0
      left -0.021; 30 left **-0.040**; 60 left -0.057; 60 right -0.033; 0 right, 30
      right, 90 left and right within 0.01. The late cells of G0b repeat it: condition 32
      (0, left) -0.013; 8 (30, left) -0.037; 20 (60, right) -0.032; 29 (90, right)
      +0.003. 25 of the 76 are beyond 0.03 m: the tolerance of 0.03 m on the absolute
      clearance, 4 of 4, was tighter than the park model was ever fitted to give for a
      late request. Choosing the tolerance without checking it against the park
      model's stated error was the author's gap.
    - Also seen: the model's base moves evenly over the reach, Gazebo's earlier (at the
      middle request Gazebo's base is 0.09 to 0.12 m from the pre-standoff by the route
      budgets, the model's 0.04 to 0.07 m); and BASE_BACK is faster in Gazebo for the
      same distance in some cells (condition 29 late: 3.1 s against 5.2 s). Both stayed
      inside the duration tolerance.
    - **Two different things could be called the correction; the user decides which.**
      (a) Correct the park model itself (a reach that depends on the geometry, fitted
      on Stage 0.5's logs): the simulator's constants change, under which the policies
      of Stages 1 to 3 were trained and their kinematic numbers computed. (b) Keep the
      park model with its stated error and check the withdrawal's own part (durations,
      latency, completion, the clearance lost between the request and `returned`) on
      new Gazebo episodes: that changes a criterion, not the model, and has to be
      called that. Either needs a new pre-stated note and new Gazebo episodes.

36. **R011b: the withdrawal's own part, corrected and checked on new cells (2026-12-04,
    the user's "ok lakukan b yg diperluas", then "jalankan"): NOT PASSED, 11 of 12.**
    Note `R011B_PRESTATED.md` (checksum `31e046c5...`), code `26b21da`, parameters and
    note `35a3eb8`; results `~/.ros/handover_results/stage4_r011b` (`check.txt`). R011
    stays failed; G0b stays failed and D1 is named.
    - **What ran.** The 12 cells of the set `calib` (conditions 4, 9, 16, 25; early,
      middle, late) in Gazebo, once. All 12 ended `withdrawn` with a request; cell 10
      by the batch tool's own retry after a `bringup_failed`. No cell was run again.
      The check was run one time.
    - **Result.** 47 of 48 criteria hold. The one that does not: cell 3 (condition 9,
      early), duration 7.42 s in Gazebo against 5.25 s, off by 2.17 s against 1.49 s.
      Its HAND_BACK took 4.21 s against 3.10 s (the length of a full slide) and its
      BASE_BACK 0.94 s against 0 s. By the note the check is not passed and the
      kinematic claims about the withdrawal stay stopped; Stage 4's withdrawal results
      are Gazebo's. Nothing is refitted or re-run and no tolerance is changed.
    - **Context, not a verdict.** The miss (2.17 s) is larger than the largest
      difference seen between two runs of one development cell (1.46 s), so the known
      spread does not cover it. Condition 9 has condition 8's geometry, and condition
      8's early cell is the one development run that missed, the same way (HAND_BACK
      4.26 s). There are three early runs in that geometry: HAND_BACK 4.26 s (missed),
      3.54 s (the repetition; held, duration 6.42 s) and 4.21 s (this cell; missed),
      against the model's 3.10 s. All three slid longer than the model, two by the
      length of a full slide. The other three early check cells hold (differences
      -0.56, +0.89, +0.08 s). Cause not established.
    - **The rest, as measured.** Latency within 0.09 s in all 12 (tolerance 0.25 s).
      Duration within 0.89 s in 10 of the other 11 and 1.24 s in cell 7 (tolerance
      1.30 s; Gazebo's BASE_BACK took 0.00 s there, the model's 1.20 s). Clearance
      lost at most 0.008 m in Gazebo.
    - **Not judged, and a stated limit that did not hold.** The absolute smallest
      clearance: the model nearer the person by up to 0.066 m (cell 8, facing 60 left),
      inside the stated 0.07 m. The model farther by up to **0.044 m** (cell 4,
      condition 9, middle: Gazebo 0.665 m, the model 0.709 m), then 0.018 m (cell 3)
      and 0.015 m (cell 1), where the note stated at most 0.011 m: **that bound did
      not hold, by a factor of four.** It was Stage 0.5's figure for the park pose
      under one condition; the exceedances are at early and middle requests, before
      the park pose, and the late cells stay within the stated bounds (farther 0.010 m
      in cell 2; nearer 0.036, 0.066, 0.005 m). Signs over the 12 cells (model minus
      Gazebo): farther in cells 0, 1, 2, 3, 4, 9, 10; nearer in 5, 6, 7, 8, 11. So a
      kinematic clearance during a reach may overstate Gazebo's by at least 0.044 m:
      that is the side on which the model reports more room than there is. (This item
      first recorded 0.018 m; that was a misreading of `check.txt`, corrected before
      it was reported.)
    - **The code that ran.** Against G0b's `047898b`, the Gazebo driver differs only
      in taking the poll script's parser from the pure module; the contract, the
      recorder, the withdrawal log, the baseline and `handover.yaml` are unchanged
      (`git diff 047898b 35a3eb8`). The kinematic episode's modules changed; the
      driver loads them for the parser only.
    - **What comes next is the user's decision.** No further check of this model is
      proposed here.

37. **Diagnosis after R011b (2026-12-05, the user's "ok jalankan sesuai saran"; read-only,
    no episode run or played).** The `calib` records are development data from now on; no
    refit, and no third check is proposed.
    - **The slide's cap works; the long slides are the reach's.** In all 12 early runs
      (G0b, the repetition, `calib`; request 0.95 to 1.00 s after the delivery answer),
      HAND_BACK minus the latency minus the slide time predicted from the driver's capped
      distance is -0.29 to +0.19 s. The tool had advanced 0.136 to 0.154 m in the three
      runs facing 30 with the left hand (conditions 8 and 9: the two misses and the
      repetition that held), 0.094 to 0.119 m in the other nine; the model assumes
      0.108 m. The base moved 0.000 to 0.019 m before the request in all 12: the faster
      advance is the arm's. Not a driver bug: a limit of the constant-rate assumption,
      by geometry.
    - **The rest of the miss is BASE_BACK.** After an early request Gazebo's base travels
      0.000 to 0.013 m in BASE_BACK, taking 0.00 to 1.42 s; the model takes 0 s. Cell 3 of
      `calib` (miss 2.17 s): HAND_BACK +1.11 s, BASE_BACK +0.94 s, CARRY +0.12 s.
    - **Two statements made to the user on 2026-12-04/05 were wrong and are corrected.**
      (1) "`m_park` 0.03 does not cover the 0.044 m": `m_park` guards the predicted park
      pose (`handover_commitment.py`), and 0.044 m was measured at a middle request,
      before the park pose; at the late cells the model stood farther by at most
      0.010 m. (2) "The margin rule takes the measured kinematic-Gazebo difference, so
      margins 0 and 0.03 drop": `dc_G0_max` is the clearance lost in a withdrawal,
      measured in Gazebo alone (`G0_PRESTATED.md`). G0b's judge printed
      `dc_G0b_max = 0.0067 m` (D1's run 2: 0.0045 m); the largest over all 36 Gazebo
      withdrawals is 0.009 m. By the rule as drafted (`m_park >= dc_G0_max + 0.02` for a
      mechanism containing the monitor; admission alone keeps all three margins), margin
      0 is ineligible under P-M and P-AM and 0.03 and 0.07 stay, 0.03 by 1 to 3 mm. R011b
      does not change this. Which value applies after G0 and G0b both failed is R014's
      to state (open item 8).
    - **Where the traced violations are.** The 37 violating ticks of Stage 3's 13 traced
      rows that are in the reach fall at 0.78 to 1.00 of the reach's duration (most at
      0.84 or later; the other 4 are in the RETREAT of episode 89). Duration, not
      distance: it includes the holds at the stop distance. Near the park pose, not
      where the 0.044 m was seen (the middle requests sat at about 0.2 to 0.3 of the
      kinematic reach). The claim "every kinematic violation
      count of Stages 1 to 3 carries the 0.044 m" is not supported. What the
      kinematic-Gazebo clearance difference is between a middle request and the park pose
      is not measured.
    - **For the perturbation proposed in discussion:** a uniform 0.044 m shift does not
      fit these phases; any perturbation or bracket of the model belongs in the
      pre-stated amendment the user decides on, written before D is opened. A bracket
      has to carry both measured components of the timing error: the early advance (up
      to 0.154 m in 1 s against 0.108 m) and the early BASE_BACK (up to 1.42 s for at
      most 0.013 m), and the other side (cell 7: the model's BASE_BACK 1.2 s longer).
      Whether it can move C1 depends on how often an episode holds a withdrawal: the
      paired delivery threshold is 2.0 s, the per-withdrawal error up to 2.6 s. The dry
      run on the 13 traced rows proposed on 2026-12-05 was not run: replaying them under
      the contract is R012, blocked on open item 1 (which weights).

38. **C1 narrowed (2026-12-05, the user's "ok saya pilih C+D", after a round-table).** The
    amendment is in `FINAL_PROPOSAL.md` (Amendments, 2026-12-05) and is not repeated here. In
    short: R011b's pre-stated consequence applies as written; C1 [kin] only for P0 and P-A,
    with the park error as a stated limit; P-M and P-AM run on D to select only, bracketed;
    monitor and withdrawal claims from M7 alone. Verified in the code before writing it: P0 and
    P-A never enter the kinematic withdrawal model.
    - **Open, for the user, tightest first** (the author's plain reading in brackets):
      (1) what C and C_turn are opened for, once [the four mechanism conditions as planned,
      with C1 judged for the P0/P-A method and the P-M/P-AM columns reported as description];
      (2) whether a monitor candidate chosen on D goes to M7 beside the P-A method or instead
      of it, M7 being built for one `selected_method` with 24 turn episodes per decider
      [beside it, if M7 is to carry the monitor claim; its size then has to be restated in
      R026]; (3) "Opsi A" of 2026-12-03, now claimed nowhere [kept as a stated limit];
      (4) open item 1, which weights, still blocking R012 and the traced-row dry run.
    - Nothing was run. D stays closed until R014 is pre-stated and checksummed.

39. **R014 pre-stated (2026-12-05, under the user's delegation "Guide and succesffully
    implement the plan idea till done. Provide the best decision.").** `R014_PRESTATED.md`
    and its checksum, written before any run on D, hold the choices made before the data they
    govern. In short:
    - **Open item 8:** P0 is never the method. The method of Claim 1 is P-A only, at the
      smallest passing margin. `dc_G0_max` is 0.009 m; G0's own 0.0195 m is reported beside
      it.
    - **The monitor candidate for M7:** P-AM, passing under all three timings of the bracket.
    - **Open item 1:** `stage3_lockplace`'s weights replay the 13 rows, after a
      reproduction.
    - **Open item 2:** the held-out bands go on C's specs.
    - **Open item 7:** "robust" is a condition of Claim 1.
    - **Open item 3:** C's specs with the old trigger, and the Gazebo turn times by
      quantile midpoints.
    - **P-M and P-AM are not played on C or C_turn.**
    - **Built for it:**
      - the bracket of the withdrawal's timing (`config/handover_withdrawal_bracket/`, a
        BASE_BACK dwell in the kinematic withdrawal only), covering the 36 Gazebo
        withdrawals;
      - the grid tool;
      - the tables tool, with the paired delivery outcomes, validated against Stage 1b's
        published set B values.
    - **A test incident is disclosed there:** a refusal test, run before its refusal existed,
      played episode 0 of D, C and C_turn 12 times, unread. Whether C's opening is still
      "once" goes to the user before R022, together with M7's size, the monitor's wording,
      the reach-triggered turn times and the binding `dc_G0_max`.

## Final Checklist

- [x] Main paper tables are covered (Tables 1 to 5)
- [x] Novelty is isolated (P0, P-A, P-M, P-AM; rules under the same contract)
- [x] Simplicity is defended (smaller-mechanism rule; frozen weights first; margin rule)
- [x] Frontier contribution is explicitly not claimed
- [x] Nice-to-have runs are separated from must-run runs
- [ ] Open items answered before the milestone they block: 9 (M1), 1 (M3), 8 (M4), 2, 6, 7 (M6), 3 (M0, M6, M7)
  (2026-12-05: 1, 2, 3 except the reach-triggered turn times, 7 and 8 in `R014_PRESTATED.md`)
