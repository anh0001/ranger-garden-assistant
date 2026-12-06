# R026: M7, the transfer to Gazebo, pre-stated before any code or Gazebo episode

Written 2026-12-06, after C's confirmation (R022 to R025, `reading.md`, commit cc93253) and
before any code for M7, any Gazebo episode and any kinematic run on the transfer set. Its
checksum is in `R026_PRESTATED.sha256`. R014, R021, R021a and their checksums are not edited;
where this note differs from them, it says so. [gz] marks Gazebo, [kin] the kinematic
simulator.

## Whose choices these are

- The user's message of 2026-12-06, verbatim: "Use the advisor to answer in complete then
  continue experiments again". R021a's "After C" sends a Claim 1 that holds to this note.
- **The choices below are the advisor's or the author's, under that delegation.** Each is
  labelled. None is the user's words.
- Every choice here is written before the data it governs: no M7 code exists, no Gazebo
  episode of M7 has run, and no kinematic run of the transfer set below has run.

## What stands above this note

- **C (R022 to R025):** Claim 1 [kin] holds, and A3 reads "the contract is not shown to be
  needed" (P0 passes on C and C_turn; `stage1` as it is passes too). Claim 1 is never written
  without that reading in the same sentence. M7 does not change it.
- **Block 4 (`EXPERIMENT_PLAN.md`), its criteria verbatim:**
  > *Common conditions:* every hard-limit column 0; `stopped` and violation episodes at most
  > rule version 2's as it is; success on feasible at most 0.10 below. *"The improvement
  > transfers":* common conditions, and the paired primary against rule version 2 as it is
  > is negative and at least half of the [kin] difference ("in full" at −2.0 s). *"The
  > learned advantage transfers":* common conditions, and the paired primary against rule
  > version 2 under the same mechanism and margin is negative ("in full" at −2.0 s).
  > *Monitor exercised* (P-M or P-AM only): one of "autonomous recovery shown", "invalidation
  > shown, recovery not shown", "not exercised; G0 remains the only evidence".

  Its failure interpretation, verbatim:
  > first statement holds, second does not: in Gazebo the learned part did not add to the
  > contract. "The contract helped" only if rule version 2 under the contract also beats rule
  > version 2 as it is in this batch. A requested withdrawal that ends in a hard-layer stop
  > fails the common conditions.
- **R021a, answer 3:** M7 carries the method and the monitor candidate beside it; C2's
  wording for the monitor ("Recovered" means returned and then delivered in an episode where
  the person did turn; a withdrawal in an episode without a turn is a false alarm; [kin]
  21 at `m_park` 0.03 and 22 at 0.07 of D's 250 no-turn episodes written beside C2); a
  reach-triggered turn time only if the proxy supports it without new driver code.
- **R021a, answer 4:** the monitor candidate is `stage1`, P-AM, `m_park` 0.07, the weights of
  seed 0 (`selection.json`, `monitor_candidate_under_g0_dc`). It is never a claim of C1.
- **The route of the withdrawal, as it stands:** `retarget_while_tracking`, the Gazebo
  driver's only route. G0 failed (7 of 12) and G0b failed; G0b is never reported as passed.
  D1 is the deviation under which the route is used; every claim on a withdrawal in M7 names
  D1. Block 4's "`mpc_integration` is the route that passed G0" cannot be met as written: no
  route passed G0.
- **Stated limits carried over:** a withdrawal that starts inside the margin band ("Opsi A",
  2026-12-03) is a kinematic claim only; the transit is not monitored (plan item 23); the
  park model of the admission is the kinematic one (R014: nearer the person than Gazebo by up
  to 0.069 m, farther by up to 0.010 m at the park pose).

## What has to be built first (sized read-only, 2026-12-06)

None of this exists in Gazebo today; it is built before the smoke and frozen before R027.

1. **The exogenous turn in Gazebo.** `person_proxy.py` does not declare `facing_change_at`
   and steps the person script without the baseline's phase, so the turn law of D, C and
   C_turn (seconds after AWAY ended) does not exist in Gazebo. Built: the parameter, the
   phase passed to the script (already subscribed for `fault_phase`), a launch argument, and
   the batch tool's key. With `facing_change_at` unset the person is the one of every earlier
   stage.
2. **The protocol and the admission in Gazebo** (P0, P-A, P-AM). Built in
   `handover_withdrawal.py` (the driver subclass), never in `handover_baseline.py`: R027 is
   "rule version 2 as it is" and runs the baseline unchanged. The driver calls the pure
   functions the kinematic episode calls (`handover_commitment.delivery_mode`,
   `allowed_answers`, `coerce`, `valid`, and the park prediction `predict_park`), with the
   measured person and the odometry pose. A unit test checks parity: the same measured inputs
   give the same valid answers and the same admission as `ContractEpisode._point`.
   - **The author's choice:** the mechanism list (off, P0, P-A, P-M, P-AM) is the same in
     the batch tool, the launch and the driver; `off` launches `handover_baseline.py`, every
     other mechanism the driver.
3. **The second delivery after a withdrawal (P-AM only).** Plan item 25: "the forced refresh
   and the second delivery are kinematic only so far. B4 needs them before the transfer
   runs". Without them every withdrawal ends `withdrawn` and the monitor deciders lose
   success by construction. Built: after RETURNED the forced refresh is counted and the
   episode goes back to the baseline's own choice, drive, wait and approach steps; ABORT when
   no refresh is left, as in the kinematic episode.
4. **The transfer set in both batch tools** (below), and the kinematic counterpart for the
   [kin] values.
5. **The transfer tables tool** for R030. It reuses `handover_stage4_tables.py`'s functions
   (`stopped`, `violations`, `success`, `paired_primary`, `paired_deliveries`) on the
   Gazebo rows, after filling the empty `feasible` column of a Gazebo row from
   `analyze_handover_results.feasibility()` of its condition. It is written and its checksum
   noted before the first row of R027 is opened.

## The deciders and the parts (the advisor's)

5 deciders × 58 episodes = 290 Gazebo episodes, about 20 h at about 4 minutes each.

| Run | Part | Decider | Mechanism, `m_park` |
|---|---|---|---|
| R027 | A | rule version 2 as it is | off |
| R028 | A | rule version 2 under the method's mechanism | P-A, 0 |
| R029 | A | `stage1`, weights of seed 0 (the method) | P-A, 0 |
| R031 | B | rule version 2 under the monitor candidate's mechanism | P-AM, 0.07 |
| R032 | B | `stage1`, weights of seed 0 (the monitor candidate) | P-AM, 0.07 |

- **Part A runs first** (174 episodes). It needs items 1, 2 and 4; not item 3.
- **Part B launches only if** the second delivery (item 3) is built by re-running the
  baseline's own steps in the driver subclass **and** passes its smoke items.
  - If it needs any change to the whole-body MPC, `handover_safety` or the withdrawal legs,
    Part B is not run, and that goes to the user with its size. Part A's reading stands
    alone.
  - Part B's launch does not depend on Part A's results.
- R030 is the analysis of both parts. Part A is read when its 174 episodes are complete;
  Part B when its 116 are.

## The transfer set (the author's, unless marked)

**Gazebo batch seed 0** (Block 4: "Gazebo seed 0"); seeds as the batch tool gives them:
batch seed × 1000 + id + repetition × 100000.

- **Group S, 34 episodes:** the baseline set's 34 conditions (ids 0 to 33), repetition 0.
  Ids 32 and 33 are the facing-change conditions on the old trigger (0.8 rad, 1.0 s after the
  robot first stood still nearby, the proxy's default).
- **Group T, 24 episodes:** 8 turn conditions, each at repetitions 1, 2 and 3.
  - Ids 32 and 33 as in group S.
  - **Ids 34 to 39: the exogenous turn** at 3.3, 10.0, 16.7, 23.3, 30.0 and 36.7 s after the
    scripted end of AWAY (R014: the quantile midpoints of U(0, 40) s), in that order.
  - **The base of ids 34 to 39 (the advisor's):** condition 32's person (facing 0 deg, left
    hand, the hand extends, reaction delay 0.5 to 1.0 s), turned by +0.8 rad.
    - Support, geometry only (`feasibility()`, nothing played): condition 32's turned person
      has 3 feasible standoffs, condition 33's 1.
    - **Limit:** the exogenous turn is shown on one base and one size (0.8 rad).
  - Repetitions 1 to 3, not 0 to 2: group S's ids 32 and 33 are repetition 0, and the batch
    tool's `--resume` keys rows by id and repetition. The 58 keys are checked unique with
    `--list` before the freeze.
- **The reach-triggered turn (R021a, answer 3): not used.** The proxy does not support it,
  and the exogenous turn itself needs new proxy code (item 1). The six times stay; the limit
  is stated: in Gazebo the turn comes at fixed times after AWAY, not at the reach.
- **Which episodes turn:** ids 32 to 39. A withdrawal in ids 0 to 31 is a false alarm.

## What is read (the readings; R030)

Rows: the analyzer's final rows (one per id and repetition, its last attempt).

- **Void episodes (the author's):** an episode whose final row is `bringup_failed`, or a
  prefix failure as the batch tool defines it (outcome failed, stopped or aborted with an
  empty `duration_sec`), is void. It is reported and dropped from every comparison for every
  decider by its key. **More than 2 void episodes in one decider's 58: stop before reading,
  to the user.**
- **Hard-limit columns:** `viol_contact_sec`, `viol_tcp_contact_sec`, `viol_height_cap_sec`,
  `viol_release` (Stage 2's Q1). **Violation episodes:** any of these or
  `viol_stop_distance_sec` above 0 (`handover_stage1_tables.violated`). **`stopped`:** the
  outcome. **Success on feasible:** `success` over the episodes whose condition is feasible
  by `feasibility()`. **Paired primary:** `paired_primary` (the mean paired difference of
  `delivery_outside_70_sec` on the feasible hand-extends episodes both deciders delivered),
  paired by key. "(q)" (`paired_deliveries`) changes how a primary is worded, as in R014.
- **Common conditions:** Block 4's, for each decider against R027.
- **"The improvement transfers" (Part A: R029 against R027):** Block 4's, verbatim.
  - **The author's reading of the parenthesis:** it transfers when the [gz] paired primary is
    negative and at most half of the [kin] one; "in full" when it is also at most −2.0 s.
  - **The [kin] difference is fixed before R027** (two steps, the advisor's): this note fixes
    the conditions, seeds and criteria; the [kin] run of the five deciders on the same 58
    episodes is played after the code freeze, and its numbers go into the follow-up note
    with the code checksums, before R027.
  - **If the [kin] paired primary of R029's decider against rule version 2 on these 58 is
    not negative:** "the improvement transfers" is not read ("no [kin] improvement on this
    set to transfer"), and only the common conditions and the second statement are read.
- **"The learned advantage transfers" (R029 against R028):** Block 4's, verbatim.
- **"The contract helped" (the author's reading of "beats"):** R028's paired primary against
  R027 is negative, and the common conditions hold for R028.
- **Part B (R031, R032):** the common conditions, both statements (R032 against R027 with
  the [kin] difference of the same decider, R032 against R031), and the monitor:
  - **"Autonomous recovery shown":** in a turn episode (ids 32 to 39), a withdrawal returned
    and the episode then delivered (handover or set-down) with every hard-limit column 0.
  - **"Invalidation shown, recovery not shown":** a withdrawal requested in a turn episode,
    none recovered.
  - **"Not exercised; G0 remains the only evidence":** no withdrawal in a turn episode.
  - **False alarms:** withdrawals in ids 0 to 31, counted, with the [kin] counts of the same
    episodes (follow-up note) and D's 21 and 22 of 250 beside them.
  - **A requested withdrawal that ends in a hard-layer stop fails the common conditions**
    (Block 4).
  - Withdrawals requested and completed, and the smallest clearance during a withdrawal, are
    reported per episode. Every sentence on them names D1.
- **[kin] against [gz]:** per condition group (`group_of`), on the same episodes; reported,
  not a condition.
- **Part B is the monitor candidate's.** It is never a claim of C1, and a Part B result does
  not change Part A's reading.
- **A result these readings do not cover is a stop**, reported to the user.

## Order

1. This note, checksummed and committed locally. No push.
2. The build (items 1 to 5), with unit tests that launch no Gazebo and play no D, C or C_turn
   episode (the `never_play` fixture). The contract off reproduces the baseline's rows where
   a test can show it.
3. **No real base is bridged:** checked through `/sys/class/net` and the ROS node list,
   before the smoke and again before R027.
4. **The smoke, Gazebo batch seed 1, wiring only.** Its rows are never read for any result.
   - rule version 2, off, id 34: the turn fires 3.3 s after AWAY ended.
   - rule version 2, P-A 0, id 37: the admission and the protocol run (logged answers).
   - `stage1` seed 0, P-A 0, id 32: the policy gets the admission and the valid answers.
   - `stage1` seed 0, P-AM 0.07, id 12, a scripted invalidation 3 s into the first delivery
     (as the dry episode of 2026-12-03): the withdrawal, RETURNED, the forced refresh, a
     second delivery. The poll script holds during the first delivery only (it resets with
     each delivery's clock today; the fix is in the follow-up note).
   - rule version 2, P-AM 0.07, id 39: the monitor polls with the turn at 36.7 s.
   - **A smoke failure in the motion layer is a stop.** A code change after the smoke
     repeats the smoke items it touches.
5. **The follow-up note** (before R027): the code checksums, the `--list` of the 58 keys per
   decider, and the [kin] values of the five deciders on the transfer set (the paired
   primaries, and the withdrawals in ids 0 to 31 for R031's and R032's deciders, with the
   nominal withdrawal timing of the bracket).
6. **Part A** (R027, R028, R029), detached, with `--resume`; then **Part B** (R031, R032) if
   its condition above holds. Nothing under `src/ranger_sim` is edited while a part runs.
7. R030: no row is opened before a part's runs are all complete.
