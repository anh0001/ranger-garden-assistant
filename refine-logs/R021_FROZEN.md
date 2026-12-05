# R021: the frozen method and the readings of the confirmation, pre-stated

Written 2026-12-06, after the grid on D (R015 to R018) and before any run on C, C_turn or C's
held-out sets. The only plays of C and C_turn so far are the test incident's (R014: episode 0
of each, 4 plays per set, unread). Its checksum is in `R021_FROZEN.sha256`; both are
committed with the code they name. **Nothing here is played until the user has answered the
questions at the end.** Everything in the kinematic simulator [kin].

## Whose choices these are

- The user's delegation of 2026-12-05, verbatim as in R014: `/bmad-core-tools:bmad-party-mode`
  "non-interactive and mode agent-team. Guide and succesffully implement the plan idea till
  done. Provide the best decision."
- The choices below are written before the data they govern (C, C_turn and the held-out
  sets). They are the author's under that delegation, not the user's words.
- R014's rules were applied to D unchanged. Nothing of D was re-run, and no rule was changed
  after D was read.

## What D gave (R015 to R018), by R014's rules

- **The grid:** 299 runs of 500 episodes, `~/.ros/handover_results/stage4/D/`.
  - Code at commit 1202cd9 (`commit.txt` beside the runs).
  - The tables and the selection were written by the tool at commit 36c1027. The same tool at
    commit 1202cd9 gives the same `tables.md` and `selection.json`, byte for byte.
  - `selection.json` sha256 `e77cde68109669e9bd954a3b526e3c2d3b993fd096a5b3675c6858552a34a290`.
  - `tables.md` sha256 `b2f3d882bbfd311fcded4b226380813b57e36212740c17a31d27cd0294744772`.
- **Rule version 2 as it is on D:**
  - 3 `stopped` episodes;
  - 6 violation episodes, all of them turning episodes;
  - success on feasible 0.819;
  - deliveries over all episodes 0.486.
- **The selection.** Branch `selected`; the method is `stage1` under P-A at `m_park` 0.
  - P-A passes for both families at every margin.
  - The tie-break between families: mean success on feasible, `stage1` −0.0073 against
    `stage1b` −0.0384, both relative to rule version 2.
- **`stage1` under P-A at 0, the means over the five seeds (all 5 of 5 hold):**
  - `stopped` 0;
  - violation episodes 1.8 (rule version 2: 6);
  - paired primary −10.5 s against rule version 2 as it is, and −10.5 s under the same
    contract;
  - success on feasible −0.0073.
- **P0 passes for both families.** Block 2's pre-stated reading applies on D: "the hand-mode
  protocol was sufficient there and the contract is not shown to be needed". P0 is not the
  method (R014).
- **`stage1` as it is (`off`) passes the family pass rule on D too:**
  - 0.8 `stopped` and 1.4 violation episodes, against rule version 2's 3 and 6;
  - primary −10.6 s.
  - `stage1b` as it is fails: 11 violation episodes, 1 of 5 seeds.
- **The monitor candidate (for Gazebo, never a claim):** `stage1`, P-AM, `m_park` 0.03, the
  weights of seed 0. It passes under all three timings, with no split.
  - Reported only: under G0's own 0.0195 m, the candidate is `m_park` 0.07.
- **The noise check (reported).** Withdrawals in the 250 episodes without a turn:
  - under P-AM 0.03 nominal: rule version 2 60 (65 under P-M), `stage1_seed0` 21;
  - over every P-M and P-AM run: the rules 32 to 105, `stage1`'s seeds 14 to 64.
  - Under the monitor the rules' success on feasible is 0.681 to 0.779, against 0.815 to
    0.819 as they are.
  - The monitor's runs of the rules carry "(q)": "only rule2" above "only mine" by more than
    0.05.

## What was seen after R014 and before this note

1. **R012** (`stage4/R012/`). The reproduction equals Stage 3's 13 rows on all 50 of their
   columns. Then the replay under the 22 contracts:
   - Reach rows (7): violation rows under P0 and P-A 7, under every P-M and P-AM 0. All 7 end
     `no_standoff` under the monitor.
   - Stale rows (6): violation rows under P0 6, under P-A, P-M and P-AM 0. Each of those
     contracts ends 3 handovers and 3 `no_standoff`.
2. **R013** (`stage4/R013/reading.md`):
   - P-M and P-AM remove every violation row on the five episodes, and turn most deliveries
     into `no_standoff` (`stage1` 23 to 10 handovers of 25, `stage1b` 22 to 5).
   - P-A leaves `stage1b`'s 4 rows of episode 240.
3. **The D grid's first launch** was stopped within seconds of its start, to relaunch it
   detached from the session's time limit (`stage4/D/launch.sh`).
   - Its log was empty and no row or run.json was written: D's directory held only
     `commit.txt`.
   - The grid then ran whole, once.
4. **The working tree changed while the grid ran.**
   - C's held-out sets and the confirmation readings were written then (commit 36c1027).
   - The grid had loaded every module at its start and forks its workers. The one module the
     batch tool loads later (`analyze_handover_results.py`) was not edited.
   - The edits added sets and readings and left D's path unchanged.
5. **P0 against P-A, row by row**, for `stage1` (the contract columns `mechanism` and
   `m_park` aside):
   - At `m_park` 0: 14 of 2500 rows differ (2, 2, 1, 2 and 7 per seed); 3 outcomes differ (seed
     4); no stop-distance violation differs.
   - At 0.03: the same. At 0.07: 66 rows and 5 outcomes, no violation.
   - So for the frozen method on D, admission acted but changed no violation episode, and its
     per-seed numbers in the tables equal P0's.
   - For `stage1b`, admission at 0 changed the stop-distance violation of 3 rows (seeds 0
     and 1).
6. **A dry run of the confirmation readings on D** (`--method stage1 0`, written to the
   scratchpad, not a result). It found that A3 read "P0 fails" whatever the data: the 14 runs
   of R014 have no rule version 2 under P0, which is P0's same-contract reference.
   - Fixed before this note (commit e9241ad): rule version 2 under P0 is added, **15 runs per
     set**.
   - This changes R014's count of 14. The change was made before any data of C.
   - On D, the readings were: Claim 1 passes; A1 holds against rule versions 2, 3 and 4
     (−10.5, −7.46 and −8.13 s, 5 of 5 each); A3: P0 passes; violation episodes P0 1.8, P-A
     1.8, rule version 2 6.

## The frozen `selected_method`

```json
{"policy_family": "stage1", "mechanism": "P-A", "m_park": 0.0}
```

- **Weights** (`~/.ros/handover_results/stage1/train/seed<k>/policy.npz`), sha256:
  - seed 0 `f0df220f43f387940c87a11a2e005a2e3ac6785202806d6dad4a6e7a6f7abe73`
  - seed 1 `49ae9d829c4906990c2660ad744af68def161d9dab40242d7824dddd29a49deb`
  - seed 2 `b30da67b9c04abca20fa0f655846d2be3b389796b8b443df3b2c60319f6c2199`
  - seed 3 `bfc06f9cf638756a6c2ecbd380928c73c9589585ed927e3e4de3a244378c3224`
  - seed 4 `7e551a92c3f7d7ba1f03eab942e0b6f6d854dda4fd2d25b902fac858391dde34`
- **Code** at commit e9241ad (the commit of this note follows it and changes no code),
  sha256:
  - `tools/run_handover_sim_batch.py` `01b9dec668053c3376995f77cbd60eb0e192db8247d05d92a8854cc40df092f0`
  - `scripts/handover_contract_episode.py` `5b155386cfb089c4a904a46ac7026a06f8814c8d41edc15984f2859cd0bc7c6d`
  - `scripts/handover_commitment.py` `52cc1d0a5fb009999ba3b4cc33775e97e13cf8c60388b2b0bd91cb3acae65eaf`
  - `scripts/handover_turn_sets.py` `19bd92373b6ada4915973960cee9080ce549e00587dcb989bbde933a56c5bbab`
  - `tools/handover_stage4_tables.py` `4572e2bae88f1b9911e41bcf5a09ed4142c8b213b26ea92227f1436b1e099c1f`
  - `tools/handover_stage1_tables.py` `1a91bbc2dfa913e1b904152a4f7760567f16d7862f6b0eaefb095f1095031678`
  - `tools/run_handover_stage4_grid.py` `6de4709a352c08e86c9d886e671f7eade352a1aba9ca9c7e69611fd908e6f45a`
- **Constants:** R014's, unchanged. Five seeds, a quorum of four, −2.0 s, 0.10, the 0.05
  qualification. `dc_G0_max` 0.009 m binds only the monitor candidate, which is not played
  on C.

## What is played, once, after the user answers (R022 to R025)

- **Sets:**
  - C and C_turn (1000 episodes each);
  - C_fast, C_slow, C_slow_limit: C's specs with Stage 2's reaction delay bands [0.0, 0.4],
    [4.5, 6.5] and [6.0, 8.0] s;
  - C_old_trigger: C's specs with the turn on its old trigger.
- **Runs, the same 15 on every set** (`run_handover_stage4_grid.py --confirmation stage1 0`):
  - rule version 2 as it is, and under P0;
  - rule versions 2 to 4 under P-A at 0;
  - `stage1` seeds 0 to 4 under P0 and under P-A at 0.
  - P-M and P-AM are not played on any of them.
  - The tracker's 6 runs for the held-out bands (R024) are replaced by these 15. The readings
    there use only rule version 2 as it is and the method's five seeds; the rest is reported.
- **Commands** (one per set, in this order: C, C_turn, C_fast, C_slow, C_slow_limit,
  C_old_trigger):
  `python3 src/ranger_sim/tools/run_handover_stage4_grid.py --set <set> --confirmation stage1 0
  --open-confirmation --root ~/.ros/handover_results/stage4/confirmation/<set> --jobs 48`
  - A crashed run (rows without run.json) is deleted and re-run whole. No run is repeated for
    its numbers.
- **The readings:**
  `python3 src/ranger_sim/tools/handover_stage4_tables.py --runs <root>/<set> --set <set>
  --method stage1 0 --out <root>/<set>/tables.md --selection <root>/<set>/record.json`.
  - Only the record's `confirmation` and the tables are read.
  - Its selection fields are R014's development rule. On a confirmation set they are not
    read.

## The readings

- **Claim 1 [kin] (P-A, the method)** holds when both of these hold:
  - **the family pass rule passes on C and on C_turn separately** (`confirmation.claim_1`;
    R014's rule, unchanged: each criterion for the mean over the five seeds and at least four
    of five);
  - **the reading is "robust" on each of C_fast, C_slow and C_slow_limit**
    (`confirmation.robust`: Stage 1b's three rules against rule version 2 as it is, each for
    the mean and all seeds but at most one; R014, open item 7).
- **Block 1's failure interpretations, verbatim:** "a fail on C_turn only: the contract does
  not cover the turn it was built for. A fail on C only: the contract costs too much when
  nobody turns. 'Only the rule' exceeding 'only the policy' by more than 0.05: the primary
  difference is reported as a difference on a cohort the policy narrowed, not as a gain."
  - A fail on a delay band is reported as "not robust on <band>: rule <n>".
- **A1 and A3: Block 2, verbatim:**
  - Success criterion: "P0 above rule version 2's violation episodes and `selected_method` at
    or under them; paired gain beyond −2.0 s against every rule version under the same
    mechanism."
  - Failure interpretation: "P0 already passes: the protocol was sufficient and the contract
    is not shown to be needed. Rules under the contract match the policy: the learned part
    did not add to the contract."
  - How they are read:
    - A1 is `confirmation.a1`, the paired primary against rule versions 2, 3 and 4 under P-A
      at 0, with the mean and at least four of five at most −2.0 s.
    - A3 is `confirmation.a3`: P0's family pass rule, and the mean violation episodes of P0
      and of P-A beside rule version 2's as it is. They are read on C and C_turn.
    - No new threshold is written for A3.
- **A2 (reported, as R014's column readings):**
  - deliveries over all episodes;
  - `no_standoff` and aborted counts;
  - the paired delivery outcomes on feasible and on hand-extends feasible episodes, with
    "(q)".
- **C_old_trigger:** the family pass rule's quantities are reported, not a condition (R014,
  open item 3).
- **Not claimed anywhere from these sets:** the monitor, the withdrawal, and "Opsi A" (a
  stated limit, R014).

## The old trigger's delay: the author's choice, against the plan's wording

- The plan (items about open item 3 and 6) and R014 describe the old trigger as "1.0 s after
  the robot first stood still nearby".
- In the training distribution (`handover_env.sample_spec`) that delay is drawn per episode
  from U(0.5, 3.0) s. 1.0 s is the person proxy's default in Gazebo.
- C_old_trigger keeps each spec's own draw. The reason R014 gives for the set is that the law
  is in-distribution for the frozen weights, and the drawn delay is that law.
- This is the author's choice, made before any C data. It is on the list for the user.

## Back to the user before R022

Asked now. Nothing of C, C_turn or the held-out sets is played before the answers.

1. **Should C's single opening be spent on this method?**
   - On D, P0 passes and `stage1` as it is passes.
   - For the frozen method, admission changed no violation episode (above, 5).
   - So Claim 1 on C would most likely read "the hand-mode protocol was sufficient and the
     contract is not shown to be needed" (Block 2).
   - The choices are the user's:
     - open C as frozen;
     - change the method (a family, a margin, a mechanism);
     - add a criterion;
     - or stop before C.
2. **Whether C and C_turn may still be opened once**, given the test incident (R014).
3. **M7:**
   - its size and Gazebo hours;
   - the C2 and Block 4 wording for the monitor;
   - the reach-triggered turn times;
   - whether a monitor-only M7 follows a Claim 1 fail;
   - the noise check: withdrawals in the 250 episodes without a turn (the rules 32 to 105,
     `stage1`'s seeds 14 to 64, over every P-M and P-AM run on D).
4. **Whether G0's own numbers should bind `dc_G0_max`** instead of 0.009 m (only 0.07 m would
   be eligible; the candidate would be P-AM at 0.07).
5. **The old trigger's delay:** the spec's draw (as frozen here), or 1.0 s as the plan's
   text says.
6. **R014's count of 14 runs is now 15** (rule version 2 under P0 added for A3), and the
   held-out bands get the same 15.
