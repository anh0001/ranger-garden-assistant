# C's confirmation (R022 to R025), read by R021 and R021a

Played once, 2026-12-06 09:23 to 10:06 (+09:00), at commit b7ca6a2 (`commit.txt`), by
`launch.sh` (`run.log`, exit 0). 100 runs of 1000 episodes; no partial run, no error. Tables
and records rendered only after all 100 `run.json` existed, with R021's commands. C and C_turn
are opened once after the freeze, preceded by the test incident's 12 plays of episode 0 by a
unit test (R014, item 5; unread). Everything in the kinematic simulator [kin].

## Claim 1 [kin], with A3 in the same sentence

**Claim 1 holds, and A3 reads that the contract is not shown to be needed.**

- The family pass rule passes on C and on C_turn separately (every criterion for the mean
  and 5 of 5 seeds).
- The reading is "robust" on each of C_fast, C_slow and C_slow_limit (Stage 1b's three rules,
  5 of 5 each).
- P0 passes the family pass rule on C and on C_turn too, with the same mean violation
  episodes as P-A (C 1.2, C_turn 4.8). Block 2's pre-stated reading applies: "P0 already
  passes: the protocol was sufficient and the contract is not shown to be needed."

| set | `stopped` (rule 2) | violation ep. (rule 2) | primary vs rule 2 | same contract | success | passes |
|---|---|---|---|---|---|---|
| C | 0.2 (4) | 1.2 (6) | −6.90 s | −6.93 s | −0.0141 | 5/5 |
| C_turn | 1.0 (13) | 4.8 (26) | −24.3 s | −24.4 s | +0.0332 | 5/5 |

Robust (primary / success / `stopped`, against rule version 2 as it is):

| set | rule 1 | rule 2 | rule 3 | robust |
|---|---|---|---|---|
| C_fast | −7.77 s, 5/5 | −0.0111, 5/5 | 0.2, 5/5 | yes |
| C_slow | −4.78 s, 5/5 | −0.0338, 5/5 | 0, 5/5 | yes |
| C_slow_limit | −3.80 s, 5/5 | −0.0495, 5/5 | 0, 5/5 | yes |

## A1 (Block 2)

The paired primary under the same contract, the mean and seeds at most −2.0 s:

| set | rule 2 | rule 3 | rule 4 |
|---|---|---|---|
| C | −6.93 s, 5/5 | −4.25 s, 5/5 | −4.49 s, 5/5 |
| C_turn | −24.4 s, 5/5 | −20.7 s, 5/5 | −21.2 s, 5/5 |

A1 holds on both sets. So the second failure clause of Block 2 ("rules under the contract
match the policy") does not apply: the learned part adds beyond the contract.

## `stage1` as it is (R021a, reported only)

| set | `stopped` | violation ep. | primary | success | passes |
|---|---|---|---|---|---|
| C | 0.2 | 1.4 | −7.12 s | −0.0013 | 5/5 |
| C_turn | 2.4 | 6.6 | −24.4 s | +0.0654 | 5/5 |

- It passes on both sets. R021a's written reading: "the protocol is not shown to be needed on
  C" and "the protocol is not shown to be needed on C_turn".
- Reported: on C_turn the protocol (P0, P-A) lowers `stopped` from 2.4 to 1.0 and violation
  episodes from 6.6 to 4.8. It costs success: from +0.0654 to +0.0332 against rule version 2.

## Reported only

- **C_old_trigger:** the method has `stopped` 0 and violation episodes 0 (rule version 2: 1
  and 1); primary −6.79 s; success −0.0167; the quantities of the family pass rule all hold,
  5/5.
- **Admission acted on violation episodes only on C_fast:** P0 1.8, P-A 1.2. On every other
  set P0 and P-A have the same mean violation episodes.
- **"(q)" (Block 1's reading, verbatim):** "'Only the rule' exceeding 'only the policy' by
  more than 0.05: the primary difference is reported as a difference on a cohort the policy
  narrowed, not as a gain."
  - Seeds 1 and 4 of the method (and of P0) carry it on C_slow and C_slow_limit.
  - So "robust" on those two bands is worded with it: the primary of seeds 1 and 4 there is
    "a difference on a cohort the decider narrowed", not a gain.
  - R014's column reading: "(q)" "changes how a primary is worded wherever it is reported;
    it moves no selection". R021 makes "robust" Stage 1b's three rules only.
  - **The author's reading, not a pre-stated one:** "(q)" changes the wording of "robust"
    and not its verdict. It sits on 2 of 5 seeds, while rule 1 allows one seed out; were it
    a condition, rule 1 would fail on C_slow and C_slow_limit.
- **A2:**
  - Deliveries over all episodes and the paired delivery outcomes are in the tables (the
    columns "deliveries / all", "only mine / only rule2").
  - The `no_standoff` and aborted counts are not columns of the tables. R021 reads only the
    tables and the records, so they are not read here.

## Files

`<set>/tables.md` and `<set>/record.json` for the six sets. Short sha256:

| set | `tables.md` | `record.json` |
|---|---|---|
| C | a76a23e4b05b585f | fca810fe3d2c7855 |
| C_turn | 63b0cd6f52cf26f0 | 22399c433fabaedd |
| C_fast | 1d61d35221f81073 | 29c159a3302d63e4 |
| C_slow | 96b022213fc3866e | 5c99549527588bbb |
| C_slow_limit | aab9a0f620f5fbe0 | c1d54667288e7d32 |
| C_old_trigger | 269f3896e48012b5 | 33c36266d9f39dd0 |

## What follows (R021a)

Claim 1 holds, so R026 is written and checksummed before any Gazebo episode, and it is
confirmed that no real base is bridged.
