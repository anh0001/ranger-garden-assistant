# R040: after Part B, a correction, the record, and descriptive splits (2026-12-08)

Written 2026-12-08, after R030 Part B was read (2026-12-07 12:31) and after two rounds of the
review group ("Research Tribunal", six reviewers, 2026-12-07 and 2026-12-08). Simulation
only. Its checksum is in `R040_NOTE.sha256`.

## What this is, and what it is not

- It **corrects one number in the tracker's wording** and **records** what was missing
  beside Part B's output.
- It **reports descriptive splits of rows already played**. They have no criterion and no
  verdict, and they were chosen after Part B's numbers were known.
- It **changes no reading**. `R026_PRESTATED.md`, `R026_FOLLOWUP.md`, `R021_FROZEN.md`,
  `transfer/R030_B.md`, `transfer/R030_B.json` and their checksums are untouched. Part B
  reads as recorded: both statements "transfers in full", the monitor "not exercised".
- No new episode was played for this note. `transfer/R028/` and `transfer/R029/` were not
  opened.

## Whose choices these are

- **The user's (2026-12-08):** Part A keeps its stop as the stated result, with no
  deviation to read it. The other job on the GPU is not moved or changed. "Do as
  recommended": this note, the citation check (R039) and the pre-stated check of the turn's
  direction (R041, a draft until the user approves it).
- **The reviewers':** the observations in "What the splits show" were first made by them
  from the rows; each number below was recomputed by the script named in "The script".
- **The author's:** the wording, the bands of the initial facing (0 to 30, 30 to 60, 60 to
  90 degrees), and what is listed as not shown.

## Part A (R027 to R029): the stop stands

The pre-stated gate stopped Part A before reading: R028 has 3 void episodes, over the
limit of 2 (`transfer/R030_A_gate.log`). The user decided on 2026-12-08 that **the stop is
the result**. No row of R028 or R029 is read, the limit is not changed, and no void key is
played again. A paper states it as: "the pre-stated gate stopped Part A before reading
(3 void episodes in one decider's 58, limit 2)". The selected method (`stage1`, P-A,
`m_park` 0) therefore has no Gazebo reading.

The reviewers' reason not to read it by a deviation, recorded: it would no longer be
blind. [kin] gives R032 the same outcomes as R029, and R027 is shared with Part B and is
read.

## Correction: the paired primary rests on 36 pairs, not 39

The tracker's R030 row says "(39 pairs)" beside the two paired primaries. **39 is the
denominator of the paired delivery outcomes** (feasible hand-extends keys both deciders
played). The paired primary is a mean over the pairs **both deciders delivered**: 36
(0.923 × 39). The three other keys are (33, 0), (33, 2), (33, 3): R032 delivered them and
the references ended `no_standoff`.

The values do not change: R032 − R027 −62.349 s and R032 − R031 −62.305 s, recomputed here
on 36 pairs with the frozen tools' own functions.

## The record that was missing beside Part B

- **The command** of 2026-12-07 12:31, with `T=~/.ros/handover_results/stage4/transfer`,
  from the repository root:
  `python3 src/ranger_sim/tools/handover_transfer_tables.py --part B --gz R027=$T/R027 --gz R031=$T/R031 --gz R032=$T/R032 --kin $T/kin --out $T/R030_B.md --json $T/R030_B.json > $T/R030_B_gate.log 2>&1`
  (exit 0). `R030_B_gate.log` is empty because the tool wrote to `--out`.
- **The three uncommitted files** under every run of M7 (`worktree.txt` in each run's
  folder): `src/ranger_sim/launch/gazebo.launch.py`, `src/ranger_sim/launch/spawn_robot.launch.py`,
  `src/ranger_sim/test/test_pick_place_scenes.py`. Their diff against HEAD changes the
  default world of the two launch files to the small house and adds two unit tests. They
  are **in the code manifest as they ran** (`R026_FOLLOWUP_CODE.sha256` lines 50, 59, 147:
  `4f27a64c…`, `aae96db9…`, `86c0d167…`, equal to today's files; `sha256sum -c` of the
  whole manifest passes today, 191 of 191). So the manifest, not a commit, names the code
  of R027 to R032. Their diff against HEAD is saved as `R040_UNCOMMITTED_FILES.patch`
  (checksum in `R040_NOTE.sha256`), so that commit 6afcd0c plus this patch still gives
  that code after later builds change other files of the manifest. They are still
  uncommitted: committing them is the user's choice.
- **The [kin] bar** (−31.74 s) was played on commit 6ad9978; cc28c65 then changed
  `handover_withdrawal.py`. A reviewer read the diff: a poll counter and one log line in
  the Gazebo node; the kinematic batch does not load that script. The bar is unaffected.

## What the two statements of Part B are

**One comparison, counted twice.** Rule 2 under P-AM (R031) requested no withdrawal and
equals rule 2 as it is (R027) to −0.044 s on the same 36 pairs. So "the improvement
transfers" (R032 − R027) and "the learned advantage transfers" (R032 − R031) both measure
`stage1` seed 0 against rule 2. Neither says anything about the contract.

| comparison | group | pairs | paired primary (s) | least, greatest (s) |
|---|---|---|---|---|
| R032 − R027 | all | 36 | −62.349 | −113.50, 4.40 |
| R032 − R027 | static (ids 0 to 31) | 16 | −11.265 | −36.54, 4.40 |
| R032 − R027 | turning (ids 32 to 39) | 20 | −103.216 | −113.50, −91.09 |
| R032 − R031 | all | 36 | −62.305 | −112.20, 3.50 |
| R032 − R031 | static | 16 | −11.860 | −35.20, 3.50 |
| R032 − R031 | turning | 20 | −102.661 | −112.20, −91.20 |
| R031 − R027 | all | 36 | −0.044 | −5.35, 5.45 |

The 20 turning pairs are 7 conditions (ids 32 and 34 to 39), all of them id 32's person
(facing 0, left hand) turned by +0.8 rad, at most 3 repetitions each, one policy seed, one
Gazebo batch seed. Id 33 gives no pair (rule 2 ends `no_standoff`).

## What the splits show

### Why rule 2 pays about 113 s in a turning episode [gz]

It is not a timeout. Every delivered turning row of R027 ends in a handover after exactly
one re-choice. Rule 2 first stands on the side the person faces away from after the turn
(static facing 0: offer bearing −60 to −57 degrees); the person turns by +0.8 rad; rule 2
re-chooses and drives round to bearing +60, inside the delivery radius. Its delivery
window grows from 56 s to 127 s, of which 113 s are outside the limit.

| run | group | rows | re-choices | offer bearing (deg) | outside 70 (s) | window (s) | share outside |
|---|---|---|---|---|---|---|---|
| R027 | static, facing 0 | 4 | 0 | −60 to −57 | 40.2 | 56.4 | 0.71 |
| R027 | static, facing 30 | 4 | 0 | −90 | 54.2 | 54.2 | 1.00 |
| R027 | static, facing 60 | 4 | 0 | 31 to 35 | 1.5 | 28.4 | 0.05 |
| R027 | static, facing 90 | 4 | 0 | 0 | 0.0 | 29.9 | 0.00 |
| R027 | turning | 20 | 1 | 60 | 112.9 | 127.1 | 0.89 |
| R032 | static, facing 0 | 4 | 0 | 90 | 23.0 | 23.0 | 1.00 |
| R032 | static, facing 30 | 4 | 0 | 90 | 22.4 | 22.4 | 1.00 |
| R032 | static, facing 60 | 4 | 0 | 58 to 60 | 5.3 | 24.9 | 0.21 |
| R032 | static, facing 90 | 4 | 0 | 0 to 35 | 0.0 | 29.1 | 0.00 |
| R032 | turning | 23 | 0 | 41 to 90 | 9.5 | 22.4 | 0.43 |

(R031's rows equal R027's to within 3 s per group; they are in the script's output.)

### The policy's gain at facing 0 and 30 is a shorter delivery, not more time in view [gz]

At facing 0 and 30 the policy stands at bearing 90 and is **outside the limit for the
whole delivery** (share 1.00; 23.0 of 23.0 s). Its primary is lower than rule 2's there
only because its delivery lasts about 23 s and rule 2's about 55 s. At facing 60 the policy
is worse than rule 2 (5.3 s against 1.5 s). At facing 90 both are 0.

In the turning rows the policy never re-chooses. Its time outside the limit grows with the
turn's lateness, up to the whole delivery when the turn comes at or after the release:

| id (turn after AWAY) | R027 outside / window (s) | R032 outside / window (s) | R032 offer bearing (deg) |
|---|---|---|---|
| 34 (3.3 s) | 115.1 / 129.1 | 2.3 / 23.9 | 44.3 |
| 35 (10 s) | 112.3 / 126.3 | 2.2 / 23.5 | 44.2 |
| 36 (16.7 s) | 112.0 / 125.8 | 5.9 / 22.6 | 44.1 |
| 37 (23.3 s) | 113.9 / 127.3 | 11.2 / 21.7 | 44.2 |
| 38 (30 s) | 113.0 / 129.7 | 19.3 / 19.6 | 90.1 |
| 39 (36.7 s) | 111.4 / 125.5 | 19.5 / 19.5 | 90.1 |

The offer bearing 44 is 90 less the turn (45.8 degrees): the policy stood where it would
have stood without a turn, and the turn brought the person round towards it.

### Why the monitor could not fire [gz]

`valid()` of `handover_commitment.py` is "the standoff is free" and "the park pose keeps
`m_park`". The facing is in neither. In R032 the turns of ids 36 and 37 fall inside the
delivery (for example `episode_36_r2.log`: TRANSIT to OFFER 21.7 s, to RELEASE 33.9 s,
"monitor: 234 polls in delivery 1", no request). So a person who only turns cannot make
the monitor request a withdrawal, on this set or on a new one with later turns. A
condition that exercises it needs a person who moves into the standoff or the park pose:
a behaviour the person script does not have.

### The turn's direction in the kinematic sets [kin]

The sign of the turn is **not drawn**. `handover_env._facing_change` returns `+size` when
the final facing stays under the range's upper end (90 degrees); `-size` when it does not
but stays above the lower end (0); and otherwise a turn to the farther end of the range.
This holds in training, D, C and C_turn alike. The facing range is 0 to 90 degrees. On C_turn
(R023's rows, 1000 episodes, all turning): 587 positive turns from initial facings 0 to
63 degrees; 413 negative turns from 46 to 90 degrees. No episode has a negative turn from
a facing under 46 degrees.

`stage1` under P-A at 0, paired primary, five seeds:

| against | sign | pairs per seed | per seed (s) | mean (s) |
|---|---|---|---|---|
| rule 2 as it is | all | 425, 422, 413, 424, 412 | −24.08, −24.61, −22.84, −24.89, −25.26 | −24.33 |
| rule 2 as it is | positive | 263, 260, 251, 262, 250 | −36.21, −36.68, −34.76, −36.57, −39.00 | −36.64 |
| rule 2 as it is | negative | 162 each | −4.39, −5.24, −4.37, −5.99, −4.07 | −4.81 |
| rule 3, P-A | positive | 257, 254, 245, 256, 244 | −30.89, −31.31, −29.14, −31.25, −33.47 | −31.21 |
| rule 3, P-A | negative | 162 each | −3.97, −4.83, −3.95, −5.57, −3.65 | −4.39 |
| rule 4, P-A | positive | 257, 254, 245, 256, 244 | −31.46, −31.89, −29.74, −31.82, −34.07 | −31.80 |
| rule 4, P-A | negative | 162 each | −4.43, −5.29, −4.41, −6.03, −4.11 | −4.85 |

**The sign is confounded with the initial facing**, so this split alone does not say the
gain depends on the turn's side. Within bands of the initial facing, against rule 2 as it
is (mean over seeds):

| initial facing (deg) | sign | pairs per seed | paired primary (s) | policy's own (s) | rule 2's own (s) |
|---|---|---|---|---|---|
| 0 to 30 | positive | 177, 176, 165, 176, 176 | −48.28 | 15.20 | 63.48 |
| 30 to 60 | positive | 83, 82, 83, 83, 71 | −12.86 | 7.68 | 20.54 |
| 30 to 60 | negative | 43 each | −19.05 | 18.51 | 37.56 |
| 60 to 90 | positive | 3, 2, 3, 3, 3 | 2.45 | 3.99 | 1.54 |
| 60 to 90 | negative | 119 each | 0.33 | 11.93 | 11.60 |

- In the one band with both signs (30 to 60), the gain is there for both, and larger for
  negative turns.
- The gain lives at low initial facings (0 to 30: −48 s), where only positive turns exist.
- At 60 to 90 there is no gain.

So the kinematic rows neither confirm nor refute the "lucky side" suspicion where it
matters: **a negative turn from a low facing was never played**, in training or in any
set. R041 is the check of that case.

## What is not shown (for any paper text)

- Nothing about the contract: [kin] reads "not shown to be needed" (R022, R023), and in
  Gazebo the mechanism changed no outcome.
- Nothing about the monitor in Gazebo beyond G0, G0b (both failed) and D1.
- No Gazebo reading of the selected method (Part A's stop).
- The Gazebo −62.3 s is not an effect size: it is 20 pairs of one person and one turn
  direction plus 16 static pairs. The effect size on a turning set is the kinematic one
  (−24.3 s against rule 2, −20.7 s and −21.2 s against rules 3 and 4), within the
  training law of the turn's sign.
- The primary is "the time the base is outside a 70-degree limit about the scripted
  person's facing during the delivery". It is not a measure of comfort, preference or
  safety; where the policy wins at facing 0 and 30 it is by a shorter delivery while out of
  that limit throughout. What the 70 degrees rest on is asked in R039.
- Gazebo and the kinematic simulator share the scripted person and the decision code, and
  the measured person equals the true one (no perception fault in any row). "Reproduces in
  Gazebo" is the wording; not sim-to-real.

## Gazebo startup under the GPU load

From `run_parts.log`: 30, 36 and 24 failed bringup attempts in R027, R031, R032 (58 keys
each, at most two attempts per start of a key; the tracker's "bringup retries"), spread
over the conditions, with two signatures ("controllers not ready"; "grasp_manager could
not detach every object at startup"), while another job held the GPU at 100 %
(`R026_FOLLOWUP.md`, risks). The rate per startup was not computed here. With failures
this frequent, the 1 to 3 void keys per run that M7 saw are what to expect again. The other job stays (the user, 2026-12-08). So before any new Gazebo
run: the startup failure rate is measured under that load by launches that play no scored
episode, and the retries per key are fixed from it in that run's own pre-stated note. This
reaches back to nothing: R028's 3 void and Part A's stop stay as written.

## The script

`~/.ros/handover_results/stage4/followup_20261208/descriptive_split.py` (reads only;
imports the frozen `handover_transfer_tables.py` and `handover_stage4_tables.py` for the
final rows, void keys, feasibility and the primary's pairs) and its output
`descriptive_split.md`, run 2026-12-08 from the repository root at HEAD f1ee5d9 with the
code manifest's files. Their checksums are in `R040_NOTE.sha256`.

## Order from here

1. R039: the reviewer's citations and what the 70-degree limit rests on (no run).
2. R041: the turn's direction, [kin], pre-stated; a draft until the user approves it.
3. No Gazebo run before R041 is read, and none before the startup rate is measured.
