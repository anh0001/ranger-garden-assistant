# R043 (2026-12-08): closing note for the Stage 4 experiment plan

Status: a dated note. Nothing was played for it. It reads rows already played and the notes
already frozen. Part A's stopped runs (R028, R029) were not opened. No frozen or checksummed
note is edited by it; where it corrects one, the correction is here.

User decision, 2026-12-08, after the tribunal's round on what was still open: "ok do as
suggested" (write the closing note with a claims ledger; run the two added tests). The archive
of the raw results and the uncommitted `.gitignore` are left to the user (section 8).

The experimental part of the plan is finished. No further experiment on this scene is planned.
What remains is R038 (figures), the open items of R039 (citations) and the writing.

## 1. Final status of every run

Failures and stops are results and stay in the record as they are.

| Milestone | Runs | Final status |
|---|---|---|
| M0 build | R001 to R005b, R005d | done |
| M0 build | R005c | **partial in the tracker, closed as it is**: M7's launch used `--mechanism P-A` and `P-AM` in Gazebo, so those were built by R026's build; whether P0 and the held-out set exist as Gazebo options was not checked for this note, and no run needed them |
| M1 gate G0 | R006 to R010 | **G0 failed** (hard failure, both routes) |
| M1 gate G0b | R033, R034 | **G0b failed** (episode 4 never reached the delivery) |
| M1 deviation | R035 (D1) | episode 4 alone met every condition on its second run; G0b stays failed; claims resting on D1 carry its name |
| M2 calibration | R010a, R011 | **failed** (15 of 16; one clearance) |
| M2 calibration | R036, R011b | **not passed** (11 of 12 cells). No [kin] claim about the withdrawal |
| M2 scope | R037 | C1 is [kin] only for P0 and P-A; monitor and withdrawal claims from Gazebo |
| M3 development | R011a, R012, R013 | done, no gate |
| M4 selection on D | R014 to R018 | done: `stage1`, P-A, `m_park` 0 selected; P0 passes too |
| M4 training | R019, R020 | **not taken** (a frozen family passed) |
| M5 freeze | R021, R021a | done |
| M6 confirmation | R022 (C), R023 (C_turn), R024 (three bands), R025 | done, each played once |
| M7 transfer | R026 | pre-stated, frozen |
| M7 Part A | R027, R028, R029; R030 Part A | **stopped before reading** (R028: 3 void, limit 2). The stop is the result (user, 2026-12-08). R028/ and R029/ unread |
| M7 Part B | R027, R031, R032; R030 Part B | done, read once |
| M7 after | R040 | done (erratum: 36 pairs, not 39) |
| M7 after | R041 | **not run** (draft, never frozen) |
| M7 after | R042, R043 | done (notes) |
| M8 | R038 | to do |
| M8 | R039 | partial |

## 2. Claims ledger

Each sentence the paper may print, with its kind and its run. Kinds: **confirmatory** (the
criterion was fixed before the rows were read), **amendment** (fixed in a dated amendment or
deviation before the rows were read), **post hoc** (made after the results were seen; no
criterion; descriptive only). [kin] = kinematic simulator, [gz] = Gazebo. Everything is
simulation with a scripted person.

| # | Sentence | Kind | Run |
|---|---|---|---|
| 1 | On set C the frozen `stage1` policy under P-A at 0 meets the family pass rule against rule 2 as it is: `stopped` 0.2 against 4, violation episodes 1.2 against 6, primary −6.9 s, success on feasible −0.014, 5 of 5 seeds. [kin] | confirmatory | R022 |
| 2 | On set C_turn the same: `stopped` 1.0 against 13, violation episodes 4.8 against 26, primary −24.3 s, success +0.033, 5 of 5 seeds. [kin] | confirmatory | R023 |
| 3 | The result is "robust" on the three bands C_fast, C_slow, C_slow_limit (primary −7.77, −4.78, −3.80 s; "(q)" on seeds 1 and 4 for the two slow bands). [kin] | confirmatory | R024 |
| 4 | The commitment contract is not shown to be needed: the policy under P0 passes with the same violation episodes as under P-A, and the policy as it is passes too. [kin] | confirmatory (reading A3) and amendment (R021a: `stage1` as it is, reported only) | R022, R023 |
| 5 | In Gazebo the policy under P-AM at 0.07 improves the primary against rule 2 as it is by 62.3 s on 36 pairs, against a pre-stated bar of 31.74 s: "transfers in full". [gz] | confirmatory | R030 Part B; pair count corrected in R040 |
| 6 | The second transfer statement (against rule 2 under P-AM) is the same comparison: rule 2 under P-AM differs from rule 2 as it is by 0.044 s with 0 withdrawals. [gz] | post hoc | R040 |
| 7 | The monitor was not exercised in Gazebo's transfer runs (0 requests, 0 false alarms); the only evidence that a withdrawal works is the scripted gate, which failed twice (G0, G0b) and whose one missing episode was met under deviation D1. [gz] | confirmatory | R030 Part B; R007, R008, R034, R035 |
| 8 | Nothing is stated about the selected method (P-A) in Gazebo: Part A stopped before reading. | confirmatory (the stop rule) | R030 Part A |
| 9 | No [kin] claim about the withdrawal: the calibration failed and its correction did not pass. | confirmatory | R011, R011b |
| 10 | The Gazebo difference is carried by one turning person: static 16 pairs −11.3 s, turning 20 pairs −103.2 s. [gz] | post hoc | R040 |
| 11 | The policy's gain in time outside the limit is about its gain in delivery time: on C_turn −24.3 s against −28.2 s; on C −6.9 s against −11.8 s. [kin] | post hoc | R042 |
| 12 | The policy's share of the delivery outside the limit is lower than rule 2's on C_turn (0.46 against 0.52) and higher on C (0.53 against 0.43). At initial facings under 30 degrees with no turn it is outside the limit for the whole delivery. [kin] | post hoc | R042 |
| 13 | The gain is concentrated at initial facings under 30 degrees. Between 30 and 60 degrees with positive turns the policy is 2.1 s worse than rules 3 and 4 under P-A. Between 60 and 90 degrees there is no gain. [kin] | post hoc | R042 |
| 14 | Whether the gain depends on the turn's side at low facings is not tested and not testable in this scene. | limit | R042 |
| 15 | The policy re-chooses on set C without losing delivery time (section 3). [kin] | post hoc | R043 |
| 16 | The 70-degree limit comes from a conversation study with 9 seated participants and no handover; no result here says anything about comfort, visibility or preference. | limit | R039 |

Sentences 1 to 3 are the locked primary and are printed as the pre-stated measure. Sentences 11
to 13 and 15 are printed beside them, labelled descriptive, never in their place.

**Not to be printed:** that the contract improves or secures anything or that its benefit
transfers; that the monitor or recovery was shown; "no re-choice", "an avoided re-choice" or
"better placed" as the policy's mechanism; "beats the rules" without sentence 13; the Gazebo
62 s as an effect size; that the gain is independent of the turn's side; any reading of the
primary as comfort, visibility or preference; "novel", "first", "safe"; any human-participant
or physical-robot wording.

## 3. The `rechoices` column (post hoc)

Source: `R043_rechoices.py`, output `R043_rechoices.md`. The column is "TRANSIT entries − 1"
(`handover_recorder.py`; counted in `handover_metrics.py`).

**The two simulators agree on the same keys.** For `stage1_seed0` under P-AM at 0.07, the
[kin] reference rows and [gz] R032 were compared on 57 keys (R032's void key (22, 0) dropped).
Outcome and re-choice count are identical on all 57: 42 handovers with 0, 8 set-downs with 3,
7 timeouts with 0.

**On set C the policy re-chooses, and its delivery is not longer for it.** [kin], `stage1`
under P-A at 0, initial facing under 30 degrees, no turn, delivered hand-extends rows, five
seeds:

| re-choices | rows per seed | delivery window (s) | abs. offer bearing (deg) |
|---|---|---|---|
| 0 | 71, 26, 88, 56, 57 | 27.3 | 90 |
| 1 | 17, 25, 12, 45, 26 | 27.1 | 90 |
| 2 | 35, 77, 22, 26, 45 | 28.0 | 90 |

All of these rows are handovers. The share of rows with a re-choice differs a great deal
between seeds. Rule 2 as it is shows 0 re-choices on its 129 rows there (window 51.1 s). With
a positive turn, rule 2's rows with one re-choice have a window of 113.7 s on C and 100.4 s on
C_turn, against 53.3 s and 48.2 s with none.

What this does and does not show:

- The difference between "0.85 re-choices" (set C, low facing) and "0 re-choices" (the transfer
  keys) is a difference between sets of persons, not between simulators.
- The 0.85 is not a mixture of persons who do and do not extend a hand: every row is a
  hand-extends handover.
- Why the policy re-enters transit on these rows, and why it costs no time, is **not known**.
  It was not examined further.
- A re-choice goes with a window about 50 to 60 s longer for rule 2 in these cells. It does not
  follow that the policy's shorter delivery is caused by avoiding re-choices: at low facing
  with no turn rule 2 never re-chooses and is still about 24 s slower.

## 4. Corrections to earlier statements

- **R042, section 2, the dissent.** The tribunal's Transfer member withdrew the dissent on
  2026-12-08 after the count (9 of 355) was known. No member now asks for the reversed-turn set
  to be played. R042's text is left as written.
- **The coordinator's statement on 2026-12-08 that the re-choices figure "does not fit" the
  Gazebo reading** was wrong: it compared different sets of persons (section 3).
- **"Every delivered R032 row shows 0 re-choices"** holds for the 42 handovers only; the 8
  set-downs show 3, in both simulators.
- **"The 30 to 60 band holds for both signs"** (said of R040's split) holds against rule 2 only
  (ledger sentence 13; already in R042).
- **A mechanism sentence proposed in the tribunal** ("a shorter approach and an avoided
  re-choice") is not supported in its second half (section 3). What is observed: at low facing
  the policy stands at bearing 90 and its delivery window is shorter. The cause was not
  isolated.

Reported by the tribunal's Transfer member from the same two files, **not verified here**:
[gz] delivery windows at bearing 90 about 4 s shorter than [kin] on the 8 static keys at facing
0 and 30; at the turn time of 30.0 s the offer bearing is 44.2 in [kin] and about 90 in [gz],
with the primary still agreeing (19.35 against 19.3 s).

## 5. The two added tests

Run on 2026-12-08 with `HEAD` at `817f20f` (`src/` as committed in `337aa4f`):

```
source /opt/ros/humble/setup.bash; source install/setup.bash
python3 -m pytest src/ranger_sim/test/test_pick_place_scenes.py -v -p no:cacheprovider
```

Result: 59 passed, 1 warning (from `xacro`), in 3.20 s; the output is `R043_tests.txt`. The two
tests added by `337aa4f`, `test_gazebo_launch_defaults_to_the_small_house_world` and
`test_spawn_robot_defaults_to_the_small_house_world_name`, passed. They are unit tests of the
scene configuration; no simulator was started.

## 6. Checksum pass

On 2026-12-08, before this note's commit, `sha256sum -c` reports every file OK for:
`G0_PRESTATED`, `G0B_PRESTATED`, `G0B_DEVIATION_D1`, `R010A_PRESTATED`, `R011B_PRESTATED`,
`R014_PRESTATED`, `R021_FROZEN`, `R021A_AMENDMENT`, `R026_PRESTATED`, `R026_FOLLOWUP`,
`R026_FOLLOWUP_CODE` (191 files, run from the repository root; each also identical to its copy
in `HEAD`), `R042_NOTE`. `R040_NOTE.sha256` fails on its two `~/` lines as R042 section 6
describes; its hashes are verified through `R042_NOTE.sha256`.

## 7. The weights and the software environment

- **Weights.** Already on record: `R026_FOLLOWUP.md` gives the sha256 of
  `transfer/weights/stage1_seed0.npz` (`f0df220f…abe73`), and `R021_FROZEN.md` gives the five
  seeds'. Hashed again today: the same value.
- **Software environment.** No note recorded it at the time of the runs. Read from this machine
  on 2026-12-08, **after** the runs, so it is the environment now and only presumed to be the
  environment then: Ubuntu 22.04.5 LTS; Python 3.10.12; `ros-humble-ros-base`
  0.10.0-1jammy.20250618.005618; `ros-humble-navigation2` 1.1.20-1jammy.20260425.084326;
  `ros-humble-moveit` 2.5.9-1jammy.20260326.040749; `ros-humble-ros-gz-sim`
  0.244.23-1jammy.20260325.220741; `libignition-gazebo6` 6.16.0-2~jammy; numpy 1.21.5;
  casadi 3.8.2. The submodules' commits at the time are in `R026_FOLLOWUP_SUBMODULES.txt`.

## 8. Left open, and whose it is

- **The raw results are not archived.** `~/.ros/handover_results/stage4` (about 149 MB) is on
  one disk, outside git, with no checksum over the whole. An archive with a checksum, with
  copies off this disk, is recommended. Whether R028/ and R029/ go into it is the user's
  decision: hashing their files does not read their rows, but it opens folders that the
  standing rule keeps closed. Nothing was archived.
- **`.gitignore` and `CLAUDE.md` are modified and uncommitted.** Neither is in the code
  manifest or read by any run. The `.gitignore` change adds `docs/` to the ignore list, which
  is where the project keeps its documentation. The user's decision.
- **Nothing is pushed.** The record exists on one machine.
- **R038** (figures): only from rows the ledger names. **R039**: one citation's pages are not
  verified; no citation enters paper text on that file's word alone.

## 9. Outside this project

Each of these would be a new study with its own pre-stated note. None is planned.

- A scene whose chair turns with the person, or is symmetric, with the turn's side drawn in
  training (ledger sentence 14).
- A person behaviour that makes a chosen standoff not free, so that the monitor fires
  (sentence 7).
- A hand-written rule "near side when a hand is out" as a further non-learning reference, on
  fresh seeds.
- A study with people comparing the quick side offer with the slower offer nearer the front
  (sentence 16). Any work on a physical robot needs explicit human confirmation first.
