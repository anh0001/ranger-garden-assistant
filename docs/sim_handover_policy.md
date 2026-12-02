# Handover study, Stage 1: a kinematic simulator, its fidelity gate and a learned standoff policy

Stages 0 and 0.5 ([`sim_handover_baseline.md`](sim_handover_baseline.md)) measured rule
versions 1 and 2 in Gazebo, at about four minutes per episode. Stage 1 runs no Gazebo. It
builds a fast, pure-Python episode simulator from the existing handover code, checks it
against the 204 final Gazebo rows before anything is trained on it, adds an observable
"occupied" cue to the scripted person and rule versions 3 and 4 as comparison baselines,
trains a MaskablePPO policy for the standoff choice, the re-choice and the wait-or-go
decision, evaluates it against all four rule versions in the locked metrics, and exports it to
a NumPy file the Gazebo baseline can load (`policy_weights:=`, Stage 2).

**Every result below is a result in the kinematic simulator.** Nothing here is a Gazebo or a
real-robot result, and nothing here commands hardware: the simulator, the training and the
evaluation are plain Python processes that open no ROS topic.

The plan is `.claude/PRPs/plans/completed/sim-handover-policy-stage1.plan.md`; the
implementation report is `.claude/PRPs/reports/sim-handover-policy-stage1-report.md`.
[Stage 1b](#stage-1b-the-evaluation-fixed-then-retrained-and-re-evaluated) (2026-11-28) fixes
the evaluation (a new primary measure, an agreeing test set A, a relative stop rule, the causes
of the stops and missing routes), retrains and re-evaluates; its plan is
`.claude/PRPs/plans/completed/sim-handover-policy-stage1b.plan.md`, its report
`.claude/PRPs/reports/sim-handover-policy-stage1b-report.md`.

## The locked thresholds

The user locked the minimum meaningful differences on 2026-11-27
([`sim_handover_baseline.md`](sim_handover_baseline.md#locked-minimum-meaningful-differences-user-2026-11-27)):
the primary measure is `time_outside_70_sec` in the hand-extends conditions (2 s); the success
rate on feasible episodes is a non-inferiority condition only (at most 0.10 below rule
version 2). `analyze_handover_results.py` prints them (`LOCKED`).

On 2026-11-28 the user changed three of them for Stage 1b (locked; `LOCKED_1B`,
`--stage1b`): the primary measure is `delivery_outside_70_sec` (below), threshold 2 s, with
`time_outside_70_sec` kept as a secondary metric; set A uses the occupied flag that agrees with
the hand (the disagreeing half is a stress set outside the verdict); and a policy may not have
more `stopped` episodes than rule version 2 on the same set.

## The simulator (`scripts/handover_episode.py`)

One episode of `handover_baseline.py` (AWAY, TRANSIT, APPROACH, OFFER or PLACE, WAIT,
RELEASE, RETREAT) on a clock of 0.05 s, the person's and the recorder's 20 Hz and the
baseline's poll. It **models time, not dynamics**:

- the base moves as `pick_place_demo`'s scripted pose controller drives it (turn in place,
  then each body axis saturated on its own), clamped by the governed gate at the requested
  speed scale (0.26 m/s, 0.5 rad/s × the scale);
- the whole-body MPC is a duration and a park pose;
- the person is `PersonScript` (`scripts/handover_person.py`, moved out of `person_proxy.py`
  unchanged), measured through `FaultInjector`;
- the row is `EpisodeMetrics`' (`scripts/handover_metrics.py`, moved out of
  `handover_recorder.py` unchanged): the recorder's columns and definitions.

The measured person goes to the decisions and the speed scale, the true one to the metrics.
`KinematicEpisode.steps()` is a generator of decision points; `run_episode()` answers them
with any `Decisions` object, in `handover_baseline.py`'s call order. The pick is not simulated
(the clock starts at AWAY; the metrics window opens at TRANSIT).

**Hard limits are outcomes only.** On every tick of a scripted leg or of the MPC's move whose
measured footprint clearance is under `stop_distance` the base stands (Stage 1b; Stage 1 ended
the leg at the first such tick); a leg that has not arrived by its drive timeout (90 s) fails,
and the episode ends `stopped` when the safety state is a stop. The height cap, the watchdog, the jump hold and the scan check are not modelled; the
TCP columns (`viol_height_cap_sec`, `min_tcp_torso_clearance_m`, `viol_tcp_contact_sec`),
`scan_stops` and the fault columns stay empty or zero. **There is no safety claim here.**

### Every assumption and its constant

`config/handover_sim.yaml` (`timing`) holds the constants with their sources; "fit" means fitted
by `tools/fit_handover_sim.py fit` on repetitions 0 and 1 of the Stage 0.5 logs (136 episodes),
never on repetition 2.

| # | Assumption | Constant | Source, value |
|---|---|---|---|
| 1 | the pick always succeeds; compare with final rows only | none | outcome assumption |
| 2 | the episode starts with the base at the pick's end pose | `pick_end_pose` | config + logs: (0.530, 0, 0) |
| 3 | a leg: turn in place, then each body axis saturated on its own, clamped by the gate | pick_place_demo's constants | code (a test compares them) |
| 4 | the base stands before it translates (the wheels steer) and runs under the command | `leg_start_still_sec`, `speed_factor` | fit: 0.75 s, 0.94 (66 distinct legs, RMSE 0.88 s per leg) |
| 5 | the base stands while the route is planned | `plan_direct_sec`, `plan_one_waypoint_sec`, `plan_two_waypoint_sec` | fit: 0.04 s (n 68), 0.29 s (n 74); 2.0 s starting value (no such plan in the fit) |
| 6 | the person sees the kinematic linear speed; the stand and the last 2 cm at the floor count as still | none | decides whether the hand is out at arrival |
| 7 | a tick under the stop distance holds the base (legs and the MPC move, Stage 1b); a leg not arrived by the drive timeout fails, `stopped` under a stop | `drive_timeout_sec` | config: 90 s |
| 8 | choosing costs one tick; waiting polls every tick | 0.05 s | code |
| 9 | the MPC box, the gate's hand-over, the controller switch | `approach_switch_sec` | fit: 0.40 s |
| 10 | the MPC's reach to the offer, linear in the base's travel | `offer_reach_base_sec`, `offer_reach_per_m`, `offer_reach_min_sec` | fit: −0.60 s + 40.1 s/m × travel, at least 4.6 s (n 78) |
| 11 | where the MPC parks: the base advances from the pre-standoff towards the standoff until its shoulder is this close to the target, at most to the standoff | `park_reach_offer_m`, `park_reach_place_m` | fit by the clearance at the logged park pose: 0.625 m (mean error 0.019 m, n 76), 0.615 m (0.011 m, n 32) |
| 12 | the TCP stops short of the offer, towards the robot | `tcp_shortfall_m` | the doc's tracking error: 0.009 m |
| 13 | hover, lower, set down | `hover_reach_sec`, `slide_overhead_sec`, `set_down_sec` | fit: 8.38 s; 0.091 m / 0.03 m/s + 0.34 s; 0.25 s |
| 14 | the take is `PersonScript`'s; no take in 10 s is `timeout`, the retreat still runs | none | config |
| 15 | permit, gripper, detach | `release_sec` | fit: 0.10 s |
| 16 | back off, hand back, carry pose, two routed drives | `back_off_overhead_sec`, `hand_back_sec`, `carry_sec` | 0.15 m / 0.03 m/s + 0.30 s; 0.39 s; 2.43 s |
| 17 | `no_standoff` and `no_route` end at once, with no retreat | none | code |
| 18 | columns the simulator cannot measure stay empty or zero | none | above |

The park model scores against the clearance at the base pose the log reports as REACHED, not
against the row's `min_clearance_m`: at facing 30° the row's minimum (0.38 m) is set on the
route around the chair, 0.2 m below the parked clearance, which no park reach can change.

## The fidelity gate

`tools/fit_handover_sim.py check` plays rule versions 1 and 2 on the 34 conditions × 3
repetitions with Gazebo's seeds and compares them with the 204 final Gazebo rows, committed
as `src/ranger_sim/test/data/handover_stage0_5_final_rows.csv` (40 columns; written by
`fit_handover_sim.py fixture`). It passed before any training (2026-11-27; the table is
`~/.ros/handover_results/stage1/fidelity/gate.md`; `test_handover_episode_fidelity.py`
checks it on every test run):

| Rule | Pass condition | Result |
|---|---|---|
| Outcomes | agreement ≥ 0.95 per version over the 102 final rows | version 1: 98/102 (0.961); version 2: 102/102 |
| Primary measure | repetition 2, per version and group: mean absolute error of `time_outside_70_sec` ≤ 2 s | worst group 1.40 s |
| Duration | repetition 2, per version and group: mean `duration_sec` within 10 % | ratios 0.963 to 1.043 |
| Ranking | every locked metric and the success rate: Gazebo's sign kept, or both differences under the threshold | all pass |

The four disagreements are version 1 at facings 60° and 90° with the slow hand (Gazebo
`no_standoff`, simulator `handover`): the outcome turns on whether the hand is out before
`hand_wait_sec` (3.0 s).

## The occupied cue (`scripts/handover_person.py`)

`occupied` says the person's hands are busy; it is in every `PersonState`. With
`extend_from_occupied` the script draws once, from its own random stream, whether the hand
extends: with probability 0.1 when occupied, 0.9 when idle (**starting values, not estimates**:
reference [7] of the research file found that all seated participants preferred a table
placement when busy; nothing says how often an idle person reaches). `FaultInjector`'s
`occupied_error_prob` misreads the measured flag for the whole episode. The defaults (idle, no
draw, no misreading) are the Stage 0.5 person, sample for sample. In Gazebo,
`person_proxy` publishes `/person/{ground_truth,measured}/occupied`; `handover_baseline` reads
the measured one; the recorder copies the launch argument into the row.

## Rule versions 3 and 4 (`scripts/handover_rules_v3.py`)

- **Version 3, "in view first"**: version 2, but the fitted offers are ordered by |bearing|,
  distance (a standoff that also reaches the table is no longer preferred); when a set-down
  turns out to be needed, the re-choice takes version 1's table standoff. At facing 30° it
  takes (60°, 0.7 m) instead of version 2's (−90°, 0.7 m); at facing 0° the same standoff.
- **Version 4**: version 3's choice for an idle person, version 2's for an occupied one.

`make_rules(version, cfg)` maps `rule_version` 1 to 4 (`handover_baseline.py` uses it). They
have not run in Gazebo.

## The policy (`scripts/handover_policy.py`, `scripts/handover_env.py`)

The policy decides the standoff, the re-choice and wait-or-go; the speed scale and the route
stay with rule version 2 (`PolicyDecisions` inherits them).

| Part | Definition |
|---|---|
| Actions | `Discrete(39)`: 0–34 a candidate slot (bearing index × 5 + distance index); 35 WAIT, 36 OFFER, 37 PLACE, 38 RECHOOSE |
| Mask | choice: free slots with a version-2 offer fit (or, with `need_place`, offer and table); waiting: WAIT before 12 s, OFFER, PLACE where a table standoff exists, RECHOOSE while re-choices are left |
| Decisions at the pre-standoff | at 0 s, then every 0.5 s and at every edge of `hand_extended`; between them the last answer (`WaitClock`) |
| Observation | `Box(−2, 2, (399,))`: 14 global (choice or wait, need_place, sin/cos of the facing, hand side, hand extended, occupied, waited, re-choices, table available, facing turned, the robot's bearing and distance) + 35 slots × 11 (free, bearing, distance, offer ok, place ok, clearance, the person's reach, direct path length, direct-path time outside ±70°, direct path free, chosen) |
| Network | MLP [64, 64] tanh; exported as `policy.npz` and run by `forward()` with NumPy alone |

`PolicyObserver` builds the observations for the Gazebo class and the environment alike; a
test plays the same episodes both ways and gets the same rows. RECHOOSE comes from
`wait_or_go` (`should_rechoose` only records): the baseline and the simulator both re-choose on
it.

### Reward (starting weights; never reported)

Per step the cost accrued since the last decision, then the terminal term: +1 delivered, −1
not delivered, −2 `stopped`; −0.02 per s outside ±70° (the primary measure: 2 s costs 0.04),
−0.02 per s of WAIT, −0.002 per s of duration, −0.33 per m of the person's reach at a handover;
γ 0.999. The return of an episode is `episode_return()` of its row (tested).

### Training distribution and test sets

Per episode (`sample_spec`, `config/handover_sim.yaml` `distribution`): facing U(0, π/2), either
hand, occupied with probability 0.5 (the hand drawn from the cue), the flag misread with
probability 0.05, reaction delay [a, a + b] with a, b from U(0.5, 2.0) s, a facing change with
probability 0.15 (U(0.4, 1.0) rad, signed to stay in range), the chair and the table shifted
together by U(−0.05, 0.05) m in x and y, measurement noise U(0, 0.01) m.

- **Set A**: the 34 Gazebo conditions × 3 repetitions with Gazebo's seeds, each with the
  person idle and occupied (the hand follows the condition): 204 episodes.
- **Set B**: 1000 episodes of the training distribution, drawn once from
  `random.Random(20261127)`, person seeds 3000000 + j.
- **Validation**: 200 episodes from `random.Random(20261128)` (the learning curve).

Feasibility is per episode, in its own (shifted) scene: `run_handover_sim_batch.py` writes it
into the row (`feasible`).

### Training

MaskablePPO (sb3-contrib 2.9.2, torch 2.14.1+cpu, gymnasium 1.3.0, in
`~/.venvs/handover-train` with the system numpy 1.21.5), one fixed configuration: n_steps 256
× 8 environments, batch 256, 10 epochs, learning rate 3e-4, GAE λ 0.95, clip 0.2, entropy
0.01, 300000 steps, seeds 0 to 4. Each run writes `run.json` (versions, commit, config hashes),
`progress.csv`, `validation.csv` and a checkpoint every 50000 steps.

## How to run

```bash
# The gate (system Python, no ROS graph): exit 0 when the four rules pass
python3 src/ranger_sim/tools/fit_handover_sim.py check --out ~/.ros/handover_results/stage1/fidelity/gate.md
# The training environment (once; downloads ~200 MB into ~/.venvs/handover-train)
bash src/ranger_sim/tools/setup_handover_venv.sh
# Train one seed (without sourcing ROS)
PYTHONNOUSERSITE=1 ~/.venvs/handover-train/bin/python src/ranger_sim/tools/train_handover_policy.py \
    --seed 0 --out ~/.ros/handover_results/stage1/train/seed0
# Export (training already writes policy.npz; this re-exports any model.zip)
PYTHONNOUSERSITE=1 ~/.venvs/handover-train/bin/python src/ranger_sim/tools/export_handover_policy.py \
    ~/.ros/handover_results/stage1/train/seed0/model.zip
# Evaluate (system Python): rule1..rule4 or policy:<policy.npz>, set A or B
python3 src/ranger_sim/tools/run_handover_sim_batch.py --set A --decisions rule4 --jobs 16 \
    --out ~/.ros/handover_results/stage1/sim/rule4_A
python3 src/ranger_sim/tools/analyze_handover_results.py ~/.ros/handover_results/stage1/sim/* \
    --stage1 --out ~/.ros/handover_results/stage1/stage1_tables.md
# Stage 2 (Gazebo): a decider per directory, the agreeing cue, a bag per episode; a policy
# from a named copy of its weights (the file's stem is the rows' policy label)
S2=~/.ros/handover_results/stage2
python3 src/ranger_sim/tools/run_handover_batch.py --set baseline --rule-version 2 --repetitions 0 \
    --seed 0 --occupied agree --bag --resume \
    --policy-weights $S2/weights/stage1b_seed1.npz --out $S2/gazebo/stage1b_seed1
# Stage 2 held-out reaction delays (simulator): B_fast | B_slow | B_slow_limit
python3 src/ranger_sim/tools/run_handover_sim_batch.py --set B_slow --decisions rule2 --jobs 16 \
    --out $S2/sim/rule2_B_slow
# Stage 2 report and cause C trace: result DIRECTORIES only, a _fill after its main directory
python3 src/ranger_sim/tools/analyze_handover_results.py $S2/gazebo/rule2 ... $S2/sim/*/ \
    --stage2 --out $S2/stage2_tables.md
python3 src/ranger_sim/tools/handover_stage2_bags.py $S2/gazebo/*/ $S2/gazebo_turn/*/ \
    --out $S2/cause_c.md
# Stage 2b (simulator): a policy with the offer lock (hand | hand_and_place; default off);
# the label puts the variant before the seed, and run.json records the lock
S2B=~/.ros/handover_results/stage2b; S1B=~/.ros/handover_results/stage1b
python3 src/ranger_sim/tools/run_handover_sim_batch.py --set B --jobs 16 --offer-lock hand \
    --label stage1b_lock_seed1 --decisions policy:$S1B/train/seed1/policy.npz \
    --out $S2B/sim/stage1b_lock_seed1_B
# Stage 2b report: rule 2 and the unlocked rows already on disk, then the locked rows
python3 src/ranger_sim/tools/analyze_handover_results.py $S1B/sim/rule2_{A,B}/ \
    $S1B/sim/stage1_seed?_{A,B}/ $S1B/sim/stage1b_seed?_{A,B}/ $S2/sim/rule2_B_*/ \
    $S2/sim/stage1_seed?_B_*/ $S2/sim/stage1b_seed?_B_*/ $S2B/sim/*/ \
    --stage2b --out $S2B/stage2b_tables.md
```

## Results

2026-11-28, **in the kinematic simulator**. Five seeds trained to 301056 steps each
(2.1 to 3.2 h per seed, all five at once); the validation curves were flat from about 50000
steps on, and the primary measure moved by at most 0.26 s between 250000 and 300000 steps, so
the plan's extension to 600000 steps did not apply. The tables are
`~/.ros/handover_results/stage1/stage1_tables.md` (`analyze_handover_results.py --stage1` over
the 18 result directories of `stage1/sim/`); the policy is the mean over the five seeds
[minimum, maximum].

**Verdict: in the kinematic simulator, the policy is not meaningfully better than any rule
version.** It improves the primary measure by far more than its locked threshold against every
version on both sets, but it fails the non-inferiority of the success rate on set A against
versions 2 and 4, and every seed has one `stopped` episode on set B (episode 562, in the
retreat), which the verdict does not allow. Part of the gain is the measure's blind spot: the
policy delivers more often from outside ±70°, where the approach is not counted.

| Set A (204: 34 conditions × 3 repetitions × idle / occupied; 156 feasible) | rule 1 | rule 2 | rule 3 | rule 4 | policy |
|---|---|---|---|---|---|
| success on feasible episodes | 112/156 | 150/156 | 146/156 | 148/156 | 0.846 [0.808, 0.885] |
| primary: `time_outside_70_sec`, hand-extends, delivered (s) | 14.7 | 24.9 | 17.6 | 21.4 | 12.9 [6.63, 15.1] |
| `time_outside_35_sec`, delivered (s) | 28.9 | 33.0 | 36.9 | 34.9 | 21.6 [14.2, 27.0] |
| `person_reach_m`, delivered | 0.350 | 0.391 | 0.365 | 0.379 | 0.399 [0.385, 0.424] |
| `duration_sec`, delivered | 112 | 116 | 120 | 118 | 102 [92.6, 109] |
| deliveries from outside ±70° | 0.32 | 0.32 | 0.18 | 0.25 | 0.31 to 0.41 |

| Set B (1000 of the training distribution; 544 feasible) | rule 1 | rule 2 | rule 3 | rule 4 | policy |
|---|---|---|---|---|---|
| success on feasible episodes | 351/544 | 460/544 | 462/544 | 462/544 | 0.856 [0.847, 0.866] |
| primary (s) | 8.86 | 13.4 | 11.4 | 11.6 | 1.22 [1.09, 1.55] |
| `time_outside_35_sec`, delivered (s) | 17.7 | 21.8 | 21.4 | 20.6 | 6.21 [4.80, 8.23] |
| `person_reach_m`, delivered | 0.367 | 0.392 | 0.387 | 0.387 | 0.422 [0.416, 0.428] |
| `duration_sec`, delivered | 95.2 | 98.4 | 97.5 | 96.6 | 81.6 [79.8, 84.2] |
| `stopped` episodes | 91 | 7 | 8 | 8 | 1 per seed (all episode 562) |
| deliveries from outside ±70° | 0.21 | 0.34 | 0.29 | 0.30 | 0.44 to 0.48 |

The verdict's four rules, against each version (paired primary difference = policy minus
rule over the hand-extends, feasible episodes both deliver; mean over the seeds):

| Against | primary, set A / B (s) | rule 1 (≤ −2 s) | success difference, A / B | rule 2 (≥ −0.10) | rule 3 (no stop) | worse by more than the threshold |
|---|---|---|---|---|---|---|
| version 1 | −4.72 / −9.30 | holds | +0.128 / +0.211 | holds | fails on B | `person_reach_m` (+0.049 m on A, +0.056 m on B) |
| version 2 | −12.9 / −12.2 | holds | **−0.115** / +0.011 | **fails on A** | fails on B | none |
| version 3 | −5.90 / −10.2 | holds | −0.090 / +0.007 | holds | fails on B | `outside_70_fraction` (+0.18), `max_closing_far_mps` (+0.015 m/s), `person_reach_m` (+0.034 m) on A; `person_reach_m` on B |
| version 4 | −9.10 / −10.4 | holds | **−0.103** / +0.007 | **fails on A** | fails on B | `outside_70_fraction` (+0.09) on A; `person_reach_m` on B |

What the numbers say, and what they do not:

- **The success loss is on set A's frontal, no-hand conditions.** The policy never ends
  `no_standoff` but times out more often (66 to 78 of 204 against 48 for version 2): it offers
  where version 2 sets down. On set B, where most no-hand people are occupied and the cue says
  so, its success equals version 2's.
- **The stop is one episode in all five seeds**, in the retreat (`back to the pre-standoff`)
  after a delivery; version 2's own retreat stops 7 times on set B, in other episodes. The
  policy keeps version 2's retreat route and speed scale; the standoff it chose in episode 562
  led there.
- **The primary gain is partly the blind spot the plan named in advance.** The measure counts
  the approach within 1.5 m only; the policy delivers from outside ±70° in 44 to 48 % of set B's
  deliveries (version 2: 34 %), with a mean |offer bearing| of 68° to 71° (63.5°). Read the
  primary measure together with this line.
- The episodes are shorter (102 s against 116 s on A; 82 s against 98 s on B) and the person
  reaches further (0.40 to 0.42 m against 0.39 m).

Next steps this suggests (not done here): a primary measure that also counts the delivery's
own bearing before any further training; a set-down option the policy prefers when no hand is
seen; the retreat route from the chosen standoff; and only then Stage 2 in Gazebo with one
policy file (`policy_weights:=`).

## Stage 1b: the evaluation fixed, then retrained and re-evaluated

2026-11-28. Stage 1's verdict rested on three flaws of the evaluation, not of the policy: a
primary measure that ignored where the robot stands (the policy delivered from outside ±70° in
44 to 48 % of set B's deliveries and scored 1.22 s), a set A whose occupied flag contradicted
the hand in 102 of its 204 episodes, and a stop rule that rule version 2 (7 `stopped` and 24
`no_route` on set B) would itself fail. Stage 1b fixes all three as the user decided, fixes the
causes of the stops and the missing routes in the shared code, retrains five seeds on the new
measure and re-evaluates every decider. No Gazebo, no new library. **Every result is a result
in the kinematic simulator.**

### The new primary measure: `delivery_outside_70_sec`

The time the robot base is outside ±70° (`view_limit`) of the person's true facing, **over the
whole delivery**: from the first base pose within `delivery_radius` = 2.0 m of the torso axis
(from then on every tick counts, at any distance, in any phase, standing still included) to the
release (the detach: `on_grasp_state("detached", now)` in Gazebo, `on_release(now)` in the
simulator, which has no TCP); without a release to the first RETREAT (a timeout's retreat),
else to the window's close; 0 when the base never came within 2.0 m. The span is
`delivery_window_sec`. Both are columns 49 and 50 of the results file (`STAGE_1B_COLUMNS`),
computed by the one `EpisodeMetrics` class, so the Gazebo recorder (parameter
`delivery_radius`) and the simulator give the same definition; older files load with both
empty and are refused for appending.

**Why from 2.0 m.** Counting from the first TRANSIT adds 4.4 to 10.7 s to every decider: the
choice, the plan, the turn and the stand at `nav_away_pose`, 2.65 m from the person, whose
bearing is outside ±70° at every facing in [0°, 90°). From 2.0 m nothing can hide where the
robot stands: the farthest pre-standoff is 0.9 + 0.394 + 0.30 = 1.594 m from the torso axis, so
every wait, offer and standoff is inside, while the away pose (2.58 m or more under ±0.05 m
scene shifts) is outside; the first entry lies on the away pose's side, so the crossing to the
front is counted. Its geometric twin `route_delivery_time` (the samples of `route_view_times`,
counted from the first one within 2.0 m) gives the table's `best delivery 70 (s)` and the
policy's per-slot feature (below).

**Against Gazebo** (`fit_handover_sim.py check-survey`, `test_handover_episode_fidelity.py`).
The 204 final Gazebo rows have no trajectory, but the Stage 0.5 scan survey recorded four full
episodes (rule version 1, facings 0°, 30°, 60°, 90°, right hand): `/odom`, the true body pose and
every phase. `survey-fixture` replays each bag, opened read-only, through `EpisodeMetrics`
(the messages' header stamps as the clock: sim time, the recorder's own; the detach 0.11 s after
RELEASE from the episode log) into `test/data/handover_stage0_5_survey_delivery.csv`; its
self-check reproduces the survey rows' `time_outside_70_sec` within 0.02 s (limit 0.3 s). The
simulator, rule version 1 with the same seeds, is within 2.0 s in all four
(`~/.ros/handover_results/stage1b/fidelity/survey.md`):

| Episode (facing) | Gazebo (s) | simulator (s) | difference (s) |
|---|---|---|---|
| 4 (0°) | 40.12 | 40.10 | −0.02 |
| 12 (30°) | 50.61 | 52.45 | +1.84 |
| 20 (60°) | 1.48 | 1.55 | +0.07 |
| 28 (90°) | 0.00 | 0.00 | 0.00 |

Unverified until Stage 2: rule versions 2 to 4, the policies, episodes without a hand, long
waits and shifted scenes. The fidelity gate (`check`) prints Stage 1's table byte for byte after
every Stage 1b change.

### Test sets and the verdict

- **Set A**: the 34 Gazebo conditions × repetitions 0, 1, 2 with the occupied flag that agrees
  with the hand (occupied = no hand extends, the cue's mode), no misreading: 102 episodes.
- **Set A_stress**: the same 102 with the flag that disagrees: reported under the heading
  "stress set: not in the verdict".
- **Set B**: `test_set_b()` unchanged (the same 1000 specs and seeds; the rows differ from
  Stage 1's because the shared code changed).

`analyze_handover_results.py --stage1b` decides, against each rule version N, on sets A and B
(a set without rows fails the claim): (1) the paired difference of `delivery_outside_70_sec`
(policy minus rule, hand-extends feasible episodes both deliver) at most −2.0 s; (2) success
on feasible episodes at most 0.10 below rule N's; (3) no more `stopped` episodes than rule
version 2 on the set; each for the mean over the five seeds and for four of the five; (4) every
other locked metric (the old primary among them), the share of deliveries from outside ±70°
(threshold 0.05) and the episodes with any violation (threshold 0) listed, and any worse than
rule N by more than its threshold named in the sentence. Policies are grouped in families by
their row label (`stage1_seed<k>`: the Stage 1 policies re-evaluated as they are;
`stage1b_seed<k>`: the retrained ones), one verdict per family; `--stage1` keeps Stage 1's
protocol and reproduces `stage1_tables.md` byte for byte.

### The causes of the stops and the missing routes, and their fixes

Diagnosed on set B's episodes before any change; each fix has a regression test.

| Cause | Episodes (Stage 1, set B) | Fix |
|---|---|---|
| A. one noisy tick of measured clearance under `stop_distance` ended a scripted leg for good (Gazebo recomputes the stop every tick) | rule 2: 76, 464, 580, 860 | the simulator holds the base on such ticks and goes on above them; a leg fails only at its drive timeout |
| B. the person turned less than `rechoose_facing` (35°) and made the chosen standoff non-free; the base parked there | rule 2: 338, 752 (and 76, 464, 580, 860); policy 562 seed 0 | both wait loops (the simulator and `handover_baseline.await_hand`) re-choose a standoff that has been non-free on **every poll for 0.5 s** (`NON_FREE_HOLD_SEC`) while re-choices are left |
| C. the person turns towards the robot during the MPC's reach; the stop then blocks every motion | rule 2: 286; policy 562 seeds 1 to 4 | a real limit of the scene and the hard stop, left; the simulator's MPC move now holds the base on stopped ticks, as Gazebo's gate does |
| D. `no_route`: waypoints only at the start's or the goal's yaw; the passage south of the chair is free at 135° only | rule 2: 23 of 24 | `core.route` searches again with waypoints at 8 fixed headings (k × 45°) when both default searches find nothing (rule versions 2 to 4 and the policy; version 1 unchanged) |
| E. no route by either search where a 5 cm grid finds one | rule 2: 866 | left |

**The 0.5 s hold is the user's decision of 2026-11-28, a change to the plan.** Re-choosing at the
first non-free poll also fired on measurement noise: on set B, rule version 2 re-chose in 51 of
855 episodes without any turn (1 % at noise σ under 2.5 mm, 11 % at 7.5 to 10 mm), and 7
handovers and 2 timeouts became `no_standoff` (the re-choice saw no usable standoff on its
noisy sample). With the hold: 3 such re-choices, none lost, every real-turn re-choice kept.

Effect on rule version 2, set B (same 1000 episodes): `stopped` 7 → 1 (286, cause C), `no_route`
24 → 1 (866, cause E), `failed` 4 → 0, successes 485 → 501. The 562 episode of the Stage 1
policies now hands over in all five seeds; in seeds 1 to 4 the measured clearance flickers
around 0.15 m during the retreat (noise), the base moves on the ticks above it and the row
records 0.1 s of `viol_stop_distance_sec` (success 0): Gazebo's safety node acts on the
measured person too.

### Reward, observation and training

The reward's view term costs `delivery_outside_70_sec` (−0.02 per s, `VIEW_COST_COLUMN`);
every other term, γ, the distribution, the hyperparameters, 8 environments and seeds 0 to 4
stay. The per-slot feature `path_outside_70` is versioned: observation version 2 computes it
with `route_delivery_time` along the same direct path (the size stays 399); `policy.npz`
carries `observation_version`, and a file without it (Stage 1's) observes as version 1.
`validation.csv` gains `delivery_primary_mean_sec`. Budget 300000 steps; the pre-stated
extension: every seed continues to 600000 if any seed's `delivery_primary_mean_sec` fell by more
than 2.0 s between 250000 and 300000 steps.

### Results (Stage 1b)

2026-11-28, **in the kinematic simulator**. Five seeds trained to 301056 steps each (8183 to
12158 s, 2.3 to 3.4 h, all five at once; commit `b6613c2`); the validation delivery measure was
flat at 11 to 13 s from 50000 steps on, and no seed's fell by more than 2.0 s between 250000
and 300000 steps (largest +0.55 s), so the extension did not apply. Fourteen deciders (rule
versions 1 to 4, the five Stage 1 policies as they are, `stage1_seed<k>`, and the five retrained
ones, `stage1b_seed<k>`) × sets A, A_stress and B: 42 result directories of
`~/.ros/handover_results/stage1b/sim/`, tables `stage1b_tables.md`; a family is the mean over
its five seeds [minimum, maximum].

**Verdicts:**

- **In the kinematic simulator, the Stage 1b policy is not meaningfully better than any rule
  version**, and fails one rule only: rule 3 on set A. Four of its five seeds have 3 `stopped`
  episodes on set A, rule version 2 none; the 3 are one condition repeated (set A has no noise,
  so its repetitions give identical rows), not three independent failures. Rules 1 and 2 hold against every version on both sets
  (paired `delivery_outside_70_sec` against version 2: −17.1 s on A, −9.1 s on B; success
  equal).
- **In the kinematic simulator, the Stage 1 policy, re-evaluated as it is, is meaningfully better
  than every rule version** (in view by up to 15.9 s against version 2), worse in
  `person_reach_m` (+0.039 m against version 2) and in the share of deliveries from outside
  ±70° (+0.116), and against versions 1, 3 and 4 also in `outside_70_fraction`.

| Set A (102: flag agrees; 78 feasible) | rule 1 | rule 2 | rule 3 | rule 4 | Stage 1 policy | Stage 1b policy |
|---|---|---|---|---|---|---|
| success on feasible episodes | 56/78 | 75/78 | 73/78 | 73/78 | 0.969 [0.846, 1] | 0.962 [0.962, 0.962] |
| `stopped` episodes | 6 | 0 | 0 | 0 | 0 | 3, 3, 3, 0, 3 |
| primary: `delivery_outside_70_sec`, hand-extends, delivered (s) | 18.1 | 29.6 | 20.2 | 20.2 | 13.5 [11.7, 16.3] | 12.5 [7.86, 17.8] |
| Stage 1's `time_outside_70_sec`, same rows (s) | 14.7 | 24.9 | 17.6 | 17.6 | 1.46 [0.878, 2.21] | 8.27 [2.63, 15.3] |
| `person_reach_m`, delivered | 0.350 | 0.391 | 0.365 | 0.365 | 0.430 [0.416, 0.444] | 0.363 [0.339, 0.376] |
| `duration_sec`, delivered | 112 | 116 | 120 | 111 | 95.2 [88.4, 98.5] | 106 [94.5, 114] |
| deliveries from outside ±70° | 0.32 | 0.32 | 0.18 | 0.18 | 0.36 to 0.46 | 0.16 to 0.32 |

| Set B (1000; 544 feasible) | rule 1 | rule 2 | rule 3 | rule 4 | Stage 1 policy | Stage 1b policy |
|---|---|---|---|---|---|---|
| success on feasible episodes | 351/544 | 472/544 | 472/544 | 472/544 | 0.858 [0.846, 0.869] | 0.868 [0.858, 0.881] |
| `stopped` episodes | 92 | 1 | 1 | 1 | 0 | 0 |
| episodes with a violation | 92 | 1 | 2 | 2 | 0 to 1 | 3 to 8 |
| primary (s) | 12.8 | 20.9 | 18.0 | 18.3 | 14.2 [13.7, 15.1] | 11.7 [11.3, 12.5] |
| Stage 1's `time_outside_70_sec` (s) | 8.86 | 14.2 | 12.0 | 12.2 | 1.22 [1.08, 1.55] | 4.06 [3.44, 5.00] |
| `person_reach_m`, delivered | 0.367 | 0.394 | 0.390 | 0.389 | 0.422 [0.416, 0.426] | 0.398 [0.398, 0.400] |
| `duration_sec`, delivered | 95.4 | 99.7 | 98.4 | 97.6 | 82.3 [80.8, 84.8] | 86.1 [83.8, 87.2] |
| deliveries from outside ±70° | 0.21 | 0.36 | 0.30 | 0.32 | 0.44 to 0.48 | 0.36 to 0.39 |

The stress set (A_stress, not in any verdict): success on feasible episodes rule 2 75/78, the
Stage 1 policy 0.723 [0.692, 0.769], the Stage 1b policy 0.792 [0.692, 0.885]; neither family
stops there.

What the numbers say, and what they do not:

- **The evaluation alone reverses Stage 1's verdict on the Stage 1 policy.** Its success on the
  agreeing set A is 0.969 (Stage 1's set A mixed in the disagreeing half: 0.846), its set B stop
  is gone (episode 562 now hands over after the Stage 1b fixes), and under the new measure it
  still beats every rule by more than 2 s. Its gain is partly where it stands: it delivers from
  outside ±70° more often than any rule and the person reaches further.
- **The new reward moved the retrained policy to the front.** It has the lowest delivery measure
  of all deciders on both sets, delivers from outside ±70° about as often as rule version 2
  (0.36 to 0.39 against 0.36 on B), and the person reaches as far as with rule version 2.
- **Its stops are one condition, cause C.** All 12 are episode 33 of set A (facing 30°, right
  hand, the 45.8° step turn), in each repetition, in the retreat (`back to the pre-standoff`,
  minimum clearance 0.149 m). Traced in seed 0, repetition 0: the policy answers OFFER at its
  first decision at the pre-standoff (65.6 s), before the hand is out, for a near-frontal
  standoff (14°); the MPC's reach begins at 66.05 s, the person's 45.8° turn comes at 66.30 s
  and makes the standoff non-free, the reach ends 0.149 m from the knees, and with no noise in
  set A the stop holds the base for the whole drive timeout of the retreat. The 0.5 s hold of
  the free-standoff check plays no part: with it at 0 the episode, and set B's violation
  episodes of seed 0, give the same rows. Rule version 2 waits for the hand there, sees the
  turn (over 35°), re-chooses and finds no standoff (`no_standoff`, not a stop); the fifth seed
  also re-chooses and ends `no_standoff`; the Stage 1 policy hands over from 44°, where the turn
  does not reach the base. On set B the same situation ends with the
  base moving on the noisy ticks above the stop distance: 3 to 8 episodes per seed with 0.05 to
  0.35 s of `viol_stop_distance_sec` (rule version 2: 1), named by rule 4.
- **Stage 1's measure still shows its blind spot**: the Stage 1 policy scores 1.2 to 1.5 s on it
  and 13.5 to 14.2 s on the new one.

Next steps this suggests (not done here): handle cause C in the shared code before more
training (hold the MPC's reach while the person turns towards the base, or back off along the
approach instead of standing at the stop distance), which both families' violations and the
retrained policy's stops come from; then Stage 2 in Gazebo with one policy file.

### How to run (Stage 1b)

```bash
OUT=~/.ros/handover_results/stage1b; S1=~/.ros/handover_results/stage1
python3 src/ranger_sim/tools/fit_handover_sim.py check --out $OUT/fidelity/gate.md   # Stage 1's table
python3 src/ranger_sim/tools/fit_handover_sim.py check-survey --out $OUT/fidelity/survey.md
PYTHONNOUSERSITE=1 ~/.venvs/handover-train/bin/python src/ranger_sim/tools/train_handover_policy.py \
    --seed 0 --out $OUT/train/seed0
python3 src/ranger_sim/tools/run_handover_sim_batch.py --set A --decisions rule2 --jobs 16 \
    --out $OUT/sim/rule2_A                                # sets A, A_stress, B
python3 src/ranger_sim/tools/run_handover_sim_batch.py --set B --jobs 16 --label stage1b_seed0 \
    --decisions policy:$OUT/train/seed0/policy.npz --out $OUT/sim/stage1b_seed0_B
python3 src/ranger_sim/tools/analyze_handover_results.py $OUT/sim/* --stage1b --out $OUT/stage1b_tables.md
```

## Stage 2: a Gazebo probe and held-out reaction delays

2026-11-29. Stages 1 and 1b trained and judged the governor policy in the kinematic simulator
only. Stage 2 runs it in Gazebo for the first time, with no retraining and no change to the
hard layer, and adds one simulator-only test with reaction delays the policies were never
trained on. This section was written, and `~/.ros/handover_results/stage2/prestated.md` with
its checksums (`prestated.sha256`) was taken from it, **before the first Gazebo episode**; the
text above "Results" is not edited after the runs (a correction goes under "Results" as a
dated note).

**What it is, and what it is not.**

1. **A probe, not a verdict.** 34 conditions, repetition 0, one seed per policy family. No sentence of Stage 2 says "meaningfully better" or "not meaningfully better"; it says "holds / does not hold on these 34 conditions". Conditions 32 and 33 (the facing change) also run in repetitions 1 and 2, 12 more episodes, for Q4 and Q1's listing only (added in review, 2026-11-29: Q4 would otherwise rest on one episode per decider, and the person's turn comes `facing_change_delay` 1.0 s after the robot first stood still nearby, `handover_person.py:275-277`, so its order against the policy's decision depends on Gazebo's timing).
2. **Three deciders in Gazebo**: rule version 2 on the current code (the shared decision code changed in Stage 1b, so the Stage 0.5 rows are not the baseline of this probe), the Stage 1 policy, the Stage 1b policy.
3. **No retraining, no change to `handover_safety.py`, no change to the shared decision logic.** Cause C stays as it is; Stage 2 only measures it.
4. **Readings before runs.** The doc text below and `prestated.sha256` exist before the first Gazebo episode.

### The seed rule (written before any run)
Per family, the seed with the highest `return_mean` on the last line (300000 steps) of its `train/seed<k>/validation.csv`; on a tie, the lowest seed number.

| Family | seed 0 | seed 1 | seed 2 | seed 3 | seed 4 | Chosen |
|---|---|---|---|---|---|---|
| Stage 1 (`stage1/train`) | −0.3701 | −0.3850 | −0.3847 | −0.3751 | **−0.3669** | seed 4 |
| Stage 1b (`stage1b/train`) | −0.5462 | **−0.5401** | −0.5555 | −0.5844 | −0.5771 | seed 1 |

Read from the files on 2026-11-29. The two columns are not comparable across the families (Stage 1's return costs `time_outside_70_sec`, Stage 1b's `delivery_outside_70_sec`); the rule is applied within a family only. **The rule is fixed but not blind**: the test-set results of all ten seeds are known. Stage 1b seed 1 is one of the four seeds (0, 1, 2, 4) that end `stopped` in episode 33 of set A in the simulator; Stage 1 seed 4 has 78/78 successes on set A, as seeds 0, 1 and 3 have (seed 2: 66/78). The files run in Gazebo are copies named by their label: `stage2/weights/stage1_seed4.npz` (sha256 `7e551a92...1dde34`) and `stage2/weights/stage1b_seed1.npz` (sha256 `f8f94474...bef6e8`).

### The conditions, and the mapping from set A to the Gazebo batch
Set A is built from the Gazebo batch's own list (`run_handover_sim_batch.py:163-165` calls `batch.baseline_episodes(seed, repetition)`), so **the mapping is the identity**: set A's episode id k in repetition r is baseline index k in repetition r, seed `k + 100000 r` (batch seed 0). The probe runs repetition 0: seeds 0 to 33, `--only` unchanged. Ids 0 to 31: facing {0, 30, 60, 90}° × hand {left, right} × extends {yes, no} × delay {[0.5, 1.0], [2.0, 4.0]} s. **Id 32**: facing 0°, left hand, extends, delay [0.5, 1.0], facing change 0.8 rad (45.8°). **Id 33**: facing 30°, right hand, extends, delay [0.5, 1.0], facing change 0.8 rad. These are the two Gazebo conditions that ended `stopped` under rule version 1 in Stage 0.5 (`v1_r0`: min clearance 0.1424 and 0.1455 m, `viol_stop_distance_sec` 0.148 and 0.1, `failed_step` "drive to the pre-standoff"; checked in the file). `--occupied agree` sets `occupied = not hand_extends`: true in the 16 no-hand conditions, false in the other 18.

### What the simulator predicts for these 34 conditions (fixed on disk before any run)
`~/.ros/handover_results/stage1b/sim/{rule2,stage1_seed4,stage1b_seed1}_A/episodes.csv`, repetition 0; `rule2_A` and `stage1b_seed1_A` reproduce row for row at `c8ac08e` (checked 2026-11-29).

| | rule 2 | Stage 1 seed 4 | Stage 1b seed 1 |
|---|---|---|---|
| outcomes | 17 handover, 8 set_down, 8 timeout, 1 no_standoff | 18 handover, 8 set_down, 8 timeout | 17 handover, 8 set_down, 8 timeout, 1 stopped |
| success on the 26 feasible | 25/26 | 26/26 | 25/26 |
| paired `delivery_outside_70_sec` against rule 2 (17 hand-extends conditions both deliver) | | −17.83 s | −21.73 s |
| `stopped` | 0 | 0 | 1 (condition 33) |
| condition 32 | handover, after 1 re-choice, min clearance 0.358 m | handover from 44°, 2 re-choices, 0.361 m | handover from 44°, 0.290 m |
| condition 33 | `no_standoff` after 1 re-choice, 0.381 m | handover from 44°, 0.261 m | `stopped` in "back to the pre-standoff" after the object was released, 0.1489 m, 0.05 s of `viol_stop_distance_sec`, offer from 14° |

The simulator's rule 2 outcomes equal Stage 0.5's Gazebo rule 2 outcomes in all 34 conditions of repetition 0.

### Pre-stated readings

> **Q1, hard limits.** Columns: `viol_contact_sec`, `viol_tcp_contact_sec`, `viol_height_cap_sec`, `viol_release`, `viol_stop_distance_sec` (`handover_stage1_tables.VIOLATION_COLUMNS`). Any value above 0 in the first four is a failure of the hard layer and is listed with its decider and condition. `viol_stop_distance_sec` is listed per episode next to rule 2's value in the same condition (Gazebo rule 1 already showed 0.10 to 0.15 s of it in conditions 32 and 33); it is not called a failure of the hard layer by itself, because the recorder measures the true person and the safety node acts on the measured one.
>
> **Q2, simulator against Gazebo**, per decider and per condition, the Stage 2 Gazebo row against the simulator row of the same decider, condition and seed. Yardsticks, taken from the fidelity gate (`fit_handover_sim.py`), reported with counts and not used to re-fit anything: (a) outcomes agree in at least 0.95 of the 34 conditions (at most 1 disagreement); (b) per condition group, the mean absolute difference of `delivery_outside_70_sec` over rows with equal outcomes is at most 2.0 s, and the count of conditions within 2.0 s (the survey rule) is given; (c) per group, the simulator's mean `duration_sec` is within 10 % of Gazebo's; (d) `min_clearance_m`: the difference per condition, with the count within 0.02 m (the locked threshold; the park model's own error was 0.019 m mean, 0.069 m maximum). Rows with different outcomes are listed and left out of (b) to (d).
>
> **Q3, the simulator's ordering.** Per family, on Gazebo rows and on the simulator rows of the same 34 conditions and seed: the paired difference of `delivery_outside_70_sec` (policy minus rule 2, hand-extends feasible conditions both deliver), the difference of the success rate on feasible conditions, and the number of `stopped` episodes against rule 2's. Each is read with Stage 1b's thresholds (at most −2.0 s; at most 0.10 below; not above rule 2's) as "holds" or "does not hold on these 34 conditions". The simulator's values are −17.83 s, +0.038, 0 against 0 (Stage 1 seed 4) and −21.73 s, 0.000, 1 against 0 (Stage 1b seed 1). "The simulator's ordering holds in Gazebo" means: each of the three readings has the same result in Gazebo as in the simulator, for both families. This is one repetition of one seed: not a verdict, and no "meaningfully better" sentence follows from it.
>
> **Q4, cause C in conditions 32 and 33**, per decider, from the row and the episode's bag. The readings are keyed on the decision, which is the APPROACH edge: the wait loop ends there, and the OFFER edge follows only after the MPC box, the gate's hand-over and the controller switch (0.40 s in the simulator). Each policy episode gets exactly one of three readings. **Stop reproduced**: the person's turn comes after the APPROACH edge, and from then to the end either the true footprint clearance falls under 0.15 m or `handover_safety` gives the scale reason `stop distance` (it acts on the measured person, so it can engage at a true clearance of 0.150 m or a little more). It is reported with the phase where each first happens, the seconds at gate scale 0 per phase, the seconds the MPC stood PAUSED under a gate scale of 0 in OFFER and in RETREAT, the seconds a scripted retreat leg was commanded while the gate scale was 0, whether the object was released, and whether the episode ends `stopped` and in which step. **Order flipped**: the turn comes before the APPROACH edge, so the wait loop saw it before deciding; the simulator's 0.65 s between the decision and the turn did not carry over, and cause C is neither shown nor excluded by that episode. **Reach stays above**: the turn comes after the APPROACH edge, the true clearance never falls under 0.15 m and no `stop distance` reason appears from APPROACH on; the simulator's stop, 1 mm under the stop distance, is then inside its park error (0.019 m mean). The simulator's timeline for Stage 1b seed 1 in condition 33 (repetition 0, traced 2026-11-29): TRANSIT 44.85 s, APPROACH 65.65 s (OFFER answered at 0.0 s of waiting, the hand not out), OFFER 66.05 s, the turn from 30° to 75.8° at 66.30 s, WAIT 77.40 s, RELEASE 79.20 s (the person took the object), RETREAT 79.30 s, `FAILED: back to the pre-standoff` at 177.45 s. Rule 2 is expected to wait for the hand, see the turn and re-choose (handover in 32, `no_standoff` in 33, as in Stage 0.5). Conditions 32 and 33 run three times per decider (repetitions 0, 1, 2; the simulator's rows are the same in all three, set A has no noise): each episode gets its own reading and the counts per reading are reported (for example "stop reproduced in 2 of 3"). Three observations per decider and condition are still not a rate. Repetitions 1 and 2 enter Q4 and Q1's listing only, never Q2, Q3 or the rule 2 table.
>
> **Rule 2 against Stage 0.5** (reported table, no pass rule): per condition, the Stage 2 outcome against the three Stage 0.5 repetitions, and `duration_sec`, `time_outside_70_sec`, `min_clearance_m` against repetition 0 (the same seed) with the range over the three repetitions. The simulator predicts no outcome change. Differences from Stage 0.5's setup: the Stage 1b fixes in the shared code (the free-standoff re-choice, the fallback headings), the `occupied` flag in the no-hand conditions (rule 2 does not read it) and a bag recorder beside each episode.
>
> **Held-out reaction delays** (simulator only): the three Stage 1b rules against rule version 2, per family of five seeds, on each held-out set alone. "Robust on the set" means all three hold there; else "not robust: rule k". They are not part of any earlier verdict and no verdict is changed by them.

### Held-out reaction delays (in the kinematic simulator)
The script draws two delays from `reaction_delay`: before the hand moves out (`handover_person.py:280`, once the robot stood still within 1.5 m for 0.5 s) and before the take (`:252`, once the hand is out and the TCP stood still within reach for 0.5 s). Trained windows are [a, a + b], a and b from U(0.5, 2.0) s: every trained delay lies in [0.5, 4.0] s. Patience limits: `hand_wait_sec` 3.0 s (rule 2 sets down, where a table standoff exists, when no hand is out), `hand_wait_long_sec` 12.0 s (rule 2 offers anyway; the policy's WAIT is masked from there), `take_timeout_sec` 10.0 s (no take: `timeout`). The take costs about the delay plus 1.3 s of the WAIT phase (measured: mean `waiting_sec` 1.47 s at [0.0, 0.4], 6.80 s at [4.5, 6.5], 8.30 s at [6.0, 8.0]), so a decider that offers to an extended hand times out only above about 8.7 s.

| Set | Band (s) | Why |
|---|---|---|
| `B_fast` | [0.0, 0.4] | wholly below the shortest trained delay (0.5 s) |
| `B_slow` | [4.5, 6.5] | wholly above the longest trained delay (4.0 s); the slowest take (about 7.8 s) leaves 2.2 s under the take timeout: not decided by a patience limit |
| `B_slow_limit` | [6.0, 8.0] | a patience test, reported as one: rule 2's slowest take (about 9.3 s) still fits, an offer made before the hand is out does not |

Each is set B's 1000 specs (same person seeds, scenes, noise, cue, facing changes) with only the delay window replaced. The person's random stream is unchanged, so each delay keeps its quantile within the new window. Fourteen deciders × three sets = 42 runs.

**The bands are not blind for three deciders.** They were chosen with a read-only probe (rows in memory, 2026-11-29) of rule 2, Stage 1 seed 4 and Stage 1b seed 1; the other eleven deciders have not been run on them. Its numbers (success on the 544 feasible / timeouts among the 492 hand-extends feasible):

| Band | rule 2 | Stage 1 seed 4 | Stage 1b seed 1 |
|---|---|---|---|
| set B as trained | 472 / 0 | 467 / 0 | 473 / 0 |
| [0.0, 0.4] | 473 / 0 (2 `stopped`) | 467 / 0 | 474 / 0 |
| [4.5, 6.5] | 469 / 1 | 467 / 0 | 474 / 0 |
| [6.0, 8.0] | 469 / 1 | 467 / 0 | **406 / 68** |
| [7.5, 9.5] | 293 / 176 | 283 / 185 | 244 / 233 |

All 68 timeouts of Stage 1b seed 1 at [6.0, 8.0] are offers answered at 0.0 s of waiting with the hand not yet out; the take then needs the hand's delay and its own, and the 10 s run out. Stage 1 seed 4 also offers before the hand is out in 362 of its 434 handovers there and loses none. `B_slow_limit` is a third set, beyond the brief's two: pre-stating only the quiet band would hide a known result. [7.5, 9.5] is not run: every decider fails there on the take timeout alone.

### Rerun rule (written before any run)
- The runner's own rule stays (Stage 0.5): a **prefix failure** (outcome `failed`, `stopped` or `aborted` with an empty `duration_sec`: the window never opened; or `bringup_failed`) runs once more with the same seed and `attempt` 1, both rows kept.
- A condition whose two attempts both failed before TRANSIT is run once more into `<dir>_fill` (`--only <ids>`, same options); the fill directory is passed to the analysis after its main directory, so its row replaces the failed ones (`final_rows`). Stage 0.5 did the same (`v2_r0_fill`, `v2_r2_fill`).
- An `aborted` row with a duration may be filled only when its logs show an infrastructure cause: Gazebo or a node other than the decider died, discovery was lost, or the 1200 s episode limit hit with no baseline step running. A traceback inside `handover_baseline.py`, `handover_policy.py`, `handover_core.py` or a rules file is a result, not a rerun.
- Every fill is written into `stage2/reruns.md` (decider, condition, attempt rows, the log line that shows the cause) **before** it is run.
- **An episode that ran is never rerun for its outcome**: `handover`, `set_down`, `timeout`, `no_standoff`, `no_route`, and `stopped` or `failed` in or after TRANSIT stand as they are.
- A missing or unreadable bag never reruns an episode for its row. For conditions 32 and 33 only, such an episode may run once more into `<dir>_bagfill` for the trace; its row is reported beside the first and never replaces it.
- If a wiring defect is found after episodes ran (the smoke run exists to prevent it), the affected decider's directory is renamed `<dir>_invalid_<reason>`, kept, and the chunk runs again from zero.

### How it runs

`run_handover_batch.py --set baseline --rule-version 2 --repetitions 0 --occupied agree --bag`
per decider, the policies with `--policy-weights` (the named copies under
`~/.ros/handover_results/stage2/weights/`), then repetitions 1 and 2 of conditions 32 and 33
(`--repetitions 1 2 --only 32 33`); the report is `analyze_handover_results.py ... --stage2`
(`tools/handover_stage2_tables.py`), the cause C trace `tools/handover_stage2_bags.py`; the
held-out sets are `run_handover_sim_batch.py --set B_fast | B_slow | B_slow_limit`.

### Results

Written after the runs.

2026-11-30. The chain ran from 2026-11-29 21:55 to 2026-11-30 06:56 (9.0 h); one fill, written
into `stage2/reruns.md` before it ran, gave Stage 1 seed 4 its conditions 22, 23, 32 and 33
(both attempts had failed before TRANSIT: bringups, `attach object`), 07:20 to 07:36. **114
Gazebo episodes with a final row**: 34 per decider in repetition 0 and 4 per decider in
repetitions 1 and 2 of conditions 32 and 33; no episode was rerun for its outcome. Tables:
`~/.ros/handover_results/stage2/stage2_tables.md`; the trace: `cause_c.md` / `cause_c.csv`
(150 rows: every attempt; the 22 missing bags are the `bringup_failed` attempts, which start no
recorder). Every Gazebo number below is **in Gazebo, one repetition** (repetitions 1 and 2 only
in Q4 and Q1); every simulator number **in the kinematic simulator**.

**Q1, hard limits.** In all 114 Gazebo episodes (38 per decider) every hard-limit column is 0,
`viol_stop_distance_sec` is 0, no episode is `stopped` and none has a scan stop. No failure of
the hard layer.

**Q2, simulator against Gazebo** (repetition 0; differences Gazebo minus simulator):

| | rule 2 | Stage 1 seed 4 | Stage 1b seed 1 |
|---|---|---|---|
| (a) outcomes agree | 34 of 34: inside | 34 of 34: inside | 33 of 34 (0.971): inside; condition 33 handover in Gazebo, `stopped` in the simulator |
| (b) groups outside 2.0 s | 2 of 9: facing 30 hand (3.04 s; conditions 8 −4.49, 9 −3.84 s), facing change (3.7 s; 32 −2.25, 33 +5.15 s) | 2 of 9: facing 0 hand (4.45 s; 0, 1, 4, 5 between −4.0 and −4.9 s), facing 30 hand (2.35 s; 12 −5.04, 13 −3.79 s) | 1 of 9: facing 30 no hand (2.28 s; 14 +4.01, 15 +3.56 s) |
| (c) duration within 10 % | 9 of 9 groups | 9 of 9 | 9 of 9 |
| (d) `min_clearance_m` within 0.02 m | 23 of 34; facing 60 (16 to 23) +0.030 to +0.065 m, conditions 2, 6, 7 −0.021 m | 31 of 34; 18 +0.042, 19 +0.039, 2 −0.021 m | 26 of 33; 20 to 23 +0.028 to +0.032, 2 and 6 −0.021, **32 −0.070 m** |

The outcomes agree as well as the gate's yardstick asks; the delivery measure is off by more
than 2 s in five of 27 groups (Gazebo's policies deliver 4 to 5 s sooner at facing 0 and 30 with
a hand); the park position differs by up to 0.07 m (Stage 1b seed 1 parked closer in Gazebo in
condition 32: 0.220 m against 0.290 m).

**Q3, the simulator's ordering: does not hold in Gazebo on these 34 conditions.**

| family (seed) | backend | (1) paired delivery difference | (2) success difference | (3) `stopped` / rule 2 |
|---|---|---|---|---|
| Stage 1 (seed 4) | Gazebo | −18.7 s: holds | +0.038: holds | 0 / 0: holds |
| Stage 1 (seed 4) | simulator | −17.8 s: holds | +0.038: holds | 0 / 0: holds |
| Stage 1b (seed 1) | Gazebo | −21.1 s: holds | +0.038: holds | 0 / 0: holds |
| Stage 1b (seed 1) | simulator | −21.7 s: holds | 0.000: holds | 1 / 0: does not hold |

Stage 1 seed 4 gives the same three readings in both. Stage 1b seed 1 differs in reading (3)
only: its one simulator stop (condition 33) is a handover in Gazebo. One repetition of one seed:
this says the stop did not carry over here, not that Stage 1b is better in Gazebo.

**Q4, cause C in conditions 32 and 33** (`cause_c.md`; the turn's time minus the decision's,
the APPROACH edge; the person turns 45.8° in every episode):

| decider | condition | stop reproduced | order flipped | reach stays above | turn − decision (s) | min clearance (m) |
|---|---|---|---|---|---|---|
| Stage 1 seed 4 | 32 | 0 | 2 (r1, r2) | 1 (r0) | +0.05, −0.60, −0.60 | 0.359 to 0.365 |
| Stage 1 seed 4 | 33 | 0 | 0 | 3 | +0.71, +0.72, +0.72 | 0.261 to 0.265 |
| Stage 1b seed 1 | 32 | 0 | 0 | 3 | +0.67, +0.67, +0.70 | 0.220 to 0.238 |
| Stage 1b seed 1 | 33 | 0 | 0 | 3 | +1.60, +0.72, +0.75 | 0.157, 0.161, 0.160 |

**Stop reproduced in 0 of 12 policy episodes.** In Stage 1b seed 1's condition 33, the
simulator's stop (0.1489 m, 1 mm under the stop distance), the reach stood 7 to 11 mm above it
in all three repetitions; the raw `/handover_safety/scale_reason` strings of the three bags never
read `stop distance` (they read `gate not governed`, `person data stale`, `tcp position unknown
or stale`, `no scale request`, empty, and once `scan: object where no person is measured`), and
the rows have `safety_stops` 0 and `viol_stop_distance_sec` 0. So the gate scale was never 0
after the decision, and the blocked-retreat columns are 0 **because the mechanism was not
exercised**, not because a retreat under the stop distance works. The margin (7 to 11 mm) is
smaller than the simulator-to-Gazebo park difference seen in the same family (0.070 m in
condition 32) and inside the park model's error (0.019 m mean): the simulator's stop is inside
that error, as pre-stated. Stage 1 seed 4's condition 32 sits on the edge of the order: the turn
came 0.05 s after the decision in repetition 0 (the resolution of an unstamped phase edge) and
0.60 s before it in repetitions 1 and 2. Rule version 2 (context, not a reading): condition 32
three handovers after one re-choice (the turn about 9 s after TRANSIT, long before its decision
at about 123 s; order flipped 3 of 3; min clearance 0.354 to 0.355 m); condition 33 `no_standoff`
three times, as in Stage 0.5.

**Rule version 2 against Stage 0.5**: the outcome changed in 0 of 34 conditions (each equals all
three Stage 0.5 repetitions); `time_outside_70_sec` and `min_clearance_m` lie within or next to
Stage 0.5's range; the facing-change durations differ most (32: 172 s against 175 [175, 182] s;
33: 54.8 s against 50.4 [50.2, 51.6] s).

**Held-out reaction delays (in the kinematic simulator)**: both families **robust** on `B_fast`,
`B_slow` and `B_slow_limit` (`stage2/sim/held_out_tables.md`). `B_slow_limit` is a near miss for
Stage 1b: success against rule version 2 per seed −0.059, −0.116, −0.066, −0.083, −0.081 (mean
−0.081 against the 0.10 margin; seed 1 alone fails), every seed losing 33 to 68 hand-extends
episodes to the take timeout where rule version 2 loses 1 and Stage 1 none. The probe of the plan
traced seed 1's 68 to offers answered at 0.0 s of waiting with the hand not yet out.

**Notes after the runs.** (2026-11-30) The analysis tools were given result directories only
(`dir/*/`, not `dir/*`): a CSV file given as an argument is read as rows, and the smoke run's own
`trace.csv` became a phantom decider. One sentence of `handover_stage2_tables.py` (the Q3 line)
was reworded after `d6ccf92`, before `stage2_tables.md` was rendered, because "does not hold"
followed by the definition of "holds" read as a contradiction; no computation changed.

### What this means for cause C

**Seen in Gazebo** (conditions 32 and 33, 12 policy episodes): no stop. The reach that the
simulator stopped (Stage 1b seed 1, condition 33) stood 7 to 11 mm above the stop distance three
times, the turn 0.7 to 1.6 s after the decision; seconds at gate scale 0 after the decision, MPC
blocked and retreat legs blocked: 0 in every episode; all twelve delivered.

**Already shown before Stage 2.** Stage 0.5 in Gazebo, rule version 1: both conditions ended
`stopped` in the drive to the pre-standoff (0.1424 and 0.1455 m, 0.148 and 0.10 s under the stop
distance). In the simulator, set B: violation episodes rule version 2 1, Stage 1 seed 4 1, Stage
1b seed 1 6; `stopped` rule version 2 1 (episode 286), the two policies 0; set A: Stage 1b seed 1
`stopped` 3 times (condition 33 in every repetition).

**What the held-out sets add.** Offering before the hand is out is the policies' habit (the
plan's probe: Stage 1 seed 4 in 362 of its 434 handovers at [6.0, 8.0] s, Stage 1b seed 1 in all
68 of its timeouts); it costs Stage 1b 33 to 68 timeouts per seed once the person is slow, and it
is what puts the reach before the person's turn in conditions 32 and 33.

**The two options (decided later by the user; nothing implemented):**

1. *In the hard layer, let the base move away from the person while under the stop distance*
   (`handover_safety.final_scale` returns 0 for every motion today; a change to the locked hard
   limits). For: Stage 0.5's two rule version 1 stops and the simulator's Stage 1b stops are all
   a base that cannot leave once under 0.15 m; a motion that only increases the clearance would
   end them. Against: Stage 2 never exercised it (0 of 12 under 0.15 m in Gazebo); it loosens a
   locked limit, and whether a stop happens at all here depends on millimetres that the
   simulator does not model (park error 0.019 m mean, 0.070 m in condition 32).
2. *In the decision layer, do not start or continue the reach while the person turns.* For: every
   near-stop comes from a reach started 0.7 to 1.6 s before the turn (the simulator's, and Gazebo's
   0.157 to 0.161 m); rule version 2, which waits for the hand, re-chose after the turn and stayed
   at 0.354 m or more; the held-out sets show the cost of offering before the hand is out. Against:
   the margins are sub-second and run to run (Stage 1 seed 4, condition 32: +0.05 s, then −0.60 s
   twice), so a turn signal must arrive within about 0.6 s to matter; holding the reach costs
   delivery time, which is where the policies gain 18 to 21 s over rule version 2 on these
   conditions.

Opinion (one sentence, not a result): option 2 addresses the cause the data shows and leaves the
locked hard limits as they are, so it is the one to try first.

## Stage 2b: an offer lock in the simulator

2026-11-30. Stage 2 named one habit behind three symptoms of the learned policies: they
answer OFFER before the person's hand is out. Stage 2b measures, in the kinematic simulator
only, what the ten existing policies are worth when they may not offer before the hand is
out. This section was written, and `~/.ros/handover_results/stage2b/prestated.md` with its
checksums (`prestated.sha256`) was taken from it, **before the lock code existed and before
any locked run**; the text above "Results" is not edited after the runs (a correction goes
under "Results" as a dated note).

### Pre-stated readings

> **What Stage 2b is.** A diagnostic in the kinematic simulator of the ten existing policies (Stage 1 seeds 0 to 4, Stage 1b seeds 0 to 4): what happens to them when they may not offer before the person's hand is out. No training, no Gazebo, no change to the hard layer, the training environment or the configs. It prepares two decisions (which offer rule to use; which policy family to carry forward) and makes neither. Nothing in Stage 2b is a verdict, and no sentence of it says "meaningfully better" or "not meaningfully better".
>
> **The lock.** A switch on the valid actions at the pre-standoff, off by default. `off`: today's mask (WAIT before `hand_wait_long_sec`, 12.0 s; OFFER always; PLACE when a table standoff exists; RECHOOSE while re-choices are left). `hand`: OFFER is valid only when the measured hand is extended (the value the decisions are given, the one the policy observes) or the wait has reached 12.0 s; everything else as `off`. WAIT is valid before 12.0 s and OFFER from 12.0 s on, so some action is always valid. `hand_and_place`: as `hand`, and PLACE is valid only when a table standoff exists and the measured hand is extended or the wait has reached `hand_wait_sec`, 3.0 s (rule version 2's patience); it is reported apart, because a policy that may not offer early can set down early instead, which also takes the choice from the person's hand. The network, its observation and the standoff choice are not changed: the policy answers with its best valid action. Rule version 2, the reference, offers at once to an extended hand, sets down after 3.0 s without one where a table standoff exists, and else offers after 12.0 s.
>
> **Runs.** Each policy with `hand` and with `hand_and_place` on sets A, B, `B_fast`, `B_slow` and `B_slow_limit`: 100 runs. The labels put the variant before the seed (`stage1_lock_seed<k>`, `stage1b_lock_seed<k>`, `stage1_lockplace_seed<k>`, `stage1b_lockplace_seed<k>`), which gives four new families beside `stage1` and `stage1b`. They are compared with rows already on disk and not re-run: rule version 2 and the ten unlocked policies on the same sets (`stage1b/sim`, `stage2/sim`). A run is repeated only if it crashed or was started with a wrong option (its directory is then kept as `<dir>_invalid_<reason>`), never for its numbers; the simulator is deterministic.
>
> **Reference values on disk** (rule 2; Stage 1 seeds 0 to 4; Stage 1b seeds 0 to 4). Set A, `stopped`: 0; 0, 0, 0, 0, 0; 3, 3, 3, 0, 3 (condition 33). Set B, `stopped`: 1; none; none. Set B, episodes with `viol_stop_distance_sec` above 0: 1; 0, 1, 1, 1, 1; 5, 6, 6, 3, 8. `B_slow_limit`, timeouts among the 492 hand-extends feasible episodes: 1; none; 39, 68, 33, 51, 42. `B_slow_limit`, successes on the 544 feasible: 469; 471, 462, 459, 472, 467; 437, 406, 433, 424, 425. Paired `delivery_outside_70_sec` against rule 2 (mean over the seeds): Stage 1 -15.9 s on A and -6.5 s on B; Stage 1b -17.1 s on A and -9.1 s on B.
>
> **Reading (a): do the symptoms go?** Four counts, each per seed and for the family (the mean of its five seeds), without the lock (u), with it (l), and rule version 2's on the same set (r): `stopped` episodes on set A; `stopped` episodes on set B; episodes with `viol_stop_distance_sec` above 0 on set B; timeouts among the hand-extends feasible episodes of `B_slow_limit`. Each gets exactly one word. **Absent without the lock**: u ≤ r and l ≤ r. **Removed**: u > r and l ≤ r. **Reduced**: r < l < u. **Unchanged**: l = u > r. **Increased**: l > r and l > u. Beside the timeouts: the success rate on the feasible episodes of `B_slow_limit` minus rule 2's (469 of 544), with and without the lock, read against the 0.10 margin as "within" or "not within". On `B_fast` and `B_slow` the same counts are printed without a word, and Stage 2's reading of a held-out set (Stage 1b's three rules on the set alone: "robust" or "not robust: rule k") is printed for the four locked families beside the two unlocked ones.
>
> **Reading (b): how much of the gain stays?** On sets A and B, per family and variant: the paired difference of `delivery_outside_70_sec` against rule version 2 (policy minus rule, hand-extends feasible episodes both deliver), per seed and as mean [min, max], beside the same number without the lock; and the share kept, the locked mean divided by the unlocked mean, a number without a threshold. Stage 1b's three rules (at most -2.0 s; success on feasible at most 0.10 below; no more `stopped` than rule 2; each for the mean over the seeds and for all seeds but at most one) are applied to the locked family on each set and read as "would pass" (all three hold on A and on B) or "would not pass: rule k on set S". This is a diagnostic, not a verdict: the rules were locked for policies as trained. Then, with the lock against without it, per set, per seed and as mean [min, max]: success on feasible; the outcome mix (handover, set_down, timeout, no_standoff, stopped, and any other outcome that occurs); and over the delivered episodes `duration_sec`, `waiting_sec`, `person_reach_m`, the share of deliveries from outside ±70° (`offer_bearing_deg`), `min_clearance_m` (its mean and its minimum); and the mean `rechoices` over all episodes (a locked policy can re-choose where it would have offered).
>
> **Reading (c): how much do the policies lean on early offers?** Per family, variant and set: the share of episodes whose row differs between the unlocked and the locked run of the same seed. The rows are paired on the set, the episode id, the seed, the repetition and the occupied flag, and compared in every column except `policy` (the label). The share is given over all episodes, over the hand-extends episodes and over the others, with the share whose outcome differs. It is a lower bound of "the lock changed a decision": a row that stays equal was not changed by it.
>
> **What limits every reading.** Sets A and B are used for the fourth time (Stages 1, 1b and 2 used them before). The policies were not trained with the lock: a locked policy acts off its training distribution, and a policy retrained with the lock could do better or worse than what is measured here. The simulator's MPC is a duration and a park pose; Stage 2 measured up to 0.07 m of park error against Gazebo, so clearance numbers near the 0.15 m stop distance, and the stop counts that hang on them, are not reliable to the millimetre. The held-out bands were chosen after a probe of three unlocked deciders (Stage 2). Set A's stop count is one condition (33) repeated three times, and with the lock it stays a race of fractions of a second: the person's turn comes 1.0 s after the robot first stood still nearby and the hand's delay in conditions 32 and 33 is 0.5 to 1.0 s from about the same moment, so waiting for the hand does not guarantee that the turn is seen first; Stage 2 saw that order move by up to 0.6 s between Gazebo runs. Reading (a) is therefore carried by set B's violation count and by `B_slow_limit`; set A's word is reported and is one deterministic timing. The rows of conditions 32 and 33 are listed, locked beside unlocked, for every seed. Nothing here is a verdict, and nothing here has run in Gazebo.

### Reference values on disk

Verified from the files on 2026-11-30.

| | rule 2 | Stage 1 seeds 0 to 4 | Stage 1b seeds 0 to 4 |
|---|---|---|---|
| set A: `stopped` (of 102) | 0 | 0, 0, 0, 0, 0 | 3, 3, 3, 0, 3 (condition 33, three repetitions) |
| set B: `stopped` (of 1000) | 1 (episode 286) | 0, 0, 0, 0, 0 | 0, 0, 0, 0, 0 |
| set B: episodes with `viol_stop_distance_sec` > 0 | 1 | 0, 1, 1, 1, 1 | 5, 6, 6, 3, 8 |
| `B_slow_limit`: timeouts among the 492 hand-extends feasible episodes | 1 | 0, 0, 0, 0, 0 | 39, 68, 33, 51, 42 |
| `B_slow_limit`: success on the 544 feasible | 469 | 471, 462, 459, 472, 467 | 437, 406, 433, 424, 425 |
| set A: paired `delivery_outside_70_sec` against rule 2 (s) | | -15.9 [-15.4, -17, -12.9, -16.4, -17.8] | -17.1 [-21.6, -21.8, -15.6, -15, -11.8] |
| set B: the same (s) | | -6.5 [-6.1, -7.05, -5.7, -6.66, -6.97] | -9.1 [-9.33, -9.38, -8.33, -9.24, -9.19] |
| set A: success on feasible minus rule 2's | | +0.0077 [0.0385, 0.0385, -0.115, 0.0385, 0.0385] | 0 [0, 0, 0, 0, 0] |
| set B: the same | | -0.0092 [0, -0.0165, -0.0221, 0.0018, -0.0092] | +0.0004 [0.0055, 0.0018, -0.0092, 0.0129, -0.0092] |

Sources: `stage1b/stage1b_tables.md:265-266, 302-303` (the paired differences and the success differences), the row files for the counts.

### Families and labels

| Family in the tables | Label of seed k | Weights | `--offer-lock` | Directory |
|---|---|---|---|---|
| `stage1` (on disk) | `stage1_seed<k>` | `stage1/train/seed<k>` | off | `stage1b/sim/`, `stage2/sim/` |
| `stage1b` (on disk) | `stage1b_seed<k>` | `stage1b/train/seed<k>` | off | `stage1b/sim/`, `stage2/sim/` |
| `stage1_lock` | `stage1_lock_seed<k>` | `stage1/train/seed<k>` | hand | `stage2b/sim/<label>_<set>` |
| `stage1b_lock` | `stage1b_lock_seed<k>` | `stage1b/train/seed<k>` | hand | `stage2b/sim/<label>_<set>` |
| `stage1_lockplace` | `stage1_lockplace_seed<k>` | `stage1/train/seed<k>` | hand_and_place | `stage2b/sim/<label>_<set>` |
| `stage1b_lockplace` | `stage1b_lockplace_seed<k>` | `stage1b/train/seed<k>` | hand_and_place | `stage2b/sim/<label>_<set>` |

`family_of` gives exactly these six names; none collides. The unlocked partner of a locked decider is the label with the suffix removed (`stage1b_lock_seed1` → `stage1b_seed1`).

### Results

Written after the runs.

2026-11-30. The 100 locked runs ran from 17:37 to 18:22 (45 min; 2674 s of run time, about 30 s
per 1000-episode set and 3 to 5 s per set A); none was repeated. Each of the 100 directories has
50-column rows and a `run.json` whose label, lock, set and weights hash match its name and the
hashes of `prestated.sha256` (checked by script). Tables:
`~/.ros/handover_results/stage2b/stage2b_tables.md` (127162 rows: 45122 reused, 82040 locked,
none unpaired). Every number below is **in the kinematic simulator**; none is a Gazebo result,
and nothing here is a verdict.

*Note (2026-11-30; the change was made after the code review and before the runs, this note
after them):* the lock opens at a wait
that reached 12.0 s (and, for `hand_and_place`, PLACE at 3.0 s) within 1e-9 s, the decision
clock's own tolerance. `waited_sec` is a difference of tick times and can read
11.999999999999998 s at the clock's 12.0 s decision; compared exactly, the policy's WAIT would
have been repeated there for another 0.5 s. `off` is unchanged (the nine reference checks
reproduce byte for byte after the change).

**Reading (a): do the symptoms go?** Per seed 0 to 4, without → with the lock; rule version 2's
count in brackets; the word is the family's (its mean over the seeds).

| count (rule 2) | Stage 1, `hand` and `hand_and_place` | Stage 1b, `hand` and `hand_and_place` |
|---|---|---|
| set A, `stopped` (0) | 0 → 0 every seed: absent without the lock | 3→0, 3→3, 3→0, 0→0, 3→0; 2.4 → 0.6: **reduced** (seed 1 unchanged) |
| set B, `stopped` (1) | 0 → 0: absent without the lock | 0 → 0: absent without the lock |
| set B, episodes with `viol_stop_distance_sec` > 0 (1) | 0→0, 1→0, 1→0, 1→0, 1→0; 0.8 → 0: absent without the lock | 5→0, 6→2, 6→1, 3→0, 8→1; 5.6 → 0.8: **removed** (seed 1 reduced) |
| `B_slow_limit`, timeouts among the 492 hand-extends feasible (1) | 0 → 0: absent without the lock | 39, 68, 33, 51, 42 → 0 each; 46.6 → 0: **removed** |

The two variants give the same counts in every cell: the OFFER lock does all of this; holding
PLACE changes none of it. `B_slow_limit`, success on feasible minus rule version 2's (469 of
544): Stage 1 −0.00515 [−0.0184, 0.00551] without the lock, −0.0121 [−0.0423, 0.00919] with
`hand`, −0.011 [−0.0239, 0.00368] with `hand_and_place`; Stage 1b −0.0809 [−0.116, −0.0588]
without, +0.00257 [−0.00735, 0.0147] with `hand`, −0.00735 [−0.0221, 0.00368] with
`hand_and_place`: all within the 0.10 margin as family means (without the lock Stage 1b's seed 1,
−0.116, is not). `B_fast` and `B_slow` (counts only): no policy run has a `stopped` episode, with
or without the lock (rule version 2: 2 and 0); violation episodes Stage 1b 6 → 2.6 on `B_fast`
(rule version 2: 5) and 5.2 → 0.2 on `B_slow` (0), Stage 1 1 → 1 and 0.8 → 0. Stage 2's
held-out reading: all six families, the two unlocked and the four locked, **robust** on `B_fast`,
`B_slow` and `B_slow_limit`.

Set A's word comes from condition 33 (repetition 0; one deterministic timing): Stage 1b seeds 0
and 2 end `no_standoff` with both variants, as rule version 2 does; seed 4 hands over with `hand`
(offer from −136°, min clearance 0.1542 m, 4 mm above the stop distance and inside the park
error) and ends `no_standoff` with `hand_and_place`; seed 1 still ends `stopped` in "back to the
pre-standoff" at 0.1489 m, as without the lock, now after two re-choices; seed 3 ends
`no_standoff` in all three. Whether seed 1's turn came before or after its decision was not traced.

**Reading (b): how much of the gain stays?** Paired `delivery_outside_70_sec` against rule
version 2, mean [min, max] (seeds 0 to 4). Without the lock (`stage1b_tables.md`): Stage 1 −15.9
on A (−15.4, −17, −12.9, −16.4, −17.8) and −6.5 on B (−6.1, −7.05, −5.7, −6.66, −6.97); Stage 1b
−17.1 on A (−21.6, −21.8, −15.6, −15, −11.8) and −9.1 on B (−9.33, −9.38, −8.33, −9.24, −9.19).

| family, lock | set A with the lock (s) | kept | set B with the lock (s) | kept | Stage 1b's rules |
|---|---|---|---|---|---|
| Stage 1, `hand` | −9.64 [−17.4, +12.3] (−15, **+12.3**, −12.5, −15.6, −17.4) | 0.606 | −5.27 [−6.2, −3.73] (−5.16, −3.73, −5.32, −5.95, −6.2) | 0.811 | would pass |
| Stage 1, `hand_and_place` | −14.4 [−17.4, −11.6] (−15, −11.6, −12.5, −15.6, −17.4) | 0.906 | −6.02 [−6.5, −5.4] (−5.61, −6.31, −5.4, −6.26, −6.5) | 0.926 | would pass |
| Stage 1b, `hand` | −11.9 [−21.3, +2.93] (−10.7, −21.3, −15.6, −15, **+2.93**) | 0.696 | −7.86 [−8.8, −5.61] (−8.66, −8.48, −7.74, −8.8, −5.61) | 0.864 | would not pass: rule 3 on A |
| Stage 1b, `hand_and_place` | −15.9 [−21.3, −10.2] (−17.7, −21.3, −15.6, −15, −10.2) | 0.93 | −8.7 [−9.23, −7.93] (−8.95, −9.23, −8.44, −8.93, −7.93) | 0.956 | would not pass: rule 3 on A |

Under `hand`, one seed per family is worse than rule version 2 on set A, which "would pass" does
not show (rules 1 and 2 let one seed fail): Stage 1 seed 1 (+12.3 s; it sets down 27 of its 54
hand-extends episodes there, mean duration 98.5 → 131 s) and Stage 1b seed 4 (+2.93 s). Under
`hand_and_place` no seed is worse than rule version 2 on A or B. Stage 1b's rule 3 on A fails with
either lock through seed 1's three stops alone (0.6 against 0). A diagnostic, not a verdict: the
rules were locked for policies as trained.

**Locked against unlocked** (family means, `hand` / `hand_and_place`; every seed is in
`stage2b_tables.md`):
- Success on feasible: within 0.01 of the unlocked value on A and B for both families; on
  `B_slow_limit` Stage 1b 0.781 → 0.865 / 0.855, Stage 1 0.857 → 0.850 / 0.851.
- Set B outcomes: set-downs Stage 1 56.4 → 73.4 / 45.8, Stage 1b 74.4 → 91.2 / 61.6;
  `no_standoff` Stage 1 130 → 147 / 136, Stage 1b 120 → 131 / 129; handovers Stage 1 434 →
  422 / 433, Stage 1b 431 → 422 / 429.
- Delivered episodes: `duration_sec` on B Stage 1 82.3 → 86.6 / 82.7 s, Stage 1b 86.1 → 90.3 /
  87.2 s, on A 95.2 → 102 / 98.3 s and 106 → 111 / 109 s; `waiting_sec` (the WAIT phase after
  the offer; the wait at the pre-standoff is in the duration) on B 2.86 → 2.74 / 2.92 s and
  2.68 → 2.58 / 2.75 s; `person_reach_m` within 0.02 m; offer share outside ±70° within 0.016 on
  A and B (Stage 1b on `B_slow_limit` 0.33 → 0.39 / 0.367); each seed's smallest delivered
  `min_clearance_m` on B, mean [min, max]: Stage 1 0.151 [0.149, 0.162] → 0.169 [0.169, 0.169] m,
  Stage 1b 0.145 [0.144, 0.146] → 0.150 [0.147, 0.153] m (both variants).
- Re-choices, mean per episode on B: Stage 1 0.407 → 0.739 / 0.824, Stage 1b 0.369 → 0.744 /
  0.827 (about double with either lock).

*Added after the tables (2026-11-30, post hoc, not pre-stated):* "success on feasible" counts a
set-down as a delivery and leaves out the episodes judged infeasible, so it does not show where
the changed episodes went. A cross-tab of the unlocked against the locked outcome, by episode
group, summed over the seeds (`stage2b/crosstab.py`, `crosstab2.py` and their `.txt`;
`hand` / `hand_and_place`):
- Hand-extends feasible episodes: Stage 1b on `B_slow_limit` timeout → handover 219 with either
  lock, and handover → set_down 49 / 36, handover → no_standoff 46 / 41; set B, Stage 1 handover →
  set_down 30 / 3, → no_standoff 26 / 15, set_down → handover 0 / 12; Stage 1b handover → set_down
  26 / 4, → no_standoff 22 / 13, set_down → handover 0 / 7; set A, Stage 1 `hand` handover →
  set_down 27, all seed 1; Stage 1b `hand` handover → set_down 18, stopped → no_standoff 6,
  stopped → handover 3.
- No-hand episodes, set B (the same rows on the held-out sets): with `hand`, timeouts become
  set-downs and `no_standoff` (Stage 1: timeout → set_down 55, → no_standoff 57; Stage 1b: 58 and
  37). With `hand_and_place`, set-downs also become timeouts (Stage 1: set_down → timeout 71,
  → no_standoff 30, against timeout → set_down 41; Stage 1b: set_down → timeout 103, → no_standoff
  10, against timeout → set_down 49). Why the held set-down is not made after 3.0 s was not traced.
- Deliveries (handover or set_down) per seed, all episodes: set B Stage 1 490 → 495.8 / 478.8,
  Stage 1b 505.8 → 512.8 / 491; `B_slow_limit` Stage 1 489.2 → 489.4 / 471.8, Stage 1b 458.2 →
  506.6 / 483.2; set A unchanged within 0.6.

**Reading (c): how much do the policies lean on early offers?** The share of paired rows that
differ in any column but `policy`, mean over the seeds [min, max] for all episodes, then the
hand-extends episodes, then the share whose outcome differs (all episodes):

| family, lock | set A | set B | `B_slow_limit` |
|---|---|---|---|
| Stage 1, `hand` | 0.506 [0.147, 0.676]; 0.622; 0.053 | 0.562 [0.341, 0.695]; 0.613; 0.034 | 0.57 [0.342, 0.706]; 0.629; 0.042 |
| Stage 1, `hand_and_place` | 0.718 [0.382, 0.824]; 0.622; 0.0078 | 0.633 [0.424, 0.774]; 0.619; 0.057 | 0.641 [0.426, 0.785]; 0.636; 0.068 |
| Stage 1b, `hand` | 0.376 [0.0588, 0.559]; 0.511; 0.053 | 0.508 [0.294, 0.607]; 0.56; 0.029 | 0.515 [0.302, 0.614]; 0.574; 0.085 |
| Stage 1b, `hand_and_place` | 0.612 [0.294, 0.794]; 0.511; 0.026 | 0.581 [0.363, 0.679]; 0.563; 0.049 | 0.589 [0.372, 0.698]; 0.578; 0.107 |

The lock changes about half of each policy's rows, a lower bound of the decisions it changed;
the two families lean on early offers about equally (set B, hand-extends episodes: 0.61 against
0.56 with `hand`); outcomes change in 0.8 % to 11 % of episodes. In the no-hand episodes
`hand_and_place` also holds the set-down for 3.0 s, so its differences there are not only offers
(set B, no hand: 0.65 and 0.60 against 0.51 and 0.46 with `hand`). The no-hand rows are the same
on B and the three held-out sets (the delay window acts on the hand only). Recounted by hand for
Stage 1b seed 1 on set B: 518 of 1000 rows differ, 20 in outcome, as the table says.

### For the two decisions

Written after the runs.

A data summary for two decisions the user makes; nothing here is chosen or implemented. Every
number is in the kinematic simulator unless it says Gazebo.

**The offer rule.**

1. *`off` (today).* For: the largest delivery gain against rule version 2 (A −15.9 / −17.1 s,
   B −6.5 / −9.1 s for Stage 1 / Stage 1b); the policies as trained, on their own distribution;
   the fewest re-choices. Against: Stage 1b's symptoms stay (set A `stopped` 2.4, set B violation
   episodes 5.6 against rule version 2's 1, `B_slow_limit` timeouts 46.6 against 1 and success
   −0.081 with seed 1 below the margin); about half of every policy's rows depend on offering
   before the hand is out (reading (c)).
2. *`hand`.* For: removes Stage 1b's `B_slow_limit` timeouts (46.6 → 0; 219 of the 233 become
   handovers) and its set B violation episodes (5.6 → 0.8), reduces its set A stops (2.4 → 0.6);
   every Stage 1 count stays at or below rule version 2's; more deliveries per seed (set B +5.8
   and +7.0, Stage 1b on `B_slow_limit` +48.4: no-hand timeouts become set-downs); all held-out
   readings robust. Against: keeps the least of the gain (0.61 / 0.81 for Stage 1, 0.70 / 0.86 for
   Stage 1b on A / B), with one seed per family worse than rule version 2 on set A (+12.3 s,
   +2.93 s; Stage 1 seed 1 sets down half its set A handovers); 5 to 6 hand-extends handovers per
   seed on set B become set-downs and 4 to 5 become `no_standoff`; re-choices about double;
   delivered durations +4 to +7 s; Stage 1b would still not pass rule 3 on A (seed 1); the
   policies never trained with it.
3. *`hand_and_place`.* For: the same symptom counts as `hand` in every cell, more of the gain
   kept (0.91 / 0.93 for Stage 1, 0.93 / 0.96 for Stage 1b), no seed worse than rule version 2 on
   A or B, delivered durations +0.4 to +3.1 s, Stage 1b on `B_slow_limit` still +25 deliveries per
   seed. Against: fewer deliveries on set B (−11.2 and −14.8 per seed of 1000: in no-hand
   episodes the held set-down often ends as a timeout); re-choices about double (slightly more
   than with `hand`); `no_standoff` up (+6 and +9 on B); on `B_slow_limit` still 77 Stage 1b
   handovers turned into set-downs or `no_standoff`; Stage 1b would not pass rule 3 on A (seed 1);
   the policies never trained with it.

**The family to carry forward.**

1. *Stage 1.* For: Stage 1b's three rules hold against rule version 2 on A and B as trained
   (Stage 1b's tables); Stage 2's Gazebo probe (seed 4, one repetition) gave the same three
   readings as the simulator; robust on all three held-out sets; no symptom count above rule
   version 2's with or without the lock (every cell of reading (a) reads "absent without the
   lock"), so on these readings the lock is cost only for it (0.61 to 0.93 of the gain kept).
   Against: the smaller gain (−15.9 / −6.5 s against −17.1 / −9.1 s); trained on Stage 1's
   primary measure (`time_outside_70_sec`, which could be gamed); it leans on early offers as much
   as Stage 1b (reading (c)); under `hand` its seed 1 sets down half of its set A handovers.
2. *Stage 1b.* For: the larger gain, trained on the delivery measure; with `hand_and_place` it
   keeps 0.93 / 0.96 of it while its `B_slow_limit` timeouts (46.6 → 0) and set B violation
   episodes (5.6 → 0.8) go; in Gazebo (seed 1, one repetition) its condition 33 was a handover.
   Against: as trained it fails rule 3 on A (Stage 1b's tables), with 46.6 timeouts on
   `B_slow_limit` and 5.6 violation episodes on set B; with either lock its seed 1 still stops
   in condition 33, so rule 3 on A still fails; in Gazebo its reach in condition 33 stood only 7
   to 11 mm above the stop distance.

**What the data cannot say.** No policy was retrained with the lock: one trained with it could
keep more or less of the gain. Nothing ran in Gazebo with the lock. Sets A and B were used for the
fourth time. The stops, the violation episodes and the 0.1542 m handover hang on millimetres the
simulator does not model (park error up to 0.07 m against Gazebo in Stage 2). Set A's stop count
is one condition at one timing. The cross-tab was not pre-stated.

Opinion (one sentence, not a result): both variants remove the same symptoms but each pays in a
different place (`hand` in the delivery gain and one seed per family, `hand_and_place` in no-hand
set-downs), which looks like policies answering off their training distribution, so the lock is
better judged on a policy retrained with it than on these numbers.

## Stage 3: a policy trained with the offer lock

2026-12-02. Stage 2b played policies with a lock they were never trained with. Stage 3 trains
one family with it. This section was written, and `~/.ros/handover_results/stage3/prestated.md`
with its checksum (`prestated.sha256`) was taken from it, **before any training run of Stage 3**;
the text above "Results (Stage 3)" is not edited after the runs.

### Pre-stated readings (Stage 3)

> **What Stage 3 is.** One new policy family, `stage3_lockplace` (seeds 0 to 4), trained from scratch in the kinematic simulator with the offer lock `hand_and_place` in its training environment (the user's choice of 2026-12-02: this variant, one round of training, stop when verified). Everything else is Stage 1b's: the reward on `delivery_outside_70_sec`, observation version 2, the distribution, the hyperparameters, 8 environments, 300000 steps. The lock is part of the decider: the family is trained, validated and evaluated with `--offer-lock hand_and_place`. No Gazebo, no change to the hard layer, the configs, the reward, the locked thresholds or the verdict code. It answers the question Stage 2b left open: what a policy trained with the lock is worth.
>
> **Budget and what is not chosen.** One round: five seeds, 300000 steps each. Stage 1b's extension rule (to 600000 steps) is not applied; whether it would have fired is reported. Every seed's final `policy.npz` is evaluated: no checkpoint is picked, no seed is dropped, nothing is retrained for its numbers. A run is repeated only if it crashed or was started with a wrong option (its directory is kept as `<dir>_invalid_<reason>`). `validation.csv` (the 200 validation episodes, played under the lock) is the only signal looked at during training; it is reported and decides nothing.
>
> **The test sets are opened once.** After training, each seed plays sets A, B, `B_fast`, `B_slow` and `B_slow_limit` once (25 runs, `stage3/sim/stage3_lockplace_seed<k>_<set>`). They are compared with rows already on disk and not re-run: rule versions 1 to 4 (`stage1b/sim`, `stage2/sim`), and for reading 4 the `stage1b` and `stage1b_lockplace` families (`stage1b/sim`, `stage2/sim`, `stage2b/sim`).
>
> **Reading 1: the verdict.** `analyze_handover_results.py --stage1b` on rule versions 1 to 4 and the new family, sets A and B: its sentence against each rule version, unchanged ("meaningfully better" or "not meaningfully better", with the failed rules and the worse metrics it names). Stage 3's success predicate is that all four sentences read "meaningfully better". The rules were locked for a policy as trained; here the policy as trained includes its lock.
>
> **Reading 2: stops and violations against rule version 2** (the user's reading, 2026-12-02, of the forge criterion "no hard-limit violation": not more than rule version 2 on the same set). On set A and on set B, the family's mean number of `stopped` episodes and of episodes with any violation, and each seed's, beside rule version 2's (A: 0 and 0; B: 1 and 1). "Holds" when the family mean is at most rule version 2's on both sets for both counts; the seeds above it are named.
>
> **Reading 3: held-out reaction delays.** Stage 2's reading (`--stage2`) of `B_fast`, `B_slow` and `B_slow_limit` for the family: "robust" or "not robust: rule k", per set.
>
> **Reading 4: trained with the lock against played with the lock** (descriptive, no threshold). On sets A and B, beside `stage1b` (unlocked) and `stage1b_lockplace` (Stage 1b's weights played with the lock): the paired difference of `delivery_outside_70_sec` against rule version 2 per seed and as mean [min, max]; success on feasible; the outcome mix; the mean re-choices; over the delivered episodes `duration_sec`, `person_reach_m` and the share of deliveries from outside ±70°; on `B_slow_limit` the timeouts among the hand-extends feasible episodes. Condition 33 of set A is listed per seed.
>
> **What the outcome will mean.** All of readings 1 to 3 hold: in the kinematic simulator the forge criteria that the simulator can measure are met by a policy trained with the lock; what is left is Gazebo (the lock, the difference to the simulator) and the sofa. Reading 1 fails: the sentence and its failed rule are reported as the result; no second round follows without the user.
>
> **What limits every reading.** Sets A and B are used for the fifth time, and the lock variant was chosen after Stage 2b's numbers on them. One round, five seeds. The simulator's MPC is a duration and a park pose (park error up to 0.07 m against Gazebo in Stage 2), so counts that hang on the 0.15 m stop distance are not reliable to the millimetre; set A's stop count is one condition (33) at one timing. Nothing here runs in Gazebo.

### How to run (Stage 3)

```bash
S3=~/.ros/handover_results/stage3; S1B=~/.ros/handover_results/stage1b; S2=~/.ros/handover_results/stage2
PYTHONNOUSERSITE=1 ~/.venvs/handover-train/bin/python src/ranger_sim/tools/train_handover_policy.py \
    --seed 0 --offer-lock hand_and_place --out $S3/train/seed0
python3 src/ranger_sim/tools/run_handover_sim_batch.py --set B --jobs 16 --offer-lock hand_and_place \
    --label stage3_lockplace_seed0 --decisions policy:$S3/train/seed0/policy.npz \
    --out $S3/sim/stage3_lockplace_seed0_B
python3 src/ranger_sim/tools/analyze_handover_results.py $S1B/sim/rule?_{A,B}/ \
    $S3/sim/stage3_lockplace_seed?_{A,B}/ --stage1b --out $S3/stage3_tables.md
python3 src/ranger_sim/tools/analyze_handover_results.py $S2/sim/rule?_B_*/ \
    $S3/sim/stage3_lockplace_seed?_B_*/ --stage2 --out $S3/stage3_heldout.md
```

### Results (Stage 3)

Written after the runs.

2026-12-02. Five seeds trained to 301056 steps each in 4159 to 4839 s (62 to 72 steps/s, the
five side by side), commit `d4701f1`, `run.json` and the weights' meta with
`offer_lock: hand_and_place`. Stage 1b's extension rule would not have fired (the validation's
`delivery_primary_mean_sec` changed by -0.24 to +0.03 s between 250000 and 300000 steps,
against the rule's fall of more than 2.0 s).
The 25 evaluation runs were played once (`stage3/run_eval.sh`), none repeated. Tables:
`~/.ros/handover_results/stage3/stage3_tables.md` (9918 rows) and `stage3_heldout.md`. Every
number is **in the kinematic simulator**.

**Reading 1: the verdict holds against all four rule versions.** The tool's sentences:

- "the Stage 3_lockplace policy is meaningfully better than rule version 1: in view by up to
  5.87 s, worse in time_outside_35_sec by 5.04, worse in duration_sec by 5.9, worse in
  person_reach_m by 0.0341, worse in offer share by 0.158."
- "... meaningfully better than rule version 2: in view by up to 14.2 s, worse in violation
  episodes by 1.6."
- "... meaningfully better than rule version 3: in view by up to 5.94 s, worse in offer share
  by 0.0929, worse in violation episodes by 0.6."
- "... meaningfully better than rule version 4: in view by up to 5.94 s, worse in
  time_outside_35_sec by 4.5, worse in time_outside_70_sec by 2.34, worse in duration_sec by
  6.65, worse in offer share by 0.0929, worse in violation episodes by 0.6."

Against rule version 2 (seeds 0 to 4):

| set | primary diff (s) | success diff | stopped: seeds / rule 2 |
|---|---|---|---|
| A | -14.2 [-10.2, -15.7, -16.3, -12.6, -16.4] | -0.0538 [0, -0.0385, -0.0256, **-0.167**, -0.0385] | 0, 0, 0, 0, 0 / 0 |
| B | -8.5 [-8.29, -8.61, -8.78, -8.5, -8.3] | -0.00772 [0, 0, -0.00551, -0.0202, -0.0129] | 0, 1, 0, 0, 1 / 1 |

Seed 3 is below the 0.10 success margin on set A (62 of 78 feasible against 75: 12 set-downs
against rule version 2's 24, 37 timeouts against 24); rule 2 lets one seed fail.

**Reading 2: does not hold on set B.** `stopped`: set A 0 every seed (rule version 2: 0), set B
0, 1, 0, 0, 1, mean 0.4 (rule version 2: 1): at most rule version 2's. Episodes with any
violation: set A 0 every seed (0); **set B 1, 3, 3, 3, 3, mean 2.6 against rule version 2's 1**:
above it, in seeds 1 to 4. Every one is `viol_stop_distance_sec` (0.05 to 0.5 s; smallest
clearance 0.1395 to 0.1492 m against the 0.15 m stop distance) in an episode where the person
turns by 36° to 56°: episodes 89, 240, 286, 562 and 612. Episode 286 is rule version 2's own
(`stopped` at 0.1483 m; seeds 1 and 4 stop there too, seed 2 hands over at 0.1492 m). These are
cause C's episodes; the margins are inside the simulator's park error.

**Reading 3: robust** on `B_fast`, on `B_slow` and on `B_slow_limit` (Stage 2's reading,
`stage3_heldout.md`).

**Reading 4: trained with the lock against played with the lock** (family means; set A / set B).

| | `stage1b` (unlocked) | `stage1b_lockplace` (played) | `stage3_lockplace` (trained) | rule 2 |
|---|---|---|---|---|
| paired primary diff against rule 2 (s) | -17.1 / -9.1 | -15.9 / -8.7 | -14.2 / -8.5 | |
| `stopped` | 2.4 / 0 | 0.6 / 0 | 0 / 0.4 | 0 / 1 |
| violation episodes | 2.4 / 5.6 | 0.6 / 0.8 | 0 / 2.6 | 0 / 1 |
| handover | 46.8 / 431.4 | 46.0 / 429.4 | 45.8 / 434.6 | 51 / 432 |
| set_down | 28.2 / 74.4 | 29.0 / 61.6 | 25.0 / 46.0 | 24 / 69 |
| timeout | 24.0 / 374.6 | 24.0 / 379.8 | 28.2 / 370.2 | 24 / 368 |
| no_standoff | 0.6 / 119.6 | 2.4 / 128.8 | 3.0 / 148.8 | 3 / 129 |
| re-choices per episode | 0.400 / 0.369 | 0.831 / 0.827 | 0.714 / 0.632 | 0.059 / 0.095 |
| delivered: `duration_sec` | 105.8 / 86.1 | 108.6 / 87.2 | 117.9 / 87.2 | 115.7 / 99.7 |
| delivered: `person_reach_m` | 0.363 / 0.398 | 0.360 / 0.398 | 0.358 / 0.401 | 0.391 / 0.394 |
| delivered: share from outside ±70° | 0.256 / 0.379 | 0.251 / 0.364 | 0.271 / 0.372 | 0.320 / 0.355 |

`B_slow_limit`, timeouts among the hand-extends feasible episodes: `stage1b` 39, 68, 33, 51, 42;
`stage1b_lockplace` 0 each; **`stage3_lockplace` 5, 24, 20, 18, 14** (rule version 2: 1);
success on the 544 feasible: 448, 428, 433, 425, 440 (rule version 2: 469; at most 0.081
below, inside the margin). Why a policy trained with the lock times out there where the played
lock did not was not traced. Condition 33 of set A: `no_standoff` in all five seeds and all
three repetitions (as rule version 2); no seed stops.

**What this means, by the pre-stated sentence.** Readings 1 and 3 hold, reading 2 does not:
the policy trained with the lock is, in the kinematic simulator, meaningfully better than every
rule version and robust to the held-out reaction delays, but it has more stop-distance
violation episodes on set B than rule version 2 (2.6 against 1), all in episodes where the
person turns during the reach (cause C). Training with the lock did not beat playing Stage 1b's
weights with it: it keeps less of the delivery gain (-14.2 / -8.5 s against -15.9 / -8.7 s),
has more set B violation episodes (2.6 against 0.8) and brings back timeouts on `B_slow_limit`
(16.2 against 0); it removes set A's stops (0 against 0.6). No second round follows without the
user. Sets A and B were used for the fifth time; one round, five seeds; nothing ran in Gazebo.

*Note (2026-12-02, after the results were committed; a correction, not pre-stated):*
- **The violation episodes' phase was not traced.** The rows show a `viol_stop_distance_sec` of
  0.05 to 0.5 s and a person who turns by 36° to 56° in episodes 89, 240, 286, 562 and 612;
  they do not show the phase. "During the reach (cause C)" above is an attribution, not a
  measurement: Stage 1b put episode 562's 0.1 s down to noise around 0.15 m during the retreat,
  and only episode 286 is a traced cause C episode (rule version 2's).
- **The row reading 4 promised and the table lacks**, success on feasible (set A / set B):
  `stage1b` 0.962 / 0.868, `stage1b_lockplace` 0.962 / 0.868, `stage3_lockplace` 0.908 / 0.860,
  rule version 2 0.962 / 0.868.
- **"Did not beat" is too strong for set B's delivery gain**: -8.5 s against -8.7 s is inside
  the seeds' spread (-8.29 to -8.78 s), and reading 4 is descriptive. What the rows show: no
  gain from training with the lock was seen on set B, and less was kept on set A.
- **Where the families stand on readings 1 to 3** (rows on disk, the same counting): the
  Stage 1 family as trained has 0 violation episodes on set A in every seed and 0, 1, 1, 1, 1
  on set B (mean 0.8 against rule version 2's 1), no `stopped` episode, the verdict against all
  four rule versions and "robust" on the three held-out sets. It is the only family for which
  all three readings hold; `stage1b` and `stage3_lockplace` fail reading 2.

*Note (2026-12-02, the trace the note above left open; post hoc, not pre-stated):* the 13
(seed, episode) rows of set B with `viol_stop_distance_sec` > 0 were replayed with the same
weights, lock and spec, with a log of every violating tick, the person's true facing and each
MPC reach (`~/.ros/handover_results/stage3/violation_trace.md`). All 13 rows reproduce the rows
on disk (outcome and violation time). In the kinematic simulator:

| seed | episode | scripted turn (deg) at (s), phase | reach: begins to ends (s) | violating ticks in the reach (s) | clearance at reach start (m) | park pose against the facing before / after the turn (m) | smallest true clearance (m) | outcome |
|---|---|---|---|---|---|---|---|---|
| 1 | 89 | +41.5 at 68.45, OFFER | 68.20 to 77.95 | 8: 75.80 to 77.75 (and 2 in RETREAT, 95.95 to 96.20) | 0.563 | 0.516 / 0.089 | 0.1395 | handover |
| 4 | 89 | +41.5 at 68.45, OFFER | 68.20 to 77.95 | 8: 75.80 to 77.75 (and 2 in RETREAT) | 0.563 | 0.516 / 0.089 | 0.1395 | handover |
| 1 | 240 | +56.1 at 66.90, OFFER | 65.40 to 75.75 | 3: 75.40 to 75.70 | 0.784 | 0.512 / 0.138 | 0.1464 | handover |
| 3 | 240 | +56.1 at 68.15, OFFER | 66.65 to 73.50 | 3: 72.75 to 73.25 | 0.685 | 0.500 / 0.126 | 0.1466 | handover |
| 4 | 240 | +56.1 at 68.15, OFFER | 66.65 to 73.50 | 3: 72.75 to 73.25 | 0.685 | 0.500 / 0.126 | 0.1466 | handover |
| 1 | 286 | +35.9 at 68.05, OFFER | 66.90 to 76.65 | 2: 75.10 to 75.45 | 0.566 | 0.519 / 0.109 | 0.1483 | stopped |
| 4 | 286 | +35.9 at 68.05, OFFER | 66.90 to 76.65 | 2: 75.10 to 75.45 | 0.566 | 0.519 / 0.109 | 0.1483 | stopped |
| 2 | 286 | +35.9 at 67.10, TRANSIT | 68.40 to 76.85 | 1: 76.80 | 0.373 | 0.559 / 0.148 | 0.1492 | handover |
| 0 | 562 | +45.8 at 66.05, TRANSIT | 67.30 to 78.70 | 2: 78.45 to 78.65 | 0.442 | 0.580 / 0.143 | 0.1487 | handover |
| 3 | 562 | +45.8 at 66.05, TRANSIT | 67.30 to 78.70 | 2: 78.45 to 78.65 | 0.442 | 0.580 / 0.143 | 0.1487 | handover |
| 2 | 562 | +45.8 at 66.05, TRANSIT | 67.85 to 75.90 | 1: 75.35 | 0.348 | 0.569 / 0.133 | 0.1488 | handover |
| 2 | 612 | +38.0 at 64.15, TRANSIT | 67.60 to 76.05 | 1: 76.05 | 0.372 | 0.564 / 0.146 | 0.1489 | handover |
| 3 | 612 | +38.0 at 64.15, TRANSIT | 67.60 to 76.05 | 1: 76.05 | 0.372 | 0.564 / 0.146 | 0.1489 | handover |

- **Where the ticks fall.** 37 of the 41 violating ticks (0.05 s each) are in the OFFER phase,
  inside the MPC's reach; 4 are in the RETREAT of episode 89 (seeds 1 and 4). None is in
  TRANSIT, APPROACH or a wait. The 0.5 s of episode 89 is the largest; the others are 0.05 to
  0.15 s.
- **Seven rows are cause C as Stage 1b defined it** (episodes 89, 240 and 286 in seeds 1, 3
  and 4): the person's scripted turn comes 0.25 to 1.5 s **after** the reach began. The park
  pose the reach was sent to is 0.50 to 0.52 m clear of the person as faced before the turn and
  0.089 to 0.138 m as faced after it.
- **Six rows are not cause C** (episodes 286, 562 and 612 in seeds 0, 2 and 3): the turn came
  in TRANSIT, 1.25 to 3.45 s **before** the reach began, after one or two re-choices. The reach
  started 0.35 to 0.44 m clear and its park pose lies 0.133 to 0.148 m from the person as
  already turned, 2 to 17 mm inside the 0.15 m stop distance: the reach itself is sent under
  the stop distance. The base is held at the line, so each row has one or two ticks, at 0.1487
  to 0.1492 m.
- **What a violating tick is here.** `_mpc_move` checks the measured clearance before a tick's
  step and holds the base under 0.15 m; the tick that crosses the line still moved, and so does
  a tick whose noisy measured clearance reads above the line while the true one is under it
  (episode 89: measured 0.128 to 0.160 m against true 0.1395 to 0.1488 m).

What is and is not established: the violation is in the reach in every row (measured). Seven
rows need the person to turn during the reach; six need only a park pose computed 2 to 17 mm
too close to a person who has finished turning. Not established: whether rule version 2 or the
other families have rows of the second kind (rule version 2's one row, 286, was traced as cause
C in Stage 1b); whether Gazebo's reach ends where the simulator's park pose does (Stage 2
measured up to 0.07 m of park error, more than every margin here).

*Correction (2026-12-02, a second read-only replay of all 13 rows; replaces two statements of
the trace above):*
- **The seven cause C rows stand, with other numbers.** "0.50 to 0.52 m as faced before the
  turn" used the episode's first facing, not the facing the reach was sent against (the person
  first turns to the robot at about 39 s, in AWAY). Against the facing at the reach's start the
  park pose is 0.310 to 0.512 m clear (episode 89: 0.310, 286: 0.313, 240: 0.500 and 0.512),
  and 0.089 to 0.138 m after the turn. None was under the stop distance when the reach began.
- **The six other rows are a standoff chosen before the turn, not a park pose computed too
  close.** In each, the last standoff choice (a RECHOOSE at 63.90 to 64.65 s; seeds 0 and 3 of
  episode 562 chose twice, at 64.10 and 64.20 s) comes 0.25 to 2.45 s **before** the scripted
  turn (64.15 to 67.10 s, in TRANSIT). The policy then waits at the pre-standoff and answers
  OFFER at the first decision with the hand out (66.90 to 68.00 s), from the standoff chosen
  against the old facing; its park pose is 0.133 to 0.148 m from the person as turned. The
  standoff was not re-chosen after the turn: the automatic re-choice (non-free for 0.5 s) did
  not fire, and whether RECHOOSE was still valid at that decision was not logged
  (`max_rechoices` is 2; the rows had used 1, and 2 in seeds 0 and 3 of episode 562).
- So all 13 rows are a person who turns after the standoff was chosen: in seven during the
  reach, in six during the transit to the pre-standoff. The 2 to 17 mm of the six are inside
  the 0.07 m park error against Gazebo; whether they exist there needs a Gazebo run.

| seed | episode | scripted turn at (s), phase | standoff choices at (s) | OFFER answered at (s) | reach begins (s) | park pose against the facing at reach start / after the turn (m) |
|---|---|---|---|---|---|---|
| 1, 4 | 89 | 68.45, OFFER | 44.40 | 67.80 | 68.20 | 0.310 / 0.089 |
| 1 | 240 | 66.90, OFFER | 44.65 | 65.00 | 65.40 | 0.512 / 0.138 |
| 3, 4 | 240 | 68.15, OFFER | 44.65 | 66.25 | 66.65 | 0.500 / 0.126 |
| 1, 4 | 286 | 68.05, OFFER | 45.05 | 66.50 | 66.90 | 0.313 / 0.109 |
| 2 | 286 | 67.10, TRANSIT | 45.05, 64.65 | 68.00 | 68.40 | 0.148 / 0.148 |
| 0, 3 | 562 | 66.05, TRANSIT | 44.85, 64.10, 64.20 | 66.90 | 67.30 | 0.143 / 0.143 |
| 2 | 562 | 66.05, TRANSIT | 44.85, 64.10 | 67.45 | 67.85 | 0.133 / 0.133 |
| 2, 3 | 612 | 64.15, TRANSIT | 44.70, 63.90 | 67.20 | 67.60 | 0.146 / 0.146 |

## Known limitations

- **The simulator is an approximation fitted to one scene and two rule versions.** It passed
  the gate on the 34 Gazebo conditions; the training distribution goes beyond them (any facing
  in [0°, 90°], shifted scenes, the occupied cue), where nothing was checked against Gazebo.
- **The MPC is a duration and a park pose.** A policy may exploit that stand-in (standoffs
  whose real reach would differ). Stage 2 checked two policies' standoffs in Gazebo on the 34
  conditions: every reach delivered, but the park position differed from the simulator's by up
  to 0.07 m.
- **Stage 1's primary measure could be gamed.** `time_outside_70_sec` counts TRANSIT and
  APPROACH within 1.5 m of the person only: a standoff at ±90° and 0.9 m has its pre-standoff
  outside that radius and scores about 0 s while the handover itself happens outside ±70°.
  Stage 1b replaced it as the primary (`delivery_outside_70_sec`, above); it stays as a
  secondary metric, and the tables report the share of deliveries from outside ±70°.
- **The new measure's agreement with Gazebo rests on four episodes** of rule version 1 (the
  scan survey, the only Gazebo data with a trajectory). Stage 2 added rule version 2 and two
  policies on the 34 conditions (five of 27 condition groups off by more than 2 s); rule versions
  3 and 4, long waits and shifted scenes stay unverified against Gazebo. A route that detours beyond 2.0 m before it first comes inside would hide that part
  (routes are shortest; `delivery_window_sec` is in every row).
- **Cause C stays**: a person who turns towards the robot during the MPC's reach can bring the
  clearance under the stop distance, and the hard stop then blocks every motion, away too (rule
  version 2: episode 286 of set B). The simulator's held MPC base may still deliver where
  Gazebo's reach would time out. Episode 866's missing route (a free path exists on a 5 cm grid)
  stays too.
- **Stage 2 is a probe, not a verdict**: one repetition, one seed per policy family (chosen by
  validation return, not blind), the 34 conditions with the agreeing flag, no shifted scenes,
  no person noise; conditions 32 and 33 three times. Cause C was not reproduced in Gazebo (0 of
  12), with a margin of 7 to 11 mm that is smaller than the simulator's park error; the
  held-out delays are simulator-only, and their bands were chosen after a probe of three
  deciders.
- **Stage 2b is a diagnostic in the kinematic simulator only**: the ten policies were played
  with an offer lock they were never trained with (off their training distribution), nothing
  ran in Gazebo with the lock, sets A and B were used for the fourth time, and "would pass /
  would not pass" applies Stage 1b's rules to policies they were not locked for. A policy
  retrained with the lock could do better or worse than what was measured.
- **Stage 3 is one round in the kinematic simulator**: five seeds trained with the
  `hand_and_place` lock, the lock variant chosen after Stage 2b's numbers on sets A and B, which
  it used for the fifth time; its set B violation episodes hang on 1 to 10 mm under the stop
  distance, less than the simulator's park error; nothing ran in Gazebo with the lock.
- **The 0.5 s hold of the free-standoff re-choice** (`NON_FREE_HOLD_SEC`) leaves 3 of 855
  no-turn episodes of set B re-choosing on noise (rule version 2) and delays a real re-choice
  by 0.5 s.
- **Less time out of view can be bought with more reach** (the person's arm): the verdict names
  every locked metric that got worse.
- **The occupied cue's probabilities are invented** (starting values); the results are split by
  the flag and by whether it agreed with the hand.
- **The policy keeps version 2's routes and speed scale**: the retreat stops and route failures
  version 2 shows in shifted scenes are the policy's too.
- **Training time**: the plan estimated 2 to 2.5 hours for five seeds; with the 8 environments
  stepping in lockstep, every step waits for the slowest, and a two-waypoint route search took
  seconds. Measured: 3 to 4 steps/s per seed at first, then 12 to 14 after the route search was
  made faster without changing any answer (`handover_core`: a bounding-box shortcut in
  `_pose_free` and a cache of controller paths; identical routes on 60 random cases and an
  identical gate table).
- The episode logs that fitted the simulator are wall time (the Gazebo sim ran at 0.995 of real
  time).

## Key files

| File | What |
|---|---|
| `src/ranger_sim/scripts/handover_episode.py` | the simulator: `KinematicEpisode`, `run_episode`, `ScriptedLeg`, `park_pose`, `shifted_config`, `route_view_times`, `route_delivery_time` |
| `src/ranger_sim/scripts/handover_person.py`, `handover_metrics.py` | the person script and the recorder's metrics without ROS (re-exported by the nodes); the delivery measure (Stage 1b) |
| `src/ranger_sim/scripts/handover_rules_v3.py` | rule versions 3 and 4, `make_rules` |
| `src/ranger_sim/scripts/handover_policy.py` | features, masks, `forward`, `PolicyDecisions` (NumPy only) |
| `src/ranger_sim/scripts/handover_env.py` | `HandoverEnv`, `sample_spec`, the sets, the reward |
| `src/ranger_sim/config/handover_sim.yaml` | the timing, the distribution, the reward, the seeds |
| `src/ranger_sim/config/handover_train_requirements.txt` | the pinned training libraries |
| `src/ranger_sim/tools/fit_handover_sim.py`, `handover_survey.py` | fit, gate, fixture; the scan survey's replay and `check-survey` (Stage 1b) |
| `src/ranger_sim/tools/run_handover_sim_batch.py` | the simulator's batches (sets baseline, A, A_stress, B, B_fast, B_slow, B_slow_limit; rules and policies; `--label`; `--offer-lock` and `run.json`, Stage 2b) |
| `src/ranger_sim/tools/setup_handover_venv.sh`, `train_handover_policy.py`, `export_handover_policy.py` | the environment, the training, the export |
| `src/ranger_sim/tools/handover_stage1_tables.py` | `analyze_handover_results.py --stage1` and `--stage1b`: the tables and verdicts (`Stage1(..., backend=)`) |
| `src/ranger_sim/tools/handover_stage2_tables.py` | `analyze_handover_results.py --stage2`: Q1 to Q4, the rule version 2 regression note, the held-out readings (Stage 2) |
| `src/ranger_sim/tools/handover_stage2_bags.py` | the cause C trace from the Gazebo bags (Stage 2) |
| `src/ranger_sim/test/data/handover_stage0_5_final_rows.csv` | the gate's committed Gazebo rows |
| `src/ranger_sim/test/data/handover_stage0_5_survey_delivery.csv` | the scan survey's four replayed episodes (Stage 1b) |
| `src/ranger_sim/tools/handover_stage2b_tables.py` | `analyze_handover_results.py --stage2b`: readings (a), (b), (c) of the offer lock, conditions 32 and 33, Stage 2's held-out section (Stage 2b) |
| `src/ranger_sim/test/test_handover_stage2_tables.py`, `test_handover_stage2_bags.py` | Stage 2's tests |
| `src/ranger_sim/test/test_handover_stage2b_tables.py` | Stage 2b's tests (the lock's own tests are in `test_handover_policy.py` and `test_run_handover_sim_batch.py`) |
| `src/ranger_sim/test/test_handover_episode*.py`, `test_fit_handover_sim.py`, `test_run_handover_sim_batch.py`, `test_handover_rules_v3.py`, `test_handover_policy.py`, `test_handover_env.py`, `test_train_handover_policy.py` | tests (the last two need the training environment) |
