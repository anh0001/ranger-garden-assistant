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

## The locked thresholds

The user locked the minimum meaningful differences on 2026-11-27
([`sim_handover_baseline.md`](sim_handover_baseline.md#locked-minimum-meaningful-differences-user-2026-11-27)):
the primary measure is `time_outside_70_sec` in the hand-extends conditions (2 s); the success
rate on feasible episodes is a non-inferiority condition only (at most 0.10 below rule
version 2). `analyze_handover_results.py` prints them (`LOCKED`).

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

**Hard limits are outcomes only.** A measured footprint clearance under `stop_distance` during
a scripted leg stops the base until the leg's drive timeout (90 s) and the episode ends
`stopped`. The height cap, the watchdog, the jump hold and the scan check are not modelled; the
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
| 7 | the stop distance crossed on a leg: stand until the drive timeout, `stopped` | `drive_timeout_sec` | config: 90 s |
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
# Stage 2, not run in Stage 1 (Gazebo):
#   ros2 launch ranger_sim handover_baseline.launch.py policy_weights:=<policy.npz>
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

## Known limitations

- **The simulator is an approximation fitted to one scene and two rule versions.** It passed
  the gate on the 34 Gazebo conditions; the training distribution goes beyond them (any facing
  in [0°, 90°], shifted scenes, the occupied cue), where nothing was checked against Gazebo.
- **The MPC is a duration and a park pose.** A policy may exploit that stand-in (standoffs
  whose real reach would differ); only Stage 2 in Gazebo can tell.
- **The primary measure can be gamed.** It counts TRANSIT and APPROACH within 1.5 m of the
  person only: a standoff at ±90° and 0.9 m has its pre-standoff outside that radius and scores
  about 0 s while the handover itself happens outside ±70°. The thresholds are locked and stay;
  the tables report `offer_bearing_deg` and the share of deliveries from outside ±70° next to
  the verdict.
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
| `src/ranger_sim/scripts/handover_episode.py` | the simulator: `KinematicEpisode`, `run_episode`, `ScriptedLeg`, `park_pose`, `shifted_config`, `route_view_times` |
| `src/ranger_sim/scripts/handover_person.py`, `handover_metrics.py` | the person script and the recorder's metrics without ROS (re-exported by the nodes) |
| `src/ranger_sim/scripts/handover_rules_v3.py` | rule versions 3 and 4, `make_rules` |
| `src/ranger_sim/scripts/handover_policy.py` | features, masks, `forward`, `PolicyDecisions` (NumPy only) |
| `src/ranger_sim/scripts/handover_env.py` | `HandoverEnv`, `sample_spec`, the sets, the reward |
| `src/ranger_sim/config/handover_sim.yaml` | the timing, the distribution, the reward, the seeds |
| `src/ranger_sim/config/handover_train_requirements.txt` | the pinned training libraries |
| `src/ranger_sim/tools/fit_handover_sim.py` | fit, gate, fixture |
| `src/ranger_sim/tools/run_handover_sim_batch.py` | the simulator's batches (sets baseline, A, B; rules and policies) |
| `src/ranger_sim/tools/setup_handover_venv.sh`, `train_handover_policy.py`, `export_handover_policy.py` | the environment, the training, the export |
| `src/ranger_sim/tools/handover_stage1_tables.py` | `analyze_handover_results.py --stage1`: the tables and verdicts |
| `src/ranger_sim/test/data/handover_stage0_5_final_rows.csv` | the gate's committed Gazebo rows |
| `src/ranger_sim/test/test_handover_episode*.py`, `test_fit_handover_sim.py`, `test_run_handover_sim_batch.py`, `test_handover_rules_v3.py`, `test_handover_policy.py`, `test_handover_env.py`, `test_train_handover_policy.py` | tests (the last two need the training environment) |
