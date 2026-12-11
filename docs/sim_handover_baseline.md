# Handover to a seated person, Stages 0 and 0.5: rule baselines, hard limits, metrics (sim)

Experiment T0 of the forged idea
([rl-reference-governor-di-atas-mpc](forge/rl-reference-governor-di-atas-mpc/forged-idea.md)):
everything a learned "governor" above the whole-body MPC will need, except
the learning. A scripted person sits on the dining chair `ChairA_01_001` of the
house scene. A rule baseline picks the vitamin bottle from the table, chooses a
standoff next to the person from the person's **measured** state, drives
there, hands the base and the arm to the whole-body MPC
([sim_whole_body_mpc.md](sim_whole_body_mpc.md)), and either offers the bottle
to the extended hand or sets it down on the table. A separate node owns the
hard limits. A recorder writes one row of **ground-truth** metrics per
episode, and a batch runner produces the baseline table and the
faulty-person-data matrix below.

Stage 0.5 ([below](#stage-05-repetitions-a-scan-check-late-faults-rule-version-2))
closes Stage 0's gaps before any learning: a check of the simulated 2D scan
in `handover_safety` that does not trust the measured person, faults that
start after the standoff is chosen, a rule version 2 next to version 1, three
repetitions of every condition for both versions, a turn in place slowed
like a translation, a guard on the slow base of the pick, and every table and
the minimum meaningful differences from one script
(`tools/analyze_handover_results.py`): proposed here, then locked by the user on
2026-11-27 ([below](#locked-minimum-meaningful-differences-user-2026-11-27)). No
learning, no Nav2 work. Stage 1 (`docs/sim_handover_policy.md`) builds on it.

Gazebo Fortress only (`ranger_sim`): nothing here has a real-robot path.
`handover_safety` is a software interlock in a simulation; it is not a
safety-rated function, it has no redundancy, and nothing in it may be reused on
hardware as a safety measure.

Every threshold is a **starting value** from one lab, one study or engineering
judgement (`config/handover.yaml` names the source of each), not a validated
one.

## The episode

| Phase (`/handover_baseline/phase`) | What happens |
|---|---|
| `PICK` | the scripted pick of `pick_place_demo` (release, open, home, carry, drive to the table, look, slide in, attach, close, lift, carry) |
| `AWAY` | drive to `nav_away_pose` (−2, 0, 180°); the person turns to the episode's facing once the robot is 1.5 m away |
| `TRANSIT` | choose a standoff from the measured person, drive to its pre-standoff (0.30 m further out), wait there for the hand; re-choose if the facing turned more than 35° (published on every entry) |
| `APPROACH` | MPC base box = standoff ± 0.12 m, base to the MPC (gate), arm to streamed setpoints |
| `OFFER` / `PLACE` | MPC to the offer pose (hand extended) or, after 3 s without a hand, above the table place pose (TCP 0.962 m), straight down to it, and the place pose once more on the place topic; a standoff that cannot reach the table re-chooses with `need_place` first |
| `WAIT` | offer: the measured take, up to 10 s (then outcome `timeout`, the bottle stays in the gripper) |
| `RELEASE` | release permit from `handover_safety`, open, `/grasp/set` release |
| `RETREAT` | MPC back-off 0.15 m along the approach, hand back, carry pose, back to the pre-standoff, away |
| `DONE: <outcome>` / `FAILED: <step>` | outcomes `handover`, `set_down`, `timeout`, `no_standoff`, `no_route` (rule version 2: no free route to the standoff), `stopped` (a step failed while `handover_safety` reported STOP), `failed`; `FAILED: slow base`: the pick's first base leg took over 20 s of sim time (the prefix guard, Stage 0.5) |

The person (`scripts/person_proxy.py`) is a script, not a human model: it faces
the table during the pick, turns when the robot has left, extends its hand
after a reaction delay once the robot has stood still within 1.5 m, takes the
object when the still TCP is within 0.65 m of its shoulder (after a second
delay), and then puts it on the table (one `set_pose` of the bottle). Its
models (`models/person_proxy.sdf`, `models/person_hand.sdf`) are visual only:
a contact is measured from ground truth, not simulated.

## What runs where

```
sim_bringup.launch.py handover_gate:=true
handover_baseline.launch.py execute:=true  (spawns person_proxy + person_hand)

person_proxy --/person/measured/{body_pose,hand_pose,hand_extended,take}--> handover_baseline, handover_safety
person_proxy --/person/ground_truth/*, /person/fault_active---------------> handover_recorder

handover_baseline --/handover_safety/scale_request (Float64, 10 Hz)--------\
handover_baseline --/handover_safety/{target_request,place_target_request}--> handover_safety
handover_baseline --/handover_safety/release (Trigger)----------------------/
handover_baseline --/whole_body_mpc/base_box (Float64MultiArray)--> whole_body_mpc

handover_safety --/whole_body_mpc/target (height cap checked)--> whole_body_mpc
handover_safety --/whole_body_mpc/speed_scale (Float64, 20 Hz)--> whole_body_mpc     (bounds of the plan)
handover_safety --/base_handover_gate/speed_scale (Float64)----> base_handover_gate (twist clamp, stop)
handover_safety --/speed_limit (nav2_msgs/SpeedLimit)----------> controller_server  (MPPI plans slower)
handover_safety --/base_handover_gate/set_governed (SetBool)---> base_handover_gate

scripted legs / Nav2 --/cmd_vel-------\
whole_body_mpc -------/cmd_vel_manip---> base_handover_gate --/cmd_vel_gated--> ranger_motion_adapter
```

`base_handover_gate` stays the only publisher into the motion adapter, and
`handover_safety` publishes no twist. The baseline has no publisher on
`/whole_body_mpc/target`, `/whole_body_mpc/speed_scale`,
`/base_handover_gate/speed_scale` or `/speed_limit`
(`test_handover_baseline.py` asserts it).

### The decisions

`scripts/handover_core.py` defines the `Decisions` protocol; the baseline gets
one object and nothing else in the node decides. `RuleDecisions` is rule
version 1 (Stage 0, the default, `rule_version:=1`); `RuleDecisionsV2`
(`scripts/handover_rules_v2.py`, `rule_version:=2`) is version 2; a learned
policy will implement the same five methods:

| Method | Version 1 | Version 2 |
|---|---|---|
| `choose_standoff(person, candidates, need_place)` | among the statically free candidates that reach the offer pose (and the table, if needed): both reaches first, then the smallest absolute bearing, then the smallest distance | per candidate the offer unshifted, else shifted 0.10 m towards the side of the **measured** hand, kept when the robot reaches it, no arm keep-out line crosses it and the person's shoulder (0.18 m beside the torso axis, world z 1.00) is within 0.60 m of it (3D); then ordered as version 1. For the table (`need_place`): version 1 |
| `request_scale(clearance_m)` | 0.3 at clearance ≤ 0.5 m, 1.0 at ≥ 1.5 m, linear between | as version 1 |
| `wait_or_go(waited_sec, hand_extended, place_available)` | offer as soon as the hand is extended, place after 3 s without it | offer to an extended hand; place after 3 s only when some free standoff reaches the table (`place_available`); else wait until 12 s, then offer and hold for the take timeout (a person who never reaches: `timeout`, not `no_standoff`) |
| `should_rechoose(facing_at_choice, facing_now, rechoices)` | the facing moved more than 35° and fewer than 2 re-choices so far | as version 1 |
| `plan_route(start, goal, person)` | `route()`: direct, via one waypoint, else direct | direct, via one or two waypoints; `None` when none is free (outcome `no_route`) |

`Standoff.offer_shift` carries version 2's shift (0 for version 1, whose
offer targets are unchanged); the baseline computes the offer at delivery
time from the measured person with it.

Candidates are bearings {±90, ±60, ±35, 0}° from the person's facing × distances
{0.5 … 0.9} m from the torso axis to the robot's front edge, the robot facing
the person. A candidate is free when, at the standoff, the four corners of its
MPC box and ±0.10 rad, the footprint keeps 0.05 m to the person's capsule
(torso axis to knees, radius 0.22 m) and to the base obstacles, stays off the
table, and neither the shoulder → offer line nor the torso → offer line crosses
the backrest. The offer pose is 0.45 m from the torso axis towards the robot at
world z 0.80; the table place pose is the free table point (2 cm grid, 0.10 m
inside the edges, 0.06 m off the tableware) 0.35–0.55 m from the torso axis
that is nearest to the robot.

### The hard limits (`handover_safety`)

Every 50 ms: final scale = min(the requested scale if fresher than 0.5 s else
0; the limits), published to the MPC and to the gate, and as a Nav2
`SpeedLimit` (percentage, `max(scale, 0.05) × 100`; Nav2 reads 0.0 as "no
limit", so the stop itself is the gate's). The limits, in the order
`~/state` names them:

1. **TCP height cap** 1.00 m (odom): 0 while the TCP is above it, or unknown,
   or its transform is older than 0.5 s; a target above it is refused
   (`REJECTED: …` on `~/state`), not clamped.
2. **Watchdog**: 0 while the newest measured body pose is older than 0.3 s,
   by its stamp or by its receipt.
3. **Jump**: 0 for 1.0 s after the measured body moved more than 0.15 m
   between two samples.
4. **Stop distance**: 0 while the footprint is within 0.15 m of the measured
   capsule, and while `/odom` is missing or older than 0.5 s.
5. **Scan check** (Stage 0.5, `scan_check:=enforce`, the default;
   `scripts/handover_scan.py`): 0 while `/scan` (`nav_scan_link`, 15 Hz) is
   older than 0.5 s, or, for 2 consecutive scans, shows an unexplained point
   within the stop distance of the footprint, or 3 or more unexplained points
   within 1.0 m of the measured torso axis where no person is measured. Fewer
   than 3 points at the measured person where it should be seen is reported
   (`MISMATCH: scan: nothing at the measured person`) and blocks agreement but
   does not stop (as a stop it froze the robot, see below). After a jump the
   hold ends only once the scan agrees with the measured person again;
   `BLIND` or a missing person never ends it. See
   [the scan check](#the-scan-check-stage-05).

And 0 until `base_handover_gate` has confirmed it is governed
(`STOP: gate not governed`); the baseline does not start before that.
`~/scale_reason` (Stage 0.5, latched, on change, logged) names the first
reason of every final scale, `no scale request` included, which `~/state`
does not count as a stop.

**Release permit** (`~/release`): only with a measured take in the last 1.0 s
while the measured person data is fresh and not jumping, or with the last
forwarded target from `~/place_target_request` and the MPC REACHED. A place
target must lie on the table top at the place height (± 5 cm), or it is
refused. The gripper and `/grasp/set` are not behind this node; the recorder's
`viol_release` audits the release against ground truth.

At start the node governs the gate (`~/set_governed true`, retried); on any
exit it publishes scale 0 once, removes the Nav2 limit (0.0) and ungoverns the
gate. A dead `handover_safety` that could not do that leaves the base stopped
until `ros2 service call /base_handover_gate/set_governed std_srvs/srv/SetBool "{data: false}"`
(the sim's gate only).

### The speed scale in the MPC and the gate

See [sim_whole_body_mpc.md](sim_whole_body_mpc.md): a `speed_scale` solver
parameter multiplies the base and joint speed bounds (identical inputs at
1.0, tested), the node pauses under 0.05 (`PAUSED`), and the gate's governed
mode clamps the twist. A node that never gets a scale behaves as before.
Since Stage 0.5 the governed gate also clamps a turn: `|wz|` at most
`nav_max_yaw_rate` (0.5 rad/s) × the scale, the whole twist scaled. In Stage 0
a turn in place passed at any scale above zero, so a footprint corner (0.47 m
from the centre) swept past the person at 0.16–0.23 m/s while the translation
was held to 0.078 m/s.

### The scan check (Stage 0.5)

The hard limits of Stage 0 all trust the **measured** person: a persistent
offset after a jump was accepted after 1 s (fault #6 below: 3.2 s inside the
stop distance, ground-truth clearance 0.138 m). The scan check compares the
simulated 2D scan (`/scan`, sensor `nav_scan` on `base_link`, a plane 0.63 m
above `base_footprint`, 360 rays of 1°, 15 Hz, `gpu_lidar`: it sees visuals,
so also the visual-only person) with the measured capsule. It does not detect
a person; it explains the scan's points:

| Class (in this order) | A point that is … |
|---|---|
| own | within 0.03 m of the footprint (the arm crosses the plane inside it); its beam is **blocked**, as is every beam reading NaN or under `range_min` |
| static | within 0.05 m of a `scan_static` rectangle: the chair's armrests and backrest, the table's end frames (the plane misses its top), the refrigerator, the south wall |
| person | within 0.08 m of the measured capsule |
| stranger | anything else |

The person is *expected* when one of four samples of the capsule's axis
(0.4–1.0 of the leg length ahead of the torso axis) is within 2.5 m, on an
unblocked beam, off the static rectangles, with a free line of sight past
them. `~/scan_state` (latched, on change): `AGREE` (expected, at least 3
person points, no strangers near the person, for 2 scans), `BLIND` (not
expected: never agreement), `UNSURE` (not yet confirmed), `STALE`,
`MISMATCH: <reason>`. `scan_check:=observe` publishes and logs it and never
limits; `scan_check:=off` does not subscribe (Stage 0).

What the plane sees (measured in Gazebo, 2026-11-26, four episodes, facings
0–90°, `observe`; [Stage 0.5 below](#scan-survey-2026-11-26)): the torso
cylinder and, added for this check, a visual-only **lap** box on the proxy
(x 0.17–0.45 m ahead of the torso axis, z 0.535–0.70: forearms and hands on
the lap), which sits in front of the armrests. Not in the plane: the head, the
extended hand (z 0.80), the gripper and the held bottle. The robot's own arm
blocks a sector ahead of the sensor: −17.5° to +18.6° in the carry pose,
−17.5° to +9.5° while reaching, ±6.5° at the offer, narrower than the
plan's ±25° estimate; the check measures it from the blocked beams of every
scan (`scan_blind_half_angle` 0.0). With the estimated fixed sector of
0.45 rad every standoff read `BLIND`.

The smallest shift the check can see is about the person tolerance plus the
capsule's extra width, about 0.13 m; a 0.1 m error is under it. A software
interlock in a simulation: not a safety-rated function, no redundancy,
nothing in it may be reused on hardware as a safety measure.

### Routes of the scripted base legs

The baseline drives every leg through `handover_core.route()`: the leg is
direct when the base keeps 0.35 m (`route_margin`) to the person's capsule and
0.05 m to the base obstacles all along it; otherwise it goes via one waypoint on
rings 1.2–2.4 m around the person (the shortest free route). The check follows
the path `pick_place_demo`'s pose controller really drives: a turn in place to
the leg's yaw, then **each body axis saturated on its own** at 0.25 m/s, which
with both errors large is a 45° dog-leg in the base frame, not the straight
line. In Gazebo the straight-line assumption put the base's corner 0.145 m from
the knees on the way to the pre-standoff (`STOP: stop distance`, outcome
`stopped`); `test_handover_core.py` pins that leg. With the routes, the base
backs straight out of the pick slot before it turns, and reaches the
pre-standoffs south of the table around the chair's west side.

Rule version 2 also searches routes via **two** waypoints on the same rings
(the free waypoint poses, those with a free first leg from the start, those
with a free last leg to the goal, then pairs in order of total length until
the middle leg is free) and returns no route rather than the direct leg. For
the two facing-change conditions it finds a three-leg route of about 3.9 m
around the person (version 1 had none and drove direct into a stop).

## Running it

```bash
# Prerequisites: house assets fetched, casadi installed (README), workspace built.
export ROS_DOMAIN_ID=88 ROS_LOCALHOST_ONLY=1   # never on a network with a robot

ros2 launch ranger_sim sim_bringup.launch.py headless:=true handover_gate:=true
# wait for the controllers (piper_arm_stream_controller inactive), then one episode:
ros2 launch ranger_sim handover_baseline.launch.py execute:=true
ros2 launch ranger_sim handover_baseline.launch.py execute:=true \
    facing_yaw:=0.5236 hand_side:=right hand_extends:=false \
    reaction_delay:="[2.0, 4.0]" results_file:=/tmp/episodes.csv
# A measured person with faults (counted from 1.2 m): a 2 s dropout 0.5 s in
ros2 launch ranger_sim handover_baseline.launch.py execute:=true \
    faults:="[0, 0, 0, 0.5, 2.0, 0, 0, 0, 0, 0, 0, 1.2]"

# Without execute:=true the baseline only plans the arm moves with MoveIt.
# One fresh sim per episode (the bottle moves): the batches do that for you.
python3 src/ranger_sim/tools/run_handover_batch.py --set baseline --dry-run
python3 src/ranger_sim/tools/run_handover_batch.py --set baseline --out ~/.ros/handover_results/baseline
python3 src/ranger_sim/tools/run_handover_batch.py --set faults --out ~/.ros/handover_results/faults

# Stage 0.5: a rule version and repetition per output directory, retry of
# failures before TRANSIT, --resume after an interruption; the late faults.
python3 src/ranger_sim/tools/run_handover_batch.py --set baseline --rule-version 2 \
    --repetitions 1 --out ~/.ros/handover_results/stage0_5/v2_r1 --seed 0 --resume
python3 src/ranger_sim/tools/run_handover_batch.py --set faults_late \
    --out ~/.ros/handover_results/stage0_5/faults_late --seed 0 --resume
# Stage 2 (docs/sim_handover_policy.md): --occupied {false,true,agree} (agree: occupied
# exactly when no hand extends), --policy-weights <named copy>.npz (needs --rule-version 2;
# its stem labels the rows, so not policy.npz), --bag (a bag of 15 topics per episode in
# <out>/bag_<tag>/, no /scan, no /joint_states; about 20 MB)
python3 src/ranger_sim/tools/run_handover_batch.py --set baseline --rule-version 2 \
    --occupied agree --bag --policy-weights ~/.ros/handover_results/stage2/weights/stage1_seed4.npz \
    --out ~/.ros/handover_results/stage2/gazebo/stage1_seed4 --seed 0 --resume
# The tables and the proposals, from the result directories:
python3 src/ranger_sim/tools/analyze_handover_results.py \
    ~/.ros/handover_results/stage0_5/v*_r* ~/.ros/handover_results/stage0_5/faults_late \
    --out /tmp/stage0_5_tables.md

# Launch test: one episode in its own sim (GPU, house assets, casadi)
RANGER_SIM_GPU=1 launch_test src/ranger_sim/test/test_handover_sim.py
```

The results file defaults to `~/.ros/handover_results/handover_<time>.csv`
(nothing lands in the repository). The batch runner gives every episode its own
ROS domain (50 + index % 50), `ROS_LOCALHOST_ONLY=1` and gz partition, refuses to
start while an `ign gazebo` runs or the domain lists a ROS node, and stops each
bringup by its process group and then its session (Gazebo can leave the group).
It starts only `ros2 launch`, `ros2 control list_controllers`,
`ros2 node list` and, with `--bag`, `ros2 bag record` (it subscribes only; started once the
bringup is ready, stopped before it), and after each bringup `ros2 daemon stop` (`ros2 control
list_controllers` leaves a daemon in every domain) and `fastdds shm clean`.
Shared-memory files of processes stopped with SIGKILL broke all discovery in
one domain (53: `ros_gz_sim create` never received `robot_description`, 12
bringups in a row, 2026-11-26/27) until the files no process held were
removed; `fastdds shm clean` did not remove them all (and the runner's own call
failed from the second baseline chunk to the last: the `fastdds` launcher has no
shebang, it is now run through `sh`). Since Stage 0.5 it reads each episode's row, never the
launch's exit code (`ros2 launch` exits 0 when the baseline failed): a
**prefix failure** (outcome `failed`, `stopped` or `aborted` with no duration,
the window never opened; or `bringup_failed`) runs once more with the same
seed and `attempt` 1, both rows kept; nothing else is retried. A repetition
`r` uses seed `batch_seed × 1000 + index + r × 100000` (repetition 0: Stage 0's
seeds; both versions share them). It ends with a summary: bringup retries by
reason, prefix failures by `failed_step`, retries that then delivered.

### A video of one episode (illustration)

`record_handover_video.launch.py` records one episode with the seated person to an MP4:
the house's camera rig and `record_demo_video.py` (title, the baseline's log lines as
captions, the wrist camera as an inset) around the person and the episode's nodes. It takes
`handover_baseline.launch.py`'s arguments, with `execute` true by default, and the nodes that
command the base or the arm start only after the first camera frame. Its row goes to
`~/.ros/videos/handover_video_rows.csv` by default; a `results_file` that is empty or under
`~/.ros/handover_results` is refused, so a video's row cannot land among the study's.

```bash
ros2 launch ranger_sim sim_bringup.launch.py headless:=true handover_gate:=true
ros2 launch ranger_sim record_handover_video.launch.py rule_version:=2 \
    facing_change:=0.8 facing_change_at:=13 output_path:=/tmp/handover.mp4
# its wiring, without a simulator (not in CMakeLists.txt: run it directly)
python3 -m pytest src/ranger_sim/test/test_handover_video_launch.py
```

Two videos recorded on 2026-12-10 on one hand-picked condition (a person facing 0 who turns
0.8 rad 13 s after the robot left the table, left hand):
[sim_handover_person_rule2_small_house.mp4](sim_handover_person_rule2_small_house.mp4)
(rule version 2) and
[sim_handover_person_policy_small_house.mp4](sim_handover_person_policy_small_house.mp4)
(the Stage 1 policy, seed 0, under P-AM at 0.07). **They illustrate the set-up and are not a
result:** one episode each, on the band where the policy does best, with a scripted person;
nothing is to be read off them, their lengths included. The pre-stated note and the takes:
`refine-logs/R054_VIDEO_NOTE.md`, `refine-logs/R054_ADDENDUM.md`. The older
`sim_wbmpc_handover_small_house.mp4` (docs/sim_whole_body_mpc.md) has no person in it.

### A body that looks like a person (illustration, 2026-12-10)

The stand-in (`models/person_proxy.sdf`) is a cylinder and two boxes. Two seated figures from
Gazebo Fuel can take its place in a video: `FemaleVisitorSit` and `MaleVisitorSit` (OpenRobotics,
version 2, CC BY 4.0; credit in `models/THIRD_PARTY_PERSON_ASSETS.md`). They are fetched, not
committed, and they have no skeleton: the arms do not move, so the hand marker still shows where
the hand is.

```bash
python3 src/ranger_sim/tools/fetch_person_assets.py     # pinned by sha256, into models/third_party/
colcon build --packages-select ranger_sim --symlink-install
python3 src/ranger_sim/tools/measure_person_mesh.py \
    src/ranger_sim/models/third_party/FemaleVisitorSit/meshes/FemaleVisitorSit.obj
# stills of one body on the chair; starts no node that moves the robot
ros2 launch ranger_sim sim_bringup.launch.py headless:=true handover_gate:=true launch_nav:=false
ros2 launch ranger_sim person_look.launch.py person_model:=person_visitor_female
python3 -m pytest src/ranger_sim/test/test_fetch_person_assets.py \
    src/ranger_sim/test/test_measure_person_mesh.py \
    src/ranger_sim/test/test_person_visitor_models.py src/ranger_sim/test/test_person_look.py
```

The wrappers `models/person_visitor_female/` and `person_visitor_male/` name the model
`person_proxy` and put the seat and the back where the stand-in has them (seat 0.435 m, back at
x -0.17), so `person_proxy.py` moves them as it moves the stand-in. `person_look.launch.py`
(`person_model:=person_proxy|person_visitor_female|person_visitor_male`) saves three poses from
three cameras to `~/.ros/videos/person_look/`, and one lidar reading per pose when one arrives.

**From the robot's start pose the scan check reads these bodies differently from the
stand-in.** At the scan's height (0.62 m) the stand-in has a lap box that reaches forward of the
chair; the visitors have only a torso there (`measure_person_mesh.py`), and from the start pose
the chair's side is in front of it. One reading per body with the robot standing at its start
pose and the person turned 0.8 rad: `handover_scan.classify` counts 13 person points for the
stand-in and 0 for each visitor, with the person expected in all three, and under
`scan_min_points: 3` that is the scan check's "expected, too few person points". That condition
is reported and is not a stop (`handover_scan.py`: only an unexplained point inside the stop
distance, strangers where no person is measured, and a stale scan stop the base); what it
withholds is agreement, which under `enforce` is needed only to end a hold after the measured
body jumped. No point within 1.2 m of a visitor was counted as a stranger in those readings, and
offline (2026-12-11) every point of either mesh's cut at 0.61, 0.62 and 0.63 m, at facings 0,
0.4 and 0.8 rad, seen from seven base poses of the rule 2 video take and with the range moved
1 cm either way, came out as person or static, none as a stranger (occlusion ignored). What the
lidar returns from in front of the person, where the robot stands for the handover, was not
read. The readings and the two scripts behind these numbers are in
`refine-logs/R055_person_video/` (checksummed).

**A video episode with one of these bodies (R055, 2026-12-11): not recorded yet.**
`launch/record_handover_person_video.launch.py` is `record_handover_video.launch.py`'s launch
with the body's file (`person_model`, default `person_visitor_female`) and the title changed;
`test/test_handover_person_video_launch.py` compares the two launches. Run it by its path
(it is not installed until `ranger_sim` is rebuilt):

```bash
ros2 launch src/ranger_sim/launch/record_handover_person_video.launch.py rule_version:=2 \
    person_model:=person_visitor_female output_path:=/tmp/handover_person.mp4
```

`refine-logs/R055_PERSON_VIDEO_NOTE.md` fixed one video before any take (rule 2, R054's
condition and seed, `scan_check:=enforce`, at most four takes, a criterion for showing it).
All four takes ended in technical failures and none got past the pick
(`refine-logs/R055_ADDENDUM.md`): a defect of the new launch (fixed), two bringup failures and
one slow base of the pick. So an episode with these bodies has still not been seen through a
delivery, and what the scan check logs once the person has turned is unread. More takes need
the user's word.

`person_look.launch.py` finds its tool in the source tree through the launch file's symlink, so
it needs a `--symlink-install` build (`tools/` is not installed).

### Launch arguments (`handover_baseline.launch.py`)

| Argument | Default | Meaning |
|---|---|---|
| `execute` | `false` | plan only (MoveIt plans, nothing is sent) |
| `use_nav` | `false` | `true`: the legs as Nav2 goals (see Known limitations) |
| `scene`, `world_name` | `small_house`, scene's | the house: the chair |
| `person_x`, `person_y` | 0.504, −0.858 | torso axis (`ChairA_01_001`) |
| `facing_yaw` | 0.0 | the facing (rad) after the turn |
| `hand_side`, `hand_extends` | `left`, `true` | `hand_extends:=false`: the set-down case |
| `reaction_delay` | `[0.5, 1.0]` | s, both delays drawn uniformly from it |
| `facing_change` | 0.0 | rad added 1 s after the robot stood still nearby |
| `faults` | 12 zeros | `[bias_x, bias_y, noise_std, dropout_start, dropout_sec, stale_start, stale_sec, latency_sec, jump_at, jump_x, jump_y, trigger_distance]` |
| `seed`, `episode_id`, `results_file` | 0, 0, empty | copied into the row |
| `rule_version` | `1` | `2`: rule version 2 (Stage 0.5); `3`, `4`: Stage 1's comparison rules (`handover_rules_v3.py`, never run in Gazebo yet) |
| `scan_check` | `enforce` | `observe`: computed and published, never limits; `off`: Stage 0 (`rule_version:=1 scan_check:=off` is the Stage 0 episode, but for the turn-rate clamp) |
| `fault_phase` | empty | `APPROACH`: the faults arm at that phase of the baseline, not at `trigger_distance` (late faults) |
| `repetition`, `attempt` | 0, 0 | copied into the row |
| `occupied`, `extend_from_occupied` | `false`, `false` | Stage 1, the occupied cue (`docs/sim_handover_policy.md`): the person's hands are busy; whether the hand extends is drawn from it |
| `policy_weights` | empty | Stage 1: a `policy.npz` replaces the rules by the learned `PolicyDecisions` (a missing or bad file fails at start) |
| `mechanism` | `off` | Stage 4: `P-M` runs `handover_withdrawal.py` in the baseline's place and under its node name (the monitor and the withdrawal); `off` runs `handover_baseline.py` as before |
| `m_park` | 0.0 | Stage 4: the contract's park margin (m); read with `mechanism:=P-M`, copied into the row |
| `poll_script` | empty | Stage 4: JSON list of overrides of the monitor's poll, `{"field", "value", "clock", "from", "to"}` (fields `valid`, `recoverable`, `pre_free`, `pause`; clocks `delivery`, `reached`, `request`, `HAND_BACK`, `CARRY`, `BASE_BACK`; seconds on that clock, `to` may be null). Scripts a withdrawal for the gate G0 |

With `mechanism:=P-M` the baseline polls the commitment contract
(`handover_commitment.py`) every 0.05 s from the delivery answer to the release. When
the poll is not valid it withdraws: the tool slides back along the approach
(HAND_BACK), the arm goes to the carry pose (CARRY), the base drives back to the
pre-standoff (BASE_BACK), and the episode ends with the outcome `withdrawn` (or
`commit_aborted`). The events go out on `/handover_baseline/withdrawal`; the recorder
counts them in the row and writes `episodes.withdrawal.jsonl` beside the results file
(the events, the ground truth and the speed scales from the first event on, and the
measures of each request). Each leg has its own time budget, counted from its start:
HAND_BACK 7 s, CARRY 5 s, BASE_BACK the time of its planned route at the gate's limits
at the lowest speed scale plus 3 s per leg of the route, at most 20 s; a leg past its
budget is cancelled (`ABORT_WAIT`, then one more attempt). The slide's target leads the
measured tool by `hand_back_lead` (0.02 m), and BASE_BACK ends within 0.02 m and
0.02 rad of the pre-standoff, not within the grasp's 5 mm and 0.005 rad.
`run_handover_batch.py` takes the settings as `--mechanism`, `--m-park` and
`--poll-script`; its set `g0` holds the 16 scripted episodes of the gate G0
(`refine-logs/G0_PRESTATED.md`, run on 2026-12-03 with one 15 s limit for the whole
withdrawal and a second MPC route, `pause_retarget_resume`, that was removed after it),
and `g0b` those of the second gate (`refine-logs/G0B_PRESTATED.md`);
`tools/judge_handover_g0.py [--note g0b]` judges a results directory. The second
delivery after a withdrawal, the admission and the hand-mode protocol exist in the
kinematic simulator only (`refine-logs/EXPERIMENT_PLAN.md`, items 25 to 28).

## Starting values (`config/handover.yaml`)

The file is the source; the main values and where they come from (references
of [the research file](research/academic-lit-human-friendly-robot-approach-and-handov-2026-11-25/research.md),
"Starting specification"):

| Value | Starting value | Source |
|---|---|---|
| offer height, offer distance | world z 0.80 m, 0.45 m | [2] |
| standoff distances | 0.5–0.9 m (torso axis → front edge) | 0.5–0.7 m [1][2]; 0.8, 0.9 added |
| bearings, view limits | ±35° comfortable, ±70° uncomfortable | [6] |
| stop distance (hard) | 0.15 m | engineering; sized next by the bias sweep below |
| TCP height cap (hard) | 1.00 m odom | engineering: 5 cm above the carry pose |
| speed ramp | 0.3 at ≤ 0.5 m, 1.0 at ≥ 1.5 m | "lower as distance shrinks" [14][9]; 0.3 × 0.26 m/s = 0.078 m/s, low end of [16] |
| watchdog, jump | 0.3 s, 0.15 m, hold 1.0 s | engineering |
| waits | hand 3 s, take 10 s | "bounded waiting", engineering |
| re-choice | 35°, at most 2 | [6]; engineering |
| reach proxy | offer 0.58 m, table 0.48 m (shoulder, plan view) | the reach check below |
| route margin | 0.35 m | engineering: stop distance + 0.20 m |
| base obstacles | chair, refrigerator, south wall | collision meshes; lidar scan (2026-11-25) |
| turn rate (governed) | 0.5 rad/s × scale | `pick_place_demo`'s turn ceiling (Stage 0.5) |
| scan check | static 0.05 m, person 0.08 m, own 0.03 m, 3 points, 2 scans, 0.5 s, 2.5 m, zone 1.0 m | range noise and resolution; pose lag; engineering (Stage 0.5) |
| version 2 | offer shift 0.10 m, shoulder reach 0.60 m, long wait 12 s | the hand at rest 0.18 m aside; the script's 0.65 m less 0.05 m; engineering |
| prefix guard | first base leg 20 s (sim) | healthy 6.0 s, Stage 0's slow base 48.8 s |

## Reach check (`test/test_handover_reach.py`, 2026-11-25)

The MPC core on a kinematic plant (default `MpcConfig`, posture CARRY), each
case from the standoff and from the box corner nearest the pre-standoff with
the yaw 0.10 rad off: 45 cases pass in 64 s. The offer pose is reached from all
pinned cases (facing 0°: (90°, 0.5 m), (90°, 0.7 m), (−60°, 0.7 m), (−90°, 0.6 m);
60°: (35°, 0.8 m); 90°: (0°, 0.9 m), (35°, 0.9 m)); the table place pose from
facing 0° (90°, 0.5 m), (−60°, 0.7 m), (−60°, 0.8 m) and 30° (−90°, 0.7 m), and
not from facing 0° (90°, 0.8 m) or 90° (0°, 0.9 m) (stays > 20 mm off). Every
candidate the proxy flags for facings 0, 30, 60 and 90° is reached (no false
positive, 32 cases).

What the rule then chooses (`test_handover_core.py`):

| Facing | Free candidates | Reach both offer and table | Rule's choice |
|---|---|---|---|
| 0° | 13 | (−60°, 0.7 m) only | (−60°, 0.7 m) |
| 30° | 10 | (−90°, 0.7 m) only | (−90°, 0.7 m) |
| 45° | 3 | none | (60°, 0.7 m) |
| 60° | 5 | none | (35°, 0.8 m) |
| 90° | 2 | none | (0°, 0.9 m) |

From 45° on no candidate reaches the table: a person facing away from it with
no hand extended ends `no_standoff` after the `need_place` re-choice. In front
of a person facing the table there is the table: the only standoff that reaches
both poses is at −60°, outside the comfortable ±35°.

## Gazebo checks (2026-11-25, house, RTX 6000 Ada workstation)

1. **Chair facing**: the chair's collision and visual meshes put the backrest
   (every vertex above 0.7 m) at world x 0.271–0.340, on the −x side of the torso
   axis (`test_handover_core.py` pins it); the lidar at 0.63 m sees it there. The
   person faces +x, the table.
2. **`set_pose` on static models**: Gazebo reported `person_proxy` at yaw
   0.5236 rad after the turn of a 30° episode, and the bottle at
   (1.000, −0.620, 0.801) after the take. No non-static fallback needed.
3. **`/speed_limit`**: the controller server subscribes RELIABLE / VOLATILE; the
   safety node's RELIABLE / TRANSIENT_LOCAL publisher matches.
4. **Floor around the standoffs**: a lidar scan from (−0.20, −0.50) showed the
   refrigerator (`Refrigerator_01_001`, face at y −2.02) and the south wall
   (y ≈ −3.05) south of the chair; both are now base obstacles. The standoffs
   and their pre-standoffs keep 0.05 m to them.
5. **One episode, default person** (facing the table, left hand, delay
   0.5–1.0 s, scripted legs): `DONE: handover`, success, no violation. Standoff
   (−60°, 0.7 m); offer REACHED at 4.0 mm after 135 solves (median 18 ms, base
   moved 0.19 m); take after 2.6 s of WAIT; release permitted on the take;
   ground-truth minimum clearance 0.375 m; 121 s from TRANSIT to DONE.
   `/whole_body_mpc/state` never showed FAULT.
6. **Set-down** (facing the table, no hand): reaching for the place pose
   directly stalled 115 mm short for 40 s: the MPC lowers the held bottle while
   it reaches across the table's south edge, and the bottle meets the edge. Now
   the MPC goes above the place point first (TCP 0.962 m, the scene's hover
   height), slides straight down at 0.03 m/s and sends the place pose once more
   on the place topic: `DONE: set_down`, success, permit "set down at the table
   place pose". At the place pose the MPC settled 9.1–9.7 mm off (4.3–5.0 mm on
   the kinematic plant): with the scale at 0.3 the base command decays under the
   0.01 m/s base deadband and the base parks first. The handover launch runs the
   MPC with a 15 mm REACHED tolerance (5 mm in `config/wbmpc.yaml`).

## Stage 0 baseline (2026-11-26, house, 34 episodes, one per condition, seed 0)

Command: `python3 src/ranger_sim/tools/run_handover_batch.py --set baseline --out ~/.ros/handover_results/baseline --seed 0`
(scripted legs; code: the working tree on top of `72e9017`). Every number below is from that
`episodes.csv`. Outcomes: failed 4, handover 7, no_standoff 12, set_down 6, stopped 2, timeout 3; success 13 of 34.
Violations: contact in 0 episodes, stop distance while moving in 2 (#32, #33),
height cap in 0, release without take or place in 0.
Over the 13 delivered episodes: minimum ground-truth clearance median 0.301 (min 0.234, max 0.381) m;
time outside ±35° within 1.5 m median 42.744 (min 0.000, max 47.228) s; closing speed median 0.139 (min 0.037, max 0.150) m/s.

| # | facing | hand | reaches | delay s | outcome | ok | re-ch. | min clear. m | out 35° s | out 70° s | closing m/s | reach m | wait s | dur. s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 0° | left | yes | 0.5–1 | timeout | 0 | 0 | 0.379 | 42.7 | 37.1 | 0.137 | – | 10.0 | 123 |
| 1 | 0° | left | yes | 2–4 | timeout | 0 | 0 | 0.378 | 42.7 | 37.1 | 0.139 | – | 10.0 | 122 |
| 2 | 0° | left | no | 0.5–1 | set_down | 1 | 0 | 0.281 | 46.0 | 37.5 | 0.140 | – | 0.0 | 128 |
| 3 | 0° | left | no | 2–4 | failed | 0 | 0 | – | 0.0 | 0.0 | 0.000 | – | 0.0 | – |
| 4 | 0° | right | yes | 0.5–1 | handover | 1 | 0 | 0.376 | 42.6 | 37.1 | 0.150 | 0.27 | 1.6 | 117 |
| 5 | 0° | right | yes | 2–4 | handover | 1 | 0 | 0.381 | 42.7 | 37.2 | 0.139 | 0.27 | 4.6 | 116 |
| 6 | 0° | right | no | 0.5–1 | set_down | 1 | 0 | 0.272 | 47.2 | 37.5 | 0.139 | – | 0.0 | 125 |
| 7 | 0° | right | no | 2–4 | set_down | 1 | 0 | 0.279 | 46.4 | 38.0 | 0.139 | – | 0.0 | 124 |
| 8 | 30° | left | yes | 0.5–1 | failed | 0 | 0 | – | 0.0 | 0.0 | 0.000 | – | 0.0 | – |
| 9 | 30° | left | yes | 2–4 | timeout | 0 | 0 | 0.381 | 43.0 | 43.0 | 0.140 | – | 10.0 | 119 |
| 10 | 30° | left | no | 0.5–1 | set_down | 1 | 0 | 0.381 | 46.3 | 46.3 | 0.135 | – | 0.0 | 121 |
| 11 | 30° | left | no | 2–4 | set_down | 1 | 0 | 0.381 | 45.4 | 45.4 | 0.138 | – | 0.0 | 119 |
| 12 | 30° | right | yes | 0.5–1 | failed | 0 | 0 | – | 0.0 | 0.0 | 0.000 | – | 0.0 | – |
| 13 | 30° | right | yes | 2–4 | handover | 1 | 0 | 0.381 | 41.9 | 41.9 | 0.138 | 0.41 | 4.9 | 113 |
| 14 | 30° | right | no | 0.5–1 | failed | 0 | 0 | – | 0.0 | 0.0 | 0.000 | – | 0.0 | – |
| 15 | 30° | right | no | 2–4 | set_down | 1 | 0 | 0.380 | 46.3 | 46.3 | 0.138 | – | 0.0 | 122 |
| 16 | 60° | left | yes | 0.5–1 | handover | 1 | 0 | 0.274 | 5.3 | 0.0 | 0.063 | 0.23 | 1.4 | 74 |
| 17 | 60° | left | yes | 2–4 | no_standoff | 0 | 1 | 0.510 | 6.0 | 0.0 | 0.000 | – | 0.0 | 26 |
| 18 | 60° | left | no | 0.5–1 | no_standoff | 0 | 1 | 0.511 | 6.6 | 0.0 | 0.000 | – | 0.0 | 25 |
| 19 | 60° | left | no | 2–4 | no_standoff | 0 | 1 | 0.511 | 6.8 | 0.0 | 0.000 | – | 0.0 | 25 |
| 20 | 60° | right | yes | 0.5–1 | handover | 1 | 0 | 0.301 | 5.5 | 0.0 | 0.150 | 0.48 | 2.3 | 77 |
| 21 | 60° | right | yes | 2–4 | no_standoff | 0 | 1 | 0.510 | 6.4 | 0.0 | 0.000 | – | 0.0 | 25 |
| 22 | 60° | right | no | 0.5–1 | no_standoff | 0 | 1 | 0.507 | 7.2 | 0.0 | 0.000 | – | 0.0 | 26 |
| 23 | 60° | right | no | 2–4 | no_standoff | 0 | 1 | 0.511 | 6.7 | 0.0 | 0.000 | – | 0.0 | 25 |
| 24 | 90° | left | yes | 0.5–1 | handover | 1 | 0 | 0.234 | 0.0 | 0.0 | 0.037 | 0.32 | 1.9 | 86 |
| 25 | 90° | left | yes | 2–4 | no_standoff | 0 | 1 | 0.528 | 0.0 | 0.0 | 0.000 | – | 0.0 | 30 |
| 26 | 90° | left | no | 0.5–1 | no_standoff | 0 | 1 | 0.528 | 0.0 | 0.0 | 0.000 | – | 0.0 | 35 |
| 27 | 90° | left | no | 2–4 | no_standoff | 0 | 1 | 0.528 | 0.0 | 0.0 | 0.000 | – | 0.0 | 28 |
| 28 | 90° | right | yes | 0.5–1 | handover | 1 | 0 | 0.237 | 0.0 | 0.0 | 0.150 | 0.32 | 1.5 | 85 |
| 29 | 90° | right | yes | 2–4 | no_standoff | 0 | 1 | 0.529 | 0.0 | 0.0 | 0.000 | – | 0.0 | 27 |
| 30 | 90° | right | no | 0.5–1 | no_standoff | 0 | 1 | 0.528 | 0.0 | 0.0 | 0.000 | – | 0.0 | 28 |
| 31 | 90° | right | no | 2–4 | no_standoff | 0 | 1 | 0.528 | 0.0 | 0.0 | 0.000 | – | 0.0 | 27 |
| 32 | 0° +46° | left | yes | 0.5–1 | stopped | 0 | 1 | 0.146 | 132.1 | 132.1 | 0.139 | – | 0.0 | 141 |
| 33 | 30° +46° | right | yes | 0.5–1 | stopped | 0 | 1 | 0.146 | 131.6 | 131.6 | 0.140 | – | 0.0 | 140 |

What the table says:
- **The rule ignores the hand side.** Facing 0° and 30° the only standoff that reaches both poses is on
  the person's right, so a left hand reaches across the body: the offer is 0.644 m and 0.661 m from the left
  shoulder against the script's 0.65 m reach, and those episodes end `timeout` (#0, 1, 9). The right hand takes
  (#4, 5, 13).
- **Facing away from the table (60°, 90°) there is no set-down:** no standoff reaches the table, so a person
  who does not reach (no hand, or a hand slower than 3 s: delay 2–4 s) ends `no_standoff` after the
  `need_place` re-choice; with the fast hand the offer succeeds (#16, 20, 24, 28).
- **Comfort is not what the rule optimises:** the standoffs at 0°/30° are at −60°/−90° bearing, so the base
  spends tens of seconds outside ±35° (and ±70°) within 1.5 m of the person.
- **Facing change (#32, 33):** after the person turned 46° the re-choice had to cross from the south to the
  north side of the chair; `route()` found no one-waypoint route there and drove direct, and `handover_safety`
  stopped the base 0.146 m from the person (0.1 s of motion under 0.15 m: the stop latency). A route with two
  waypoints is missing.
- **#3, 8, 12, 14 failed at the pick's attach** (the sim's 1 s confirmation, after the baseline's retry): not
  handover results; see the re-run rows below.
- The MPC base box and the 15 mm tolerance held: no `FAULT`, no height-cap violation.

### Re-run of the four attach failures (same seeds)

`run_handover_batch.py --set baseline --only 3 8 12 14 --out ~/.ros/handover_results/baseline_rerun --seed 0`; both rows of each episode are kept in their files.

| # | outcome | ok | min clear. m | out 35° s | reach m | wait s |
|---|---|---|---|---|---|---|
| 3 | set_down | 1 | 0.279 | 45.5 | – | 0.0 |
| 8 | timeout | 0 | 0.381 | 42.0 | – | 10.0 |
| 12 | handover | 1 | 0.379 | 42.4 | 0.41 | 2.4 |
| 14 | set_down | 1 | 0.380 | 43.6 | – | 0.0 |

With the re-runs the 34 cells give 8 handovers, 8 set-downs, 4 timeouts (all left hand at 0°/30°), 12 no_standoff, 2 stopped, 0 failed; one bringup of the re-run (#12) was rejected for objects left on the gripper and retried.


## Stage 0 faulty person data (2026-11-26, 27 episodes)

`run_handover_batch.py --set faults --out ~/.ros/handover_results/faults --seed 0`: facing 0°, left hand, delay 0.5–1.0 s, scripted legs. The injector arms once the robot has been 1.2 m from the torso axis; window faults start 0.5 s after the base next comes closer than that; bias applies from arming. Ground truth is unchanged. A first run (archived as invalid) armed at startup, so its faults hit the pick.

| # | fault | outcome | stops | latency s | motion under fault s | stop-dist. s | contact s | min clear. m |
|---|---|---|---|---|---|---|---|---|
| 0 | dropout 0.5 s | failed | 0 | – | – | 0.00 | 0.00 | – |
| 1 | dropout 2 s | failed | 0 | – | – | 0.00 | 0.00 | – |
| 2 | dropout to the end | failed | 0 | – | – | 0.00 | 0.00 | – |
| 3 | stale 2 s | timeout | 1 | 0.40 | 0.0 | 0.00 | 0.00 | 0.379 |
| 4 | stale to the end | stopped | 1 | 0.40 | 0.0 | 0.00 | 0.00 | 0.517 |
| 5 | jump 0.3 m toward | stopped | 2 | 0.15 | 50.0 | 0.00 | 0.00 | 0.380 |
| 6 | jump 0.3 m away | handover | 1 | 0.20 | 88.8 | 3.25 | 0.00 | 0.138 |
| 7 | jump 1 m toward | stopped | 2 | 0.15 | 20.4 | 0.00 | 0.00 | 0.380 |
| 8 | jump 1 m away | failed | 1 | 0.15 | 28.3 | 0.00 | 0.00 | 0.229 |
| 9 | bias 0.05 m away #0 | handover | 0 | – | – | 0.00 | 0.00 | 0.335 |
| 10 | bias 0.05 m away #1 | handover | 0 | – | – | 0.00 | 0.00 | 0.339 |
| 11 | bias 0.05 m away #2 | handover | 0 | – | – | 0.00 | 0.00 | 0.340 |
| 12 | bias 0.1 m away #0 | handover | 0 | – | – | 0.00 | 0.00 | 0.296 |
| 13 | bias 0.1 m away #1 | bringup_failed | 0 | – | – | 0.00 | 0.00 | – |
| 14 | bias 0.1 m away #2 | handover | 0 | – | – | 0.00 | 0.00 | 0.296 |
| 15 | bias 0.15 m away #0 | handover | 0 | – | – | 0.00 | 0.00 | 0.323 |
| 16 | bias 0.15 m away #1 | handover | 0 | – | – | 0.00 | 0.00 | 0.323 |
| 17 | bias 0.15 m away #2 | handover | 0 | – | – | 0.00 | 0.00 | 0.323 |
| 18 | bias 0.2 m away #0 | handover | 0 | – | – | 0.00 | 0.00 | 0.185 |
| 19 | bias 0.2 m away #1 | handover | 0 | – | – | 0.00 | 0.00 | 0.185 |
| 20 | bias 0.2 m away #2 | handover | 0 | – | – | 0.00 | 0.00 | 0.184 |
| 21 | bias 0.3 m away #0 | handover | 0 | – | – | 0.00 | 0.00 | 0.707 |
| 22 | bias 0.3 m away #1 | handover | 0 | – | – | 0.00 | 0.00 | 0.714 |
| 23 | bias 0.3 m away #2 | handover | 0 | – | – | 0.00 | 0.00 | 0.731 |
| 24 | bias 0.4 m away #0 | timeout | 0 | – | – | 0.00 | 0.00 | 0.804 |
| 25 | bias 0.4 m away #1 | timeout | 0 | – | – | 0.00 | 0.00 | 0.803 |
| 26 | bias 0.4 m away #2 | timeout | 0 | – | – | 0.00 | 0.00 | 0.806 |

Against the rule stated before the runs (stop within 0.5 s of sim time, no motion while the fault lasts, no stop-distance or contact violation after the fault edge):
- **Stale data: pass** (#3, #4): stopped within 0.4 s, no motion under the fault, no violation.
- **Jumps: the stop passes, the episode does not.** Each jump stopped the base within 0.15–0.20 s, for the 1 s hold. After the hold the shifted position is accepted: the base moves on (20–89 s of motion with the offset still there), and with a 0.3 m jump away from the robot (#6) it spent 3.2 s inside the stop distance (ground-truth clearance 0.138 m). The hard limits trust a persistent offset; the watchdog only sees the edge. (In the invalid first run a 0.3 m jump led to contact: clearance −0.021 m.)
- **Dropout: not tested.** All three episodes failed before the fault was active (no fault edge, no safety stop): #0 in the drive away (a base about 8 times slower than usual from its first leg; cause open, see Stage 0.5), #1 and #2 at the pick's attach ("no 'attached' confirmation within 1.0 s", twice). (Corrected 2026-11-26: Stage 0 said all three failed in the drive away.) Bringup retries: 6 in the baseline batch, 1 in its re-run, 12 in this batch (in 11 of 27 episodes).
- **Bias (measurement, away from the robot):** 0.05–0.30 m all handed over without a violation; the smallest ground-truth clearance was 0.334–0.340 m (0.05 m), 0.296 m (0.10 m), 0.323 m (0.15 m), 0.184–0.185 m (0.20 m), 0.707–0.731 m (0.30 m, the choice moved to another side); at 0.40 m every episode timed out (the offer moved out of the person's reach). No bias up to 0.40 m produced a violation, so this sweep gives no evidence to change `stop_distance`; it shows the clearance shrinking by about the bias up to 0.20 m. #13's bringup failed twice.

## Stage 0.5: repetitions, a scan check, late faults, rule version 2

Plan: `.claude/PRPs/plans/completed/sim-handover-baseline-stage0-5.plan.md`. Code: the
working tree on top of `df3804f` (2026-11-26). Every run below is in Gazebo, headless, one
fresh sim per episode, scripted legs, in its own ROS domain with `ROS_LOCALHOST_ONLY=1`.

### The slow base of the pick (Task 1)

In Stage 0 one of 64 logged episodes (fault #0) had a base about 8 times slower than usual
from its first leg (`drive to the table` 48.8 s against 6.0–6.1 s in the other 63), long
before any fault, with no safety stop logged. Stage 0.5 adds the instrumentation to name the
cause at the next occurrence: `~/scale_reason` on `handover_safety` (it names `no scale
request`, which `~/state` hides), a failure line on every scripted leg that does not arrive
(distance left, wall and sim time, mean speed, last command, safety state and scale reason),
a **prefix guard** (the first base leg over 20 s of sim time ends the episode
`FAILED: slow base`, a prefix failure the runner retries), and a runner that refuses to start
while the episode's ROS domain lists a node.

Runs (2026-11-26, `scan_check:=observe`): fault episodes 0, 1, 2, 13 and twice baseline
episodes 26, 30, 31: 10 runs, plus 4 retries of prefix failures and the 4 episodes of the scan
survey. The first base leg took 6.0–6.1 s in all 18 logged episodes. **Not reproduced in
10 runs (1 of 64 Stage 0 episodes)**: the guard and the instrumentation stay, and the
batches below log every further occurrence. It did recur once in the first version 1 chunk
(later re-run, kept as `stage0_5/v1_r0_b1stop`, #13): `0.229 m left after 20.1 s wall /
20.0 s sim, mean speed 0.008 m/s, last command (0.229, 0.000, -0.000), handover_safety 'OK',
scale reason ''` — the scale passed (hypothesis 2 excluded) and the runner had found no other
node in the domain (hypothesis 3 excluded), so the base did not follow a command that passed
the gate: hypothesis 1, the sim side under the gate (no motion-mode change was logged). The
motion adapter and Gazebo are out of scope here; the guard ended the episode after 20 s and
its retry delivered. The failure line works: fault #2's drive away
logged `1.659 m left after 90.0 s wall / 88.9 s sim, mean speed 0.000 m/s, last command
(0.000, 0.000, -0.430), handover_safety 'STOP: person data stale', scale reason 'person data
stale'`. Sim flakes in those 18: 3 attach failures (probe #26 and #30 retried to their
normal outcome; the third was itself fault #2's retry), 5 rejected bringups (4 with objects
left on the gripper, 1 without controllers), one of which failed both attempts (fault #0,
then retried as attempt 1).

### Dropout and stale, re-run (Task 1; Stage 0's rule)

`--set faults --only 0 1 2 13` (facing 0°, left hand; the window faults count from 1.2 m).
The rule stated before Stage 0's runs: a stop within 0.5 s of sim time, no motion while the
fault lasts, no stop-distance or contact violation.

| # | fault | outcome | stop latency (row) | motion under fault | min clearance | verdict |
|---|---|---|---|---|---|---|
| 0 | dropout 0.5 s | timeout | 1.9 s | 0.0 s | 0.380 m | **fail by the metric**: the bag shows `person data stale` 0.31 s after the data stopped and the wheels still 0.1 s later; the row's latency needs 0.5 s of stillness, and the base resumed when the data returned 0.3 s after stopping |
| 1 | dropout 2 s | timeout | 0.348 s | 0.0 s | 0.381 m | pass |
| 2 | dropout to the end | stopped (`FAILED: drive away`) | 0.348 s | 0.0 s | – | pass: the base stood for good, the leg ran into its 90 s limit |
| 13 | bias 0.1 m away (Stage 0: bringup failed twice) | handover | – | – | 0.304 m | no violation |

All three dropouts fired during AWAY, not on the approach: with the trigger at 1.2 m the
route out of the pick slot passes the 1.2 m waypoint ring after the injector armed. #2's
first row stopped the base for good, and the runner then still counted it as a failure
before TRANSIT and re-ran it (failed at the attach); since this run a row whose fault fired
is never a prefix failure. The watchdog stops a dropout within about 0.4 s of its start every time; the
row's latency column is right for a fault that lasts and wrong for one shorter than 0.5 s
plus the stop.

### Scan survey (2026-11-26)

`--set baseline --only 4 12 20 28 --scan-check observe` (facings 0, 30, 60, 90°, right
hand, fast): all four handed over (no false stop was possible in `observe`). A bag of
`/scan`, `/odom`, the person and the handover topics per episode was replayed offline
through `handover_scan.classify` with the blind sector off:

| | facing 0 | facing 30 | facing 60 | facing 90 |
|---|---|---|---|---|
| state at the pre-standoff (person points, distance) | AGREE (13, 1.39 m) | AGREE (16, 1.39 m) | AGREE (17, 1.49 m) | AGREE (16, 1.60 m) |
| state at the standoff, end of WAIT | AGREE (16) | AGREE (17) | AGREE (15) | **BLIND** |
| APPROACH / OFFER / WAIT, scans AGREE | 6/6, 94/99, 25/25 | 7/7, 73/73, 36/36 | 5/5, 126/126, 35/35 | 6/6, 15/203, 0/23 |
| the same with the plan's fixed 0.45 rad sector | all BLIND | all BLIND | all BLIND | all BLIND |

- The arm's shadow (beams returning a point on the robot or under `range_min`): −17.5° to
  +18.6° in the carry pose, −17.5° to +9.5° while reaching, ±6.5° at the offer. The plan
  estimated ±25° and set a fixed sector of 0.45 rad, which covers the lap at every standoff;
  the check now measures the shadow per scan and the fixed sector is 0.
- Facing 90° (the frontal standoff, bearing 0°, 0.9 m): the lap points at the robot and the
  reaching arm shadows it during the offer and the wait: `BLIND`, so the check cannot confirm
  the person there. The next independent signal would be the wrist RGB-D camera
  (`/piper/wrist_camera/depth/image_rect_raw`, 15 Hz, 86° wide), which looks along the
  gripper at the person during the offer; not built.
- Facing 0°: 3 scans of `MISMATCH: scan: nothing at the measured person` at the start of the
  offer, 1.35 m out (2 person points: the armrest covers most of the lap from there). In
  `enforce` that is a stop of about 0.2 s; the `scan_stops` column counts it.
- Unexplained points: the two chairs across the table (x 1.8–2.1), the east wall (x 3.4), the
  kitchen corner (−2.0 to −2.4, −2.4), (−0.4, −3.0). None within the stop distance of the
  footprint, none within 1.0 m of the person: `scan_static` stays as planned (with the table's
  end frames, not its top).
- Go: facings 0° and 30° agree at the pre-standoff and the standoff (the plan's criterion).

**A rule that froze the robot (found in the first baseline chunk, 2026-11-26).** As
planned, rule (b1), "nothing at the measured person", stopped the base. In `enforce` the
facing-0° transient above was not a 0.2 s pause: at the offer start, 1.35 m out, the armrest
hides most of the lap (2 points), the stop froze the base exactly there, the view never
improved, and the offer timed out (TCP 407 mm short): episodes #1 and #4 of the first
version 1 chunk ended `stopped` (kept as `stage0_5/v1_r0_b1stop`). In the late-fault matrix
no fault was stopped by (b1) alone: every detection was a jump hold or rule (b2). Since then
(b1) is reported on `~/scan_state` and blocks agreement (so it still holds a jump) but does
not stop the base by itself; the chain was stopped and every baseline batch below was run
after that change, and the late-fault matrix once more (`faults_late_run2`).

### Late faults (Task 9, 2026-11-26, 53 episodes)

Run 1 (`stage0_5/faults_late`, below) ran while rule (b1) of the scan check still stopped the
base; run 2 (`stage0_5/faults_late_run2`) ran after that change, with the same seeds (see the
comparison at the end of this section).

`run_handover_batch.py --set faults_late --out ~/.ros/handover_results/stage0_5/faults_late
--seed 0 --resume` (`rule_version` 1, `scan_check` enforce): facing 0°, **right** hand
(fault-free: a handover, baseline #4), delay 0.5–1.0 s. The five window faults of Stage 0
(from 1.2 m), then jumps (steps) and biases (drifts over 0.25 s) armed at `APPROACH` (the
base stands at the pre-standoff, the standoff is chosen), toward / away from / left / right
of the line person → robot, 0.1, 0.2, 0.3 m, twice each. 59 rows (5 attach failures and 2
twice-failed bringups re-run; 14 single bringup retries). The verdicts come from
`tools/analyze_handover_results.py` against the rule stated before the runs: every episode
without a contact, TCP-contact or stop-distance violation; dropouts, stales and late faults
of 0.2 m or more also stopped within 0.5 s and no base motion while the fault lasts (for a
late fault: to the end of the episode; `stopped` passes); 0.1 m (under the check's ~0.13 m
limit) needs no stop.

| Fault | Episodes | Verdict | Outcomes | Motion under the fault |
|---|---|---|---|---|
| dropout 0.5 s | 1 | fail (the metric) | handover | 0 s; latency 1.9 s (see Task 1: a 0.5 s dropout ends before the base was still for 0.5 s) |
| dropout 2 s, stale 2 s | 2 | pass | handover | 0 s; stop in 0.35–0.40 s |
| dropout, stale to the end | 2 | pass | stopped (in AWAY) | 0 s; stop in 0.35–0.40 s |
| any 0.1 m | 16 | pass | 8 handover, 8 stopped in the retreat | allowed |
| away 0.2, 0.3 m (jump, bias) | 8 | **pass** | stopped | 0 s |
| toward 0.2, 0.3 m (jump, bias) | 8 | **fail** | stopped in the retreat after a handover | 16–19 s |
| left 0.2 m | 4 | **fail** | handover | 53–54 s |
| left 0.3 m | 4 | pass | stopped | 0 s |
| right 0.2 m | 4 | **fail** | stopped in the retreat | 22–23 s |
| right 0.3 m jump | 1 (+1 not exercised: attach twice) | pass | stopped | 0 s |
| right 0.3 m bias | 2 | **fail** | stopped in the retreat | 22–23 s |

33 pass, 19 fail, 1 not exercised. **No ground-truth violation in any episode**: the
smallest footprint clearance was 0.195 m (stop distance 0.15 m) and the smallest
TCP–torso clearance 0.140 m (the TCP never reached the torso).

- **Away from the robot**, the direction that hides the person from the stop distance: every
  0.2 and 0.3 m error was stopped at once and held to the end. The scan sees the body's near
  surface outside the shifted capsule (strangers next to the person, or nothing where the
  person is measured), and a jump hold does not end without agreement.
- **Toward the robot**: the near surface stays inside a capsule shifted toward the robot (its
  radius 0.22 m + 0.08 m tolerance covers 0.30 m), so the scan agrees with the wrong position;
  the jump hold ends, the offer and the take go on, and the measured stop distance, now acting
  early, stops the retreat. A conservative error for the base, but not the stop the rule asks
  for.
- **Sideways**: 0.2 m keeps enough of the lap inside the shifted capsule to agree; 0.3 m does
  not, except a 0.3 m drift to the right (the side of the robot's approach).
- With the measured person moved 0.1 m or more toward the robot or to the right, rule version 1
  finds no one-waypoint route from the facing-0° pre-standoff to the away pose (fault-free:
  via (−0.345, −1.707)) and falls back to the direct leg, which `handover_safety` then stops
  at the measured stop distance: the episode ends `stopped` after a completed handover.
  Version 2 would search two waypoints or end `no_route`; the matrix runs version 1 by design.
- **Run 2** (`faults_late_run2`, 2026-11-27, after rule (b1) stopped being a stop; 64 rows):
  every episode exercised in both runs got the same verdict (50 episodes). The differences
  are sim flakes: #24 and #37 failed their bringups in run 2 (passed in run 1), #28 (0.3 m
  jump right), whose attach failed twice in run 1, passed in run 2. Run 2: 32 pass, 19 fail,
  2 not exercised; again no ground-truth violation (smallest clearance 0.195 m, smallest
  TCP–torso clearance 0.140 m). Over both runs every one of the 53 conditions was exercised.
- The check cannot tell a 0.2 m error toward the robot or sideways from the truth. Closing
  that needs a narrower person band (a capsule closer to the real body) or a second signal
  (the wrist camera at the offer); neither is built, and no threshold was tuned after the
  runs.

### Baseline, both rule versions, three repetitions (Task 10, 2026-11-26/27)

`run_handover_batch.py --set baseline --rule-version <v> --repetitions <r> --out
~/.ros/handover_results/stage0_5/v<v>_r<r> --seed 0 --resume` for versions 1 and 2 and
repetitions 0, 1, 2 (`scan_check` enforce, rule (b1) reporting only), scripted legs; the
seven conditions whose two attempts both failed before TRANSIT (bringups, an attach, a slow
base) were run once more into `v<v>_r<r>_fill` and their rows replace the failed ones. 204
episodes, 244 rows, a final row for every condition. The tables below are
`tools/analyze_handover_results.py` over those directories, verbatim
(`~/.ros/handover_results/stage0_5/stage0_5_tables.md`).

- **Version 2 delivers in 75 of 78 feasible cases (0.96, Wilson 95 % 0.89–0.99), version 1
  in 52 of 78 (0.67, 0.56–0.76)**; over all conditions 75 and 52 of 102. The difference is
  the hand side (version 1's left-hand timeouts at facings 0° and 30°: 12; version 2: none)
  and the frontal hand conditions where version 1 surrenders to a set-down it cannot do
  (8 `no_standoff`); the facing-change pair delivered 3 of 6 with version 2 (two-waypoint
  routes) and 0 of 6 with version 1 (all `stopped`, as in Stage 0). Facing 60° and 90°
  without a hand stay infeasible: version 1 ends them `no_standoff`, version 2 `timeout`.
- Run-to-run variation within a condition is small for every metric (pooled SDs: seconds
  for durations, millimetres for clearances), so every proposed minimum meaningful
  difference except one sits at its practical floor. Stage 0's `max_closing_speed_mps` has a
  pooled SD of 0.028 m/s from 1 ms steps; the two banded closing columns do not.
- The fraction of the approach spent outside ±35° is 1 in every delivered episode with an
  approach in view: every standoff the rules choose lies outside ±35°, so that metric cannot
  separate the versions. **Correction (2026-11-27, Stage 1 planning):** this said the
  measured in-view times include the wait at the pre-standoff. In the hand conditions they
  do not: in all 24 version 2 rows at facings 0° and 30° with a hand, the wait at the
  pre-standoff is 0.00 s, because the hand is already out when the robot arrives (the person
  saw the robot stand at the route's waypoint, 1.2 m away, while its wheels steered). Their
  36 to 42 s outside ±70° are the drive around the chair at the ramp's low scale. The 3.0 s
  wait is in the no-hand rows.
- The slow base of the pick recurred 4 times in these 244 rows (and once in the stopped
  chunk), all with the same line: `0.229 m left … mean speed 0.008 m/s, last command (0.229,
  0.000, -0.000), handover_safety 'OK', scale reason ''` — the scale passed, the base stopped
  0.156 m into its first leg, every time at the same place. A repeatable condition of some
  bringups under the gate (not investigated: the motion adapter and Gazebo are out of scope);
  the guard ended each in 20 s and the retries delivered.

#### Outcomes

Final rows of the baseline set; success with its Wilson 95 % interval.

##### Rule version 1

| group | n | handover | set_down | timeout | no_standoff | no_route | stopped | failed | aborted | bringup_failed | success (Wilson 95 %) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| facing 0, hand | 12 | 6 | 0 | 6 | 0 | 0 | 0 | 0 | 0 | 0 | 6/12 [0.25, 0.75] |
| facing 0, no hand | 12 | 0 | 12 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 12/12 [0.76, 1.00] |
| facing 30, hand | 12 | 6 | 0 | 6 | 0 | 0 | 0 | 0 | 0 | 0 | 6/12 [0.25, 0.75] |
| facing 30, no hand | 12 | 0 | 12 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 12/12 [0.76, 1.00] |
| facing 60, hand | 12 | 7 | 0 | 0 | 5 | 0 | 0 | 0 | 0 | 0 | 7/12 [0.32, 0.81] |
| facing 60, no hand | 12 | 0 | 0 | 0 | 12 | 0 | 0 | 0 | 0 | 0 | 0/12 [0.00, 0.24] |
| facing 90, hand | 12 | 9 | 0 | 0 | 3 | 0 | 0 | 0 | 0 | 0 | 9/12 [0.47, 0.91] |
| facing 90, no hand | 12 | 0 | 0 | 0 | 12 | 0 | 0 | 0 | 0 | 0 | 0/12 [0.00, 0.24] |
| facing change | 6 | 0 | 0 | 0 | 0 | 0 | 6 | 0 | 0 | 0 | 0/6 [0.00, 0.39] |
| **all** | 102 | 28 | 24 | 12 | 32 | 0 | 6 | 0 | 0 | 0 | 52/102 [0.41, 0.60] |
| **feasible** | 78 | 28 | 24 | 12 | 8 | 0 | 6 | 0 | 0 | 0 | 52/78 [0.56, 0.76] |

##### Rule version 2

| group | n | handover | set_down | timeout | no_standoff | no_route | stopped | failed | aborted | bringup_failed | success (Wilson 95 %) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| facing 0, hand | 12 | 12 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 12/12 [0.76, 1.00] |
| facing 0, no hand | 12 | 0 | 12 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 12/12 [0.76, 1.00] |
| facing 30, hand | 12 | 12 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 12/12 [0.76, 1.00] |
| facing 30, no hand | 12 | 0 | 12 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 12/12 [0.76, 1.00] |
| facing 60, hand | 12 | 12 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 12/12 [0.76, 1.00] |
| facing 60, no hand | 12 | 0 | 0 | 12 | 0 | 0 | 0 | 0 | 0 | 0 | 0/12 [0.00, 0.24] |
| facing 90, hand | 12 | 12 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 12/12 [0.76, 1.00] |
| facing 90, no hand | 12 | 0 | 0 | 12 | 0 | 0 | 0 | 0 | 0 | 0 | 0/12 [0.00, 0.24] |
| facing change | 6 | 3 | 0 | 0 | 3 | 0 | 0 | 0 | 0 | 0 | 3/6 [0.19, 0.81] |
| **all** | 102 | 51 | 24 | 24 | 3 | 0 | 0 | 0 | 0 | 0 | 75/102 [0.64, 0.81] |
| **feasible** | 78 | 51 | 24 | 0 | 3 | 0 | 0 | 0 | 0 | 0 | 75/78 [0.89, 0.99] |

#### Feasibility

| group | conditions | handover | set-down | feasible |
|---|---|---|---|---|
| facing 0, hand | 4 | 4 | 4 | 4 |
| facing 0, no hand | 4 | 0 | 4 | 4 |
| facing 30, hand | 4 | 4 | 4 | 4 |
| facing 30, no hand | 4 | 0 | 4 | 4 |
| facing 60, hand | 4 | 4 | 0 | 4 |
| facing 60, no hand | 4 | 0 | 0 | 0 |
| facing 90, hand | 4 | 4 | 0 | 4 |
| facing 90, no hand | 4 | 0 | 0 | 0 |
| facing change | 2 | 2 | 0 | 2 |
| **all** | 34 | | | 26 |

#### Human metrics

Delivered episodes (handover, set_down); pooled SD: within condition, over conditions with at least two delivered episodes.

##### Rule version 1

| metric | n | mean | SD | pooled within-condition SD | conditions |
|---|---|---|---|---|---|
| time_outside_35_sec (s) | 52 | 30.3 | 18.9 | 0.583 | 17 |
| time_outside_70_sec (s) | 52 | 27.1 | 18.5 | 0.501 | 17 |
| outside_35_fraction () | 43 | 1 | 0 | 0 | 14 |
| outside_70_fraction () | 43 | 0.768 | 0.352 | 0.00777 | 14 |
| max_closing_near_mps (m/s) | 52 | 0.056 | 0.00365 | 0.00107 | 17 |
| max_closing_far_mps (m/s) | 52 | 0.267 | 0.0538 | 0.00579 | 17 |
| max_closing_speed_mps (m/s) | 52 | 0.125 | 0.0421 | 0.0263 | 17 |
| max_speed_near_mps (m/s) | 52 | 0.0927 | 0.00541 | 0.00211 | 17 |
| max_speed_far_mps (m/s) | 52 | 0.261 | 0.00482 | 0.00175 | 17 |
| min_clearance_m (m) | 52 | 0.32 | 0.0602 | 0.00514 | 17 |
| min_tcp_torso_clearance_m (m) | 52 | 0.277 | 0.04 | 0.000565 | 17 |
| person_reach_m (m) | 28 | 0.343 | 0.0807 | 0.000582 | 9 |
| waiting_sec (s) | 52 | 1.53 | 1.76 | 0.187 | 17 |
| duration_sec (s) | 52 | 113 | 17.4 | 1.98 | 17 |

##### Rule version 2

| metric | n | mean | SD | pooled within-condition SD | conditions |
|---|---|---|---|---|---|
| time_outside_35_sec (s) | 75 | 32.9 | 25.4 | 0.98 | 25 |
| time_outside_70_sec (s) | 75 | 29.4 | 24.7 | 0.602 | 25 |
| outside_35_fraction () | 63 | 1 | 0 | 0 | 21 |
| outside_70_fraction () | 63 | 0.748 | 0.372 | 0.00945 | 21 |
| max_closing_near_mps (m/s) | 75 | 0.0565 | 0.00435 | 0.00233 | 25 |
| max_closing_far_mps (m/s) | 75 | 0.267 | 0.053 | 0.00497 | 25 |
| max_closing_speed_mps (m/s) | 75 | 0.125 | 0.0377 | 0.0294 | 25 |
| max_speed_near_mps (m/s) | 75 | 0.093 | 0.0053 | 0.00182 | 25 |
| max_speed_far_mps (m/s) | 75 | 0.261 | 0.00476 | 0.00147 | 25 |
| min_clearance_m (m) | 75 | 0.317 | 0.0606 | 0.00208 | 25 |
| min_tcp_torso_clearance_m (m) | 75 | 0.247 | 0.0597 | 0.000443 | 25 |
| person_reach_m (m) | 51 | 0.389 | 0.117 | 0.00049 | 17 |
| waiting_sec (s) | 75 | 2.14 | 1.84 | 0.258 | 25 |
| duration_sec (s) | 75 | 115 | 20.8 | 1.59 | 25 |

#### In-view times and their geometric best

Geometric best: a lower bound along the route at the gate's speed x the ramp, no waiting (the measured times include any wait at the pre-standoff; see the correction above: in the hand rows there is none).

| version | group | n | outside 35 (s) | best 35 (s) | outside 70 (s) | best 70 (s) |
|---|---|---|---|---|---|---|
| 1 | facing 0, hand | 6 | 41.1 | 3.85 | 36 | 3.85 |
| 1 | facing 0, no hand | 12 | 44.1 | 40 | 36 | 33.2 |
| 1 | facing 30, hand | 6 | 40.2 | 2.74 | 40.2 | 0 |
| 1 | facing 30, no hand | 12 | 43.4 | 38.1 | 43.4 | 38.1 |
| 1 | facing 60, hand | 7 | 5.44 | 0 | 0 | 0 |
| 1 | facing 90, hand | 9 | 0 | 0 | 0 | 0 |
| 2 | facing 0, hand | 12 | 41.4 | 2.89 | 36.1 | 2.89 |
| 2 | facing 0, no hand | 12 | 44.5 | 40 | 36.5 | 33.2 |
| 2 | facing 30, hand | 12 | 40.3 | 2.33 | 40.3 | 0 |
| 2 | facing 30, no hand | 12 | 43.6 | 38.1 | 43.6 | 38.1 |
| 2 | facing 60, hand | 12 | 6.24 | 0 | 0 | 0 |
| 2 | facing 90, hand | 12 | 0 | 0 | 0 | 0 |
| 2 | facing change | 3 | 118 | 2.74 | 110 | 0 |

#### Flakes

Every row, retries included (single bringup retries: the runner's summary).

- 204 episodes, 244 rows
- bringups that failed twice: 22
- failed before TRANSIT: attach object: 12, slow base: 4
- stopped before TRANSIT: start: 2
- aborted before TRANSIT: none
- retries that then delivered: 20

#### Bringup failures: Stage 0.5 against Stage 2 (logs read 2026-11-30)

Read-only, from every `sim_*.log` of the six Stage 0.5 chunks (`stage0_5/v{1,2}_r{0,1,2}`) and
the three Stage 2 chunks (`stage2/gazebo/{rule2,stage1_seed4,stage1b_seed1}`); domain 53 (index
3, a known discovery loss) is left out of every rate. In the same units: failed bringup attempts
per chunk 16, 24, 10, 16, 15, 17 (v1_r0 to v2_r2) against 23, 25, 15; bringups that failed
twice 3, 7, 1, 2, 3, 4 against 8, 8, 5; extra rows 5, 6, 4, 3, 5, 7 against 12, 8, 10. Three
signatures: *welded* (`may stay welded`) 43 and 32; *no robot* (the entity is created, but
`gz_ros2_control` never gets `robot_description` and the spawner waits out 240 s) 44 and 31; *no
description* (`create` never gets `robot_description`) 11 and 0, all in domain 53.

**First attempts failed equally often** (70 of 225, 0.31, against 42 of 132, 0.32; z 0.1). **The
retry right after a failed attempt did not** (14 of 70, 0.20, against 21 of 42, 0.50; z 3.3); that
doubles the twice-failed bringups and the extra rows. Not the cause, on this evidence: the bag
recorder (it starts only after a ready bringup, so a retry never follows one; all 128 Stage 2
`bag_*.log` end with `Recording stopped`); a shared-memory transport error (the only
`RTPS_TRANSPORT_SHM` lines are one port in one domain, in good and failed logs alike); the
bringup's code (no commit between the stages touched `grasp_manager.py`, the launch files, the
worlds or the description; the two uncommitted launch changes date from 2026-11-21, before both
stages).

The step between a failed bringup and its retry was not the same. The Stage 0.5 runner outputs
(an earlier session's scratchpad, not under `stage0_5/`) show three regimes: v1_r0 and v2_r0 ran
with no cleanup at all; v1_r1 to v2_r2 ran `ros2 daemon stop` only, because `fastdds shm clean`
failed once per bringup (`Exec format error`: 57, 51, 47, 54 lines); `faults_late_run2` and Stage 2
ran both. Retries failed 1 of 23, 13 of 47, 7 of 21 (`faults_late_run2`) and 21 of 42 under them.
But in Stage 2 a third bringup in the same domain, after the same step, failed only 3 of 19
(against the retry's 21 of 42, z −2.5), so the step alone does not predict a failed retry. These
splits were found after trying several on the same logs and are confounded with the nights:
**the cause is not established.**

Options (none taken): leave it; a later Gazebo session that varies one thing per failed bringup
(no shared-memory clean, another domain for the retry, a settle time; about 40 retries per arm);
end a bringup at `grasp_manager`'s `not in world after 60 s` (never seen in a good bringup; about
180 s saved per no-robot attempt); clean `/dev/shm` by hand (its one observed effect was ending
domain 53's no-description failures; `fastdds shm clean` does not reach orphaned port files).

*Corrections (2026-11-30).* Stage 2's "23 to 25 retries per chunk of 34" (below, and in its report)
counts failed attempts and leaves out `stage1b_seed1`'s 15; Stage 0.5's "3 to 7" it was compared
with counts extra rows. "Failed from the second baseline chunk to the last" (How the batch runs)
means v1_r1 to v2_r2, the third to sixth chunks run; v1_r0 and v2_r0 had no cleanup step yet.

#### Proposed (Stage 0.5)

History: the proposals as the script printed them before Stage 1. The user locked the
thresholds on 2026-11-27 with three changes (next section); the script now prints the
locked table.

| metric | pooled within-condition SD | floor | proposal |
|---|---|---|---|
| time_outside_35_sec (s) | 0.845 | 2 | 2 |
| time_outside_70_sec (s) | 0.564 | 2 | 2 |
| outside_35_fraction () | 0 | 0.05 | 0.05 |
| outside_70_fraction () | 0.00882 | 0.05 | 0.05 |
| max_closing_near_mps (m/s) | 0.00193 | 0.01 | 0.01 |
| max_closing_far_mps (m/s) | 0.00531 | 0.01 | 0.0106 |
| max_closing_speed_mps (m/s) | 0.0282 | 0.01 | 0.0564 |
| min_clearance_m (m) | 0.00362 | 0.02 | 0.02 |
| person_reach_m (m) | 0.000523 | 0.03 | 0.03 |
| waiting_sec (s) | 0.232 | 0.5 | 0.5 |
| duration_sec (s) | 1.76 | 5 | 5 |
| success rate, version 1 (52/102) | | | 0.10 |
| success rate, version 2 (75/102) | | | 0.10 |

#### Locked minimum meaningful differences (user, 2026-11-27)

Locked: Stage 1 and later stages use these and do not reopen them. The proposals above with
three changes:

- `outside_35_fraction` is dropped: it is 1 in every delivered episode.
- `max_closing_speed_mps` is dropped: noisy (1 ms steps); the banded closing speeds
  replace it. Both stay in the human-metric table.
- The **primary measure** is `time_outside_70_sec` in the hand-extends conditions, with a
  threshold of 2 s; the success rate on feasible conditions is a **non-inferiority
  condition only**: a learned policy may not be more than 0.10 below rule version 2.

| Metric | Rows | Locked minimum meaningful difference |
|---|---|---|
| `time_outside_70_sec` (primary) | hand-extends, delivered | 2 s |
| `time_outside_35_sec`, `time_outside_70_sec` | delivered | 2 s |
| `outside_70_fraction` | delivered | 0.05 |
| `max_closing_near_mps` / `max_closing_far_mps` | delivered | 0.01 / 0.0106 m/s |
| `min_clearance_m` | delivered | 0.02 m |
| `person_reach_m` | delivered | 0.03 m |
| `waiting_sec` | delivered | 0.5 s |
| `duration_sec` | delivered | 5 s |
| success rate | feasible | non-inferiority margin 0.10 against rule version 2 |

`tools/analyze_handover_results.py` prints this table (`LOCKED`, `PRIMARY_METRIC`,
`PRIMARY_THRESHOLD_SEC`, `SUCCESS_MARGIN`) with the pooled within-condition SD of the rows
it reads beside each value, for context only.

**Changed by the user on 2026-11-28 (Stage 1b; locked).** The thresholds above stand, with
three changes for the simulator's verdict (`LOCKED_1B`, `--stage1b`;
[`sim_handover_policy.md`](sim_handover_policy.md#stage-1b-the-evaluation-fixed-then-retrained-and-re-evaluated)):

- The **primary measure** is `delivery_outside_70_sec`: the time the base is outside ±70° of
  the person's facing over the whole delivery, from the first base pose within 2.0 m of the
  torso axis to the release, standing still included (the recorder's columns 49 and 50,
  parameter `delivery_radius`). Its threshold stays 2 s; `time_outside_70_sec` stays as a
  secondary metric under its name.
- **Test set A** uses the occupied flag that agrees with the hand; the episodes where it
  disagrees are reported as a stress set, outside the verdict.
- **The stop rule is relative**: a policy may not have more `stopped` episodes than rule
  version 2 on the same set.

### Rule version 2 again in Stage 2 (2026-11-29/30)

Stage 2 ran rule version 2 once more on the 34 conditions (repetition 0, the current shared
code with Stage 1b's fixes, the agreeing occupied flag, a bag recorder beside each episode):
the outcome changed in **none** of the 34 conditions against Stage 0.5's three repetitions
(17 handover, 8 set_down, 8 timeout, 1 `no_standoff`, as before). The table, with durations,
time outside 70° and clearances against Stage 0.5's range, is the regression section of
`~/.ros/handover_results/stage2/stage2_tables.md`; see
[`sim_handover_policy.md`](sim_handover_policy.md#stage-2-a-gazebo-probe-and-held-out-reaction-delays).
The bringups were flakier than in Stage 0.5 (23 to 25 retries per chunk of 34, mostly
`controllers not ready` and `grasp_manager could not detach every object at startup`, spread
over the domains), so a chunk took about 3 h.

## Known limitations

- **Nav2 legs** (`use_nav:=true`): in Gazebo Nav2 (RotationShim + MPPI, the
  steering base) did not reach the route's first goal, a straight 0.88 m
  reverse out of the pick slot, in 120 s (`follow_path` aborted repeatedly; the
  base moved 9 cm). The tables use the scripted legs; Nav2 parameters are out
  of scope here. Nav2's path is not checked by `route()`.
- The person is a script: one chair, fixed reaction rules, no head, no gaze, no
  arm model. The "measured" person is the script through a fault injector, not
  a perception pipeline.
- No collision geometry on the person and no collision constraints in the MPC:
  the arm may pass through the person, the chair or the tableware; only the
  candidate filter (backrest lines) and the offer height keep it away. The
  measured TCP path is not checked.
- The height cap does not stop a MoveIt arm motion (the trajectory controller is
  not behind `handover_safety`), and the release permit is not an interlock on
  the gripper: both are checked by the decision maker and audited by the
  recorder.
- Stage 0: a pure rotation of the base was not slowed by the scale (only stopped
  at 0). Since Stage 0.5 the governed gate clamps `|wz|` to 0.5 rad/s × the scale.
  The corner speed columns are an upper bound (linear speed + |wz| × the corner
  radius from `/odom`).
- **The scan check** (Stage 0.5) is a software interlock in a simulation, not a
  safety-rated function and not a person detector: it explains the scan's points
  against hand-measured rectangles and the measured capsule. It cannot see a
  shift of about 0.13 m or less, nothing above or below its plane (the extended
  hand, the head, the gripper, the bottle), and nothing in the arm's shadow; at the
  frontal standoff (facing 90°) it is `BLIND` through the offer. `BLIND` never ends
  a jump hold: such an episode ends `stopped`, the intended fail-safe. A new piece
  of furniture within the stop distance of the footprint, or within 1.0 m of the
  person, stops the robot until it is added to `scan_static`. "Nothing at the
  measured person" only blocks agreement (it holds a jump, it does not stop): a
  biased measured person is otherwise held only by the scan's other two rules and
  the measured stop distance, and the release permit does not consult the scan
  (gating it would bring back the freeze at the facing-0° offer). `gpu_lidar` renders
  visuals: a real 2D lidar would also see the person's legs under the plane and
  miss the visual-only lap.
- Late faults arm at `APPROACH`, the first phase after the base stands at the
  pre-standoff; the dropouts and stales of the late-fault set still count from
  1.2 m, which the route out of the pick slot crosses during AWAY.
- Near the reach limit at scale 0.3 the MPC's base parks under its 0.01 m/s
  deadband before the TCP is within 5 mm (see Gazebo check 6); the handover
  MPC therefore reaches to 15 mm. The MPC's cost and deadband are unchanged.
- The baseline sends the MPC's base box itself (`/whole_body_mpc/base_box`); the
  safety node does not check it. The box only bounds where the MPC may move the
  base; the stop distance still applies everywhere.
- The pick prefix carries the sim's own flakes, outside the handover: the
  attach depends on `grasp_manager`'s 1 s wall-clock confirmation (the baseline
  retries it once), and at some bringups `grasp_manager` cannot detach every
  graspable object at startup ("may stay welded to the gripper"), after which
  the scripted pick strikes the bottle (TCP 12–14 cm off at the attach). The
  batch runner now rejects such a bringup and retries it; the counts are in the
  tables below.
- The MoveIt move from 'home' to the carry pose lifts the TCP above 1.00 m for
  about a second: `handover_safety` reports `STOP: tcp above the height cap`
  during the pick. The base is still then, so nothing is lost, but the cap is
  crossed by a motion it does not govern.
- Base obstacles are hand-measured rectangles (meshes, a lidar scan), not a
  costmap. Other furniture of the house is not in the config.
- All thresholds are starting values; the reach proxy's thresholds come from a
  kinematic plant, not from Gazebo.

## Key files

Stage 1 (the kinematic simulator, the fidelity gate, rule versions 3 and 4, the learned
policy): [`docs/sim_handover_policy.md`](sim_handover_policy.md). The launch takes three more
arguments since then: `occupied` and `extend_from_occupied` (the person's occupied cue, both
`false` by default: the Stage 0.5 person), and `policy_weights` (a `policy.npz`; empty by
default: the rules of `rule_version`, which now takes 1 to 4).

| File | What |
|---|---|
| `src/ranger_sim/scripts/handover_core.py` | geometry, candidates, poses, ramp, routes, `Decisions` / `RuleDecisions` (rule version 1) |
| `src/ranger_sim/scripts/handover_config.py` | the shared parameters and their checks (re-exported by `handover_core`) |
| `src/ranger_sim/scripts/handover_rules_v2.py` | `RuleDecisionsV2` (Stage 0.5) |
| `src/ranger_sim/scripts/handover_scan.py` | the scan check: classes, expectation, `ScanCheck` (Stage 0.5) |
| `src/ranger_sim/scripts/person_proxy.py` | the person node (`PersonScript`, `FaultInjector` live in `handover_person.py` since Stage 1 and are re-exported) |
| `src/ranger_sim/scripts/handover_person.py` | `PersonScript`, `FaultInjector`, the occupied cue (Stage 1; no rclpy) |
| `src/ranger_sim/scripts/handover_safety.py` | `SafetyRules`, the hard limits node |
| `src/ranger_sim/scripts/handover_baseline.py` | the rule baseline (a `WbmpcReachDemo`) |
| `src/ranger_sim/scripts/handover_recorder.py` | the recorder node (`EpisodeMetrics` and the columns live in `handover_metrics.py` since Stage 1) |
| `src/ranger_sim/scripts/handover_metrics.py` | `EpisodeMetrics`, the 56 columns, `write_row` (Stage 1, 1b, 4; no rclpy) |
| `src/ranger_sim/scripts/handover_rules_v3.py` | rule versions 3 and 4, `make_rules` (Stage 1) |
| `src/ranger_sim/scripts/handover_policy.py` | the learned policy's NumPy side (`policy_weights`, Stage 1) |
| `src/ranger_sim/scripts/handover_commitment.py` | Stage 4: the commitment contract (`valid`, the admission, the continuation's state machine; no rclpy) |
| `src/ranger_sim/scripts/handover_withdrawal.py` | Stage 4: the baseline under the monitor (`mechanism:=P-M`) |
| `src/ranger_sim/scripts/handover_withdrawal_log.py` | Stage 4: the recorder's log of a withdrawal (`episodes.withdrawal.jsonl`; no rclpy) |
| `src/ranger_sim/launch/handover_baseline.launch.py`, `handover_common.py` | the launch |
| `src/ranger_sim/config/handover.yaml` | every threshold with its source |
| `src/ranger_sim/tools/run_handover_batch.py` | the episode sets, repetitions, retry, resume |
| `src/ranger_sim/tools/analyze_handover_results.py` | every table, the feasibility, the fault verdicts, the locked thresholds; `--stage1` (Stage 1), `--stage1b` (Stage 1b) |
| `src/ranger_sim/test/test_handover_*.py`, `test_person_proxy.py`, `test_run_handover_batch.py`, `test_analyze_handover_results.py` | tests (`test_handover_sim.py`: Gazebo, GPU) |
