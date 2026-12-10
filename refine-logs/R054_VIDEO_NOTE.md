# R054 (2026-12-10): two illustration videos of a handover with the seated person

Status: pre-stated. Written, checksummed and committed before either episode is played. It is
not edited afterwards; what happened goes into a dated addendum.

User decision, 2026-12-09/10: "tambahkan orang pada video tersebut. dan rekam lagi video nya",
then "go ahead" on the plan (the existing person stand-in, two videos: rule 2 and the policy,
the physical robot off).

## What this is, and is not

- **An illustration.** The existing video `docs/sim_wbmpc_handover_small_house.mp4` (2026-11-21)
  shows a reach to a fixed marker with nobody in the scene. These two videos show what an
  episode of the study looks like: the scripted seated person, its turn, its hand, the robot's
  choice of a standoff and the offer.
- **Not a result.** Two Gazebo episodes are played for it. Their rows go to
  `~/.ros/videos/handover_person/rows.csv`, outside `~/.ros/handover_results`; they enter no
  table, no figure and no sentence of the ledger (`R043_CLOSING_NOTE.md`, corrected by
  `R043_ADDENDUM.md`), and nothing is compared or concluded from them. The launch refuses a
  results file under `~/.ros/handover_results`.
- Under `R046_WRITING_PROTOCOL.md` rule 3 a new episode needs its own pre-stated note and the
  user's decision. This is that note. A text may show the videos only as an illustration of the
  set-up, with the wording of this section, and never as evidence for a ledger sentence.
- Simulation only, with a scripted person: no human participant, no physical robot.

## The condition, fixed now

One condition, chosen by hand, the same for both videos:

| | |
|---|---|
| person | initial facing 0 rad, left hand, extends the hand, reaction delay [0.5, 1.0] s |
| turn | +0.8 rad, 13.0 s after the baseline's AWAY ended (`facing_change_at:=13`) |
| seed | 2054 |
| scan check | enforce |
| scene | `small_house`, `use_nav:=false` |

It is in the band "initial facing under 30 degrees, positive turn". It is the person of the
baseline table's condition 32 with a turn time (13.0 s) that is not one of the transfer set's
(3.3, 10.0, 16.7, 23.3, 30.0, 36.7 s) and a seed that is no key of any set; so it is no key of
C, C_turn or the transfer set.

**How it was chosen, plainly.** Not blind. The plan shown to the user proposed facing 30
degrees; that is changed here, before any play, because by the project's record (plan item 30)
the 30-degree turning person of the baseline table (condition 33) ended `no_standoff` under
rule 2 in every earlier stage, which would show no handover. Condition 32's person was chosen knowing
that Part B's read tables count 20 turning pairs of this person (`R040_NOTE.md`), that is, both
deciders delivered on most of its turning keys; and knowing ledger sentences 10, 12 and 13:
this band is where the policy's gain is concentrated, and at low facing the policy offers from
the side, outside the 70-degree limit. The videos therefore show the favourable band. They do
not show the 30 to 60 band with positive turns, where the policy is worse than rules 3 and 4,
nor a person who does not turn.

## The two deciders

| video | decider | arguments |
|---|---|---|
| `docs/sim_handover_person_rule2_small_house.mp4` | rule 2 as it is | `rule_version:=2 mechanism:=off` |
| `docs/sim_handover_person_policy_small_house.mp4` | `stage1_seed0` under P-AM at 0.07 | `rule_version:=2 mechanism:=P-AM m_park:=0.07 policy_weights:=<file>` |

These are R027's and R032's settings. The weights are
`~/.ros/handover_results/stage4/transfer/weights/stage1_seed0.npz`, sha256
`f0df220f43f387940c87a11a2e005a2e3ac6785202806d6dad4a6e7a6f7abe73` (the value of
`R026_FOLLOWUP.md`), read in place. Nothing else under `transfer/` is opened; `R028/` and
`R029/` stay closed.

Each video's title line names its decider and carries the word "illustration".

## Takes

- One take per decider is the aim.
- A retake is allowed only for a technical failure: the bringup does not come up, the episode
  fails before the delivery begins (the scripted pick), the video file is not written or is
  unreadable, or the person or the robot is out of the camera's frame.
- If a take reaches the delivery, it is the video, whatever its outcome (handover, set-down,
  timeout, stop). The condition is not changed after an outcome is seen.
- Every take, with its outcome and the reason for any retake, is listed in the addendum.
- At most 4 takes per decider. If none of a decider's takes reaches the delivery by then, that
  is reported to the user and nothing more is played.

## Code and commands

- Launch: `src/ranger_sim/launch/record_handover_video.launch.py` (commit `58a87c0`; tests
  `src/ranger_sim/test/test_handover_video_launch.py`, 18 pass). A new file: no file of the
  frozen manifest is changed (`sha256sum -c refine-logs/R026_FOLLOWUP_CODE.sha256`: all OK on
  2026-12-10 with the new files present). The camera is the scene's existing rig
  (`models/video_rig_small_house.sdf`); if the person is out of frame, a second rig file is
  added as a new file and named in the addendum.
- Bringup, per take, in its own ROS domain and Gazebo partition as the batch runner does:
  `ros2 launch ranger_sim sim_bringup.launch.py headless:=true handover_gate:=true launch_nav:=false`
- Episode: `ros2 launch <repo>/src/ranger_sim/launch/record_handover_video.launch.py` with the
  condition's and the decider's arguments, `results_file:=~/.ros/videos/handover_person/rows.csv`
  and `output_path:=~/.ros/videos/handover_person/<decider>_take<k>.mp4`.
- The other job on the GPU is not touched.
- The physical robot is off (the user's word). The movers start only after the first camera
  frame from Gazebo.

## What the addendum will hold

The takes and their outcomes, the commit, the hashes of the two MP4 files, and what the videos
show, described from frames (person visible, turn, hand, offer as it appears), with no
measurement taken from them.
