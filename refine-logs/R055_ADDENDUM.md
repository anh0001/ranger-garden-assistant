# R055 addendum (2026-12-11): four takes, no video

`R055_PERSON_VIDEO_NOTE.md` is checksummed and committed (`2bad87b`) and is left as written.
This addendum records what was played under it on 2026-12-11.

**Outcome: all four takes the note allows were used, each ended in a technical failure, and
none got past the scripted pick. There is no video. As the note says, nothing more is played;
what follows is the user's decision.**

None of the note's outcomes A, B or C applies: no take reached a delivery. The display
criterion was not applied and no frame was read. Nothing was copied to `docs/`.

## The takes

| take | started (JST) | launch commit | how far it got | what ended it | class in the note |
|---|---|---|---|---|---|
| 1 | 15:28 | `85043af` | bringup ready; the recording launch refused to start | `launch configuration 'policy_weights' does not exist` | 2 (the launch refuses to start) |
| 2 | 15:30 | `13a3b0b` | bringup only | `bringup unusable: controllers not ready` after 240 s | 1 (bringup) |
| 3 | 15:36 | `13a3b0b` | rig, body and hand spawned, first camera frame, the pick began | `FAILED: slow base` on the pick's first leg; row `outcome=failed`, `failed_step=slow base`; before phase AWAY | 3 (failed in the scripted pick) |
| 4 | 15:38 | `13a3b0b` | bringup only | `bringup unusable: grasp_manager could not detach every object at startup` | 1 (bringup) |

Each class was decided from the logs and the row, as the note requires. No take was set aside
for an outcome or for how it looked: no take has an outcome of a delivery, and no video was
watched.

### Take 1: a defect of the new launch file

The launch file of commit `85043af` (sha256 `248beeb9…e3040cf`, the one the note names) ran its
two checks before the arguments of `record_handover_video.launch.py` were declared. The title
check reads `policy_weights`, which the take does not pass, so the launch stopped with the line
above before anything was spawned: no model, no node that moves the robot, no row, no MP4.

The checks the note allowed before take 1 (unit tests, the printed description) did not show
it: the tests gave the checks a context in which every default was already set, and printing
a description does not run it. The title check itself was never reviewed: the reviewer read
commit `e0155fe`, which had no such check, and the check was added afterwards, in `85043af`, in
answer to that review. So the defect came in after the review and went into take 1 unread.

Fix, as the note provides ("a new commit named in the addendum"):

- `2c74b38` test: the arguments and checks are run in the launch's own order with only a
  take's arguments (2 fail, with the take's error);
- `13a3b0b` fix: the checks go after the last argument (29 pass; 127 with the other person and
  video tests). Launch file sha256
  `d9f4fee3806ac0db487e01edbdc168cb50da4f70c873741c2f57e71a3a3d89b1`. Takes 2 to 4 used it.
  `sha256sum -c refine-logs/R026_FOLLOWUP_CODE.sha256` stayed all OK.

### Takes 2 and 4: the bringup

The recording launch was not started in either, so no person model existed in the world.

- Take 2: the robot never appeared in Gazebo. In the bringup log `robot_state_publisher` has
  "failed to send response to /robot_state_publisher/get_parameters (timeout)", `gz_ros2_control`
  never logs "Received URDF from param server", and `grasp_manager` has "robot model 'ranger'
  not in world after 60 s". The guide records a failure of this shape for one ROS domain
  (`docs/sim_handover_baseline.md`: "`create` never gets `robot_description`").
- Take 4: `grasp_manager` has "no 'detached' confirmation within 20.0 s for
  ['supplement_bottle']", a start-up failure the guide also records and the batch runner
  retries.

Two of the day's five bringups failed (takes 2 and 4; takes 1 and 3 and the check below came
up). R054's three takes had none. The cause was not looked for, but the rate is not new: the
guide records first bringups failing in 70 of 225 and 42 of 132 attempts of two earlier stages
(about 0.3), with these same signatures. The note counted a failed bringup as a take; at that
rate four takes was a small allowance, and that is a weakness of the note's take rule, written
by the assistant, not a finding about the body.

### Take 3: the slow base of the pick

The launch worked as far as it went: three `OK creation of entity` lines (rig, body, hand),
"video recording started", then the nodes that move the robot. The episode ended on its first
base leg:

    scripted leg slower than 20 s of sim time (prefix guard): 0.229 m left after 26.7 s wall /
    20.0 s sim, mean speed 0.008 m/s, last command (0.229, 0.000, -0.000), handover_safety
    'OK', scale reason ''

That is the study's known prefix failure ("The slow base of the pick" in the guide): the base
stops 0.156 m into the 0.385 m leg with the safety layer reporting OK and no speed scale. It
was first seen in Stage 0 and recurred in later stages, always with the stand-in (no other
body existed then), and the study's runner retries it. One episode cannot show that the new
body plays no part; nothing in the log points to it. Take 3 ran in ROS domain 63 about half a
minute after the bringup check below was stopped in that same domain; whether that bears on
its slow base is unknown.

The scan check logged two lines in this take, and no stop: `START -> STALE`, then
`STALE -> BLIND (person 1, strangers 11 [0 near the person, box None], near 0, static 66, own 0,
blind 0, expected False)`. The counts are those of the reading saved on 2026-12-10 for this
body at facing 0 with the hand at rest (`R055_person_video/classify_scan.out.txt`). The episode
ended before the person turned, so "scan: nothing at the measured person" had no occasion to be
logged, and the scan check's behaviour with this body during a delivery is still unread.

Its MP4 exists (27.4 s, 822 frames: the pick's first steps). It was not opened and is not
shown.

## One run that was not a take

After take 2, at 15:35, the simulator alone was brought up in the ROS domain of take 3 and
stopped again (`bringup_check_63.txt`): ready after 21 s. No recording launch, no person model,
no episode. The note says "nothing is played off the books" and lists what may be checked
before take 1; this check is not on that list, came after take 2, and is written here so that
the reader can judge it. Its purpose was to learn whether the failure of take 2 would repeat
before the third take was spent.

## The physical robot

Checked right before each take, as the note says, at 06:27:51, 06:29:56, 06:35:50 and 06:37:40
UTC: no `can*` interface in `/sys/class/net`, and no driver of the base or the arm, no Gazebo
server and no `ros2 launch` process running. Every take ran with `ROS_LOCALHOST_ONLY=1` in its
own ROS domain (61 to 64). In takes 1, 2 and 4 no node that commands the base or the arm was
started.

## The files

In `~/.ros/videos/handover_person_visitor/`, not in the repository:

| file | sha256 |
|---|---|
| `rule2_take1.bringup.txt` | `3214b9aacbea608f71f15a949d13732e188f097b3960433b4b217e5139372329` |
| `rule2_take1.episode.txt` | `d5231bc7ea5f2ae1e24bfea660e7d5fb08b0ed6aff68fcd53df25b9a0d6ae47c` |
| `rule2_take2.bringup.txt` | `0e8075546d5a2b1c4ccfd2991dc0fe36146a83f4b1d83d45acd016a232ccec39` |
| `rule2_take3.bringup.txt` | `1caff07998107ca8ea88f3a7d21f3e008a8e5d99d2c89d2e29e9f93c36004e69` |
| `rule2_take3.episode.txt` | `3a93d8cb0831893a0a901d55d7bcf82fa626d092d5ac7fc38a441ae27d648bc2` |
| `rule2_take3.mp4` | `f345f51da6b9a28f15ccb384f558880c9e45ca682e071a00f6d4074a53aa81f8` |
| `rule2_take4.bringup.txt` | `fddf2096596deec3ce301e3020b0ed1c24fa939de04657bfe005cdef6265b34e` |
| `rows.csv` (one row, take 3) | `98fdd4d12b823c36ccdc477f0a1855dfd57ee51b76a57743ff1108170a63ed03` |
| `bringup_check_63.txt` | `dcfff68167d597b5462e43afec7b702e4d065f2d41f6b9035f2d15dc3da30998` |

The row is no part of the handover study and enters no table, figure or ledger sentence.

## What is and is not known now

- Known: the new launch spawns the rig, the chosen body and the hand, records, and starts the
  episode (take 3, once).
- Not known: how a delivery goes with this body; what the scan check logs once the person has
  turned; what the handover looks like on screen. The question the video was for is open.
- The note's limit of four takes is spent. More takes need the user's word; if given, it is
  recorded in a further dated addendum, and the note's condition, take rule and display
  criterion stay as written.

## Corrections to this addendum, 2026-12-11 (same day, a second commit)

The first committed text (`da86a4a`) said of take 1's defect that "a reviewer's read of the
file did not show it either". That was wrong and is replaced above: the check with the defect
was added after the review. Added in the same commit: the guide's recorded bringup failure
rate with what it means for the take rule, and the line on take 3 and the bringup check
sharing a domain.
