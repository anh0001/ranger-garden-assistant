# R055 (2026-12-11): one illustration video of a handover with a body that looks like a person

Status: pre-stated. Written, checksummed and committed before the episode is played. It is not
edited afterwards; what happened goes into a dated addendum.

User decisions, 2026-12-11:

- the purpose, in the user's words: "Video itu untuk menunjukkan secara visual bagaimana human
  friendly robot memberikan sesuatu pada seseorang";
- "do as suggested", on the assistant's proposal: one video, rule 2, the Fuel body
  `FemaleVisitorSit`, R054's condition and seed, the scan check on `enforce`, a descriptive
  title, a display criterion written before the take, a new launch file.

The proposal came out of two sessions of a simulated review panel (language-model personas, no
people). Its points are used below; one of its members did not agree, and that is said in "What
this video cannot show".

The user was also asked whether the physical robot is off. That question was not answered in
words. What the take rests on instead is in "Code and commands".

## What this is, and is not

- **An illustration.** `docs/sim_handover_person_rule2_small_house.mp4` (R054) shows the same
  kind of episode with the study's stand-in, a blue figure of boxes and cylinders. This video
  shows it with a body that looks like a seated person.
- **Not a result.** One Gazebo episode is played for it (at most four takes, see "Takes"). Its
  row goes to `~/.ros/videos/handover_person_visitor/rows.csv`, outside
  `~/.ros/handover_results`; it enters no table, no figure and no sentence of the ledger
  (`R043_CLOSING_NOTE.md`, corrected by `R043_ADDENDUM.md`), and nothing is compared or
  concluded from it. The launch refuses a results file under `~/.ros/handover_results`.
- Under `R046_WRITING_PROTOCOL.md` rule 3 a new episode needs its own pre-stated note and the
  user's decision. This is that note.
- Simulation only, with a scripted person: no human participant, no physical robot.
- No run of the handover study used this body. The study's person is `models/person_proxy.sdf`.

## What this video cannot show

"Human friendly" is the user's word for what the project aims at. The video does not show or
measure it, and no text may say that it does:

- there is no human in it and no human response is measured;
- the body is a still mesh with no skeleton: it turns as one piece, its arms stay on the
  handbag, it does not look at the robot, and the hand that takes the bottle is still the
  marker sphere `models/person_hand.sdf`;
- one episode, on a condition chosen knowing its outcome with the stand-in (next section).

Wording that goes with the video:

- on screen, the title line: "Simulation, illustration: scripted person, no human response
  measured  |  decider: rule 2";
- under the video, wherever it is shown: "Ilustrasi simulasi: robot menyerahkan botol kepada
  orang duduk yang di-script; tidak ada manusia dan tidak ada respons yang diukur." (English:
  "Simulation, illustration: the robot hands a bottle to a scripted seated person; no human is
  present and no response is measured."), then: "The study's lidar check was set up for the
  stand-in's outline, not for this body; its log here is not comparable with the study's.",
  then the credit: "Seated person: FemaleVisitorSit by OpenRobotics (Gazebo Fuel), CC BY 4.0."
- The lidar sentence is under the video and not in the title because the recorder draws the
  title on one line of 1248 px and does not cut it: every title tried with both remarks
  measured 1261 px or more.
- Not to be used for this video: "human-friendly", "natural", "comfortable", "safe", "the
  person accepts", or any number read off the video.

One member of the review panel (the human-robot-interaction persona) held to the end that a
video of this kind gives no evidence about friendliness even if every condition here is met.
This note agrees: the video shows what the set-up looks like, nothing more.

## The condition, fixed now

R054's, unchanged:

| | |
|---|---|
| person | initial facing 0 rad, left hand, extends the hand, reaction delay [0.5, 1.0] s |
| turn | +0.8 rad, 13.0 s after the baseline's AWAY ended (`facing_change_at:=13`) |
| seed | 2054 |
| scan check | enforce |
| scene | `small_house`, `use_nav:=false` |
| decider | rule 2 as it is: `rule_version:=2 mechanism:=off` |
| body | `person_model:=person_visitor_female` |

**How it was chosen, plainly.** Not blind. R054's rule 2 take on this very condition and seed,
with the stand-in, ended `handover` after one re-choice of the standoff (236.5 s;
`R054_ADDENDUM.md`). The condition is reused knowing that. A new seed or a new condition was
not taken, because choosing one until the video looks good would be a search; and what R054's
note says about this band (the favourable one) holds here too. With another body the episode
need not go the same way: the person script, the measured pose and the deciding code are the
same, the lidar's view of the body is not.

**One decider.** Only rule 2 is recorded. No policy video is made under this note, so the video
invites no comparison between deciders.

**The body.** Gazebo Fuel `FemaleVisitorSit` (OpenRobotics, version 2, CC BY 4.0), shown by the
wrapper `models/person_visitor_female/model.sdf` under the stand-in's model name. Chosen by
hand from the still frames of 2026-12-10 (`docs/sim_handover_baseline.md`, "A body that looks
like a person"); `MaleVisitorSit` would have served as well. The female body is the one whose
three lidar readings were taken after the look tool's fixes.

## The scan check

`scan_check:=enforce`, as in R054. What is known before the take
(`R055_person_video/README.md`):

- from the robot's start pose the frozen classifier counts 0 or 1 person points on this body
  (13, 7 and 5 on the stand-in), because the body has no lap box reaching forward at the scan's
  height;
- fewer than 3 person points while the person is expected is logged as "scan: nothing at the
  measured person". That is reported and withholds agreement; it is not a stop. Agreement is
  needed only to end a hold after the measured body jumped more than 0.15 m, and a turn in
  place is no jump;
- offline, no point of this mesh's cut at the scan's height is classed a stranger from seven
  base poses of the R054 take (occlusion ignored);
- no scan has been read from a standoff with this body, and no episode has been played with it.

So the scan check's log is expected to differ from R054's, and a stop by it is not expected but
is not excluded. Whatever it does stands (see "Takes").

## Takes

- One take is the aim. One call of `R055_person_video/take.py` is one take.
- **Nothing is played off the books.** Before take 1 the launch is checked only by its unit
  tests and by printing its arguments and description (`ros2 launch --show-args`, `--print`).
  The first full launch with this body is take 1.
- **A technical failure** is decided from the take's logs and its row only, never from watching
  the MP4. It is one of:
  1. the bringup is unusable (the runner prints "bringup unusable");
  2. the launch refuses to start, a model (the rig, the body or the hand) is not spawned, or
     the video recorder logs no first frame;
  3. no row is written, or the row's outcome is `failed` with a `failed_step` of the scripted
     pick, before the baseline's phase AWAY begins;
  4. the MP4 is not written or `ffprobe` cannot read it.
- A technical failure allows a retake and counts as a take. At most 4 takes in all. If the
  launch file has to be fixed after a failed take, the fix is a new commit named in the
  addendum.
- **Not a technical failure:** a stop by the safety layer or the scan check, "scan: nothing at
  the measured person", a timeout, a set-down, `no_standoff`, or any other outcome once phase
  AWAY has begun. Such a take is the take. It is not retaken, the condition is not changed, and
  it is reported.
- No retake for how the video looks.
- If none of 4 takes gets past the pick, that is reported to the user and nothing more is
  played.

## Whether the video is shown: fixed before the take

Frames. From the take's MP4, one frame every 0.5 s of video, from the first frame whose caption
reads "phase OFFER" to the first frame whose caption reads "MPC: back off" (the captions are
the baseline's log lines). The frames are read by the assistant, not blind: it knows what is
hoped for. They are kept beside the take, and their hashes go into the addendum, so the user
can check the reading.

The criterion is met when, in at least one of those frames, in the wide view (the wrist
camera's inset does not count), these three are recognisable at once:

1. the person's body, head and torso both (part of it may be hidden by the robot or the table);
2. the bottle, in the gripper or just released;
3. the hand marker, any part of it.

Three outcomes, and no other:

- **A. The row's outcome is `handover` and the criterion is met.** The MP4 is byte-copied to
  `docs/sim_handover_person_visitor_rule2_small_house.mp4` and may be shown with the wording
  above.
- **B. `handover`, criterion not met.** The MP4 is not copied to `docs/` and is not shown. This
  is recorded as a video set aside, not as a retake: nothing is replayed and the camera is not
  moved under this note. The user is asked whether to open the next body option (Microsoft
  Rocketbox through Blender; Blender is not installed).
- **C. No handover** (a stop, a timeout, a set-down, `no_standoff`). The take stands and is
  reported with its row and log lines. The MP4 is not copied to `docs/`. What follows is the
  user's decision.

Also written down from the frames, but no gate: what the body is seen doing at the handover
(for instance facing away from the robot, hands on the bag while a sphere takes the bottle).

## Code and commands

- Launch: `src/ranger_sim/launch/record_handover_person_video.launch.py`, commit `85043af`,
  sha256 `248beeb9b49f212c1a46fbb957247f9aa660ef028abcfc3e58eeddbf2e3040cf`. It is R054's launch
  (`record_handover_video.launch.py`, unchanged, sha256 `89294e9e…9adeb6`) with the body's file
  and the title changed; `src/ranger_sim/test/test_handover_person_video_launch.py` (27 pass)
  compares the two launches' arguments, spawns, nodes, node parameters and exit handlers. A
  body whose mesh is not fetched, an unknown body, or a title wider than the frame is refused
  before anything is spawned.
- New files only: `sha256sum -c refine-logs/R026_FOLLOWUP_CODE.sha256` is all OK on 2026-12-11
  with them present.
- The body: zip sha256 `84d2a9c65c6e8841d9671e9cb871d2c3834ae303a0086d55f5d9e37a9579d1fd`
  (`tools/person_assets.yaml`, checked by the fetch); `meshes/FemaleVisitorSit.obj` sha256
  `78bb2be8adb66f3bc71369ce774bb6b843978f9144e5f66431282947078c0a71`; the wrapper
  `models/person_visitor_female/model.sdf` sha256
  `6abd7b08e79221d34c400775dd3f7af6c18f7fc9d74775791f8cab010d2d2f86`.
- The lidar readings, the two scripts that classify them, their output and the runner:
  `refine-logs/R055_person_video/`, checksums in `R055_PERSON_VIDEO_FILES.sha256`.
- Bringup, per take, in its own ROS domain and Gazebo partition as the batch runner does:
  `ros2 launch ranger_sim sim_bringup.launch.py headless:=true handover_gate:=true launch_nav:=false`
- Episode: `ros2 launch <repo>/src/ranger_sim/launch/record_handover_person_video.launch.py`
  with the condition's arguments, `results_file:=~/.ros/videos/handover_person_visitor/rows.csv`
  and `output_path:=~/.ros/videos/handover_person_visitor/rule2_take<k>.mp4`. The launch is run
  by its path; the logs of the bringup and the episode are kept beside the MP4.
- The other job on the GPU is not touched.
- **The physical robot.** Whether it is off was asked and not answered. The take rests on
  this: this machine has no CAN interface (`/sys/class/net` on 2026-12-11: bridges, `docker0`,
  `eth0`, `eth1`, `lo`, `tailscale0` and `veth*` only; no `can_base`, no `can_piper`), no
  driver of the base or the arm is running, the episode runs with `ROS_LOCALHOST_ONLY=1` in a
  ROS domain of its own, and the nodes that command the base or the arm start only after the
  first camera frame from Gazebo. This is checked again right before each take and written in
  the addendum.

## What the addendum will hold

Every take with its outcome and, for a retake, the log line that made it a technical failure;
the commit; the MP4's hash; the scan check's states as logged; the frames read and their
hashes; which of A, B or C it was; and what the frames show, with no measurement taken from
them.
