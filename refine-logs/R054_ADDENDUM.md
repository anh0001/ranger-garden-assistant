# R054 addendum (2026-12-10): the takes and the two videos

`R054_VIDEO_NOTE.md` is checksummed and committed (`6ef422f`) and is left as written. This
addendum records what was played under it. Three Gazebo episodes, all on 2026-12-10, launch
file at commit `58a87c0`, on the note's one condition.

**The videos are an illustration, not a result.** No number in this addendum is a measurement
of the method, and nothing here is compared. The rows are in
`~/.ros/videos/handover_person/rows.csv` and enter no table, figure or ledger sentence.

## The takes

| take | decider | outcome in the row | status |
|---|---|---|---|
| rule 2, take 1 | rule 2 as it is | `handover` | **the video** |
| policy, take 1 | `stage1_seed0`, P-AM 0.07 | `failed` at the pick's "attach object" (no attach confirmation, twice), 20 s in, before the delivery began | technical failure; retaken as the note allows |
| policy, take 2 | `stage1_seed0`, P-AM 0.07 | `handover` | **the video** |

No take was discarded for its outcome. No bringup failed. The condition was not changed. The
existing camera rig was used; no second rig was added.

## The files

| file | sha256 | length |
|---|---|---|
| `docs/sim_handover_person_rule2_small_house.mp4` | `27d6cc9ab3013ba40f4fc9be5cb1fd35f83db78f7088ff9b7a9bdac96abf4b4e` | 236.5 s, 1280 x 720 |
| `docs/sim_handover_person_policy_small_house.mp4` | `c15ba1c0445d106bf632b5edcf30a190f991b32c88b02c5811bd1489293d95eb` | 142.8 s, 1280 x 720 |

They are byte copies of `rule2_take1.mp4` and `policy_take2.mp4` in
`~/.ros/videos/handover_person/`. The failed take's file (`policy_take1.mp4`, sha256
`f1b1b90a…dd3c64`) and the three takes' logs stay there and are not in the repository. The two
lengths are properties of two single episodes on a band chosen as favourable (see the note);
their difference is not an effect size and is not to be quoted as one.

## What the videos show, from twelve frames of each

Both: the seated person stand-in (blue torso, head, lap and thighs) on the chair at the dining
table, in the wide camera's frame for the whole video; the robot picks the bottle from the
table (the overlay turns to ATTACHED), drives away west, comes back and offers; the overlay
turns to DETACHED and the robot drives away. The wrist camera's inset shows the person at the
offer. The title line reads "handover, illustration | decider: ...".

- **Rule 2.** The robot first heads for a pre-standoff south of the person. The person turns;
  the episode's log has "re-choosing the standoff (1): the facing changed", and the
  robot drives round to a second pre-standoff on the other side before it offers.
- **Policy.** The log gives its choice as "bearing 90 deg, 0.90 m": the robot drives to the
  person's side and offers from there; no re-choice is logged. Whether this offer is inside
  the 70-degree limit was not measured here; ledger sentence 12 is the record on that.

Not looked at: every frame of either video; the hand marker's motion frame by frame. Nobody
has watched the videos through; the user should before showing them.

## A disclosure outside this note's runs

On 2026-12-09, while looking for existing video files, a `find` for video file names walked
`~/.ros/handover_results` and `~/archives`. It listed no file under `transfer/R028/` or
`transfer/R029/` (none matched), and it opened and read no file there; but it did traverse
those directories' names. The sealed archive was not opened.

## After the takes

A code review of the launch file found nothing critical or high. Two medium findings were
fixed in commit `d3eea05`, after the videos were recorded: the title is now built without a
Python expression (a policy path containing a quote broke it), and a test holds the
results-file check in place before anything is spawned. Neither changes what the recorded
takes ran: their title and their results file were the ones this addendum states. 20 tests
pass; `sha256sum -c refine-logs/R026_FOLLOWUP_CODE.sha256` reports every file OK.
