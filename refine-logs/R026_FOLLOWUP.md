# R026's follow-up: the frozen code, the 58 keys and the [kin] values, before R027

Written 2026-12-06, after the smoke and the [kin] run on the transfer set, before any row of
R027 exists. Its checksum is in `R026_FOLLOWUP.sha256`. R026 and its checksum are not edited;
this note is R026's Order 5. [gz] marks Gazebo, [kin] the kinematic simulator. Simulation
only.

## Whose choices these are

- The user's message of 2026-12-06, verbatim: "Use the advisor to answer in complete then
  continue experiments again". It is R026's delegation too.
- **The choices below are the advisor's or the author's, under that delegation.** Each is
  labelled. None is the user's words.
- Everything here is written before the data it governs: no Gazebo episode of R027 to R032
  has run.

## The code frozen for R027 to R032

- **Commits:** 6ad9978 (R026's items 1 to 5) and cc28c65 (the poll count, below). Nothing
  under `src/ranger_sim` is edited while a part runs (R026, Order 6).
- **The working tree differs from cc28c65 in three files that are not M7's**, all edited on
  2026-11-21, before G0. They are `gazebo.launch.py` and `spawn_robot.launch.py` (the default
  world, the small house, which G0 also ran in) and `test_pick_place_scenes.py` (a test, not
  run). The install is `--symlink-install`, so the launch files run as they stand in the working
  tree. The checksums below are therefore of the working tree, not of the commit.
- **`R026_FOLLOWUP_CODE.sha256`:** `sha256sum` of every tracked file of `ranger_sim`,
  `ranger_description` and `ranger_piper_moveit` in the working tree, 191 files. Its own
  sha256 is `6469b66b7ef0f8ddfe282a92d61aaae50b8b030ce4aa2544e769864b0d1e376e`.
- **`R026_FOLLOWUP_SUBMODULES.txt`:** the submodules' pinned commits (`git submodule status`),
  sha256 `81488a9df8a8537c30be6ad4ac4e0f94d2bdd0e126cd22cf341c653aec3cc14d`.
- **The files M7 runs, taken from the manifest:**

  | File | sha256 |
  |---|---|
  | `scripts/handover_withdrawal.py` | `43757c2d83fbd4c3ff19ee5900ddb472cf80ecc0c5b701a55e5beb31e67864f5` |
  | `scripts/handover_baseline.py` (R027 runs it unchanged) | `ecf62f8335ac5b452175914985a5a6e1553a560028f24bd10cc3770d20537fb1` |
  | `scripts/person_proxy.py` | `c269e8f65879d77639b34fce388365af91a2cb2afe1e6db5957b62cd133f2a71` |
  | `scripts/handover_recorder.py` | `217d13487ffcb42cbd2ea47696b3ee8b102127011cc12c3ca57e56040acac674` |
  | `scripts/handover_withdrawal_log.py` | `089c4c1e2546b3e001d568cc481aadcfb385aea99e7f288b454845da645b5d62` |
  | `scripts/handover_contract_episode.py` ([kin]) | `5b155386cfb089c4a904a46ac7026a06f8814c8d41edc15984f2859cd0bc7c6d` |
  | `launch/handover_common.py` | `1a09cd064803576435caea7c361dadf87b60be0f452aa1bb47daa754994d043d` |
  | `launch/gazebo.launch.py` (working tree) | `4f27a64c31cfc17434c54da15a61538df56577e35416da73f8aa0f09b4996ac3` |
  | `launch/spawn_robot.launch.py` (working tree) | `aae96db96716dae152089cc738021dafd0611d3595a7151cec75f7979921ee6a` |
  | `tools/run_handover_batch.py` | `32adb0f94cf01dfe822e13a48fa6641c5dc7f2237fa85fa8e860244e235853bf` |
  | `tools/run_handover_sim_batch.py` | `a74d7fb65b6bb7ba5b8d0d1d6244ded20443f20ab19509ba32d6d22723085db8` |
  | `tools/handover_stage4_tables.py` | `4572e2bae88f1b9911e41bcf5a09ed4142c8b213b26ea92227f1436b1e099c1f` |
  | **`tools/handover_transfer_tables.py` (R030's tool, item 5)** | `0f7f963fc4515392d1b667d3e6ca1e704e796c2aacd3c964bdc477c727cdd127` |

- **The weights:** `~/.ros/handover_results/stage4/transfer/weights/stage1_seed0.npz` is a copy of
  `stage1/train/seed0/policy.npz`. Its sha256 is
  `f0df220f43f387940c87a11a2e005a2e3ac6785202806d6dad4a6e7a6f7abe73`, the same as D's
  `stage1_seed0` `weights_sha256`. A Gazebo row's `policy` column is the file's stem,
  `stage1_seed0`.
- **The nominal withdrawal timing of the bracket** (the [kin] monitor runs only):
  `config/handover_withdrawal_bracket/nominal.json`, sha256
  `563cbdbed82a58056226c0341ea117a8325092bebc6afd155c5b39dbe5a2a658`.

## The 58 keys

The command, with each decider's mechanism, margin and weights:
`run_handover_batch.py --set transfer --seed 0 --rule-version 2 --repetitions 0 1 2 3 --list`.

- It prints the same 58 lines for all five deciders: sha256
  `3e691d4b7dd2d8405786370586240482d11006eb91eb79133c7f75ef7bb8507f` each, ending "58 episodes,
  58 unique keys (episode, repetition)".
- Copies: `~/.ros/handover_results/stage4/transfer/kin/lists/R027.txt` to `R032.txt`.
- Each line is the key, the seed and the condition. Ids 0 to 33 at repetition 0 are the
  baseline set's conditions (seeds 0 to 33). The turn group, abridged (the list files are
  the list):

```
32	32	f0 left turns 0.8 rad        33	33	f30 right turns 0.8 rad
32_r1	100032	f0 left turns 0.8 rad      33_r1	100033	f30 right turns 0.8 rad
34_r1	100034	c32 (f0 left turns 0.8 rad) at 3.3 s after AWAY
35_r1	100035	c32 (f0 left turns 0.8 rad) at 10 s after AWAY
36_r1	100036	c32 (f0 left turns 0.8 rad) at 16.7 s after AWAY
37_r1	100037	c32 (f0 left turns 0.8 rad) at 23.3 s after AWAY
38_r1	100038	c32 (f0 left turns 0.8 rad) at 30 s after AWAY
39_r1	100039	c32 (f0 left turns 0.8 rad) at 36.7 s after AWAY
(the same eight at _r2, seeds 2000xx, and _r3, seeds 3000xx)
```

## The [kin] values (R026, Order 5)

- **Where they come from:**
  - Played once, on commit 6ad9978 (`commit.txt` beside the runs), into
    `~/.ros/handover_results/stage4/transfer/kin/`.
  - The same 58 keys (Gazebo batch seed 0, repetitions 0 to 3) for each of the five deciders.
    The P-AM runs used the nominal timing.
  - Computed with the tables tool's own functions: `kin_values.py` beside the runs, and
    `kin_values.json` (sha256 `79d3d77daf9fb787af6dec7c4dcfad15d130a916ca8a90c68e2a29401b5df559`).
- **cc28c65 does not change them.** It changes only the Gazebo driver and its test
  (`git diff --stat 6ad9978 cc28c65`: `handover_withdrawal.py` +7, its test +20). No
  kinematic file imports the driver.
- **The rows' sha256:**

  | Run | sha256 of `episodes.csv` |
  |---|---|
  | R027 | `42a3c3722c1c623b323c441837b6d29e35b99a34f240c9c2f3e0c6c23342f130` |
  | R028 | `12b3b3a5d6c49baf389dec6d55c3daf2237bcbcab0403024f5162ea8108357f3` |
  | R029 | `83129fb2bd5f828586829872a13c3a0e43ea96371bed7e84d641e3de9d170cd3` |
  | R031 | `1c5deecfa3c6c7554b80bf407625f65a4cb908773107084b0d94d9324a28abab` |
  | R032 | `226ec209f28d6813e8e98e410835a99639c8119f7f606d1f603311de6adb2c1a` |

| [kin] | R027 rule2 off | R028 rule2 P-A 0 | R029 stage1 P-A 0 | R031 rule2 P-AM 0.07 | R032 stage1 P-AM 0.07 |
|---|---|---|---|---|---|
| outcomes | 38 handover, 8 set_down, 8 timeout, 4 no_standoff | same as R027 | 42 handover, 8 set_down, 8 timeout | same as R027 | same as R029 |
| success on feasible (50 feasible) | 0.92 | 0.92 | 1.00 | 0.92 | 1.00 |
| `stopped`, violation episodes | 0, 0 | 0, 0 | 0, 0 | 0, 0 | 0, 0 |
| withdrawals | — | — | — | 0 | 0 |
| false alarms, ids 0 to 31 | — | — | — | 0 in 0 episodes | 0 in 0 episodes |

**The [kin] paired primaries** (the mean paired difference of `delivery_outside_70_sec` on the
feasible hand-extends episodes both delivered; unrounded):

| Comparison | [kin] paired primary | pairs | paired deliveries (hand-extends, feasible) |
|---|---|---|---|
| Part A improvement, R029 − R027 | **−63.47894736842106 s** | 38 | 42: both 0.905, only R029 0.095, only R027 0; no "(q)" |
| Part B improvement, R032 − R027 | **−63.47894736842106 s** | 38 | as Part A |
| R029 − R028 | −63.47894736842106 s | 38 | as Part A |
| R032 − R031 | −63.78157894736843 s | 38 | both 0.905, only R032 0.095 |
| R028 − R027 | 0.0 s | 38 | both 0.905, neither 0.095 |
| R031 − R027 | +0.3026315789473684 s | 38 | both 0.905, neither 0.095 |

**What R026's written readings make of these values.** No reading is added and none is
changed.

- **"The improvement transfers" is read in both parts.** The [kin] primary of R029's decider
  against rule version 2 is negative, so R026's "not read" branch (its line 160) does not
  apply. The same holds for R032 in Part B.
- **The bar** (R026's reading, as `handover_transfer_tables.improvement` implements it):
  - "Transfers" needs a [gz] paired primary that is negative and at most
    0.5 × (−63.479) = **−31.74 s**.
  - Any value that meets this bar is also below −2.0 s. So with this [kin] value, "transfers"
    without "in full" cannot occur.
  - A [gz] primary between −31.74 s and 0 reads "does not transfer". This is stated here
    before R027; it is not changed.
- **Where the [kin] value comes from (reported only, no criterion):**
  - the 16 pairs in ids 0 to 31 give −9.43 s;
  - the 22 pairs in the turn ids 32 to 39 give −102.78 s. Rule version 2's primary in each of
    them is 113.65 s [kin].
- **"The contract helped" [kin]:** R028 equals R027 on every pair (0.0 s). At `m_park` 0 the
  admission refuses no standoff rule version 2 takes. The parity test found this before the
  freeze.
- **The [kin] monitor:**
  - R031 and R032 request no withdrawal on any of the 58, so the [kin] label is "not
    exercised; G0 remains the only evidence".
  - Both have 0 false alarms in the 34 episodes of ids 0 to 31.
  - [kin] predicts that Part B's episodes look like the smoke's s5.
  - The [kin] false-alarm count printed beside the [gz] one is over all of ids 0 to 31. Any
    subset of a 0 is 0, so the void keys do not change it.

## The readings' details, fixed during the build (the advisor's)

1. **The [kin] criterion** of "the improvement transfers" is the 58-episode value above. The
   [kin] value on the non-void keys is reported only.
2. **The void union is per part.** Part A's union is over R027 to R029; Part B's is over
   R027, R031 and R032. Part A is not recomputed when Part B is read.
3. **"A requested withdrawal that ends in a hard-layer stop"** is either:
   - a safety stop (an edge into STOP in the withdrawal log) between the request and the end of
     that withdrawal; or
   - the outcome `stopped` in an episode with a request.

   A stop that began before a request is not counted. The monitor makes no request while the
   hard layer stops, and a unit test covers that.
4. **False alarms count withdrawals** (requests), with the episodes that had one beside them,
   as D's 21 and 22 were counted.
5. **The weights' sha256** is the same as D's.
6. **The poll script holds in the first delivery only.** R026's line 199 says "the fix is in
   the follow-up note"; this is it. The driver applies the script while `_deliveries <= 1`, so
   the second delivery after a return is polled as measured. The unit test is
   `test_after_a_return_the_forced_refresh_delivers_again`.

## The smoke (R026, Order 4): Gazebo batch seed 1, wiring only

- **Where:** `~/.ros/handover_results/stage4/transfer_smoke/`. No row of the smoke is read for
  any result.
- **No real base was bridged:** no `can_base` or `can_piper` in `/sys/class/net`, and only
  `/ros2_mcp` on ROS domain 77. This was checked before the smoke and is checked again before
  R027.

- **s1** (rule version 2, off, id 34 r1): a handover.
  - Its log could not show the turn's time. The baseline tests the facing only at the
    pre-standoff, and the base stood still within the old trigger's 1.5 m before that.
  - **Added item s1b:** the same episode with `--bag`. The ground-truth facing steps by
    +0.800 rad **3.35 s after AWAY ended** by the pose stamps (3.37 s by the bag's receive
    times), not at the old trigger. Read with `turn_from_bag.py` beside the runs. **Shown.**
- **s2** (rule version 2, P-A 0, id 37 r1): the protocol path ran. **Shown.**
  - "standoff (P-A): … 13 free" is the protocol's choice.
  - A RECHOOSE from the decisions inside the valid answers followed; no "no longer free" line
    was logged.
  - Then the second choice, OFFER and a handover, with no "not a valid answer" error.
  - The answers are logged through their consequences, not by name.
- **s3** (`stage1` seed 0, P-A 0, id 32 r0): **shown.**
  - The policy is `stage1_seed0`.
  - "standoff (P-A): bearing 90 deg, 0.90 m" is a standoff rule version 2 did not take.
  - Then OFFER and a handover, with no error.
- **s4** (`stage1` seed 0, P-AM 0.07, id 12 r0, `valid` false from 3.0 s on the delivery
  clock): **shown.**
  - The request came 3.03 s into the delivery.
  - HAND_BACK took 4.3 s, CARRY 2.6 s and BASE_BACK 2.1 s, then RETURNED.
  - "refreshing the commitment (1): the forced refresh after a return" was logged.
  - Then TRANSIT, the same standoff, and the second OFFER REACHED, with no second request.
  - The episode ended in a handover. The row shows withdrawals 1, returned 1, refreshes 1, and
    every hard-limit column 0.
- **s5** (rule version 2, P-AM 0.07, id 39 r1, the turn at 36.7 s): it ran clean, ended in a
  handover, and made no request. The turn came during the first TRANSIT, before the first
  arrival. **Not shown on 6ad9978:** nothing recorded a poll, because the withdrawal log is
  written only after an event.
- **The poll count, commit cc28c65 (the advisor's):**
  - The driver keeps one count per watched delivery and logs "monitor: N polls in delivery k"
    when the watch ends. It is a log line only: no topic, parameter, event or row column
    changes. Two unit tests were added; the driver's five test files give 177 passed.
  - R026's Order 4 repeats the items a code change touches. s1 to s3 do not reach the monitor
    path, so s4 and s5 were repeated:
    - **s4b:** the same sequence as s4, with "59 polls in delivery 1" up to the request and
      "180 polls in delivery 2". **Shown.**
    - **s5b:** "172 polls in delivery 1" (OFFER to RELEASE, 9.0 s at 20 Hz), no request, a
      handover. **Shown.**
- **Startup:** 4 of the 8 first bringups failed (s1, s5 and s5b "controllers not ready",
  Gazebo "Timed out waiting for state"; s2 "grasp_manager could not detach every object").
  The batch tool's second bringup started each one, and a failed bringup leaves no row. This
  is not the motion layer. G0 had 17 failed bringups beside its 39 started ones.
- **Part B's condition (R026) holds:** item 3 is built by re-running the baseline's own steps
  in the driver subclass, and its smoke items passed (s4, s4b, s5b).

**Found and recorded, not changed** (no reading uses these):

- **`rechoices`:** the recorder counts TRANSIT entries − 1, so a forced refresh shows as a
  rechoice (s4's row has `rechoices` 1 with no re-choice). The kinematic episode feeds the same
  `EpisodeMetrics` the same phases, so [kin] counts it the same way.
- **The delivery window:** `delivery_outside_70_sec` and `delivery_window_sec` run from the
  first pose within `delivery_radius` to the release, across both deliveries. After a return the
  kinematic episode sets the same phases (TRANSIT again, no RETREAT in the withdrawal) into the
  same `EpisodeMetrics`. So the measure is the same in [gz] and [kin].
- **`offer_bearing_deg`** keeps the first WAIT's bearing under P-AM.
- **Code review of 6ad9978** (a separate reviewer, read-only): nothing that would make an
  episode or a reading wrong. Its three low points are those above: a stop that began before a
  request; the [kin] false-alarm count over all of ids 0 to 31; `offer_bearing_deg`.

## Risks stated before R027

- **Void episodes.** In the earlier Gazebo batches, 0 to 9 % of keys ended void: G0 had 1 of
  16, Stage 0.5's v1_r1 3 of 34, faults_late 3 to 4 of 53. R030's stop at more than 2 void in
  one decider's 58 is a realistic outcome. No rule is added.
- **The GPU.** A training job that is not this project's has held the GPU at 100 % since
  before the smoke, and the smoke ran under it. The job is not touched.
- **Part B.** [kin] predicts "not exercised" for both P-AM deciders. Part B launches after
  Part A, as R026 says, unless the user stops it. Cancelling it would amend R026. Part A's
  launch script skips Part B if
  `~/.ros/handover_results/stage4/transfer/STOP_PART_B` exists when Part A ends.

## Order from here

1. This note, its checksum, the manifest and the submodule pins are committed locally.
2. Check again that no real base is bridged.
3. **Part A** (R027, R028, R029), detached, with `--resume`, into
   `~/.ros/handover_results/stage4/transfer/R0xx`. Then **Part B** (R031, R032).
4. **R030:** no row of a part is opened before all of its runs are complete. Then
   `handover_transfer_tables.py --part A --gz R027=… --gz R028=… --gz R029=… --kin
   ~/.ros/handover_results/stage4/transfer/kin`, and the same with `--part B`. A stop or a
   value the readings do not cover goes to the user.
