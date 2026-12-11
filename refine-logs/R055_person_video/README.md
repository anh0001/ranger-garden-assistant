# R055 files: the scan check and a body that looks like a person

Kept here so the numbers quoted in `docs/sim_handover_baseline.md` ("A body that looks like a
person") and in `R055_PERSON_VIDEO_NOTE.md` can be produced again. Nothing here is a result of
the handover study. Checksums: `../R055_PERSON_VIDEO_FILES.sha256`.

## Lidar readings (`*_scan.json`)

One `/scan` message each, saved by `src/ranger_sim/tools/person_look.py` on 2026-12-10 with the
robot standing still at its start pose in `small_house` and a body on the chair. Fields:
`frame_id`, `angle_min`, `angle_increment`, `range_min`, `range_max`, `ranges` (null for no
return).

| file | body | person |
|---|---|---|
| `person_proxy_facing0_rest`, `_facing0_extended`, `_turned_extended` | the study's stand-in | facing 0, hand at rest; facing 0, hand extended; turned 0.8 rad, hand extended |
| `person_visitor_female_…` (three) | Fuel `FemaleVisitorSit` wrapper | the same three |
| `person_visitor_male_facing0_extended`, `_turned_extended` | Fuel `MaleVisitorSit` wrapper | two of the three |

The two male readings were saved before the look tool's review fixes (commit `c780afa`: the
models are spawned before the tool starts, the scan is waited for up to 5 s). A third male look
failed at bringup and was not repeated, so there is no `person_visitor_male_facing0_rest`.

## Scripts

Scratch scripts, kept as they were run; the only change is that the two paths at the top are
now relative to this folder. They are not linted and have no tests.

- `classify_scan.py [turn yaw]`: gives each saved reading to the frozen classifier
  (`src/ranger_sim/scripts/handover_scan.py`) with the base at (0, 0, 0). Output of
  `python3 classify_scan.py 0.8` on 2026-12-11: `classify_scan.out.txt`. Person points: stand-in
  13 (turned), 7 (facing 0, extended), 5 (facing 0, rest); female 0, 0, 1; male 0, 0. The
  points classed stranger in every reading are 1.25 m or more from the person, the same for
  every body.
- `stranger_points.py`: every point of each visitor mesh's cut at 0.61, 0.62 and 0.63 m, for
  facings 0, 0.4 and 0.8 rad, as a one-ray scan from seven base poses of the R054 rule 2 take,
  with the range moved by -1, 0 and +1 cm. Output on 2026-12-11: `stranger_points.out.txt`: 0
  points classed stranger in all 18 lines (54 cases). Occlusion is ignored, so this is an upper bound on
  what a scan could return of the body, not a scan.
- `take.py <n>`: the runner of an R055 take (bringup, the recording launch, teardown).

Both classifying scripts need `source /opt/ros/humble/setup.bash` and the fetched meshes
(`src/ranger_sim/tools/fetch_person_assets.py`).

## What these do not show

The readings are from the start pose only. No reading was taken from a standoff, and no
episode had been played with these bodies when the files were saved.
