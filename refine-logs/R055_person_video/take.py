"""One take of the R055 illustration video: bringup, the recording launch, teardown.

    python3 refine-logs/R055_person_video/take.py <take number>

One call is one take, also when the bringup does not come up. The condition is R054's
(refine-logs/R054_VIDEO_NOTE.md), the decider is rule 2, the body is the seated woman.
Simulation only: the episode runs in its own ROS domain, local-only, and its own Gazebo
partition (tools/run_handover_batch.py's episode_environment).
"""
import csv
import importlib.util
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
LAUNCH = REPO / "src/ranger_sim/launch/record_handover_person_video.launch.py"
OUT = Path.home() / ".ros" / "videos" / "handover_person_visitor"
ROWS = OUT / "rows.csv"
ENVIRONMENT_INDEX = 60  # R054's takes used 41 to 52
spec = importlib.util.spec_from_file_location(
    "batch", REPO / "src/ranger_sim/tools/run_handover_batch.py")
batch = importlib.util.module_from_spec(spec)
sys.modules["batch"] = batch
spec.loader.exec_module(batch)

CONDITION = ["facing_yaw:=0.0", "hand_side:=left", "hand_extends:=true",
             "reaction_delay:=[0.5, 1.0]", "facing_change:=0.8", "facing_change_at:=13",
             "seed:=2054", "scan_check:=enforce", "use_nav:=false", "rule_version:=2"]
DECIDER = ["mechanism:=off"]
BODY = ["person_model:=person_visitor_female"]
ROW_FIELDS = ("outcome", "failed_step", "rechoices", "safety_stops", "scan_stops",
              "scan_check", "policy", "mechanism")


def main(take: int) -> int:
    tag = f"rule2_take{take}"
    OUT.mkdir(parents=True, exist_ok=True)
    env = batch.episode_environment(ENVIRONMENT_INDEX + take)
    batch._check_clean(env)
    rows_before = len(list(csv.DictReader(ROWS.open()))) if ROWS.exists() else 0
    bringup_log = OUT / f"{tag}.bringup.txt"
    with bringup_log.open("w") as log:
        bringup = subprocess.Popen(batch.bringup_command(False), env=env, stdout=log,
                                   stderr=subprocess.STDOUT, start_new_session=True)
    try:
        problem = batch._bringup_ready(env, bringup, bringup_log)
        if problem is not None:
            print(f"{tag}: bringup unusable: {problem}", flush=True)
            return 3
        command = ["ros2", "launch", str(LAUNCH), *CONDITION, *DECIDER, *BODY,
                   f"episode_id:={take}", f"attempt:={take}", f"results_file:={ROWS}",
                   f"output_path:={OUT / (tag + '.mp4')}"]
        code = batch._run_launch(command, env, OUT / f"{tag}.episode.txt")
        print(f"{tag}: launch exit {code}", flush=True)
    finally:
        batch.stop_group(bringup)
        batch.clean_after(env)
    rows = list(csv.DictReader(ROWS.open())) if ROWS.exists() else []
    if len(rows) > rows_before:
        print(f"{tag}: row " + " ".join(f"{k}={rows[-1].get(k)}" for k in ROW_FIELDS),
              flush=True)
    else:
        print(f"{tag}: no row written", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main(int(sys.argv[1])))
