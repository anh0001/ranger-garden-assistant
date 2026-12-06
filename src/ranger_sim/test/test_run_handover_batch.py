"""Tests for tools/run_handover_batch.py (offline: nothing is launched)."""

import csv
import importlib.util
import json
import math
from pathlib import Path
import subprocess
import sys

import pytest

PKG = Path(__file__).resolve().parents[1]
TOOL = PKG / "tools" / "run_handover_batch.py"
_spec = importlib.util.spec_from_file_location("run_handover_batch", TOOL)
batch = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(batch)

LISTING = """\
\x1b[92mpiper_arm_controller[joint_trajectory_controller/JointTrajectoryController] active\x1b[0m
piper_gripper_controller[position_controllers/GripperActionController] active
piper_arm_stream_controller[forward_command_controller/ForwardCommandController] inactive
joint_state_broadcaster[joint_state_broadcaster/JointStateBroadcaster] active
"""


def test_the_baseline_set_has_34_distinct_seeded_episodes():
    episodes = batch.baseline_episodes(0)

    assert len(episodes) == 34
    assert [e["episode_id"] for e in episodes] == list(range(34))
    assert len({e["seed"] for e in episodes}) == 34
    combos = {(round(math.degrees(e["facing_yaw"])), e["hand_side"], e["hand_extends"],
               tuple(e["reaction_delay"])) for e in episodes[:32]}
    assert len(combos) == 32
    assert [e["facing_change"] for e in episodes[32:]] == [0.8, 0.8]
    assert all(e["faults"] == [0.0] * 12 for e in episodes)


def test_the_batch_seed_changes_every_episode_seed():
    assert {e["seed"] for e in batch.baseline_episodes(0)}.isdisjoint(
        {e["seed"] for e in batch.baseline_episodes(1)})


def test_the_fault_set_triggers_at_1_2_m_and_keeps_the_ground_truth():
    episodes = batch.fault_episodes(0)
    labels = [e["label"] for e in episodes]

    assert len(episodes) == 27
    assert all(e["faults"][11] == 1.2 for e in episodes)
    assert all(math.degrees(e["facing_yaw"]) == 0.0 and e["hand_side"] == "left"
               and e["hand_extends"] for e in episodes)
    assert sum(label.startswith("dropout") for label in labels) == 3
    assert sum(label.startswith("stale") for label in labels) == 2
    assert sum(label.startswith("jump") for label in labels) == 4
    assert sum(label.startswith("bias") for label in labels) == 18


def test_a_bias_points_away_from_the_robot_and_a_jump_both_ways():
    episodes = {e["label"]: e["faults"] for e in batch.fault_episodes(0)}
    toward = (math.cos(math.radians(-60.0)), math.sin(math.radians(-60.0)))

    bias = episodes["bias 0.2 m away #0"]
    assert (bias[0], bias[1]) == pytest.approx((-0.2 * toward[0], -0.2 * toward[1]))
    jump = episodes["jump 1 m toward"]
    assert (jump[9], jump[10]) == pytest.approx(toward)
    assert jump[8] == batch.FAULT_START_SEC


def test_launch_arguments_are_literal_ros_values():
    episode = batch.baseline_episodes(0)[3]  # facing 0, left, no hand, delay [2, 4]

    args = batch.launch_arguments(episode, Path("/tmp/r/episodes.csv"), use_nav=False)

    assert args[:2] == ["execute:=true", "use_nav:=false"]
    assert f"seed:={episode['seed']}" in args
    assert "hand_extends:=false" in args
    assert "reaction_delay:=[2, 4]" in args
    assert "faults:=[" + ", ".join(["0"] * 12) + "]" in args
    assert args[-1] == "results_file:=/tmp/r/episodes.csv"


def test_the_bringup_has_the_gate_and_nav_as_asked():
    assert batch.bringup_command(True)[-3:] == [
        "headless:=true", "handover_gate:=true", "launch_nav:=true"]


# As printed by `ros2 control list_controllers` in the sim (Humble, colours on).
COLUMNS_LISTING = (
    "\x1b[92mjoint_state_broadcaster      \x1b[0m joint_state_broadcaster/JointStateBroadcaster"
    "          \x1b[92mactive  \x1b[0m\n"
    "\x1b[92mpiper_arm_controller         \x1b[0m joint_trajectory_controller/"
    "JointTrajectoryController  \x1b[92mactive  \x1b[0m\n"
    "\x1b[96mpiper_arm_stream_controller  \x1b[0m forward_command_controller/"
    "ForwardCommandController    \x1b[96minactive\x1b[0m\n"
    "\x1b[92mpiper_gripper_controller     \x1b[0m position_controllers/GripperActionController"
    "           \x1b[92mactive  \x1b[0m\n"
)


def test_controllers_ready_reads_the_humble_columns():
    assert batch.controllers_ready(COLUMNS_LISTING)
    assert not batch.controllers_ready(COLUMNS_LISTING.replace("inactive", "active  "))


def test_strip_ansi_and_controllers_ready():
    assert "\x1b" not in batch.strip_ansi(LISTING)
    assert batch.controllers_ready(LISTING)
    assert not batch.controllers_ready(LISTING.replace("] inactive", "] active"))
    assert not batch.controllers_ready(LISTING.replace(
        "GripperActionController] active", "GripperActionController] inactive"))
    assert not batch.controllers_ready("")


def test_each_episode_has_its_own_domain_and_partition():
    env = batch.episode_environment(7, base={"PATH": "/bin"})

    assert env["ROS_DOMAIN_ID"] == "57" and env["ROS_LOCALHOST_ONLY"] == "1"
    assert env["IGN_PARTITION"] == env["GZ_PARTITION"] == "handover_batch_7"
    assert env["PATH"] == "/bin"
    # Stage 0.5: the domain wraps (the 53 late-fault episodes would pass domain 101).
    assert batch.episode_environment(52, base={})["ROS_DOMAIN_ID"] == "52"
    assert batch.episode_environment(57, base={})["ROS_DOMAIN_ID"] == "57"
    assert batch.episode_environment(60, base={})["ROS_DOMAIN_ID"] == "60"
    assert batch.episode_environment(100, base={})["ROS_DOMAIN_ID"] == "50"
    with pytest.raises(ValueError):
        batch.episode_environment(-1, base={})


def test_a_bringup_failure_is_recorded_as_a_row(tmp_path):
    episode = batch.fault_episodes(0)[0]
    path = tmp_path / "episodes.csv"

    batch.failed_row(episode, path, "bringup_failed")

    (row,) = list(csv.DictReader(path.open()))
    assert row["outcome"] == "bringup_failed" and row["success"] == "0"
    assert row["faults"].split()[3:5] == ["0.5", "0.5"]


def test_the_dry_run_prints_34_command_pairs():
    result = subprocess.run([sys.executable, str(TOOL), "--set", "baseline", "--dry-run"],
                            capture_output=True, text=True, check=True)

    lines = result.stdout.splitlines()
    assert sum(line.startswith("ros2 launch ranger_sim sim_bringup") for line in lines) == 34
    assert sum(line.startswith("ros2 launch ranger_sim handover_baseline")
               for line in lines) == 34


def test_the_dry_run_can_select_episodes(capsys):
    assert batch.main(["--set", "faults", "--dry-run", "--only", "2", "5"]) == 0

    out = capsys.readouterr().out
    assert out.count("handover_baseline.launch.py") == 2
    assert "# 2: dropout to the end" in out


def test_the_runner_refuses_to_start_beside_a_running_gazebo(monkeypatch, tmp_path):
    monkeypatch.setattr(batch, "gazebo_running", lambda: True)

    with pytest.raises(RuntimeError, match="ign gazebo"):
        batch.run_episode(0, batch.baseline_episodes(0)[0], tmp_path, use_nav=False)


def test_stop_group_escalates_by_group_id(monkeypatch):
    sent = []

    class Process:
        pid = 4242

        def poll(self):
            return None

        def wait(self, timeout):
            if len(sent) < 3:
                raise subprocess.TimeoutExpired("x", timeout)

    monkeypatch.setattr(batch.os, "getpgid", lambda pid: 99)
    monkeypatch.setattr(batch.os, "killpg", lambda group, sig: sent.append((group, sig)))
    monkeypatch.setattr(batch, "session_pids", lambda session: [])

    batch.stop_group(Process())

    assert sent == [(99, batch.signal.SIGINT), (99, batch.signal.SIGTERM),
                    (99, batch.signal.SIGKILL)]


def test_stop_group_also_stops_what_is_left_in_the_session(monkeypatch):
    killed, left = [], [[7001, 7002], [7002], []]

    class Process:
        pid = 4242

        def poll(self):
            return 0  # the launch itself is gone

    monkeypatch.setattr(batch, "session_pids", lambda session: left.pop(0))
    monkeypatch.setattr(batch.os, "kill", lambda pid, sig: killed.append((pid, sig)))
    monkeypatch.setattr(batch.time, "sleep", lambda sec: None)

    batch.stop_group(Process())

    assert killed == [(7001, batch.signal.SIGINT), (7002, batch.signal.SIGINT),
                      (7002, batch.signal.SIGKILL)]


def test_session_pids_reads_ps(monkeypatch):
    listing = "  1 1\n 4242 4242\n 4300 4242\n 4301 4242\n 5000 17\n"
    monkeypatch.setattr(batch.subprocess, "run", lambda *a, **k: type(
        "R", (), {"stdout": listing})())

    assert batch.session_pids(4242) == [4300, 4301]


def test_an_episode_runs_in_its_own_session_and_is_stopped_on_a_timeout(monkeypatch, tmp_path):
    started, stopped = [], []

    class Bringup:
        pid = 1

    class Episode:
        pid = 2

        def wait(self, timeout):
            raise subprocess.TimeoutExpired("ros2 launch", timeout)

    def popen(cmd, **kwargs):
        started.append(kwargs.get("start_new_session"))
        return Bringup() if "sim_bringup.launch.py" in cmd else Episode()

    monkeypatch.setattr(batch, "gazebo_running", lambda: False)
    monkeypatch.setattr(batch, "ros_nodes", lambda env: [])
    monkeypatch.setattr(batch.subprocess, "Popen", popen)
    monkeypatch.setattr(batch, "_wait_controllers", lambda env, process, timeout: True)
    monkeypatch.setattr(batch, "_wait_grasp_manager", lambda log, process, timeout: None)
    monkeypatch.setattr(batch, "stop_group", lambda process: stopped.append(process.pid))
    monkeypatch.setattr(batch, "clean_after", lambda env: None)

    result = batch.run_episode(0, batch.baseline_episodes(0)[0], tmp_path, use_nav=False)

    assert result == "episode_failed"
    assert started == [True, True]
    assert stopped == [2, 1]  # the episode's nodes first, then the sim


def test_the_runner_exits_non_zero_when_an_episode_failed(monkeypatch, tmp_path):
    monkeypatch.setattr(batch, "run_episode", lambda index, e, out, use_nav, problems=None,
                        bag=False: (batch.failed_row(e, out / "episodes.csv", "failed")
                                    or "episode_failed"))

    assert batch.main(["--set", "faults", "--only", "0", "--out", str(tmp_path)]) == 1


@pytest.mark.parametrize("log, problem", [
    ("[grasp_manager]: grasp manager ready: 3 objects", None),
    ("[grasp_manager]: no 'detached' confirmation within 20.0 s for ['supplement_bottle']: "
     "they may stay welded to the gripper\n[grasp_manager]: grasp manager ready", "detach"),
    ("[move_group]: starting", ""),
])
def test_a_bringup_with_an_object_left_on_the_gripper_is_unusable(log, problem):
    result = batch.bringup_problem(log)

    if problem is None or problem == "":
        assert result == problem
    else:
        assert problem in result


def test_a_welded_bringup_is_retried_then_recorded(monkeypatch, tmp_path):
    starts = []

    class Bringup:
        pid = 1

    def popen(cmd, **kwargs):
        starts.append(cmd)
        return Bringup()

    monkeypatch.setattr(batch, "gazebo_running", lambda: False)
    monkeypatch.setattr(batch, "ros_nodes", lambda env: [])
    monkeypatch.setattr(batch.subprocess, "Popen", popen)
    monkeypatch.setattr(batch, "_wait_controllers", lambda env, process, timeout: True)
    monkeypatch.setattr(batch, "_wait_grasp_manager",
                        lambda log, process, timeout: "could not detach")
    monkeypatch.setattr(batch, "stop_group", lambda process: None)
    monkeypatch.setattr(batch, "clean_after", lambda env: None)

    result = batch.run_episode(0, batch.baseline_episodes(0)[0], tmp_path, use_nav=False)

    assert result == "bringup_failed"
    assert len(starts) == 2  # retried once, the episode itself never started
    assert (tmp_path / "sim_0.attempt1.log").exists()


# ---- Stage 0.5: repetitions, late faults, retry, resume, summary ---------------------------


def test_repetition_0_has_stage_0s_seeds_and_the_others_differ():
    stage_0 = [e["seed"] for e in batch.baseline_episodes(0)]

    assert [e["seed"] for e in batch.baseline_episodes(0, repetition=0)] == stage_0
    first = [e["seed"] for e in batch.baseline_episodes(0, repetition=1)]
    second = [e["seed"] for e in batch.baseline_episodes(0, repetition=2)]
    assert len(set(stage_0) | set(first) | set(second)) == 3 * 34
    assert batch.episode_seed(0, 5, repetition=2) == 200005
    assert all(e["repetition"] == 1 and e["attempt"] == 0
               for e in batch.baseline_episodes(0, repetition=1))


def test_both_rule_versions_get_the_same_seeds():
    one = batch.select_episodes("baseline", 0, [1], rule_version=1, scan_check="enforce")
    two = batch.select_episodes("baseline", 0, [1], rule_version=2, scan_check="enforce")

    assert [e["seed"] for e in one] == [e["seed"] for e in two]
    assert {e["rule_version"] for e in two} == {2}


def _direction(faults, kind):
    x, y = (faults[9], faults[10]) if kind == "jump" else (faults[0], faults[1])
    return x, y


def test_the_late_fault_set_has_53_episodes_in_four_directions():
    episodes = batch.late_fault_episodes(0)
    late = [e for e in episodes if e["fault_phase"]]
    early = [e for e in episodes if not e["fault_phase"]]

    assert len(episodes) == 53 and len(late) == 48 and len(early) == 5
    assert [e["episode_id"] for e in episodes] == list(range(53))
    assert all(e["fault_phase"] == "APPROACH" for e in late)
    assert all(e["faults"][11] == 1.2 for e in early)
    assert all(e["hand_side"] == "right" and e["hand_extends"]
               and math.degrees(e["facing_yaw"]) == 0.0 for e in episodes)
    u = (math.cos(math.radians(-60.0)), math.sin(math.radians(-60.0)))
    by_label = {e["label"]: e["faults"] for e in late}
    expected = {"toward": u, "away": (-u[0], -u[1]), "left": (-u[1], u[0]),
                "right": (u[1], -u[0])}
    for kind in ("jump", "bias"):
        for word, (dx, dy) in expected.items():
            for size in (0.1, 0.2, 0.3):
                for repeat in (0, 1):
                    faults = by_label[f"late {kind} {size:g} m {word} #{repeat}"]
                    assert _direction(faults, kind) == pytest.approx((size * dx, size * dy),
                                                                     abs=1e-6)
                    if kind == "jump":
                        assert faults[8] == 0.0  # a step at the phase edge


def test_the_late_fault_dry_run_prints_53_pairs(capsys):
    assert batch.main(["--set", "faults_late", "--dry-run"]) == 0

    out = capsys.readouterr().out
    assert out.count("handover_baseline.launch.py") == 53
    assert out.count("fault_phase:=APPROACH") == 48


def test_a_version_and_repetition_dry_run_prints_34_pairs(capsys):
    assert batch.main(["--set", "baseline", "--rule-version", "2", "--repetitions", "1",
                       "--dry-run"]) == 0

    out = capsys.readouterr().out
    assert out.count("handover_baseline.launch.py") == 34
    assert out.count("rule_version:=2") == 34 and out.count("repetition:=1") == 34


def test_the_stage_0_5_launch_arguments():
    episode = {**batch.late_fault_episodes(0)[10], "rule_version": 2, "scan_check": "observe",
               "attempt": 1}

    args = batch.launch_arguments(episode, Path("/tmp/r/episodes.csv"), use_nav=False)

    for wanted in ("rule_version:=2", "scan_check:=observe", "fault_phase:=APPROACH",
                   "repetition:=0", "attempt:=1"):
        assert wanted in args
    plain = batch.launch_arguments(batch.baseline_episodes(0)[0], Path("/tmp/r.csv"), False)
    assert not any(a.startswith("fault_phase:=") for a in plain)
    assert plain[-1] == "results_file:=/tmp/r.csv"


@pytest.mark.parametrize("outcome, duration, failure", [
    ("failed", "", True), ("stopped", "", True), ("aborted", "", True),
    ("bringup_failed", "", True), ("failed", "12.5", False), ("timeout", "60.0", False),
    ("no_standoff", "", False), ("handover", "90.0", False),
])
def test_a_prefix_failure_is_a_failure_before_transit(outcome, duration, failure):
    assert batch.prefix_failure({"outcome": outcome, "duration_sec": duration}) is failure


def _row(episode, outcome, duration="", attempt=0, failed_step=""):
    return {"episode_id": str(episode["episode_id"]), "repetition": str(episode["repetition"]),
            "seed": str(episode["seed"]), "fault_phase": episode.get("fault_phase", ""),
            "rule_version": str(episode.get("rule_version", 1)), "attempt": str(attempt),
            "outcome": outcome, "duration_sec": duration, "failed_step": failed_step}


def test_next_attempt_after_rows():
    episode = batch.baseline_episodes(0)[3]

    assert batch.next_attempt([], episode) == 0
    assert batch.next_attempt([_row(episode, "timeout", "60")], episode) is None
    assert batch.next_attempt([_row(episode, "failed")], episode) == 1
    both = [_row(episode, "failed"), _row(episode, "failed", attempt=1)]
    assert batch.next_attempt(both, episode) is None
    other = batch.baseline_episodes(0, repetition=1)[3]
    assert batch.next_attempt([_row(other, "timeout", "60")], episode) == 0


def _write(episode, path, outcome, duration=""):
    """Append the row the recorder would write for `episode`, with `duration`."""
    row = {**batch.episode_row(episode, outcome), "duration_sec": duration}
    batch.load_recorder().write_row(path, row)


def _fake_runs(monkeypatch, outcomes):
    """run_episode writes the next row of `outcomes` (outcome, duration); returns the calls."""
    calls = []

    def run(index, episode, out, use_nav, problems=None, bag=False):
        outcome, duration = outcomes.pop(0)
        calls.append((episode["seed"], episode["attempt"]))
        _write(episode, out / "episodes.csv", outcome, duration)
        return "ok"

    monkeypatch.setattr(batch, "run_episode", run)
    return calls


def _rows(path):
    return list(csv.DictReader((path / "episodes.csv").open()))


def test_a_prefix_failure_is_run_once_more_and_both_rows_stay(monkeypatch, tmp_path):
    calls = _fake_runs(monkeypatch, [("failed", ""), ("handover", "95.0")])

    assert batch.main(["--set", "baseline", "--only", "4", "--out", str(tmp_path)]) == 0

    seed = batch.baseline_episodes(0)[4]["seed"]
    assert calls == [(seed, 0), (seed, 1)]
    assert [(r["attempt"], r["outcome"]) for r in _rows(tmp_path)] == [
        ("0", "failed"), ("1", "handover")]


def test_a_failure_after_transit_is_not_retried(monkeypatch, tmp_path):
    calls = _fake_runs(monkeypatch, [("timeout", "70.0")])

    batch.main(["--set", "baseline", "--only", "4", "--out", str(tmp_path)])

    assert len(calls) == 1


def test_a_missing_row_counts_as_aborted_and_is_retried(monkeypatch, tmp_path):
    calls = []

    def run(index, episode, out, use_nav, problems=None, bag=False):
        calls.append(episode["attempt"])
        return "ok"  # the launch exits 0 and writes nothing

    monkeypatch.setattr(batch, "run_episode", run)

    batch.main(["--set", "baseline", "--only", "4", "--out", str(tmp_path)])

    assert calls == [0, 1]
    assert [r["outcome"] for r in _rows(tmp_path)] == ["aborted", "aborted"]


def test_resume_skips_finished_episodes_and_retries_a_lone_prefix_failure(monkeypatch, tmp_path):
    episodes = batch.baseline_episodes(0)
    results = tmp_path / "episodes.csv"
    _write(episodes[0], results, "timeout", "60.0")
    _write(episodes[1], results, "failed")
    _write(episodes[2], results, "failed")
    _write({**episodes[2], "attempt": 1}, results, "stopped")
    calls = _fake_runs(monkeypatch, [("set_down", "80.0"), ("handover", "90.0")])

    batch.main(["--set", "baseline", "--only", "0", "1", "2", "3", "--resume",
                "--out", str(tmp_path)])

    assert calls == [(episodes[1]["seed"], 1), (episodes[3]["seed"], 0)]


def test_the_summary_counts_flakes_and_retries():
    episode = batch.baseline_episodes(0)[0]
    rows = [_row(episode, "failed", failed_step="attach object"),
            _row(episode, "handover", "90", attempt=1),
            _row(batch.baseline_episodes(0)[1], "failed", failed_step="slow base"),
            _row(batch.baseline_episodes(0)[1], "bringup_failed", attempt=1)]

    text = "\n".join(batch.summary(rows, ["controllers not ready", "controllers not ready",
                                          "grasp_manager not ready"]))

    assert "2 episodes, 4 rows" in text
    assert "controllers not ready: 2" in text and "grasp_manager not ready: 1" in text
    assert "attach object: 1" in text and "slow base: 1" in text and "bringup_failed: 1" in text
    assert "retries that then delivered: 1" in text


def test_ros_nodes_reads_the_listing(monkeypatch):
    monkeypatch.setattr(batch.subprocess, "run", lambda *a, **k: type(
        "R", (), {"stdout": "/person_proxy\n/_ros2cli_123\n\n"})())

    assert batch.ros_nodes({}) == ["/person_proxy"]


def test_a_domain_with_nodes_refuses_the_start(monkeypatch, tmp_path):
    monkeypatch.setattr(batch, "gazebo_running", lambda: False)
    monkeypatch.setattr(batch, "ros_nodes", lambda env: ["/handover_safety"])

    with pytest.raises(RuntimeError, match="handover_safety"):
        batch.run_episode(0, batch.baseline_episodes(0)[0], tmp_path, use_nav=False)


def test_a_retry_logs_to_its_own_files():
    episode = {**batch.baseline_episodes(0, repetition=2)[3], "attempt": 1}

    assert batch.log_tag(episode) == "3_r2_a1"
    assert batch.log_tag(batch.baseline_episodes(0)[3]) == "3"


def test_a_stop_the_fault_caused_is_not_a_prefix_failure():
    # Stage 0.5, Task 1: a dropout to the end fired during AWAY and stopped the base for
    # good; that is the fault's outcome, not a flake of the pick, and is not re-run.
    stopped = {"outcome": "stopped", "duration_sec": "", "fault_stop_latency_sec": "0.348"}

    assert batch.prefix_failure(stopped) is False
    assert batch.prefix_failure({**stopped, "fault_stop_latency_sec": ""}) is True


def test_a_results_file_with_another_header_refuses_the_batch(monkeypatch, tmp_path):
    (tmp_path / "episodes.csv").write_text("episode_id,seed,outcome\n")
    monkeypatch.setattr(batch, "run_episode", lambda *args: pytest.fail("ran an episode"))

    with pytest.raises(SystemExit, match="header"):
        batch.main(["--set", "baseline", "--only", "0", "--out", str(tmp_path)])


def test_resume_matches_the_seed_and_the_fault_phase_too():
    episode = batch.late_fault_episodes(0)[5]
    other_seed = {**_row(episode, "timeout", "60"), "seed": "999", "fault_phase": "APPROACH"}
    other_phase = {**_row(episode, "timeout", "60"), "seed": str(episode["seed"]),
                   "fault_phase": ""}
    same = {**_row(episode, "timeout", "60"), "seed": str(episode["seed"]),
            "fault_phase": "APPROACH"}

    assert batch.next_attempt([other_seed, other_phase], episode) == 0
    assert batch.next_attempt([same], episode) is None


def test_after_each_bringup_the_daemon_stops_and_zombie_shared_memory_goes(monkeypatch, tmp_path):
    # Stage 0.5: `ros2 control list_controllers` leaves a daemon in every domain, and a
    # SIGKILLed sim leaves Fast DDS segments; domain 53 lost all discovery that way.
    ran = []
    monkeypatch.setattr(batch.subprocess, "run", lambda command, **kwargs: ran.append(
        (command, kwargs.get("env", {}).get("ROS_DOMAIN_ID"))))

    batch.clean_after(batch.episode_environment(3, base={}))

    # The fastdds launcher is a shell script without a shebang: run through sh.
    assert ran == [(["ros2", "daemon", "stop"], "53"),
                   (["sh", batch.FASTDDS, "shm", "clean"], "53")]


def test_a_failing_cleanup_is_reported_not_raised(monkeypatch, capsys):
    def broken(command, **kwargs):
        raise OSError("no such command")

    monkeypatch.setattr(batch.subprocess, "run", broken)

    batch.clean_after({})

    assert capsys.readouterr().out.count("cleanup") == 2


def test_run_episode_cleans_after_every_bringup(monkeypatch, tmp_path):
    cleaned = []

    class Bringup:
        pid = 1

    monkeypatch.setattr(batch, "gazebo_running", lambda: False)
    monkeypatch.setattr(batch, "ros_nodes", lambda env: [])
    monkeypatch.setattr(batch.subprocess, "Popen", lambda cmd, **kwargs: Bringup())
    monkeypatch.setattr(batch, "_wait_controllers", lambda env, process, timeout: False)
    monkeypatch.setattr(batch, "stop_group", lambda process: None)
    monkeypatch.setattr(batch, "clean_after", lambda env: cleaned.append(env["ROS_DOMAIN_ID"]))

    batch.run_episode(3, batch.baseline_episodes(0)[3], tmp_path, use_nav=False)

    assert cleaned == ["53", "53"]  # both bringup attempts


def test_resume_reads_a_missing_fault_phase_as_none():
    episode = {**batch.baseline_episodes(0)[2], "fault_phase": None}

    assert batch.next_attempt([_row(batch.baseline_episodes(0)[2], "timeout", "60")],
                              episode) is None


# ---- Stage 2: the occupied cue and a policy file -----------------------------------------


def _weights(tmp_path, name="stage1_seed4.npz"):
    path = tmp_path / name
    path.write_bytes(b"not read by the runner")
    return path


def test_the_agreeing_flag_is_the_hand_not_extending():
    episodes = batch.select_episodes("baseline", 0, [0], 2, "enforce", occupied="agree")

    assert len(episodes) == 34
    assert all(e["occupied"] == (not e["hand_extends"]) for e in episodes)
    assert sum(e["occupied"] for e in episodes) == 16


@pytest.mark.parametrize("flag, value", [("false", False), ("true", True)])
def test_a_constant_flag_goes_to_every_episode(flag, value):
    episodes = batch.select_episodes("baseline", 0, [0], 2, "enforce", occupied=flag)

    assert {e["occupied"] for e in episodes} == {value}


def test_the_default_selection_has_no_cue_and_no_policy():
    (episode,) = batch.select_episodes("baseline", 0, [0], 1, "enforce", only=[3])

    assert episode["occupied"] is False and episode["policy_weights"] == ""


def test_the_baseline_episodes_are_unchanged():
    # The simulator's set A and the gate read baseline_episodes(): it must not move.
    assert batch.baseline_episodes(0)[0] == {
        "episode_id": 0, "seed": 0, "facing_yaw": 0.0, "hand_side": "left",
        "hand_extends": True, "reaction_delay": [0.5, 1.0], "facing_change": 0.0,
        "faults": [0.0] * 12, "fault_phase": "", "rule_version": 1, "scan_check": "enforce",
        "repetition": 0, "attempt": 0, "label": "f0 left hand d0.5-1"}


def test_launch_arguments_pass_the_cue_and_only_a_given_policy(tmp_path):
    (plain,) = batch.select_episodes("baseline", 0, [0], 2, "enforce", only=[3])
    (policy,) = batch.select_episodes("baseline", 0, [0], 2, "enforce", only=[3],
                                      occupied="agree", policy_weights=str(_weights(tmp_path)))

    args = batch.launch_arguments(plain, Path("/tmp/r.csv"), use_nav=False)
    assert args[args.index("scan_check:=enforce") + 1:][:3] == [
        "repetition:=0", "attempt:=0", "occupied:=false"]
    assert not any(a.startswith("policy_weights:=") for a in args)
    with_policy = batch.launch_arguments(policy, Path("/tmp/r.csv"), use_nav=False)
    assert "occupied:=true" in with_policy
    assert f"policy_weights:={tmp_path / 'stage1_seed4.npz'}" in with_policy
    assert with_policy[-1] == "results_file:=/tmp/r.csv"


def test_an_episode_without_the_new_keys_passes_no_cue():
    args = batch.launch_arguments(batch.baseline_episodes(0)[3], Path("/tmp/r.csv"), False)

    assert "occupied:=false" in args


def test_the_policy_label_is_the_recorders(tmp_path):
    assert batch.policy_label(str(_weights(tmp_path))) == "stage1_seed4"
    assert batch.policy_label("") == ""


@pytest.mark.parametrize("name, version, message", [
    ("missing", 2, "no such file"), ("policy.npz", 2, "stem"), ("rule2x.npz", 2, "stem"),
    ("stage1_seed4.npz", 1, "rule version 2")])
def test_check_policy_refuses_bad_weights(tmp_path, name, version, message):
    path = tmp_path / name if name == "missing" else _weights(tmp_path, name)

    with pytest.raises(ValueError, match=message):
        batch.check_policy(str(path), version)


def test_check_policy_accepts_a_named_copy(tmp_path):
    batch.check_policy(str(_weights(tmp_path)), 2)


def test_bad_weights_stop_main_before_any_episode(monkeypatch, tmp_path):
    monkeypatch.setattr(batch, "run_episode", lambda *args, **kwargs: pytest.fail("ran"))

    with pytest.raises(SystemExit, match="stem"):
        batch.main(["--set", "baseline", "--rule-version", "2", "--only", "0",
                    "--policy-weights", str(_weights(tmp_path, "policy.npz")),
                    "--out", str(tmp_path / "out")])


def test_a_relative_policy_path_is_made_absolute(monkeypatch, tmp_path, capsys):
    _weights(tmp_path)
    monkeypatch.chdir(tmp_path)

    assert batch.main(["--set", "baseline", "--rule-version", "2", "--only", "0",
                       "--policy-weights", "stage1_seed4.npz", "--dry-run"]) == 0

    assert f"policy_weights:={tmp_path / 'stage1_seed4.npz'}" in capsys.readouterr().out


def test_a_runner_row_carries_the_decider(tmp_path):
    (episode,) = batch.select_episodes("baseline", 0, [0], 2, "enforce", only=[14],
                                       occupied="agree", policy_weights=str(_weights(tmp_path)))

    row = batch.episode_row(episode, "bringup_failed")

    assert row["policy"] == "stage1_seed4" and row["occupied"] == 1


def test_a_runner_row_and_the_recorders_row_share_one_key(tmp_path):
    spec = importlib.util.spec_from_file_location(
        "analyze_handover_results", PKG / "tools" / "analyze_handover_results.py")
    analyze = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(analyze)
    recorder = batch.load_recorder()
    (episode,) = batch.select_episodes("baseline", 0, [0], 2, "enforce", only=[14],
                                       occupied="agree", policy_weights=str(_weights(tmp_path)))
    info = recorder.EpisodeInfo(
        episode_id=14, seed=episode["seed"], facing_deg=30.0, hand_side="right",
        hand_extends=False, reaction_delay=(0.5, 1.0), rule_version=2, occupied=True,
        policy="stage1_seed4")
    out = tmp_path / "out"
    recorder.write_row(out / "episodes.csv", batch.episode_row(episode, "bringup_failed"))
    recorder.write_row(out / "episodes.csv",
                       {**recorder.EpisodeMetrics(recorder.core.default_config()).row(info),
                        "outcome": "handover"})

    first, second = analyze.load_rows([out])

    assert analyze._episode_key(first) == analyze._episode_key(second)


def test_resume_tells_deciders_and_flags_apart(tmp_path):
    (episode,) = batch.select_episodes("baseline", 0, [0], 2, "enforce", only=[14],
                                       occupied="agree", policy_weights=str(_weights(tmp_path)))
    row = {**_row(episode, "timeout", "60"), "occupied": "1", "policy": "stage1_seed4"}
    other_policy = {**row, "policy": "stage1b_seed1"}
    other_flag = {**row, "occupied": "0"}

    assert batch.next_attempt([row], episode) is None
    assert batch.next_attempt([other_policy], episode) == 0
    assert batch.next_attempt([other_flag], episode) == 0


def test_a_row_without_the_stage_1_columns_matches_a_default_episode():
    episode = batch.select_episodes("baseline", 0, [0], 1, "enforce", only=[2])[0]
    old = {k: v for k, v in _row(batch.baseline_episodes(0)[2], "timeout", "60").items()
           if k not in ("occupied", "policy")}

    assert batch.next_attempt([old], episode) is None


def test_the_dry_run_with_the_cue_and_a_policy_prints_34_pairs(tmp_path, capsys):
    assert batch.main(["--set", "baseline", "--rule-version", "2", "--occupied", "agree",
                       "--policy-weights", str(_weights(tmp_path)), "--dry-run"]) == 0

    out = capsys.readouterr().out
    assert out.count("handover_baseline.launch.py") == 34
    assert out.count("occupied:=true") == 16 and out.count("policy_weights:=") == 34


# ---- Stage 2: a bag per episode ----------------------------------------------------------


def test_the_bag_command_records_exactly_the_bag_topics(tmp_path):
    command = batch.bag_command(tmp_path, "12_a1")

    assert command[:5] == ["ros2", "bag", "record", "-o", str(tmp_path / "bag_12_a1")]
    assert command[5:] == list(batch.BAG_TOPICS)
    assert "/scan" not in batch.BAG_TOPICS and "/joint_states" not in batch.BAG_TOPICS
    assert len(set(batch.BAG_TOPICS)) == len(batch.BAG_TOPICS) == 15


def _fake_episode_processes(monkeypatch, ready=True):
    """Popen, the waits and the stops faked; returns the ordered events."""
    events = []

    class Process:
        def __init__(self, name, env):
            self.name, self.env = name, env
            self.pid = len(events) + 100

        def wait(self, timeout):
            return 0

    def popen(cmd, **kwargs):
        name = ("bringup" if "sim_bringup.launch.py" in cmd else
                "bag" if cmd[:3] == ["ros2", "bag", "record"] else "episode")
        events.append(("start", name, kwargs.get("start_new_session"),
                       kwargs["env"]["ROS_DOMAIN_ID"], kwargs["env"]["ROS_LOCALHOST_ONLY"]))
        return Process(name, kwargs["env"])

    monkeypatch.setattr(batch, "gazebo_running", lambda: False)
    monkeypatch.setattr(batch, "ros_nodes", lambda env: [])
    monkeypatch.setattr(batch.subprocess, "Popen", popen)
    monkeypatch.setattr(batch, "_wait_controllers", lambda env, process, timeout: ready)
    monkeypatch.setattr(batch, "_wait_grasp_manager", lambda log, process, timeout: None)
    monkeypatch.setattr(batch, "stop_group", lambda process: events.append(("stop", process.name)))
    monkeypatch.setattr(batch, "clean_after", lambda env: events.append(("clean",)))
    monkeypatch.setattr(batch, "_wait_bag_ready", lambda log, recorder, timeout: None)
    return events


def test_the_bag_recorder_runs_inside_the_bringup_around_the_episode(monkeypatch, tmp_path):
    events = _fake_episode_processes(monkeypatch)

    assert batch.run_episode(3, batch.baseline_episodes(0)[3], tmp_path, False, bag=True) == "ok"

    assert events == [("start", "bringup", True, "53", "1"), ("start", "bag", True, "53", "1"),
                      ("start", "episode", True, "53", "1"), ("stop", "episode"),
                      ("stop", "bag"), ("stop", "bringup"), ("clean",)]
    assert (tmp_path / "bag_3.log").exists()


def test_without_bag_no_recorder_starts(monkeypatch, tmp_path):
    events = _fake_episode_processes(monkeypatch)

    batch.run_episode(3, batch.baseline_episodes(0)[3], tmp_path, use_nav=False)

    assert [e[1] for e in events if e[0] == "start"] == ["bringup", "episode"]


def test_a_bringup_that_is_not_ready_starts_no_recorder(monkeypatch, tmp_path):
    events = _fake_episode_processes(monkeypatch, ready=False)

    assert batch.run_episode(3, batch.baseline_episodes(0)[3], tmp_path, False,
                             bag=True) == "bringup_failed"

    assert [e[1] for e in events if e[0] == "start"] == ["bringup", "bringup"]


def test_a_retry_records_into_its_own_bag(monkeypatch, tmp_path):
    started = []
    _fake_episode_processes(monkeypatch)
    popen = batch.subprocess.Popen
    monkeypatch.setattr(batch.subprocess, "Popen", lambda cmd, **kwargs: (
        started.append(cmd), popen(cmd, **kwargs))[1])

    batch.run_episode(12, {**batch.baseline_episodes(0)[12], "attempt": 1}, tmp_path, False,
                      bag=True)

    (bag,) = [cmd for cmd in started if cmd[:3] == ["ros2", "bag", "record"]]
    assert bag[4] == str(tmp_path / "bag_12_a1")


def test_an_existing_bag_directory_is_renamed_not_overwritten(monkeypatch, tmp_path):
    _fake_episode_processes(monkeypatch)
    (tmp_path / "bag_12").mkdir()
    (tmp_path / "bag_12" / "old.db3").write_text("old")
    (tmp_path / "bag_12.previous0").mkdir()

    batch.run_episode(12, batch.baseline_episodes(0)[12], tmp_path, False, bag=True)

    assert (tmp_path / "bag_12.previous1" / "old.db3").read_text() == "old"
    assert not (tmp_path / "bag_12").exists()  # rosbag2 creates it (faked here)


def test_main_passes_bag_to_every_episode(monkeypatch, tmp_path):
    seen = []

    def run(index, episode, out, use_nav, problems=None, bag=False):
        seen.append(bag)
        _write(episode, out / "episodes.csv", "handover", "90.0")
        return "ok"

    monkeypatch.setattr(batch, "run_episode", run)

    batch.main(["--set", "baseline", "--only", "0", "1", "--bag", "--out", str(tmp_path)])
    batch.main(["--set", "baseline", "--only", "2", "--out", str(tmp_path)])

    assert seen == [True, True, False]


def test_the_bag_recorder_is_ready_once_it_subscribed_to_odom(tmp_path):
    log = tmp_path / "bag_3.log"
    log.write_text("[rosbag2_recorder]: Subscribed to topic '/odom'\n")

    class Running:
        returncode = None

        def poll(self):
            return None

    class Exited:
        returncode = 1

        def poll(self):
            return 1

    assert batch._wait_bag_ready(log, Running(), 1.0) is None
    log.write_text("[rosbag2_recorder]: Listening for topics...\n")
    assert batch._wait_bag_ready(log, Exited(), 1.0) == "exited with 1"
    assert "within 0.3 s" in batch._wait_bag_ready(log, Running(), 0.3)


def test_a_recorder_that_is_not_ready_is_reported_and_the_episode_still_runs(
        monkeypatch, tmp_path, capsys):
    events = _fake_episode_processes(monkeypatch)
    monkeypatch.setattr(batch, "_wait_bag_ready",
                        lambda log, recorder, timeout: "exited with 1")

    assert batch.run_episode(3, batch.baseline_episodes(0)[3], tmp_path, False, bag=True) == "ok"

    assert "bag recorder: exited with 1" in capsys.readouterr().out
    assert ("start", "episode", True, "53", "1") in events


def test_a_linked_weights_file_keeps_the_name_it_was_given(monkeypatch, tmp_path, capsys):
    target = _weights(tmp_path, "policy.npz")
    (tmp_path / "stage1_seed4.npz").symlink_to(target)

    assert batch.main(["--set", "baseline", "--rule-version", "2", "--only", "0", "--dry-run",
                       "--policy-weights", str(tmp_path / "stage1_seed4.npz")]) == 0

    assert f"policy_weights:={tmp_path / 'stage1_seed4.npz'}" in capsys.readouterr().out


# ---- Stage 4: the baseline under the monitor ----------------------------------------------

SCRIPT = '[{"field": "valid", "value": false, "clock": "delivery", "from": 1.0, "to": null}]'


def test_an_episode_without_the_monitor_names_no_stage_4_argument():
    contract = batch.contract_settings("off", 0.0, "")
    (episode, *_) = batch.select_episodes("baseline", 0, [0], 2, "enforce", contract=contract)

    args = batch.launch_arguments(episode, Path("/tmp/r/episodes.csv"), use_nav=False)

    assert episode["mechanism"] == "off"
    assert not [a for a in args if a.startswith(("mechanism", "m_park", "mpc_", "poll_"))]
    assert args == batch.launch_arguments(batch.select_episodes(
        "baseline", 0, [0], 2, "enforce")[0], Path("/tmp/r/episodes.csv"), use_nav=False)


def test_a_monitored_episode_names_its_stage_4_arguments():
    contract = batch.contract_settings("P-M", 0.03, SCRIPT)
    (episode, *_) = batch.select_episodes("baseline", 0, [0], 2, "enforce", contract=contract)

    args = batch.launch_arguments(episode, Path("/tmp/r/episodes.csv"), use_nav=False)

    assert "mechanism:=P-M" in args and "m_park:=0.03" in args
    assert not [a for a in args if a.startswith("mpc_integration")]
    assert f"poll_script:={SCRIPT}" in args and args[-1] == "results_file:=/tmp/r/episodes.csv"


def test_a_monitored_episode_without_a_script_passes_none():
    contract = batch.contract_settings("P-M", 0.0, "")
    (episode, *_) = batch.select_episodes("baseline", 0, [0], 2, "enforce", contract=contract)

    args = batch.launch_arguments(episode, Path("/tmp/r/episodes.csv"), use_nav=False)

    assert "m_park:=0" in args and not [a for a in args if a.startswith("poll_script")]


@pytest.mark.parametrize("settings", [
    ("off", 0.03, ""),
    ("off", 0.0, SCRIPT),
    ("P-M", -0.01, ""),
    ("P-M", 0.0, "[{")])
def test_a_stage_4_setting_that_cannot_be_run_is_refused(settings):
    with pytest.raises(ValueError):
        batch.contract_settings(*settings)


def test_a_failed_row_carries_the_mechanism_and_the_margin():
    contract = batch.contract_settings("P-M", 0.03, "")
    (episode, *_) = batch.select_episodes("baseline", 0, [0], 2, "enforce", contract=contract)

    row = batch.episode_row(episode, "bringup_failed")
    plain = batch.episode_row(batch.baseline_episodes(0)[0], "bringup_failed")

    assert (row["mechanism"], row["m_park"]) == ("P-M", 0.03)
    assert (plain["mechanism"], plain["m_park"]) == ("off", 0.0)


def test_the_dry_run_prints_the_monitored_command(capsys):
    assert batch.main(["--dry-run", "--only", "0", "--rule-version", "2", "--mechanism", "P-M",
                       "--poll-script", SCRIPT]) == 0

    out = capsys.readouterr().out
    assert "mechanism:=P-M" in out and f"poll_script:={SCRIPT}" in out


def test_a_margin_without_the_monitor_ends_the_run_before_any_episode():
    with pytest.raises(SystemExit):
        batch.main(["--dry-run", "--m-park", "0.03"])


# ---- Stage 4: the set of the gate G0 ------------------------------------------------------


def _g0():
    return batch.g0_episodes(0)


def test_g0_is_twelve_scripted_withdrawals_and_four_interruption_checks():
    episodes = _g0()
    baseline = {e["episode_id"]: e for e in batch.baseline_episodes(0)}

    assert [e["episode_id"] for e in episodes] == list(range(16))
    assert [e["condition"] for e in episodes] == [32] * 3 + [33] * 3 + [20] * 3 + [24] * 3 \
        + [0] * 4
    assert 12 not in {e["condition"] for e in episodes}  # spent on the dry episode
    for episode in episodes:
        source = baseline[episode["condition"]]
        for key in ("seed", "facing_yaw", "hand_side", "hand_extends", "reaction_delay",
                    "facing_change", "faults"):
            assert episode[key] == source[key]
        assert source["hand_extends"]  # an offer, not a set-down


def test_g0b_is_g0_on_conditions_that_reach_an_offer():
    first, second = _g0(), batch.g0b_episodes(0)
    baseline = {e["episode_id"]: e for e in batch.baseline_episodes(0)}

    assert [e["condition"] for e in second] == [32] * 3 + [8] * 3 + [20] * 3 + [29] * 3 \
        + [0] * 4
    assert not {12, 33} & {e["condition"] for e in second}  # the dry one; never an offer
    # The same scripts in the same places: only the conditions differ.
    assert [e["poll_script"] for e in second] == [e["poll_script"] for e in first]
    assert [e["episode_id"] for e in second] == list(range(16))
    for episode in second:
        source = baseline[episode["condition"]]
        assert source["hand_extends"]
        for key in ("seed", "facing_yaw", "hand_side", "hand_extends", "reaction_delay",
                    "facing_change", "faults"):
            assert episode[key] == source[key]
    assert batch.g0_episodes(0) == first  # the first gate's set is as it was


def test_g0b_needs_the_monitor_as_g0_does():
    with pytest.raises(SystemExit):
        batch.main(["--dry-run", "--set", "g0b", "--rule-version", "2"])


def test_g0_requests_early_in_the_middle_and_late_and_holds_valid_until_then():
    early, middle, late = (json.loads(e["poll_script"]) for e in _g0()[3:6])  # condition 33
    hold = {"field": "valid", "value": True, "clock": "delivery", "from": 0.0, "to": None}

    assert early == [hold, {"field": "valid", "value": False, "clock": "delivery",
                            "from": 1.0, "to": None}]
    assert middle == [hold, {"field": "valid", "value": False, "clock": "delivery",
                             "from": 3.0, "to": None}]
    assert late == [hold, {"field": "valid", "value": False, "clock": "reached",
                           "from": 0.3, "to": None}]


def test_two_of_g0s_withdrawals_start_from_a_governor_pause():
    paused = [e for e in _g0() if any(o["field"] == "pause"
                                      for o in json.loads(e["poll_script"]))]

    assert [(e["episode_id"], e["condition"]) for e in paused] == [(1, 32), (7, 20)]
    for episode in paused:
        pause = next(o for o in json.loads(episode["poll_script"]) if o["field"] == "pause")
        assert pause == {"field": "pause", "value": True, "clock": "delivery", "from": 2.0,
                         "to": None}
        assert "from a pause" in episode["label"]


def test_g0s_interruption_checks_cancel_on_the_clock_of_their_leg():
    checks = [json.loads(e["poll_script"]) for e in _g0()[12:]]

    assert [(s[2]["clock"], s[2]["from"], s[2]["to"]) for s in checks] == [
        ("HAND_BACK", 1.0, 3.0), ("BASE_BACK", 1.0, 3.0), ("CARRY", 0.5, 4.5),
        ("BASE_BACK", 1.0, 5.0)]
    for script in checks:
        assert script[1] == {"field": "valid", "value": False, "clock": "delivery",
                             "from": 3.0, "to": None}
        assert [o["field"] for o in script[2:]] == ["pre_free", "recoverable"]
        assert script[2]["value"] is False and script[3]["value"] is False
        assert (script[3]["clock"], script[3]["from"], script[3]["to"]) == (
            script[2]["clock"], script[2]["from"], script[2]["to"])
        # The hold ends before ABORT_WAIT would give up (5 s).
        assert script[2]["to"] - script[2]["from"] < 5.0


def test_every_g0_script_is_one_the_driver_accepts():
    spec = importlib.util.spec_from_file_location(
        "handover_withdrawal", PKG / "scripts" / "handover_withdrawal.py")
    driver = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(driver)

    for episode in _g0():
        assert driver.parse_script(episode["poll_script"])


def test_a_g0_episode_keeps_its_own_script_through_the_runs_settings():
    contract = batch.contract_settings("P-M", 0.0, "")
    episodes = batch.select_episodes("g0", 0, [0], 2, "enforce", contract=contract)

    assert [e["poll_script"] for e in episodes] == [e["poll_script"] for e in _g0()]
    args = batch.launch_arguments(episodes[2], Path("/tmp/r/episodes.csv"), use_nav=False)
    assert f"poll_script:={episodes[2]['poll_script']}" in args and "mechanism:=P-M" in args


@pytest.mark.parametrize("extra", [[], ["--mechanism", "P-M", "--poll-script", SCRIPT]])
def test_g0_needs_the_monitor_and_no_script_of_the_runs(extra):
    with pytest.raises(SystemExit):
        batch.main(["--dry-run", "--set", "g0", "--rule-version", "2", *extra])


@pytest.mark.parametrize("mechanism", ["P-AM", "P0"])
def test_g0_needs_the_monitor_of_g0_itself(mechanism):
    with pytest.raises(SystemExit):
        batch.main(["--dry-run", "--set", "g0", "--rule-version", "2", "--mechanism", mechanism])


# ---- Stage 4, M7: the transfer set (refine-logs/R026_PRESTATED.md) ------------------------

TRANSFER_REPETITIONS = [0, 1, 2, 3]
TURN_BASE_KEYS = ("facing_yaw", "hand_side", "hand_extends", "reaction_delay", "facing_change")


def _transfer(contract=None):
    return batch.select_episodes("transfer", 0, TRANSFER_REPETITIONS, 2, "enforce",
                                 contract=contract)


def _args(episode):
    return batch.launch_arguments(episode, Path("/tmp/r/episodes.csv"), use_nav=False)


def test_the_transfer_set_is_58_unique_keys_over_repetitions_0_to_3():
    keys = [(e["episode_id"], e["repetition"]) for e in _transfer()]

    assert len(keys) == 58 and len(set(keys)) == 58
    assert [k for k in keys if k[1] == 0] == [(i, 0) for i in range(34)]
    for repetition in (1, 2, 3):
        assert [i for i, r in keys if r == repetition] == list(range(32, 40))


def test_group_s_is_the_baseline_set_on_the_old_trigger():
    group_s = batch.transfer_episodes(0, 0)

    assert group_s == batch.baseline_episodes(0, 0)
    assert all("facing_change_at" not in e for e in group_s)


def test_group_t_turns_condition_32s_person_at_the_six_times_after_away():
    baseline = batch.baseline_episodes(0, 2)
    episodes = batch.transfer_episodes(0, 2)
    turns = episodes[2:]

    assert episodes[:2] == [baseline[32], baseline[33]]
    assert [e["episode_id"] for e in turns] == list(range(34, 40))
    assert [e["facing_change_at"] for e in turns] == [3.3, 10.0, 16.7, 23.3, 30.0, 36.7]
    # Condition 32: facing 0 deg, the left hand, the hand extends, 0.5-1.0 s, +0.8 rad.
    assert ([baseline[32][k] for k in TURN_BASE_KEYS]
            == [0.0, "left", True, [0.5, 1.0], pytest.approx(0.8)])
    for episode in turns:
        assert [episode[k] for k in TURN_BASE_KEYS] == [baseline[32][k] for k in TURN_BASE_KEYS]
        assert episode["seed"] == episode["episode_id"] + 2 * 100000
        assert episode["repetition"] == 2


@pytest.mark.parametrize("repetition", [4, 7])
def test_the_transfer_set_has_no_repetition_above_3(repetition):
    with pytest.raises(ValueError):
        batch.transfer_episodes(0, repetition)


def test_the_turn_time_goes_to_the_launch_only_when_set():
    episodes = {(e["episode_id"], e["repetition"]): e for e in _transfer()}
    plain = batch.select_episodes("baseline", 0, [0], 2, "enforce")

    assert "facing_change_at:=36.7" in _args(episodes[(39, 3)])
    assert "facing_change_at:=3.3" in _args(episodes[(34, 1)])
    assert not [a for a in _args(episodes[(32, 1)]) if a.startswith("facing_change_at")]
    assert [_args(episodes[(i, 0)]) for i in range(34)] == [_args(e) for e in plain]


def test_a_failed_row_carries_the_turn_offset():
    episodes = {(e["episode_id"], e["repetition"]): e for e in _transfer()}

    assert batch.episode_row(episodes[(34, 1)], "bringup_failed")["turn_offset_sec"] == 3.3
    assert batch.episode_row(episodes[(32, 0)], "bringup_failed")["turn_offset_sec"] == ""


def test_the_mechanisms_are_the_drivers():
    spec = importlib.util.spec_from_file_location(
        "handover_withdrawal", PKG / "scripts" / "handover_withdrawal.py")
    driver = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(driver)

    assert tuple(batch.MECHANISMS) == tuple(driver.MECHANISMS)


@pytest.mark.parametrize("mechanism", ["P0", "P-A", "P-M", "P-AM"])
def test_every_mechanism_runs_the_driver_with_its_margin(mechanism):
    contract = batch.contract_settings(mechanism, 0.07, "")
    (episode, *_) = _transfer(contract)

    assert f"mechanism:={mechanism}" in _args(episode) and "m_park:=0.07" in _args(episode)


@pytest.mark.parametrize("mechanism", ["P0", "P-A"])
def test_a_poll_script_needs_a_mechanism_with_the_monitor(mechanism):
    with pytest.raises(ValueError):
        batch.contract_settings(mechanism, 0.0, SCRIPT)


def test_a_poll_script_reaches_a_p_am_episode():
    contract = batch.contract_settings("P-AM", 0.07, SCRIPT)
    (episode,) = batch.select_episodes("transfer", 1, [0], 2, "enforce", only=[12],
                                       contract=contract)

    assert f"poll_script:={SCRIPT}" in _args(episode) and "mechanism:=P-AM" in _args(episode)
    assert episode["seed"] == 1012


@pytest.mark.parametrize("repetitions", [["0"], ["0", "1", "2"], ["1", "2", "3"]])
def test_a_transfer_run_short_of_its_repetitions_is_refused(repetitions):
    # A detached part launched with 34 episodes would look complete.
    with pytest.raises(SystemExit, match="repetitions 0 1 2 3"):
        batch.main(["--dry-run", "--set", "transfer", "--rule-version", "2",
                    "--repetitions", *repetitions])


def test_a_transfer_run_of_chosen_episodes_may_name_its_repetitions(capsys):
    assert batch.main(["--dry-run", "--set", "transfer", "--rule-version", "2", "--seed", "1",
                       "--only", "34", "--repetitions", "1"]) == 0

    assert "facing_change_at:=3.3" in capsys.readouterr().out


def test_the_list_prints_each_of_the_58_keys_once(capsys):
    assert batch.main(["--set", "transfer", "--rule-version", "2", "--repetitions", "0", "1",
                       "2", "3", "--list"]) == 0

    lines = capsys.readouterr().out.splitlines()
    keys = [line.split("\t")[0] for line in lines if not line.startswith("#")]
    assert len(keys) == 58 and len(set(keys)) == 58
    assert "34_r1" in keys and "39_r3" in keys and "33" in keys
    assert lines[-1] == "# 58 episodes, 58 unique keys (episode, repetition)"
