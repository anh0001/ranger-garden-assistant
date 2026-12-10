"""
Launch wiring of record_handover_video.launch.py (no simulator, nothing played).

Needs the install space sourced (FindPackageShare). Not registered in
CMakeLists.txt, which is in the frozen code manifest of R026: run it with
`python3 -m pytest src/ranger_sim/test/test_handover_video_launch.py`.
"""

import importlib.util
from pathlib import Path
from types import SimpleNamespace

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
import pytest

PKG = Path(__file__).resolve().parents[1]
RECORD_LAUNCH = "record_handover_video.launch.py"
MOVERS = {"whole_body_mpc.py", "handover_baseline.py", "handover_withdrawal.py"}
STUDY_RESULTS = Path.home() / ".ros" / "handover_results"


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _module():
    return _load("record_handover_video_launch", PKG / "launch" / RECORD_LAUNCH)


def _split(monkeypatch):
    """Return (the launch's own entities, the actions held behind the first-frame gate)."""
    module = _module()
    gated = []
    monkeypatch.setattr(module, "make_demo_gate",
                        lambda actions: gated.extend(actions) or (lambda event: None))
    return module.generate_launch_description().entities, gated


def _defaults(entities):
    return {
        e.name: perform_substitutions(LaunchContext(), e.default_value)
        for e in entities if isinstance(e, DeclareLaunchArgument)
    }


def _context(**configurations):
    context = LaunchContext()
    context.launch_configurations.update(configurations)
    return context


def _evaluated(node, context):
    from launch_ros.utilities import evaluate_parameters

    merged = {}
    for entry in evaluate_parameters(context, node._Node__parameters):
        if isinstance(entry, dict):
            merged.update(entry)
    return merged


def _executables(entities):
    return {e.node_executable for e in entities if isinstance(e, Node)}


def _spawned_names(entities, context):
    names = []
    for node in (e for e in entities if isinstance(e, Node) and e.node_executable == "create"):
        cmd = [perform_substitutions(context, list(arg)) for arg in node.cmd]
        names.append(cmd[cmd.index("-name") + 1])
    return sorted(names)


def _recorder_parameters(monkeypatch, **overrides):
    entities, _ = _split(monkeypatch)
    context = _context(**{**_defaults(entities), **overrides})
    recorder = next(e for e in entities
                    if isinstance(e, Node) and e.node_executable == "record_demo_video.py")
    return _evaluated(recorder, context)


def test_the_launch_takes_the_episode_arguments_and_the_recorders(monkeypatch):
    common = _load("handover_common", PKG / "launch" / "handover_common.py")
    episode = {a.name for a in common.handover_arguments()}

    defaults = _defaults(_split(monkeypatch)[0])

    assert set(defaults) == episode | {"output_path", "first_frame_timeout"}


def test_a_recording_runs_the_episode_by_default(monkeypatch):
    defaults = _defaults(_split(monkeypatch)[0])

    assert defaults["execute"] == "true"


def test_the_row_goes_to_the_video_folder_by_default(monkeypatch):
    defaults = _defaults(_split(monkeypatch)[0])

    results = Path(defaults["results_file"])

    assert results.parent == Path.home() / ".ros" / "videos"
    assert STUDY_RESULTS not in results.parents


@pytest.mark.parametrize("path", [
    "",
    str(STUDY_RESULTS / "episodes.csv"),
    str(STUDY_RESULTS / "stage4" / "transfer" / "R032" / "episodes.csv"),
    "~/.ros/handover_results/video.csv",
])
def test_a_row_in_the_studys_results_is_refused(path):
    with pytest.raises(ValueError, match="results_file"):
        _module().check_results_file(path)


def test_a_row_outside_the_studys_results_is_accepted(tmp_path):
    target = tmp_path / "video_rows.csv"

    assert _module().check_results_file(str(target)) == target


def test_ready_marker_is_the_recorders():
    recorder = _load("record_demo_video", PKG / "scripts" / "record_demo_video.py")

    assert _module().READY_MARKER == recorder.READY_MARKER


def test_the_gate_fires_once_on_the_ready_line():
    module = _module()
    gate = module.make_demo_gate(["episode"])
    ready = SimpleNamespace(text=f"[INFO] {module.READY_MARKER}: /x.mp4\n".encode())

    assert gate(SimpleNamespace(text=b"[INFO] waiting for the first frame")) is None
    assert gate(ready) == ["episode"]
    assert gate(ready) is None


def test_only_the_movers_wait_for_the_first_frame(monkeypatch):
    entities, gated = _split(monkeypatch)

    assert _executables(gated) == MOVERS
    assert not _executables(entities) & MOVERS


def test_the_person_the_safety_layer_and_both_recorders_start_at_once(monkeypatch):
    entities, _ = _split(monkeypatch)

    assert {"person_proxy.py", "handover_safety.py", "handover_recorder.py",
            "record_demo_video.py", "parameter_bridge"} <= _executables(entities)


def test_the_rig_and_the_person_are_spawned_and_no_reach_marker(monkeypatch):
    entities, _ = _split(monkeypatch)
    context = _context(**_defaults(entities))

    assert _spawned_names(entities, context) == ["person_hand", "person_proxy", "video_rig"]


def test_captions_follow_the_baselines_phases(monkeypatch):
    params = _recorder_parameters(monkeypatch)

    assert params["caption_node"] == "handover_baseline"
    assert params["grasp_object"] == "vitamin_bottle"


def test_the_title_names_a_rule_version_as_the_decider(monkeypatch):
    title = _recorder_parameters(monkeypatch, rule_version="2")["title"]

    assert "decider: rule 2" in title
    assert "illustration" in title


def test_the_title_names_a_policy_and_its_mechanism(monkeypatch):
    title = _recorder_parameters(
        monkeypatch, rule_version="2", mechanism="P-AM",
        policy_weights="/some/where/stage1_seed0.npz")["title"]

    assert "decider: stage1_seed0, P-AM" in title
    assert "illustration" in title


def test_the_recorder_gets_time_to_close_the_file(monkeypatch):
    entities, _ = _split(monkeypatch)
    recorder = next(e for e in entities
                    if isinstance(e, Node) and e.node_executable == "record_demo_video.py")

    timeout = perform_substitutions(LaunchContext(), list(recorder._ExecuteLocal__sigterm_timeout))

    assert float(timeout) == 30.0


def test_the_launch_ends_with_the_episode_or_the_recorder(monkeypatch):
    entities, gated = _split(monkeypatch)
    exits = [e.event_handler for e in entities if isinstance(e, RegisterEventHandler)
             and isinstance(e.event_handler, OnProcessExit)]

    ended_by = {h._OnActionEventBase__action_matcher.node_executable for h in exits
                if isinstance(h._OnActionEventBase__action_matcher, Node)}

    assert ended_by == {"handover_baseline.py", "handover_withdrawal.py",
                        "handover_safety.py", "record_demo_video.py"}


def test_the_title_takes_a_policy_path_with_a_quote_in_it(monkeypatch):
    title = _recorder_parameters(
        monkeypatch, rule_version="2", policy_weights="/home/o'brien/stage1_seed0.npz")["title"]

    assert title.endswith("decider: stage1_seed0")


def test_the_results_file_is_checked_before_anything_is_spawned(monkeypatch):
    from launch.actions import OpaqueFunction

    entities, _ = _split(monkeypatch)
    check = next(i for i, e in enumerate(entities) if isinstance(e, OpaqueFunction))
    first_spawn = next(i for i, e in enumerate(entities)
                       if isinstance(e, Node) and e.node_executable == "create")
    context = _context(**{**_defaults(entities),
                          "results_file": str(STUDY_RESULTS / "episodes.csv")})

    assert check < first_spawn
    with pytest.raises(ValueError, match="results_file"):
        entities[check].execute(context)
