"""
Launch wiring of record_handover_person_video.launch.py (no simulator, nothing played).

The launch is record_handover_video.launch.py's episode with two differences:
the body shown for the person and the video's title. These tests hold it to
that: everything else is compared with the other launch.

Needs the install space sourced (FindPackageShare). Not registered in
CMakeLists.txt, which is in the frozen code manifest of R026: run it with
`python3 -m pytest src/ranger_sim/test/test_handover_person_video_launch.py`.
"""

import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
import pytest

PKG = Path(__file__).resolve().parents[1]
PERSON_LAUNCH = "record_handover_person_video.launch.py"
STAND_IN_LAUNCH = "record_handover_video.launch.py"
MOVERS = {"whole_body_mpc.py", "handover_baseline.py", "handover_withdrawal.py"}
STUDY_RESULTS = Path.home() / ".ros" / "handover_results"
# scripts/record_demo_video.py draws the title once, at x 16 and this scale, on
# a 1280 px frame, and does not cut it.
TITLE_SCALE = 0.72
TITLE_MAX_PX = 1280 - 2 * 16
WRAPPER_SDF = """<?xml version="1.0"?>
<sdf version="1.8"><model name="person_proxy"><link name="link"><visual name="body">
<geometry><mesh><uri>{uri}</uri></mesh></geometry></visual></link></model></sdf>
"""


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _module():
    return _load("record_handover_person_video_launch", PKG / "launch" / PERSON_LAUNCH)


def _stand_in_module():
    return _load("record_handover_video_launch", PKG / "launch" / STAND_IN_LAUNCH)


def _split(monkeypatch, module, owner=None):
    """Return (the launch's own entities, the actions held behind the first-frame gate)."""
    gated = []
    monkeypatch.setattr(owner or module, "make_demo_gate",
                        lambda actions: gated.extend(actions) or (lambda event: None))
    return module.generate_launch_description().entities, gated


def _person(monkeypatch):
    module = _module()
    return _split(monkeypatch, module, owner=module.video)


def _stand_in(monkeypatch):
    return _split(monkeypatch, _stand_in_module())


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


def _spawns(entities, context):
    """`ros_gz_sim create` arguments of every spawned model, by model name."""
    spawns = {}
    for node in (e for e in entities if isinstance(e, Node) and e.node_executable == "create"):
        cmd = [perform_substitutions(context, list(arg)) for arg in node.cmd]
        spawns[cmd[cmd.index("-name") + 1]] = cmd[1:]
    return spawns


def _recorder(entities):
    return next(e for e in entities
                if isinstance(e, Node) and e.node_executable == "record_demo_video.py")


def _title(monkeypatch, **overrides):
    entities, _ = _person(monkeypatch)
    context = _context(**{**_defaults(entities), **overrides})
    return _evaluated(_recorder(entities), context)["title"]


def _text_width(text):
    recorder = _load("record_demo_video", PKG / "scripts" / "record_demo_video.py")
    return recorder.text_width(text, TITLE_SCALE)


def _walked(entities, **command_line):
    """The context after the arguments and checks ran in the launch's own order."""
    context = _context(**command_line)
    for entity in entities:
        if isinstance(entity, (DeclareLaunchArgument, OpaqueFunction)):
            entity.execute(context)
    return context


def test_the_launch_runs_in_its_own_order_with_only_the_take_s_arguments(monkeypatch, tmp_path):
    entities, gated = _person(monkeypatch)

    context = _walked(entities, rule_version="2", mechanism="off",
                      person_model="person_visitor_female",
                      results_file=str(tmp_path / "rows.csv"),
                      output_path=str(tmp_path / "take.mp4"))
    nodes = [e for e in [*entities, *gated] if isinstance(e, Node)]

    assert "person_visitor_female/model.sdf" in _spawns(entities, context)["person_proxy"][
        _spawns(entities, context)["person_proxy"].index("-file") + 1]
    assert _evaluated(_recorder(entities), context)["title"].endswith("decider: rule 2")
    for node in nodes:
        [perform_substitutions(context, list(arg)) for arg in node.cmd]
        _evaluated(node, context)


def test_every_check_comes_after_every_argument_and_before_any_spawn(monkeypatch):
    entities, _ = _person(monkeypatch)
    kinds = [type(e) for e in entities]
    last_argument = max(i for i, k in enumerate(kinds) if k is DeclareLaunchArgument)
    first_node = next(i for i, e in enumerate(entities) if isinstance(e, Node))
    checks = [i for i, k in enumerate(kinds) if k is OpaqueFunction]

    assert len(checks) == 3
    assert all(last_argument < i < first_node for i in checks)


def test_the_launch_takes_the_other_launchs_arguments_and_the_body(monkeypatch):
    person = _defaults(_person(monkeypatch)[0])
    stand_in = _defaults(_stand_in(monkeypatch)[0])

    assert set(person) == set(stand_in) | {"person_model"}
    assert {name: person[name] for name in stand_in} == stand_in


def test_the_body_is_the_seated_woman_by_default(monkeypatch):
    defaults = _defaults(_person(monkeypatch)[0])

    assert defaults["person_model"] == "person_visitor_female"


def test_the_same_nodes_run_and_the_same_ones_wait_for_the_first_frame(monkeypatch):
    person, person_gated = _person(monkeypatch)
    stand_in, stand_in_gated = _stand_in(monkeypatch)

    assert _executables(person_gated) == _executables(stand_in_gated) == MOVERS
    assert _executables(person) == _executables(stand_in)
    assert not _executables(person) & MOVERS


def test_with_the_stand_in_as_the_body_every_spawn_is_the_other_launchs(monkeypatch):
    person, _ = _person(monkeypatch)
    stand_in, _ = _stand_in(monkeypatch)
    context = _context(**{**_defaults(person), "person_model": "person_proxy"})

    assert _spawns(person, context) == _spawns(stand_in, context)


@pytest.mark.parametrize("body", ["person_visitor_female", "person_visitor_male"])
def test_only_the_file_of_the_body_differs_from_the_other_launch(monkeypatch, body):
    module = _module()
    person, _ = _split(monkeypatch, module, owner=module.video)
    stand_in, _ = _stand_in(monkeypatch)
    context = _context(**{**_defaults(person), "person_model": body})

    spawns, theirs = _spawns(person, context), _spawns(stand_in, context)
    shown = spawns["person_proxy"]
    file_at = shown.index("-file") + 1

    assert set(spawns) == set(theirs) == {"person_hand", "person_proxy", "video_rig"}
    assert spawns["person_hand"] == theirs["person_hand"]
    assert spawns["video_rig"] == theirs["video_rig"]
    assert shown[file_at] == str(module.look.person_model_file(body))
    assert shown[:file_at] == theirs["person_proxy"][:file_at]
    assert shown[file_at + 1:] == theirs["person_proxy"][file_at + 1:]


def test_the_recorder_differs_from_the_other_launchs_only_by_the_title(monkeypatch):
    person, _ = _person(monkeypatch)
    stand_in, _ = _stand_in(monkeypatch)
    context = _context(**_defaults(person))

    ours = _evaluated(_recorder(person), context)
    theirs = _evaluated(_recorder(stand_in), context)

    assert {k: v for k, v in ours.items() if k != "title"} == \
        {k: v for k, v in theirs.items() if k != "title"}
    assert ours["title"] != theirs["title"]


def test_the_title_says_what_the_video_is_and_names_the_decider(monkeypatch):
    title = _title(monkeypatch, rule_version="2")

    assert title.startswith("Simulation, illustration")
    assert "scripted person, no human response measured" in title
    assert title.endswith("decider: rule 2")


@pytest.mark.parametrize("word", ["friendly", "natural", "comfort", "safe"])
def test_the_title_claims_nothing_about_the_person(monkeypatch, word):
    assert word not in _title(monkeypatch, rule_version="2").lower()


@pytest.mark.parametrize("overrides", [
    {"rule_version": "2"},
    {"rule_version": "2", "mechanism": "P-AM",
     "policy_weights": "/some/where/stage1_seed0.npz"},
])
def test_the_title_fits_the_frame_in_one_line(monkeypatch, overrides):
    title = _title(monkeypatch, **overrides)

    assert _text_width(title) <= TITLE_MAX_PX


def test_the_title_names_a_policy_and_its_mechanism(monkeypatch):
    title = _title(monkeypatch, rule_version="2", mechanism="P-AM",
                   policy_weights="/some/where/stage1_seed0.npz")

    assert title.endswith("decider: stage1_seed0, P-AM")


def test_the_two_differences_are_set_on_a_private_copy_only():
    import sys

    before = set(sys.modules)
    module = _module()
    fresh = _stand_in_module()

    assert module.video.TITLE != fresh.TITLE
    assert module.video.common.person_spawns is module.person_spawns
    assert fresh.common.person_spawns.__module__ == "handover_common"
    assert fresh.TITLE.startswith("Ranger Mini 3.0 + PiPER")
    assert not {name for name in set(sys.modules) - before
                if "handover" in name or "person_look" in name}


def test_the_title_width_is_the_recorders(monkeypatch):
    title = _title(monkeypatch, rule_version="2")

    assert _module().title_width(title) == _text_width(title)


def test_a_title_wider_than_the_frame_is_refused_before_anything_is_spawned(monkeypatch):
    entities, _ = _person(monkeypatch)
    first_spawn = next(i for i, e in enumerate(entities)
                       if isinstance(e, Node) and e.node_executable == "create")
    checks = [e for e in entities[:first_spawn] if isinstance(e, OpaqueFunction)]
    context = _context(**{**_defaults(entities), "rule_version": "2",
                          "policy_weights": f"/some/where/{'W' * 38}.npz"})

    with pytest.raises(ValueError, match="title"):
        for check in checks:
            check.execute(context)


def test_the_titles_of_the_study_s_deciders_pass_the_check(monkeypatch):
    entities, _ = _person(monkeypatch)
    checks = [e for e in entities if isinstance(e, OpaqueFunction)]
    context = _context(**{**_defaults(entities), "rule_version": "2", "mechanism": "P-AM",
                          "policy_weights": "/some/where/stage1b_seed2.npz",
                          "results_file": "/tmp/rows.csv"})

    for check in checks:
        check.execute(context)


def test_every_node_gets_the_other_launchs_parameters(monkeypatch):
    def parameters(nodes, context):
        return {n.node_executable: _evaluated(n, context) for n in nodes
                if isinstance(n, Node) and n.node_executable not in
                ("create", "record_demo_video.py", "parameter_bridge")}

    person, person_gated = _person(monkeypatch)
    stand_in, stand_in_gated = _stand_in(monkeypatch)
    context = _context(**_defaults(person))

    ours = parameters([*person, *person_gated], context)
    theirs = parameters([*stand_in, *stand_in_gated], context)

    assert set(ours) == MOVERS | {"person_proxy.py", "handover_safety.py",
                                  "handover_recorder.py"}
    assert ours == theirs


def test_an_unknown_body_is_refused_before_anything_is_spawned(monkeypatch):
    entities, _ = _person(monkeypatch)
    first_spawn = next(i for i, e in enumerate(entities)
                       if isinstance(e, Node) and e.node_executable == "create")
    checks = [e for e in entities[:first_spawn] if isinstance(e, OpaqueFunction)]
    context = _context(**{**_defaults(entities), "person_model": "person_statue"})

    with pytest.raises(ValueError, match="person_model"):
        for check in checks:
            check.execute(context)


def test_a_row_in_the_studys_results_is_still_refused_before_anything_is_spawned(monkeypatch):
    entities, _ = _person(monkeypatch)
    first_spawn = next(i for i, e in enumerate(entities)
                       if isinstance(e, Node) and e.node_executable == "create")
    checks = [e for e in entities[:first_spawn] if isinstance(e, OpaqueFunction)]
    context = _context(**{**_defaults(entities),
                          "results_file": str(STUDY_RESULTS / "episodes.csv")})

    with pytest.raises(ValueError, match="results_file"):
        for check in checks:
            check.execute(context)


def test_a_body_whose_mesh_was_not_fetched_is_refused(monkeypatch, tmp_path):
    module = _module()
    wrapper = tmp_path / "person_visitor_female" / "model.sdf"
    wrapper.parent.mkdir()
    wrapper.write_text(WRAPPER_SDF.format(uri="model://FemaleVisitorSit/meshes/F.obj"))
    monkeypatch.setattr(module.look, "_models_dir", lambda: tmp_path)

    with pytest.raises(FileNotFoundError, match="fetch_person_assets.py"):
        module.check_person_model("person_visitor_female")


def test_a_body_whose_mesh_is_there_is_accepted(monkeypatch, tmp_path):
    module = _module()
    wrapper = tmp_path / "person_visitor_female" / "model.sdf"
    wrapper.parent.mkdir()
    wrapper.write_text(WRAPPER_SDF.format(uri="model://FemaleVisitorSit/meshes/F.obj"))
    mesh = tmp_path / "third_party" / "FemaleVisitorSit" / "meshes" / "F.obj"
    mesh.parent.mkdir(parents=True)
    mesh.write_text("v 0 0 0\n")
    monkeypatch.setattr(module.look, "_models_dir", lambda: tmp_path)

    assert module.check_person_model("person_visitor_female") == wrapper


def test_a_body_with_an_empty_uri_names_no_fetched_mesh(tmp_path):
    wrapper = tmp_path / "model.sdf"
    wrapper.write_text(WRAPPER_SDF.format(uri=""))

    assert _module().fetched_meshes(wrapper) == []


def test_the_stand_in_needs_no_fetched_mesh():
    module = _module()

    assert module.fetched_meshes(module.look.person_model_file("person_proxy")) == []


def test_the_launch_ends_as_the_other_launch_does(monkeypatch):
    def ended_by(entities):
        exits = [e.event_handler for e in entities if isinstance(e, RegisterEventHandler)
                 and isinstance(e.event_handler, OnProcessExit)]
        return {h._OnActionEventBase__action_matcher.node_executable for h in exits
                if isinstance(h._OnActionEventBase__action_matcher, Node)}

    person, _ = _person(monkeypatch)
    stand_in, _ = _stand_in(monkeypatch)

    assert ended_by(person) == ended_by(stand_in) == {
        "handover_baseline.py", "handover_withdrawal.py",
        "handover_safety.py", "record_demo_video.py"}
