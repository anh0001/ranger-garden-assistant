"""
The look-test of a person model: tools/person_look.py and launch/person_look.launch.py.

No simulator and nothing played. Needs the install space sourced
(get_package_share_directory). Not registered in CMakeLists.txt, which is in
the frozen code manifest of R026: run it with
`python3 -m pytest src/ranger_sim/test/test_person_look.py`.
"""

import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
import numpy as np
import pytest

PKG = Path(__file__).resolve().parents[1]
RIG = PKG / "models" / "person_look_rig.sdf"
PERSON_XY = (0.504, -0.858)
MOVERS = {"whole_body_mpc.py", "handover_baseline.py", "handover_withdrawal.py",
          "handover_safety.py", "person_proxy.py", "pick_place_demo.py"}


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


look = _load("person_look", PKG / "tools" / "person_look.py")
launch_file = _load("person_look_launch", PKG / "launch" / "person_look.launch.py")


def _context(**overrides):
    context = LaunchContext()
    for entity in launch_file.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            context.launch_configurations[entity.name] = perform_substitutions(
                context, entity.default_value)
    context.launch_configurations.update(overrides)
    return context


# ---- tools/person_look.py ------------------------------------------------------------


def test_hand_world_puts_the_left_hand_ahead_and_to_the_left_of_the_person():
    hand = look.hand_world(PERSON_XY, 0.0, (0.40, 0.20, 0.80), "left")

    # HAND_EXTENDED carries a world height (scripts/handover_person.py), used as it is.
    assert hand == pytest.approx((0.904, -0.658, 0.80))


def test_hand_world_mirrors_the_right_hand():
    hand = look.hand_world(PERSON_XY, 0.0, (0.40, 0.20, 0.80), "right")

    assert hand[1] == pytest.approx(-1.058)


def test_hand_world_turns_with_the_person():
    hand = look.hand_world((0.0, 0.0), math.pi / 2, (0.40, 0.20, 0.80), "left")

    assert hand[:2] == pytest.approx((-0.20, 0.40))


def test_hand_world_rejects_an_unknown_side():
    with pytest.raises(ValueError, match="hand_side"):
        look.hand_world(PERSON_XY, 0.0, (0.40, 0.20, 0.80), "both")


def test_look_steps_show_rest_then_the_extended_hand_then_the_turn():
    steps = look.look_steps(PERSON_XY, turn=0.8, hand_side="left")

    assert [step.label for step in steps] == ["facing0_rest", "facing0_extended",
                                              "turned_extended"]
    assert [step.yaw for step in steps] == [0.0, 0.0, 0.8]
    assert steps[0].hand == pytest.approx(look.hand_world(PERSON_XY, 0.0, look.HAND_REST, "left"))
    assert steps[2].hand == pytest.approx(
        look.hand_world(PERSON_XY, 0.8, look.HAND_EXTENDED, "left"))


def test_frame_path_names_the_model_the_step_and_the_camera(tmp_path):
    path = look.frame_path(tmp_path, "person_visitor_female", "facing0_rest", "front")

    assert path == tmp_path / "person_visitor_female_facing0_rest_front.png"


def test_image_to_bgr_swaps_the_channels_of_an_rgb8_image():
    message = SimpleNamespace(encoding="rgb8", height=1, width=2, step=6,
                              data=bytes([10, 20, 30, 40, 50, 60]))

    image = look.image_to_bgr(message)

    assert image.shape == (1, 2, 3)
    assert np.array_equal(image, np.array([[[30, 20, 10], [60, 50, 40]]], dtype=np.uint8))


def test_image_to_bgr_rejects_another_encoding():
    message = SimpleNamespace(encoding="mono8", height=1, width=1, step=1, data=b"\x00")

    with pytest.raises(ValueError, match="mono8"):
        look.image_to_bgr(message)


def test_parse_cameras_reads_name_topic_pairs():
    assert look.parse_cameras(["front=/person_look/front", "wide=/video/wide"]) == {
        "front": "/person_look/front", "wide": "/video/wide"}


def test_parse_cameras_rejects_an_entry_without_a_topic():
    with pytest.raises(ValueError, match="front"):
        look.parse_cameras(["front"])


# ---- models/person_look_rig.sdf --------------------------------------------------------


def test_look_rig_is_static_and_only_carries_cameras():
    model = ET.parse(RIG).getroot().find("model")

    assert model.findtext("static") == "true"
    assert model.find(".//collision") is None
    assert {sensor.get("type") for sensor in model.iter("sensor")} == {"camera"}


def test_look_rig_topics_are_the_ones_the_launch_bridges():
    topics = {"/" + sensor.findtext("topic") for sensor in ET.parse(RIG).getroot().iter("sensor")}

    assert topics == {topic for name, topic in launch_file.CAMERAS.items() if name != "wide"}


# ---- launch/person_look.launch.py ------------------------------------------------------


def test_person_model_file_knows_the_stand_in_and_both_visitors():
    assert launch_file.person_model_file("person_proxy").name == "person_proxy.sdf"
    for wrapper in ("person_visitor_female", "person_visitor_male"):
        assert launch_file.person_model_file(wrapper).parts[-2:] == (wrapper, "model.sdf")


def test_person_model_file_rejects_an_unknown_model():
    with pytest.raises(ValueError, match="person_visitor_female"):
        launch_file.person_model_file("somebody")


def test_spawn_arguments_put_the_chosen_body_under_the_name_the_person_script_moves():
    spawns = launch_file.spawn_arguments("small_house", "video_rig_small_house.sdf",
                                         "person_visitor_male", PERSON_XY, "left")

    assert set(spawns) == {"video_rig", "person_look_rig", "person_proxy", "person_hand"}
    body = spawns["person_proxy"]
    assert body[body.index("-file") + 1].endswith("person_visitor_male/model.sdf")
    assert body[body.index("-name") + 1] == "person_proxy"
    assert (body[body.index("-x") + 1], body[body.index("-y") + 1]) == ("0.504", "-0.858")
    assert all(args[args.index("-world") + 1] == "small_house" for args in spawns.values())


def test_spawn_arguments_put_the_look_rig_at_the_person():
    rig = launch_file.spawn_arguments("small_house", "video_rig_small_house.sdf",
                                      "person_proxy", PERSON_XY, "left")["person_look_rig"]

    assert (rig[rig.index("-x") + 1], rig[rig.index("-y") + 1]) == ("0.504", "-0.858")


def test_spawn_arguments_rest_the_hand_on_its_side():
    def hand_y(side):
        hand = launch_file.spawn_arguments("small_house", "video_rig_small_house.sdf",
                                           "person_proxy", PERSON_XY, side)["person_hand"]
        return float(hand[hand.index("-y") + 1])

    assert hand_y("left") == pytest.approx(-0.858 + 0.18)
    assert hand_y("right") == pytest.approx(-0.858 - 0.18)


def test_the_launch_starts_nothing_that_moves_the_robot():
    spawns, bridge, _tool = launch_file.look_processes(_context())

    executables = {a.node_executable for a in (*spawns, bridge)}
    assert executables == {"create", "parameter_bridge"}
    assert not executables & MOVERS


def test_the_launch_runs_the_look_tool_once_with_the_chosen_model_as_its_label():
    _spawns, _bridge, tool = launch_file.look_processes(
        _context(person_model="person_visitor_male"))

    assert isinstance(tool, ExecuteProcess) and not isinstance(tool, Node)
    command = [perform_substitutions(LaunchContext(), part) for part in tool.cmd]
    assert command[1].endswith("tools/person_look.py")
    assert command[command.index("--label") + 1] == "person_visitor_male"
    assert set(command[command.index("--cameras") + 1:][:3]) == {
        f"{name}={topic}" for name, topic in launch_file.CAMERAS.items()}


def test_the_launch_refuses_an_unknown_person_model_before_it_spawns_anything():
    with pytest.raises(ValueError, match="somebody"):
        launch_file.look_actions(_context(person_model="somebody"))


def test_the_launch_starts_one_spawn_and_holds_the_tool_until_the_models_exist():
    # set_pose of a model that is not there yet may be dropped without an error, so the
    # tool may not start beside the spawns.
    actions = launch_file.look_actions(_context())

    started = [a for a in actions if isinstance(a, ExecuteProcess)]
    assert sorted(a.node_executable for a in started) == ["create", "parameter_bridge"]


def test_after_a_spawn_the_next_action_starts():
    marker = object()

    assert launch_file.then(marker)(SimpleNamespace(returncode=0), None) == [marker]


def test_after_a_failed_spawn_the_launch_stops_instead_of_looking_at_nothing():
    stop = launch_file.then(object())(SimpleNamespace(returncode=1), None)

    assert len(stop) == 1 and isinstance(stop[0], EmitEvent)
