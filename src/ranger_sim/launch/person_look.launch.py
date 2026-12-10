#!/usr/bin/env python3
"""
Look at a person model in the scene: still frames, no episode, nothing moves the robot.

Prereq: the house sim (headless is fine, but the cameras need GPU rendering):

  ros2 launch ranger_sim sim_bringup.launch.py headless:=true
  ros2 launch <path to>/person_look.launch.py person_model:=person_visitor_female

Spawns the chosen body on the person's chair under the name
scripts/person_proxy.py moves (person_proxy), the hand marker, the scene's
wide camera and two close cameras (models/person_look_rig.sdf), bridges the
three image topics and runs tools/person_look.py, which poses the body and
the hand and saves the frames to output_dir. The launch ends with that tool.

person_model: person_proxy (the study's stand-in, for comparison),
person_visitor_female or person_visitor_male (Gazebo Fuel, fetched by
tools/fetch_person_assets.py; rebuild ranger_sim after fetching).

It starts none of the handover nodes: no whole_body_mpc, no baseline, no
safety layer, no person script. Not an episode of the handover study and not
a take of a video.
"""

import importlib.util
from pathlib import Path
import sys
from typing import Callable

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node


def _load_sibling(name: str):
    spec = importlib.util.spec_from_file_location(name, Path(__file__).with_name(f"{name}.py"))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


scenes = _load_sibling("pick_place_scenes")
common = _load_sibling("handover_common")

LOOK_TOOL = Path(__file__).resolve().parents[1] / "tools" / "person_look.py"
LOOK_RIG_FILE = "person_look_rig.sdf"
# Body choices: file under the package's models/, each a model that keeps the
# stand-in's contract (models/person_proxy.sdf).
PERSON_MODELS = {
    "person_proxy": "person_proxy.sdf",
    "person_visitor_female": "person_visitor_female/model.sdf",
    "person_visitor_male": "person_visitor_male/model.sdf",
}
# Camera name -> ROS image topic (the Gazebo topics of the two rigs).
CAMERAS = {
    "wide": "/video/wide",
    "front": "/person_look/front",
    "side": "/person_look/side",
}
DEFAULT_OUTPUT_DIR = Path.home() / ".ros" / "videos" / "person_look"
DEFAULT_PERSON_XY = ("0.504", "-0.858")  # scripts/handover_person.py PERSON_XY
HAND_SIDES = {"left": 1.0, "right": -1.0}


def _models_dir() -> Path:
    return Path(get_package_share_directory("ranger_sim")) / "models"


def person_model_file(person_model: str) -> Path:
    """The SDF of a body choice; ValueError naming the choices for any other."""
    if person_model not in PERSON_MODELS:
        raise ValueError(f"person_model must be one of {', '.join(sorted(PERSON_MODELS))}, "
                         f"got {person_model!r}")
    return _models_dir() / PERSON_MODELS[person_model]


def spawn_arguments(world: str, rig_file: str, person_model: str,
                    person_xy: tuple[float, float], hand_side: str) -> dict[str, list[str]]:
    """`ros_gz_sim create` arguments of every model of the look, by model name."""
    if hand_side not in HAND_SIDES:
        raise ValueError(f"hand_side must be one of {sorted(HAND_SIDES)}, got {hand_side!r}")
    x, y = person_xy
    rest_forward, rest_side, rest_z = common.HAND_REST

    def create(name: str, file: Path, position: tuple[float, float, float]) -> list[str]:
        return ["-world", world, "-file", str(file), "-name", name,
                "-x", str(position[0]), "-y", str(position[1]), "-z", str(position[2]),
                "-Y", "0.0"]

    return {
        "video_rig": create("video_rig", _models_dir() / rig_file, (0.0, 0.0, 0.0)),
        "person_look_rig": create("person_look_rig", _models_dir() / LOOK_RIG_FILE, (x, y, 0.0)),
        common.PERSON_MODEL: create(common.PERSON_MODEL, person_model_file(person_model),
                                    (x, y, 0.0)),
        common.HAND_MODEL: create(
            common.HAND_MODEL, _models_dir() / f"{common.HAND_MODEL}.sdf",
            (round(x + rest_forward, 4), round(y + rest_side * HAND_SIDES[hand_side], 4),
             rest_z)),
    }


def look_processes(context) -> tuple[list[Node], Node, ExecuteProcess]:
    """The spawns, the image bridge and the look tool, from the resolved launch arguments."""
    config = context.launch_configurations
    person_model = config["person_model"]
    person_xy = (float(config["person_x"]), float(config["person_y"]))
    scene = scenes.load_scenes()[config["scene"]]
    spawns = [
        Node(package="ros_gz_sim", executable="create", arguments=arguments, output="screen")
        for arguments in spawn_arguments(scene["world_name"], scene["rig_file"], person_model,
                                         person_xy, config["hand_side"]).values()
    ]
    bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge", name="person_look_bridge",
        arguments=[f"{topic}@sensor_msgs/msg/Image[ignition.msgs.Image"
                   for topic in CAMERAS.values()],
        output="screen",
    )
    tool = ExecuteProcess(
        cmd=[sys.executable, str(LOOK_TOOL),
             "--world", scene["world_name"],
             "--person-x", str(person_xy[0]), "--person-y", str(person_xy[1]),
             "--turn", config["turn"], "--hand-side", config["hand_side"],
             "--label", config["label"] or person_model,
             "--output-dir", config["output_dir"],
             "--cameras", *[f"{name}={topic}" for name, topic in CAMERAS.items()]],
        output="screen",
    )
    return spawns, bridge, tool


def then(next_action) -> Callable:
    """What follows a spawn: the next action, or the end of the launch when it failed."""
    def on_exit(event, _context) -> list:
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason="a model of the look was not spawned"))]
        return [next_action]
    return on_exit


def look_actions(context) -> list:
    """The look, one spawn after the other, then the tool, then the end of the launch.

    The tool starts only after every model is spawned: set_pose of a model that
    does not exist yet may be dropped without an error (not tried here).
    """
    spawns, bridge, tool = look_processes(context)
    chain = [*spawns, tool]
    return [
        bridge, chain[0],
        *[RegisterEventHandler(OnProcessExit(target_action=done, on_exit=then(following)))
          for done, following in zip(chain, chain[1:])],
        RegisterEventHandler(OnProcessExit(target_action=tool, on_exit=[
            EmitEvent(event=Shutdown(reason="person_look finished")),
        ])),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("scene", default_value="small_house",
                              description="Scene in config/pick_place_scenes.yaml."),
        DeclareLaunchArgument("person_model", default_value="person_visitor_female",
                              description=f"One of {', '.join(sorted(PERSON_MODELS))}."),
        DeclareLaunchArgument("person_x", default_value=DEFAULT_PERSON_XY[0]),
        DeclareLaunchArgument("person_y", default_value=DEFAULT_PERSON_XY[1]),
        DeclareLaunchArgument("hand_side", default_value="left"),
        DeclareLaunchArgument("turn", default_value="0.8",
                              description="Facing (rad) of the last pose."),
        DeclareLaunchArgument("label", default_value="",
                              description="First part of the frame names (empty: person_model)."),
        DeclareLaunchArgument("output_dir", default_value=str(DEFAULT_OUTPUT_DIR)),
        OpaqueFunction(function=look_actions),
    ])
