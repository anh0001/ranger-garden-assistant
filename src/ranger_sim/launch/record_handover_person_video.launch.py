#!/usr/bin/env python3
"""
Record one handover episode to an MP4 with a body that looks like a person.

An illustration, not a result, and no human is in it: the person is scripted
(scripts/person_proxy.py) and the hand that takes the object is still the
marker models/person_hand.sdf. Nothing is read off the video.

This is record_handover_video.launch.py's launch with two differences, and
test/test_handover_person_video_launch.py holds it to that:

  - the body shown for the person is `person_model` (a wrapper of
    person_look.launch.py's PERSON_MODELS; default the seated woman), spawned
    under the stand-in's name so the person script turns it;
  - the title says the video is a simulation with a scripted person.

Prereq: the house sim with the base handover gate, the fetched bodies
(tools/fetch_person_assets.py, then a rebuild of ranger_sim):

  ros2 launch ranger_sim sim_bringup.launch.py headless:=true handover_gate:=true
  ros2 launch ranger_sim record_handover_person_video.launch.py rule_version:=2 \
      output_path:=/tmp/handover_person.mp4

The 2D scan check was set up for the stand-in's outline. With these bodies it
may log "scan: nothing at the measured person", which is reported and is not
a stop (docs/sim_handover_baseline.md); the note of the video fixes the scan
check's mode before a take.

As in the other launch, the nodes that command the base or the arm start only
once the video recorder logs its first frame, which only a running sim with
the camera rig can produce: that is what keeps this launch from moving a real
robot. The bodies are Gazebo Fuel models, CC BY 4.0
(models/THIRD_PARTY_PERSON_ASSETS.md).
"""

import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ElementTree

from launch import LaunchContext, LaunchDescription, Substitution
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _load_sibling(name: str):
    spec = importlib.util.spec_from_file_location(name, Path(__file__).with_name(f"{name}.py"))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


# Private copies: nothing set on them below reaches another launch file.
video = _load_sibling("record_handover_video.launch")
look = _load_sibling("person_look.launch")
common = video.common

DEFAULT_PERSON_MODEL = "person_visitor_female"
# The decider's name follows; the whole must fit one line (check_title).
TITLE = "Simulation, illustration: scripted person, no human response measured  |  decider: "
# How scripts/record_demo_video.py draws the title: once, from x 16 of a 1280 px
# frame, in this font, and never cut (the test compares with its text_width).
TITLE_SCALE = 0.72
TITLE_THICKNESS = 2
TITLE_MAX_PX = 1280 - 2 * 16
MODEL_URI = "model://"
FETCHED_DIR = "third_party"


def title_width(title: str) -> int:
    """Width in pixels of the title as the recorder draws it."""
    import cv2  # only the recorder's machine needs it; not for --show-args

    return cv2.getTextSize(title, cv2.FONT_HERSHEY_SIMPLEX, TITLE_SCALE, TITLE_THICKNESS)[0][0]


def check_title(title: str) -> str:
    """Return the title; ValueError if the recorder would draw it past the frame's edge."""
    width = title_width(title)
    if width > TITLE_MAX_PX:
        raise ValueError(f"the title is {width} px wide and the frame holds {TITLE_MAX_PX}: "
                         f"give the policy's file a shorter name ({title!r})")
    return title


def _check_title(context: LaunchContext) -> None:
    check_title(video.DeciderTitle().perform(context))


def fetched_meshes(wrapper: Path) -> list[Path]:
    """The fetched files a body's SDF shows (its model:// URIs), where the fetch puts them."""
    uris = [(element.text or "").strip() for element in ElementTree.parse(wrapper).iter("uri")]
    return [look._models_dir() / FETCHED_DIR / uri[len(MODEL_URI):]
            for uri in uris if uri.startswith(MODEL_URI)]


def check_person_model(person_model: str) -> Path:
    """Return the body's SDF; ValueError for an unknown body, FileNotFoundError for no mesh."""
    wrapper = look.person_model_file(person_model)
    missing = [mesh for mesh in fetched_meshes(wrapper) if not mesh.is_file()]
    if missing:
        raise FileNotFoundError(
            f"person_model {person_model}: {missing[0]} is not there. Run "
            "tools/fetch_person_assets.py, then rebuild ranger_sim")
    return wrapper


def _check_person_model(context: LaunchContext) -> None:
    check_person_model(LaunchConfiguration("person_model").perform(context))


class PersonModelFile(Substitution):
    """The SDF of the body named by `person_model`."""

    def describe(self) -> str:
        return "PersonModelFile()"

    def perform(self, context: LaunchContext) -> str:
        return str(look.person_model_file(LaunchConfiguration("person_model").perform(context)))


def body_spawn(scene) -> Node:
    """Spawn the chosen body where and as handover_common.person_spawns spawns the stand-in."""
    return Node(
        package="ros_gz_sim", executable="create", output="screen",
        arguments=[
            "-world", common.world_name(scene),
            "-file", PersonModelFile(),
            "-name", common.PERSON_MODEL,
            "-x", LaunchConfiguration("person_x"), "-y", LaunchConfiguration("person_y"),
            "-z", "0.0", "-Y", "0.0",
        ],
    )


_stand_in_spawns = common.person_spawns


def person_spawns(scene) -> list[Node]:
    """The chosen body, and the stand-in's hand marker unchanged."""
    return [body_spawn(scene), _stand_in_spawns(scene)[1]]


# The two differences from record_handover_video.launch.py, set on this file's
# private copy of it: its title is read when the recorder starts, and it asks
# its copy of handover_common for the person's spawns.
video.TITLE = TITLE
common.person_spawns = person_spawns


def generate_launch_description():
    entities = list(video.generate_launch_description().entities)
    # The checks read the other launch's arguments, so they go after the last of them.
    after_arguments = 1 + max(i for i, entity in enumerate(entities)
                              if isinstance(entity, DeclareLaunchArgument))
    return LaunchDescription([
        DeclareLaunchArgument(
            "person_model", default_value=DEFAULT_PERSON_MODEL,
            description=f"Body shown for the person: {', '.join(sorted(look.PERSON_MODELS))}"),
        *entities[:after_arguments],
        OpaqueFunction(function=_check_person_model),
        OpaqueFunction(function=_check_title),
        *entities[after_arguments:],
    ])
