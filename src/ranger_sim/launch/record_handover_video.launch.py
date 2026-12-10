#!/usr/bin/env python3
"""
Record one handover episode, with the seated person, to an MP4 against a running sim.

An illustration, not a result: the row it writes is no part of the handover
study, and the launch refuses a results_file under ~/.ros/handover_results.

Prereq: the house sim with the base handover gate (headless is fine, but the
cameras need GPU rendering):

  ros2 launch ranger_sim sim_bringup.launch.py headless:=true handover_gate:=true
  ros2 launch ranger_sim record_handover_video.launch.py rule_version:=2 \
      facing_yaw:=0.5236 output_path:=/tmp/handover.mp4

The arguments are handover_baseline.launch.py's (launch/handover_common.py),
with `execute` true and `results_file` in ~/.ros/videos by default, plus the
recorder's. Spawns the scene's camera rig, the person and its hand, starts
person_proxy, handover_safety, handover_recorder and record_demo_video.py
(captions: the baseline's log lines), and only once the video recorder logs
its first frame starts whole_body_mpc and the baseline (or the baseline
under the monitor). ros_gz_sim create exits 0 even when no Gazebo answers,
so that first frame, which only a running sim with the rig can produce, is
what keeps this launch from moving a real robot. The launch ends with the
baseline, handover_safety or the video recorder.
"""

import importlib.util
from pathlib import Path

from launch import LaunchDescription, Substitution
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit, OnProcessIO
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _load_sibling(name: str):
    spec = importlib.util.spec_from_file_location(name, Path(__file__).with_name(f"{name}.py"))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


scenes = _load_sibling("pick_place_scenes")
common = _load_sibling("handover_common")

# Must equal READY_MARKER in scripts/record_demo_video.py (asserted by
# test/test_handover_video_launch.py).
READY_MARKER = "video recording started"
# Time the recorder gets on shutdown to flush the encoder and close the MP4.
RECORDER_SIGTERM_TIMEOUT_SEC = "30"
TITLE = "Ranger Mini 3.0 + PiPER  |  handover, illustration  |  decider: "
VIDEO_DIR = Path.home() / ".ros" / "videos"
# The study's rows (docs/sim_handover_baseline.md); a video's row never goes there.
STUDY_RESULTS_DIR = Path.home() / ".ros" / "handover_results"
# Defaults that differ from handover_baseline.launch.py's.
DEFAULT_OVERRIDES = {
    "execute": "true",
    "results_file": str(VIDEO_DIR / "handover_video_rows.csv"),
}
# The nodes that command the base or the arm: held until the first camera frame.
MOVER_EXECUTABLES = ("whole_body_mpc.py", f"{common.BASELINE_NODE}.py",
                     common.WITHDRAWAL_EXECUTABLE)


def check_results_file(path: str) -> Path:
    """Return the row's file; ValueError if empty or under the study's results."""
    if not path:
        raise ValueError("results_file must be set: empty is the study's default folder "
                         f"({STUDY_RESULTS_DIR})")
    resolved = Path(path).expanduser().resolve()
    if STUDY_RESULTS_DIR.resolve() in resolved.parents:
        raise ValueError(f"results_file {resolved} is under the study's results "
                         f"({STUDY_RESULTS_DIR}): a video's row does not go there")
    return resolved


def _check_results_file(context) -> None:
    check_results_file(LaunchConfiguration("results_file").perform(context))


def video_arguments() -> list[DeclareLaunchArgument]:
    """Return the episode's arguments with a recording's defaults, and the recorder's."""
    episode = [
        DeclareLaunchArgument(arg.name, default_value=DEFAULT_OVERRIDES[arg.name],
                              description=arg.description)
        if arg.name in DEFAULT_OVERRIDES else arg
        for arg in common.handover_arguments()
    ]
    return episode + [
        DeclareLaunchArgument("output_path", default_value="",
                              description="MP4 to write (default ~/.ros/videos/...)"),
        DeclareLaunchArgument("first_frame_timeout", default_value="60.0",
                              description="Wall seconds to wait for the first camera frame"),
    ]


class DeciderTitle(Substitution):
    """The video's title: TITLE, then the rule version or the policy file's stem, the mechanism."""

    def describe(self) -> str:
        return "DeciderTitle()"

    def perform(self, context) -> str:
        def value(name: str) -> str:
            return LaunchConfiguration(name).perform(context)

        weights, mechanism = value("policy_weights"), value("mechanism")
        decider = Path(weights).stem if weights else f"rule {value('rule_version')}"
        return TITLE + decider + ("" if mechanism == "off" else f", {mechanism}")


def title() -> ParameterValue:
    """Return the video's title as a string parameter."""
    return ParameterValue(DeciderTitle(), value_type=str)


def make_demo_gate(demo_actions):
    """Return an OnProcessIO callback that yields ``demo_actions`` on the first ready line."""
    started = False

    def gate(event):
        nonlocal started
        if started or READY_MARKER not in event.text.decode(errors="replace"):
            return None
        started = True
        return demo_actions

    return gate


def generate_launch_description():
    scene = LaunchConfiguration("scene")
    spawn_rig = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-world", common.world_name(scene),
            "-file", PathJoinSubstitution(
                [FindPackageShare("ranger_sim"), "models", scenes.SceneValue(scene, "rig_file")]
            ),
            "-name", "video_rig",
        ],
        output="screen",
    )
    rig_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="video_rig_bridge",
        arguments=["/video/wide@sensor_msgs/msg/Image[ignition.msgs.Image"],
        output="screen",
    )
    recorder = Node(
        package="ranger_sim",
        executable="record_demo_video.py",
        name="demo_video_recorder",
        output="screen",
        sigterm_timeout=RECORDER_SIGTERM_TIMEOUT_SEC,
        parameters=[{
            "output_path": ParameterValue(LaunchConfiguration("output_path"), value_type=str),
            "caption_node": common.BASELINE_NODE,
            "title": title(),
            "grasp_object": scenes.from_scene(scene, "object_name", str),
            "first_frame_timeout_sec": ParameterValue(
                LaunchConfiguration("first_frame_timeout"), value_type=float
            ),
            "use_sim_time": True,
        }],
    )
    nodes = common.handover_nodes(scene, LaunchConfiguration("use_sim_time"))
    movers = [node for node in nodes if node.node_executable in MOVER_EXECUTABLES]
    watchers = [node for node in nodes if node.node_executable not in MOVER_EXECUTABLES]

    gate = make_demo_gate([LogInfo(msg="first camera frame recorded; starting the episode"),
                           *movers])
    return LaunchDescription(
        video_arguments()
        + [OpaqueFunction(function=_check_results_file), spawn_rig]
        + common.person_spawns(scene)
        + [rig_bridge, recorder, *watchers,
           RegisterEventHandler(OnProcessIO(target_action=recorder, on_stdout=gate,
                                            on_stderr=gate))]
        + common.end_with_the_baseline(nodes)
        + [RegisterEventHandler(OnProcessExit(target_action=recorder, on_exit=[
            EmitEvent(event=Shutdown(reason="demo_video_recorder exited")),
        ]))]
    )
