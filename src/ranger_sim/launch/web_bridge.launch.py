#!/usr/bin/env python3
"""
Websocket bridge for a web dashboard (BotBrain) beside the running sim.

Prereq, in every shell (the sim's domain; never on a network with a robot):

  export ROS_DOMAIN_ID=88 ROS_LOCALHOST_ONLY=1
  ros2 launch ranger_sim sim_bringup.launch.py headless:=true launch_nav:=true
  ros2 launch <path to>/web_bridge.launch.py            # control:=observe

It starts rosbridge and rosapi, republishes the front and the wrist camera as
JPEG images (image_transport, then tools/web_image_relay.py for the format
field the dashboard draws), and relays Nav2's global costmap to /map
(tools/web_map_relay.py), under the fixed names the dashboard reads. It also
bridges the 3D lidar cloud from Gazebo to /pointcloud, one way, for the
dashboard's 3D viewer (the sim's own bridge names the lidar's LaserScan topic
for it, so no cloud reaches ROS there). It starts no controller and nothing
that publishes a velocity.

What a browser may command is decided here, by rosbridge's allow-lists, not
by the dashboard:

  control:=observe   (default) the browser publishes nothing and sends no
                     action goal; it only subscribes and reads.
  control:=navigate  the browser may also publish /goal_pose and /initialpose,
                     send the Nav2 goals of CONTROL_MODES and cancel them.

No mode allows a velocity topic, an arm or gripper interface, or a parameter
write. rosbridge adds /rosapi/* to every service list itself, so rosapi's
set_param and delete_param stay callable; they are made to do nothing by
rosapi's own list, params_glob "[]" (which also blanks rosapi's parameter
reads: a refused /rosapi/get_param kills rosapi 2.0.8, so it is respawned).

Not installed through CMakeLists.txt (frozen code manifest of R026): run it by
path. Needs rosbridge_server, image_transport, compressed_image_transport and
ros_gz_bridge.
See docs/web_dashboard_botbrain.md.
"""

from pathlib import Path
import re
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch_ros.actions import Node

TOOLS = Path(__file__).resolve().parents[1] / "tools"
MAP_RELAY_TOOL = TOOLS / "web_map_relay.py"
IMAGE_RELAY_TOOL = TOOLS / "web_image_relay.py"
SIM_BATTERY_TOOL = TOOLS / "web_sim_battery.py"
SIM_MAP_NAME_TOOL = TOOLS / "web_sim_map_name.py"
NAV_PARAM_TOOL = TOOLS / "web_nav_param.py"
# Fixed names the dashboard reads (BotBrain frontend/src/utils/ros/topics-and-services.tsx).
FRONT_COMPRESSED = "/compressed_camera"
MAP_TOPIC = "/map"
# Where a republisher writes; the image relay carries it to the dashboard's topic.
REPUBLISHED = "/web_bridge/{camera}/compressed"
BACK_PANEL_COMPRESSED = "/compressed_back_camera"  # the cockpit's second camera panel
CAMERAS = ("front", "wrist")
# Where the dashboard's 3D viewer looks for a PointCloud2 (useRosPointCloud.ts).
CLOUD_TOPIC = "/pointcloud"
# A plain absolute ROS topic name, for the second copy of the lidar cloud.
PLAIN_TOPIC = re.compile(r"(/[A-Za-z0-9_]+)+")
# The Nav2 parameter goal_angle_threshold sets (see tools/web_nav_param.py).
CONTROLLER_NODE = "/controller_server"
GOAL_ANGLE_PARAMETER = "FollowPath.GoalAngleCritic.threshold_to_consider"
# "[" is ros_gz_bridge's Gazebo-to-ROS direction: nothing is written into Gazebo.
CLOUD_BRIDGE = "{gz_topic}@sensor_msgs/msg/PointCloud2[ignition.msgs.PointCloudPacked"

# Read-only rosapi services the dashboard calls. rosbridge adds /rosapi/* to any
# service list, so the names with a slash are descriptive; a non-empty list is
# what keeps every other node's services out. The names without a slash are
# needed: roslib's helpers (getTopics: the dashboard's topic list) send them so,
# and rosbridge's /rosapi/* does not match them.
ROSAPI_READS = (
    "get_time",  # the dashboard's keep-alive; it drops the socket without it
    "topics",
    "topic_type",
    "message_details",
    "services",
    "nodes",
)
# Reads of BotBrain's own robot nodes that a dashboard panel waits on with no
# timeout (the cockpit's Places panel: the name of the loaded map). rosbridge
# drops a refused call without an answer, so the panel would load forever;
# allowed, the call is answered at once: "does not exist" where no node offers it.
DASHBOARD_READS = ("/get_current_database",)
READ_SERVICES = tuple(
    f"{prefix}rosapi/{name}" for prefix in ("/", "") for name in ROSAPI_READS) + DASHBOARD_READS
NAV_ACTIONS = ("/navigate_to_pose", "/follow_waypoints", "/follow_path")
# rosbridge 2.0.8 reads an empty action list as no list when the browser advertises an
# action server (advertise_action.py tests `if self.actions_glob:`), so observe names one
# action that no node offers instead of none.
NO_ACTION = "/web_bridge/no_action"
CONTROL_MODES = {
    "observe": {"publish": (), "services": READ_SERVICES, "actions": (NO_ACTION,)},
    "navigate": {
        "publish": ("/goal_pose", "/initialpose"),
        "services": READ_SERVICES + ("/cancel_nav2_goal",) + tuple(
            f"{action}/_action/cancel_goal" for action in NAV_ACTIONS),
        "actions": NAV_ACTIONS,
    },
}
NO_PARAMETERS = "[]"  # rosapi's params_glob: no parameter name matches
ROSAPI_RESPAWN_DELAY = 1.0  # s


def glob_string(patterns: tuple[str, ...]) -> str:
    """A rosbridge list parameter: "[]" (deny all) for none, else "['a', 'b']".

    Never "", which rosbridge reads as no restriction.
    """
    broken = [p for p in patterns if not p or set(p) & set(",'[] ")]
    if broken:
        raise ValueError(f"names that the list string cannot carry: {broken}")
    return "[" + ", ".join(f"'{pattern}'" for pattern in patterns) + "]"


def control_globs(control: str) -> dict[str, str]:
    """rosbridge's three allow-list parameters of a control mode; ValueError for any other."""
    if control not in CONTROL_MODES:
        raise ValueError(f"control must be one of {', '.join(sorted(CONTROL_MODES))}, "
                         f"got {control!r}")
    mode = CONTROL_MODES[control]
    return {
        "topics_pub_glob": glob_string(mode["publish"]),
        "services_glob": glob_string(mode["services"]),
        "actions_glob": glob_string(mode["actions"]),
    }


def camera_remappings(image: str, compressed: str) -> list[tuple[str, str]]:
    """Remappings of `image_transport republish raw compressed` from a raw image topic."""
    return [("in", image), ("out/compressed", compressed)]


def cloud_bridge_argument(gz_topic: str) -> str:
    """ros_gz_bridge's argument for a Gazebo cloud topic, Gazebo to ROS only.

    ValueError for a name that is not absolute or that holds a character of the
    argument's own syntax (it could name another type or direction).
    """
    if not gz_topic.startswith("/") or set(gz_topic) & set("@[] "):
        raise ValueError(f"lidar_cloud must be an absolute Gazebo topic name, got {gz_topic!r}")
    return CLOUD_BRIDGE.format(gz_topic=gz_topic)


def bridge_processes(context) -> tuple[list[Node], dict[str, ExecuteProcess]]:
    """The nodes (rosbridge, rosapi, two republishers and, unless lidar_cloud is
    empty, the lidar cloud bridge) and the relay tools by name.

    From the resolved launch arguments. The tools are front_image, wrist_image and,
    unless back_panel, sim_battery, sim_map_name or map_source is empty,
    back_panel_image, sim_battery, sim_map_name and map.
    """
    config = context.launch_configurations
    globs = control_globs(config["control"])
    back_panel = config["back_panel"]
    if back_panel and back_panel not in CAMERAS:
        raise ValueError(
            f"back_panel must be one of {', '.join(CAMERAS)} or empty, got '{back_panel}'")
    use_sim_time = config["use_sim_time"].lower() == "true"

    sim_time = ["--ros-args", "-p", f"use_sim_time:={str(use_sim_time).lower()}"]

    def republisher(camera: str, image: str) -> Node:
        return Node(
            package="image_transport", executable="republish", name=f"web_{camera}_camera",
            arguments=["raw", "compressed"],
            remappings=camera_remappings(image, REPUBLISHED.format(camera=camera)),
            parameters=[{"use_sim_time": use_sim_time}],
            output="screen",
        )

    def image_relay(camera: str, target: str, name: str = "") -> ExecuteProcess:
        return ExecuteProcess(
            cmd=[sys.executable, str(IMAGE_RELAY_TOOL),
                 "--source", REPUBLISHED.format(camera=camera), "--target", target,
                 *sim_time, "-r", f"__node:=web_{name or camera}_image_relay"],
            output="screen",
        )

    nodes = [
        Node(
            package="rosbridge_server", executable="rosbridge_websocket",
            name="rosbridge_websocket", output="screen",
            parameters=[{
                "port": int(config["port"]),
                "address": config["address"],
                "send_action_goals_in_new_thread": True,
                "call_services_in_new_thread": True,
                "use_sim_time": use_sim_time,
                **globs,
            }],
        ),
        Node(
            package="rosapi", executable="rosapi_node", name="rosapi", output="screen",
            parameters=[{"use_sim_time": use_sim_time, "params_glob": NO_PARAMETERS}],
            # rosapi 2.0.8 dies on a /rosapi/get_param it refuses (it puts None in a
            # string field). Without it the dashboard's keep-alive fails, so it is
            # started again.
            respawn=True, respawn_delay=ROSAPI_RESPAWN_DELAY,
        ),
        republisher("front", config["camera_image"]),
        republisher("wrist", config["wrist_image"]),
    ]
    if config["lidar_cloud"]:
        nodes.append(Node(
            package="ros_gz_bridge", executable="parameter_bridge", name="web_lidar_cloud",
            arguments=[cloud_bridge_argument(config["lidar_cloud"])],
            remappings=[(config["lidar_cloud"], CLOUD_TOPIC)],
            parameters=[{"use_sim_time": use_sim_time}],
            output="screen",
        ))
        if config["lidar_points"]:
            if not PLAIN_TOPIC.fullmatch(config["lidar_points"]):
                raise ValueError("lidar_points must be a plain absolute ROS topic name, "
                                 f"got {config['lidar_points']!r}")
            nodes.append(Node(
                package="ros_gz_bridge", executable="parameter_bridge", name="web_lidar_points",
                arguments=[cloud_bridge_argument(config["lidar_cloud"])],
                remappings=[(config["lidar_cloud"], config["lidar_points"])],
                parameters=[{"use_sim_time": use_sim_time}],
                output="screen",
            ))
    tools = {
        "front_image": image_relay("front", FRONT_COMPRESSED),
        "wrist_image": image_relay("wrist", config["wrist_image"] + "/compressed"),
    }
    if back_panel:
        tools["back_panel_image"] = image_relay(
            back_panel, BACK_PANEL_COMPRESSED, name="back_panel")
    if config["sim_battery"]:
        # The tool checks the value; it is passed on as written.
        tools["sim_battery"] = ExecuteProcess(
            cmd=[sys.executable, str(SIM_BATTERY_TOOL),
                 "--percent", config["sim_battery"], *sim_time],
            output="screen",
        )
    if config["sim_map_name"]:
        # The tool checks the name; it is passed on as written.
        tools["sim_map_name"] = ExecuteProcess(
            cmd=[sys.executable, str(SIM_MAP_NAME_TOOL),
                 "--name", config["sim_map_name"], *sim_time],
            output="screen",
        )
    if config["goal_angle_threshold"]:
        # The tool checks the value; it is passed on as written.
        tools["goal_angle_threshold"] = ExecuteProcess(
            cmd=[sys.executable, str(NAV_PARAM_TOOL), "--node", CONTROLLER_NODE,
                 "--name", GOAL_ANGLE_PARAMETER,
                 "--value", config["goal_angle_threshold"]],
            output="screen",
        )
    if config["map_source"]:
        tools["map"] = ExecuteProcess(
            cmd=[sys.executable, str(MAP_RELAY_TOOL),
                 "--source", config["map_source"], "--target", MAP_TOPIC, *sim_time],
            output="screen",
        )
    return nodes, tools


def bridge_actions(context) -> list:
    """Everything the launch starts."""
    nodes, tools = bridge_processes(context)
    return [*nodes, *tools.values()]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "control", default_value="observe",
            description="observe: the browser publishes nothing and sends no goal. "
                        "navigate: it may also publish /goal_pose and /initialpose and "
                        "send and cancel Nav2 goals. No mode allows a velocity, the arm "
                        "or a parameter write."),
        DeclareLaunchArgument("address", default_value="127.0.0.1",
                              description="Address the websocket listens on."),
        DeclareLaunchArgument("port", default_value="9090"),
        DeclareLaunchArgument("camera_image", default_value="/camera/image_raw",
                              description=f"Raw front image, republished as "
                                          f"{FRONT_COMPRESSED}."),
        DeclareLaunchArgument("wrist_image",
                              default_value="/piper/wrist_camera/color/image_raw",
                              description="Raw wrist image, republished as "
                                          "<wrist_image>/compressed."),
        DeclareLaunchArgument("back_panel", default_value="wrist",
                              description=f"Camera ({' or '.join(CAMERAS)}) also sent to "
                                          f"{BACK_PANEL_COMPRESSED}, which the cockpit's "
                                          "second camera panel reads (empty: none). The "
                                          "robot has no back camera."),
        DeclareLaunchArgument("sim_battery", default_value="",
                              description="Simulation only: a made-up battery level in "
                                          "percent, published on /battery (empty: none). "
                                          "Without one the dashboard reads 0 % and its "
                                          "agent refuses to move. Never beside a real robot."),
        DeclareLaunchArgument("sim_map_name", default_value="",
                              description="Simulation only: a made-up name of the loaded "
                                          "map, answered on /get_current_database (empty: "
                                          "none). Without one the dashboard lists and saves "
                                          "no place or route. Never beside a real robot."),
        DeclareLaunchArgument("lidar_cloud", default_value="/lidar/points/points",
                              description="Simulation only: Gazebo topic of the 3D lidar "
                                          f"cloud, bridged one way to {CLOUD_TOPIC} for the "
                                          "dashboard's 3D viewer (empty: none)."),
        DeclareLaunchArgument("lidar_points", default_value="/lidar_points",
                              description="Simulation only: ROS topic that gets a second "
                                          "copy of that cloud (empty: none). The sim's own "
                                          "bridge names the LaserScan topic for it, so "
                                          "nothing arrives there otherwise."),
        DeclareLaunchArgument("goal_angle_threshold", default_value="",
                              description="Simulation only: value set once on "
                                          f"{CONTROLLER_NODE} {GOAL_ANGLE_PARAMETER} "
                                          "(empty: Nav2 is left as it is). 0.0 stops the "
                                          "robot spinning short of a goal whose yaw differs "
                                          "from the approach."),
        DeclareLaunchArgument("map_source", default_value="/global_costmap/costmap",
                              description=f"Grid relayed to {MAP_TOPIC} (empty: no relay)."),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        OpaqueFunction(function=bridge_actions),
    ])
