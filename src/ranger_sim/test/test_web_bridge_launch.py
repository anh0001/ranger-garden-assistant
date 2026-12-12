"""
The web bridge of the sim: launch/web_bridge.launch.py.

What a browser may command through rosbridge is decided by the allow-lists
this launch passes; these tests read them from the launch, with no simulator
and no ROS graph. They prove the strings the launch emits. That rosbridge
applies them is shown by a websocket client against the running bridge
(docs/web_dashboard_botbrain.md).

Not registered in CMakeLists.txt, which is in the frozen code manifest of
R026: run it with
`python3 -m pytest src/ranger_sim/test/test_web_bridge_launch.py`.
"""

import fnmatch
import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
import pytest

PKG = Path(__file__).resolve().parents[1]

VELOCITY_TOPICS = ("/cmd_vel", "/cmd_vel_nipple", "/cmd_vel_joy", "/cmd_vel_gated",
                   "/cmd_vel_manip", "/cmd_vel_body", "/cmd_vel_nav")
ARM_INTERFACES = ("/arm_controller/joint_trajectory",
                  "/arm_controller/follow_joint_trajectory",
                  "/gripper_controller/follow_joint_trajectory",
                  "/servo_node/delta_twist_cmds", "/move_action")
# Parameter services of other nodes. rosapi's own (/rosapi/set_param,
# /rosapi/delete_param) cannot be kept out of the service list: see
# effective_services.
PARAMETER_SERVICES = ("/controller_server/set_parameters",
                      "/controller_server/set_parameters_atomically",
                      "/rosbridge_websocket/set_parameters")
MODES = ("observe", "navigate")


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


launch_file = _load("web_bridge_launch", PKG / "launch" / "web_bridge.launch.py")


def _context(**overrides):
    context = LaunchContext()
    for entity in launch_file.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            context.launch_configurations[entity.name] = perform_substitutions(
                context, entity.default_value)
    context.launch_configurations.update(overrides)
    return context


def _evaluated(node, context):
    from launch_ros.utilities import evaluate_parameters

    merged = {}
    for entry in evaluate_parameters(context, node._Node__parameters):
        if isinstance(entry, dict):
            merged.update(entry)
    return merged


def _node(nodes, name):
    (found,) = [n for n in nodes if n._Node__node_name == name]
    return found


def _bridge_parameters(**overrides):
    context = _context(**overrides)
    nodes, _relay = launch_file.bridge_processes(context)
    return _evaluated(_node(nodes, "rosbridge_websocket"), context)


def parse_glob_string(glob_string):
    """rosbridge's rule, from /opt/ros/humble/lib/rosbridge_server/rosbridge_websocket.py."""
    if not glob_string:
        return None
    if glob_string == "[]":
        return []
    return [s.strip().strip("'") for s in glob_string[1:-1].split(",") if s.strip()]


def effective_services(glob_string):
    """The service list rosbridge applies: it adds /rosapi/* to any list (same file, l. 146)."""
    return parse_glob_string(glob_string) + ["/rosapi/*"]


def allowed(patterns, name):
    """rosbridge's match (rosbridge_library capabilities): fnmatch against each pattern."""
    return any(fnmatch.fnmatch(name, pattern) for pattern in patterns)


def may_advertise(patterns, name):
    """rosbridge's rule for advertise_action and advertise_service: an empty list checks nothing.

    advertise_action.py l. 279 and advertise_service.py l. 135 test `if self.<list>:`, so
    an empty list is read as no list at all, where the other capabilities test `is not None`.
    """
    if not patterns:
        return True
    return allowed(patterns, name)


# ---- the control modes ---------------------------------------------------------------


def test_the_modes_are_observe_and_navigate():
    assert tuple(sorted(launch_file.CONTROL_MODES)) == ("navigate", "observe")


def test_the_default_control_mode_is_observe_and_observe_lets_the_browser_publish_nothing():
    assert _context().launch_configurations["control"] == "observe"

    parameters = _bridge_parameters()

    assert parameters["topics_pub_glob"] == "[]"
    assert parse_glob_string(parameters["actions_glob"]) == [launch_file.NO_ACTION]


def test_navigate_lets_the_browser_publish_only_the_goal_and_the_initial_pose():
    parameters = _bridge_parameters(control="navigate")

    assert sorted(parse_glob_string(parameters["topics_pub_glob"])) == [
        "/goal_pose", "/initialpose"]


@pytest.mark.parametrize("control", MODES)
@pytest.mark.parametrize("topic", VELOCITY_TOPICS)
def test_no_control_mode_lets_the_browser_publish_a_velocity(control, topic):
    patterns = parse_glob_string(_bridge_parameters(control=control)["topics_pub_glob"])

    assert not allowed(patterns, topic)


@pytest.mark.parametrize("control", MODES)
@pytest.mark.parametrize("interface", ARM_INTERFACES + VELOCITY_TOPICS)
def test_no_control_mode_lets_the_browser_stand_in_as_an_action_or_service_server(
        control, interface):
    parameters = _bridge_parameters(control=control)

    assert not may_advertise(parse_glob_string(parameters["actions_glob"]), interface)
    assert not may_advertise(effective_services(parameters["services_glob"]), interface)


def test_the_placeholder_action_of_observe_is_not_a_navigation_action():
    assert launch_file.NO_ACTION not in launch_file.NAV_ACTIONS
    assert launch_file.NO_ACTION.startswith("/web_bridge/")


@pytest.mark.parametrize("control", MODES)
@pytest.mark.parametrize("interface", ARM_INTERFACES)
def test_no_control_mode_reaches_the_arm_or_the_gripper(control, interface):
    parameters = _bridge_parameters(control=control)

    assert not allowed(parse_glob_string(parameters["topics_pub_glob"]), interface)
    assert not allowed(parse_glob_string(parameters["actions_glob"]), interface)
    assert not allowed(effective_services(parameters["services_glob"]), interface)


@pytest.mark.parametrize("control", MODES)
@pytest.mark.parametrize("service", PARAMETER_SERVICES)
def test_no_control_mode_lets_the_browser_call_a_parameter_service_of_another_node(
        control, service):
    parameters = _bridge_parameters(control=control)

    assert not allowed(effective_services(parameters["services_glob"]), service)


@pytest.mark.parametrize("control", MODES)
def test_rosapi_reads_and_writes_no_parameter_in_any_mode(control):
    # rosbridge cannot refuse /rosapi/set_param (it adds /rosapi/* itself), so
    # the gate is rosapi's own list: "[]" matches no parameter name.
    context = _context(control=control)
    nodes, _relay = launch_file.bridge_processes(context)

    assert _evaluated(_node(nodes, "rosapi"), context)["params_glob"] == "[]"


def test_rosapi_is_started_again_when_it_dies():
    # Seen on the running bridge: a /rosapi/get_param refused by the list above
    # ends rosapi_node with an AssertionError, and the dashboard's keep-alive
    # (/rosapi/get_time) then fails.
    nodes, _relay = launch_file.bridge_processes(_context())
    rosapi = _node(nodes, "rosapi")

    assert rosapi._ExecuteLocal__respawn is True
    assert rosapi._ExecuteLocal__respawn_delay == launch_file.ROSAPI_RESPAWN_DELAY


@pytest.mark.parametrize("control", MODES)
def test_every_mode_restricts_services_and_allows_the_keep_alive(control):
    glob_string = _bridge_parameters(control=control)["services_glob"]

    # "" would mean no restriction at all.
    assert parse_glob_string(glob_string) is not None
    assert allowed(effective_services(glob_string), "/rosapi/get_time")


@pytest.mark.parametrize("control", MODES)
def test_the_topic_list_is_allowed_in_the_spelling_the_dashboard_sends(control):
    # Seen on the running bridge: roslib's getTopics calls "rosapi/topics" with no
    # leading slash, which rosbridge's own "/rosapi/*" does not match.
    services = effective_services(_bridge_parameters(control=control)["services_glob"])

    assert allowed(services, "rosapi/topics")
    assert allowed(services, "/rosapi/topics")
    assert not allowed(services, "rosapi/set_param")
    assert not allowed(services, "rosapi/delete_param")


@pytest.mark.parametrize("control", MODES)
def test_no_list_of_any_mode_is_left_unrestricted_or_holds_a_wildcard(control):
    parameters = _bridge_parameters(control=control)

    for key in ("topics_pub_glob", "services_glob", "actions_glob"):
        patterns = parse_glob_string(parameters[key])
        assert patterns is not None, key
        assert not [p for p in patterns if set(p) & set("*?[")], key


@pytest.mark.parametrize("control", MODES)
def test_a_read_the_dashboard_waits_on_is_answered_instead_of_dropped(control):
    # rosbridge drops a refused service call without an answer, and the cockpit's
    # Places panel waits on /get_current_database with no timeout. Allowed, the
    # call is answered at once ("does not exist" in the sim, where no node offers it).
    services = launch_file.control_globs(control)["services_glob"]

    assert "'/get_current_database'" in services
    assert launch_file.DASHBOARD_READS == ("/get_current_database",)


@pytest.mark.parametrize("control", MODES)
@pytest.mark.parametrize("service", ("/update_map_server", "/update_network_status",
                                     "/web/mode", "/load_database", "/save_database"))
def test_no_control_mode_allows_a_dashboard_service_that_changes_something(control, service):
    assert f"'{service}'" not in launch_file.control_globs(control)["services_glob"]


def test_the_launch_refuses_an_unknown_control_mode_before_it_starts_anything():
    with pytest.raises(ValueError, match="teleop"):
        launch_file.bridge_actions(_context(control="teleop"))


# ---- the strings rosbridge receives --------------------------------------------------


def test_the_bridge_listens_on_this_machine_only_by_default():
    parameters = _bridge_parameters()

    assert parameters["address"] == "127.0.0.1"
    assert parameters["port"] == 9090 and isinstance(parameters["port"], int)


@pytest.mark.parametrize("control", MODES)
def test_the_lists_reach_the_bridge_as_strings_that_rosbridge_parses_back_to_the_same_lists(
        control):
    parameters = _bridge_parameters(control=control)
    mode = launch_file.CONTROL_MODES[control]

    for key, field in (("topics_pub_glob", "publish"), ("services_glob", "services"),
                       ("actions_glob", "actions")):
        assert isinstance(parameters[key], str)
        assert parse_glob_string(parameters[key]) == list(mode[field])


def test_an_empty_list_is_written_as_deny_all_and_never_as_the_empty_string():
    assert launch_file.glob_string(()) == "[]"
    assert launch_file.glob_string(("/a", "/b")) == "['/a', '/b']"


def test_a_name_that_would_break_the_list_string_is_refused():
    with pytest.raises(ValueError):
        launch_file.glob_string(("/a, /cmd_vel",))


# ---- the processes -------------------------------------------------------------------


def _command(tool, context):
    return [perform_substitutions(context, part) for part in tool.cmd]


def _remappings(node, context):
    return [(perform_substitutions(context, source), perform_substitutions(context, target))
            for source, target in node._Node__remappings]


def test_a_republisher_reads_the_raw_image_and_writes_the_compressed_one():
    assert launch_file.camera_remappings("/camera/image_raw", "/web_bridge/front/compressed") == [
        ("in", "/camera/image_raw"), ("out/compressed", "/web_bridge/front/compressed")]


def test_the_front_camera_reaches_the_name_the_dashboard_reads_through_the_format_relay():
    # image_transport's format string is not the "jpeg" the dashboard draws, so the
    # republisher writes beside the dashboard's topic and tools/web_image_relay.py
    # carries the frames onto it.
    context = _context()
    nodes, tools = launch_file.bridge_processes(context)
    cmd = _command(tools["front_image"], context)

    assert _remappings(_node(nodes, "web_front_camera"), context) == [
        ("in", "/camera/image_raw"), ("out/compressed", "/web_bridge/front/compressed")]
    assert str(launch_file.IMAGE_RELAY_TOOL) in cmd
    assert cmd[cmd.index("--source") + 1] == "/web_bridge/front/compressed"
    assert cmd[cmd.index("--target") + 1] == "/compressed_camera"


def test_the_wrist_camera_is_published_beside_its_raw_topic():
    context = _context()
    nodes, tools = launch_file.bridge_processes(context)
    cmd = _command(tools["wrist_image"], context)

    assert _remappings(_node(nodes, "web_wrist_camera"), context) == [
        ("in", "/piper/wrist_camera/color/image_raw"),
        ("out/compressed", "/web_bridge/wrist/compressed")]
    assert cmd[cmd.index("--source") + 1] == "/web_bridge/wrist/compressed"
    assert cmd[cmd.index("--target") + 1] == "/piper/wrist_camera/color/image_raw/compressed"


def test_the_back_panel_of_the_cockpit_shows_the_wrist_camera_by_default():
    context = _context()
    _nodes, tools = launch_file.bridge_processes(context)
    cmd = _command(tools["back_panel_image"], context)

    assert context.launch_configurations["back_panel"] == "wrist"
    assert str(launch_file.IMAGE_RELAY_TOOL) in cmd
    assert cmd[cmd.index("--source") + 1] == "/web_bridge/wrist/compressed"
    assert cmd[cmd.index("--target") + 1] == "/compressed_back_camera"
    assert "__node:=web_back_panel_image_relay" in cmd


def test_the_back_panel_can_show_the_front_camera():
    context = _context(back_panel="front")
    _nodes, tools = launch_file.bridge_processes(context)
    cmd = _command(tools["back_panel_image"], context)

    assert cmd[cmd.index("--source") + 1] == "/web_bridge/front/compressed"


def test_an_empty_back_panel_starts_no_relay_for_it():
    _nodes, tools = launch_file.bridge_processes(_context(back_panel=""))

    assert "back_panel_image" not in tools


def test_the_launch_refuses_a_back_panel_camera_it_does_not_republish():
    with pytest.raises(ValueError, match="back_panel"):
        launch_file.bridge_processes(_context(back_panel="rear"))


def test_no_battery_is_made_up_unless_the_launch_is_told_to():
    context = _context()
    _nodes, tools = launch_file.bridge_processes(context)

    assert context.launch_configurations["sim_battery"] == ""
    assert "sim_battery" not in tools


def test_a_simulated_battery_is_published_at_the_percentage_given():
    context = _context(sim_battery="100")
    _nodes, tools = launch_file.bridge_processes(context)
    cmd = _command(tools["sim_battery"], context)

    assert str(launch_file.SIM_BATTERY_TOOL) in cmd
    assert cmd[cmd.index("--percent") + 1] == "100"
    assert launch_file.SIM_BATTERY_TOOL.is_file()


def test_the_lidar_cloud_reaches_the_name_the_3d_viewer_reads():
    # Gazebo writes the cloud of the lidar on <topic>/points; the dashboard's 3D
    # viewer looks for a PointCloud2 on /pointcloud.
    context = _context()
    nodes, _tools = launch_file.bridge_processes(context)
    bridge = _node(nodes, "web_lidar_cloud")

    assert context.launch_configurations["lidar_cloud"] == "/lidar/points/points"
    assert bridge.node_executable == "parameter_bridge"
    assert _remappings(bridge, context) == [("/lidar/points/points", "/pointcloud")]


def test_the_lidar_cloud_bridge_carries_from_gazebo_to_ros_only():
    argument = launch_file.cloud_bridge_argument("/lidar/points/points")

    assert argument == ("/lidar/points/points@sensor_msgs/msg/PointCloud2"
                        "[ignition.msgs.PointCloudPacked")
    assert argument.count("@") == 1 and "]" not in argument


def test_an_empty_lidar_cloud_starts_no_bridge_for_it():
    nodes, _tools = launch_file.bridge_processes(_context(lidar_cloud=""))

    assert "parameter_bridge" not in [n.node_executable for n in nodes]


@pytest.mark.parametrize("name", ("/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist",
                                  "/lidar/points/points]", "/a b", "lidar/points"))
def test_the_launch_refuses_a_lidar_cloud_name_that_could_change_the_bridge(name):
    with pytest.raises(ValueError, match="lidar_cloud"):
        launch_file.cloud_bridge_argument(name)


def test_the_lidar_cloud_also_reaches_the_ros_name_the_sim_promises():
    # The sim's own bridge (config/gz_bridge.yaml, frozen) names Gazebo's LaserScan
    # topic for /lidar_points, so no cloud ever arrives there. A second one-way
    # bridge of this launch carries the cloud to that name.
    context = _context()
    nodes, _tools = launch_file.bridge_processes(context)
    bridge = _node(nodes, "web_lidar_points")

    assert context.launch_configurations["lidar_points"] == "/lidar_points"
    assert bridge.node_executable == "parameter_bridge"
    assert _remappings(bridge, context) == [("/lidar/points/points", "/lidar_points")]


def test_an_empty_lidar_points_starts_only_the_bridge_of_the_3d_viewer():
    nodes, _tools = launch_file.bridge_processes(_context(lidar_points=""))

    assert [n._Node__node_name for n in nodes if n.node_executable == "parameter_bridge"] == [
        "web_lidar_cloud"]


@pytest.mark.parametrize("name", ("lidar_points", "/cmd vel", "/a@b", "/a[b", "/a;b", "/"))
def test_the_launch_refuses_a_lidar_points_name_that_is_not_a_plain_ros_topic(name):
    with pytest.raises(ValueError, match="lidar_points"):
        launch_file.bridge_processes(_context(lidar_points=name))


def test_nav2_is_left_as_it_is_unless_the_launch_is_told_to():
    context = _context()
    _nodes, tools = launch_file.bridge_processes(context)

    assert context.launch_configurations["goal_angle_threshold"] == ""
    assert "goal_angle_threshold" not in tools


def test_the_goal_angle_threshold_is_set_on_the_controller_of_the_sim():
    # nav2_sim.yaml (frozen) lets MPPI turn toward the goal's yaw inside 1.0 m, an
    # arc the base cannot drive; the motion adapter turns it into a spin.
    context = _context(goal_angle_threshold="0.0")
    _nodes, tools = launch_file.bridge_processes(context)
    cmd = _command(tools["goal_angle_threshold"], context)

    assert str(launch_file.NAV_PARAM_TOOL) in cmd
    assert cmd[cmd.index("--node") + 1] == "/controller_server"
    assert cmd[cmd.index("--name") + 1] == "FollowPath.GoalAngleCritic.threshold_to_consider"
    assert cmd[cmd.index("--value") + 1] == "0.0"
    assert launch_file.NAV_PARAM_TOOL.is_file()


def test_no_map_name_is_made_up_unless_the_launch_is_told_to():
    context = _context()
    _nodes, tools = launch_file.bridge_processes(context)

    assert context.launch_configurations["sim_map_name"] == ""
    assert "sim_map_name" not in tools


def test_a_simulated_map_name_is_answered_under_the_name_given():
    context = _context(sim_map_name="ranger_sim")
    _nodes, tools = launch_file.bridge_processes(context)
    cmd = _command(tools["sim_map_name"], context)

    assert str(launch_file.SIM_MAP_NAME_TOOL) in cmd
    assert cmd[cmd.index("--name") + 1] == "ranger_sim"
    assert launch_file.SIM_MAP_NAME_TOOL.is_file()


def test_the_launch_starts_nothing_that_moves_the_robot():
    context = _context()
    nodes, tools = launch_file.bridge_processes(context)

    assert all(isinstance(n, Node) for n in nodes)
    assert sorted(n.node_executable for n in nodes) == [
        "parameter_bridge", "parameter_bridge", "republish", "republish", "rosapi_node",
        "rosbridge_websocket"]
    assert all(isinstance(t, ExecuteProcess) for t in tools.values())
    assert {name: Path(_command(tool, context)[1]).name for name, tool in tools.items()} == {
        "front_image": "web_image_relay.py", "wrist_image": "web_image_relay.py",
        "back_panel_image": "web_image_relay.py", "map": "web_map_relay.py"}
    assert len(launch_file.bridge_actions(context)) == len(nodes) + len(tools)


def test_the_relay_carries_the_costmap_to_the_map_topic_of_the_dashboard():
    context = _context()
    _nodes, tools = launch_file.bridge_processes(context)
    cmd = _command(tools["map"], context)

    assert str(launch_file.MAP_RELAY_TOOL) in cmd
    assert cmd[cmd.index("--source") + 1] == "/global_costmap/costmap"
    assert cmd[cmd.index("--target") + 1] == "/map"


def test_an_empty_map_source_starts_no_map_relay():
    _nodes, tools = launch_file.bridge_processes(_context(map_source=""))

    assert sorted(tools) == ["back_panel_image", "front_image", "wrist_image"]


def test_the_tools_the_launch_points_at_exist_in_the_source_tree():
    for tool in (launch_file.MAP_RELAY_TOOL, launch_file.IMAGE_RELAY_TOOL):
        assert tool.is_file()
        assert tool.parent == PKG / "tools"
