#!/usr/bin/env python3
"""
Set one number parameter on one running node, once, for the simulation.

config/nav2_sim.yaml lets MPPI's GoalAngleCritic act within 1.0 m of the goal
(threshold_to_consider). There MPPI turns toward the goal's yaw while it still
drives, an arc tighter than the base's 0.476 m minimum turn radius; the motion
adapter makes that a spin in place and the robot stops short of the goal
("Failed to make progress"). That file is in the frozen code manifest of R026,
so launch/web_bridge.launch.py runs this tool when it is given
goal_angle_threshold:

  python3 web_nav_param.py --node /controller_server \\
      --name FollowPath.GoalAngleCritic.threshold_to_consider --value 0.0

It waits for the node, sets the parameter, reports the answer and exits. The
value lasts until that node restarts. It publishes no command and sends no goal.
"""

import argparse
import math
import re
import sys

PLAIN_NODE = re.compile(r"(/[A-Za-z0-9_]+)+")
PLAIN_PARAMETER = re.compile(r"[A-Za-z0-9_]+(\.[A-Za-z0-9_]+)*")
MAX_VALUE = 100.0
WAIT_LOG_S = 10.0


def parse_args(argv: list[str]) -> argparse.Namespace:
    """The tool's arguments; ValueError for a node, name or value outside the plain forms."""
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument("--node", required=True, help="Absolute node name.")
    parser.add_argument("--name", required=True, help="Parameter name.")
    parser.add_argument("--value", required=True,
                        help=f"Number from 0 to {MAX_VALUE:g}.")
    args = parser.parse_args(argv)
    if not PLAIN_NODE.fullmatch(args.node):
        raise ValueError(f"node must be an absolute plain node name, got {args.node!r}")
    if not PLAIN_PARAMETER.fullmatch(args.name):
        raise ValueError(f"name must be a plain parameter name, got {args.name!r}")
    try:
        value = float(args.value)
    except ValueError:
        value = math.nan
    if not (math.isfinite(value) and 0.0 <= value <= MAX_VALUE):
        raise ValueError(f"value must be a number from 0 to {MAX_VALUE:g}, got {args.value!r}")
    args.value = value
    return args


def service_name(node: str) -> str:
    """The set_parameters service of the node."""
    return f"{node}/set_parameters"


def outcome(results: list[tuple[bool, str]]) -> tuple[bool, str]:
    """(accepted, reason) from the (successful, reason) pairs the node answered with."""
    if not results:
        return False, "the node answered with no result"
    return results[0]


def set_once(args: argparse.Namespace) -> bool:
    """Wait for the node, set the parameter, log the answer (imports ROS)."""
    import rclpy
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import SetParameters

    node = rclpy.create_node("web_nav_param")
    try:
        client = node.create_client(SetParameters, service_name(args.node))
        while not client.wait_for_service(timeout_sec=WAIT_LOG_S):
            node.get_logger().info(f"waiting for {service_name(args.node)}")
        request = SetParameters.Request(parameters=[Parameter(
            name=args.name,
            value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=args.value))])
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future)
        accepted, reason = outcome(
            [(r.successful, r.reason) for r in future.result().results])
        if accepted:
            node.get_logger().warn(
                f"{args.node}: {args.name} set to {args.value} (simulation only; "
                "lasts until that node restarts)")
        else:
            node.get_logger().error(f"{args.node} refused {args.name}={args.value}: {reason}")
        return accepted
    finally:
        node.destroy_node()


def main() -> None:
    import rclpy
    from rclpy.utilities import remove_ros_args

    args = parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init(args=sys.argv)
    try:
        accepted = set_once(args)
    except KeyboardInterrupt:
        accepted = False
    finally:
        rclpy.try_shutdown()
    sys.exit(0 if accepted else 1)


if __name__ == "__main__":
    main()
