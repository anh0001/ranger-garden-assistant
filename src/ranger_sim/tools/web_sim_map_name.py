#!/usr/bin/env python3
"""
Answer the web dashboard's question "which map is loaded?", in simulation only.

The BotBrain dashboard ties every saved place and waypoint route to the name
of the map the robot has loaded, which it asks of BotBrain's own mapping node
(/get_current_database, std_srvs/Trigger). The Gazebo sim has no such node, so
the Places and Waypoints panels stay empty and nothing can be saved.
launch/web_bridge.launch.py runs this tool when it is given sim_map_name:

  python3 web_sim_map_name.py --name ranger_sim

It offers that one service and answers with "<name>.db". It loads, saves and
changes no map. Never run it beside a real robot: the robot's own node offers
the service there.
"""

import argparse
import re
import sys

SERVICE = "/get_current_database"
PLAIN_NAME = re.compile(r"[A-Za-z0-9_-]+")


def parse_args(argv: list[str]) -> argparse.Namespace:
    """The tool's arguments; ValueError for a name that is not letters, digits, _ or -."""
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument("--name", required=True,
                        help="Map name to report: letters, digits, _ and - only.")
    parser.add_argument("--service", default=SERVICE, help="Trigger service to offer.")
    args = parser.parse_args(argv)
    if not PLAIN_NAME.fullmatch(args.name):
        raise ValueError(f"name must be letters, digits, _ or - only, got {args.name!r}")
    return args


def answer(name: str) -> dict:
    """The Trigger response: the map as the database file name the dashboard expects."""
    return {"success": True, "message": f"{name}.db"}


def make_server(args: argparse.Namespace):
    """The node that offers the service (imports ROS)."""
    from rclpy.node import Node
    from std_srvs.srv import Trigger

    class SimMapName(Node):
        def __init__(self) -> None:
            super().__init__("web_sim_map_name")
            self._answer = answer(args.name)
            self.create_service(Trigger, args.service, self._reply)
            self.get_logger().warn(
                f"answering {args.service} with the made-up map {self._answer['message']!r} "
                "(simulation only)")

        def _reply(self, _request, response):
            response.success = self._answer["success"]
            response.message = self._answer["message"]
            return response

    return SimMapName()


def main() -> None:
    import rclpy
    from rclpy.utilities import remove_ros_args

    args = parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init(args=sys.argv)
    node = make_server(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
