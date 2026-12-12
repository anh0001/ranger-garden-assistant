#!/usr/bin/env python3
"""
Publish a made-up battery state for the web dashboard, in simulation only.

The Gazebo sim has no battery. The BotBrain dashboard then shows 0 % and its
AI agent refuses every motion ("the robot's battery is at 0%").
launch/web_bridge.launch.py runs this tool when it is given sim_battery:

  python3 web_sim_battery.py --percent 100

It publishes sensor_msgs/BatteryState on /battery with a fixed percentage and
location "simulated". Never run it beside a real robot: a made-up reading
would hide a low battery.
"""

import argparse
import math
import sys

DISCHARGING = 2  # sensor_msgs/BatteryState POWER_SUPPLY_STATUS_DISCHARGING
LOCATION = "simulated"


def parse_args(argv: list[str]) -> argparse.Namespace:
    """The tool's arguments; ValueError for a percentage outside (0, 100] or a period <= 0."""
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument("--percent", type=float, required=True,
                        help="Battery level to report, above 0 and at most 100.")
    parser.add_argument("--topic", default="/battery", help="BatteryState topic to publish.")
    parser.add_argument("--period", type=float, default=1.0, help="Seconds between messages.")
    args = parser.parse_args(argv)
    if math.isnan(args.percent) or not 0.0 < args.percent <= 100.0:
        raise ValueError(f"percent must be above 0 and at most 100, got {args.percent}")
    if math.isnan(args.period) or args.period <= 0.0:
        raise ValueError(f"period must be positive, got {args.period}")
    return args


def battery_fields(percent: float) -> dict:
    """The BatteryState fields that are set; percentage is a fraction, as the message defines."""
    return {
        "percentage": percent / 100.0,
        "power_supply_status": DISCHARGING,
        "present": True,
        "location": LOCATION,
    }


def make_publisher(args: argparse.Namespace):
    """The node that publishes the made-up state every period (imports ROS)."""
    from rclpy.node import Node
    from sensor_msgs.msg import BatteryState

    class SimBattery(Node):
        def __init__(self) -> None:
            super().__init__("web_sim_battery")
            self._fields = battery_fields(args.percent)
            self._publisher = self.create_publisher(BatteryState, args.topic, 1)
            self.create_timer(args.period, self._publish)
            self.get_logger().warn(
                f"publishing a made-up battery of {args.percent:g} % on {args.topic} "
                "(simulation only)")

        def _publish(self) -> None:
            message = BatteryState(**self._fields)
            message.header.stamp = self.get_clock().now().to_msg()
            self._publisher.publish(message)

    return SimBattery()


def main() -> None:
    import rclpy
    from rclpy.utilities import remove_ros_args

    args = parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init(args=sys.argv)
    node = make_publisher(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
