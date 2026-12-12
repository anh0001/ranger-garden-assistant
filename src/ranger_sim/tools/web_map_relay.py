#!/usr/bin/env python3
"""
Relay an occupancy grid to another topic, at most one message per period.

The web dashboard reads its map from /map; the sim has no /map, only Nav2's
rolling global costmap. launch/web_bridge.launch.py runs this tool to carry
one to the other:

  python3 web_map_relay.py --source /global_costmap/costmap --target /map

The grid is forwarded unchanged. Both ends are reliable and transient local:
the costmap publisher latches its grid, and a browser that connects late must
still get the last one. It publishes nothing but the grid.
"""

import argparse
import sys

DEFAULT_MIN_PERIOD = 2.0  # s; a 40 m costmap is a large message for a websocket


def parse_args(argv: list[str]) -> argparse.Namespace:
    """The relay's arguments; ValueError when the target is the source."""
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument("--source", required=True, help="OccupancyGrid topic to read.")
    parser.add_argument("--target", required=True, help="Topic to publish it on.")
    parser.add_argument("--min-period", type=float, default=DEFAULT_MIN_PERIOD,
                        help="Least time (s) between two forwarded messages.")
    args = parser.parse_args(argv)
    if args.min_period < 0.0:
        parser.error(f"--min-period must not be negative, got {args.min_period}")
    if args.source == args.target:
        raise ValueError(f"the target must differ from the source, both are {args.source!r}")
    return args


def due(last: float | None, now: float, min_period: float) -> bool:
    """Whether a message arriving at `now` is forwarded, given the last forwarded one."""
    return last is None or now - last >= min_period


def make_relay(source: str, target: str, min_period: float):
    """The relay node (rclpy is imported here, so the functions above load without ROS)."""
    from nav_msgs.msg import OccupancyGrid
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    class MapRelay(Node):
        def __init__(self) -> None:
            super().__init__("web_map_relay")
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self._last: float | None = None
            self._publisher = self.create_publisher(OccupancyGrid, target, latched)
            self._subscription = self.create_subscription(
                OccupancyGrid, source, self._forward, latched)
            self.get_logger().info(
                f"relaying {source} to {target}, at most one grid per {min_period} s")

        def _forward(self, grid: OccupancyGrid) -> None:
            now = self.get_clock().now().nanoseconds * 1e-9
            if self._last is not None and now < self._last:
                self._last = None  # the clock went back (sim restart)
            if due(self._last, now, min_period):
                self._last = now
                self._publisher.publish(grid)

    return MapRelay()


def main() -> None:
    import rclpy
    from rclpy.utilities import remove_ros_args

    args = parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init(args=sys.argv)
    node = make_relay(args.source, args.target, args.min_period)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
