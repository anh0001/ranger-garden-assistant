#!/usr/bin/env python3
"""
Relay a compressed image to another topic with the format field the web dashboard draws.

`image_transport republish raw compressed` writes the format as
"rgb8; jpeg compressed bgr8". The BotBrain dashboard draws a frame only when
the format is exactly "jpeg" (frontend/src/components/ros-camera-img.tsx).
launch/web_bridge.launch.py runs this tool behind each republisher:

  python3 web_image_relay.py --source /web_bridge/front/compressed --target /compressed_camera

The JPEG bytes and the header are forwarded unchanged; only the format field
is rewritten. It publishes nothing but the image.
"""

import argparse
import sys

DASHBOARD_FORMAT = "jpeg"


def parse_args(argv: list[str]) -> argparse.Namespace:
    """The relay's arguments; ValueError when the target is the source."""
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument("--source", required=True, help="CompressedImage topic to read.")
    parser.add_argument("--target", required=True, help="Topic to publish it on.")
    args = parser.parse_args(argv)
    if args.source == args.target:
        raise ValueError(f"the target must differ from the source, both are {args.source!r}")
    return args


def dashboard_format(written: str) -> str:
    """The format field for the dashboard; ValueError for an image that is not a JPEG."""
    words = written.lower().replace(";", " ").split()
    if "jpeg" in words or "jpg" in words:
        return DASHBOARD_FORMAT
    raise ValueError(f"the dashboard draws only JPEG images, got format {written!r}")


def make_relay(source: str, target: str):
    """The relay node (rclpy is imported here, so the functions above load without ROS)."""
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage

    class ImageRelay(Node):
        def __init__(self) -> None:
            super().__init__("web_image_relay")
            self._refused: str | None = None
            self._publisher = self.create_publisher(CompressedImage, target, 1)
            self._subscription = self.create_subscription(
                CompressedImage, source, self._forward, qos_profile_sensor_data)
            self.get_logger().info(
                f"relaying {source} to {target} with format {DASHBOARD_FORMAT!r}")

        def _forward(self, image: CompressedImage) -> None:
            try:
                written = dashboard_format(image.format)
            except ValueError as error:
                if self._refused != image.format:  # once per format, not once per frame
                    self._refused = image.format
                    self.get_logger().error(f"not relayed: {error}")
                return
            self._publisher.publish(
                CompressedImage(header=image.header, format=written, data=image.data))

    return ImageRelay()


def main() -> None:
    import rclpy
    from rclpy.utilities import remove_ros_args

    args = parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init(args=sys.argv)
    node = make_relay(args.source, args.target)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
