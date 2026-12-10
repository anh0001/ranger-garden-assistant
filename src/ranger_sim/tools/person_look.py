#!/usr/bin/env python3
"""
Take still frames of a person model in a running sim: no episode, nothing moves the robot.

Started by launch/person_look.launch.py, which spawns the body under the
name scripts/person_proxy.py moves, the hand marker and the cameras. This
tool puts the body and the hand, through /world/<world>/set_pose, into the
three poses an episode shows:

  facing0_rest       as spawned, the hand marker on the lap
  facing0_extended   the hand marker at its extended position
  turned_extended    the body turned by --turn, the hand with it

and after each saves one frame per camera as
<output-dir>/<label>_<step>_<camera>.png. When the base lidar publishes, the
scan of each step is saved next to them as <label>_<step>_scan.json, for a
look at what the lidar returns with this body; that is one static reading,
not a run of the scan check.

Simulation only: it calls one Gazebo service and reads image and scan
topics. It publishes nothing and commands no joint, base or CAN bus.
"""

import argparse
import importlib.util
import json
import math
from pathlib import Path
import sys
import time
from typing import NamedTuple, Optional, Sequence

import numpy as np

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
HAND_SIDES = {"left": 1.0, "right": -1.0}
PERSON_MODEL, HAND_MODEL = "person_proxy", "person_hand"  # launch/handover_common.py
DEFAULT_TURN_RAD = 0.8  # the facing change of the R054 videos
SETTLE_SEC = 1.5        # wall time between a pose request and the frames kept
STEP_TIMEOUT_SEC = 60.0
SCAN_WAIT_SEC = 5.0  # for a lidar reading newer than the pose, after the frames
SERVICE_TIMEOUT_SEC = 120.0  # the bringup starts paused and unpauses late
RGB_CHANNELS = 3

Point2 = tuple[float, float]
Point3 = tuple[float, float, float]


def _load_script(name: str):
    spec = importlib.util.spec_from_file_location(name, SCRIPTS / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules.setdefault(name, module)
    spec.loader.exec_module(module)
    return module


_person = _load_script("handover_person")
HAND_REST, HAND_EXTENDED = tuple(_person.HAND_REST), tuple(_person.HAND_EXTENDED)
PERSON_XY = tuple(_person.PERSON_XY)


class LookStep(NamedTuple):
    label: str
    yaw: float    # of the body, rad
    hand: Point3  # world position of the hand marker


def hand_world(person_xy: Point2, yaw: float, offset: Sequence[float], hand_side: str) -> Point3:
    """World position of the hand: `offset` is forward, to the hand's side, world z."""
    if hand_side not in HAND_SIDES:
        raise ValueError(f"hand_side must be one of {sorted(HAND_SIDES)}, got {hand_side!r}")
    forward, lateral = offset[0], offset[1] * HAND_SIDES[hand_side]
    return (person_xy[0] + forward * math.cos(yaw) - lateral * math.sin(yaw),
            person_xy[1] + forward * math.sin(yaw) + lateral * math.cos(yaw),
            offset[2])


def look_steps(person_xy: Point2, turn: float, hand_side: str) -> tuple[LookStep, ...]:
    """The poses of one look: at rest, the hand extended, then turned with the hand."""
    def step(label: str, yaw: float, offset: Sequence[float]) -> LookStep:
        return LookStep(label, yaw, hand_world(person_xy, yaw, offset, hand_side))
    return (step("facing0_rest", 0.0, HAND_REST),
            step("facing0_extended", 0.0, HAND_EXTENDED),
            step("turned_extended", turn, HAND_EXTENDED))


def frame_path(output_dir: Path, label: str, step: str, camera: str) -> Path:
    """Where the frame of `camera` at `step` goes."""
    return Path(output_dir) / f"{label}_{step}_{camera}.png"


def image_to_bgr(message) -> np.ndarray:
    """The pixels of an rgb8 sensor_msgs/Image, in OpenCV's channel order."""
    if message.encoding != "rgb8":
        raise ValueError(f"image encoding {message.encoding!r} is not rgb8")
    rows = np.frombuffer(bytes(message.data), dtype=np.uint8).reshape(message.height, message.step)
    pixels = rows[:, :message.width * RGB_CHANNELS].reshape(message.height, message.width,
                                                            RGB_CHANNELS)
    return pixels[:, :, ::-1].copy()


def parse_cameras(entries: Sequence[str]) -> dict[str, str]:
    """{camera name: image topic} from `name=topic` entries."""
    cameras = {}
    for entry in entries:
        name, separator, topic = entry.partition("=")
        if not separator or not name or not topic:
            raise ValueError(f"camera {entry!r} is not name=topic")
        cameras[name] = topic
    return cameras


def scan_record(message) -> dict:
    """The fields of a sensor_msgs/LaserScan that scripts/handover_scan.py reads."""
    return {"ranges": [None if not math.isfinite(r) else round(float(r), 4)
                       for r in message.ranges],
            "angle_min": float(message.angle_min),
            "angle_increment": float(message.angle_increment),
            "range_min": float(message.range_min), "range_max": float(message.range_max),
            "frame_id": message.header.frame_id}


class _Latest:
    """The newest message of a topic and when it arrived (wall clock)."""

    def __init__(self) -> None:
        self.message, self.at = None, 0.0

    def __call__(self, message) -> None:
        self.message, self.at = message, time.monotonic()


def _spin_until(node, done, timeout: float) -> bool:
    import rclpy

    deadline = time.monotonic() + timeout
    while rclpy.ok() and time.monotonic() < deadline:
        if done():
            return True
        rclpy.spin_once(node, timeout_sec=0.1)
    return done()


def _set_pose(node, client, name: str, xyz: Point3, yaw: float) -> None:
    from ros_gz_interfaces.msg import Entity
    from ros_gz_interfaces.srv import SetEntityPose

    request = SetEntityPose.Request()
    request.entity.name, request.entity.type = name, Entity.MODEL
    pose = request.pose
    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in xyz)
    pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    future = client.call_async(request)
    if not _spin_until(node, future.done, STEP_TIMEOUT_SEC) or not future.result().success:
        raise RuntimeError(f"set_pose of {name} was not confirmed")


def run(args: argparse.Namespace) -> int:
    import cv2
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from ros_gz_interfaces.srv import SetEntityPose
    from sensor_msgs.msg import Image, LaserScan

    cameras = parse_cameras(args.cameras)
    person_xy = (args.person_x, args.person_y)
    steps = look_steps(person_xy, args.turn, args.hand_side)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node("person_look")
    try:
        images = {name: _Latest() for name in cameras}
        for name, topic in cameras.items():
            node.create_subscription(Image, topic, images[name], qos_profile_sensor_data)
        scan = _Latest()
        node.create_subscription(LaserScan, args.scan_topic, scan, qos_profile_sensor_data)
        client = node.create_client(SetEntityPose, f"/world/{args.world}/set_pose")
        if not _spin_until(node, client.service_is_ready, SERVICE_TIMEOUT_SEC):
            raise RuntimeError(f"{client.srv_name} not available: is the sim running?")
        for step in steps:
            _set_pose(node, client, PERSON_MODEL, (*person_xy, 0.0), step.yaw)
            _set_pose(node, client, HAND_MODEL, step.hand, 0.0)
            kept_after = time.monotonic() + SETTLE_SEC
            if not _spin_until(node, lambda: all(i.at > kept_after for i in images.values()),
                               STEP_TIMEOUT_SEC):
                late = sorted(name for name, i in images.items() if i.at <= kept_after)
                raise RuntimeError(f"{step.label}: no frame from {', '.join(late)}")
            for name, latest in images.items():
                path = frame_path(args.output_dir, args.label, step.label, name)
                if not cv2.imwrite(str(path), image_to_bgr(latest.message)):
                    raise RuntimeError(f"could not write {path}")
                node.get_logger().info(f"saved {path}")
            if _spin_until(node, lambda: scan.at > kept_after, SCAN_WAIT_SEC):
                path = args.output_dir / f"{args.label}_{step.label}_scan.json"
                path.write_text(json.dumps(scan_record(scan.message)))
                node.get_logger().info(f"saved {path}")
            else:
                node.get_logger().warning(f"{step.label}: no scan on {args.scan_topic} within "
                                          f"{SCAN_WAIT_SEC:.0f} s of the frames, none saved")
    except RuntimeError as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0].strip())
    parser.add_argument("--world", required=True)
    parser.add_argument("--person-x", type=float, default=PERSON_XY[0])
    parser.add_argument("--person-y", type=float, default=PERSON_XY[1])
    parser.add_argument("--turn", type=float, default=DEFAULT_TURN_RAD)
    parser.add_argument("--hand-side", choices=sorted(HAND_SIDES), default="left")
    parser.add_argument("--label", required=True, help="first part of every file name")
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--scan-topic", default="/scan")
    parser.add_argument("--cameras", nargs="+", required=True, metavar="NAME=TOPIC")
    return run(parser.parse_args(argv))


if __name__ == "__main__":
    sys.exit(main())
