#!/usr/bin/env python3
"""
Scripted seated person of the handover study (docs/sim_handover_baseline.md).

A stand-in, not a human model: it sits on ChairA_01_001, turns, extends a
hand and takes the object by script, and publishes its state twice at
`rate` (node clock), all in odom:

  /person/ground_truth/{body_pose,hand_pose,hand_extended,take,occupied}
      PoseStamped, PoseStamped, Bool, Bool, Bool: the script's state. Only
      handover_recorder reads it (metrics).
  /person/measured/{body_pose,hand_pose,hand_extended,take,occupied}
      the same sample through the fault injector (`faults`): what
      handover_baseline and handover_safety see. Not latched: a dropout
      must look like silence to a late subscriber too.
  /person/fault_active (String, latched, on change)
      the windowed faults active now (dropout, stale, jump; a late bias), or empty.

PersonScript (pure, seeded): faces start_facing until the robot's footprint
was farther than turn_distance from the torso axis, then facing_yaw. Once
turned, when the robot's base has stood within notice_distance, slower
than still_speed, for still_sec, and hand_extends: after a delay
drawn from reaction_delay the hand moves at hand_speed to its extended
position. When the TCP has been within take_reach of the shoulder and
still for still_sec, after a second delay from the same range the hand
moves to the TCP and `take` turns true on contact. After the object
detaches the hand returns to rest and the object is moved once to
taken_object_pose (the person put it down). facing_change is added to the
facing facing_change_delay after the robot first stood still nearby; or, with
facing_change_at (Stage 4, the exogenous turn; negative: unset), that long after
the baseline's AWAY phase ended (/handover_baseline/phase), whatever the robot
does afterwards.

FaultInjector (pure): `faults` = [bias_x, bias_y, noise_std, dropout_start,
dropout_sec, stale_start, stale_sec, latency_sec, jump_at, jump_x, jump_y,
trigger_distance]. The injector arms once the ground-truth base-to-torso
distance has been at least trigger_distance (0: at once); bias and noise
apply from then on, and window times count from the moment that distance
next drops below trigger_distance. Twelve zeros: the measured
sample is the ground-truth sample. With fault_phase set (Stage 0.5, late
faults) trigger_distance is ignored: the injector arms and triggers at the
first sample after /handover_baseline/phase showed that phase (APPROACH:
the standoff is chosen and the robot stands at its pre-standoff), and the
bias then grows from 0 over bias_ramp_sec (a drift; a jump stays a step).

The models person_proxy and person_hand (models/*.sdf, spawned by the
launch) follow the script through /world/<world_name>/set_pose, called
asynchronously, never waited for in the timer.

PersonScript and FaultInjector are pure (no rclpy) and live in
handover_person.py, loaded by path; their public names are re-exported here.

Simulation only: nothing here commands the robot or reaches a CAN bus.
"""

import importlib.util
import math
from pathlib import Path
from typing import Optional

from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener


def _load_person():
    # resolve(): with --symlink-install this file is a link into the source tree.
    path = Path(__file__).resolve().with_name("handover_person.py")
    spec = importlib.util.spec_from_file_location("handover_person", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


# The script and the fault injector live in handover_person.py; its public names are
# person_proxy's too, and its core is this node's (one PersonState class).
_person = _load_person()
core = _person.core
PersonState, Point2, Point3 = core.PersonState, core.Point2, core.Point3
RobotView, ScriptSettings = _person.RobotView, _person.ScriptSettings
check_delay = _person.check_delay
PersonScript, Faults, parse_faults = _person.PersonScript, _person.Faults, _person.parse_faults
FaultInjector = _person.FaultInjector
RATE_HZ, START_FACING_RAD = _person.RATE_HZ, _person.START_FACING_RAD
TURN_DISTANCE_M, NOTICE_DISTANCE_M = _person.TURN_DISTANCE_M, _person.NOTICE_DISTANCE_M
STILL_SPEED_MPS, STILL_SEC = _person.STILL_SPEED_MPS, _person.STILL_SEC
HAND_SPEED_MPS = _person.HAND_SPEED_MPS
HAND_REST, HAND_EXTENDED = _person.HAND_REST, _person.HAND_EXTENDED
TAKE_REACH_M, SHOULDER_HEIGHT_M = _person.TAKE_REACH_M, _person.SHOULDER_HEIGHT_M
SEAT_HEIGHT_M, FACING_CHANGE_DELAY_SEC = _person.SEAT_HEIGHT_M, _person.FACING_CHANGE_DELAY_SEC
FACING_CHANGE_AT_UNSET = -1.0  # facing_change_at's default: the old trigger
TAKEN_OBJECT_POSE, BIAS_RAMP_SEC = _person.TAKEN_OBJECT_POSE, _person.BIAS_RAMP_SEC
PERSON_XY, REACTION_DELAY = _person.PERSON_XY, _person.REACTION_DELAY
FAULT_FIELDS, NON_NEGATIVE_FAULTS = _person.FAULT_FIELDS, _person.NON_NEGATIVE_FAULTS
HAND_SIDES, CONTACT_M, TIME_EPS_SEC = _person.HAND_SIDES, _person.CONTACT_M, _person.TIME_EPS_SEC
EXTEND_PROB_IDLE, EXTEND_PROB_OCCUPIED = _person.EXTEND_PROB_IDLE, _person.EXTEND_PROB_OCCUPIED
check_probability, draw_extends = _person.check_probability, _person.draw_extends
PHASE_TOPIC = "/handover_baseline/phase"
MOVED_M = 0.001  # a model is re-posed only when it moved this far
FACING_MOVED_RAD = 0.005
GROUND_TRUTH, MEASURED = "/person/ground_truth", "/person/measured"
ODOM_FRAME, TCP_FRAME = "odom", "piper_tcp"
LATCHED_QOS = QoSProfile(
    depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE
)


# ---- node ------------------------------------------------------------------------------


def _stamp(seconds: float) -> TimeMsg:
    sec = math.floor(seconds)
    nanosec = int(round((seconds - sec) * 1e9))
    if nanosec >= 1_000_000_000:
        sec, nanosec = sec + 1, nanosec - 1_000_000_000
    return TimeMsg(sec=int(sec), nanosec=nanosec)


def _yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PersonProxy(Node):
    """Publish the scripted person, measured and true, and move its Gazebo models."""

    def __init__(self, **kwargs) -> None:
        super().__init__("person_proxy", **kwargs)
        period = self._declare_parameters()
        self._odom: Optional[tuple[core.Pose2D, float]] = None  # (pose, linear speed)
        self._detached = False
        self._tcp_last: Optional[tuple[Point3, float]] = None
        self._sent: dict[str, tuple] = {}  # model -> last (world xyz, yaw) sent
        self._pending: dict[str, object] = {}  # model -> future of the last set_pose
        self._fault_active: Optional[str] = None
        self._phase: Optional[str] = None  # the baseline's latest phase (fault_phase)
        self._object_moved = False
        self._warned = {"set_pose": False}
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._pubs = {
            prefix: {
                "body_pose": self.create_publisher(PoseStamped, f"{prefix}/body_pose", 10),
                "hand_pose": self.create_publisher(PoseStamped, f"{prefix}/hand_pose", 10),
                "hand_extended": self.create_publisher(Bool, f"{prefix}/hand_extended", 10),
                "take": self.create_publisher(Bool, f"{prefix}/take", 10),
                "occupied": self.create_publisher(Bool, f"{prefix}/occupied", 10),
            }
            for prefix in (GROUND_TRUTH, MEASURED)
        }
        self._fault_pub = self.create_publisher(String, "/person/fault_active", LATCHED_QOS)
        self._pose_client = self.create_client(SetEntityPose, f"/world/{self._world}/set_pose")
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(String, f"/grasp/{self._object}/state", self._on_grasp, 10)
        self.create_subscription(String, PHASE_TOPIC, self._on_phase, LATCHED_QOS)
        self._timer = self.create_timer(period, self._tick)
        self.get_logger().info(
            f"Person proxy at ({self._settings.x:.3f}, {self._settings.y:.3f}), facing "
            f"{math.degrees(self._settings.facing_yaw):.0f} deg once turned, "
            f"{'extends' if self._script.extends else 'never extends'} the "
            f"{'left' if self._settings.hand_side > 0 else 'right'} hand"
        )

    def _declare_parameters(self) -> float:
        """Declare and check the parameters; returns the timer period (s)."""
        p = self.declare_parameter
        shared = {key: p(key, value).value for key, value in core.SHARED_DEFAULTS.items()}
        cfg = core.config_from_parameters(shared)
        positive = {
            "rate": p("rate", RATE_HZ).value,
            "turn_distance": p("turn_distance", TURN_DISTANCE_M).value,
            "notice_distance": p("notice_distance", NOTICE_DISTANCE_M).value,
            "still_speed": p("still_speed", STILL_SPEED_MPS).value,
            "still_sec": p("still_sec", STILL_SEC).value,
            "hand_speed": p("hand_speed", HAND_SPEED_MPS).value,
            "take_reach": p("take_reach", TAKE_REACH_M).value,
            "shoulder_height": p("shoulder_height", SHOULDER_HEIGHT_M).value,
            "seat_height": p("seat_height", SEAT_HEIGHT_M).value,
        }
        for name, value in positive.items():
            if not value > 0.0:
                raise ValueError(f"{name} must be positive, got {value}")
        triples = {name: [float(v) for v in p(name, default).value] for name, default in (
            ("hand_rest", HAND_REST), ("hand_extended", HAND_EXTENDED),
            ("taken_object_pose", TAKEN_OBJECT_POSE))}
        for name, values in triples.items():
            if len(values) != 3 or not all(map(math.isfinite, values)):
                raise ValueError(f"{name} must be 3 finite values, got {values}")
        self._settings = self._script_settings(positive, triples, cfg.footprint)
        self._seat_z = positive["seat_height"] + core.ODOM_Z_OFFSET_M
        self._taken_pose = tuple(triples["taken_object_pose"])
        self._world = p("world_name", "small_house").value
        self._object = p("object_name", "vitamin_bottle").value
        seed = p("seed", 0).value
        self._script = PersonScript(self._settings, seed)
        self._injector = self._declare_faults(seed)
        return 1.0 / positive["rate"]

    def _script_settings(self, positive: dict, triples: dict,
                         footprint: core.Rect) -> ScriptSettings:
        """Declare and check the episode's person parameters; return the script's settings."""
        p = self.declare_parameter
        side = p("hand_side", "left").value
        if side not in HAND_SIDES:
            raise ValueError(f"hand_side must be one of {sorted(HAND_SIDES)}, got '{side}'")
        facing_change_delay = p("facing_change_delay", FACING_CHANGE_DELAY_SEC).value
        if facing_change_delay < 0.0:
            raise ValueError(
                f"facing_change_delay must not be negative, got {facing_change_delay}")
        facing_change_at = float(p("facing_change_at", FACING_CHANGE_AT_UNSET).value)
        if not math.isfinite(facing_change_at):
            raise ValueError(f"facing_change_at must be finite, got {facing_change_at}")
        return ScriptSettings(
            x=p("person_x", PERSON_XY[0]).value, y=p("person_y", PERSON_XY[1]).value,
            start_facing=p("start_facing", START_FACING_RAD).value,
            facing_yaw=p("facing_yaw", 0.0).value,
            facing_change=p("facing_change", 0.0).value,
            facing_change_delay=facing_change_delay,
            hand_side=HAND_SIDES[side], hand_extends=p("hand_extends", True).value,
            reaction_delay=check_delay(p("reaction_delay", REACTION_DELAY).value),
            turn_distance=positive["turn_distance"],
            notice_distance=positive["notice_distance"], still_speed=positive["still_speed"],
            still_sec=positive["still_sec"], hand_speed=positive["hand_speed"],
            hand_rest=tuple(triples["hand_rest"]),
            hand_extended=tuple(triples["hand_extended"]),
            take_reach=positive["take_reach"], shoulder_height=positive["shoulder_height"],
            footprint=footprint,
            occupied=p("occupied", False).value,
            extend_from_occupied=p("extend_from_occupied", False).value,
            extend_prob_idle=check_probability(
                "extend_prob_idle", p("extend_prob_idle", EXTEND_PROB_IDLE).value),
            extend_prob_occupied=check_probability(
                "extend_prob_occupied", p("extend_prob_occupied", EXTEND_PROB_OCCUPIED).value),
            facing_change_at=facing_change_at if facing_change_at >= 0.0 else None,
        )

    def _declare_faults(self, seed: int) -> FaultInjector:
        """Declare and check the fault parameters; return the injector."""
        p = self.declare_parameter
        faults = parse_faults(p("faults", [0.0] * len(FAULT_FIELDS)).value)
        phase = p("fault_phase", "").value
        core.check_choice("fault_phase", phase, ("",) + core.PHASES)
        ramp = p("bias_ramp_sec", BIAS_RAMP_SEC).value
        if not (math.isfinite(ramp) and ramp >= 0.0):
            raise ValueError(f"bias_ramp_sec must not be negative, got {ramp}")
        error = p("occupied_error_prob", 0.0).value
        # A second stream from the same seed: the delays do not depend on the faults.
        return FaultInjector(faults, seed + 1, phase, ramp, error)

    def _now(self) -> float:
        """Node clock (sim time in the sim) in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    def _warn_once(self, key: str, active: bool, text: str) -> None:
        """Warn when degraded state `key` begins; re-arm once it ends."""
        if active and not self._warned[key]:
            self.get_logger().warn(text)
        self._warned[key] = active

    # ---- inputs ----------------------------------------------------------------------
    def _on_odom(self, msg: Odometry) -> None:
        pose = msg.pose.pose
        base = (pose.position.x, pose.position.y, _yaw_of(pose.orientation))
        twist = msg.twist.twist.linear
        speed = math.hypot(twist.x, twist.y)
        if all(map(math.isfinite, (*base, speed))):
            self._odom = (base, speed)

    def _on_grasp(self, msg: String) -> None:
        self._detached = msg.data == "detached"

    def _on_phase(self, msg: String) -> None:
        self._phase = msg.data

    def _tcp(self, now: float) -> tuple[Optional[Point3], float]:
        """TCP in odom from TF and its speed since the last tick; (None, inf) without TF."""
        try:
            transform = self._tf_buffer.lookup_transform(ODOM_FRAME, TCP_FRAME, Time())
        except TransformException:
            return None, math.inf
        t = transform.transform.translation
        tcp = (t.x, t.y, t.z)
        speed = math.inf
        if self._tcp_last is not None and now > self._tcp_last[1]:
            speed = math.dist(tcp, self._tcp_last[0]) / (now - self._tcp_last[1])
        self._tcp_last = (tcp, now)
        return tcp, speed

    def _robot_view(self, now: float) -> RobotView:
        tcp, tcp_speed = self._tcp(now)
        base, speed = self._odom if self._odom is not None else (None, math.inf)
        return RobotView(base, speed, tcp, tcp_speed, self._detached)

    # ---- outputs ---------------------------------------------------------------------
    def _publish(self, prefix: str, sample: PersonState) -> None:
        pubs = self._pubs[prefix]
        stamp = _stamp(sample.stamp_sec)
        body = PoseStamped()
        body.header.frame_id, body.header.stamp = ODOM_FRAME, stamp
        body.pose.position.x, body.pose.position.y = float(sample.x), float(sample.y)
        body.pose.position.z = self._seat_z
        body.pose.orientation.z = math.sin(sample.facing / 2)
        body.pose.orientation.w = math.cos(sample.facing / 2)
        hand = PoseStamped()
        hand.header.frame_id, hand.header.stamp = ODOM_FRAME, stamp
        hand.pose.position.x, hand.pose.position.y, hand.pose.position.z = (
            float(v) for v in sample.hand)
        hand.pose.orientation.w = 1.0
        pubs["body_pose"].publish(body)
        pubs["hand_pose"].publish(hand)
        pubs["hand_extended"].publish(Bool(data=bool(sample.hand_extended)))
        pubs["take"].publish(Bool(data=bool(sample.take)))
        pubs["occupied"].publish(Bool(data=bool(sample.occupied)))

    def _set_pose(self, name: str, xyz_world: Point3, yaw: float) -> bool:
        """Ask Gazebo to place model `name` unless the last request is still out; True if sent."""
        pending = self._pending.get(name)
        if pending is not None and not pending.done():
            return False
        ready = self._pose_client.service_is_ready()
        self._warn_once("set_pose", not ready,
                        f"{self._pose_client.srv_name} not available: models not moved")
        if not ready:
            return False
        request = SetEntityPose.Request()
        request.entity.name, request.entity.type = name, Entity.MODEL
        pose: Pose = request.pose
        pose.position.x, pose.position.y, pose.position.z = (float(v) for v in xyz_world)
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self._pending[name] = self._pose_client.call_async(request)
        self._sent[name] = (tuple(xyz_world), yaw)
        return True

    def _move_models(self, sample: PersonState) -> None:
        hand_world = (sample.hand[0], sample.hand[1], sample.hand[2] - core.ODOM_Z_OFFSET_M)
        last = self._sent.get("person_hand")
        if last is None or math.dist(last[0], hand_world) > MOVED_M:
            self._set_pose("person_hand", hand_world, 0.0)
        last = self._sent.get("person_proxy")
        if last is None or abs(core.wrap_angle(last[1] - sample.facing)) > FACING_MOVED_RAD:
            self._set_pose("person_proxy", (sample.x, sample.y, 0.0), sample.facing)
        if self._script.taken and self._detached and not self._object_moved:
            self._object_moved = self._set_pose(self._object, self._taken_pose, 0.0)
            if self._object_moved:
                self.get_logger().info(f"{self._object} taken: put down on the table")

    def _tick(self) -> None:
        now = self._now()
        robot = self._robot_view(now)
        truth = self._script.step(now, robot, self._phase)  # the phase: the exogenous turn
        self._publish(GROUND_TRUTH, truth)
        distance = (math.inf if robot.base is None
                    else math.hypot(robot.base[0] - truth.x, robot.base[1] - truth.y))
        measured = self._injector.step(truth, now, distance, self._phase)
        if measured is not None:
            self._publish(MEASURED, measured)
        active = self._injector.active(now)
        if active != self._fault_active:
            self._fault_active = active
            self._fault_pub.publish(String(data=active))
            if active:
                self.get_logger().warn(f"fault active: {active}")
        self._move_models(truth)


SPIN_PERIOD_SEC = 0.1


def main() -> None:
    """Run person_proxy until Ctrl-C / SIGTERM."""
    # SIGINT / SIGTERM only set a flag (handover_core.run_until_signal).
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = PersonProxy()
    try:
        core.run_until_signal(lambda: rclpy.spin_once(node, timeout_sec=SPIN_PERIOD_SEC),
                              rclpy.ok)
    except ExternalShutdownException:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
