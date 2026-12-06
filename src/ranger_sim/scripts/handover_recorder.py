#!/usr/bin/env python3
"""
Ground-truth metrics of one handover episode, one CSV row (docs/sim_handover_baseline.md).

Reads only ground truth: /person/ground_truth/{body_pose,hand_pose,take},
/odom, TF odom -> piper_tcp, /grasp/<object_name>/state, plus the episode's
/handover_baseline/phase, /handover_safety/state, /person/fault_active and
the table place pose the baseline asked for
(/handover_safety/place_target_request). It never reads /person/measured/*.

The window opens at the first TRANSIT phase and closes at DONE: / FAILED:
(or at shutdown: outcome `aborted`; an episode that fails before TRANSIT
gives a row without metrics); every 1 / rate s of the node clock
(sim time) it integrates:

  viol_contact_sec        footprint -> person capsule <= 0
  viol_stop_distance_sec  that clearance < stop_distance while the base is
                          faster than moving_speed
  viol_height_cap_sec     TCP z > tcp_height_cap
  viol_release            1 when the object detached with neither a take nor
                          the TCP within place_tolerance of the place pose
  time_outside_35/70_sec  TRANSIT or APPROACH, base within view_radius of
                          the torso axis, |bearing| > view_comfort / view_limit
  max_closing_speed_mps   fastest decrease of the torso axis -> footprint
                          distance (the standoff distance) under closing_radius
  min_clearance_m, person_reach_m (hand rest -> hand at the take),
  waiting_sec (WAIT), duration_sec, rechoices (TRANSIT entries - 1),
  safety_stops (OK -> STOP edges), fault_stop_latency_sec (first fault
  edge -> the base slower than moving_speed for STILL_HOLD_SEC; counted only
  if the base moved at or after the edge, else 0), fault_motion_sec (time
  the base moved while a fault was active, after that first stop)

Stage 0.5 appends: the episode's rule_version, repetition, attempt,
fault_phase, scan_check (node parameters); failed_step (the text after
FAILED:); approach_sec (the in-view times' denominator: TRANSIT or APPROACH
within view_radius); max_speed_near/far_mps (fastest footprint corner,
linear speed + |wz| x corner radius from /odom: an upper bound) and
max_closing_near/far_mps (the closing speed over steps of at least half the
timer period), near = clearance under ramp_near, far = ramp_near to
ramp_far; min_tcp_torso_clearance_m (plan-view TCP -> true torso axis less
person_torso_radius, while the TCP is below person_shoulder_height) and
viol_tcp_contact_sec (that value <= 0); scan_stops (OK -> STOP: scan...
edges). An existing file with another header is refused.

Stage 1b appends delivery_outside_70_sec and delivery_window_sec (the time
outside view_limit over the whole delivery, from the first base pose within
delivery_radius of the torso axis to the detach; handover_metrics.py defines
them).

success: outcome handover or set_down and the four violation columns zero
(viol_tcp_contact_sec is reported, not part of success).
A FAILED: phase is outcome `stopped` while handover_safety reports STOP,
else `failed`. The row goes to results_file, default
~/.ros/handover_results/handover_<YYYYmmdd_HHMMSS>.csv (appended; the header
is written when the file is new). The columns, EpisodeInfo, EpisodeMetrics
and write_row() are pure (no rclpy) and live in handover_metrics.py, loaded
by path; their public names are re-exported here. Simulation only.
"""

from datetime import datetime
import importlib.util
import math
from pathlib import Path
from typing import Optional

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import Bool, Float64, String
from tf2_ros import Buffer, TransformException, TransformListener


def _load_sibling(name: str):
    # resolve(): with --symlink-install this file is a link into the source tree.
    path = Path(__file__).resolve().with_name(f"{name}.py")
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


# The metrics live in handover_metrics.py; its public names are the recorder's too,
# and its core is this node's (one PersonState class).
_metrics = _load_sibling("handover_metrics")
# The occupied cue's draw of the hand (Stage 1), as person_proxy draws it.
person_model = _load_sibling("handover_person")
# Stage 4: the events of a withdrawal and the ground truth around it (a file of its own).
withdrawal_log = _load_sibling("handover_withdrawal_log")
core = _metrics.core
RATE_HZ, MOVING_SPEED_MPS = _metrics.RATE_HZ, _metrics.MOVING_SPEED_MPS
VIEW_RADIUS_M, CLOSING_RADIUS_M = _metrics.VIEW_RADIUS_M, _metrics.CLOSING_RADIUS_M
DELIVERY_RADIUS_M = _metrics.DELIVERY_RADIUS_M
PLACE_TOLERANCE_M, STILL_HOLD_SEC = _metrics.PLACE_TOLERANCE_M, _metrics.STILL_HOLD_SEC
MAX_STEP_SEC, DEFAULT_RESULTS_DIR = _metrics.MAX_STEP_SEC, _metrics.DEFAULT_RESULTS_DIR
TRANSIT, APPROACH, WAIT = _metrics.TRANSIT, _metrics.APPROACH, _metrics.WAIT
RETREAT = _metrics.RETREAT
DONE, FAILED, SUCCESSES = _metrics.DONE, _metrics.FAILED, _metrics.SUCCESSES
STAGE_0_COLUMNS, COLUMNS = _metrics.STAGE_0_COLUMNS, _metrics.COLUMNS
STAGE_1_COLUMNS, BACKENDS = _metrics.STAGE_1_COLUMNS, _metrics.BACKENDS
STAGE_0_5_COLUMNS, STAGE_1B_COLUMNS = _metrics.STAGE_0_5_COLUMNS, _metrics.STAGE_1B_COLUMNS
SCAN_STOP, MIN_STEP_FRACTION = _metrics.SCAN_STOP, _metrics.MIN_STEP_FRACTION
VIOLATIONS = _metrics.VIOLATIONS
EpisodeInfo, check_info, Limits = _metrics.EpisodeInfo, _metrics.check_info, _metrics.Limits
EpisodeMetrics = _metrics.EpisodeMetrics
check_results_file, write_row = _metrics.check_results_file, _metrics.write_row
default_results_path = _metrics.default_results_path
GROUND_TRUTH = "/person/ground_truth"
PHASE_TOPIC = "/handover_baseline/phase"
SAFETY_STATE_TOPIC = "/handover_safety/state"
PLACE_TARGET_TOPIC = "/handover_safety/place_target_request"
WITHDRAWAL_TOPIC = "/handover_baseline/withdrawal"  # handover_withdrawal.py's events
MPC_STATE_TOPIC = "/whole_body_mpc/state"
SCALE_REQUEST_TOPIC = "/handover_safety/scale_request"  # the baseline's request
MPC_SCALE_TOPIC = "/whole_body_mpc/speed_scale"  # what handover_safety sends on
SCALE_REASON_TOPIC = "/handover_safety/scale_reason"
EVENT_COUNTS = {withdrawal_log.REQUEST: "withdrawals",
                withdrawal_log.RETURNED: "withdrawals_returned",
                withdrawal_log.REFRESH: "refreshes"}
ODOM_FRAME, TCP_FRAME = "odom", "piper_tcp"
LATCHED_QOS = QoSProfile(
    depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE
)


def _yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class HandoverRecorder(Node):
    """Collect the ground truth of one episode and write its row."""

    def __init__(self, **kwargs) -> None:
        super().__init__("handover_recorder", **kwargs)
        period = self._declare_parameters()
        self._written = False
        self._hand: core.Point3 = (0.0, 0.0, 0.0)
        self._take = False
        self._truth: Optional[core.PersonState] = None  # for the withdrawal's log
        self._base: Optional[core.Pose2D] = None
        self._log = withdrawal_log.WithdrawalLog()
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        sub = self.create_subscription
        sub(PoseStamped, f"{GROUND_TRUTH}/body_pose", self._on_body, 10)
        sub(PoseStamped, f"{GROUND_TRUTH}/hand_pose", self._on_hand, 10)
        sub(Bool, f"{GROUND_TRUTH}/take", self._on_take, 10)
        sub(Odometry, "/odom", self._on_odom, 10)
        sub(String, f"/grasp/{self._object}/state", self._on_grasp, 10)
        sub(String, PHASE_TOPIC, self._on_phase, LATCHED_QOS)
        sub(String, SAFETY_STATE_TOPIC, self._on_safety, LATCHED_QOS)
        sub(String, "/person/fault_active", self._on_fault, LATCHED_QOS)
        sub(PoseStamped, PLACE_TARGET_TOPIC, self._on_place, 10)
        sub(String, WITHDRAWAL_TOPIC, self._on_withdrawal, 50)
        sub(String, MPC_STATE_TOPIC, self._on_mpc_state, LATCHED_QOS)
        sub(Float64, SCALE_REQUEST_TOPIC, lambda m: self._log.on_scale_request(m.data), 10)
        sub(Float64, MPC_SCALE_TOPIC, lambda m: self._log.on_scale(m.data), 10)
        sub(String, SCALE_REASON_TOPIC, lambda m: self._log.on_scale_reason(m.data),
            LATCHED_QOS)
        self._timer = self.create_timer(period, self._tick)
        self.get_logger().info(f"Handover recorder: episode {self._info.episode_id} -> "
                               f"{self._path}")

    def _declare_parameters(self) -> float:
        """Declare and check the parameters; returns the timer period (s)."""
        p = self.declare_parameter
        shared = {key: p(key, value).value for key, value in core.SHARED_DEFAULTS.items()}
        cfg = core.config_from_parameters(shared)
        positive = {
            "rate": p("rate", RATE_HZ).value,
            "moving_speed": p("moving_speed", MOVING_SPEED_MPS).value,
            "view_radius": p("view_radius", VIEW_RADIUS_M).value,
            "closing_radius": p("closing_radius", CLOSING_RADIUS_M).value,
            "place_tolerance": p("place_tolerance", PLACE_TOLERANCE_M).value,
            "delivery_radius": p("delivery_radius", DELIVERY_RADIUS_M).value,
            "motion_threshold": p("motion_threshold", withdrawal_log.MOTION_THRESHOLD_M).value,
        }
        for name, value in positive.items():
            if not value > 0.0:
                raise ValueError(f"{name} must be positive, got {value}")
        delay = [float(v) for v in p("reaction_delay", [0.5, 1.0]).value]
        faults = [float(v) for v in p("faults", [0.0] * 12).value]
        seed, occupied = p("seed", 0).value, p("occupied", False).value
        # The hand of the cue's draw (person_proxy's defaults of the two probabilities).
        extends = person_model.extends_of(p("hand_extends", True).value, occupied,
                                          p("extend_from_occupied", False).value, seed)
        weights = p("policy_weights", "").value
        if len(delay) != 2:
            raise ValueError(f"reaction_delay must be [min, max], got {delay}")
        # person_proxy's exogenous turn: seconds after AWAY ended; negative is the old trigger.
        turn_at = float(p("facing_change_at", -1.0).value)
        if not math.isfinite(turn_at):
            raise ValueError(f"facing_change_at must be finite, got {turn_at}")
        self._info = EpisodeInfo(
            episode_id=p("episode_id", 0).value, seed=seed,
            facing_deg=math.degrees(p("facing_yaw", 0.0).value),
            hand_side=p("hand_side", "left").value, hand_extends=extends,
            reaction_delay=tuple(delay),
            facing_change_deg=math.degrees(p("facing_change", 0.0).value),
            faults=tuple(faults),
            rule_version=p("rule_version", 1).value, repetition=p("repetition", 0).value,
            attempt=p("attempt", 0).value, fault_phase=p("fault_phase", "").value,
            scan_check=p("scan_check", EpisodeInfo.scan_check).value,
            occupied=occupied, policy=Path(weights).stem if weights else "",
            mechanism=p("mechanism", "").value, m_park=float(p("m_park", 0.0).value),
            turn_offset_sec=turn_at if turn_at >= 0.0 else None,
        )
        self._motion_threshold = positive["motion_threshold"]
        self._cfg = cfg
        check_info(self._info)
        self._object = p("object_name", "vitamin_bottle").value
        results = p("results_file", "").value
        self._path = (Path(results).expanduser() if results
                      else default_results_path(datetime.now(), DEFAULT_RESULTS_DIR))
        check_results_file(self._path)  # at start, not after the episode
        self._metrics = EpisodeMetrics(cfg, Limits(
            positive["moving_speed"], positive["view_radius"], positive["closing_radius"],
            positive["place_tolerance"], 1.0 / positive["rate"],
            delivery_radius=positive["delivery_radius"]))
        return 1.0 / positive["rate"]

    def _now(self) -> float:
        """Node clock (sim time in the sim) in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    # ---- inputs ----------------------------------------------------------------------
    def _on_body(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self._truth = core.PersonState(
            p.x, p.y, _yaw_of(msg.pose.orientation), self._hand, False, self._take, stamp)
        self._metrics.on_person(self._truth)
        self._log.on_person(p.x, p.y)

    def _on_hand(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        self._hand = (p.x, p.y, p.z)

    def _on_take(self, msg: Bool) -> None:
        self._take = msg.data

    def _on_odom(self, msg: Odometry) -> None:
        pose = msg.pose.pose
        twist = msg.twist.twist
        self._base = (pose.position.x, pose.position.y, _yaw_of(pose.orientation))
        speed = math.hypot(twist.linear.x, twist.linear.y)
        self._metrics.on_base(self._base, speed, twist.angular.z)
        self._log.on_base_speed(speed)

    def _on_grasp(self, msg: String) -> None:
        self._metrics.on_grasp_state(msg.data, self._now())

    def _on_phase(self, msg: String) -> None:
        self._metrics.on_phase(msg.data, self._now())
        if self._metrics.closed is not None:
            self.write()

    def _on_safety(self, msg: String) -> None:
        self._metrics.on_safety_state(msg.data)
        self._log.on_safety_state(msg.data, self._now())

    def _on_fault(self, msg: String) -> None:
        self._metrics.on_fault(msg.data, self._now())

    def _on_place(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        self._metrics.on_place_target((p.x, p.y, p.z))

    def _on_withdrawal(self, msg: String) -> None:
        try:
            event = withdrawal_log.parse_event(msg.data)
        except ValueError as exc:
            self.get_logger().error(f"withdrawal event ignored: {exc}")
            return
        self._log.on_event(event)
        if event["event"] in EVENT_COUNTS:
            self._metrics.on_contract(EVENT_COUNTS[event["event"]])

    def _on_mpc_state(self, msg: String) -> None:
        self._log.on_mpc_state(msg.data)

    def _clearance(self) -> Optional[float]:
        if self._truth is None or self._base is None:
            return None
        return core.footprint_clearance(self._base, self._cfg.footprint, self._truth, self._cfg)

    def _tcp(self) -> Optional[core.Point3]:
        try:
            transform = self._tf_buffer.lookup_transform(ODOM_FRAME, TCP_FRAME, Time())
        except TransformException:
            return None
        t = transform.transform.translation
        return t.x, t.y, t.z

    def _tick(self) -> None:
        tcp, now = self._tcp(), self._now()
        self._metrics.on_tcp(tcp)
        self._metrics.step(now)
        if self._metrics.is_open:
            self._log.on_tcp(tcp)
            self._log.on_clearance(self._clearance())
            self._log.step(now)

    def write(self) -> Optional[dict]:
        """Write the row once (the episode closed, or shutdown with it open)."""
        if self._written or (self._metrics.opened is None and self._metrics.closed is None):
            return None
        row = self._metrics.row(self._info)
        write_row(self._path, row)
        self._written = True  # only now: a failed write is retried at shutdown
        record = self._log.record(self._info.episode_id, self._info.repetition,
                                  self._info.attempt, self._motion_threshold)
        if record is not None:
            withdrawal_log.write_record(withdrawal_log.log_path(self._path), record)
        self.get_logger().info(
            f"episode {row['episode_id']}: outcome={row['outcome']} success={row['success']} "
            f"-> {self._path}")
        return row


SPIN_PERIOD_SEC = 0.1


def main() -> None:
    """Run handover_recorder until Ctrl-C / SIGTERM; an open episode is written."""
    # SIGINT / SIGTERM only set a flag (handover_core.run_until_signal).
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = HandoverRecorder()
    try:
        core.run_until_signal(lambda: rclpy.spin_once(node, timeout_sec=SPIN_PERIOD_SEC),
                              rclpy.ok)
    except ExternalShutdownException:
        pass
    finally:
        node.write()  # an episode still open is written as aborted
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
