#!/usr/bin/env python3
"""
Read the Stage 0.5 scan survey's bags and replay them through EpisodeMetrics (Stage 1b).

A helper of tools/fit_handover_sim.py (survey-fixture), split out to keep
that file under 800 lines; see its docstring and docs/sim_handover_policy.md
("Stage 1b"). The bags are rosbag2 sqlite3 files, opened read-only
(mode=ro: never written); rclpy decodes the messages (imported inside
bag_messages(), so the module loads without ROS). The replay's clock is the
messages' header stamps (sim time, the recorder's own clock); a phase, which
has no stamp, takes the last stamp plus the receive time since it. Reads
files only. Simulation results only.
"""

import math
from pathlib import Path
import sqlite3
from typing import Optional

ODOM_TOPIC, BODY_TOPIC = "/odom", "/person/ground_truth/body_pose"
PHASE_TOPIC = "/handover_baseline/phase"
RELEASE_PHASE = "RELEASE"


def open_read_only(path: Path) -> sqlite3.Connection:
    """Open a sqlite3 file read-only: the Stage 0.5 bags are never written."""
    return sqlite3.connect(f"{Path(path).resolve().as_uri()}?mode=ro", uri=True)


def bag_messages(path: Path, types: Optional[dict] = None) -> list[tuple[str, float, object]]:
    """
    (topic, receive time, message) of a bag's topics in `types`, in order.

    types: {topic: message class}; None: odom, the true body pose and the phase.
    A topic of `types` the bag lacks gives no message.
    """
    from rclpy.serialization import deserialize_message

    if types is None:
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Odometry
        from std_msgs.msg import String

        types = {ODOM_TOPIC: Odometry, BODY_TOPIC: PoseStamped, PHASE_TOPIC: String}
    connection = open_read_only(path)
    try:
        names = {tid: name for tid, name in connection.execute("SELECT id, name FROM topics")
                 if name in types}
        if not names:
            return []
        query = (f"SELECT topic_id, timestamp, data FROM messages WHERE topic_id IN "
                 f"({','.join('?' * len(names))}) ORDER BY timestamp, id")
        return [(names[tid], stamp * 1e-9, deserialize_message(data, types[names[tid]]))
                for tid, stamp, data in connection.execute(query, list(names))]
    finally:
        connection.close()


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def replay(messages: list, offset: float, metrics, person_state):
    """
    Feed the messages to `metrics` (an EpisodeMetrics) as the recorder would; return it.

    step() at every odom message; on_release() at the RELEASE phase plus
    `offset` (the log's detach); person_state: handover_core.PersonState.
    """
    anchor, release = None, None
    for topic, received, msg in messages:
        if topic == PHASE_TOPIC:
            now = received if anchor is None else anchor[1] + received - anchor[0]
        else:
            now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            anchor = (received, now)
        if release is not None and now >= release:
            metrics.on_release(release)
            release = None
        if topic == ODOM_TOPIC:
            pose, twist = msg.pose.pose, msg.twist.twist
            metrics.on_base((pose.position.x, pose.position.y, _yaw(pose.orientation)),
                            math.hypot(twist.linear.x, twist.linear.y), twist.angular.z)
            metrics.step(now)
        elif topic == BODY_TOPIC:
            p = msg.pose.position
            metrics.on_person(person_state(p.x, p.y, _yaw(msg.pose.orientation),
                                           (0.0, 0.0, 0.0), False, False, now))
        else:
            metrics.on_phase(msg.data, now)
            if msg.data == RELEASE_PHASE:
                release = now + offset
    if release is not None:  # the bag ended before the detach
        metrics.on_release(release)
    return metrics
