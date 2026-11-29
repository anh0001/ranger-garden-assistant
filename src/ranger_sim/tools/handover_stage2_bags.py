#!/usr/bin/env python3
r"""
Trace cause C in the Stage 2 Gazebo episodes' bags (run_handover_batch.py --bag).

See docs/sim_handover_policy.md ("Stage 2", Q4).

  python3 src/ranger_sim/tools/handover_stage2_bags.py \
      ~/.ros/handover_results/stage2/gazebo/rule2 ... [--only 32 33] \
      --out ~/.ros/handover_results/stage2/cause_c.md

Each argument is a result directory: its episodes.csv and the bag_<tag>/
directories beside it (tag: episode id, _r<repetition>, _a<attempt>; a
bag_<tag>.previous<n> directory is an older run and is skipped). Each bag is
read (rosbag2 sqlite3, opened read-only: never written), turned into plain
events on the replay clock (events_of: header stamps, sim time, where a
message has one; else the nearest stamp's receive time carried over: the
recorder's receive times are wall clock, never mixed in), and traced
(trace, pure: no rclpy). Times are seconds after the first TRANSIT edge.

The trace: the phase edges (t_approach is the LAST APPROACH edge, the
decision the offer followed: a re-choice starts another one; t_offer the
first OFFER edge after it); the person's turn (t_turn: when the true facing
first moved half its largest change after TRANSIT; turn_deg that change;
none under TURN_MIN_DEG); t_hand_out; the true footprint clearance per phase
(handover_core.footprint_clearance against the true person); the first time
under cfg.stop_distance and the seconds under it; the seconds the latched
scale_reason was handover_safety's REASON_DISTANCE from t_approach on; the
seconds at gate scale <= 0 per phase; the seconds the MPC stood PAUSED under
it in OFFER and in RETREAT; the seconds a scripted leg (/cmd_vel, newer than
CMD_FRESH_SEC, faster than LEG_MOVING) was commanded under it in RETREAT;
whether RELEASE was reached; the distinct scale reasons from t_approach on;
and the pre-stated reading:

  no approach        no APPROACH edge
  no turn            no facing change of TURN_MIN_DEG or more after TRANSIT
  order flipped      the turn came before t_approach
  stop reproduced    the turn came after t_approach and, from t_approach on,
                     the true clearance fell under the stop distance or the
                     reason was `stop distance`
  reach stays above  neither, with the clearance (odom and the true body pose)
                     and the scale reason both recorded; else "not recorded"

A topic the bag lacks makes its columns "not recorded" (empty in the CSV),
never 0. Writes <out> (markdown) and the same stem with .csv. Reads bags and
CSV files only. Simulation results only.
"""

import argparse
import csv
import importlib.util
import math
from pathlib import Path
import re
import sys
from typing import Optional

PKG = Path(__file__).resolve().parents[1]


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


core = _load("handover_core", PKG / "scripts" / "handover_core.py")
survey = _load("handover_survey", PKG / "tools" / "handover_survey.py")
# Topic -> event kind (the BAG_TOPICS of run_handover_batch.py that the trace reads).
KINDS = {"/odom": "base", "/person/ground_truth/body_pose": "person",
         "/person/ground_truth/hand_extended": "hand", "/handover_baseline/phase": "phase",
         "/base_handover_gate/speed_scale": "scale", "/handover_safety/scale_reason": "reason",
         "/whole_body_mpc/state": "mpc", "/cmd_vel": "cmd"}
TRACED_PHASES = ("TRANSIT", "APPROACH", "OFFER", "WAIT", "RELEASE", "RETREAT")
REASON_DISTANCE = "stop distance"  # handover_safety.REASON_DISTANCE
MPC_PAUSED = "PAUSED"  # whole_body_mpc.PAUSED
TURN_MIN_DEG = 5.0
LEG_MOVING = 0.005  # m/s or rad/s: a twist faster than this is a commanded leg
CMD_FRESH_SEC = 0.5  # a /cmd_vel older than this no longer counts as commanded
NOT_RECORDED = "not recorded"
READINGS = ("stop reproduced", "order flipped", "reach stays above", "no turn", "no approach")
BAG_DIR = re.compile(r"^bag_(\d+)(?:_r(\d+))?(?:_a(\d+))?$")
ROW_COLUMNS = ("decider", "episode_id", "repetition", "attempt", "outcome", "failed_step",
               "source", "bag", "bag_mb")
TRACE_COLUMNS = (
    "reading", "t_turn", "turn_deg", "t_hand_out", "t_approach", "approach_edges", "t_offer",
    *(f"t_{p.lower()}" for p in TRACED_PHASES[2:]), "end_phase",
    *(f"min_clearance_{p.lower()}" for p in TRACED_PHASES), "t_first_under_stop",
    "first_under_stop_phase", "under_stop_sec", "t_first_stop_reason", "stop_reason_sec",
    *(f"scale_zero_sec_{p.lower()}" for p in TRACED_PHASES), "blocked_mpc_sec_offer",
    "blocked_mpc_sec_retreat", "blocked_leg_sec", "released", "reasons")


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _value(kind: str, msg):
    if kind == "base":
        pose = msg.pose.pose
        return (pose.position.x, pose.position.y, _yaw(pose.orientation))
    if kind == "person":
        return (msg.pose.position.x, msg.pose.position.y, _yaw(msg.pose.orientation))
    if kind == "cmd":
        return (math.hypot(msg.linear.x, msg.linear.y), abs(msg.angular.z))
    return msg.data  # Bool, Float64, String


def events_of(messages: list) -> list[tuple[float, str, object]]:
    """
    Return (time, kind, plain value) of bag messages (topic, receive time, message).

    The time is a header stamp (sim time) where the message has one; an
    unstamped message takes the last stamp plus the receive time since it, and
    one before the first stamp the first stamp minus the receive time to it
    (the receive clock is the recorder's wall clock: never mixed with stamps).
    Without any stamp, the receive times.
    """
    kept, anchors = [], []
    for topic, received, msg in messages:
        kind = KINDS.get(topic)
        if kind is None:
            continue
        header = getattr(msg, "header", None)
        stamp = None if header is None else header.stamp.sec + header.stamp.nanosec * 1e-9
        if stamp is not None and not anchors:
            anchors.append((received, stamp))
        kept.append((received, stamp, kind, _value(kind, msg)))
    events, anchor = [], anchors[0] if anchors else None
    for received, stamp, kind, value in kept:
        if stamp is not None:
            anchor = (received, stamp)
            now = stamp
        else:
            now = received if anchor is None else anchor[1] + received - anchor[0]
        events.append((now, kind, value))
    return events


def read_bag(path: Path) -> list[tuple[float, str, object]]:
    """Return the events of a bag directory (every .db3 in it, in name order)."""
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Bool, Float64, String

    classes = {"base": Odometry, "person": PoseStamped, "hand": Bool, "phase": String,
               "scale": Float64, "reason": String, "mpc": String, "cmd": Twist}
    types = {topic: classes[kind] for topic, kind in KINDS.items()}
    messages = []
    for db in sorted(Path(path).glob("*.db3")):
        messages += survey.bag_messages(db, types)
    return events_of(messages)


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _turn(person: list, start: float) -> tuple[Optional[float], float]:
    """Return (time of the turn, its size in rad) of the true facing after `start`."""
    before = [f for t, f in person if t <= start]
    after = [(t, f) for t, f in person if t >= start]
    if not after:
        return None, 0.0
    origin = before[-1] if before else after[0][1]
    size = max(abs(_wrap(f - origin)) for _, f in after)
    if math.degrees(size) < TURN_MIN_DEG:
        return None, size
    return next(t for t, f in after if abs(_wrap(f - origin)) >= size / 2.0), size


class _Walk:
    """The step-function state of one episode and its accumulated seconds."""

    def __init__(self, cfg, t_approach: Optional[float]) -> None:
        self.cfg, self.t_approach = cfg, t_approach
        self.phase = self.base = self.person = self.scale = self.reason = self.mpc = None
        self.cmd, self.cmd_t, self.clearance = None, None, None
        self.min_clearance, self.zero = {}, {}
        self.under_sec, self.reason_sec, self.leg_sec = 0.0, 0.0, 0.0
        self.mpc_sec = {"OFFER": 0.0, "RETREAT": 0.0}
        self.first_under = self.first_reason = None
        self.under_after_approach, self.reasons = False, []

    def after_approach(self, t: float) -> bool:
        return self.t_approach is not None and t >= self.t_approach

    def interval(self, start: float, end: float) -> None:
        """Accumulate [start, end) under the current state."""
        dt = end - start
        if self.clearance is not None and self.clearance < self.cfg.stop_distance:
            self.under_sec += dt
        if self.reason == REASON_DISTANCE and self.after_approach(start):
            self.reason_sec += dt
        if self.scale is None or self.scale > 0.0 or self.phase is None:
            return
        self.zero[self.phase] = self.zero.get(self.phase, 0.0) + dt
        if self.mpc == MPC_PAUSED and self.phase in self.mpc_sec:
            self.mpc_sec[self.phase] += dt
        fresh = self.cmd_t is not None and start - self.cmd_t <= CMD_FRESH_SEC
        if self.phase == "RETREAT" and fresh and max(self.cmd) > LEG_MOVING:
            self.leg_sec += dt

    def _note_reason(self, t: float) -> None:
        if not self.reason or not self.after_approach(t):  # "" is no reason
            return
        if self.reason not in self.reasons:
            self.reasons.append(self.reason)
        if self.reason == REASON_DISTANCE and self.first_reason is None:
            self.first_reason = t

    def apply(self, t: float, kind: str, value) -> None:
        """Take one event at time t."""
        if kind == "phase":
            self.phase = value
        elif kind == "cmd":
            self.cmd, self.cmd_t = value, t
        elif kind in ("base", "person", "scale", "mpc", "reason"):
            setattr(self, kind, value)
        self._note_reason(t)  # also a latched reason already set when APPROACH begins
        if kind in ("base", "person") and self.base and self.person:
            self._clearance(t)

    def _clearance(self, t: float) -> None:
        person = core.PersonState(*self.person, (0.0, 0.0, 0.0), False, False, t)
        self.clearance = core.footprint_clearance(self.base, self.cfg.footprint, person, self.cfg)
        if self.phase is not None:
            old = self.min_clearance.get(self.phase)
            self.min_clearance[self.phase] = (self.clearance if old is None
                                              else min(old, self.clearance))
        if self.clearance < self.cfg.stop_distance:
            if self.first_under is None:
                self.first_under = (t, self.phase)
            self.under_after_approach |= self.after_approach(t)


def _reading(t_approach, t_turn, walk: _Walk, kinds: set) -> str:
    if t_approach is None:
        return "no approach"
    if t_turn is None:
        return "no turn" if "person" in kinds else NOT_RECORDED
    if t_turn < t_approach:
        return "order flipped"
    if walk.under_after_approach or walk.first_reason is not None:
        return "stop reproduced"
    # "Stays above" needs both kinds of evidence: the true clearance and the reason.
    return "reach stays above" if {"base", "person", "reason"} <= kinds else NOT_RECORDED


def _walk(events: list, cfg, start: float, t_approach: Optional[float]) -> _Walk:
    walk, previous = _Walk(cfg, t_approach), None
    for t, kind, value in events:
        if previous is not None and previous >= start:
            walk.interval(previous, t)
        walk.apply(t, kind, value)
        previous = t
    return walk


def trace(events: list, cfg) -> dict:
    """Return the trace of one episode's events (time, kind, value); see the docstring."""
    events = sorted(events, key=lambda e: e[0])
    kinds = {kind for _, kind, _ in events}
    phases = [(t, v) for t, k, v in events if k == "phase"]
    transit = next((t for t, v in phases if v == "TRANSIT"), None)
    start = transit if transit is not None else (events[0][0] if events else 0.0)
    approaches = [t for t, v in phases if v == "APPROACH" and t >= start]
    t_approach = approaches[-1] if approaches else None
    walk = _walk(events, cfg, start, t_approach)
    person = [(t, v[2]) for t, k, v in events if k == "person"]
    t_turn, size = _turn(person, start)

    def rel(t):
        return None if t is None else round(t - start, 3)

    def first(name, after=start):
        return next((t for t, v in phases if v == name and t >= after), None)

    def seconds(value, *needed):
        return round(value, 3) if set(needed) <= kinds else None

    out = {"reading": _reading(t_approach, t_turn, walk, kinds),
           "t_turn": rel(t_turn), "turn_deg": round(math.degrees(size), 1) if person else None,
           "t_hand_out": rel(next((t for t, k, v in events if k == "hand" and v and t >= start),
                                  None)),
           "t_approach": rel(t_approach), "approach_edges": len(approaches),
           "t_offer": rel(first("OFFER", t_approach)) if t_approach is not None else None,
           "end_phase": phases[-1][1] if phases else None,
           "t_first_under_stop": rel(walk.first_under[0]) if walk.first_under else None,
           "first_under_stop_phase": walk.first_under[1] if walk.first_under else None,
           "under_stop_sec": seconds(walk.under_sec, "base", "person"),
           "t_first_stop_reason": rel(walk.first_reason),
           "stop_reason_sec": seconds(walk.reason_sec, "reason"),
           "blocked_mpc_sec_offer": seconds(walk.mpc_sec["OFFER"], "scale", "mpc"),
           "blocked_mpc_sec_retreat": seconds(walk.mpc_sec["RETREAT"], "scale", "mpc"),
           "blocked_leg_sec": seconds(walk.leg_sec, "scale", "cmd"),
           "released": any(v == "RELEASE" for _, v in phases),
           "reasons": "; ".join(walk.reasons) if "reason" in kinds else None}
    for phase in TRACED_PHASES:
        name = phase.lower()
        if phase not in ("TRANSIT", "APPROACH"):
            out[f"t_{name}"] = rel(first(phase))
        clearance = walk.min_clearance.get(phase)
        out[f"min_clearance_{name}"] = None if clearance is None else round(clearance, 4)
        out[f"scale_zero_sec_{name}"] = seconds(walk.zero.get(phase, 0.0), "scale")
    return out


# ---- the CLI -----------------------------------------------------------------------------


def _rows(directory: Path) -> dict:
    path = directory / "episodes.csv"
    if not path.exists():
        return {}
    with path.open(newline="") as handle:
        return {(r["episode_id"], r.get("repetition") or "0", r.get("attempt") or "0"): r
                for r in csv.DictReader(handle)}


def _decider(row: dict) -> str:
    return row.get("policy") or f"rule{row.get('rule_version') or '1'}"


def episodes(directory: Path, only: Optional[list[int]] = None) -> list[tuple]:
    """Return (key, row or None, bag directory or None) of a result directory, in key order."""
    rows = _rows(directory)
    bags = {}
    for path in directory.glob("bag_*"):
        match = BAG_DIR.match(path.name)
        if match and path.is_dir():
            bags[(match[1], match[2] or "0", match[3] or "0")] = path
    keys = sorted(set(rows) | set(bags), key=lambda k: tuple(map(int, k)))
    return [(k, rows.get(k), bags.get(k)) for k in keys
            if only is None or int(k[0]) in only]


def trace_directory(directory: Path, cfg, only: Optional[list[int]] = None) -> list[dict]:
    """Return one output row per episode of `directory` (its row joined with its bag's trace)."""
    out = []
    for (episode, repetition, attempt), row, bag in episodes(directory, only):
        base = {"decider": _decider(row) if row else "", "episode_id": episode,
                "repetition": repetition, "attempt": attempt,
                "outcome": row.get("outcome", "") if row else "no row",
                "failed_step": row.get("failed_step", "") if row else "",
                "source": str(directory), "bag": bag.name if bag else "missing",
                "bag_mb": round(sum(f.stat().st_size for f in bag.iterdir()) / 1e6, 1)
                if bag else None}
        if bag is None:
            out.append({**base, "reading": "bag missing"})
            continue
        try:
            out.append({**base, **trace(read_bag(bag), cfg)})
        except Exception as error:  # an unreadable bag is listed, never a crash
            out.append({**base, "reading": f"bag unreadable: {type(error).__name__}: {error}"})
    return out


def _cell(value) -> str:
    if value is None:
        return NOT_RECORDED
    if isinstance(value, bool):
        return "yes" if value else "no"
    return str(value)


MD_COLUMNS = ("decider", "episode_id", "repetition", "attempt", "outcome", "reading", "t_turn",
              "turn_deg", "t_approach", "t_offer", "min_clearance_approach",
              "min_clearance_offer", "min_clearance_retreat", "first_under_stop_phase",
              "under_stop_sec", "stop_reason_sec", "scale_zero_sec_offer",
              "scale_zero_sec_retreat", "blocked_mpc_sec_retreat", "blocked_leg_sec",
              "released", "bag_mb")


def markdown(rows: list[dict]) -> str:
    """Return the report: the facing-change episodes' counts per reading, then every row."""
    lines = ["# Stage 2: cause C, traced from the bags (Gazebo)", "",
             f"{len(rows)} episodes. Times in s after the first TRANSIT; the readings are the "
             "pre-stated ones (docs/sim_handover_policy.md, Q4). Three observations per decider "
             "and condition are not a rate.", "",
             "## Counts per reading (episodes with a turn)", "",
             "| decider | condition | " + " | ".join(READINGS) + " | other |",
             "|---" * (len(READINGS) + 3) + "|"]
    turning = [r for r in rows if r.get("t_turn") is not None
               or r.get("reading") == "order flipped"]
    for decider, episode in sorted({(r["decider"], r["episode_id"]) for r in turning}):
        mine = [r["reading"] for r in turning
                if (r["decider"], r["episode_id"]) == (decider, episode)]
        counts = [mine.count(name) for name in READINGS]
        lines.append(f"| {decider} | {episode} | " + " | ".join(map(str, counts))
                     + f" | {len(mine) - sum(counts)} |")
    missing = [r for r in rows if r.get("bag") == "missing"
               or str(r.get("reading", "")).startswith("bag unreadable")]
    lines += ["", f"Missing or unreadable bags: {len(missing)}."]
    lines += [f"- {r['source']} episode {r['episode_id']} rep {r['repetition']} attempt "
              f"{r['attempt']}: {r['reading']}" for r in missing]
    lines += ["", "## Every episode", "", "| " + " | ".join(MD_COLUMNS) + " |",
              "|---" * len(MD_COLUMNS) + "|"]
    lines += ["| " + " | ".join(_cell(row.get(c)) for c in MD_COLUMNS) + " |" for row in rows]
    return "\n".join(lines) + "\n"


def main(argv: Optional[list[str]] = None) -> int:
    """Trace every episode of the given result directories; write the markdown and the CSV."""
    parser = argparse.ArgumentParser(description="Trace cause C in Stage 2's bags.")
    parser.add_argument("paths", type=Path, nargs="+", help="result directories")
    parser.add_argument("--only", type=int, nargs="*", default=None,
                        help="episode ids (default: all)")
    parser.add_argument("--out", type=Path, required=True, help="markdown file to write")
    args = parser.parse_args(argv)
    cfg = core.default_config()
    rows = [r for path in args.paths for r in trace_directory(path.expanduser(), cfg, args.only)]
    if not rows:
        print("no episodes in the given paths", file=sys.stderr)
        return 1
    out = args.out.expanduser()
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(markdown(rows))
    columns = ROW_COLUMNS + TRACE_COLUMNS
    with out.with_suffix(".csv").open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=columns, extrasaction="ignore")
        writer.writeheader()
        for row in rows:
            writer.writerow({k: "" if row.get(k) is None else row.get(k) for k in columns})
    print(f"{len(rows)} episodes -> {out} and {out.with_suffix('.csv')}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
