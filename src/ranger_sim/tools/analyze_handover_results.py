#!/usr/bin/env python3
r"""
Write the tables of the handover study from the batch runner's result files.

See docs/sim_handover_baseline.md.

  python3 src/ranger_sim/tools/analyze_handover_results.py \\
      ~/.ros/handover_results/stage0_5/v*_r* ~/.ros/handover_results/stage0_5/faults_late \\
      --out /tmp/stage0_5_tables.md

Each argument is a result directory (its episodes.csv) or a CSV file. Rows
of Stage 0 files (26 columns) read as rule_version 1, repetition 0, attempt
0, no fault_phase, scan_check off, the other Stage 0.5 columns empty (left
out of the statistics); rows of Stage 0.5 files (40 columns) as Gazebo, idle,
no policy, no test set, feasibility not recorded. Final rows: the last attempt of each episode (the
episode id, seed, faults, fault phase, repetition and rule version), a later
file replacing an earlier one (re-runs); the flake counts use every row.

Writes markdown: outcomes by rule version and condition group with Wilson
95 % intervals, over all conditions and over the feasible ones; feasibility
per condition (a handover: the hand extends and some free standoff has an
offer, unshifted or offer_side_shift to the hand's side, that the robot
reaches and the person's shoulder is within take_reach of; a set-down: some
free standoff reaches the table); each human metric over delivered episodes
(mean, SD, pooled within-condition SD); in-view times next to their
geometric best (a lower bound: along handover_core.route() from
nav_away_pose to the best feasible pre-standoff and standoff, at the gate's
speed x the ramp, turns at its yaw rate x the ramp, no waiting; Stage 1b's
delivery measure beside its own, counted from DELIVERY_RADIUS_M); the fault
rows with their pass / fail against the stated rule; flakes; and the
minimum meaningful differences the user locked on 2026-11-27 (LOCKED; the
Stage 0.5 proposals they came from are history in the doc) and their Stage
1b changes of 2026-11-28 (LOCKED_1B: the primary measure becomes
delivery_outside_70_sec, the old primary stays second; --stage1b). --stage2:
Stage 2's report of Gazebo and simulator rows (tools/handover_stage2_tables.py).
--stage2b: Stage 2b's report of the offer lock, simulator rows only
(tools/handover_stage2b_tables.py).
Reads files only. Simulation results only.
"""

import argparse
from collections import Counter
import csv
import functools
import importlib.util
import math
from pathlib import Path
import statistics
import sys
from types import SimpleNamespace
from typing import NamedTuple, Optional

import yaml

PKG = Path(__file__).resolve().parents[1]
RESULTS_NAME = "episodes.csv"
PERSON_XY = (0.504, -0.858)  # handover_baseline.launch.py person_x, person_y
HAND_REST_SIDE_M = 0.18  # person_proxy hand_rest: beside the torso axis
STOP_REQUIRED_M = 0.2  # a late fault this large must stop the base (the plan's rule)
SIZE_TOLERANCE_M = 1e-4  # the runner rounds fault vectors to 6 decimals
MAX_STOP_LATENCY_SEC = 0.5
DELIVERED = ("handover", "set_down")
OUTCOMES = ("handover", "set_down", "timeout", "no_standoff", "no_route", "stopped",
            "failed", "aborted", "bringup_failed")
VIOLATIONS = ("viol_contact_sec", "viol_tcp_contact_sec", "viol_stop_distance_sec")
# (column, practical floor of its Stage 0.5 proposal or None, unit): the human-metric
# table's columns. The floors are history (proposal()); LOCKED is what decides.
METRICS = (
    ("time_outside_35_sec", 2.0, "s"), ("time_outside_70_sec", 2.0, "s"),
    ("outside_35_fraction", 0.05, ""), ("outside_70_fraction", 0.05, ""),
    ("max_closing_near_mps", 0.01, "m/s"), ("max_closing_far_mps", 0.01, "m/s"),
    ("max_closing_speed_mps", 0.01, "m/s"), ("max_speed_near_mps", None, "m/s"),
    ("max_speed_far_mps", None, "m/s"), ("min_clearance_m", 0.02, "m"),
    ("min_tcp_torso_clearance_m", None, "m"), ("person_reach_m", 0.03, "m"),
    ("waiting_sec", 0.5, "s"), ("duration_sec", 5.0, "s"),
)
SUCCESS_STEP = 0.05
# The minimum meaningful differences the user locked on 2026-11-27: the Stage 0.5
# proposals with three changes (LOCKED_CHANGES). Not recomputed from any data.
LOCKED_HEADING = "Locked minimum meaningful differences (user, 2026-11-27)"
PRIMARY_METRIC = "time_outside_70_sec"
PRIMARY_THRESHOLD_SEC = 2.0
SUCCESS_MARGIN = 0.10  # non-inferiority margin of the success rate against rule version 2
HAND_EXTENDS_SCOPE = "hand-extends, delivered (primary)"
DELIVERED_SCOPE = "delivered"
# (column, locked minimum meaningful difference, unit, rows, better: -1 lower, +1 higher).
LOCKED = (
    (PRIMARY_METRIC, PRIMARY_THRESHOLD_SEC, "s", HAND_EXTENDS_SCOPE, -1),
    ("time_outside_35_sec", 2.0, "s", DELIVERED_SCOPE, -1),
    ("time_outside_70_sec", 2.0, "s", DELIVERED_SCOPE, -1),
    ("outside_70_fraction", 0.05, "", DELIVERED_SCOPE, -1),
    ("max_closing_near_mps", 0.01, "m/s", DELIVERED_SCOPE, -1),
    ("max_closing_far_mps", 0.0106, "m/s", DELIVERED_SCOPE, -1),
    ("min_clearance_m", 0.02, "m", DELIVERED_SCOPE, 1),
    ("person_reach_m", 0.03, "m", DELIVERED_SCOPE, -1),
    ("waiting_sec", 0.5, "s", DELIVERED_SCOPE, -1),
    ("duration_sec", 5.0, "s", DELIVERED_SCOPE, -1),
)
LOCKED_CHANGES = (
    "`outside_35_fraction` is dropped: it is 1 in every delivered episode.",
    "`max_closing_speed_mps` is dropped: noisy (1 ms steps); the banded closing speeds "
    "replace it.",
    f"The primary measure is `{PRIMARY_METRIC}` in the hand-extends conditions, threshold "
    f"{PRIMARY_THRESHOLD_SEC:g} s; the success rate on feasible conditions is a "
    f"non-inferiority condition only (at most {SUCCESS_MARGIN:g} below rule version 2).",
)
# Stage 1b (user, 2026-11-28): the primary measure over the whole delivery; Stage 1's
# primary stays as the second row. Not recomputed from any data.
LOCKED_1B_HEADING = ("Locked minimum meaningful differences (user, 2026-11-27; Stage 1b "
                     "changes 2026-11-28)")
PRIMARY_1B_METRIC = "delivery_outside_70_sec"
OFFER_SHARE_THRESHOLD = 0.05  # share of deliveries from outside +-70 deg (rule 4, listed)
LOCKED_1B = ((PRIMARY_1B_METRIC, PRIMARY_THRESHOLD_SEC, "s", HAND_EXTENDS_SCOPE, -1),) + LOCKED
LOCKED_1B_CHANGES = (
    f"The primary measure is `{PRIMARY_1B_METRIC}`: outside +-70 deg of the person's facing "
    "over the whole delivery, from the first base pose within 2.0 m of the torso axis to the "
    f"release, standing still included; threshold {PRIMARY_THRESHOLD_SEC:g} s. "
    f"`{PRIMARY_METRIC}` stays as a secondary metric.",
    "Test set A uses the occupied flag that agrees with the hand; the episodes where it "
    "disagrees (A_stress) are reported, not part of the verdict.",
    "The stop rule is relative: a policy may not have more `stopped` episodes than rule "
    "version 2 on the same set.",
)


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


batch = _load("run_handover_batch", PKG / "tools" / "run_handover_batch.py")
core = batch.load_recorder().core
rules_v2 = _load("handover_rules_v2", PKG / "scripts" / "handover_rules_v2.py")
sim = _load("handover_episode", PKG / "scripts" / "handover_episode.py")
# The governed gate's limits (config/wbmpc.yaml, base_handover_gate) x the ramp.
GATE_SPEED_MPS, GATE_YAW_RATE_RPS = sim.GATE_SPEED_MPS, sim.GATE_YAW_RATE_RPS


def _yaml_value(section: str, key: str):
    data = yaml.safe_load((PKG / "config" / "handover.yaml").read_text())
    return data[section]["ros__parameters"][key]


TAKE_REACH_M = float(_yaml_value("person_proxy", "take_reach"))
NAV_AWAY_POSE = tuple(float(v) for v in _yaml_value("handover_baseline", "nav_away_pose"))


# ---- rows ------------------------------------------------------------------------------


def number(row: dict, key: str) -> Optional[float]:
    """Return the row's value as a float; None when empty or absent."""
    value = row.get(key)
    return None if value in (None, "") else float(value)


def load_rows(paths: list[Path]) -> list[dict]:
    """Every row of the given directories / CSV files, with the Stage 0.5 and 1 defaults."""
    stage_0_defaults = {"rule_version": "1", "repetition": "0", "attempt": "0",
                        "fault_phase": "", "scan_check": "off",
                        # Stage 1 columns of an older file: Gazebo, idle, no policy.
                        "occupied": "0", "policy": "", "backend": "gazebo", "test_set": "",
                        "scene_dx": "0.0", "scene_dy": "0.0"}
    rows = []
    for path in map(Path, paths):
        csv_path = path / RESULTS_NAME if path.is_dir() else path
        if not csv_path.exists():
            continue
        with csv_path.open(newline="") as handle:
            for row in csv.DictReader(handle):
                filled = {key: "" for key in batch.load_recorder().COLUMNS}
                filled.update(stage_0_defaults)
                filled.update({k: v for k, v in row.items() if v is not None})
                rows.append({**filled, "source": str(path)})
    return rows


def _episode_key(row: dict) -> tuple:
    return (row["episode_id"], row["seed"], row["faults"], row["fault_phase"],
            row["repetition"], row["rule_version"], row["occupied"], row["policy"],
            row["backend"], row["test_set"])


def final_rows(rows: list[dict]) -> list[dict]:
    """
    Return the final row of each episode: the last file's, its highest attempt.

    Rows come in file order; a later file replaces an earlier one whatever its
    attempt number (a re-run into a fresh directory starts at attempt 0).
    """
    sources = {source: i for i, source in enumerate(dict.fromkeys(r["source"] for r in rows))}
    finals: dict[tuple, tuple] = {}
    for row in rows:
        rank = (sources[row["source"]], int(row["attempt"]))
        key = _episode_key(row)
        if key not in finals or rank >= finals[key][0]:
            finals[key] = (rank, row)
    return [row for _, row in finals.values()]


def is_baseline(row: dict) -> bool:
    """Return whether the row is of the baseline set (no fault at all)."""
    return not row["fault_phase"] and not any(float(v) for v in row["faults"].split())


class Condition(NamedTuple):
    """An episode's person settings (the condition its repetitions share)."""

    facing_deg: float
    hand_side: str
    hand_extends: bool
    delay_min: float
    delay_max: float
    facing_change_deg: float


def condition_of_row(row: dict) -> Condition:
    """Return the condition of a result row."""
    return Condition(round(float(row["facing_deg"]), 3), row["hand_side"],
                     row["hand_extends"] in ("1", "True", "true"),
                     float(row["reaction_delay_min"]), float(row["reaction_delay_max"]),
                     round(float(row["facing_change_deg"]), 3))


def condition_of_episode(episode: dict) -> Condition:
    """Return the condition of one of run_handover_batch's episodes."""
    return Condition(round(math.degrees(episode["facing_yaw"]), 3), episode["hand_side"],
                     bool(episode["hand_extends"]), float(episode["reaction_delay"][0]),
                     float(episode["reaction_delay"][1]),
                     round(math.degrees(episode["facing_change"]), 3))


def group_of(condition: Condition) -> str:
    """Return the table's condition group: facing x hand extends, or the facing change."""
    if condition.facing_change_deg:
        return "facing change"
    return f"facing {condition.facing_deg:g}, {'hand' if condition.hand_extends else 'no hand'}"


# ---- feasibility and the geometric best ------------------------------------------------


class Feasibility(NamedTuple):
    """What some free standoff allows for a condition, and those standoffs."""

    handover: bool
    set_down: bool
    standoffs: tuple

    @property
    def feasible(self) -> bool:
        """Return whether a handover or a set-down is possible."""
        return self.handover or self.set_down


def _person(condition: Condition, xy: tuple = PERSON_XY) -> core.PersonState:
    facing = math.radians(condition.facing_deg + condition.facing_change_deg)
    side = 1.0 if condition.hand_side == "left" else -1.0
    hand = (xy[0] - side * HAND_REST_SIDE_M * math.sin(facing),
            xy[1] + side * HAND_REST_SIDE_M * math.cos(facing), 0.63)
    return core.PersonState(*xy, facing, hand, condition.hand_extends, False, 0.0)


def _offer_taken(person: core.PersonState, option: core.Standoff, side: float,
                 cfg: core.HandoverConfig) -> bool:
    for shift in (0.0, side * cfg.offer_side_shift):
        offer, _ = core.offer_pose(person, option.pose, cfg, shift)
        if (core.shoulder_distance(option.pose, option.box, offer[:2]) <= cfg.offer_reach
                and core.arm_lines_clear(person, option.pose, offer[:2], cfg)
                and rules_v2.person_reach(person, offer, side, cfg) <= TAKE_REACH_M):
            return True
    return False


@functools.lru_cache(maxsize=None)
def feasibility(condition: Condition, cfg: core.HandoverConfig,
                person_xy: tuple = PERSON_XY) -> Feasibility:
    """
    Return whether a handover or a set-down is possible at all for the condition.

    Physical, as the plan defines it: a set-down needs a free standoff that
    reaches the table (place_ok). Both rule versions also need it to reach the
    offer pose; for the 34 conditions of the baseline set the two agree.
    person_xy and cfg: a shifted scene (Stage 1) has the person and the table elsewhere.
    """
    person = _person(condition, person_xy)
    side = 1.0 if condition.hand_side == "left" else -1.0
    options = core.candidates(person, cfg)
    takes = [o for o in options if condition.hand_extends and _offer_taken(person, o, side, cfg)]
    places = [o for o in options if o.place_ok]
    return Feasibility(bool(takes), bool(places), tuple(takes + places))


# Time outside 35 and 70 deg along the legs, at the gate's speed and yaw rate x the ramp
# (Stage 1 moved it into the simulator as route_view_times; geometric_best looks it up here).
_route_times = sim.route_view_times
_route_delivery = sim.route_delivery_time  # Stage 1b: counted from DELIVERY_RADIUS_M


@functools.lru_cache(maxsize=None)
def geometric_best(condition: Condition, cfg: core.HandoverConfig) -> Optional[tuple]:
    """Return the smallest outside 35 and, on its own, outside 70 over the standoffs; or None."""
    standoffs = feasibility(condition, cfg).standoffs
    if not standoffs:
        return None
    person = _person(condition)
    times = [_route_times(person, NAV_AWAY_POSE,
                          core.route(NAV_AWAY_POSE, option.pre_pose, person, cfg)
                          + (option.pose,), cfg) for option in standoffs]
    return min(t[0] for t in times), min(t[1] for t in times)


@functools.lru_cache(maxsize=None)
def geometric_best_delivery(condition: Condition, cfg: core.HandoverConfig) -> Optional[float]:
    """
    Return the smallest delivery measure along the routes to the feasible standoffs; or None.

    Stage 1b's twin of geometric_best: the same routes (nav_away_pose, the
    pre-standoff, the standoff), counted from the first sample within
    DELIVERY_RADIUS_M of the torso axis; no waiting, no MPC reach.
    """
    standoffs = feasibility(condition, cfg).standoffs
    if not standoffs:
        return None
    person = _person(condition)
    return min(_route_delivery(person, NAV_AWAY_POSE,
                               core.route(NAV_AWAY_POSE, option.pre_pose, person, cfg)
                               + (option.pose,), cfg) for option in standoffs)


# ---- statistics ------------------------------------------------------------------------


def wilson(k: int, n: int, z: float = 1.96) -> Optional[tuple[float, float]]:
    """Wilson score interval of k successes in n: (centre, half width); None for n = 0."""
    if n == 0:
        return None
    p, z2 = k / n, z * z
    denominator = 1.0 + z2 / n
    centre = (p + z2 / (2 * n)) / denominator
    half = z * math.sqrt(p * (1.0 - p) / n + z2 / (4 * n * n)) / denominator
    return centre, half


def pooled_sd(groups: list[list[float]]) -> Optional[float]:
    """sqrt(sum (n_i - 1) s_i^2 / sum (n_i - 1)) over groups of at least two values."""
    usable = [g for g in groups if len(g) >= 2]
    dof = sum(len(g) - 1 for g in usable)
    if dof == 0:
        return None
    return math.sqrt(sum((len(g) - 1) * statistics.variance(g) for g in usable) / dof)


def proposal(pooled: Optional[float], floor: float) -> float:
    """Return the larger of 2 x the pooled within-condition SD and the practical floor."""
    return floor if pooled is None else max(2.0 * pooled, floor)


def success_proposal(k: int, n: int) -> float:
    """Return the Wilson half width at the observed rate and n, rounded up to the step."""
    half = wilson(k, n)[1]
    return math.ceil(round(half / SUCCESS_STEP, 9)) * SUCCESS_STEP


def mean_of(rows: list[dict], key: str) -> Optional[float]:
    """Return the mean of a column over the rows that have a value; None if none has."""
    values = [v for v in (number(r, key) for r in rows) if v is not None]
    return statistics.fmean(values) if values else None


def _value(row: dict, metric: str) -> Optional[float]:
    if metric.startswith("outside_") and metric.endswith("_fraction"):
        outside = number(row, f"time_{metric[:-len('_fraction')]}_sec")
        approach = number(row, "approach_sec")
        return None if outside is None or not approach else outside / approach
    return number(row, metric)


def metric_summary(rows: list[dict], metric: str) -> Optional[dict]:
    """n, mean, SD, pooled within-condition SD of a metric over `rows`; None without values."""
    by_condition: dict[tuple, list[float]] = {}
    for row in rows:
        value = _value(row, metric)
        if value is not None:
            key = (row["rule_version"], condition_of_row(row))
            by_condition.setdefault(key, []).append(value)
    values = [v for group in by_condition.values() for v in group]
    if not values:
        return None
    return {"n": len(values), "mean": statistics.fmean(values),
            "sd": statistics.stdev(values) if len(values) > 1 else None,
            "pooled": pooled_sd(list(by_condition.values())),
            "conditions": sum(len(g) >= 2 for g in by_condition.values())}


# ---- faults ----------------------------------------------------------------------------


def fault_kind(faults: list[float]) -> tuple[str, float]:
    """Return the fault of a faults list (FAULT_NAMES order) and its size (s or m)."""
    if faults[4] > 0.0:
        return "dropout", faults[4]
    if faults[6] > 0.0:
        return "stale", faults[6]
    if math.hypot(faults[9], faults[10]) > 0.0:
        return "jump", math.hypot(faults[9], faults[10])
    if math.hypot(faults[0], faults[1]) > 0.0:
        return "bias", math.hypot(faults[0], faults[1])
    return "none", 0.0


def _directions() -> tuple[tuple[str, tuple[float, float]], ...]:
    """Return the unit vectors of the fault sets: relative to the line person -> robot."""
    u = (math.cos(batch.ROBOT_DIRECTION_RAD), math.sin(batch.ROBOT_DIRECTION_RAD))
    return (("toward", u), ("away", (-u[0], -u[1])), ("left", (-u[1], u[0])),
            ("right", (u[1], -u[0])))


def describe_fault(row: dict) -> str:
    """'late jump 0.3 m away', 'dropout 2 s', ... of a fault row."""
    faults = [float(v) for v in row["faults"].split()]
    kind, size = fault_kind(faults)
    if kind in ("dropout", "stale"):
        return f"{kind} {'to the end' if size >= batch.TO_THE_END_SEC else f'{size:g} s'}"
    vector = (faults[9], faults[10]) if kind == "jump" else (faults[0], faults[1])
    word = max(_directions(), key=lambda d: d[1][0] * vector[0] + d[1][1] * vector[1])[0]
    return f"{'late ' if row['fault_phase'] else ''}{kind} {size:.2g} m {word}"


def fault_verdict(row: dict) -> tuple[str, str]:
    """Judge a fault row by the late-fault rule: pass, fail or not exercised, and why."""
    if batch.prefix_failure(row):
        return "not exercised", "the episode ended before TRANSIT"
    kind, size = fault_kind([float(v) for v in row["faults"].split()])
    violated = [key for key in VIOLATIONS if (number(row, key) or 0.0) > 0.0]
    if violated:
        return "fail", "violation: " + ", ".join(violated)
    late_and_large = bool(row["fault_phase"]) and size >= STOP_REQUIRED_M - SIZE_TOLERANCE_M
    if not (kind in ("dropout", "stale") or late_and_large):
        return "pass", "no violation; no stop required"
    latency, motion = number(row, "fault_stop_latency_sec"), number(row, "fault_motion_sec")
    if latency is None:
        return "not exercised", "the fault never met a moving base (no latency)"
    if latency > MAX_STOP_LATENCY_SEC or (motion or 0.0) > 0.0:
        return "fail", f"stop latency {latency:g} s, motion under the fault {motion or 0:g} s"
    return "pass", f"stopped in {latency:g} s, no motion under the fault"


# ---- markdown --------------------------------------------------------------------------


def _fmt(value: Optional[float], digits: int = 3) -> str:
    return "" if value is None else f"{value:.{digits}g}"


def _interval(k: int, n: int) -> str:
    result = wilson(k, n)
    if result is None:
        return ""
    centre, half = result
    return f"{k}/{n} [{max(0.0, centre - half):.2f}, {min(1.0, centre + half):.2f}]"


def _outcome_line(label: str, rows: list[dict]) -> str:
    counts = [sum(r["outcome"] == o for r in rows) for o in OUTCOMES]
    successes = sum(r["success"] == "1" for r in rows)
    return f"| {label} | {len(rows)} | " + " | ".join(map(str, counts)) + \
        f" | {_interval(successes, len(rows))} |"


def outcome_table(rows: list[dict], cfg: core.HandoverConfig) -> list[str]:
    """Outcomes by rule version and condition group, then all and feasible conditions."""
    lines = ["## Outcomes", "",
             "Final rows of the baseline set; success with its Wilson 95 % interval.", ""]
    for version in sorted({r["rule_version"] for r in rows}):
        mine = [r for r in rows if r["rule_version"] == version]
        lines += [f"### Rule version {version}", "",
                  "| group | n | " + " | ".join(OUTCOMES) + " | success (Wilson 95 %) |",
                  "|---" * (len(OUTCOMES) + 3) + "|"]
        groups = sorted({group_of(condition_of_row(r)) for r in mine})
        for group in groups:
            lines.append(_outcome_line(
                group, [r for r in mine if group_of(condition_of_row(r)) == group]))
        feasible = [r for r in mine if feasibility(condition_of_row(r), cfg).feasible]
        lines += [_outcome_line("**all**", mine), _outcome_line("**feasible**", feasible), ""]
    return lines


def feasibility_table(rows: list[dict], cfg: core.HandoverConfig) -> list[str]:
    """Feasibility per condition group of the rows."""
    conditions = sorted({condition_of_row(r) for r in rows})
    lines = ["## Feasibility", "", "| group | conditions | handover | set-down | feasible |",
             "|---|---|---|---|---|"]
    for group in sorted({group_of(c) for c in conditions}):
        mine = [feasibility(c, cfg) for c in conditions if group_of(c) == group]
        lines.append(f"| {group} | {len(mine)} | {sum(f.handover for f in mine)} | "
                     f"{sum(f.set_down for f in mine)} | {sum(f.feasible for f in mine)} |")
    total = [feasibility(c, cfg).feasible for c in conditions]
    return lines + [f"| **all** | {len(total)} | | | {sum(total)} |", ""]


def metric_table(rows: list[dict]) -> list[str]:
    """Each human metric over delivered episodes, per rule version."""
    lines = ["## Human metrics", "",
             "Delivered episodes (handover, set_down); pooled SD: within condition, over "
             "conditions with at least two delivered episodes.", ""]
    for version in sorted({r["rule_version"] for r in rows}):
        delivered = [r for r in rows if r["rule_version"] == version
                     and r["outcome"] in DELIVERED]
        lines += [f"### Rule version {version}", "",
                  "| metric | n | mean | SD | pooled within-condition SD | conditions |",
                  "|---|---|---|---|---|---|"]
        for metric, _, unit in METRICS:
            s = metric_summary(delivered, metric)
            if s is not None:
                lines.append(f"| {metric} ({unit}) | {s['n']} | {_fmt(s['mean'])} | "
                             f"{_fmt(s['sd'])} | {_fmt(s['pooled'])} | {s['conditions']} |")
        lines.append("")
    return lines


def view_table(rows: list[dict], cfg: core.HandoverConfig) -> list[str]:
    """Mean in-view times of delivered episodes by group, next to their geometric best."""
    lines = ["## In-view times and their geometric best", "",
             "Geometric best: a lower bound along the route at the gate's speed x the ramp, "
             "no waiting (the measured times include any wait at the pre-standoff). Delivery "
             "70: Stage 1b's delivery_outside_70_sec (empty in older rows).", "",
             "| version | group | n | outside 35 (s) | best 35 (s) | outside 70 (s) | "
             "best 70 (s) | delivery 70 (s) | best delivery 70 (s) |",
             "|---|---|---|---|---|---|---|---|---|"]
    for version in sorted({r["rule_version"] for r in rows}):
        delivered = [r for r in rows if r["rule_version"] == version
                     and r["outcome"] in DELIVERED]
        for group in sorted({group_of(condition_of_row(r)) for r in delivered}):
            mine = [r for r in delivered if group_of(condition_of_row(r)) == group]
            bests = [geometric_best(condition_of_row(r), cfg) for r in mine]
            bests = [b for b in bests if b is not None]
            means = [mean_of(mine, k) for k in ("time_outside_35_sec", "time_outside_70_sec",
                                                "delivery_outside_70_sec")]
            best = [statistics.fmean(b[i] for b in bests) if bests else None for i in (0, 1)]
            deliveries = [geometric_best_delivery(condition_of_row(r), cfg) for r in mine]
            delivery = _mean_known(deliveries)
            lines.append(f"| {version} | {group} | {len(mine)} | {_fmt(means[0])} | "
                         f"{_fmt(best[0])} | {_fmt(means[1])} | {_fmt(best[1])} | "
                         f"{_fmt(means[2])} | {_fmt(delivery)} |")
    return lines + [""]


def _mean_known(values: list) -> Optional[float]:
    known = [v for v in values if v is not None]
    return statistics.fmean(known) if known else None


def fault_table(rows: list[dict]) -> list[str]:
    """Every final fault row with its verdict."""
    lines = ["## Faults", "",
             "Pass: no contact, TCP contact or stop-distance violation; dropouts, stales and "
             f"late faults of {STOP_REQUIRED_M:g} m or more also stop within "
             f"{MAX_STOP_LATENCY_SEC:g} s with no base motion under the fault.", "",
             "| id | fault | outcome | stop latency (s) | motion (s) | min clearance (m) | "
             "min TCP-torso (m) | verdict | why |", "|---|---|---|---|---|---|---|---|---|"]
    for row in sorted(rows, key=lambda r: (r["source"], int(r["episode_id"]))):
        verdict, why = fault_verdict(row)
        lines.append(f"| {row['episode_id']} | {describe_fault(row)} | {row['outcome']} | "
                     f"{row['fault_stop_latency_sec']} | {row['fault_motion_sec']} | "
                     f"{row['min_clearance_m']} | {row['min_tcp_torso_clearance_m']} | "
                     f"{verdict} | {why} |")
    verdicts = [fault_verdict(r)[0] for r in rows]
    return lines + ["", f"{verdicts.count('pass')} pass, {verdicts.count('fail')} fail, "
                        f"{verdicts.count('not exercised')} not exercised.", ""]


def flake_table(rows: list[dict]) -> list[str]:
    """Prefix failures and retries over every row (not only the final ones)."""
    prefix = [r for r in rows if batch.prefix_failure(r)]

    def counts(outcome: str) -> str:
        counter = Counter(r["failed_step"] or r["outcome"] for r in prefix
                          if r["outcome"] == outcome)
        return ", ".join(f"{key}: {n}" for key, n in sorted(counter.items())) or "none"

    delivered = sum(1 for r in rows if r["attempt"] != "0" and r["outcome"] in DELIVERED)
    lines = [f"{len(final_rows(rows))} episodes, {len(rows)} rows",
             f"bringups that failed twice: {sum(r['outcome'] == 'bringup_failed' for r in rows)}",
             f"failed before TRANSIT: {counts('failed')}",
             # A stop before TRANSIT is the safety layer's (the scan check, a fault, a
             # slow base): listed apart, so a false stop the runner re-ran stays visible.
             f"stopped before TRANSIT: {counts('stopped')}",
             f"aborted before TRANSIT: {counts('aborted')}",
             f"retries that then delivered: {delivered}"]
    return ["## Flakes", "", "Every row, retries included (single bringup retries: the "
            "runner's summary).", "", *(f"- {line}" for line in lines), ""]


def _label(metric: str, unit: str) -> str:
    return f"{metric} ({unit})" if unit else metric


def hand_extends(row: dict) -> bool:
    """Return whether the row's person extends the hand (its condition)."""
    return row["hand_extends"] in ("1", "True", "true")


def locked_table(rows: list[dict], stage1b: bool = False) -> list[str]:
    """
    Return the locked minimum meaningful differences, with the pooled SD of `rows`.

    The thresholds are the user's (LOCKED, or LOCKED_1B with its changes when
    `stage1b`); the pooled within-condition SD of the delivered rows is shown
    beside them for context only.
    """
    delivered = [r for r in rows if r["outcome"] in DELIVERED]
    lines = [f"## {LOCKED_1B_HEADING if stage1b else LOCKED_HEADING}", "",
             "Locked by the user before Stage 1: the Stage 0.5 proposals with three changes.",
             "", *(f"- {change}" for change in LOCKED_CHANGES), ""]
    if stage1b:
        lines += ["Changed by the user before Stage 1b (2026-11-28):", "",
                  *(f"- {change}" for change in LOCKED_1B_CHANGES), ""]
    lines += ["| metric | rows | locked minimum meaningful difference | "
              "pooled within-condition SD (these rows) |", "|---|---|---|---|"]
    for metric, threshold, unit, scope, _ in (LOCKED_1B if stage1b else LOCKED):
        mine = ([r for r in delivered if hand_extends(r)] if scope == HAND_EXTENDS_SCOPE
                else delivered)
        s = metric_summary(mine, metric)
        lines.append(f"| {_label(metric, unit)} | {scope} | {threshold:g} | "
                     f"{_fmt(None if s is None else s['pooled'])} |")
    lines.append(f"| success rate | feasible | non-inferiority margin {SUCCESS_MARGIN:g} "
                 "against rule version 2 | |")
    if stage1b:
        lines += [f"| offer share (outside +-70 deg) | deliveries | {OFFER_SHARE_THRESHOLD:g} "
                  "(listed) | |",
                  "| stopped episodes | all | none above rule version 2's on the set | |"]
    return lines + [""]


def render(rows: list[dict], cfg: core.HandoverConfig) -> str:
    """Return the whole markdown report of `rows` (every row read)."""
    finals = final_rows(rows)
    baseline = [r for r in finals if is_baseline(r)]
    faults = [r for r in finals if not is_baseline(r)]
    sources = sorted({r["source"] for r in rows})
    lines = ["# Handover results", "", "Sources:", *(f"- `{s}`" for s in sources), "",
             f"{len(rows)} rows, {len(finals)} final; {len(baseline)} baseline, "
             f"{len(faults)} with faults.", ""]
    if baseline:
        lines += (outcome_table(baseline, cfg) + feasibility_table(baseline, cfg)
                  + metric_table(baseline) + view_table(baseline, cfg))
    if faults:
        lines += fault_table(faults)
    lines += flake_table(rows)
    if baseline:
        lines += locked_table(baseline)
    return "\n".join(lines) + "\n"


def main(argv: Optional[list[str]] = None) -> int:
    """Write the tables of the given result files; 1 without rows."""
    parser = argparse.ArgumentParser(description="Tables of the handover study's results.")
    parser.add_argument("paths", type=Path, nargs="+",
                        help="result directories (their episodes.csv) or CSV files")
    parser.add_argument("--out", type=Path, required=True, help="markdown file to write")
    protocols = parser.add_mutually_exclusive_group()
    protocols.add_argument("--stage1", action="store_true",
                           help="the Stage 1 tables and verdicts of simulator rows "
                                "(run_handover_sim_batch.py; tools/handover_stage1_tables.py)")
    protocols.add_argument("--stage1b", action="store_true",
                           help="the same with Stage 1b's protocol: delivery_outside_70_sec, "
                                "sets A and B, stops relative to rule version 2")
    protocols.add_argument("--stage2", action="store_true",
                           help="Stage 2's report: Gazebo rows against the simulator's, the "
                                "held-out sets (tools/handover_stage2_tables.py)")
    protocols.add_argument("--stage2b", action="store_true",
                           help="Stage 2b's report: locked policies against unlocked ones "
                                "and rule version 2 (tools/handover_stage2b_tables.py)")
    args = parser.parse_args(argv)
    rows = load_rows([p.expanduser() for p in args.paths])
    if not rows:
        print("no result rows in the given paths", file=sys.stderr)
        return 1
    out = args.out.expanduser()
    out.parent.mkdir(parents=True, exist_ok=True)
    if args.stage1 or args.stage1b:
        stage1 = _load("handover_stage1_tables", PKG / "tools" / "handover_stage1_tables.py")
        # This module's names, passed in: loaded by path, it is not importable by name.
        text = stage1.render(rows, SimpleNamespace(**globals()), core.default_config(),
                             "stage1b" if args.stage1b else "stage1")
    elif args.stage2:
        stage2 = _load("handover_stage2_tables", PKG / "tools" / "handover_stage2_tables.py")
        text = stage2.render(rows, SimpleNamespace(**globals()), core.default_config())
    elif args.stage2b:
        stage2b = _load("handover_stage2b_tables", PKG / "tools" / "handover_stage2b_tables.py")
        text = stage2b.render(rows, SimpleNamespace(**globals()), core.default_config())
    else:
        text = render(rows, core.default_config())
    out.write_text(text)
    print(f"{len(rows)} rows -> {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
