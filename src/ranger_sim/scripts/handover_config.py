"""
Configuration of the handover study: the shared parameters and their checks.

SHARED_DEFAULTS mirrors the `/**` section of config/handover.yaml (each node
declares every key in a loop; test/test_handover_core.py checks that the two
agree); config_from_parameters() turns the parameter values into a checked,
frozen HandoverConfig and names the key of the first bad value. Every value
is a starting value (the YAML says where each comes from). Pure: no rclpy.

handover_core.py loads this file by path and re-exports its public names
(core.SHARED_DEFAULTS, core.config_from_parameters, ...): use those.
Simulation only.
"""

import dataclasses
import math

Rect = tuple[float, float, float, float]  # x_min, y_min, x_max, y_max
RECT_KEYS = ("base_obstacles", "base_keepouts", "arm_keepouts", "table_keepouts")
SINGLE_RECT_KEYS = ("footprint", "table_top")

# Parameter name -> default of every shared key of config/handover.yaml (`/**`).
# The nodes declare these in a loop; the YAML is the documented source.
SHARED_DEFAULTS: dict = {
    "offer_height": 0.80,
    "offer_distance": 0.45,
    "candidate_distances": [0.5, 0.6, 0.7, 0.8, 0.9],
    "candidate_bearings": [-1.5708, -1.0472, -0.6109, 0.0, 0.6109, 1.0472, 1.5708],
    "view_comfort": 0.6109,
    "view_limit": 1.2217,
    "stop_distance": 0.15,
    "tcp_height_cap": 1.00,
    "person_torso_radius": 0.22,
    "person_leg_length": 0.45,
    "ramp_near": 0.5,
    "ramp_far": 1.5,
    "scale_near": 0.3,
    "person_timeout": 0.3,
    "max_body_jump": 0.15,
    "jump_hold_sec": 1.0,
    "hand_wait_sec": 3.0,
    "take_timeout_sec": 10.0,
    "rechoose_facing": 0.6109,
    "max_rechoices": 2,
    "place_min": 0.35,
    "place_reach": 0.55,
    "place_edge_inset": 0.10,
    "place_free_radius": 0.06,
    "place_tcp_height": 0.871,
    "place_hover_height": 0.962,
    "nav_backoff": 0.30,
    "route_margin": 0.35,
    "box_half": 0.12,
    "static_margin": 0.05,
    "yaw_margin": 0.10,
    "offer_reach": 0.58,
    "robot_place_reach": 0.48,
    "footprint": [-0.34, -0.25, 0.394, 0.25],
    "base_obstacles": [0.271, -1.098, 0.737, -0.614, -1.273, -2.859, -0.228, -2.02,
                       -0.30, -3.40, 2.60, -3.05],
    "base_keepouts": [0.93, -1.20, 1.60, 0.60],
    "arm_keepouts": [0.271, -1.06, 0.34, -0.66],
    "table_top": [0.90, -1.20, 1.60, 0.60],
    "table_keepouts": [1.111, -1.069, 1.480, -0.738],
    # Rule version 2 (handover_rules_v2.py) and the recorder's TCP check (Stage 0.5).
    "offer_side_shift": 0.10,
    "offer_person_reach": 0.60,
    "person_shoulder_offset": 0.18,
    "person_shoulder_height": 1.00,
    "hand_wait_long_sec": 12.0,
}
# The baseline's phases (handover_baseline.py ~/phase); a fault may arm at one of them.
PHASES = ("PICK", "AWAY", "TRANSIT", "APPROACH", "OFFER", "PLACE", "WAIT", "RELEASE",
          "RETREAT")
SCAN_CHECKS = ("off", "observe", "enforce")
RULE_VERSIONS = (1, 2, 3, 4)  # 3, 4: handover_rules_v3.py (Stage 1)
INTEGER_KEYS = frozenset({"max_rechoices"})
LIST_KEYS = frozenset({"candidate_distances", "candidate_bearings", *RECT_KEYS,
                       *SINGLE_RECT_KEYS})
# Scalars that may be zero or negative: the offer height is a world z.
SIGNED_KEYS = frozenset({"offer_height"})


@dataclasses.dataclass(frozen=True)
class Ramp:
    """Requested speed scale: scale_near at clearance <= near, 1.0 at >= far, linear between."""

    near: float  # m
    far: float  # m
    scale_near: float


@dataclasses.dataclass(frozen=True)
class HandoverConfig:
    """Every threshold of the study (config/handover.yaml); see config_from_parameters."""

    offer_height: float  # world z of the offered TCP
    offer_distance: float  # torso axis -> offer point, plan view
    candidate_distances: tuple[float, ...]  # torso axis -> footprint front edge
    candidate_bearings: tuple[float, ...]  # rad, relative to the facing, + = person's left
    view_comfort: float  # rad
    view_limit: float  # rad
    stop_distance: float  # footprint -> capsule, hard stop
    tcp_height_cap: float  # odom z, hard
    person_torso_radius: float
    person_leg_length: float
    ramp: Ramp
    person_timeout: float  # s
    max_body_jump: float  # m between two samples
    jump_hold_sec: float
    hand_wait_sec: float
    take_timeout_sec: float
    rechoose_facing: float  # rad
    max_rechoices: int
    place_min: float  # torso axis -> place point, plan view
    place_reach: float
    place_edge_inset: float
    place_free_radius: float
    place_tcp_height: float  # odom z
    place_hover_height: float  # odom z above the place point before lowering
    nav_backoff: float  # standoff -> navigation goal, away from the person
    route_margin: float  # footprint -> capsule along a base route
    box_half: float  # MPC base box half width around the standoff
    static_margin: float
    yaw_margin: float  # rad, the standoff is checked at yaw +- this
    offer_reach: float  # shoulder -> offer point, plan view, reach proxy
    robot_place_reach: float  # shoulder -> place point, plan view, reach proxy
    footprint: Rect  # base_footprint frame
    base_obstacles: tuple[Rect, ...]  # odom; the footprint keeps static_margin
    base_keepouts: tuple[Rect, ...]  # odom; the footprint may not overlap
    arm_keepouts: tuple[Rect, ...]  # odom; no shoulder/torso -> offer line crosses
    table_top: Rect  # odom
    table_keepouts: tuple[Rect, ...]  # odom; objects on the table
    offer_side_shift: float  # m: version 2 shifts the offer this far to the hand's side
    offer_person_reach: float  # m: version 2's shoulder -> offer limit (3D)
    person_shoulder_offset: float  # m: shoulder beside the torso axis, to either side
    person_shoulder_height: float  # world z of the shoulder
    hand_wait_long_sec: float  # s: version 2 offers without a hand after this long


def check_choice(name: str, value, choices) -> None:
    """Raise ValueError naming `name` unless `value` is one of `choices`."""
    if isinstance(value, bool) or value not in choices:
        raise ValueError(f"{name} must be one of {list(choices)}, got {value!r}")


# ---- configuration --------------------------------------------------------------


def _number(key: str, value) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{key} must be a number, got {value!r}")
    if not math.isfinite(value):
        raise ValueError(f"{key} must be finite, got {value}")
    return float(value)


def _numbers(key: str, value) -> tuple[float, ...]:
    if isinstance(value, (str, bytes)) or not hasattr(value, "__len__"):
        raise ValueError(f"{key} must be a list of numbers, got {value!r}")
    numbers = tuple(_number(key, v) for v in value)
    if not numbers:
        raise ValueError(f"{key} must not be empty")
    return numbers


def _rects(key: str, value) -> tuple[Rect, ...]:
    flat = _numbers(key, value)
    if len(flat) % 4:
        raise ValueError(f"{key}: {len(flat)} values is not a multiple of 4 "
                         "(x_min, y_min, x_max, y_max per rectangle)")
    rects = tuple(flat[i:i + 4] for i in range(0, len(flat), 4))
    for x_min, y_min, x_max, y_max in rects:
        if not (x_min < x_max and y_min < y_max):
            raise ValueError(f"{key} needs x_min < x_max and y_min < y_max, got {list(flat)}")
    return rects


def parse_rects(key: str, value) -> tuple[Rect, ...]:
    """Return a flat [x_min, y_min, x_max, y_max, ...] list as rectangles; ValueError names key."""
    return _rects(key, value)


def _parse(key: str, value):
    if key in INTEGER_KEYS:
        if isinstance(value, bool) or not isinstance(value, int) or value < 0:
            raise ValueError(f"{key} must be a non-negative integer, got {value!r}")
        return value
    if key in RECT_KEYS:
        return _rects(key, value)
    if key in SINGLE_RECT_KEYS:
        rects = _rects(key, value)
        if len(rects) != 1:
            raise ValueError(f"{key} must be one rectangle (4 values), got {list(value)}")
        return rects[0]
    if key in LIST_KEYS:
        return _numbers(key, value)
    number = _number(key, value)
    if key not in SIGNED_KEYS and number <= 0.0:
        raise ValueError(f"{key} must be positive, got {number}")
    return number


def _check_relations(v: dict) -> None:
    if min(v["candidate_distances"]) <= 0.0:
        raise ValueError(f"candidate_distances must be positive, got {v['candidate_distances']}")
    if max(abs(b) for b in v["candidate_bearings"]) > math.pi:
        raise ValueError(f"candidate_bearings must be within [-pi, pi], "
                         f"got {v['candidate_bearings']}")
    x_min, y_min, x_max, y_max = v["footprint"]
    if not (x_min < 0.0 < x_max and y_min < 0.0 < y_max):
        raise ValueError(f"footprint must contain base_footprint's origin, got {v['footprint']}")
    for low, high in (("ramp_near", "ramp_far"), ("place_min", "place_reach"),
                      ("view_comfort", "view_limit"), ("hand_wait_sec", "hand_wait_long_sec")):
        if not v[low] < v[high]:
            raise ValueError(f"{low} must be less than {high}, got {v[low]} and {v[high]}")
    if v["scale_near"] > 1.0:
        raise ValueError(f"scale_near must be at most 1, got {v['scale_near']}")


def config_from_parameters(values: dict) -> HandoverConfig:
    """Return the checked config of the shared parameters; ValueError naming the bad key."""
    missing = sorted(set(SHARED_DEFAULTS) - set(values))
    if missing:
        raise ValueError(f"{missing[0]} is missing")
    v = {key: _parse(key, values[key]) for key in SHARED_DEFAULTS}
    _check_relations(v)
    ramp = Ramp(v.pop("ramp_near"), v.pop("ramp_far"), v.pop("scale_near"))
    return HandoverConfig(ramp=ramp, **v)


def default_config() -> HandoverConfig:
    """Return the config of SHARED_DEFAULTS."""
    return config_from_parameters(SHARED_DEFAULTS)
