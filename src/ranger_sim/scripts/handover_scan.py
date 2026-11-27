"""
The scan check of handover_safety (Stage 0.5, docs/sim_handover_baseline.md).

Compares the simulated 2D scan (/scan, sensor nav_scan on base_link: plan-view
origin and yaw of the base, a plane 0.63 m above base_footprint) with the
MEASURED person, so that a wrong person position cannot hide a body next to
the robot. It does not detect a person: it explains the scan's points.

Each point within scan_range is, in this order:
  blind     within scan_blind_half_angle of the base's heading (the arm is there)
  own       within scan_self_margin of the footprint (the arm, the gripper); its
            beam is blocked, as is every beam reading NaN or under range_min
  static    within scan_static_tolerance of a scan_static rectangle (the chair's
            armrests and backrest, the table, walls: what the plane cuts)
  person    else, within scan_person_tolerance of the measured capsule
  stranger  else
The person is `expected` when one of its capsule axis samples (0.4, 0.6, 0.8,
1.0 of person_leg_length ahead of the torso axis) is within scan_range, off
every grown static rectangle, outside the blind sector, on an unblocked beam,
and the line from the sensor to it crosses no grown static rectangle.

ScanCheck, each rule over scan_confirm consecutive scans:
  (a) an unexplained point within stop_distance of the footprint
      -> "scan: object inside the stop distance"
  (b1) expected, and fewer than scan_min_points person points
      -> "scan: nothing at the measured person": reported and no agreement, but
      NOT a stop. As a stop it froze the base where an armrest hides the lap
      (the facing-0 offer start, 1.35 m out, 2 points; Gazebo, 2026-11-26), and a
      frozen base never sees more. A person elsewhere than measured shows as (a)
      or (b2) where they really are; in the late-fault runs every detection was
      (b2) or a jump hold.
  (b2) scan_min_points strangers within scan_zone_radius of the measured torso
      axis -> "scan: object where no person is measured"
  no scan fresher than scan_timeout -> "scan stale".
Stops: (a), (b2) and stale.
Agreement: expected, enough person points and no (b2), for scan_confirm
scans. States: AGREE, BLIND (not expected: never agreement), UNSURE (not yet
confirmed either way), STALE, MISMATCH: <reason>.

The smallest error it can see is about scan_person_tolerance + 0.05 m (the
capsule is wider than the torso and the lap). A software interlock in a
simulation: not a safety-rated function, no redundancy, nothing here may be
reused on hardware as a safety measure. Pure: no rclpy; loads handover_core.py
by path. Every threshold is a starting value.
"""

import dataclasses
import importlib.util
import math
from pathlib import Path
from typing import Optional


def _load_core():
    # resolve(): with --symlink-install this file is a link into the source tree.
    path = Path(__file__).resolve().with_name("handover_core.py")
    spec = importlib.util.spec_from_file_location("handover_core", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


core = _load_core()

AXIS_FRACTIONS = (0.4, 0.6, 0.8, 1.0)  # capsule axis samples, of person_leg_length
REASON_STALE = "scan stale"
REASON_NEAR = "scan: object inside the stop distance"
REASON_MISSING = "scan: nothing at the measured person"
REASON_STRANGER = "scan: object where no person is measured"
OFF, AGREE, BLIND, UNSURE, STALE = "OFF", "AGREE", "BLIND", "UNSURE", "STALE"
MISMATCH = "MISMATCH: "
# handover_safety parameters of the scan check (config/handover.yaml, handover_safety).
SCAN_INTEGER_KEYS = frozenset({"scan_min_points", "scan_confirm"})
SCAN_DEFAULTS: dict = {
    # armrests (2), backrest, the table's end frames (the plane misses its top),
    # refrigerator, south wall: sections at z 0.62.
    "scan_static": [0.336, -1.093, 0.691, -1.037, 0.332, -0.681, 0.688, -0.620,
                    0.271, -1.06, 0.352, -0.66, 1.082, -1.045, 1.418, 0.439,
                    -1.273, -2.859, -0.228, -2.02, -0.30, -3.40, 2.60, -3.05],
    "scan_static_tolerance": 0.05,
    "scan_person_tolerance": 0.08,
    "scan_self_margin": 0.03,
    "scan_blind_half_angle": 0.0,
    "scan_range": 2.5,
    "scan_zone_radius": 1.0,
    "scan_min_points": 3,
    "scan_confirm": 2,
    "scan_timeout": 0.5,
}


@dataclasses.dataclass(frozen=True)
class ScanConfig:
    """The scan check's thresholds (see SCAN_DEFAULTS and config/handover.yaml)."""

    static: tuple[core.Rect, ...]  # odom
    static_tolerance: float  # m
    person_tolerance: float  # m
    self_margin: float  # m
    blind_half_angle: float  # rad
    range: float  # m
    zone_radius: float  # m
    min_points: int
    confirm: int
    timeout: float  # s


def scan_config_from_parameters(values: dict) -> ScanConfig:
    """Return the checked scan config; ValueError naming the bad key."""
    for key in sorted(SCAN_INTEGER_KEYS):
        value = values[key]
        if isinstance(value, bool) or not isinstance(value, int) or value < 1:
            raise ValueError(f"{key} must be a positive integer, got {value!r}")
    numbers = {}
    for key in ("scan_static_tolerance", "scan_person_tolerance", "scan_self_margin",
                "scan_blind_half_angle", "scan_range", "scan_zone_radius", "scan_timeout"):
        value = values[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not (
                math.isfinite(value) and value >= 0.0):
            raise ValueError(f"{key} must be a finite number >= 0, got {value!r}")
        numbers[key] = float(value)
    if numbers["scan_blind_half_angle"] > math.pi:
        raise ValueError(f"scan_blind_half_angle must be at most pi, "
                         f"got {numbers['scan_blind_half_angle']}")
    for key in ("scan_range", "scan_timeout"):
        if numbers[key] <= 0.0:
            raise ValueError(f"{key} must be positive, got {numbers[key]}")
    return ScanConfig(
        static=core.parse_rects("scan_static", values["scan_static"]),
        static_tolerance=numbers["scan_static_tolerance"],
        person_tolerance=numbers["scan_person_tolerance"],
        self_margin=numbers["scan_self_margin"],
        blind_half_angle=numbers["scan_blind_half_angle"], range=numbers["scan_range"],
        zone_radius=numbers["scan_zone_radius"], min_points=values["scan_min_points"],
        confirm=values["scan_confirm"], timeout=numbers["scan_timeout"])


def default_scan_config() -> ScanConfig:
    """Return the config of SCAN_DEFAULTS."""
    return scan_config_from_parameters(SCAN_DEFAULTS)


@dataclasses.dataclass(frozen=True)
class Scan:
    """The fields of a sensor_msgs/LaserScan the check uses."""

    ranges: tuple[float, ...]
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float


@dataclasses.dataclass(frozen=True)
class ScanView:
    """One scan explained: point counts per class and whether the person should show."""

    expected: bool
    person: int
    strangers_in_zone: int
    near: int  # unexplained points within stop_distance of the footprint
    stranger: int
    static: int
    own: int
    blind: int
    stranger_box: Optional[core.Rect]  # odom bounds of the strangers in the zone


def _grown(rect: core.Rect, margin: float) -> core.Rect:
    return rect[0] - margin, rect[1] - margin, rect[2] + margin, rect[3] + margin


def _beam(scan: Scan, angle: float) -> int:
    """Return the index of the beam nearest `angle` (rad, base frame)."""
    count = len(scan.ranges)
    return round(core.wrap_angle(angle - scan.angle_min) / scan.angle_increment) % count


def _expected(person: core.PersonState, base: core.Pose2D, scan: Scan, blocked: set[int],
              cfg: core.HandoverConfig, scan_cfg: ScanConfig) -> bool:
    grown = [_grown(rect, scan_cfg.static_tolerance) for rect in scan_cfg.static]
    for fraction in AXIS_FRACTIONS:
        reach = fraction * cfg.person_leg_length
        sample = (person.x + reach * math.cos(person.facing),
                  person.y + reach * math.sin(person.facing))
        local = core.to_frame(base, sample)
        angle = math.atan2(local[1], local[0])
        if (math.hypot(*local) > scan_cfg.range or abs(angle) < scan_cfg.blind_half_angle
                or _beam(scan, angle) in blocked):
            continue
        if any(core.point_rect_distance(sample, rect) == 0.0 for rect in grown):
            continue
        if not any(core.segment_hits_rect(base[:2], sample, rect) for rect in grown):
            return True
    return False


def _points(scan: Scan, scan_cfg: ScanConfig):
    """Yield (beam, local point) of the readings in range; (beam, None) for a blocked beam."""
    for beam, r in enumerate(scan.ranges):
        if math.isnan(r) or r < scan.range_min:
            yield beam, None  # NaN, -inf, or under range_min: something at the sensor
        elif math.isfinite(r) and r <= min(scan.range_max, scan_cfg.range):
            angle = scan.angle_min + beam * scan.angle_increment
            yield beam, (r * math.cos(angle), r * math.sin(angle))


def classify(scan: Scan, base: core.Pose2D, person: Optional[core.PersonState],
             cfg: core.HandoverConfig, scan_cfg: ScanConfig) -> ScanView:
    """Explain one scan taken at odom pose `base` against the measured `person` (or None)."""
    counts = dict(person=0, strangers_in_zone=0, near=0, stranger=0, static=0, own=0, blind=0)
    blocked, zone = set(), []
    capsule = None if person is None else core.capsule(person, cfg)
    for beam, local in _points(scan, scan_cfg):
        if local is None:
            blocked.add(beam)
            continue
        if abs(math.atan2(local[1], local[0])) < scan_cfg.blind_half_angle:
            counts["blind"] += 1
            continue
        footprint_gap = core.point_rect_distance(local, cfg.footprint)
        if footprint_gap <= scan_cfg.self_margin:
            counts["own"] += 1
            blocked.add(beam)
            continue
        point = core.from_frame(base, local)
        if any(core.point_rect_distance(point, rect) <= scan_cfg.static_tolerance
               for rect in scan_cfg.static):
            counts["static"] += 1
            continue
        counts["near"] += footprint_gap < cfg.stop_distance
        if capsule is not None and (core.point_segment_distance(point, *capsule[:2])
                                    - capsule[2] <= scan_cfg.person_tolerance):
            counts["person"] += 1
            continue
        counts["stranger"] += 1
        if person is not None and math.dist(point, (person.x, person.y)) <= scan_cfg.zone_radius:
            zone.append(point)
    counts["strangers_in_zone"] = len(zone)
    box = None if not zone else (min(p[0] for p in zone), min(p[1] for p in zone),
                                 max(p[0] for p in zone), max(p[1] for p in zone))
    expected = person is not None and _expected(person, base, scan, blocked, cfg, scan_cfg)
    return ScanView(expected=expected, stranger_box=box, **counts)


class ScanCheck:
    """The consecutive-scan rules and the agreement; time comes in as arguments."""

    def __init__(self, scan_cfg: ScanConfig) -> None:
        self._cfg = scan_cfg
        self._view: Optional[ScanView] = None
        self._receipt: Optional[float] = None
        self._runs = {"near": 0, "missing": 0, "stranger": 0, "agree": 0}

    @property
    def view(self) -> Optional[ScanView]:
        """Return the latest scan's view, or None before the first."""
        return self._view

    def update(self, view: ScanView, receipt_sec: float) -> None:
        """Take the view of a new scan received at `receipt_sec`."""
        enough = view.person >= self._cfg.min_points
        crowded = view.strangers_in_zone >= self._cfg.min_points
        active = {"near": view.near > 0, "missing": view.expected and not enough,
                  "stranger": crowded, "agree": view.expected and enough and not crowded}
        self._runs = {rule: self._runs[rule] + 1 if on else 0 for rule, on in active.items()}
        self._view, self._receipt = view, receipt_sec

    def fresh(self, now: float) -> bool:
        """Return whether a scan arrived within scan_timeout (a negative age is not fresh)."""
        return self._receipt is not None and 0.0 <= now - self._receipt <= self._cfg.timeout

    def reason(self, now: float) -> str:
        """Return why the scan stops the base: a confirmed (a) or (b2), REASON_STALE, or ''."""
        if not self.fresh(now):
            return REASON_STALE
        for rule, reason in (("near", REASON_NEAR), ("stranger", REASON_STRANGER)):
            if self._runs[rule] >= self._cfg.confirm:
                return reason
        return ""

    def agrees(self, now: float) -> bool:
        """Return whether the scan agreed with the measured person for scan_confirm scans."""
        return self.fresh(now) and self._runs["agree"] >= self._cfg.confirm

    def state(self, now: float) -> str:
        """Return AGREE, BLIND, UNSURE, STALE or MISMATCH: <reason> ((b1) included)."""
        reason = self.reason(now)
        if reason == REASON_STALE:
            return STALE
        if not reason and self._runs["missing"] >= self._cfg.confirm:
            reason = REASON_MISSING  # reported, not a stop
        if reason:
            return MISMATCH + reason
        if self.agrees(now):
            return AGREE
        return BLIND if not self._view.expected else UNSURE
