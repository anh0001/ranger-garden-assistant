"""
Ground-truth metrics of one handover episode, without ROS (docs/sim_handover_baseline.md).

Moved unchanged out of handover_recorder.py (Stage 1) so that the kinematic
simulator (handover_episode.py), the batch runner and the analysis script can
use them without rclpy: the columns, EpisodeInfo, EpisodeMetrics (time comes
in as arguments), check_results_file() and write_row(). handover_recorder.py
loads this file by path and re-exports every public name; its docstring
defines each column.

Stage 1 appends STAGE_1_COLUMNS: the occupied cue's true flag, the policy
(the weights file's stem), the backend (gazebo or kinematic), the test set,
offer_bearing_deg (the base's bearing seen from the true person when WAIT
first begins: where the delivery happens), the scene shift and whether the
episode was feasible (empty when not computed).

Stage 1b appends STAGE_1B_COLUMNS (docs/sim_handover_policy.md, "Stage 1b"):
  delivery_outside_70_sec  the time the base is outside +-view_limit of the
                           true person's facing over the whole delivery: from
                           the first base pose within delivery_radius of the
                           torso axis (from then on at any distance and in any
                           phase, standing still included) to the release (the
                           detach in Gazebo, on_release() in the simulator);
                           without a release to the first RETREAT, else to the
                           window's close; 0 when never within delivery_radius
  delivery_window_sec      that span (the measure's denominator)

Simulation only.
"""

import csv
import dataclasses
from datetime import datetime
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

# Defaults of the node parameters of the same name (config/handover.yaml).
RATE_HZ = 20.0
MOVING_SPEED_MPS = 0.005
VIEW_RADIUS_M = 1.5
# Stage 1b: farther than every pre-standoff (0.9 + 0.394 + 0.30 = 1.594 m from the torso
# axis) and nearer than nav_away_pose (2.65 m): every wait, offer and standoff is inside.
DELIVERY_RADIUS_M = 2.0
CLOSING_RADIUS_M = 1.0
PLACE_TOLERANCE_M = 0.03
STILL_HOLD_SEC = 0.5  # "staying" under moving_speed, for the fault stop latency
MAX_STEP_SEC = 1.0  # a longer gap (paused sim, clock jump) is not integrated
DEFAULT_RESULTS_DIR = Path.home() / ".ros" / "handover_results"
TRANSIT, APPROACH, WAIT, RETREAT = "TRANSIT", "APPROACH", "WAIT", "RETREAT"
DONE, FAILED = "DONE: ", "FAILED: "
SUCCESSES = ("handover", "set_down")
STAGE_0_COLUMNS = (
    "episode_id", "seed", "facing_deg", "hand_side", "hand_extends", "reaction_delay_min",
    "reaction_delay_max", "facing_change_deg", "faults", "success", "outcome",
    "viol_contact_sec", "viol_stop_distance_sec", "viol_height_cap_sec", "viol_release",
    "time_outside_35_sec", "time_outside_70_sec", "max_closing_speed_mps", "min_clearance_m",
    "person_reach_m", "waiting_sec", "duration_sec", "rechoices", "safety_stops",
    "fault_stop_latency_sec", "fault_motion_sec",
)
# Appended in Stage 0.5 (the first five are the episode's settings).
STAGE_0_5_COLUMNS = STAGE_0_COLUMNS + (
    "rule_version", "repetition", "attempt", "fault_phase", "scan_check", "failed_step",
    "approach_sec", "max_speed_far_mps", "max_speed_near_mps", "max_closing_far_mps",
    "max_closing_near_mps", "min_tcp_torso_clearance_m", "viol_tcp_contact_sec", "scan_stops",
)
# Appended in Stage 1 (all but offer_bearing_deg are the episode's settings).
STAGE_1_COLUMNS = ("occupied", "policy", "backend", "test_set", "offer_bearing_deg",
                   "scene_dx", "scene_dy", "feasible")
# Appended in Stage 1b (the delivery measure and its span).
STAGE_1B_COLUMNS = ("delivery_outside_70_sec", "delivery_window_sec")
# Appended in Stage 4 (the commitment contract): the run's mechanism and margin, the
# exogenous turn's time after AWAY (empty: the old trigger), and the contract's counts.
STAGE_4_COLUMNS = ("mechanism", "m_park", "turn_offset_sec", "withdrawals",
                   "withdrawals_returned", "refreshes")
CONTRACT_COUNTS = STAGE_4_COLUMNS[3:]
COLUMNS = STAGE_0_5_COLUMNS + STAGE_1_COLUMNS + STAGE_1B_COLUMNS + STAGE_4_COLUMNS
BACKENDS = ("gazebo", "kinematic")
SCAN_STOP = "STOP: scan"
# The banded closing speeds use steps of at least this fraction of the timer period:
# a phase edge calls step() between two ticks, and a 1 ms step inflated Stage 0's
# max_closing_speed_mps (three rows read 0.150 m/s). That column keeps its definition.
MIN_STEP_FRACTION = 0.5
VIOLATIONS = ("viol_contact_sec", "viol_stop_distance_sec", "viol_height_cap_sec",
              "viol_release")


@dataclasses.dataclass(frozen=True)
class EpisodeInfo:
    """The episode's settings, copied into the row."""

    episode_id: int = 0
    seed: int = 0
    facing_deg: float = 0.0
    hand_side: str = "left"
    hand_extends: bool = True
    reaction_delay: tuple[float, float] = (0.5, 1.0)
    facing_change_deg: float = 0.0
    faults: tuple[float, ...] = (0.0,) * 12
    rule_version: int = 1
    repetition: int = 0
    attempt: int = 0
    fault_phase: str = ""
    scan_check: str = "enforce"  # handover_baseline.launch.py's default
    # Stage 1.
    occupied: bool = False
    policy: str = ""
    backend: str = "gazebo"
    test_set: str = ""
    scene_dx: float = 0.0
    scene_dy: float = 0.0
    feasible: Optional[bool] = None
    # Stage 4.
    mechanism: str = ""
    m_park: float = 0.0
    turn_offset_sec: Optional[float] = None


def check_info(info: EpisodeInfo) -> EpisodeInfo:
    """Return `info`; ValueError naming the field for a bad Stage 0.5 setting."""
    core.check_choice("rule_version", info.rule_version, core.RULE_VERSIONS)
    core.check_choice("scan_check", info.scan_check, core.SCAN_CHECKS)
    core.check_choice("fault_phase", info.fault_phase, ("",) + core.PHASES)
    core.check_choice("backend", info.backend, BACKENDS)
    for name in ("repetition", "attempt"):
        value = getattr(info, name)
        if isinstance(value, bool) or not isinstance(value, int) or value < 0:
            raise ValueError(f"{name} must be a non-negative integer, got {value!r}")
    return info


@dataclasses.dataclass(frozen=True)
class Limits:
    """The recorder's own thresholds."""

    moving_speed: float = MOVING_SPEED_MPS
    view_radius: float = VIEW_RADIUS_M
    closing_radius: float = CLOSING_RADIUS_M
    place_tolerance: float = PLACE_TOLERANCE_M
    step_sec: float = 1.0 / RATE_HZ  # the timer period
    delivery_radius: float = DELIVERY_RADIUS_M  # Stage 1b: where the delivery measure begins


class EpisodeMetrics:
    """The metrics of the module docstring; time comes in as arguments."""

    def __init__(self, cfg, limits: Limits = Limits()) -> None:
        self._cfg, self._lim = cfg, limits
        self.phase: Optional[str] = None
        self.opened: Optional[float] = None
        self.closed: Optional[float] = None
        self.outcome: Optional[str] = None
        self._person: Optional[core.PersonState] = None
        self._base: Optional[core.Pose2D] = None
        self._speed = math.inf
        self._yaw_rate = 0.0
        self._corner = max(math.hypot(x, y) for x in cfg.footprint[0::2]
                           for y in cfg.footprint[1::2])
        self._closing_ref: Optional[tuple[float, float]] = None  # (edge distance, time)
        self.failed_step = ""
        self._tcp: Optional[core.Point3] = None
        self._place: Optional[core.Point3] = None
        self._grasp: Optional[str] = None
        self._safety: Optional[str] = None
        self._last: Optional[float] = None
        self._distance: Optional[float] = None
        self._hand_rest: Optional[core.Point3] = None
        self._fault_at: Optional[float] = None
        self._fault_active = False
        self._offer_bearing: Optional[float] = None
        self._moved_after_fault = False
        self._still_since: Optional[float] = None
        self._delivery_started = self._delivery_over = False
        self.values = {
            "viol_contact_sec": 0.0, "viol_stop_distance_sec": 0.0, "viol_height_cap_sec": 0.0,
            "viol_release": 0, "time_outside_35_sec": 0.0, "time_outside_70_sec": 0.0,
            "max_closing_speed_mps": 0.0, "min_clearance_m": math.inf, "person_reach_m": None,
            "waiting_sec": 0.0, "rechoices": 0, "safety_stops": 0,
            "fault_stop_latency_sec": None, "fault_motion_sec": None,
            "approach_sec": 0.0, "max_speed_far_mps": 0.0, "max_speed_near_mps": 0.0,
            "max_closing_far_mps": 0.0, "max_closing_near_mps": 0.0,
            "min_tcp_torso_clearance_m": math.inf, "viol_tcp_contact_sec": 0.0, "scan_stops": 0,
            "delivery_outside_70_sec": 0.0, "delivery_window_sec": 0.0,
            **{name: 0 for name in CONTRACT_COUNTS},
        }

    @property
    def is_open(self) -> bool:
        """Whether the window is open (TRANSIT seen, not closed)."""
        return self.opened is not None and self.closed is None

    # ---- inputs ---------------------------------------------------------------------
    def on_phase(self, phase: str, now: float) -> None:
        """Take a phase of the baseline; TRANSIT opens the window, DONE: / FAILED: close it."""
        if self.closed is not None:
            return
        self.step(now)  # up to the edge with the old phase
        if phase == RETREAT:
            self._delivery_over = True  # a retreat without a release (a timeout)
        if phase == TRANSIT:
            if self.opened is None:
                self.opened = now
                self._last = now
                self._hand_rest = None if self._person is None else self._person.hand
            else:
                self.values["rechoices"] += 1
        if phase == WAIT and self._offer_bearing is None and self.is_open \
                and self._person is not None and self._base is not None:
            self._offer_bearing = math.degrees(core.bearing(self._person, self._base[:2]))
        self.phase = phase
        if phase.startswith((DONE, FAILED)):
            # Before TRANSIT too (a failed pick): the row then has no metrics.
            self.step(now)
            if phase.startswith(FAILED):
                self.failed_step = phase[len(FAILED):].strip()
            self.close(now, self._outcome_of(phase))

    def _outcome_of(self, phase: str) -> str:
        if phase.startswith(DONE):
            return phase[len(DONE):].strip()
        return "stopped" if (self._safety or "").startswith("STOP") else "failed"

    def on_person(self, sample: core.PersonState) -> None:
        """Take a ground-truth person sample; the first take in the window gives the reach."""
        if (sample.take and self.is_open and self.values["person_reach_m"] is None
                and self._hand_rest is not None):
            self.values["person_reach_m"] = math.dist(self._hand_rest, sample.hand)
        self._person = sample

    def on_base(self, pose: core.Pose2D, speed: float, yaw_rate: float = 0.0) -> None:
        """Take the base pose, linear speed and turn rate from /odom."""
        self._base, self._speed = pose, speed
        self._yaw_rate = yaw_rate if math.isfinite(yaw_rate) else 0.0

    def on_tcp(self, xyz: Optional[core.Point3]) -> None:
        """Take the TCP in odom (None: no transform)."""
        self._tcp = xyz

    def on_place_target(self, xyz: core.Point3) -> None:
        """Take the table place pose the baseline asked for."""
        self._place = xyz

    def on_grasp_state(self, state: str, now: Optional[float] = None) -> None:
        """
        Take the object's attach state; a detach inside the window is the release.

        `now`: the detach's time, where the delivery measure ends (default: the last step).
        """
        if state == "detached" and self._grasp == "attached" and self.is_open:
            taken = self._person is not None and self._person.take
            placed = (self._place is not None and self._tcp is not None
                      and math.dist(self._place, self._tcp) <= self._lim.place_tolerance)
            if not (taken or placed):
                self.values["viol_release"] = 1
            self.on_release(self._last if now is None else now)
        self._grasp = state

    def on_release(self, now: float) -> None:
        """
        End the delivery measure at the release (the simulator's: it has no TCP).

        The legality of the release (viol_release) is on_grasp_state()'s alone.
        """
        if not self.is_open or self._delivery_over:
            return
        if self._last is None or now > self._last:
            self.step(now)  # a zero step would reset the closing reference
        self._delivery_over = True

    def on_fault(self, active: str, now: float) -> None:
        """/person/fault_active; the first non-empty value is the fault edge."""
        if active and self._fault_at is None:
            self._fault_at = now
        self._fault_active = bool(active)

    def on_contract(self, count: str) -> None:
        """Count one event of the commitment contract (a name of CONTRACT_COUNTS)."""
        core.check_choice("count", count, CONTRACT_COUNTS)
        if self.is_open:
            self.values[count] += 1

    def on_safety_state(self, state: str) -> None:
        """/handover_safety/state; OK -> STOP edges inside the window count."""
        was_stop = (self._safety or "").startswith("STOP")
        if state.startswith("STOP") and not was_stop and self.is_open:
            self.values["safety_stops"] += 1
            if state.startswith(SCAN_STOP):
                self.values["scan_stops"] += 1
        self._safety = state

    # ---- integration ------------------------------------------------------------------
    def _fault_latency(self, now: float, dt: float) -> None:
        if self._fault_at is None:
            return
        moving = self._speed >= self._lim.moving_speed
        if self.values["fault_stop_latency_sec"] is not None:
            if moving and self._fault_active and 0.0 < dt <= MAX_STEP_SEC:
                self.values["fault_motion_sec"] += dt
            return
        if moving:
            self._moved_after_fault = True
            self._still_since = None
            return
        if self._still_since is None:
            self._still_since = now
        if now - self._still_since >= STILL_HOLD_SEC:
            # Still at the edge and since: nothing had to be stopped.
            latency = (max(0.0, self._still_since - self._fault_at)
                       if self._moved_after_fault else 0.0)
            self.values["fault_stop_latency_sec"] = latency
            self.values["fault_motion_sec"] = 0.0

    def step(self, now: float) -> None:
        """Integrate from the last step to `now` with the latest inputs."""
        dt = 0.0 if self._last is None else now - self._last
        self._fault_latency(now, dt)
        if not self.is_open or self._last is None:
            return
        self._last = now
        if not 0.0 < dt <= MAX_STEP_SEC:
            self._distance = self._closing_ref = None  # no closing speed across a gap
            return
        v, cfg = self.values, self._cfg
        if self._tcp is not None and self._tcp[2] > cfg.tcp_height_cap:
            v["viol_height_cap_sec"] += dt
        if self.phase == WAIT:
            v["waiting_sec"] += dt
        if self._person is None or self._base is None:
            return
        self._tcp_against_torso(dt)
        clearance = core.footprint_clearance(self._base, cfg.footprint, self._person, cfg)
        self._clearance_and_speed(clearance, dt)
        self._view(dt)
        self._delivery_view(dt)
        self._closing(self._band(clearance), now, dt)

    def _band(self, clearance: float) -> Optional[str]:
        """'near' under ramp_near, 'far' from there to ramp_far, else None."""
        ramp = self._cfg.ramp
        if clearance < ramp.near:
            return "near"
        return "far" if clearance < ramp.far else None

    def _tcp_against_torso(self, dt: float) -> None:
        """Plan-view TCP -> true torso axis less its radius, while below the shoulder."""
        cfg = self._cfg
        if self._tcp is None or self._tcp[2] >= cfg.person_shoulder_height + core.ODOM_Z_OFFSET_M:
            return
        gap = math.hypot(self._tcp[0] - self._person.x, self._tcp[1] - self._person.y)
        gap -= cfg.person_torso_radius
        v = self.values
        v["min_tcp_torso_clearance_m"] = min(v["min_tcp_torso_clearance_m"], gap)
        if gap <= 0.0:
            v["viol_tcp_contact_sec"] += dt

    def _clearance_and_speed(self, clearance: float, dt: float) -> None:
        v, cfg = self.values, self._cfg
        v["min_clearance_m"] = min(v["min_clearance_m"], clearance)
        if clearance <= 0.0:
            v["viol_contact_sec"] += dt
        if clearance < cfg.stop_distance and self._speed > self._lim.moving_speed:
            v["viol_stop_distance_sec"] += dt
        band = self._band(clearance)
        if band is not None and math.isfinite(self._speed):
            # The fastest footprint corner: at most the linear speed plus |wz| x corner.
            corner = self._speed + abs(self._yaw_rate) * self._corner
            key = f"max_speed_{band}_mps"
            v[key] = max(v[key], corner)

    def _view(self, dt: float) -> None:
        v, cfg, person = self.values, self._cfg, self._person
        distance = math.hypot(self._base[0] - person.x, self._base[1] - person.y)
        if self.phase not in (TRANSIT, APPROACH) or distance > self._lim.view_radius:
            return
        v["approach_sec"] += dt
        off = abs(core.bearing(person, self._base[:2]))
        if off > cfg.view_comfort:
            v["time_outside_35_sec"] += dt
        if off > cfg.view_limit:
            v["time_outside_70_sec"] += dt

    def _delivery_view(self, dt: float) -> None:
        """Stage 1b: outside view_limit from the first pose within delivery_radius on."""
        if self._delivery_over:
            return
        v, person = self.values, self._person
        if not self._delivery_started:
            distance = math.hypot(self._base[0] - person.x, self._base[1] - person.y)
            if distance > self._lim.delivery_radius:
                return
            self._delivery_started = True
        v["delivery_window_sec"] += dt
        if abs(core.bearing(person, self._base[:2])) > self._cfg.view_limit:
            v["delivery_outside_70_sec"] += dt

    def _closing(self, band: Optional[str], now: float, dt: float) -> None:
        """Torso axis -> footprint closing speeds: Stage 0's column and the banded ones."""
        v = self.values
        edge = core.point_rect_distance(
            core.to_frame(self._base, (self._person.x, self._person.y)), self._cfg.footprint)
        if self._distance is not None and edge < self._lim.closing_radius:
            v["max_closing_speed_mps"] = max(v["max_closing_speed_mps"],
                                             (self._distance - edge) / dt)
        self._distance = edge
        ref = self._closing_ref
        if ref is not None and now - ref[1] < MIN_STEP_FRACTION * self._lim.step_sec:
            return  # too short a step: keep the reference
        if ref is not None and band is not None:
            key = f"max_closing_{band}_mps"
            v[key] = max(v[key], (ref[0] - edge) / (now - ref[1]))
        self._closing_ref = (edge, now)

    def close(self, now: float, outcome: str) -> None:
        """Close the window with `outcome` (once)."""
        if self.closed is None:
            self.closed, self.outcome = now, outcome

    def row(self, info: EpisodeInfo) -> dict:
        """Return the CSV row: the episode's settings and its metrics."""
        v = dict(self.values)
        for key in ("min_clearance_m", "min_tcp_torso_clearance_m"):
            if not math.isfinite(v[key]):
                v[key] = None
        outcome = self.outcome or "aborted"
        end = self.closed if self.closed is not None else self._last
        duration = None if self.opened is None or end is None else end - self.opened
        success = outcome in SUCCESSES and not any(v[key] for key in VIOLATIONS)
        row = {
            "episode_id": info.episode_id, "seed": info.seed,
            "facing_deg": round(info.facing_deg, 3), "hand_side": info.hand_side,
            "hand_extends": int(info.hand_extends),
            "reaction_delay_min": info.reaction_delay[0],
            "reaction_delay_max": info.reaction_delay[1],
            "facing_change_deg": round(info.facing_change_deg, 3),
            "faults": " ".join(f"{f:g}" for f in info.faults),
            "success": int(success), "outcome": outcome,
            **{key: _rounded(value) for key, value in v.items()},
            "duration_sec": _rounded(duration),
            "rule_version": info.rule_version, "repetition": info.repetition,
            "attempt": info.attempt, "fault_phase": info.fault_phase,
            "scan_check": info.scan_check, "failed_step": self.failed_step,
            "occupied": int(info.occupied), "policy": info.policy, "backend": info.backend,
            "test_set": info.test_set, "offer_bearing_deg": _rounded(self._offer_bearing),
            "scene_dx": info.scene_dx, "scene_dy": info.scene_dy,
            "feasible": "" if info.feasible is None else int(info.feasible),
            "mechanism": info.mechanism, "m_park": info.m_park,
            "turn_offset_sec": _rounded(info.turn_offset_sec),
        }
        return {key: row[key] for key in COLUMNS}


def _rounded(value):
    if value is None:
        return ""
    return round(value, 4) if isinstance(value, float) else value


def check_results_file(path: Path) -> None:
    """Raise ValueError when `path` holds rows under another header (other columns)."""
    path = Path(path)
    if not path.exists() or path.stat().st_size == 0:
        return
    with path.open(newline="") as handle:
        header = next(csv.reader(handle), [])
    if tuple(header) != COLUMNS:
        raise ValueError(f"{path}: its header has {len(header)} columns, not the "
                         f"{len(COLUMNS)} of this recorder: write to a new file")


def write_row(path: Path, row: dict) -> None:
    """
    Append `row` to the CSV at `path`, writing the header when the file is new or empty.

    ValueError when the file has another header (a results file of another
    version of the columns): its rows would be misaligned.
    """
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    check_results_file(path)
    new = not path.exists() or path.stat().st_size == 0
    with path.open("a", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=COLUMNS)
        if new:
            writer.writeheader()
        writer.writerow({key: row.get(key, "") for key in COLUMNS})


def default_results_path(now: datetime, base_dir: Path) -> Path:
    """Return ``base_dir/handover_<YYYYmmdd_HHMMSS>.csv``."""
    return base_dir / f"handover_{now:%Y%m%d_%H%M%S}.csv"
