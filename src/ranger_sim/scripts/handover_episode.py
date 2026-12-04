"""
Kinematic episode simulator of the handover study (Stage 1, docs/sim_handover_policy.md).

One episode of handover_baseline.py without Gazebo, on a clock of tick_sec:
AWAY, then TRANSIT (choose, drive to the pre-standoff, wait for the hand,
re-choose), APPROACH, OFFER or PLACE, WAIT, RELEASE and RETREAT. The base
moves as pick_place_demo's scripted pose controller drives it (turn in place,
then each body axis saturated on its own), clamped by the governed gate at
the requested speed scale; the whole-body MPC is a duration and a park pose;
the person is handover_person.PersonScript, measured through FaultInjector;
the row is handover_metrics.EpisodeMetrics', so its columns have the
recorder's definitions. It models time, not dynamics: every constant of
config/handover_sim.yaml is a fit to the Stage 0.5 Gazebo logs or a copy of
the code it names, and tools/fit_handover_sim.py checks the simulator
against the Gazebo rows before anything is trained on it.

  KinematicEpisode.steps()  a generator: it yields a DecisionPoint at every
      choice of the standoff and every poll at the pre-standoff, takes the
      answer (a Standoff or None; WAIT, OFFER, PLACE or RECHOOSE) and returns
      the row
  run_episode()             any Decisions object answers them, as
      handover_baseline.py asks: the rule versions, a learned policy
  route_view_times()        the in-view times along a route (the geometric best)
  route_delivery_time()     the delivery measure's twin along a route (Stage 1b)
  shifted_config()          the chair and the table moved as one rigid group

The measured person goes to the decisions and the speed scale, the true one
to the metrics. Hard limits are outcomes only: on every tick of a scripted
leg or of the MPC's move whose measured footprint clearance is under
stop_distance the base stands (handover_safety's scale 0, recomputed each
tick, Stage 1b); a leg that has not arrived by its drive timeout fails, and
the episode ends `stopped` when the safety state is a stop. At the
pre-standoff a standoff non-free on every poll for core.NON_FREE_HOLD_SEC
(the person's turn made it so) is re-chosen while re-choices are left
(Stage 1b, as handover_baseline.await_hand). The pick is not
simulated (the clock starts at AWAY; the metrics window opens at TRANSIT);
the height cap, the watchdog, the jump hold and the scan check are not
modelled; columns the simulator cannot measure stay empty or zero.

Pure: no rclpy, no numpy; loads its siblings by path. Simulation only.
"""

import dataclasses
import importlib.util
import math
from pathlib import Path
from typing import Callable, Generator, Optional, Union


def _load_sibling(name: str):
    # resolve(): with --symlink-install this file is a link into the source tree.
    path = Path(__file__).resolve().with_name(f"{name}.py")
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


rules_v2 = _load_sibling("handover_rules_v2")
person_model = _load_sibling("handover_person")
metrics_model = _load_sibling("handover_metrics")
core = rules_v2.core

Pose2D, Point2, Point3 = core.Pose2D, core.Point2, core.Point3
PERSON_XY = person_model.PERSON_XY

# pick_place_demo's scripted pose controller (test_handover_episode checks they agree).
BASE_TOLERANCE_M = 0.005
BASE_YAW_TOLERANCE_RAD = 0.005
BASE_YAW_REALIGN_RAD = 3 * BASE_YAW_TOLERANCE_RAD
BASE_GAIN = 1.0
BASE_MIN_SPEED_MPS = 0.02
BASE_MIN_LATERAL_SPEED_MPS = 0.02
BASE_SPEED_MPS = 0.25
BASE_YAW_GAIN = 1.5
BASE_MAX_YAW_RATE = 0.5
BASE_MIN_YAW_RATE = 0.35
# The governed gate (config/wbmpc.yaml nav_max_speed, nav_max_yaw_rate), x the scale.
GATE_SPEED_MPS = 0.26
GATE_YAW_RATE_RPS = 0.5
# handover_baseline.py and its config (config/handover.yaml, handover_baseline).
NAV_AWAY_POSE = (-2.0, 0.0, 3.1416)
RETREAT_DISTANCE_M = 0.15
RETREAT_SPEED_MPS = 0.03
HAND_WAIT_LIMIT_SEC = 180.0  # HAND_WAIT_WALL_SEC: no decision at the pre-standoff
PARK_STEP_M = 0.01  # spacing of the poses the park model tries along the approach
STOP_REASON = "STOP: stop distance"  # handover_safety REASON_DISTANCE

# Phases (handover_baseline.py ~/phase) and outcomes.
AWAY, TRANSIT, APPROACH = "AWAY", "TRANSIT", "APPROACH"
OFFER_PHASE, PLACE_PHASE, WAIT_PHASE = "OFFER", "PLACE", "WAIT"
RELEASE, RETREAT = "RELEASE", "RETREAT"
DONE, FAILED = "DONE: ", "FAILED: "
HANDOVER, SET_DOWN, TIMEOUT = "handover", "set_down", "timeout"
NO_STANDOFF, NO_ROUTE = "no_standoff", "no_route"
RECHOOSE = "rechoose"
CHOOSE, WAIT_POINT = "choose", "wait"  # DecisionPoint.kind

# config/handover_sim.yaml `timing` (test_handover_episode checks that the two agree).
SIM_DEFAULTS: dict = {
    "tick_sec": 0.05,
    "pick_end_pose": [0.530, 0.0, 0.0],
    "leg_start_still_sec": 0.75,
    "speed_factor": 0.94,
    "plan_direct_sec": 0.04,
    "plan_one_waypoint_sec": 0.29,
    "plan_two_waypoint_sec": 2.0,
    "approach_switch_sec": 0.40,
    "offer_reach_base_sec": -0.60,
    "offer_reach_per_m": 40.1,
    "offer_reach_min_sec": 4.6,
    "park_reach_offer_m": 0.625,
    "park_reach_place_m": 0.615,
    "tcp_shortfall_m": 0.009,
    "hover_reach_sec": 8.38,
    "slide_overhead_sec": 0.34,
    "set_down_sec": 0.25,
    "release_sec": 0.10,
    "back_off_overhead_sec": 0.30,
    "hand_back_sec": 0.39,
    "carry_sec": 2.43,
    "drive_timeout_sec": 90.0,
}
# Values that may be zero or negative (an intercept, a stand).
SIGNED_TIMING = frozenset({"offer_reach_base_sec", "leg_start_still_sec", "plan_direct_sec",
                           "tcp_shortfall_m"})


@dataclasses.dataclass(frozen=True)
class SimTiming:
    """The simulator's constants (config/handover_sim.yaml says where each comes from)."""

    tick_sec: float = SIM_DEFAULTS["tick_sec"]
    pick_end_pose: Pose2D = tuple(SIM_DEFAULTS["pick_end_pose"])
    leg_start_still_sec: float = SIM_DEFAULTS["leg_start_still_sec"]
    speed_factor: float = SIM_DEFAULTS["speed_factor"]
    plan_direct_sec: float = SIM_DEFAULTS["plan_direct_sec"]
    plan_one_waypoint_sec: float = SIM_DEFAULTS["plan_one_waypoint_sec"]
    plan_two_waypoint_sec: float = SIM_DEFAULTS["plan_two_waypoint_sec"]
    approach_switch_sec: float = SIM_DEFAULTS["approach_switch_sec"]
    offer_reach_base_sec: float = SIM_DEFAULTS["offer_reach_base_sec"]
    offer_reach_per_m: float = SIM_DEFAULTS["offer_reach_per_m"]
    offer_reach_min_sec: float = SIM_DEFAULTS["offer_reach_min_sec"]
    park_reach_offer_m: float = SIM_DEFAULTS["park_reach_offer_m"]
    park_reach_place_m: float = SIM_DEFAULTS["park_reach_place_m"]
    tcp_shortfall_m: float = SIM_DEFAULTS["tcp_shortfall_m"]
    hover_reach_sec: float = SIM_DEFAULTS["hover_reach_sec"]
    slide_overhead_sec: float = SIM_DEFAULTS["slide_overhead_sec"]
    set_down_sec: float = SIM_DEFAULTS["set_down_sec"]
    release_sec: float = SIM_DEFAULTS["release_sec"]
    back_off_overhead_sec: float = SIM_DEFAULTS["back_off_overhead_sec"]
    hand_back_sec: float = SIM_DEFAULTS["hand_back_sec"]
    carry_sec: float = SIM_DEFAULTS["carry_sec"]
    drive_timeout_sec: float = SIM_DEFAULTS["drive_timeout_sec"]


def timing_from_values(values: dict) -> SimTiming:
    """Return the checked SimTiming of a `timing` mapping; ValueError naming the bad key."""
    unknown = sorted(set(values) - set(SIM_DEFAULTS))
    if unknown:
        raise ValueError(f"{unknown[0]} is not a simulator timing key")
    checked = {}
    for key, value in {**SIM_DEFAULTS, **values}.items():
        if key == "pick_end_pose":
            if len(value) != 3 or not all(math.isfinite(float(v)) for v in value):
                raise ValueError(f"pick_end_pose must be [x, y, yaw], got {value}")
            checked[key] = tuple(float(v) for v in value)
            continue
        if isinstance(value, bool) or not isinstance(value, (int, float)) \
                or not math.isfinite(value):
            raise ValueError(f"{key} must be a finite number, got {value!r}")
        if key not in SIGNED_TIMING and value <= 0.0:
            raise ValueError(f"{key} must be positive, got {value}")
        if key in SIGNED_TIMING - {"offer_reach_base_sec"} and value < 0.0:
            raise ValueError(f"{key} must not be negative, got {value}")
        checked[key] = float(value)
    return SimTiming(**checked)


NO_FAULTS = person_model.parse_faults([0.0] * len(person_model.FAULT_FIELDS))


@dataclasses.dataclass(frozen=True)
class EpisodeSpec:
    """One episode: the person (at the nominal scene), seeds, faults, scene shift, row info."""

    settings: "person_model.ScriptSettings"
    seed: int = 0
    faults: "person_model.Faults" = NO_FAULTS
    occupied_error_prob: float = 0.0
    scene_shift: Point2 = (0.0, 0.0)  # m: the chair and the table, as one rigid group
    info: "metrics_model.EpisodeInfo" = metrics_model.EpisodeInfo()


@dataclasses.dataclass(frozen=True)
class DecisionPoint:
    """What the decisions see when the episode asks them (the measured person)."""

    kind: str  # CHOOSE or WAIT_POINT
    person: core.PersonState  # measured
    options: tuple  # the free standoffs (at a waiting point: those of the last choice)
    need_place: bool
    waited_sec: float
    hand_extended: bool
    place_available: bool
    facing_at_choice: float
    rechoices: int
    base: Pose2D
    standoff: Optional[core.Standoff]  # the current standoff at a waiting point
    now: float
    # Stage 4, set under a commitment contract only (handover_contract_episode.py).
    admit: Optional[Callable] = None  # at a choice: Standoff -> whether it is admitted
    allowed: Optional[frozenset] = None  # at a waiting point: the valid answers


def script_settings(facing_yaw: float, hand_side: str = "left", hand_extends: bool = True,
                    reaction_delay=tuple(person_model.REACTION_DELAY),
                    facing_change: float = 0.0, footprint: core.Rect = None,
                    **changes) -> "person_model.ScriptSettings":
    """Return the launch's person with handover.yaml's person_proxy values (and `changes`)."""
    p = person_model
    if hand_side not in p.HAND_SIDES:
        raise ValueError(f"hand_side must be one of {sorted(p.HAND_SIDES)}, got '{hand_side}'")
    values = dict(
        x=PERSON_XY[0], y=PERSON_XY[1], start_facing=p.START_FACING_RAD, facing_yaw=facing_yaw,
        facing_change=facing_change, facing_change_delay=p.FACING_CHANGE_DELAY_SEC,
        hand_side=p.HAND_SIDES[hand_side], hand_extends=hand_extends,
        reaction_delay=p.check_delay(reaction_delay), turn_distance=p.TURN_DISTANCE_M,
        notice_distance=p.NOTICE_DISTANCE_M, still_speed=p.STILL_SPEED_MPS,
        still_sec=p.STILL_SEC, hand_speed=p.HAND_SPEED_MPS, hand_rest=tuple(p.HAND_REST),
        hand_extended=tuple(p.HAND_EXTENDED), take_reach=p.TAKE_REACH_M,
        shoulder_height=p.SHOULDER_HEIGHT_M,
        footprint=footprint or tuple(core.SHARED_DEFAULTS["footprint"]))
    return p.ScriptSettings(**{**values, **changes})


def _moved(rect: core.Rect, dx: float, dy: float) -> core.Rect:
    return rect[0] + dx, rect[1] + dy, rect[2] + dx, rect[3] + dy


def shifted_config(cfg: core.HandoverConfig, dx: float, dy: float) -> core.HandoverConfig:
    """
    `cfg` with the chair and the table moved by (dx, dy) as one rigid group.

    The chair (base_obstacles[0]) and its backrest (arm_keepouts), the table
    (base_keepouts, table_top) and the tableware (table_keepouts) move; the
    refrigerator, the south wall and nav_away_pose stay.
    """
    obstacles = (_moved(cfg.base_obstacles[0], dx, dy),) + tuple(cfg.base_obstacles[1:])
    return dataclasses.replace(
        cfg, base_obstacles=obstacles,
        arm_keepouts=tuple(_moved(r, dx, dy) for r in cfg.arm_keepouts),
        base_keepouts=tuple(_moved(r, dx, dy) for r in cfg.base_keepouts),
        table_top=_moved(cfg.table_top, dx, dy),
        table_keepouts=tuple(_moved(r, dx, dy) for r in cfg.table_keepouts))


# ---- the base -------------------------------------------------------------------------------


def _pose_error(target: Pose2D, pose: Pose2D) -> Pose2D:
    """(dx, dy) of `target` in the body frame of `pose` and the wrapped yaw error."""
    ex, ey = target[0] - pose[0], target[1] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return c * ex + s * ey, -s * ex + c * ey, core.wrap_angle(target[2] - pose[2])


def _saturate(err: float, gain: float, floor: float, ceiling: float) -> float:
    return math.copysign(max(floor, min(ceiling, gain * abs(err))), err)


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


class ScriptedLeg:
    """
    One leg of pick_place_demo's pose controller under the governed gate, a tick at a time.

    Turn in place (yaw hysteresis as base_turning), then stand
    leg_start_still_sec once (the wheels steer), then translate each body axis
    saturated on its own, the whole twist clamped to the gate's speed x the
    scale, at speed_factor of the command; no step overshoots the target.
    """

    def __init__(self, target: Pose2D, timing: SimTiming,
                 tolerances: tuple[float, float] = (BASE_TOLERANCE_M,
                                                    BASE_YAW_TOLERANCE_RAD)) -> None:
        self.target = target
        self._t = timing
        self._tolerances = tolerances  # (position, yaw), pick_place_demo's base_tolerances
        self._turning = False
        self._stand_left: Optional[float] = None  # None: the stand has not begun

    def arrived(self, pose: Pose2D) -> bool:
        """Whether `pose` is within the controller's position and yaw tolerances."""
        dx, dy, dyaw = _pose_error(self.target, pose)
        return math.hypot(dx, dy) < self._tolerances[0] and abs(dyaw) < self._tolerances[1]

    def advance(self, pose: Pose2D, scale: float, dt: float) -> tuple[Pose2D, float, float]:
        """Return the pose after `dt` at speed scale `scale`, its linear speed and yaw rate."""
        dx, dy, dyaw = _pose_error(self.target, pose)
        deadband = self._tolerances[0] / 2
        settled = abs(dx) < deadband and abs(dy) < deadband
        threshold = (self._tolerances[1] if (self._turning or settled)
                     else 3 * self._tolerances[1])
        self._turning = abs(dyaw) >= threshold
        if self._turning:
            wz = _saturate(dyaw, BASE_YAW_GAIN, BASE_MIN_YAW_RATE, BASE_MAX_YAW_RATE)
            wz = math.copysign(min(abs(wz), GATE_YAW_RATE_RPS * scale), wz)
            step = dyaw if abs(wz * dt) > abs(dyaw) else wz * dt
            return (pose[0], pose[1], core.wrap_angle(pose[2] + step)), 0.0, step / dt
        if self._stand_left is None:
            self._stand_left = self._t.leg_start_still_sec
        if self._stand_left > 1e-9:
            self._stand_left -= dt
            return pose, 0.0, 0.0
        vx = _saturate(dx, BASE_GAIN, BASE_MIN_SPEED_MPS, BASE_SPEED_MPS) \
            if abs(dx) >= deadband else 0.0
        vy = _saturate(dy, BASE_GAIN, BASE_MIN_LATERAL_SPEED_MPS, BASE_SPEED_MPS) \
            if abs(dy) >= deadband else 0.0
        speed, limit = math.hypot(vx, vy), GATE_SPEED_MPS * scale
        if speed > limit:
            vx, vy = vx * limit / speed, vy * limit / speed
        sx = _clamp(vx * self._t.speed_factor * dt, abs(dx))
        sy = _clamp(vy * self._t.speed_factor * dt, abs(dy))
        c, s = math.cos(pose[2]), math.sin(pose[2])
        moved = (pose[0] + c * sx - s * sy, pose[1] + s * sx + c * sy, pose[2])
        return moved, math.hypot(sx, sy) / dt, 0.0


def park_pose(pre: Pose2D, standoff: Pose2D, target: Point2, reach: float) -> Pose2D:
    """
    Where the MPC parks the base: the first pose from `pre` towards `standoff`.

    The first pose (PARK_STEP_M apart, at the standoff's yaw) whose shoulder is
    within `reach` of `target` (plan view); the standoff when none is.
    """
    steps = max(1, math.ceil(math.dist(pre[:2], standoff[:2]) / PARK_STEP_M))
    for i in range(steps + 1):
        f = i / steps
        pose = (pre[0] + f * (standoff[0] - pre[0]), pre[1] + f * (standoff[1] - pre[1]),
                standoff[2])
        if math.dist(core.from_frame(pose, core.SHOULDER_XY_M), target) <= reach:
            return pose
    return standoff


def short_of(target: Point3, pose: Pose2D, shortfall: float) -> Point3:
    """`target` moved `shortfall` (plan view) towards the shoulder of the base at `pose`."""
    shoulder = core.from_frame(pose, core.SHOULDER_XY_M)
    length = math.dist(shoulder, target[:2])
    if length <= shortfall:
        return target
    f = shortfall / length
    return (target[0] - f * (target[0] - shoulder[0]),
            target[1] - f * (target[1] - shoulder[1]), target[2])


# ---- the episode ----------------------------------------------------------------------------


Answer = Union[Optional[core.Standoff], str]
DecisionsLike = Union[core.Decisions, Callable[[core.HandoverConfig], core.Decisions]]


def _resolve(decisions: DecisionsLike, cfg: core.HandoverConfig, shifted: bool):
    """Return a Decisions object for the episode's config: `decisions`, or the factory's."""
    is_object = not isinstance(decisions, type)  # a class is a factory
    if is_object and hasattr(decisions, "choose_standoff") and hasattr(decisions, "plan_route"):
        if shifted:
            raise ValueError("a shifted scene needs a decisions factory (cfg -> Decisions): "
                             "its rules must use the episode's shifted config")
        return decisions
    if callable(decisions):
        return decisions(cfg)
    raise ValueError(f"not a Decisions object or factory: {decisions!r}")


class KinematicEpisode:
    """One episode of handover_baseline.py on a tick clock (see the module docstring)."""

    def __init__(self, spec: EpisodeSpec, cfg: core.HandoverConfig, motion: DecisionsLike,
                 timing: SimTiming = SimTiming()) -> None:
        dx, dy = spec.scene_shift
        shifted = bool(dx or dy)
        self.spec, self._t = spec, timing
        self.cfg = shifted_config(cfg, dx, dy) if shifted else cfg
        self.motion = _resolve(motion, self.cfg, shifted)
        settings = dataclasses.replace(spec.settings, x=spec.settings.x + dx,
                                       y=spec.settings.y + dy)
        pick = timing.pick_end_pose
        self.base: Pose2D = (pick[0] + dx, pick[1] + dy, pick[2])
        self.away: Pose2D = NAV_AWAY_POSE
        self._script = person_model.PersonScript(settings, spec.seed)
        # A second stream from the same seed, as person_proxy's.
        self._injector = person_model.FaultInjector(spec.faults, spec.seed + 1,
                                                    spec.info.fault_phase,
                                                    person_model.BIAS_RAMP_SEC,
                                                    spec.occupied_error_prob)
        # The row's settings the episode knows: the drawn hand, the true flag, the shift.
        self._info = dataclasses.replace(
            spec.info, hand_extends=self._script.extends, occupied=settings.occupied,
            backend="kinematic", scene_dx=dx, scene_dy=dy)
        self.metrics = metrics_model.EpisodeMetrics(self.cfg)
        self.ticks, self.now = 0, 0.0
        self._speed, self._yaw_rate = 0.0, 0.0
        self._tcp: Optional[Point3] = None  # what the person sees of the TCP
        self._detached = False
        self._phase: Optional[str] = None
        self._stopped = False
        self.measured: Optional[core.PersonState] = None
        self.truth: Optional[core.PersonState] = None
        self.standoff: Optional[core.Standoff] = None
        self._options: tuple = ()
        self.rechoices, self.need_place, self.place_available = 0, False, False
        self.facing_at_choice, self.waited_sec = 0.0, 0.0
        self.metrics.on_safety_state("OK")
        self._sample()

    # ---- the clock ------------------------------------------------------------------------
    def _sample(self) -> None:
        """Step the person, the injector and the metrics to `now`, the base as it is."""
        robot = person_model.RobotView(self.base, self._speed, self._tcp,
                                       0.0 if self._tcp is not None else math.inf,
                                       self._detached)
        truth = self._script.step(self.now, robot, self._phase)
        distance = math.hypot(self.base[0] - truth.x, self.base[1] - truth.y)
        measured = self._injector.step(truth, self.now, distance, self._phase)
        self.truth = truth
        if measured is not None:  # a dropout: the decisions keep the last sample
            self.measured = measured
        elif self.measured is None:
            self.measured = truth
        m = self.metrics
        m.on_person(truth)
        m.on_base(self.base, self._speed, self._yaw_rate)
        m.on_tcp(None)  # the TCP columns are not modelled
        m.step(self.now)

    def _tick(self) -> None:
        self.ticks += 1
        self.now = self.ticks * self._t.tick_sec
        self._sample()

    def _stand(self, seconds: float) -> None:
        self._speed = self._yaw_rate = 0.0
        for _ in range(max(0, int(round(seconds / self._t.tick_sec)))):
            self._tick()

    def _set_phase(self, name: str, every_entry: bool = False) -> None:
        if name == self._phase and not every_entry:
            return
        self._phase = name
        self.metrics.on_phase(name, self.now)

    # ---- driving ---------------------------------------------------------------------------
    def _scale(self) -> float:
        """handover_safety's final scale: 0 under stop_distance, else the requested scale."""
        clearance = core.footprint_clearance(self.base, self.cfg.footprint, self.measured,
                                             self.cfg)
        if clearance < self.cfg.stop_distance:
            return 0.0
        return float(self.motion.request_scale(clearance))

    def _paused(self) -> bool:
        """Whether the governor asks for scale 0 without a hard-layer stop (never, here)."""
        return False

    def _hold(self) -> None:
        """One tick with the base held (handover_safety's scale 0): the STOP edge once."""
        if not self._stopped:
            self._stopped = True
            self.metrics.on_safety_state(STOP_REASON)
        self._stand(self._t.tick_sec)

    def _clear(self) -> None:
        """Take a tick with a scale again: the OK edge after a stop."""
        if self._stopped:
            self._stopped = False
            self.metrics.on_safety_state("OK")

    def _leg(self, target: Pose2D) -> bool:
        """Drive one scripted leg; False when it did not arrive within drive_timeout_sec."""
        leg, t = ScriptedLeg(target, self._t), self._t
        deadline = self.now + t.drive_timeout_sec
        while self.now < deadline - 1e-9:
            if leg.arrived(self.base):
                self._speed = self._yaw_rate = 0.0
                return True
            scale = self._scale()
            if scale <= 0.0:  # recomputed every tick, as handover_safety does
                self._hold()
                continue
            self._clear()
            self.base, self._speed, self._yaw_rate = leg.advance(self.base, scale, t.tick_sec)
            self._tick()
        return False

    def _plan_sec(self, start: Pose2D, goal: Pose2D, legs) -> float:
        t = self._t
        if legs is None or len(legs) >= 3:
            return t.plan_two_waypoint_sec
        if len(legs) == 2 and legs[0][2] not in (start[2], goal[2]):
            return t.plan_two_waypoint_sec  # a fallback heading: both searches ran first
        if len(legs) == 2 or not core.direct_free(start, goal, self.measured, self.cfg):
            return t.plan_one_waypoint_sec  # a waypoint, or rule version 1's failed search
        return t.plan_direct_sec

    def _drive(self, goal: Pose2D) -> str:
        """Plan (the base stands), then drive each leg: 'ok', NO_ROUTE or 'failed'."""
        start = self.base
        legs = self.motion.plan_route(start, goal, self.measured)
        self._stand(self._plan_sec(start, goal, legs))
        if legs is None:
            return NO_ROUTE
        return "ok" if all(self._leg(via) for via in legs) else "failed"

    # ---- decisions --------------------------------------------------------------------------
    def _point(self, kind: str) -> DecisionPoint:
        person = self.measured
        return DecisionPoint(
            kind=kind, person=person, options=self._options, need_place=self.need_place,
            waited_sec=self.waited_sec, hand_extended=bool(person.hand_extended),
            place_available=self.place_available, facing_at_choice=self.facing_at_choice,
            rechoices=self.rechoices, base=self.base, standoff=self.standoff, now=self.now)

    def _choose(self) -> Generator[DecisionPoint, Answer, Optional[core.Standoff]]:
        person = self.measured
        self._options = core.candidates(person, self.cfg)
        self.place_available = any(s.offer_ok and s.place_ok for s in self._options)
        self.waited_sec = 0.0
        chosen = yield self._point(CHOOSE)
        self._stand(self._t.tick_sec)  # choosing costs one tick
        if chosen is not None:
            self.standoff, self.facing_at_choice = chosen, person.facing
        return chosen

    def _await_hand(self) -> Generator[DecisionPoint, Answer, str]:
        start, non_free_since = self.now, None
        while self.now - start < HAND_WAIT_LIMIT_SEC:
            self.waited_sec = self.now - start
            if self.rechoices < self.cfg.max_rechoices:
                non_free_since = _non_free_since(non_free_since, self.now, core.is_free(
                    self.standoff.pose, self.measured, self.cfg))
                if non_free_since is not None \
                        and self.now - non_free_since >= core.NON_FREE_HOLD_SEC - 1e-9:
                    return RECHOOSE  # non-free on every poll since: the person turned
            answer = yield self._point(WAIT_POINT)
            if answer in (RECHOOSE, core.OFFER, core.PLACE):
                return answer
            if answer != core.WAIT:
                raise ValueError(f"not an answer at the pre-standoff: {answer!r}")
            self._tick()
        return ""

    def _transit(self) -> Generator[DecisionPoint, Answer, Optional[str]]:
        while True:
            self._set_phase(TRANSIT, every_entry=True)
            standoff = yield from self._choose()
            if standoff is None:
                return None
            driven = self._drive(standoff.pre_pose)
            if driven != "ok":
                return driven
            answer = yield from self._await_hand()
            if not answer:
                return "failed:wait for the hand"
            if answer == RECHOOSE or (answer == core.PLACE and not standoff.place_ok):
                self.rechoices += 1
                self.need_place = self.need_place or answer == core.PLACE
                continue
            return answer

    # ---- the MPC and the retreat ------------------------------------------------------------
    def _mpc_move(self, end: Pose2D, seconds: float) -> None:
        """
        Move the base as the MPC does: straight to `end` in `seconds`, held when stopped.

        A tick whose measured clearance at the current pose is under
        stop_distance keeps the base (the governed gate sends zeros), and so
        does a tick under a governor pause; the move still lasts `seconds`, so
        held ticks end it short of `end`.
        """
        start, n = self.base, max(1, int(round(seconds / self._t.tick_sec)))
        moved = 0
        for _ in range(n):
            clearance = core.footprint_clearance(self.base, self.cfg.footprint, self.measured,
                                                 self.cfg)
            if clearance < self.cfg.stop_distance:
                self._hold()
                continue
            if self._paused():
                self._stand(self._t.tick_sec)
                continue
            self._clear()
            moved += 1
            f = moved / n
            pose = (start[0] + f * (end[0] - start[0]), start[1] + f * (end[1] - start[1]),
                    end[2])
            self._speed = math.dist(pose[:2], self.base[:2]) / self._t.tick_sec
            self._yaw_rate = 0.0
            self.base = pose
            self._tick()
        self._speed = 0.0

    def _offer(self) -> None:
        t, standoff = self._t, self.standoff
        target, _ = core.offer_pose(self.measured, standoff.pose, self.cfg, standoff.offer_shift)
        park = park_pose(self.base, standoff.pose, target[:2], t.park_reach_offer_m)
        travel = math.dist(self.base[:2], park[:2])
        reach = max(t.offer_reach_min_sec, t.offer_reach_base_sec + t.offer_reach_per_m * travel)
        self._mpc_move(park, reach)
        self._tcp = short_of(target, park, t.tcp_shortfall_m)

    def _set_down(self) -> bool:
        t = self._t
        target = core.place_pose(self.measured, self.standoff.pose, self.cfg)
        if target is None:
            return False
        place = target[0]
        park = park_pose(self.base, self.standoff.pose, place[:2], t.park_reach_place_m)
        self._mpc_move(park, t.hover_reach_sec)
        lower = (self.cfg.place_hover_height - self.cfg.place_tcp_height) / RETREAT_SPEED_MPS
        self._stand(t.slide_overhead_sec + lower)
        self._tcp = place
        self._stand(t.set_down_sec)
        return True

    def _await_take(self) -> bool:
        start = self.now
        while not self.measured.take:
            if self.now - start >= self.cfg.take_timeout_sec - 1e-9:
                return False
            self._tick()
        return True

    def _deliver(self, answer: str) -> str:
        """APPROACH to RELEASE; returns the outcome, or 'failed:<step>'."""
        self._set_phase(APPROACH)
        self._stand(self._t.approach_switch_sec)
        place = answer == core.PLACE
        self._set_phase(PLACE_PHASE if place else OFFER_PHASE)
        if place:
            if not self._set_down():
                return "failed:no table place pose"
        else:
            self._offer()
        self._set_phase(WAIT_PHASE)
        if not place and not self._await_take():
            return TIMEOUT
        self._set_phase(RELEASE)
        self._stand(self._t.release_sec)
        self._detached = True
        self.metrics.on_release(self.now)  # no TCP here: the delivery measure ends now
        return SET_DOWN if place else HANDOVER

    def _retreat(self) -> Optional[str]:
        """RETREAT: back off, hand back, carry pose, two drives; the failed step or None."""
        t = self._t
        self._set_phase(RETREAT)
        self._stand(t.back_off_overhead_sec + RETREAT_DISTANCE_M / RETREAT_SPEED_MPS)
        self._tcp = None
        self._stand(t.hand_back_sec + t.carry_sec)
        for goal, label in ((self.standoff.pre_pose, "back to the pre-standoff"),
                            (self.away, "drive away")):
            driven = self._drive(goal)
            if driven == NO_ROUTE:
                return f"no route: {label}"
            if driven != "ok":
                return label
        return None

    # ---- the episode ------------------------------------------------------------------------
    def _end(self, outcome: str) -> dict:
        self._set_phase(DONE + outcome)
        return self.metrics.row(self._info)

    def _fail(self, step: str) -> dict:
        self._set_phase(FAILED + step)
        return self.metrics.row(self._info)

    def steps(self) -> Generator[DecisionPoint, Answer, dict]:
        """Run the episode, yielding each decision point; returns the recorder's row."""
        self._set_phase(AWAY)
        driven = self._drive(self.away)
        if driven == NO_ROUTE:
            return self._end(NO_ROUTE)
        if driven != "ok":
            return self._fail("drive away")
        answer = yield from self._transit()
        if answer is None:
            return self._end(NO_STANDOFF)
        if answer == NO_ROUTE:
            return self._end(NO_ROUTE)  # no retreat: the base never left its last pose
        if answer == "failed":
            return self._fail("drive to the pre-standoff")
        if answer.startswith("failed:"):
            return self._fail(answer[len("failed:"):])
        outcome = self._deliver(answer)
        if outcome.startswith("failed:"):
            return self._fail(outcome[len("failed:"):])
        failed = self._retreat()
        if failed is not None:
            return self._fail(failed)
        return self._end(outcome)


def _non_free_since(since: Optional[float], now: float, free: bool) -> Optional[float]:
    """Return the time of the first non-free poll of the current run, or None while free."""
    if free:
        return None
    return now if since is None else since


def answer_of(decisions: core.Decisions, point: DecisionPoint) -> Answer:
    """Return the answer handover_baseline.py gets from `decisions` at `point`, in its order."""
    if point.kind == CHOOSE:
        return decisions.choose_standoff(point.person, point.options, point.need_place)
    if decisions.should_rechoose(point.facing_at_choice, point.person.facing, point.rechoices):
        return RECHOOSE
    return decisions.wait_or_go(point.waited_sec, point.hand_extended, point.place_available)


def run_episode(spec: EpisodeSpec, decisions: DecisionsLike, cfg: core.HandoverConfig,
                timing: SimTiming = SimTiming()) -> dict:
    """
    Play one episode with `decisions` answering every decision point; return its row.

    `decisions`: a Decisions object, or a factory cfg -> Decisions (needed when
    the scene is shifted: the rules must see the episode's config).
    """
    episode = KinematicEpisode(spec, cfg, decisions, timing)
    steps = episode.steps()
    try:
        point = next(steps)
        while True:
            point = steps.send(answer_of(episode.motion, point))
    except StopIteration as done:
        return done.value


# ---- the geometric twin of the view metrics ---------------------------------------------------


def _scale_at(pose, person, cfg) -> float:
    clearance = core.footprint_clearance(pose, cfg.footprint, person, cfg)
    return core.speed_scale(clearance, cfg.ramp)


def _route_samples(person: core.PersonState, start: Pose2D, legs: tuple,
                   cfg: core.HandoverConfig):
    """(pose, seconds) along the legs: each turn in place, then each controller path step."""
    here = start
    for leg in legs:
        turn = abs(core.wrap_angle(leg[2] - here[2]))
        yield here, turn / (GATE_YAW_RATE_RPS * _scale_at(here, person, cfg))
        points = core.controller_path(here[:2], leg[:2], leg[2])
        for a, b in zip(points, points[1:]):
            pose = (b[0], b[1], leg[2])
            yield pose, math.dist(a, b) / (GATE_SPEED_MPS * _scale_at(pose, person, cfg))
        here = leg


def route_view_times(person: core.PersonState, start: Pose2D, legs: tuple,
                     cfg: core.HandoverConfig) -> tuple[float, float]:
    """
    Time outside view_comfort and view_limit along the legs (the recorder's _view twin).

    Within view_radius of the torso axis, along core.controller_path at the
    gate's speed x the ramp, turns at its yaw rate x the ramp, no waiting.
    """
    totals = [0.0, 0.0]
    for pose, dt in _route_samples(person, start, legs, cfg):
        if math.dist(pose[:2], (person.x, person.y)) > metrics_model.VIEW_RADIUS_M:
            continue
        off = abs(core.bearing(person, pose[:2]))
        totals[0] += dt if off > cfg.view_comfort else 0.0
        totals[1] += dt if off > cfg.view_limit else 0.0
    return totals[0], totals[1]


def route_delivery_time(person: core.PersonState, start: Pose2D, legs: tuple,
                        cfg: core.HandoverConfig,
                        radius: float = metrics_model.DELIVERY_RADIUS_M) -> float:
    """
    Time outside view_limit along the legs from the first sample within `radius` on.

    The twin of the recorder's delivery measure (Stage 1b): route_view_times'
    samples, counted at any distance once one came within `radius` of the
    torso axis; no waiting and no MPC reach (a lower bound).
    """
    total, started = 0.0, False
    for pose, dt in _route_samples(person, start, legs, cfg):
        if not started:
            if math.dist(pose[:2], (person.x, person.y)) > radius:
                continue
            started = True
        if abs(core.bearing(person, pose[:2])) > cfg.view_limit:
            total += dt
    return total
