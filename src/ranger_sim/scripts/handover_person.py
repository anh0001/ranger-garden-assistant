"""
The scripted seated person of the handover study, without ROS (docs/sim_handover_baseline.md).

Moved unchanged out of person_proxy.py (Stage 1) so that the kinematic
simulator (handover_episode.py) can run it without rclpy; person_proxy.py
loads this file by path and re-exports every public name.

PersonScript (pure, seeded): faces start_facing until the robot's footprint
was farther than turn_distance from the torso axis, then facing_yaw. Once
turned, when the robot's base has stood within notice_distance, slower
than still_speed, for still_sec, and hand_extends: after a delay
drawn from reaction_delay the hand moves at hand_speed to its extended
position. When the TCP has been within take_reach of the shoulder and
still for still_sec, after a second delay from the same range the hand
moves to the TCP and `take` turns true on contact. After the object
detaches the hand returns to rest. facing_change is added to the
facing facing_change_delay after the robot first stood still nearby; or,
with facing_change_at (Stage 4, the exogenous turn), that long after the
baseline's AWAY phase ended, whatever the robot does afterwards (step()'s
`phase`; a script that is never told a phase after AWAY does not turn).

FaultInjector (pure): turns a ground-truth sample into the measured one
(person_proxy.py's docstring describes the twelve fault values).

The occupied cue (Stage 1, docs/sim_handover_policy.md): `occupied` says the
person's hands are busy and is in every PersonState. With
extend_from_occupied the script draws once, from its own stream
"extends:<seed>", whether the hand extends: with extend_prob_occupied when
occupied, else extend_prob_idle (starting values, not estimates); without
it hand_extends rules as before. PersonScript.extends is the drawn value.
FaultInjector's occupied_error_prob misreads the flag for the whole episode
(drawn once, from the stream "occupied:<seed>"): a misreading, not flicker.
The defaults (not occupied, no draw, no misreading) are Stage 0.5's person,
sample for sample.

Simulation only: nothing here commands the robot or reaches a CAN bus.
"""

import dataclasses
import importlib.util
import math
from pathlib import Path
import random
from typing import Optional


def _load_core():
    # resolve(): with --symlink-install this file is a link into the source tree.
    path = Path(__file__).resolve().with_name("handover_core.py")
    spec = importlib.util.spec_from_file_location("handover_core", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


core = _load_core()
PersonState = core.PersonState
Point2 = core.Point2
Point3 = core.Point3

# Defaults of the node parameters of the same name (config/handover.yaml).
RATE_HZ = 20.0
START_FACING_RAD = 0.0
TURN_DISTANCE_M = 1.5
NOTICE_DISTANCE_M = 1.5
STILL_SPEED_MPS = 0.02
STILL_SEC = 0.5
HAND_SPEED_MPS = 0.5
HAND_REST = [0.25, 0.18, 0.62]  # forward, to the hand's side, world z
HAND_EXTENDED = [0.40, 0.20, 0.80]
TAKE_REACH_M = 0.65
SHOULDER_HEIGHT_M = 1.00  # world z
SEAT_HEIGHT_M = 0.435  # world z
FACING_CHANGE_DELAY_SEC = 1.0
TAKEN_OBJECT_POSE = [1.00, -0.62, 0.801]  # world
# With fault_phase set, a bias grows from 0 over this long (0.0: a step). 0.3 m then
# moves at most 0.06 m between two 20 Hz samples, under max_body_jump (0.15 m).
BIAS_RAMP_SEC = 0.25
# Launch-argument defaults (handover_baseline.launch.py).
PERSON_XY = (0.504, -0.858)
REACTION_DELAY = [0.5, 1.0]
FAULT_FIELDS = ("bias_x", "bias_y", "noise_std", "dropout_start", "dropout_sec",
                "stale_start", "stale_sec", "latency_sec", "jump_at", "jump_x", "jump_y",
                "trigger_distance")
NON_NEGATIVE_FAULTS = frozenset(FAULT_FIELDS) - {"bias_x", "bias_y", "jump_x", "jump_y"}
HAND_SIDES = {"left": 1.0, "right": -1.0}  # + = the person's left
# The occupied cue (Stage 1): starting values, not estimates (config/handover.yaml).
EXTEND_PROB_IDLE = 0.9
EXTEND_PROB_OCCUPIED = 0.1
CONTACT_M = 0.02  # hand this close to its goal: arrived (the take: touching the object)
TIME_EPS_SEC = 1e-9  # fault window edges
AWAY_PHASE = "AWAY"  # handover_baseline.py's phase before TRANSIT


@dataclasses.dataclass(frozen=True)
class RobotView:
    """What the person sees of the robot (ground truth)."""

    base: Optional[core.Pose2D]  # odom
    base_speed: float  # m/s
    tcp: Optional[Point3]  # odom
    tcp_speed: float  # m/s
    object_detached: bool


@dataclasses.dataclass(frozen=True)
class ScriptSettings:
    """Parameters of PersonScript (see the module docstring)."""

    x: float
    y: float
    start_facing: float
    facing_yaw: float
    facing_change: float
    facing_change_delay: float
    hand_side: float  # +1 left, -1 right
    hand_extends: bool
    reaction_delay: tuple[float, float]
    turn_distance: float
    notice_distance: float
    still_speed: float
    still_sec: float
    hand_speed: float
    hand_rest: Point3  # forward, side, world z
    hand_extended: Point3
    take_reach: float
    shoulder_height: float  # world z
    footprint: core.Rect
    # Stage 1, the occupied cue; the defaults are Stage 0.5's person.
    occupied: bool = False
    extend_from_occupied: bool = False
    extend_prob_idle: float = EXTEND_PROB_IDLE
    extend_prob_occupied: float = EXTEND_PROB_OCCUPIED
    # Stage 4, the exogenous turn: seconds after AWAY ended; None is the trigger above.
    facing_change_at: Optional[float] = None


def check_probability(name: str, value) -> float:
    """Return `value` as a probability; ValueError naming `name` unless it is in [0, 1]."""
    if isinstance(value, bool) or not isinstance(value, (int, float)) \
            or not 0.0 <= value <= 1.0:
        raise ValueError(f"{name} must be a probability in [0, 1], got {value!r}")
    return float(value)


def extends_of(hand_extends: bool, occupied: bool, extend_from_occupied: bool, seed: int,
               prob_idle: float = EXTEND_PROB_IDLE,
               prob_occupied: float = EXTEND_PROB_OCCUPIED) -> bool:
    """Whether the hand extends: hand_extends, or with the cue a draw of its own stream."""
    if not extend_from_occupied:
        return bool(hand_extends)
    share = prob_occupied if occupied else prob_idle
    return random.Random(f"extends:{seed}").random() < share


def draw_extends(settings: "ScriptSettings", seed: int) -> bool:
    """extends_of() for a person's settings and seed."""
    return extends_of(settings.hand_extends, settings.occupied, settings.extend_from_occupied,
                      seed, settings.extend_prob_idle, settings.extend_prob_occupied)


def check_delay(values) -> tuple[float, float]:
    """Return reaction_delay as (min, max); ValueError unless 0 <= min <= max, finite."""
    if len(values) != 2 or not all(math.isfinite(float(v)) for v in values):
        raise ValueError(f"reaction_delay must be [min, max] seconds, got {list(values)}")
    low, high = (float(v) for v in values)
    if not 0.0 <= low <= high:
        raise ValueError(f"reaction_delay needs 0 <= min <= max, got {list(values)}")
    return low, high


def _towards(start: Point3, goal: Point3, step: float) -> Point3:
    distance = math.dist(start, goal)
    if distance <= step or distance == 0.0:
        return tuple(goal)
    fraction = step / distance
    return tuple(s + (g - s) * fraction for s, g in zip(start, goal))


class PersonScript:
    """The person's behaviour; time comes in, a PersonState comes out (seeded, no clock)."""

    def __init__(self, settings: ScriptSettings, seed: int) -> None:
        self._s = settings
        self._rng = random.Random(seed)
        self._extends = draw_extends(settings, seed)  # its own stream: the delays stay
        self._turned = False
        self._facing_changed = False
        self._still_since: Optional[float] = None
        self._first_still_near: Optional[float] = None
        self._saw_away = False
        self._away_ended: Optional[float] = None
        self._reaction_at: Optional[float] = None
        self._tcp_still_since: Optional[float] = None
        self._take_at: Optional[float] = None
        self._take = False
        self._taken = False  # the object was taken: back to rest for good
        self._last_now: Optional[float] = None
        self._hand: Optional[Point3] = None

    @property
    def extends(self) -> bool:
        """Whether the hand of this person reaches out: the cue's draw, else hand_extends."""
        return self._extends

    @property
    def taken(self) -> bool:
        """Whether the person took the object (it detached after the take)."""
        return self._taken

    def facing(self) -> float:
        """Return the facing of now (rad, odom)."""
        if not self._turned:
            return self._s.start_facing
        change = self._s.facing_change if self._facing_changed else 0.0
        return core.wrap_angle(self._s.facing_yaw + change)

    def _local(self, offset: Point3) -> Point3:
        """Return a point given as (forward, to the hand's side, world z) in odom."""
        forward, side, z = offset
        side *= self._s.hand_side
        facing = self.facing()
        c, s = math.cos(facing), math.sin(facing)
        return (self._s.x + c * forward - s * side, self._s.y + s * forward + c * side,
                z + core.ODOM_Z_OFFSET_M)

    def shoulder(self) -> Point3:
        """Return the shoulder of the hand's side (odom)."""
        return self._local((0.0, self._s.hand_rest[1], self._s.shoulder_height))

    def _robot_distance(self, robot: RobotView) -> float:
        if robot.base is None:
            return math.inf
        local = core.to_frame(robot.base, (self._s.x, self._s.y))
        return core.point_rect_distance(local, self._s.footprint)

    def _delay(self) -> float:
        return self._rng.uniform(*self._s.reaction_delay)

    def _update_still(self, now: float, robot: RobotView, near: bool) -> bool:
        """Whether the robot has stood still within notice_distance for still_sec."""
        if near and robot.base is not None and robot.base_speed < self._s.still_speed:
            if self._still_since is None or now < self._still_since:
                self._still_since = now
        else:
            self._still_since = None
        still = self._still_since is not None and now - self._still_since >= self._s.still_sec
        if self._turned and near and still and self._first_still_near is None:
            self._first_still_near = now
        return still

    def _update_take(self, now: float, robot: RobotView) -> None:
        if robot.tcp is None or self._take_at is not None:
            return
        within = math.dist(robot.tcp, self.shoulder()) <= self._s.take_reach
        if within and robot.tcp_speed < self._s.still_speed:
            if self._tcp_still_since is None or now < self._tcp_still_since:
                self._tcp_still_since = now
            if now - self._tcp_still_since >= self._s.still_sec:
                self._take_at = now + self._delay()
        else:
            self._tcp_still_since = None

    def _hand_goal(self, now: float, robot: RobotView) -> Point3:
        rest = self._local(self._s.hand_rest)
        if self._taken or self._reaction_at is None or now < self._reaction_at:
            return rest
        if self._take_at is not None and now >= self._take_at and robot.tcp is not None:
            return robot.tcp
        return self._local(self._s.hand_extended)

    def _facing_change_due(self, now: float, phase: Optional[str]) -> bool:
        """Whether the facing change has come: the exogenous time, else the old trigger."""
        if self._s.facing_change_at is None:
            return (self._first_still_near is not None
                    and now - self._first_still_near >= self._s.facing_change_delay)
        if phase == AWAY_PHASE:
            self._saw_away = True
        elif phase and self._saw_away and self._away_ended is None:
            self._away_ended = now
        return (self._away_ended is not None
                and now - self._away_ended >= self._s.facing_change_at - TIME_EPS_SEC)

    def step(self, now: float, robot: RobotView, phase: Optional[str] = None) -> PersonState:
        """Advance to `now` with the robot as seen (`phase`: the baseline's); return the state."""
        dt = 0.0 if self._last_now is None else max(0.0, now - self._last_now)
        self._last_now = now
        distance = self._robot_distance(robot)
        # An unknown robot (no /odom yet) is not "far": the person keeps facing
        # the table until the robot has been seen away from it.
        if not self._turned and robot.base is not None and distance > self._s.turn_distance:
            self._turned = True
        near = distance <= self._s.notice_distance
        still = self._update_still(now, robot, near)
        if not self._facing_changed and self._facing_change_due(now, phase):
            self._facing_changed = True
        if (self._turned and near and still and self._extends
                and self._reaction_at is None and not self._taken):
            self._reaction_at = now + self._delay()
        extended_goal = self._local(self._s.hand_extended)
        if self._hand is None:
            self._hand = self._local(self._s.hand_rest)
        arrived = math.dist(self._hand, extended_goal) <= CONTACT_M
        if (arrived or self._take_at is not None) and not self._taken:
            self._update_take(now, robot)
        if self._take and robot.object_detached:
            self._take, self._taken = False, True
        goal = self._hand_goal(now, robot)
        self._hand = _towards(self._hand, goal, self._s.hand_speed * dt)
        reaching = self._take_at is not None and now >= self._take_at and not self._taken
        if reaching and robot.tcp is not None and math.dist(self._hand, robot.tcp) <= CONTACT_M:
            self._take = True
        extended = not self._taken and (
            reaching or math.dist(self._hand, extended_goal) <= CONTACT_M)
        return PersonState(self._s.x, self._s.y, self.facing(), self._hand, extended,
                           self._take, now, self._s.occupied)


# ---- fault injection ---------------------------------------------------------------


@dataclasses.dataclass(frozen=True)
class Faults:
    """The twelve fault values (see the module docstring)."""

    bias_x: float
    bias_y: float
    noise_std: float
    dropout_start: float
    dropout_sec: float
    stale_start: float
    stale_sec: float
    latency_sec: float
    jump_at: float
    jump_x: float
    jump_y: float
    trigger_distance: float


def parse_faults(values) -> Faults:
    """Return the faults list as Faults; ValueError for a bad length, a NaN or a negative time."""
    if len(values) != len(FAULT_FIELDS):
        raise ValueError(f"faults must have {len(FAULT_FIELDS)} values {list(FAULT_FIELDS)}, "
                         f"got {len(values)}")
    numbers = [float(v) for v in values]
    for name, value in zip(FAULT_FIELDS, numbers):
        if not math.isfinite(value):
            raise ValueError(f"faults {name} must be finite, got {value}")
        if name in NON_NEGATIVE_FAULTS and value < 0.0:
            raise ValueError(f"faults {name} must not be negative, got {value}")
    return Faults(*numbers)


def _shifted(sample: PersonState, dx: float, dy: float) -> PersonState:
    hx, hy, hz = sample.hand
    return dataclasses.replace(sample, x=sample.x + dx, y=sample.y + dy,
                               hand=(hx + dx, hy + dy, hz))


class FaultInjector:
    """Turn a ground-truth sample into the measured one (None: nothing is published)."""

    def __init__(self, faults: Faults, seed: int, phase_trigger: str = "",
                 bias_ramp_sec: float = 0.0, occupied_error_prob: float = 0.0) -> None:
        self._f = faults
        self._rng = random.Random(seed)
        # The occupied flag is misread for the whole episode, drawn once (its own stream).
        error = check_probability("occupied_error_prob", occupied_error_prob)
        self._misread = random.Random(f"occupied:{seed}").random() < error
        self._identity = not any(dataclasses.astuple(faults)) and not self._misread
        self._phase_trigger = phase_trigger
        self._bias_ramp = bias_ramp_sec
        self._trigger: Optional[float] = None
        self._armed = False
        self._queue: list[PersonState] = []
        self._stale: Optional[PersonState] = None

    def _since_trigger(self, now: float) -> Optional[float]:
        return None if self._trigger is None else now - self._trigger

    @staticmethod
    def _inside(t: Optional[float], start: float, duration: float) -> bool:
        # TIME_EPS_SEC: sample times are sums of floats (2.05 - 1.85 < 0.2).
        return (t is not None and duration > 0.0
                and start - TIME_EPS_SEC <= t < start + duration - TIME_EPS_SEC)

    def active(self, now: float) -> str:
        """Return the windowed faults active at `now`, '+'-joined; empty for none."""
        t, f = self._since_trigger(now), self._f
        names = []
        if self._inside(t, f.dropout_start, f.dropout_sec):
            names.append("dropout")
        if self._inside(t, f.stale_start, f.stale_sec):
            names.append("stale")
        if t is not None and t >= f.jump_at - TIME_EPS_SEC and (f.jump_x or f.jump_y):
            names.append("jump")
        if t is not None and self._phase_trigger and (f.bias_x or f.bias_y):
            names.append("bias")  # late only: a Stage 0 bias is on from arming, no edge
        return "+".join(names)

    def _arm(self, now: float, robot_distance: float, phase: Optional[str]) -> None:
        f = self._f
        if self._phase_trigger:
            # Armed and triggered at the first sample at that phase of the baseline, or
            # at a later one should a phase shorter than one tick be missed; no phase
            # yet, or a latched DONE: / FAILED:, never matches.
            if not self._armed and phase in core.PHASES and (
                    core.PHASES.index(phase) >= core.PHASES.index(self._phase_trigger)):
                self._armed, self._trigger = True, now
            return
        # Armed once the robot has been at least trigger_distance away: the pick
        # slot is ~1 m from the person, so "first below 1.2 m" would otherwise
        # fire at startup, during the pick (Gazebo, 2026-11-26).
        if not self._armed and (f.trigger_distance == 0.0
                                or (math.isfinite(robot_distance)
                                    and robot_distance >= f.trigger_distance)):
            self._armed = True
        if self._armed and self._trigger is None and (f.trigger_distance == 0.0
                                                      or robot_distance < f.trigger_distance):
            self._trigger = now

    def _bias(self, t: Optional[float]) -> tuple[float, float]:
        """Return the bias; with a phase trigger it grows from 0 over bias_ramp_sec (a drift)."""
        f, ramp = self._f, 1.0
        if self._phase_trigger and self._bias_ramp > 0.0:
            ramp = min(1.0, max(0.0, t or 0.0) / self._bias_ramp)
        return f.bias_x * ramp, f.bias_y * ramp

    def step(self, sample: PersonState, now: float, robot_distance: float,
             phase: Optional[str] = None) -> Optional[PersonState]:
        """
        Return the measured sample for ground truth `sample` at `now`.

        `robot_distance`: ground-truth base_footprint origin to torso axis (m),
        for the distance trigger; `phase`: the baseline's latest phase (None:
        none yet), for the phase trigger.
        """
        if self._identity:
            return sample
        return self._read(self._measure(sample, now, robot_distance, phase))

    def _read(self, sample: Optional[PersonState]) -> Optional[PersonState]:
        if sample is None or not self._misread:
            return sample
        return dataclasses.replace(sample, occupied=not sample.occupied)

    def _measure(self, sample: PersonState, now: float, robot_distance: float,
                 phase: Optional[str]) -> Optional[PersonState]:
        f = self._f
        self._arm(now, robot_distance, phase)
        if not self._armed:
            return sample
        t = self._since_trigger(now)
        dx, dy = self._bias(t)
        if f.noise_std > 0.0:
            dx += self._rng.gauss(0.0, f.noise_std)
            dy += self._rng.gauss(0.0, f.noise_std)
        if t is not None and t >= f.jump_at - TIME_EPS_SEC:
            dx, dy = dx + f.jump_x, dy + f.jump_y
        self._queue.append(_shifted(sample, dx, dy) if (dx or dy) else sample)
        delivered = None
        while self._queue and self._queue[0].stamp_sec <= now - f.latency_sec + TIME_EPS_SEC:
            delivered = self._queue.pop(0)
        if self._inside(t, f.stale_start, f.stale_sec):
            if self._stale is None:
                self._stale = delivered
            delivered = self._stale
        if self._inside(t, f.dropout_start, f.dropout_sec):
            return None
        return delivered
