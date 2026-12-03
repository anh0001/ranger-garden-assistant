"""
The learned policy's interface: features, masks, a NumPy forward pass, PolicyDecisions.

Stage 1 (docs/sim_handover_policy.md). The policy decides the standoff, the
re-choice and wait-or-go; the speed scale and the route stay with rule
version 2 (PolicyDecisions inherits request_scale and plan_route).

  Action: 39 discrete. 0-34 a candidate slot, bearing_index x 5 +
      distance_index in the config's order (candidate_bearings x
      candidate_distances); 35 WAIT, 36 OFFER, 37 PLACE, 38 RECHOOSE.
  Mask: at a choice, a slot whose candidate is free and, without need_place,
      has an offer version 2 fits (fit_offer: the offer and its shift stay the
      rule's), or, with need_place, reaches both the offer and the table. At
      the pre-standoff: WAIT before hand_wait_long_sec, OFFER always, PLACE
      when some free standoff reaches the table, RECHOOSE while re-choices are left.
      offer_lock (Stage 2b, default "off"): "hand" allows OFFER only to an extended
      hand or once the wait reached hand_wait_long_sec; "hand_and_place" also holds
      PLACE until the hand or hand_wait_sec.
      Under a commitment contract (Stage 4, handover_commitment.py) the driver gives
      the valid answers at the pre-standoff (`allowed`: the mask is exactly those,
      whatever the lock) and an admission of the standoffs (`admit`: a slot the
      admission refuses is masked; the observation is unchanged).
  Observation: 399 values in [-2, 2]: 14 global (FEATURES) and 11 per slot
      (zeros when the slot is not free). The robot pose is what the decisions
      know without being told: nav_away_pose at the first choice, then the
      pre-standoff of the last choice; at a waiting point the slot block is
      the one of the last choice. The per-slot route features come from the
      direct path (exact when direct_free is 1, a lower bound otherwise).
      path_outside_70 is versioned (OBSERVATION_VERSION, Stage 1b): version 1
      (Stage 1) is route_view_times' outside 70 deg, version 2 is
      route_delivery_time (the delivery measure's twin, counted from 2 m);
      the size stays 399. policy.npz carries observation_version; a file
      without it is version 1.
  Decisions at the pre-standoff: at waited_sec 0, then on every
      WAIT_DECISION_SEC step of waited_sec and at every edge of
      hand_extended; between them the last answer is repeated (WaitClock),
      whatever the poll period, so Gazebo and the simulator decide alike.
  A RECHOOSE answer comes from wait_or_go (should_rechoose only records the
      facing and the re-choices): handover_baseline.py and the simulator both
      treat any answer but WAIT as final and re-choose on "rechoose".

PolicyObserver builds the observations and masks for PolicyDecisions and for
handover_env.HandoverEnv alike (one function, the same inputs). forward() is
the trained MLP (tanh layers, logits, invalid actions at minus infinity,
argmax); policy.npz files come from tools/export_handover_policy.py.

NumPy only: handover_baseline.py loads this file in the ROS Python, without
the training libraries. Every threshold is a starting value. Simulation only.
"""

import dataclasses
import importlib.util
import json
import math
from pathlib import Path
from typing import Optional, Union
import zipfile

import numpy as np


def _load_sibling(name: str):
    # resolve(): with --symlink-install this file is a link into the source tree.
    path = Path(__file__).resolve().with_name(f"{name}.py")
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


sim = _load_sibling("handover_episode")  # route_view_times, NAV_AWAY_POSE, RECHOOSE
rules_v2 = sim.rules_v2
core = sim.core

N_BEARINGS, N_DISTANCES = 7, 5
N_SLOTS = N_BEARINGS * N_DISTANCES
WAIT_ACTION, OFFER_ACTION, PLACE_ACTION, RECHOOSE_ACTION = 35, 36, 37, 38
ACTION_DIM = 39
RECHOOSE = sim.RECHOOSE
ANSWERS = {WAIT_ACTION: core.WAIT, OFFER_ACTION: core.OFFER, PLACE_ACTION: core.PLACE,
           RECHOOSE_ACTION: RECHOOSE}
OFFER_LOCK_OFF, OFFER_LOCK_HAND, OFFER_LOCK_HAND_AND_PLACE = "off", "hand", "hand_and_place"
OFFER_LOCKS = (OFFER_LOCK_OFF, OFFER_LOCK_HAND, OFFER_LOCK_HAND_AND_PLACE)
# A wait has reached a limit within WaitClock.due's 1e-9 s: waited_sec is a difference of
# tick times and can read a hair under 12.0 s at the decision the clock takes there.
LOCK_REACHED_TOLERANCE_SEC = 1e-9
GLOBAL_FEATURES = ("is_choice", "need_place", "facing_sin", "facing_cos", "hand_side",
                   "hand_extended", "occupied", "waited", "rechoices", "place_available",
                   "facing_turned", "robot_bearing_sin", "robot_bearing_cos", "robot_distance")
SLOT_FEATURES = ("free", "bearing", "distance", "offer_ok", "place_ok", "clearance",
                 "person_reach", "path_length", "path_outside_70", "direct_free", "chosen")
FEATURES = GLOBAL_FEATURES + tuple(f"slot{i}_{name}" for i in range(N_SLOTS)
                                   for name in SLOT_FEATURES)
OBS_DIM = len(FEATURES)  # 399
FEATURE_CLIP = 2.0
WAIT_DECISION_SEC = 0.5
# Feature scales (starting values: each puts its usual range inside [-1, 1]).
ROBOT_DISTANCE_SCALE_M = 3.0
PATH_LENGTH_SCALE_M = 4.0
VIEW_TIME_SCALE_SEC = 40.0
CLEARANCE_SCALE_M = 0.5
DISTANCE_CENTRE_M, DISTANCE_SCALE_M = 0.7, 0.2
HIDDEN_DEFAULT = (64, 64)
OBSERVATION_VERSIONS = (1, 2)  # 1: Stage 1's path_outside_70; 2: Stage 1b's (delivery)
OBSERVATION_VERSION = 2
_GLOBAL = {name: i for i, name in enumerate(GLOBAL_FEATURES)}
_SLOT = {name: i for i, name in enumerate(SLOT_FEATURES)}

Weights = dict


def _check_grid(cfg: core.HandoverConfig) -> None:
    if len(cfg.candidate_bearings) != N_BEARINGS or len(cfg.candidate_distances) != N_DISTANCES:
        raise ValueError(f"the policy needs {N_BEARINGS} candidate_bearings x {N_DISTANCES} "
                         f"candidate_distances, got {len(cfg.candidate_bearings)} x "
                         f"{len(cfg.candidate_distances)}")


def slot_of(standoff: core.Standoff, cfg: core.HandoverConfig) -> int:
    """Return the slot of a standoff: bearing_index x 5 + distance_index (nearest values)."""
    b = min(range(N_BEARINGS), key=lambda i: abs(cfg.candidate_bearings[i] - standoff.bearing))
    d = min(range(N_DISTANCES),
            key=lambda i: abs(cfg.candidate_distances[i] - standoff.distance))
    return b * N_DISTANCES + d


def wait_mask(cfg: core.HandoverConfig, waited_sec: float, place_available: bool,
              rechoices: int, hand_extended: bool = False,
              offer_lock: str = OFFER_LOCK_OFF) -> np.ndarray:
    """
    Return the valid actions at the pre-standoff (no slot).

    With a lock other than "off", OFFER needs the measured hand or a wait that reached
    hand_wait_long_sec (WAIT masked, or the limit within LOCK_REACHED_TOLERANCE_SEC: one of
    WAIT and OFFER is always valid); "hand_and_place" also holds PLACE until the hand or
    hand_wait_sec (rule version 2's patience), reached likewise.
    """
    core.check_choice("offer_lock", offer_lock, OFFER_LOCKS)
    wait_open = waited_sec < cfg.hand_wait_long_sec
    mask = np.zeros(ACTION_DIM, dtype=bool)
    mask[WAIT_ACTION] = wait_open
    mask[OFFER_ACTION] = True
    mask[PLACE_ACTION] = bool(place_available)
    mask[RECHOOSE_ACTION] = rechoices < cfg.max_rechoices
    if offer_lock != OFFER_LOCK_OFF:
        reached = waited_sec + LOCK_REACHED_TOLERANCE_SEC
        mask[OFFER_ACTION] = (bool(hand_extended) or not wait_open
                              or reached >= cfg.hand_wait_long_sec)
        if offer_lock == OFFER_LOCK_HAND_AND_PLACE:
            mask[PLACE_ACTION] = bool(place_available) and (
                bool(hand_extended) or reached >= cfg.hand_wait_sec)
    return mask


def allowed_mask(allowed: frozenset) -> np.ndarray:
    """Return the waiting mask of a contract's valid answers (handover_commitment)."""
    mask = np.zeros(ACTION_DIM, dtype=bool)
    for action, answer in ANSWERS.items():
        mask[action] = answer in allowed
    return mask


class WaitClock:
    """When a decision is due at the pre-standoff: each WAIT_DECISION_SEC step, each hand edge."""

    def __init__(self, period: float = WAIT_DECISION_SEC) -> None:
        self._period = period
        self.reset()

    def reset(self) -> None:
        """Start a new wait (a new choice)."""
        self._step: Optional[int] = None
        self._hand: Optional[bool] = None

    def due(self, waited_sec: float, hand_extended: bool) -> bool:
        """Return whether to decide now; a due decision is recorded."""
        step = int(math.floor(waited_sec / self._period + 1e-9))
        due = self._step is None or step > self._step or hand_extended != self._hand
        if due:
            self._step, self._hand = max(step, self._step or 0), hand_extended
        return due


@dataclasses.dataclass
class _Choice:
    """What the observer keeps of its last choice (mutable, one per choice)."""

    person: core.PersonState
    need_place: bool
    block: np.ndarray  # (N_SLOTS, len(SLOT_FEATURES)), without `chosen`
    standoffs: list  # slot -> the Standoff to answer, or None
    side: float
    slot: Optional[int] = None


def _robot_features(person: core.PersonState, robot: core.Pose2D) -> tuple[float, float, float]:
    angle = core.bearing(person, robot[:2])
    distance = math.hypot(robot[0] - person.x, robot[1] - person.y)
    return math.sin(angle), math.cos(angle), distance / ROBOT_DISTANCE_SCALE_M


def _check_version(version) -> int:
    if isinstance(version, bool) or int(version) != version \
            or int(version) not in OBSERVATION_VERSIONS:
        raise ValueError(f"observation_version must be one of {OBSERVATION_VERSIONS}, "
                         f"got {version!r}")
    return int(version)


def _slot_row(person, option, fitted, robot, cfg, version: int) -> list[float]:
    legs = (option.pre_pose, option.pose)
    if version >= 2:
        outside_70 = sim.route_delivery_time(person, robot, legs, cfg)
    else:
        _, outside_70 = sim.route_view_times(person, robot, legs, cfg)
    reach = fitted.person_reach / cfg.offer_person_reach if fitted is not None else 0.0
    return [1.0, option.bearing / (math.pi / 2),
            (option.distance - DISTANCE_CENTRE_M) / DISTANCE_SCALE_M,
            float(fitted is not None), float(option.place_ok),
            option.clearance / CLEARANCE_SCALE_M, reach,
            math.dist(robot[:2], option.pre_pose[:2]) / PATH_LENGTH_SCALE_M,
            outside_70 / VIEW_TIME_SCALE_SEC,
            float(core.direct_free(robot, option.pre_pose, person, cfg)), 0.0]


class PolicyObserver:
    """Build the policy's observations and masks from what the decisions are told."""

    def __init__(self, cfg: core.HandoverConfig, away_pose: core.Pose2D = sim.NAV_AWAY_POSE,
                 observation_version: int = OBSERVATION_VERSION,
                 offer_lock: str = OFFER_LOCK_OFF):
        _check_grid(cfg)
        core.check_choice("offer_lock", offer_lock, OFFER_LOCKS)
        self.cfg = cfg
        self.observation_version = _check_version(observation_version)
        self.offer_lock = offer_lock
        self.robot: core.Pose2D = tuple(away_pose)
        self.choices = 0  # choices made so far: the re-choices at the next one
        self.clock = WaitClock()
        self._choice: Optional[_Choice] = None
        self._facing_at_choice = 0.0

    def choose(self, person: core.PersonState, options: tuple, need_place: bool,
               admit=None) -> tuple[np.ndarray, np.ndarray]:
        """
        Return the observation and the mask of a choice among `options`.

        `admit` (a contract's admission, Standoff -> bool) masks the slots it
        refuses; their features stay.
        """
        cfg = self.cfg
        block = np.zeros((N_SLOTS, len(SLOT_FEATURES)))
        standoffs = [None] * N_SLOTS
        mask = np.zeros(ACTION_DIM, dtype=bool)
        for option in options:
            slot = slot_of(option, cfg)
            fitted = rules_v2.fit_offer(person, option, cfg)
            block[slot] = _slot_row(person, option, fitted, self.robot, cfg,
                                    self.observation_version)
            answer = fitted
            if need_place:
                answer = option if option.offer_ok and option.place_ok else None
            if answer is not None and (admit is None or admit(answer)):
                mask[slot], standoffs[slot] = True, answer
        self._choice = _Choice(person, need_place, block, standoffs, rules_v2.hand_side(person))
        self._facing_at_choice = person.facing
        place_available = any(s.offer_ok and s.place_ok for s in options)
        values = self._global(person.facing, person.hand_extended, 0.0, self.choices,
                              place_available, is_choice=True,
                              occupied=person.occupied, person=person)
        return self._vector(values, block), mask

    def chose(self, slot: int) -> core.Standoff:
        """Record the choice of `slot`; return its standoff (the robot goes to its pre-pose)."""
        standoff = self._choice.standoffs[slot]
        if standoff is None:
            raise ValueError(f"slot {slot} is not a valid choice")
        self._choice.slot = slot
        self.robot = standoff.pre_pose
        self.choices += 1
        self.clock.reset()
        return standoff

    def due(self, waited_sec: float, hand_extended: bool) -> bool:
        """Return whether the WaitClock asks for a waiting decision now."""
        return self.clock.due(waited_sec, hand_extended)

    def wait(self, facing_now: float, rechoices: int, waited_sec: float, hand_extended: bool,
             place_available: bool,
             allowed: Optional[frozenset] = None) -> tuple[np.ndarray, np.ndarray]:
        """
        Return the observation and the mask at the pre-standoff of the last choice.

        `allowed` (a contract's valid answers) replaces the mask of wait_mask.
        """
        choice = self._choice
        person = dataclasses.replace(choice.person, facing=facing_now)
        values = self._global(facing_now, hand_extended, waited_sec, rechoices, place_available,
                              is_choice=False, occupied=choice.person.occupied, person=person)
        block = choice.block.copy()
        if choice.slot is not None:
            block[choice.slot, _SLOT["chosen"]] = 1.0
        if allowed is not None:
            return self._vector(values, block), allowed_mask(allowed)
        return (self._vector(values, block),
                wait_mask(self.cfg, waited_sec, place_available, rechoices, hand_extended,
                          self.offer_lock))

    def _global(self, facing, hand_extended, waited_sec, rechoices, place_available, *,
                is_choice, occupied, person) -> list[float]:
        cfg, choice = self.cfg, self._choice
        values = [0.0] * len(GLOBAL_FEATURES)
        robot_sin, robot_cos, robot_distance = _robot_features(person, self.robot)
        turned = 0.0 if is_choice else core.wrap_angle(facing - self._facing_at_choice) / math.pi
        for name, value in (
                ("is_choice", float(is_choice)), ("need_place", float(choice.need_place)),
                ("facing_sin", math.sin(facing)), ("facing_cos", math.cos(facing)),
                ("hand_side", choice.side), ("hand_extended", float(hand_extended)),
                ("occupied", float(occupied)),
                ("waited", waited_sec / cfg.hand_wait_long_sec),
                ("rechoices", rechoices / max(1, cfg.max_rechoices)),
                ("place_available", float(place_available)), ("facing_turned", turned),
                ("robot_bearing_sin", robot_sin), ("robot_bearing_cos", robot_cos),
                ("robot_distance", robot_distance)):
            values[_GLOBAL[name]] = value
        return values

    @staticmethod
    def _vector(values: list[float], block: np.ndarray) -> np.ndarray:
        vector = np.concatenate([np.asarray(values), block.reshape(-1)]).astype(np.float32)
        return np.clip(vector, -FEATURE_CLIP, FEATURE_CLIP)


# ---- the network --------------------------------------------------------------------------


def _hidden_count(weights: Weights) -> int:
    count = 0
    while f"hidden_w_{count}" in weights:
        count += 1
    return count


def forward(weights: Weights, obs: np.ndarray, mask: np.ndarray) -> int:
    """Return the argmax action of the MLP (tanh layers) over the valid actions."""
    if not np.any(mask):
        raise ValueError("no valid action")
    h = np.asarray(obs, dtype=np.float32)
    for i in range(_hidden_count(weights)):
        h = np.tanh(weights[f"hidden_w_{i}"] @ h + weights[f"hidden_b_{i}"])
    logits = weights["action_w"] @ h + weights["action_b"]
    return int(np.argmax(np.where(mask, logits, -np.inf)))


def random_weights(seed: int, hidden: tuple[int, ...] = HIDDEN_DEFAULT) -> Weights:
    """Return random weights of the policy's shape (tests, untrained baselines)."""
    rng = np.random.default_rng(seed)
    weights, fan_in = {}, OBS_DIM
    for i, width in enumerate(hidden):
        weights[f"hidden_w_{i}"] = (rng.normal(size=(width, fan_in)) / math.sqrt(fan_in)
                                    ).astype(np.float32)
        weights[f"hidden_b_{i}"] = np.zeros(width, dtype=np.float32)
        fan_in = width
    weights["action_w"] = (rng.normal(size=(ACTION_DIM, fan_in)) / math.sqrt(fan_in)
                           ).astype(np.float32)
    weights["action_b"] = np.zeros(ACTION_DIM, dtype=np.float32)
    return weights


def save_weights(path: Union[str, Path], weights: Weights, meta: dict,
                 cfg: Optional[core.HandoverConfig] = None,
                 observation_version: int = OBSERVATION_VERSION) -> None:
    """Write policy.npz: the layers, the dimensions, the slot grid, the version, `meta`."""
    cfg = cfg or core.default_config()
    # The layers only: a loaded file's other arrays (dimensions, version) are written anew.
    layers = {k: np.asarray(v, dtype=np.float32) for k, v in weights.items()
              if k.startswith(("hidden_w_", "hidden_b_")) or k in ("action_w", "action_b")}
    np.savez(path, **layers,
             observation_version=np.array(_check_version(observation_version)),
             obs_dim=np.array(OBS_DIM), action_dim=np.array(ACTION_DIM),
             bearings=np.array(cfg.candidate_bearings),
             distances=np.array(cfg.candidate_distances),
             wait_decision_sec=np.array(WAIT_DECISION_SEC), meta=np.array(json.dumps(meta)))


def load_weights(path: Union[str, Path]) -> Weights:
    """Return the arrays of a policy.npz; ValueError for a missing, bad or mismatched file."""
    if not str(path):
        raise ValueError("policy weights: the path is empty")
    path = Path(path).expanduser()
    if not path.is_file():
        raise ValueError(f"policy weights {path}: no such file")
    try:
        with np.load(path, allow_pickle=False) as data:
            weights = {key: data[key] for key in data.files}
    except (OSError, ValueError, zipfile.BadZipFile) as error:
        raise ValueError(f"policy weights {path}: not a policy.npz ({error})") from error
    for key, expected in (("obs_dim", OBS_DIM), ("action_dim", ACTION_DIM)):
        if key not in weights or int(weights[key]) != expected:
            raise ValueError(f"policy weights {path}: {key} must be {expected}, "
                             f"got {weights.get(key)}")
    if "observation_version" in weights:
        try:
            _check_version(int(weights["observation_version"]))
        except ValueError as error:
            raise ValueError(f"policy weights {path}: {error}") from error
    layers = _hidden_count(weights)
    if not layers or "action_w" not in weights or "action_b" not in weights:
        raise ValueError(f"policy weights {path}: missing layers")
    fan_in = OBS_DIM
    for i in range(layers):
        if weights[f"hidden_w_{i}"].shape[1] != fan_in:
            raise ValueError(f"policy weights {path}: layer {i} does not take {fan_in} inputs")
        fan_in = weights[f"hidden_w_{i}"].shape[0]
    if weights["action_w"].shape != (ACTION_DIM, fan_in):
        raise ValueError(f"policy weights {path}: the action layer is not {ACTION_DIM} x {fan_in}")
    return weights


def _check_slots(weights: Weights, cfg: core.HandoverConfig) -> None:
    for key, values in (("bearings", cfg.candidate_bearings),
                        ("distances", cfg.candidate_distances)):
        if key in weights and not np.allclose(weights[key], values):
            raise ValueError(f"policy weights: their {key} {list(weights[key])} are not the "
                             f"config's {list(values)}")


class PolicyDecisions(rules_v2.RuleDecisionsV2):
    """The learned standoff, re-choice and wait-or-go; version 2's speed scale and route."""

    def __init__(self, cfg: core.HandoverConfig, weights: Union[Weights, str, Path],
                 away_pose: core.Pose2D = sim.NAV_AWAY_POSE,
                 offer_lock: str = OFFER_LOCK_OFF) -> None:
        super().__init__(cfg)
        self.weights = weights if isinstance(weights, dict) else load_weights(weights)
        _check_slots(self.weights, cfg)
        # Stage 1's files have no observation_version: they observe as Stage 1 did.
        version = int(self.weights.get("observation_version", 1))
        self.observer = PolicyObserver(cfg, away_pose, version, offer_lock)
        self._facing_now, self._rechoices = 0.0, 0
        self._last = core.WAIT
        # Set by a contract's driver before it asks (None: no contract).
        self.admit = None  # Standoff -> whether the admission takes it
        self.allowed: Optional[frozenset] = None  # the valid answers at the pre-standoff

    def choose_standoff(self, person: core.PersonState, options: tuple[core.Standoff, ...],
                        need_place: bool) -> Optional[core.Standoff]:
        """Return the slot the network picks among the valid ones, or None without any."""
        obs, mask = self.observer.choose(person, options, need_place, self.admit)
        self._last = core.WAIT
        if not mask.any():
            return None
        return self.observer.chose(self._act(obs, mask))

    def should_rechoose(self, facing_at_choice: float, facing_now: float,
                        rechoices: int) -> bool:
        """Record the facing and the re-choices; the re-choice itself comes from wait_or_go."""
        self._facing_now, self._rechoices = facing_now, rechoices
        return False

    def wait_or_go(self, waited_sec: float, hand_extended: bool,
                   place_available: bool = False) -> str:
        """Decide when due (WAIT, OFFER, PLACE or RECHOOSE), else repeat the last answer."""
        due = self.observer.due(waited_sec, hand_extended)
        # Under a contract a repeated answer that is no longer valid is decided anew.
        if not due and (self.allowed is None or self._last in self.allowed):
            return self._last
        obs, mask = self.observer.wait(self._facing_now, self._rechoices, waited_sec,
                                       hand_extended, place_available, self.allowed)
        self._last = ANSWERS[self._act(obs, mask)]
        return self._last

    def _act(self, obs: np.ndarray, mask: np.ndarray) -> int:
        """Return the action for an observation (the network; a test double overrides it)."""
        return forward(self.weights, obs, mask)
