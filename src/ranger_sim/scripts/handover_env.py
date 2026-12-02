"""
The Gymnasium environment of the handover policy, its training distribution and its reward.

Stage 1 (docs/sim_handover_policy.md). HandoverEnv plays
handover_episode.KinematicEpisode and pauses at the decision points the
learned policy takes (handover_policy.py): every choice of a standoff with a
valid slot, and the pre-standoff decisions WaitClock makes due; between
those it answers WAIT, as PolicyDecisions repeats its last answer. The
observations and masks are PolicyObserver's, so PolicyDecisions plays the
same episode in the simulator and in Gazebo.

  sample_spec()   one episode of the training distribution (config/handover_sim.yaml
                  `distribution`): any generator with uniform() and random()
                  (numpy's for training, random.Random for the fixed sets)
  test_set_b(), validation_set()  the fixed sets, drawn once from their seeds
  RewardWeights, episode_return()  the reward, from the locked measures
  HandoverEnv     Discrete(39) actions, Box(-2, 2, (399,)) observations,
                  action_masks() for MaskablePPO (also in a SubprocVecEnv)

Reward (starting weights; results are reported in the locked metrics, never
in reward): per step, the cost accrued since the last decision (time outside
+-70 deg as VIEW_COST_COLUMN, Stage 1b's delivery_outside_70_sec; waiting;
duration: the recorder's columns), then the terminal term
(+1 delivered, -1 not delivered, -2 stopped; the person's reach at a
handover). The return of an episode is episode_return() of its row.

gymnasium is imported if present: sample_spec, the sets and the reward work
in the ROS Python without it (run_handover_sim_batch.py uses them).
Simulation only.
"""

import dataclasses
import importlib.util
import math
from pathlib import Path
import random
from typing import Optional

import numpy as np

try:  # the training environment; the ROS Python has no gymnasium
    import gymnasium
    from gymnasium import spaces
except ImportError:  # pragma: no cover - exercised in the system Python
    gymnasium = None


def _load_sibling(name: str):
    # resolve(): with --symlink-install this file is a link into the source tree.
    path = Path(__file__).resolve().with_name(f"{name}.py")
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


policy = _load_sibling("handover_policy")
sim = policy.sim
core, rules_v2 = sim.core, sim.rules_v2
person_model, metrics_model = sim.person_model, sim.metrics_model

# config/handover_sim.yaml `distribution`, `reward`, `seeds` (test_handover_env checks them).
ENV_DEFAULTS: dict = {
    "distribution": {
        "facing_min_rad": 0.0, "facing_max_rad": 1.5708, "occupied_prob": 0.5,
        "extend_prob_idle": 0.9, "extend_prob_occupied": 0.1, "occupied_error_prob": 0.05,
        "delay_start_min_sec": 0.5, "delay_start_max_sec": 2.0, "delay_span_min_sec": 0.5,
        "delay_span_max_sec": 2.0, "facing_change_prob": 0.15, "facing_change_min_rad": 0.4,
        "facing_change_max_rad": 1.0, "facing_change_delay_min_sec": 0.5,
        "facing_change_delay_max_sec": 3.0, "scene_shift_m": 0.05, "noise_std_max_m": 0.01,
    },
    "reward": {
        "delivered": 1.0, "failed": -1.0, "stopped": -2.0, "outside_70_per_sec": -0.02,
        "waiting_per_sec": -0.02, "duration_per_sec": -0.002, "person_reach_per_m": -0.33,
        "gamma": 0.999,
    },
    "seeds": {
        "test_set_b": 20261127, "test_set_b_episodes": 1000, "test_set_b_person_seed": 3000000,
        "validation": 20261128, "validation_episodes": 200, "validation_person_seed": 4000000,
        "max_steps": 150,
    },
}
SEEDS = ENV_DEFAULTS["seeds"]
NOISE_FAULT = person_model.FAULT_FIELDS.index("noise_std")
PERSON_SEED_SPAN = 2 ** 31 - 1
TRAIN_SET, TEST_SET_B, VALIDATION_SET = "train", "B", "validation"
# The recorder's column the view term costs: Stage 1's time_outside_70_sec until 2026-11-28,
# the delivery measure since (it counts the wait and the offer, at any distance from 2 m).
VIEW_COST_COLUMN = "delivery_outside_70_sec"


@dataclasses.dataclass(frozen=True)
class SamplerRanges:
    """The training distribution (config/handover_sim.yaml `distribution`)."""

    facing_min_rad: float = ENV_DEFAULTS["distribution"]["facing_min_rad"]
    facing_max_rad: float = ENV_DEFAULTS["distribution"]["facing_max_rad"]
    occupied_prob: float = ENV_DEFAULTS["distribution"]["occupied_prob"]
    extend_prob_idle: float = ENV_DEFAULTS["distribution"]["extend_prob_idle"]
    extend_prob_occupied: float = ENV_DEFAULTS["distribution"]["extend_prob_occupied"]
    occupied_error_prob: float = ENV_DEFAULTS["distribution"]["occupied_error_prob"]
    delay_start_min_sec: float = ENV_DEFAULTS["distribution"]["delay_start_min_sec"]
    delay_start_max_sec: float = ENV_DEFAULTS["distribution"]["delay_start_max_sec"]
    delay_span_min_sec: float = ENV_DEFAULTS["distribution"]["delay_span_min_sec"]
    delay_span_max_sec: float = ENV_DEFAULTS["distribution"]["delay_span_max_sec"]
    facing_change_prob: float = ENV_DEFAULTS["distribution"]["facing_change_prob"]
    facing_change_min_rad: float = ENV_DEFAULTS["distribution"]["facing_change_min_rad"]
    facing_change_max_rad: float = ENV_DEFAULTS["distribution"]["facing_change_max_rad"]
    facing_change_delay_min_sec: float = ENV_DEFAULTS["distribution"][
        "facing_change_delay_min_sec"]
    facing_change_delay_max_sec: float = ENV_DEFAULTS["distribution"][
        "facing_change_delay_max_sec"]
    scene_shift_m: float = ENV_DEFAULTS["distribution"]["scene_shift_m"]
    noise_std_max_m: float = ENV_DEFAULTS["distribution"]["noise_std_max_m"]


@dataclasses.dataclass(frozen=True)
class RewardWeights:
    """The reward's weights (config/handover_sim.yaml `reward`): starting values."""

    delivered: float = ENV_DEFAULTS["reward"]["delivered"]
    failed: float = ENV_DEFAULTS["reward"]["failed"]
    stopped: float = ENV_DEFAULTS["reward"]["stopped"]
    outside_70_per_sec: float = ENV_DEFAULTS["reward"]["outside_70_per_sec"]
    waiting_per_sec: float = ENV_DEFAULTS["reward"]["waiting_per_sec"]
    duration_per_sec: float = ENV_DEFAULTS["reward"]["duration_per_sec"]
    person_reach_per_m: float = ENV_DEFAULTS["reward"]["person_reach_per_m"]
    gamma: float = ENV_DEFAULTS["reward"]["gamma"]


# ---- the training distribution and the fixed sets ------------------------------------------


def _facing_change(rng, facing: float, size: float, ranges: SamplerRanges) -> float:
    """`size` with the sign that keeps the final facing in range, else the larger room."""
    up, down = ranges.facing_max_rad - facing, facing - ranges.facing_min_rad
    if size <= up:
        return size
    if size <= down:
        return -size
    return up if up >= down else -down


def sample_spec(rng, ranges: SamplerRanges = SamplerRanges(), person_seed: Optional[int] = None,
                episode_id: int = 0, test_set: str = TRAIN_SET) -> "sim.EpisodeSpec":
    """
    Draw one episode of the training distribution from `rng` (uniform() and random()).

    The draws come in a fixed order, so a generator and a seed give the same
    spec; person_seed None draws the person's seed too.
    """
    r = ranges
    facing = float(rng.uniform(r.facing_min_rad, r.facing_max_rad))
    side = "left" if rng.random() < 0.5 else "right"
    occupied = bool(rng.random() < r.occupied_prob)
    start = float(rng.uniform(r.delay_start_min_sec, r.delay_start_max_sec))
    delay = (start, start + float(rng.uniform(r.delay_span_min_sec, r.delay_span_max_sec)))
    changes = rng.random() < r.facing_change_prob
    size = float(rng.uniform(r.facing_change_min_rad, r.facing_change_max_rad))
    change_delay = float(rng.uniform(r.facing_change_delay_min_sec,
                                     r.facing_change_delay_max_sec))
    change = _facing_change(rng, facing, size, r) if changes else 0.0
    shift = (float(rng.uniform(-r.scene_shift_m, r.scene_shift_m)),
             float(rng.uniform(-r.scene_shift_m, r.scene_shift_m)))
    noise = float(rng.uniform(0.0, r.noise_std_max_m))
    drawn_seed = int(rng.random() * PERSON_SEED_SPAN)
    seed = drawn_seed if person_seed is None else int(person_seed)
    faults = [0.0] * len(person_model.FAULT_FIELDS)
    faults[NOISE_FAULT] = noise
    settings = sim.script_settings(
        facing, side, True, delay, change, facing_change_delay=change_delay, occupied=occupied,
        extend_from_occupied=True, extend_prob_idle=r.extend_prob_idle,
        extend_prob_occupied=r.extend_prob_occupied)
    info = metrics_model.EpisodeInfo(
        episode_id=episode_id, seed=seed, facing_deg=math.degrees(facing), hand_side=side,
        reaction_delay=delay, facing_change_deg=math.degrees(change), faults=tuple(faults),
        rule_version=2, scan_check="off", backend="kinematic", test_set=test_set)
    return sim.EpisodeSpec(settings=settings, seed=seed,
                           faults=person_model.parse_faults(faults),
                           occupied_error_prob=r.occupied_error_prob, scene_shift=shift,
                           info=info)


def _fixed_set(seed: int, count: int, person_seed: int, name: str,
               ranges: SamplerRanges) -> list:
    rng = random.Random(seed)
    return [sample_spec(rng, ranges, person_seed + j, episode_id=j, test_set=name)
            for j in range(count)]


def test_set_b(ranges: SamplerRanges = SamplerRanges()) -> list:
    """Return test set B: 1000 episodes of the distribution, drawn once (persons 3000000 + j)."""
    return _fixed_set(SEEDS["test_set_b"], SEEDS["test_set_b_episodes"],
                      SEEDS["test_set_b_person_seed"], TEST_SET_B, ranges)


def validation_set(ranges: SamplerRanges = SamplerRanges()) -> list:
    """Return the validation set: 200 episodes of the distribution (persons 4000000 + j)."""
    return _fixed_set(SEEDS["validation"], SEEDS["validation_episodes"],
                      SEEDS["validation_person_seed"], VALIDATION_SET, ranges)


# ---- the reward -------------------------------------------------------------------------------


def _number(value) -> float:
    return 0.0 if value in (None, "") else float(value)


def accrued_cost(outside_70_sec: float, waiting_sec: float, duration_sec: float,
                 weights: RewardWeights) -> float:
    """Return the (negative) running part of the reward for the given totals."""
    return (weights.outside_70_per_sec * outside_70_sec + weights.waiting_per_sec * waiting_sec
            + weights.duration_per_sec * duration_sec)


def terminal_reward(row: dict, weights: RewardWeights) -> float:
    """Return the outcome's term and, at a handover, the person's reach."""
    outcome = row["outcome"]
    if outcome in metrics_model.SUCCESSES:
        term = weights.delivered
    elif outcome == "stopped":
        term = weights.stopped
    else:
        term = weights.failed
    if outcome == "handover":
        term += weights.person_reach_per_m * _number(row.get("person_reach_m"))
    return term


def episode_return(row: dict, weights: RewardWeights = RewardWeights()) -> float:
    """Return the undiscounted reward of an episode from its row."""
    return terminal_reward(row, weights) + accrued_cost(
        _number(row[VIEW_COST_COLUMN]), _number(row["waiting_sec"]),
        _number(row["duration_sec"]), weights)


# ---- the environment ----------------------------------------------------------------------------


_EnvBase = gymnasium.Env if gymnasium is not None else object


class HandoverEnv(_EnvBase):
    """KinematicEpisode paused at the learned policy's decisions (see the module docstring)."""

    metadata = {"render_modes": []}

    def __init__(self, train_seed: int = 0, env_index: int = 0, specs: Optional[list] = None,
                 cfg: Optional[core.HandoverConfig] = None,
                 timing: Optional["sim.SimTiming"] = None,
                 ranges: SamplerRanges = SamplerRanges(),
                 reward: RewardWeights = RewardWeights(),
                 max_steps: int = SEEDS["max_steps"],
                 offer_lock: str = policy.OFFER_LOCK_OFF) -> None:
        if gymnasium is None:
            raise ImportError("HandoverEnv needs gymnasium (the training environment)")
        core.check_choice("offer_lock", offer_lock, policy.OFFER_LOCKS)
        super().__init__()
        self.offer_lock = offer_lock  # Stage 3: the waiting mask the policy is trained under
        self.observation_space = spaces.Box(-policy.FEATURE_CLIP, policy.FEATURE_CLIP,
                                            (policy.OBS_DIM,), np.float32)
        self.action_space = spaces.Discrete(policy.ACTION_DIM)
        self.cfg = cfg or core.default_config()
        self.timing = timing or sim.SimTiming()
        self.ranges, self.reward_weights, self.max_steps = ranges, reward, max_steps
        self._env_index = env_index
        self._rng = np.random.default_rng([train_seed, env_index])
        self._specs, self._next = (list(specs) if specs is not None else None), 0
        self.skipped = 0  # sampled episodes that needed no decision
        self.row: Optional[dict] = None
        self.spec = None  # the episode being played
        self._episode = self._steps = self._observer = self._pending = None
        self._decisions, self._accrued = 0, 0.0

    # ---- gymnasium ------------------------------------------------------------------------
    def reset(self, *, seed: Optional[int] = None, options: Optional[dict] = None):
        """
        Start an episode (options {"spec": EpisodeSpec} plays that one); its first decision.

        The info holds plain values only (a SubprocVecEnv pipes it): the spec is self.spec.
        """
        super().reset(seed=seed)
        if seed is not None:
            self._rng = np.random.default_rng([seed, self._env_index])
        given = (options or {}).get("spec")
        while True:
            spec = given if given is not None else self._next_spec()
            self._start(spec)
            if self._advance(None):
                self.spec = spec
                return self._pending[1], {"seed": spec.seed, "episode_id": spec.info.episode_id}
            if given is not None:
                raise ValueError("this episode needs no decision of the policy")
            self.skipped += 1

    def step(self, action: int):
        """Answer the pending decision; run to the next one or to the end of the episode."""
        point, _, mask = self._pending
        action = int(action)
        if not 0 <= action < policy.ACTION_DIM or not mask[action]:
            raise ValueError(f"action {action} is not valid at this decision")
        answer = (self._observer.chose(action) if point.kind == sim.CHOOSE
                  else policy.ANSWERS[action])
        self._decisions += 1
        ongoing = self._advance(answer)
        reward = self._reward(ongoing)
        truncated = ongoing and self._decisions >= self.max_steps
        obs = self._pending[1] if ongoing else np.zeros(policy.OBS_DIM, np.float32)
        info = {} if ongoing else {"row": self.row}
        return obs, reward, not ongoing, truncated, info

    def action_masks(self) -> np.ndarray:
        """Return the valid actions of the pending decision (MaskablePPO)."""
        return self._pending[2].copy()

    # ---- the episode ------------------------------------------------------------------------
    def _next_spec(self):
        if self._specs is None:
            return sample_spec(self._rng, self.ranges)
        spec = self._specs[self._next % len(self._specs)]
        self._next += 1
        return spec

    def _start(self, spec) -> None:
        self._episode = sim.KinematicEpisode(spec, self.cfg, rules_v2.RuleDecisionsV2,
                                             self.timing)
        self._steps = self._episode.steps()
        self._observer = policy.PolicyObserver(self._episode.cfg, sim.NAV_AWAY_POSE,
                                               offer_lock=self.offer_lock)
        self._pending, self.row, self._decisions, self._accrued = None, None, 0, 0.0

    def _advance(self, answer) -> bool:
        """Run to the next decision of the policy (True) or to the end (False)."""
        try:
            point = next(self._steps) if self._pending is None and answer is None \
                else self._steps.send(answer)
            while True:
                if point.kind == sim.CHOOSE:
                    obs, mask = self._observer.choose(point.person, point.options,
                                                      point.need_place)
                    if mask.any():
                        self._pending = (point, obs, mask)
                        return True
                    point = self._steps.send(None)  # no valid slot: no_standoff
                    continue
                if self._observer.due(point.waited_sec, point.hand_extended):
                    obs, mask = self._observer.wait(point.person.facing, point.rechoices,
                                                    point.waited_sec, point.hand_extended,
                                                    point.place_available)
                    self._pending = (point, obs, mask)
                    return True
                point = self._steps.send(core.WAIT)  # not due: the last answer, WAIT
        except StopIteration as done:
            self.row = done.value
            return False

    def _reward(self, ongoing: bool) -> float:
        if ongoing:
            metrics = self._episode.metrics
            values = metrics.values
            duration = 0.0 if metrics.opened is None else self._episode.now - metrics.opened
            accrued = accrued_cost(values[VIEW_COST_COLUMN], values["waiting_sec"],
                                   duration, self.reward_weights)
            reward, self._accrued = accrued - self._accrued, accrued
            return reward
        row, weights = self.row, self.reward_weights
        final = accrued_cost(_number(row[VIEW_COST_COLUMN]), _number(row["waiting_sec"]),
                             _number(row["duration_sec"]), weights)
        return final - self._accrued + terminal_reward(row, weights)
