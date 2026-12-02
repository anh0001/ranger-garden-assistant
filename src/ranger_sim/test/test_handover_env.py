"""
Unit tests for scripts/handover_env.py: the environment, the training distribution, the reward.

Needs gymnasium (the training environment ~/.venvs/handover-train, Stage 1
Task 8): the whole file is skipped in the ROS Python. A skip marker, not a
module-level pytest.importorskip: the launch_testing plugin imports every
test module of the directory, and a Skipped raised at import would skip the
whole directory.
"""

import functools
import importlib.util
import math
from pathlib import Path

import numpy as np
import pytest
import yaml

try:
    import gymnasium
except ImportError:
    gymnasium = None

pytestmark = pytest.mark.skipif(gymnasium is None,
                                reason="needs gymnasium (the training environment)")
PKG = Path(__file__).resolve().parents[1]


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


envs = _load("handover_env", PKG / "scripts" / "handover_env.py")
policy, sim = envs.policy, envs.sim
core = sim.core
CFG = core.default_config()
P = policy


def _scripted(obs, mask):
    """Answer by a fixed rule on the observation (the same in the env and PolicyDecisions)."""
    features = dict(zip(P.FEATURES, obs))
    if features["is_choice"]:
        return int(np.flatnonzero(mask)[-1])
    if features["hand_extended"]:
        return P.OFFER_ACTION
    if mask[P.PLACE_ACTION] and features["waited"] >= 3.0 / CFG.hand_wait_long_sec:
        return P.PLACE_ACTION
    return P.WAIT_ACTION if mask[P.WAIT_ACTION] else P.OFFER_ACTION


class Scripted(P.PolicyDecisions):
    """PolicyDecisions answering with _scripted instead of a network."""

    def __init__(self, cfg):
        super().__init__(cfg, P.random_weights(0))

    def _act(self, obs, mask):
        return _scripted(obs, mask)


def _play(env, spec):
    obs, _ = env.reset(options={"spec": spec})
    total = 0.0
    while True:
        assert env.observation_space.contains(obs)
        obs, reward, terminated, truncated, info = env.step(_scripted(obs, env.action_masks()))
        total += reward
        if terminated:
            return info["row"], total
        assert not truncated


@functools.lru_cache(maxsize=1)
def _specs():
    """Four sampled episodes and one with a facing change, each with a decision to take."""
    env, rng = envs.HandoverEnv(), np.random.default_rng(5)

    def decided(spec):  # facing 70-80 deg and a right hand: no offer, no decision at all
        try:
            env.reset(options={"spec": spec})
        except ValueError:
            return False
        return True

    samples = (envs.sample_spec(rng) for _ in range(200))
    sampled = [s for _, s in zip(range(4), (s for s in samples if decided(s)))]
    changed = next(s for s in samples if s.settings.facing_change and decided(s))
    return tuple(sampled) + (changed,)


def test_an_episode_without_a_decision_is_skipped_when_sampled():
    no_offer = next(s for s in (envs.sample_spec(np.random.default_rng(5)),))
    env = envs.HandoverEnv(specs=[no_offer, _specs()[0]])

    obs, info = env.reset()

    assert env.spec == _specs()[0] and env.skipped == 1
    assert info == {"seed": env.spec.seed, "episode_id": env.spec.info.episode_id}
    with pytest.raises(ValueError, match="no decision"):
        env.reset(options={"spec": no_offer})


@pytest.fixture(scope="module")
def played():
    env = envs.HandoverEnv()
    return [(spec, *_play(env, spec)) for spec in _specs()]


def test_the_env_plays_the_episode_policy_decisions_play(played):
    for spec, row, _ in played:
        assert row == sim.run_episode(spec, Scripted, CFG), spec


def test_an_episodes_rewards_sum_to_its_rows_return(played):
    for _, row, total in played:
        assert total == pytest.approx(envs.episode_return(row), abs=1e-9)


def test_the_episode_return_of_a_row():
    # Changed by design in Stage 1b: the view term is delivery_outside_70_sec (Stage 1's
    # time_outside_70_sec, here 99 s, no longer counts).
    row = {"outcome": "handover", "delivery_outside_70_sec": "10.0",
           "time_outside_70_sec": "99.0", "waiting_sec": "2.0", "duration_sec": "100.0",
           "person_reach_m": "0.3"}

    expected = 1.0 - 0.02 * 10.0 - 0.02 * 2.0 - 0.002 * 100.0 - 0.33 * 0.3
    assert envs.episode_return(row) == pytest.approx(expected)
    assert envs.episode_return({**row, "outcome": "stopped"}) == pytest.approx(
        -2.0 - 0.02 * 10.0 - 0.02 * 2.0 - 0.002 * 100.0)


def test_an_invalid_action_is_refused():
    env = envs.HandoverEnv()
    env.reset(options={"spec": _specs()[0]})
    invalid = int(np.flatnonzero(~env.action_masks())[0])

    with pytest.raises(ValueError, match="not valid"):
        env.step(invalid)


def test_an_episode_is_truncated_at_max_steps():
    env = envs.HandoverEnv(max_steps=1)
    obs, _ = env.reset(options={"spec": _specs()[0]})

    _, _, terminated, truncated, _ = env.step(_scripted(obs, env.action_masks()))

    assert truncated and not terminated


def test_sampling_reseeds_reproducibly():
    first, second = envs.HandoverEnv(train_seed=3, env_index=1), envs.HandoverEnv(3, 1)

    a, _ = first.reset()
    b, _ = second.reset()

    assert np.array_equal(a, b)


# ---- the training distribution and the fixed sets ----------------------------------------


def test_the_yaml_sections_mirror_the_defaults():
    data = yaml.safe_load((PKG / "config" / "handover_sim.yaml").read_text())

    for section in ("distribution", "reward", "seeds"):
        assert data[section] == envs.ENV_DEFAULTS[section], section


def test_sample_spec_stays_inside_the_ranges():
    rng, r = np.random.default_rng(11), envs.SamplerRanges()

    for _ in range(300):
        spec = envs.sample_spec(rng)
        s = spec.settings
        assert r.facing_min_rad <= s.facing_yaw <= r.facing_max_rad
        assert r.facing_min_rad - 1e-9 <= s.facing_yaw + s.facing_change <= r.facing_max_rad + 1e-9
        low, high = s.reaction_delay
        assert 0.5 <= low <= 2.0 and 0.5 <= high - low <= 2.0
        assert s.extend_from_occupied and spec.occupied_error_prob == 0.05
        assert max(map(abs, spec.scene_shift)) <= 0.05
        faults = list(spec.info.faults)
        assert 0.0 <= faults.pop(envs.NOISE_FAULT) <= 0.01 and not any(faults)


def test_sample_spec_is_reproducible_per_seed():
    assert envs.sample_spec(np.random.default_rng(4)) == envs.sample_spec(
        np.random.default_rng(4))


def test_set_b_is_drawn_once_with_its_person_seeds():
    first, again = envs.test_set_b(), envs.test_set_b()

    assert len(first) == 1000 and first[:5] == again[:5]
    assert [s.seed for s in first[:3]] == [3000000, 3000001, 3000002]
    assert {s.info.test_set for s in first} == {"B"}
    assert len(envs.validation_set()) == 200


@pytest.mark.parametrize("dx", [-0.05, 0.0, 0.05])
@pytest.mark.parametrize("dy", [-0.05, 0.0, 0.05])
def test_rigid_shifts_keep_the_facing_0_choice(dx, dy):
    shifted = sim.shifted_config(CFG, dx, dy)
    person = core.PersonState(0.504 + dx, -0.858 + dy, 0.0, (0.0, 0.0, 0.0), False, False, 0.0)

    chosen = core.RuleDecisions(shifted).choose_standoff(
        person, core.candidates(person, shifted), False)

    assert (round(math.degrees(chosen.bearing)), chosen.distance) == (-60, 0.7)


def test_the_view_cost_is_the_delivery_measure():
    assert envs.VIEW_COST_COLUMN == "delivery_outside_70_sec"


def test_the_env_observes_with_the_current_observation_version():
    env = envs.HandoverEnv()
    env.reset(options={"spec": _specs()[0]})

    assert env._observer.observation_version == policy.OBSERVATION_VERSION == 2


# ---- Stage 3: the offer lock in the training environment --------------------------------------

LOCK = P.OFFER_LOCK_HAND_AND_PLACE


def _eager(obs, mask):
    """Offer as early as the mask allows (what the lock is there to hold back)."""
    if dict(zip(P.FEATURES, obs))["is_choice"]:
        return int(np.flatnonzero(mask)[-1])
    return P.OFFER_ACTION if mask[P.OFFER_ACTION] else P.WAIT_ACTION


class EagerLocked(P.PolicyDecisions):
    """PolicyDecisions with the lock, answering with _eager instead of a network."""

    def __init__(self, cfg):
        super().__init__(cfg, P.random_weights(0), offer_lock=LOCK)

    def _act(self, obs, mask):
        return _eager(obs, mask)


def _early_waits(env, spec):
    """Play `spec` eagerly; return the row and the masks of the waits without a hand before 12 s."""
    obs, _ = env.reset(options={"spec": spec})
    masks = []
    while True:
        mask = env.action_masks()
        features = dict(zip(P.FEATURES, obs))
        # Clear of the 12.0 s limit, which the lock reaches within its 1e-9 s tolerance.
        if not (features["is_choice"] or features["hand_extended"]) and features["waited"] < 0.99:
            masks.append(mask)
        obs, _, terminated, _, info = env.step(_eager(obs, mask))
        if terminated:
            return info["row"], masks


def test_the_env_is_unlocked_by_default():
    masks = [m for spec in _specs() for m in _early_waits(envs.HandoverEnv(), spec)[1]]

    assert masks and all(m[P.OFFER_ACTION] for m in masks)


def test_a_locked_env_holds_the_offer_until_the_hand_is_out():
    env = envs.HandoverEnv(offer_lock=LOCK)

    masks = [m for spec in _specs() for m in _early_waits(env, spec)[1]]

    assert masks and not any(m[P.OFFER_ACTION] for m in masks)


def test_a_locked_env_plays_the_episode_locked_policy_decisions_play():
    env = envs.HandoverEnv(offer_lock=LOCK)

    for spec in _specs():
        assert _early_waits(env, spec)[0] == sim.run_episode(spec, EagerLocked, CFG), spec


def test_an_unknown_lock_is_refused():
    with pytest.raises(ValueError, match="offer_lock"):
        envs.HandoverEnv(offer_lock="always")
