"""
Unit tests for scripts/handover_policy.py (system Python: NumPy only, no training libraries).

Features, masks, the NumPy forward pass, the decision clock and PolicyDecisions.
"""

import importlib.util
import math
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

PKG = Path(__file__).resolve().parents[1]


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


policy = _load("handover_policy", PKG / "scripts" / "handover_policy.py")
core, rules_v2 = policy.core, policy.rules_v2
CFG = core.default_config()
PERSON_XY = (0.504, -0.858)
HAND_REST = (0.25, 0.18, 0.63)


def _person(facing_deg, side="left", extended=False, occupied=False):
    f = math.radians(facing_deg)
    lateral = HAND_REST[1] if side == "left" else -HAND_REST[1]
    hand = (PERSON_XY[0] + HAND_REST[0] * math.cos(f) - lateral * math.sin(f),
            PERSON_XY[1] + HAND_REST[0] * math.sin(f) + lateral * math.cos(f), HAND_REST[2])
    return core.PersonState(*PERSON_XY, f, hand, extended, False, 0.0, occupied)


def _bias_weights(preferred):
    """Weights whose logits are their action biases: `preferred` wins where valid."""
    weights = policy.random_weights(0)
    weights["action_w"] = np.zeros_like(weights["action_w"])
    weights["action_b"] = np.zeros_like(weights["action_b"])
    weights["action_b"][preferred] = 10.0
    return weights


# ---- the observation -------------------------------------------------------------------


def test_the_features_name_every_index():
    assert len(policy.FEATURES) == policy.OBS_DIM == 399
    assert len(set(policy.FEATURES)) == 399
    assert policy.ACTION_DIM == 39


@pytest.mark.parametrize("facing", [0, 30, 60, 90])
def test_observations_are_finite_and_inside_the_box(facing):
    observer = policy.PolicyObserver(CFG)
    person = _person(facing, occupied=True)

    obs, mask = observer.choose(person, core.candidates(person, CFG), False)
    slot = int(np.flatnonzero(mask)[0])
    observer.chose(slot)
    wait, _ = observer.wait(person.facing + 0.3, 1, 2.5, True, True)

    for vector in (obs, wait):
        assert vector.shape == (399,) and vector.dtype == np.float32
        assert np.all(np.isfinite(vector)) and np.all(np.abs(vector) <= 2.0)
    features = dict(zip(policy.FEATURES, obs))
    assert features["is_choice"] == 1.0 and features["occupied"] == 1.0
    waiting = dict(zip(policy.FEATURES, wait))
    assert waiting["is_choice"] == 0.0 and waiting[f"slot{slot}_chosen"] == 1.0
    assert waiting["facing_turned"] == pytest.approx(0.3 / math.pi, abs=1e-6)


def test_a_mask_never_allows_a_slot_that_is_not_free():
    person = _person(0)
    options = core.candidates(person, CFG)

    _, mask = policy.PolicyObserver(CFG).choose(person, options, False)

    free = {policy.slot_of(o, CFG) for o in options}
    assert set(np.flatnonzero(mask)) <= free
    assert not mask[policy.N_SLOTS:].any()  # no waiting answer at a choice


def test_the_table_mask_keeps_only_standoffs_that_reach_both():
    person = _person(0)
    options = core.candidates(person, CFG)

    _, mask = policy.PolicyObserver(CFG).choose(person, options, True)

    allowed = {policy.slot_of(o, CFG) for o in options if o.offer_ok and o.place_ok}
    assert set(np.flatnonzero(mask)) == allowed and allowed


def test_the_waiting_mask():
    long_wait, most = CFG.hand_wait_long_sec, CFG.max_rechoices

    mask = policy.wait_mask(CFG, 1.0, place_available=False, rechoices=0)
    assert list(mask[policy.N_SLOTS:]) == [True, True, False, True]  # no PLACE without a table
    mask = policy.wait_mask(CFG, long_wait, place_available=True, rechoices=most)
    assert list(mask[policy.N_SLOTS:]) == [False, True, True, False]  # no WAIT, no RECHOOSE
    assert not mask[:policy.N_SLOTS].any()


# ---- the forward pass and the weights ----------------------------------------------------------


def test_the_forward_pass_picks_the_best_valid_action():
    weights = _bias_weights(policy.PLACE_ACTION)
    mask = np.zeros(policy.ACTION_DIM, dtype=bool)
    mask[[policy.WAIT_ACTION, policy.OFFER_ACTION]] = True
    weights["action_b"][policy.OFFER_ACTION] = 5.0

    action = policy.forward(weights, np.zeros(399, np.float32), mask)

    assert action == policy.OFFER_ACTION


def test_weights_round_trip_and_a_wrong_file_is_refused(tmp_path):
    path = tmp_path / "policy.npz"
    weights = policy.random_weights(3)
    policy.save_weights(path, weights, {"commit": "abc"})

    loaded = policy.load_weights(path)

    for key, value in weights.items():
        assert np.array_equal(loaded[key], value)
    np.savez(tmp_path / "bad.npz", **{**weights, "obs_dim": np.array(398)})
    with pytest.raises(ValueError, match="obs_dim"):
        policy.load_weights(tmp_path / "bad.npz")
    with pytest.raises(ValueError, match="policy weights"):
        policy.load_weights(tmp_path / "missing.npz")
    with pytest.raises(ValueError, match="policy weights"):
        policy.load_weights("")


# ---- the decision clock ------------------------------------------------------------------------


@pytest.mark.parametrize("poll, expected", [(0.05, [0.0, 0.5, 1.0]), (0.2, [0.0, 0.6, 1.0])])
def test_wait_decisions_come_every_half_second_whatever_the_poll(poll, expected):
    clock = policy.WaitClock()
    times = [round(i * poll, 6) for i in range(int(1.2 / poll) + 1)]

    due = [t for t in times if clock.due(t, False)]

    assert due == expected


def test_a_hand_edge_is_a_decision_at_once():
    clock = policy.WaitClock()
    clock.due(0.0, False)

    assert not clock.due(0.1, False)
    assert clock.due(0.15, True)
    assert not clock.due(0.2, True)


# ---- PolicyDecisions ----------------------------------------------------------------------


def test_policy_decisions_choose_the_preferred_slot_with_version_2s_offer():
    person = _person(0, "left")
    v2 = rules_v2.RuleDecisionsV2(CFG).choose_standoff(person, core.candidates(person, CFG),
                                                       False)
    slot = policy.slot_of(v2, CFG)

    chosen = policy.PolicyDecisions(CFG, _bias_weights(slot)).choose_standoff(
        person, core.candidates(person, CFG), False)

    assert policy.slot_of(chosen, CFG) == slot
    assert chosen.offer_shift == v2.offer_shift and chosen.pose == v2.pose


def test_policy_decisions_without_a_valid_slot_choose_none():
    decisions = policy.PolicyDecisions(CFG, policy.random_weights(0))

    assert decisions.choose_standoff(_person(0), (), False) is None


def test_policy_decisions_wait_until_due_and_can_rechoose():
    decisions = policy.PolicyDecisions(CFG, _bias_weights(policy.RECHOOSE_ACTION))
    person = _person(0)
    decisions.choose_standoff(person, core.candidates(person, CFG), False)

    assert decisions.should_rechoose(person.facing, person.facing, 0) is False
    assert decisions.wait_or_go(0.0, False, True) == policy.RECHOOSE
    decisions.should_rechoose(person.facing, person.facing, CFG.max_rechoices)
    assert decisions.wait_or_go(0.05, False, True) == policy.RECHOOSE  # not due: repeated
    assert decisions.wait_or_go(0.5, False, True) != policy.RECHOOSE  # masked now


def test_policy_decisions_keep_the_rules_speed_and_route():
    decisions = policy.PolicyDecisions(CFG, policy.random_weights(0))

    assert decisions.request_scale(0.3) == rules_v2.RuleDecisionsV2(CFG).request_scale(0.3)
    assert isinstance(decisions, rules_v2.RuleDecisionsV2)


def test_the_policy_imports_with_numpy_alone():
    code = ("import sys, importlib.util as u; "
            f"s = u.spec_from_file_location('m', r'{PKG / 'scripts' / 'handover_policy.py'}'); "
            "m = u.module_from_spec(s); s.loader.exec_module(m); "
            "bad = {'rclpy', 'torch', 'gymnasium', 'stable_baselines3'} & set(sys.modules); "
            "assert not bad, bad")
    subprocess.run([sys.executable, "-c", code], check=True)


# ---- Stage 1b: the observation version -----------------------------------------------------


def _set_b_choices(count=20):
    """Return the measured person and the options of the first choice of set B episodes."""
    envs = _load("handover_env", PKG / "scripts" / "handover_env.py")
    sim = policy.sim
    choices = []
    for spec in envs.test_set_b()[:count]:
        episode = sim.KinematicEpisode(spec, CFG, rules_v2.RuleDecisionsV2)
        point = next(episode.steps())
        choices.append((episode.cfg, point.person, point.options))
    return choices


def test_a_file_without_an_observation_version_observes_like_stage_1():
    weights = policy.random_weights(0)  # Stage 1's files have no observation_version
    sim = policy.sim

    decisions = policy.PolicyDecisions(CFG, weights)

    assert decisions.observer.observation_version == 1
    column = policy.SLOT_FEATURES.index("path_outside_70")
    for cfg, person, options in _set_b_choices():
        obs, _ = policy.PolicyObserver(cfg, observation_version=1).choose(person, options, False)
        block = obs[len(policy.GLOBAL_FEATURES):].reshape(policy.N_SLOTS, -1)
        for option in options:
            _, outside_70 = sim.route_view_times(person, sim.NAV_AWAY_POSE,
                                                 (option.pre_pose, option.pose), cfg)
            expected = min(outside_70 / policy.VIEW_TIME_SCALE_SEC, policy.FEATURE_CLIP)
            got = block[policy.slot_of(option, cfg), column]
            assert got == pytest.approx(expected, abs=1e-6)


def test_version_2_differs_only_in_the_path_outside_70_feature():
    column = policy.SLOT_FEATURES.index("path_outside_70")
    sim, changed = policy.sim, 0
    for cfg, person, options in _set_b_choices():
        old, _ = policy.PolicyObserver(cfg, observation_version=1).choose(person, options, False)
        new, _ = policy.PolicyObserver(cfg, observation_version=2).choose(person, options, False)
        n = len(policy.GLOBAL_FEATURES)
        old_block = old[n:].reshape(policy.N_SLOTS, -1)
        new_block = new[n:].reshape(policy.N_SLOTS, -1)

        assert np.array_equal(old[:n], new[:n])
        others = [i for i in range(len(policy.SLOT_FEATURES)) if i != column]
        assert np.array_equal(old_block[:, others], new_block[:, others])
        for option in options:
            delivery = sim.route_delivery_time(person, sim.NAV_AWAY_POSE,
                                               (option.pre_pose, option.pose), cfg)
            assert new_block[policy.slot_of(option, cfg), column] == pytest.approx(
                min(delivery / policy.VIEW_TIME_SCALE_SEC, policy.FEATURE_CLIP), abs=1e-6)
        changed += int(not np.array_equal(old_block, new_block))
    assert changed > 0


def test_the_observation_version_round_trips_and_a_bad_one_is_refused(tmp_path):
    path = tmp_path / "policy.npz"
    policy.save_weights(path, policy.random_weights(3), {}, observation_version=2)

    loaded = policy.load_weights(path)

    assert int(loaded["observation_version"]) == 2 == policy.OBSERVATION_VERSION
    assert policy.PolicyDecisions(CFG, loaded).observer.observation_version == 2
    policy.save_weights(tmp_path / "v1.npz", policy.random_weights(3), {}, observation_version=1)
    assert policy.PolicyDecisions(CFG, tmp_path / "v1.npz").observer.observation_version == 1
    np.savez(tmp_path / "bad.npz", **{**loaded, "observation_version": np.array(7)})
    with pytest.raises(ValueError, match="observation_version"):
        policy.load_weights(tmp_path / "bad.npz")
    with pytest.raises(ValueError, match="observation_version"):
        policy.PolicyObserver(CFG, observation_version=3)


def test_a_loaded_file_can_be_saved_again(tmp_path):
    policy.save_weights(tmp_path / "a.npz", policy.random_weights(2), {}, observation_version=1)
    loaded = policy.load_weights(tmp_path / "a.npz")

    policy.save_weights(tmp_path / "b.npz", loaded, {}, observation_version=1)

    again = policy.load_weights(tmp_path / "b.npz")
    assert int(again["action_dim"]) == policy.ACTION_DIM
    assert np.array_equal(again["action_w"], loaded["action_w"])
