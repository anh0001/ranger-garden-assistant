"""
Unit tests for scripts/handover_contract_episode.py: kinematic episodes under the contract.

Synthetic episodes only (a person at the nominal scene, rule 2 or random weights):
no trained policy and none of the fixed sets is played here.
"""

import importlib.util
import json
import math
from pathlib import Path

import numpy as np
import pytest

PKG = Path(__file__).resolve().parents[1]


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


ce = _load("handover_contract_episode", PKG / "scripts" / "handover_contract_episode.py")
policy = _load("handover_policy", PKG / "scripts" / "handover_policy.py")
rules_v3 = _load("handover_rules_v3", PKG / "scripts" / "handover_rules_v3.py")
sim, cc, core = ce.sim, ce.cc, ce.core
RULE_2 = sim.rules_v2.RuleDecisionsV2
CFG = core.default_config()
STAGE_4 = ("mechanism", "m_park", "turn_offset_sec", "withdrawals", "withdrawals_returned",
           "refreshes")


def _spec(facing_deg, change_deg=0.0, at=None):
    settings = sim.script_settings(
        math.radians(facing_deg), "left", True, (0.5, 1.0), math.radians(change_deg),
        CFG.footprint, facing_change_at=at)
    return sim.EpisodeSpec(settings=settings, seed=0)


def _play(spec, decisions, contract=cc.Contract()):
    """
    Play `spec`; return (row, time of the turn or None, the answers).

    An answer is (point, answer, admitted): `admitted` is the point's admission
    of a chosen standoff, asked when the answer is given (it reads the person
    as measured at that time).
    """
    episode = ce.ContractEpisode(spec, CFG, decisions, sim.SimTiming(), contract, None)
    turned, answers = [], []
    step = episode._script.step

    def watched(now, robot, phase=None):
        state = step(now, robot, phase)
        if episode._script._facing_changed and not turned:
            turned.append(now)
        return state

    episode._script.step = watched
    steps = episode.steps()
    try:
        point = next(steps)
        while True:
            answer = ce.answer_of(episode.motion, point)
            admitted = (point.kind != sim.CHOOSE or point.admit is None or answer is None
                        or point.admit(answer))
            answers.append((point, answer, admitted))
            point = steps.send(answer)
    except StopIteration as done:
        return done.value, (turned[0] if turned else None), answers


def _reach_start(facing_deg):
    """Seconds from the end of AWAY to rule 2's delivery answer, with no turn."""
    _, _, answers = _play(_spec(facing_deg), RULE_2, cc.Contract("P0"))
    away_end = answers[0][0].now
    go = next(point.now for point, answer, _ in answers if answer in (core.OFFER, core.PLACE))
    return go - away_end


@pytest.fixture(scope="module")
def turn_in_reach():
    """A person who turns by -40 deg 2 s into rule 2's reach."""
    return _spec(0.0, -40.0, _reach_start(0.0) + 2.0)


# ---- the contract off, and the protocol alone -------------------------------------------


@pytest.mark.parametrize("spec", [_spec(0.0), _spec(45.0, 40.0), _spec(30.0, -60.0, 12.0)])
def test_the_contract_off_plays_the_plain_episode(spec):
    assert ce.run_episode(spec, RULE_2, CFG) == sim.run_episode(spec, RULE_2, CFG)


@pytest.mark.parametrize("spec", [_spec(0.0), _spec(60.0), _spec(30.0, -60.0, 12.0)])
def test_the_protocol_alone_leaves_rule_2s_episode_as_it_is(spec):
    row = ce.run_episode(spec, RULE_2, CFG, contract=cc.Contract("P0"))

    assert row == sim.run_episode(spec, RULE_2, CFG)


def test_a_row_has_the_stage_4_columns_at_its_end():
    row = ce.run_episode(_spec(0.0), RULE_2, CFG, contract=cc.Contract("P-AM", 0.03))

    assert tuple(row)[-6:] == STAGE_4
    assert (row["withdrawals"], row["withdrawals_returned"], row["refreshes"]) == (0, 0, 0)


# ---- the monitor --------------------------------------------------------------------------


@pytest.mark.parametrize("mechanism", ["off", "P0", "P-A"])
def test_without_the_monitor_a_turn_in_the_reach_ends_in_a_stop(turn_in_reach, mechanism):
    row = ce.run_episode(turn_in_reach, RULE_2, CFG, contract=cc.Contract(mechanism))

    assert row["outcome"] == "stopped" and row["viol_stop_distance_sec"] > 0.0
    assert row["withdrawals"] == 0


@pytest.mark.parametrize("mechanism", ["P-M", "P-AM"])
def test_the_monitor_withdraws_from_a_turn_in_the_reach_and_delivers(turn_in_reach, mechanism):
    row = ce.run_episode(turn_in_reach, RULE_2, CFG, contract=cc.Contract(mechanism))

    assert row["outcome"] == "handover" and row["viol_stop_distance_sec"] == 0.0
    assert (row["withdrawals"], row["withdrawals_returned"], row["refreshes"]) == (1, 1, 1)
    # The row's rechoices counts every new choice, the forced refresh too; the rule's own
    # count (max_rechoices) is not touched: rule 2 re-chose nothing here.
    assert row["rechoices"] == row["refreshes"]


def test_a_turn_that_leaves_the_base_inside_the_margin_band_is_withdrawn_from():
    # Amended on 2026-12-03 (the proposal aborted here): the person turns in the
    # OFFER phase and the parked base keeps the stop distance (0.159 m >= 0.15 m)
    # but not stop_distance + m_park. The base may back off: a withdrawal, a
    # refresh and a handover, where the plain episode hands over without them.
    spec = _spec(45.0, 60.0, 28.0)

    plain = ce.run_episode(spec, RULE_2, CFG)
    row = ce.run_episode(spec, RULE_2, CFG, contract=cc.Contract("P-M", 0.03))

    assert (plain["outcome"], plain["viol_stop_distance_sec"]) == ("handover", 0.0)
    assert (row["outcome"], row["viol_stop_distance_sec"]) == ("handover", 0.0)
    assert (row["withdrawals"], row["withdrawals_returned"], row["refreshes"]) == (1, 1, 1)
    assert row["duration_sec"] > plain["duration_sec"]


def _timing(latency: float, hand_back: float, carry: float):
    """A withdrawal whose HAND_BACK lasts latency + hand_back whatever the reach advanced."""
    return ce.WithdrawalTiming(
        latency_moving_sec=latency, latency_still_sec=latency,
        hand_back_settle_sec=hand_back - ce.slide_sec(ce.sim.RETREAT_DISTANCE_M),
        advance_rate_mps=math.inf, carry_sec=carry)


def test_a_withdrawal_that_times_out_twice_ends_commit_aborted(turn_in_reach):
    # HAND_BACK past its budget: ABORT_WAIT after the first attempt, ABORTED after
    # the second. A hand that takes 20 s to come back never completes its leg.
    slow = _timing(0.3, 20.0, 3.0)

    row = ce.run_episode(turn_in_reach, RULE_2, CFG, contract=cc.Contract("P-M"),
                         withdrawal=slow)

    assert row["outcome"] == ce.ABORT_OUTCOME
    assert (row["withdrawals"], row["withdrawals_returned"], row["refreshes"]) == (2, 0, 0)
    assert row["viol_stop_distance_sec"] == 0.0


def test_slower_legs_inside_their_own_budgets_still_return(turn_in_reach):
    # 6.4 s and 4.5 s are inside HAND_BACK's and CARRY's budgets: each leg is judged
    # against its own, from its own start.
    slow = _timing(0.3, 6.4, 4.5)
    quick = ce.run_episode(turn_in_reach, RULE_2, CFG, contract=cc.Contract("P-M"))

    row = ce.run_episode(turn_in_reach, RULE_2, CFG, contract=cc.Contract("P-M"),
                         withdrawal=slow)

    assert (row["withdrawals"], row["withdrawals_returned"]) == (1, 1)
    assert row["duration_sec"] - quick["duration_sec"] > 2.0


# ---- the admission ------------------------------------------------------------------------


@pytest.mark.parametrize("mechanism", ["P-A", "P-AM"])
def test_a_margin_no_standoff_keeps_ends_no_standoff_at_the_first_choice(mechanism):
    row = ce.run_episode(_spec(0.0), RULE_2, CFG, contract=cc.Contract(mechanism, 5.0))

    assert row["outcome"] == "no_standoff"


def test_the_admission_refreshes_a_stale_standoff_before_the_reach():
    spec = _spec(0.0, -40.0, 0.0)

    monitored = ce.run_episode(spec, RULE_2, CFG, contract=cc.Contract("P-M", 0.03))
    admitted = ce.run_episode(spec, RULE_2, CFG, contract=cc.Contract("P-AM", 0.03))

    assert monitored["outcome"] == admitted["outcome"] == "handover"
    assert (admitted["refreshes"], admitted["withdrawals"]) == (1, 0)
    assert admitted["refreshes"] <= cc.REFRESH_BUDGET


# ---- the deciders under the contract ------------------------------------------------------


def _prefers(action):
    """Synthetic weights whose network prefers `action` wherever it is valid."""
    weights = policy.random_weights(0)
    weights["action_w"] = np.zeros_like(weights["action_w"])
    weights["action_b"] = np.zeros_like(weights["action_b"])
    weights["action_b"][action] = 10.0
    return weights


def test_a_policys_own_answer_is_valid_under_the_contract_without_coercion():
    # The episode's mask reaches the network: the answer needs no coerce(), so the
    # action played is the action the policy gave.
    weights = _prefers(policy.OFFER_ACTION)
    episode = ce.ContractEpisode(_spec(0.0, -40.0, 0.0), CFG,
                                 lambda cfg: policy.PolicyDecisions(cfg, weights),
                                 sim.SimTiming(), cc.Contract("P-AM", 0.03), None)
    steps, waits, admitted = episode.steps(), [], []
    try:
        point = next(steps)
        while True:
            if point.kind == sim.CHOOSE:
                answer = ce.answer_of(episode.motion, point)
                admitted.append(answer is None or point.admit(answer))
            else:
                episode.motion.allowed = point.allowed
                answer = sim.answer_of(episode.motion, point)  # the policy's own
                waits.append((point.allowed, answer))
            point = steps.send(answer)
    except StopIteration as done:
        row = done.value

    assert any(core.OFFER not in allowed for allowed, _ in waits)
    assert any(answer == core.OFFER for _, answer in waits)
    assert all(answer in allowed for allowed, answer in waits)
    assert admitted and all(admitted)
    assert row["outcome"] == "handover" and row["refreshes"] <= cc.REFRESH_BUDGET


# ---- the exogenous turn -------------------------------------------------------------------


def test_the_turn_comes_at_the_same_time_for_every_decider():
    spec = _spec(30.0, -60.0, 12.0)
    weights = policy.random_weights(0)
    deciders = [RULE_2, rules_v3.RuleDecisionsV3, rules_v3.RuleDecisionsV4,
                lambda cfg: policy.PolicyDecisions(cfg, weights)]

    times = [_play(spec, decider, cc.Contract("P0"))[1] for decider in deciders]

    assert times[0] is not None and len(set(times)) == 1


def test_the_turn_comes_the_offset_after_the_away_phase_ended():
    early = _play(_spec(30.0, -60.0, 5.0), RULE_2, cc.Contract("P0"))
    late = _play(_spec(30.0, -60.0, 12.0), RULE_2, cc.Contract("P0"))

    assert late[1] - early[1] == pytest.approx(7.0, abs=1e-6)
    away_end = early[2][0][0].now  # the first choice comes when AWAY ends
    assert early[1] - away_end == pytest.approx(5.0, abs=sim.SimTiming().tick_sec + 1e-6)


def test_the_old_trigger_is_off_when_the_time_is_given():
    row, turned, _ = _play(_spec(30.0, -60.0, 1000.0), RULE_2, cc.Contract("P0"))

    assert turned is None and row["outcome"] == "handover"


# ---- the withdrawal's durations (refine-logs/R010A_PRESTATED.md) ------------------------------

FITTED = dict(latency_moving_sec=0.7, latency_still_sec=0.4, hand_back_settle_sec=-0.1,
              advance_rate_mps=0.10, carry_sec=2.5)


def test_the_slide_is_what_the_reach_advanced_less_the_lead_and_the_tolerance():
    assert ce.slide_sec(0.15) == pytest.approx(0.11 / 0.03)
    assert ce.slide_sec(0.10) == pytest.approx(0.06 / 0.03)
    assert ce.slide_sec(0.50) == ce.slide_sec(0.15)  # the driver's cap: the retreat distance
    assert ce.slide_sec(0.03) == 0.0


def test_hand_back_is_the_class_latency_the_slide_and_the_settling():
    w = ce.WithdrawalTiming(**FITTED)

    assert w.hand_back(True, 1.0, False) == pytest.approx(0.7 + 0.06 / 0.03 - 0.1)
    assert w.hand_back(False, 1.0, False) == pytest.approx(0.4 + 0.06 / 0.03 - 0.1)
    # After the reach ended, and after 1.5 s in motion, the slide is the full one.
    assert w.hand_back(False, 0.2, True) == pytest.approx(0.4 + 0.11 / 0.03 - 0.1)
    assert w.hand_back(True, 2.0, False) == pytest.approx(0.7 + 0.11 / 0.03 - 0.1)
    assert w.hand_back(True, 0.0, False) == 0.7  # never under the latency


def test_the_placeholder_keeps_the_baseline_retreats_durations():
    w = ce.default_withdrawal(sim.SimTiming())

    assert w.hand_back(True, 0.0, False) == pytest.approx(
        sim.SimTiming().back_off_overhead_sec + sim.RETREAT_DISTANCE_M / sim.RETREAT_SPEED_MPS)


def test_fitted_values_are_checked():
    assert ce.withdrawal_from_values(FITTED) == ce.WithdrawalTiming(**FITTED)
    with pytest.raises(ValueError, match="missing"):
        ce.withdrawal_from_values({"carry_sec": 2.5})
    with pytest.raises(ValueError, match="carry_sec must not be negative"):
        ce.withdrawal_from_values({**FITTED, "carry_sec": -1.0})
    with pytest.raises(ValueError, match="must be a number"):
        ce.withdrawal_from_values({**FITTED, "carry_sec": "2.5"})


def test_a_scripted_request_is_recorded_with_its_legs_and_clearance(turn_in_reach):
    script = ce.parse_script(json.dumps([
        {"field": "valid", "value": True, "clock": "delivery", "from": 0.0},
        {"field": "valid", "value": False, "clock": "delivery", "from": 1.0}]))
    episode = ce.ContractEpisode(_spec(0.0), CFG, RULE_2, contract=cc.Contract("P-M"),
                                 withdrawal=ce.WithdrawalTiming(**FITTED), script=script)

    ce.play(episode)

    first = episode.withdrawals[0]
    assert (first["latency_class"], first["ended"]) == (ce.MOVING, "returned")
    assert list(first["legs_sec"]) == list(cc.LEGS)
    assert first["end_t"] - first["request_t"] == pytest.approx(sum(first["legs_sec"].values()))
    assert first["c_min_m"] <= first["c_request_m"]


def test_carry_grows_with_the_reach_done_at_the_request():
    w = ce.WithdrawalTiming(**FITTED, carry_per_progress_sec=1.0)

    assert (w.carry(0.0), w.carry(0.25), w.carry(1.0), w.carry(3.0)) == (2.5, 2.75, 3.5, 3.5)
    assert ce.WithdrawalTiming(**FITTED).carry(1.0) == 2.5  # off by default


def _first_withdrawal(withdrawal):
    script = ce.parse_script(json.dumps([
        {"field": "valid", "value": True, "clock": "delivery", "from": 0.0},
        {"field": "valid", "value": False, "clock": "delivery", "from": 1.0}]))
    episode = ce.ContractEpisode(_spec(0.0), CFG, RULE_2, contract=cc.Contract("P-M"),
                                 withdrawal=withdrawal, script=script)
    ce.play(episode)
    return episode.withdrawals[0]


@pytest.mark.parametrize("dwell", [0.5, 3.5])
def test_a_base_back_dwell_stands_that_long_first_and_still_returns(dwell):
    # 3.5 s is beyond BASE_BACK's margin of 3.0 s: the dwell extends the leg's budget.
    plain = _first_withdrawal(ce.WithdrawalTiming(**FITTED))
    dwelt = _first_withdrawal(ce.WithdrawalTiming(**FITTED, base_back_dwell_sec=dwell))

    assert dwelt["ended"] == plain["ended"] == "returned"
    assert (dwelt["legs_sec"][cc.BASE_BACK] - plain["legs_sec"][cc.BASE_BACK]
            == pytest.approx(dwell, abs=sim.SimTiming().tick_sec))
    for leg in (cc.HAND_BACK, cc.CARRY):
        assert dwelt["legs_sec"][leg] == pytest.approx(plain["legs_sec"][leg])
    assert dwelt["c_min_m"] == pytest.approx(plain["c_min_m"])


def test_the_dwell_is_off_by_default_and_checked():
    assert ce.withdrawal_from_values(FITTED).base_back_dwell_sec == 0.0
    assert ce.withdrawal_from_values({**FITTED, "base_back_dwell_sec": 2.8}
                                     ).base_back_dwell_sec == 2.8
    with pytest.raises(ValueError, match="base_back_dwell_sec must not be negative"):
        ce.withdrawal_from_values({**FITTED, "base_back_dwell_sec": -0.1})


def test_the_corrections_are_optional_in_a_fitted_file():
    corrected = {**FITTED, "carry_per_progress_sec": -0.2, "hand_back_base_m": 0.06,
                 "base_back_still_sec": 0.3}

    assert ce.withdrawal_from_values(corrected).base_back_still_sec == 0.3
    assert ce.withdrawal_from_values(FITTED).hand_back_base_m == 0.0
    with pytest.raises(ValueError, match="hand_back_base_m must not be negative"):
        ce.withdrawal_from_values({**corrected, "hand_back_base_m": -0.1})
    with pytest.raises(ValueError, match="unknown"):
        ce.withdrawal_from_values({**FITTED, "carry": 1.0})
