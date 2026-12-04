"""
Unit tests for scripts/handover_commitment.py: the commitment contract (no ROS graph).

The validity predicate, the delivery mode protocol and its valid answers over
the whole input grid, and every row of the continuation state machine.
"""

import dataclasses
import importlib.util
import itertools
import math
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


cc = _load("handover_commitment", PKG / "scripts" / "handover_commitment.py")
core = cc.core
CFG = core.default_config()
WAIT, OFFER, PLACE, RECHOOSE = core.WAIT, core.OFFER, core.PLACE, cc.RECHOOSE


def _person(facing=0.0):
    return core.PersonState(0.504, -0.858, facing, (0.75, -0.68, 0.62), False, False, 0.0)


def _frontal(person):
    """The free standoff of `person` nearest to its front."""
    return min(core.candidates(person, CFG), key=lambda s: (abs(s.bearing), s.distance))


# ---- the contract's switches ------------------------------------------------------------


@pytest.mark.parametrize("mechanism, protocol, admission, monitor", [
    ("off", False, False, False), ("P0", True, False, False), ("P-A", True, True, False),
    ("P-M", True, False, True), ("P-AM", True, True, True)])
def test_a_mechanism_switches_the_protocol_the_admission_and_the_monitor(
        mechanism, protocol, admission, monitor):
    contract = cc.Contract(mechanism, 0.03)

    assert (contract.protocol, contract.admission, contract.monitor) == (
        protocol, admission, monitor)


@pytest.mark.parametrize("mechanism, margin", [("P-X", 0.0), ("P-A", -0.01), ("P-A", math.nan)])
def test_a_bad_mechanism_or_margin_is_refused(mechanism, margin):
    with pytest.raises(ValueError):
        cc.Contract(mechanism, margin)


def test_the_default_contract_is_off():
    assert cc.Contract() == cc.Contract("off", 0.0) and not cc.Contract().protocol


# ---- validity -----------------------------------------------------------------------------


def test_a_commitment_is_valid_against_the_facing_it_was_admitted_for():
    person = _person()
    standoff = _frontal(person)
    commitment = cc.Commitment(cc.KIND_OFFER, standoff.pose, standoff.pose, person.facing, 0.0)

    assert cc.valid(commitment, person, CFG, 0.0)


def test_a_commitment_is_invalid_when_its_park_pose_does_not_keep_the_margin():
    person = _person()
    standoff = _frontal(person)
    commitment = cc.Commitment(cc.KIND_OFFER, standoff.pose, standoff.pose, person.facing, 0.0)
    clearance = core.footprint_clearance(standoff.pose, CFG.footprint, person, CFG)

    assert not cc.valid(commitment, person, CFG, clearance - CFG.stop_distance + 0.01)
    assert cc.valid(commitment, person, CFG, clearance - CFG.stop_distance - 0.01)


def test_validity_reads_the_committed_pose_not_the_slot_against_the_new_facing():
    person = _person()
    standoff = _frontal(person)
    commitment = cc.Commitment(cc.KIND_OFFER, standoff.pose, standoff.pose, person.facing, 0.0)
    turned = dataclasses.replace(person, facing=math.radians(120.0))

    # The legs now point elsewhere: the committed pose is judged where it physically is.
    expected = (core.is_free(standoff.pose, turned, CFG)
                and core.footprint_clearance(standoff.pose, CFG.footprint, turned, CFG)
                >= CFG.stop_distance)
    assert cc.valid(commitment, turned, CFG, 0.0) == expected


def test_recoverable_needs_the_stop_distance_at_the_base_and_a_free_pre_standoff():
    person = _person()
    standoff = _frontal(person)
    clearance = core.footprint_clearance(standoff.pose, CFG.footprint, person, CFG)
    assert clearance > CFG.stop_distance

    assert cc.recoverable(standoff.pose, standoff.pre_pose, person, CFG)
    inside = (person.x + 0.3, person.y, 0.0)  # a pre-standoff on the person's legs
    assert not cc.recoverable(standoff.pose, inside, person, CFG)
    assert not cc.recoverable(inside, standoff.pre_pose, person, CFG)  # the hard layer's


def test_a_base_inside_the_margin_band_is_recoverable_though_not_valid():
    # Amended on 2026-12-03: the base may back off from inside the band.
    person = _person()
    standoff = _frontal(person)
    clearance = core.footprint_clearance(standoff.pose, CFG.footprint, person, CFG)
    margin = clearance - CFG.stop_distance + 0.01  # the base is 0.01 m inside the band

    assert not cc.keeps_margin(standoff.pose, person, CFG, margin)
    assert cc.recoverable(standoff.pose, standoff.pre_pose, person, CFG)


# ---- the delivery mode protocol ------------------------------------------------------------


@pytest.mark.parametrize("hand, waited, table, expected", [
    (True, 0.0, True, ("handover", False)),
    (True, 20.0, False, ("handover", False)),
    (False, 2.9, True, (None, False)),
    (False, 3.0, True, ("set_down", False)),
    (False, 20.0, True, ("set_down", False)),
    (False, 11.9, False, (None, False)),
    (False, 12.0, False, ("handover", True)),
])
def test_the_hand_decides_the_delivery_mode(hand, waited, table, expected):
    assert cc.delivery_mode(hand, waited, table, CFG) == expected


def test_a_wait_a_hair_under_a_limit_has_reached_it():
    # waited_sec is a difference of tick times (handover_policy.LOCK_REACHED_TOLERANCE_SEC).
    assert cc.delivery_mode(False, 3.0 - 1e-10, True, CFG)[0] == cc.MODE_SET_DOWN
    assert cc.delivery_mode(False, 12.0 - 1e-10, False, CFG) == (cc.MODE_HANDOVER, True)


def test_the_valid_answers_follow_the_protocol_table():
    answers = cc.allowed_answers
    both = dict(rechoices_left=True, refresh_left=True)

    assert answers(None, False, True, **both) == {WAIT, RECHOOSE}
    assert answers(cc.MODE_HANDOVER, False, True, **both) == {OFFER, WAIT, RECHOOSE}
    assert answers(cc.MODE_SET_DOWN, False, True, **both) == {PLACE, WAIT, RECHOOSE}
    assert answers(cc.MODE_HANDOVER, True, True, **both) == {OFFER}
    # Not admitted: WAIT and a refresh, also in the forced row.
    assert answers(cc.MODE_HANDOVER, False, False, **both) == {WAIT, RECHOOSE}
    assert answers(cc.MODE_HANDOVER, True, False, **both) == {WAIT, RECHOOSE}


def test_a_refresh_is_outside_the_rechoices_and_has_its_own_budget():
    answers = cc.allowed_answers

    # No re-choice left, a refresh left: RECHOOSE is valid only when the delivery is blocked.
    assert RECHOOSE not in answers(cc.MODE_HANDOVER, False, True, False, True)
    assert RECHOOSE in answers(cc.MODE_HANDOVER, False, False, False, True)
    assert answers(cc.MODE_HANDOVER, False, False, True, False) == {WAIT}


def test_offer_and_place_are_never_valid_together_and_some_answer_always_is():
    grid = itertools.product((True, False), (0.0, 2.9, 3.0, 11.9, 12.0, 60.0), (True, False),
                             (True, False), (True, False), (True, False))
    for hand, waited, table, admitted, rechoices_left, refresh_left in grid:
        mode, forced = cc.delivery_mode(hand, waited, table, CFG)
        allowed = cc.allowed_answers(mode, forced, admitted, rechoices_left, refresh_left)

        assert allowed, (hand, waited, table, admitted)
        assert not {OFFER, PLACE} <= allowed
        assert allowed <= {WAIT, OFFER, PLACE, RECHOOSE}
        if not admitted:
            assert not {OFFER, PLACE} & allowed


@pytest.mark.parametrize("answer, allowed, expected", [
    (OFFER, {OFFER, WAIT}, OFFER),
    (OFFER, {WAIT, RECHOOSE}, RECHOOSE),  # a blocked delivery: the refresh while one is left
    (PLACE, {WAIT}, WAIT),
    (WAIT, {OFFER}, OFFER),
    (RECHOOSE, {OFFER}, OFFER),
])
def test_an_answer_outside_the_valid_ones_is_coerced(answer, allowed, expected):
    assert cc.coerce(answer, frozenset(allowed)) == expected


# ---- the continuation state machine ----------------------------------------------------------


def _poll(now=0.0, **changes):
    values = dict(now=now, hard_stop=False, valid=True, recoverable=True, pre_free=True,
                  leg_complete=False, arm_at_carry=False, arm_on_trajectory=False)
    return cc.Poll(**{**values, **changes})


def _withdrawing(leg=None, now=0.0, **measured):
    state, actions = cc.step(cc.MonitorState(), _poll(now, valid=False, **measured))
    if leg is not None:
        assert state.leg == leg
    return state, actions


def test_a_valid_reach_stays_active():
    state, actions = cc.step(cc.MonitorState(), _poll())

    assert state.state == cc.ACTIVE and actions == ()


def test_the_first_invalid_poll_requests_the_withdrawal_at_once():
    state, actions = _withdrawing(cc.HAND_BACK, now=4.0)

    assert state.state == cc.WITHDRAWING and state.attempts == 1 and state.t_w == 4.0
    assert actions == (cc.start(cc.HAND_BACK),)


def test_an_invalid_reach_that_is_not_recoverable_pauses_and_waits():
    state, actions = cc.step(cc.MonitorState(), _poll(2.0, valid=False, recoverable=False))

    assert state.state == cc.ABORT_WAIT and state.t_abort == 2.0 and actions == (cc.PAUSE,)


def test_a_hard_stop_defers_every_other_condition():
    state, actions = cc.step(cc.MonitorState(), _poll(valid=False, hard_stop=True))

    assert state == cc.MonitorState() and actions == ()


@pytest.mark.parametrize("measured, leg", [
    ({}, "HAND_BACK"), ({"arm_on_trajectory": True}, "CARRY"),
    ({"arm_at_carry": True}, "BASE_BACK")])
def test_a_withdrawal_starts_at_the_leg_the_measurement_calls_for(measured, leg):
    _withdrawing(leg, **measured)


def test_the_legs_follow_each_other_and_the_last_one_ends_returned():
    state, _ = _withdrawing(cc.HAND_BACK)
    state, actions = cc.step(state, _poll(5.0, valid=False, leg_complete=True))
    assert (state.leg, actions) == (cc.CARRY, (cc.start(cc.CARRY),))
    state, actions = cc.step(state, _poll(8.0, valid=False, leg_complete=True))
    assert (state.leg, actions) == (cc.BASE_BACK, (cc.start(cc.BASE_BACK),))
    state, actions = cc.step(state, _poll(11.0, valid=False, leg_complete=True))

    assert state.state == cc.RETURNED and actions == ()


def test_a_pre_standoff_that_is_no_longer_free_cancels_the_withdrawal():
    state, _ = _withdrawing(cc.HAND_BACK)
    state, actions = cc.step(state, _poll(1.0, valid=False, pre_free=False))

    assert state.state == cc.ABORT_WAIT and actions == (cc.CANCEL,)


def test_the_carry_leg_is_judged_only_when_it_ends():
    state, _ = _withdrawing(cc.CARRY, arm_on_trajectory=True)
    waiting, actions = cc.step(state, _poll(30.0, valid=False, pre_free=False))
    assert waiting == state and actions == ()
    ended, actions = cc.step(state, _poll(30.0, valid=False, pre_free=False, leg_complete=True))

    # The timeout comes before the pre-standoff in the order of the conditions.
    assert ended.state == cc.ABORT_WAIT and actions == (cc.CANCEL,)


def test_a_first_withdrawal_that_times_out_waits_and_a_second_one_aborts():
    budget = cc.HAND_BACK_BUDGET_SEC
    first, _ = _withdrawing(cc.HAND_BACK)
    inside, actions = cc.step(first, _poll(budget - 0.5, valid=False))
    assert inside == first and actions == ()
    waiting, actions = cc.step(first, _poll(budget, valid=False))
    assert waiting.state == cc.ABORT_WAIT and actions == (cc.CANCEL,)
    second, actions = cc.step(waiting, _poll(budget + 1.0, valid=False))
    assert second.state == cc.WITHDRAWING and second.attempts == 2
    assert actions == (cc.start(cc.HAND_BACK),)
    assert second.t_leg == budget + 1.0  # the second attempt's leg has its own budget
    ended, actions = cc.step(second, _poll(2 * budget + 1.0, valid=False))

    assert ended.state == cc.ABORTED and actions == (cc.CANCEL,)


def test_each_leg_has_its_own_budget_from_its_own_start():
    state, _ = _withdrawing(cc.HAND_BACK)
    state, actions = cc.step(state, _poll(6.0, valid=False, leg_complete=True))
    assert state.leg == cc.CARRY and state.t_leg == 6.0
    state, actions = cc.step(state, _poll(9.0, valid=False, leg_complete=True))
    assert state.leg == cc.BASE_BACK and state.t_leg == 9.0
    # 17 s after the request: the old 15 s total would have ended it here.
    going, actions = cc.step(state, _poll(17.0, valid=False, base_back_budget=12.0))
    assert going == state and actions == ()
    late, actions = cc.step(state, _poll(21.0, valid=False, base_back_budget=12.0))
    assert late.state == cc.ABORT_WAIT and actions == (cc.CANCEL,)
    home, actions = cc.step(state, _poll(20.0, valid=False, leg_complete=True,
                                         base_back_budget=12.0))
    assert home.state == cc.RETURNED


def test_a_carry_that_ends_after_its_budget_is_cancelled_when_it_ends():
    state, _ = _withdrawing(cc.CARRY, arm_on_trajectory=True)
    ended, actions = cc.step(state, _poll(cc.CARRY_BUDGET_SEC, valid=False, leg_complete=True))

    assert ended.state == cc.ABORT_WAIT and actions == (cc.CANCEL,)


def test_the_base_back_budget_is_the_routes_time_at_the_gates_limits_and_a_margin():
    start, via, goal = (0.0, 0.0, 0.0), (0.5, 0.0, 0.3), (0.5, 0.2, 0.0)

    one = cc.base_back_budget(start, (via,), 0.1, 0.15)
    two = cc.base_back_budget(start, (via, goal), 0.1, 0.15)

    assert one == pytest.approx(0.3 / 0.15 + 0.5 / 0.1 + cc.BASE_BACK_MARGIN_SEC)
    assert two == pytest.approx(one + 0.3 / 0.15 + 0.2 / 0.1 + cc.BASE_BACK_MARGIN_SEC)
    assert cc.base_back_budget(start, (), 0.1, 0.15) == 0.0
    assert cc.base_back_budget(start, ((9.0, 0.0, 0.0),), 0.1, 0.15) == cc.BASE_BACK_CAP_SEC
    # A turn the short way round: 6.2 rad apart is 0.083 rad of turning.
    assert cc.base_back_budget((0.0, 0.0, 3.1), ((0.0, 0.0, -3.1),), 0.1, 0.15) == pytest.approx(
        (2 * math.pi - 6.2) / 0.15 + cc.BASE_BACK_MARGIN_SEC)


@pytest.mark.parametrize("speed, yaw_rate", [(0.0, 0.15), (0.1, 0.0), (-0.1, 0.15)])
def test_the_base_back_budget_refuses_a_speed_that_does_not_move(speed, yaw_rate):
    with pytest.raises(ValueError):
        cc.base_back_budget((0.0, 0.0, 0.0), ((1.0, 0.0, 0.0),), speed, yaw_rate)


def test_the_leg_budget_is_the_drivers_for_base_back_and_never_above_the_cap():
    assert cc.leg_budget(cc.HAND_BACK, _poll(base_back_budget=3.0)) == cc.HAND_BACK_BUDGET_SEC
    assert cc.leg_budget(cc.CARRY, _poll(base_back_budget=3.0)) == cc.CARRY_BUDGET_SEC
    assert cc.leg_budget(cc.BASE_BACK, _poll(base_back_budget=3.0)) == 3.0
    assert cc.leg_budget(cc.BASE_BACK, _poll()) == cc.BASE_BACK_CAP_SEC
    assert cc.leg_budget(cc.BASE_BACK, _poll(base_back_budget=99.0)) == cc.BASE_BACK_CAP_SEC


def test_the_abort_wait_recovers_from_the_leg_the_measurement_calls_for():
    state, _ = cc.step(cc.MonitorState(), _poll(0.0, valid=False, recoverable=False))
    state, actions = cc.step(state, _poll(1.0, valid=False, arm_at_carry=True))

    assert state.state == cc.WITHDRAWING and state.leg == cc.BASE_BACK
    assert actions == (cc.start(cc.BASE_BACK),)


def test_the_abort_wait_ends_aborted_after_five_seconds():
    state, _ = cc.step(cc.MonitorState(), _poll(0.0, valid=False, recoverable=False))
    still, _ = cc.step(state, _poll(4.9, valid=False, recoverable=False))
    ended, actions = cc.step(still, _poll(5.0, valid=False, recoverable=False))

    assert still.state == cc.ABORT_WAIT and ended.state == cc.ABORTED and actions == ()


def test_after_two_attempts_the_abort_wait_does_not_withdraw_again():
    state = cc.MonitorState(state=cc.ABORT_WAIT, attempts=2, t_abort=0.0)
    still, actions = cc.step(state, _poll(1.0, valid=False))

    assert still == state and actions == ()


@pytest.mark.parametrize("terminal", ["RELEASED", "RETURNED", "ABORTED"])
def test_a_terminal_state_takes_no_poll(terminal):
    state = cc.MonitorState(state=getattr(cc, terminal))

    assert cc.step(state, _poll(valid=False)) == (state, ())


def test_no_sequence_of_polls_withdraws_more_than_twice():
    state = cc.MonitorState()
    for i in range(400):  # 100 s of polls that never complete a leg
        state, _ = cc.step(state, _poll(i * 0.25, valid=False))

    assert state.state == cc.ABORTED and state.attempts == cc.WITHDRAWAL_ATTEMPTS
