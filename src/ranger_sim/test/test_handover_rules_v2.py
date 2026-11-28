"""
Unit tests for scripts/handover_rules_v2.py and the Stage 0.5 decisions interface (no simulator).

Version 2 shifts the offer towards the measured hand's side when the
person's shoulder would not reach it, waits instead of surrendering to a
set-down that cannot be done, and routes across the person's sides with up to
two waypoints (None when none is free). Version 1 must give its Stage 0
answers whatever the new arguments say.
"""

import importlib.util
import math
from pathlib import Path
import time

import pytest

PKG = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location("handover_rules_v2",
                                               PKG / "scripts" / "handover_rules_v2.py")
v2 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(v2)
core = v2.core
CFG = core.default_config()

PERSON_XY = (0.504, -0.858)
HAND_REST = (0.25, 0.18, 0.63)  # person_proxy HAND_REST: forward, to its side, odom z
FACING_CHANGE_START = (1.201, -2.065, math.radians(120.0))  # the AWAY end of the pick slot


def _person(facing_deg, side="left", extended=False):
    f = math.radians(facing_deg)
    lateral = HAND_REST[1] if side == "left" else -HAND_REST[1]
    hand = (PERSON_XY[0] + HAND_REST[0] * math.cos(f) - lateral * math.sin(f),
            PERSON_XY[1] + HAND_REST[0] * math.sin(f) + lateral * math.cos(f), HAND_REST[2])
    return core.PersonState(*PERSON_XY, f, hand, extended, False, 0.0)


def _choose(rule, person, need_place=False):
    return rule.choose_standoff(person, core.candidates(person, CFG), need_place)


def _key(standoff):
    return round(math.degrees(standoff.bearing)), standoff.distance


# ---- the offer --------------------------------------------------------------------------


def test_the_offer_shift_moves_the_offer_along_the_persons_left():
    person = _person(30)
    pose = core.standoff_pose(person, math.radians(-90), 0.7, 0.0, CFG)

    plain, yaw = core.offer_pose(person, pose, CFG)
    shifted, shifted_yaw = core.offer_pose(person, pose, CFG, 0.10)

    left = (-math.sin(person.facing), math.cos(person.facing))
    assert (shifted[0] - plain[0], shifted[1] - plain[1]) == pytest.approx(
        (0.10 * left[0], 0.10 * left[1]))
    assert shifted[2] == plain[2] and shifted_yaw == yaw


@pytest.mark.parametrize("facing, side, expected, shift, reach", [
    (0, "left", (-60, 0.7), 0.10, 0.558), (0, "right", (-60, 0.7), 0.0, None),
    (30, "left", (-90, 0.7), 0.10, 0.566), (30, "right", (-90, 0.7), 0.0, None),
])
def test_version_2_keeps_the_standoff_and_shifts_the_offer_to_a_far_hand(
        facing, side, expected, shift, reach):
    chosen = _choose(v2.RuleDecisionsV2(CFG), _person(facing, side))

    assert _key(chosen) == expected
    assert chosen.offer_shift == pytest.approx(shift)
    assert chosen.person_reach <= CFG.offer_person_reach
    if reach is not None:
        assert chosen.person_reach == pytest.approx(reach, abs=0.005)


def test_the_hand_side_comes_from_the_measured_hand():
    rule = v2.RuleDecisionsV2(CFG)
    left, right = _person(0, "left"), _person(0, "right")

    assert v2.hand_side(left) == 1.0 and v2.hand_side(right) == -1.0
    assert _choose(rule, left).offer_shift > 0.0


def test_facing_60_with_the_right_hand_is_shifted_to_the_right():
    chosen = _choose(v2.RuleDecisionsV2(CFG), _person(60, "right"))

    assert chosen.offer_shift == pytest.approx(-CFG.offer_side_shift)
    assert chosen.person_reach == pytest.approx(0.539, abs=0.005)


def test_a_place_choice_is_version_1s():
    for facing in (0, 30, 60, 90):
        person = _person(facing)
        mine = _choose(v2.RuleDecisionsV2(CFG), person, need_place=True)
        stage_0 = _choose(core.RuleDecisions(CFG), person, need_place=True)
        assert mine == stage_0


def test_version_1_choices_carry_no_shift():
    for facing in (0, 30, 60, 90):
        chosen = _choose(core.RuleDecisions(CFG), _person(facing))
        assert chosen.offer_shift == 0.0 and chosen.person_reach == math.inf


# ---- waiting ----------------------------------------------------------------------------


@pytest.mark.parametrize("waited, extended, place_available, expected", [
    (0.0, True, False, core.OFFER), (0.0, True, True, core.OFFER),
    (2.9, False, True, core.WAIT), (3.0, False, True, core.PLACE),
    (3.0, False, False, core.WAIT), (11.9, False, False, core.WAIT),
    (12.0, False, False, core.OFFER),
])
def test_version_2_never_surrenders_to_a_set_down_that_cannot_be_done(
        waited, extended, place_available, expected):
    rule = v2.RuleDecisionsV2(CFG)

    assert rule.wait_or_go(waited, extended, place_available) == expected


@pytest.mark.parametrize("place_available", [False, True])
@pytest.mark.parametrize("waited, extended, expected", [
    (0.0, True, core.OFFER), (1.0, False, core.WAIT), (3.0, False, core.PLACE),
    (12.0, False, core.PLACE),
])
def test_version_1_answers_as_in_stage_0_whatever_place_available_says(
        waited, extended, expected, place_available):
    rule = core.RuleDecisions(CFG)

    assert rule.wait_or_go(waited, extended, place_available) == expected


def test_both_versions_satisfy_the_protocol():
    names = ("choose_standoff", "request_scale", "wait_or_go", "should_rechoose", "plan_route")
    for rule in (core.RuleDecisions(CFG), v2.RuleDecisionsV2(CFG)):
        for name in names:
            assert callable(getattr(rule, name)) and hasattr(core.Decisions, name)


# ---- routes (Task 6) --------------------------------------------------------------------


def _route_clearance(start, legs, person):
    here, worst = start, math.inf
    for leg in legs:
        for x, y in core.controller_path(here[:2], leg[:2], leg[2]):
            worst = min(worst, core.footprint_clearance((x, y, leg[2]), CFG.footprint, person,
                                                        CFG))
        here = leg
    return worst


def _length(start, legs):
    points = [start[:2]] + [leg[:2] for leg in legs]
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


@pytest.mark.parametrize("facing_deg, goal", [
    (45.8, (0.124, 0.483, math.radians(-74.0))), (75.8, (-0.063, 0.632, math.radians(-69.0))),
])
def test_version_2_crosses_sides_with_a_three_leg_route(facing_deg, goal):
    person = _person(facing_deg)
    started = time.time()

    legs = v2.RuleDecisionsV2(CFG).plan_route(FACING_CHANGE_START, goal, person)

    assert time.time() - started < 5.0
    assert legs is not None and len(legs) == 3 and legs[-1] == goal
    assert _length(FACING_CHANGE_START, legs) < 4.2
    margin = min(CFG.route_margin,
                 core.footprint_clearance(goal, CFG.footprint, person, CFG))
    assert _route_clearance(FACING_CHANGE_START, legs, person) >= margin - 1e-9


@pytest.mark.parametrize("facing_deg, goal", [
    (45.8, (0.124, 0.483, math.radians(-74.0))), (75.8, (-0.063, 0.632, math.radians(-69.0))),
])
def test_version_1_still_drives_these_legs_directly_or_via_one_waypoint(facing_deg, goal):
    legs = core.RuleDecisions(CFG).plan_route(FACING_CHANGE_START, goal, _person(facing_deg))

    assert legs == core.route(FACING_CHANGE_START, goal, _person(facing_deg), CFG)
    assert len(legs) <= 2


def test_a_walled_goal_has_no_route_for_version_2_and_the_direct_leg_for_version_1():
    walled = core.config_from_parameters({**core.SHARED_DEFAULTS, "base_obstacles": [
        -10.0, -10.0, 10.0, -0.5]})  # everything south of y = -0.5 is blocked
    start, goal = (-2.0, 0.0, math.pi), (1.2, -2.07, 2.09)

    assert v2.RuleDecisionsV2(walled).plan_route(start, goal, _person(0)) is None
    assert core.RuleDecisions(walled).plan_route(start, goal, _person(0)) == (goal,)


def test_the_two_waypoint_search_is_capped(monkeypatch):
    # Review fix: without a free middle leg every pair was walked (up to ~37k paths).
    checked = []
    real = core._route_free

    goal = (0.124, 0.483, math.radians(-74.0))

    def no_middle_leg(start, legs, person, cfg, margin):
        middle = start[:2] != FACING_CHANGE_START[:2] and legs[0] != goal
        checked.append(middle)
        return False if middle else real(start, legs, person, cfg, margin)

    monkeypatch.setattr(core, "_route_free", no_middle_leg)

    monkeypatch.setattr(core, "MAX_MIDDLE_LEGS", 50)
    # Changed by design in Stage 1b: the default searches only. The fallback headings would
    # find a one-waypoint route here (at 135 deg); test_handover_core tests them.
    monkeypatch.setattr(core, "ROUTE_FALLBACK_YAWS", ())

    assert v2.RuleDecisionsV2(CFG).plan_route(FACING_CHANGE_START, goal, _person(45.8)) is None
    assert sum(checked) == 50
