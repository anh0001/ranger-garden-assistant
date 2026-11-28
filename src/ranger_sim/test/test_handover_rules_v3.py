"""
Unit tests for scripts/handover_rules_v3.py: rule versions 3 and 4 and make_rules (Stage 1).

Version 3 is version 2 ordered "in view first" (no table-reaching standoff
first unless the table is needed); version 4 is version 3 for an idle person
and version 2 for an occupied one (the measured cue). Both are comparison
baselines for the learned policy, run in the kinematic simulator only.
"""

import dataclasses
import importlib.util
import math
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


v3 = _load("handover_rules_v3", PKG / "scripts" / "handover_rules_v3.py")
sim = _load("handover_episode", PKG / "scripts" / "handover_episode.py")
core, v2 = v3.core, v3.rules_v2
CFG = core.default_config()
PERSON_XY = (0.504, -0.858)
HAND_REST = (0.25, 0.18, 0.63)


def _person(facing_deg, side="left", occupied=False):
    f = math.radians(facing_deg)
    lateral = HAND_REST[1] if side == "left" else -HAND_REST[1]
    hand = (PERSON_XY[0] + HAND_REST[0] * math.cos(f) - lateral * math.sin(f),
            PERSON_XY[1] + HAND_REST[0] * math.sin(f) + lateral * math.cos(f), HAND_REST[2])
    return core.PersonState(*PERSON_XY, f, hand, False, False, 0.0, occupied)


def _choose(rule, person, need_place=False):
    return rule.choose_standoff(person, core.candidates(person, CFG), need_place)


def _key(standoff):
    return round(math.degrees(standoff.bearing)), standoff.distance


@pytest.mark.parametrize("side", ["left", "right"])
def test_version_3_takes_the_standoff_in_view_at_facing_30(side):
    chosen = _choose(v3.RuleDecisionsV3(CFG), _person(30, side))

    assert _key(chosen) == (60, 0.7) and not chosen.place_ok
    assert _key(_choose(v2.RuleDecisionsV2(CFG), _person(30, side))) == (-90, 0.7)


def test_version_3_keeps_version_2s_standoff_at_facing_0():
    person = _person(0, "right")

    chosen = _choose(v3.RuleDecisionsV3(CFG), person)

    assert _key(chosen) == _key(_choose(v2.RuleDecisionsV2(CFG), person)) == (-60, 0.7)
    assert chosen.offer_shift == _choose(v2.RuleDecisionsV2(CFG), person).offer_shift


def test_for_the_table_version_3_chooses_as_version_1():
    person = _person(30)

    chosen = _choose(v3.RuleDecisionsV3(CFG), person, need_place=True)

    assert chosen == _choose(core.RuleDecisions(CFG), person, need_place=True)
    assert chosen.place_ok


@pytest.mark.parametrize("facing", [0, 30, 60, 90])
def test_version_4_is_version_3_when_idle_and_version_2_when_occupied(facing):
    rule = v3.RuleDecisionsV4(CFG)

    idle, busy = _person(facing), _person(facing, occupied=True)

    assert _choose(rule, idle) == _choose(v3.RuleDecisionsV3(CFG), idle)
    assert _choose(rule, busy) == _choose(v2.RuleDecisionsV2(CFG), busy)


@pytest.mark.parametrize("version, name", [(1, "RuleDecisions"), (2, "RuleDecisionsV2"),
                                           (3, "RuleDecisionsV3"), (4, "RuleDecisionsV4")])
def test_make_rules_maps_each_version(version, name):
    rule = v3.make_rules(version, CFG)

    assert type(rule).__name__ == name
    for method in ("choose_standoff", "request_scale", "wait_or_go", "should_rechoose",
                   "plan_route"):
        assert callable(getattr(rule, method)) and hasattr(core.Decisions, method)


@pytest.mark.parametrize("version", [0, 5, True, "3"])
def test_make_rules_refuses_another_version(version):
    with pytest.raises(ValueError, match="rule_version"):
        v3.make_rules(version, CFG)


def test_the_config_knows_the_four_versions():
    assert core.RULE_VERSIONS == v3.RULE_VERSIONS == (1, 2, 3, 4)


# ---- in the kinematic simulator --------------------------------------------------------------


def _spec(facing_deg, extends):
    settings = sim.script_settings(math.radians(facing_deg), "left", extends,
                                   footprint=CFG.footprint)
    return sim.EpisodeSpec(settings=settings, seed=8,
                           info=dataclasses.replace(sim.metrics_model.EpisodeInfo(),
                                                    rule_version=3))


def test_version_3_at_facing_30_keeps_the_robot_in_view_with_a_hand():
    row = sim.run_episode(_spec(30, True), v3.RuleDecisionsV3(CFG), CFG)

    assert row["outcome"] == "handover"
    assert float(row["time_outside_70_sec"]) < 10.0


def test_version_3_at_facing_30_sets_down_after_one_rechoice_without_a_hand():
    row = sim.run_episode(_spec(30, False), v3.RuleDecisionsV3(CFG), CFG)

    assert row["outcome"] == "set_down" and row["rechoices"] == 1
