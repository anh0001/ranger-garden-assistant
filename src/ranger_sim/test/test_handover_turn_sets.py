"""
Unit tests for scripts/handover_turn_sets.py: the fixed sets with the exogenous turn.

Building a set runs no decider, so the confirmation sets' specs may be built here.
"""

import dataclasses
import importlib.util
import math
from pathlib import Path
import random

import pytest

PKG = Path(__file__).resolve().parents[1]


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


turns = _load("handover_turn_sets", PKG / "scripts" / "handover_turn_sets.py")
envs = turns.envs
RANGES = envs.SamplerRanges()
SETS = {name: turns.turn_set(name) for name in turns.TURN_SETS}


def _changes(spec):
    return spec.settings.facing_change != 0.0


@pytest.mark.parametrize("name, size", [("D", 500), ("C", 1000), ("C_turn", 1000)])
def test_a_set_has_its_size_and_its_name_in_every_row(name, size):
    specs = SETS[name]

    assert len(specs) == size
    assert {spec.info.test_set for spec in specs} == {name}
    assert [spec.info.episode_id for spec in specs] == list(range(size))


@pytest.mark.parametrize("name", list(turns.TURN_SETS))
def test_a_set_is_the_same_on_every_build(name):
    assert turns.turn_set(name) == SETS[name]


def test_the_sets_differ_in_seed_and_persons_from_each_other_and_from_set_b():
    seeds = [chosen.seed for chosen in turns.TURN_SETS.values()]
    persons = [chosen.person_seed for chosen in turns.TURN_SETS.values()]

    assert len(set(seeds)) == 3 and envs.SEEDS["test_set_b"] not in seeds
    assert len(set(persons)) == 3
    assert envs.SEEDS["test_set_b_person_seed"] not in persons
    assert envs.SEEDS["validation_person_seed"] not in persons


def test_the_approved_seeds_are_pinned():
    # Approved by the user on 2026-12-03: a change here changes the sets.
    assert {name: (s.seed, s.episodes, s.person_seed) for name, s in turns.TURN_SETS.items()} == {
        "D": (20261206, 500, 8000000), "C": (20261204, 1000, 6000000),
        "C_turn": (20261205, 1000, 7000000)}
    first = SETS["D"][0]
    assert (first.seed, first.settings.facing_change != 0.0) == (8000000, True)


def test_every_second_episode_of_d_turns():
    assert [_changes(spec) for spec in SETS["D"]] == [j % 2 == 0 for j in range(500)]


def test_every_episode_of_c_turn_turns():
    assert all(_changes(spec) for spec in SETS["C_turn"])


def test_c_keeps_the_distributions_own_turns():
    chosen = turns.TURN_SETS["C"]
    rng = random.Random(chosen.seed)
    drawn = [envs.sample_spec(rng, RANGES, chosen.person_seed + j, episode_id=j, test_set="C")
             for j in range(chosen.episodes)]

    assert [spec.settings.facing_change for spec in SETS["C"]] == [
        spec.settings.facing_change for spec in drawn]
    share = sum(_changes(spec) for spec in SETS["C"]) / chosen.episodes
    assert abs(share - RANGES.facing_change_prob) < 0.05


@pytest.mark.parametrize("name", list(turns.TURN_SETS))
def test_only_the_turn_differs_from_the_distributions_draw(name):
    chosen = turns.TURN_SETS[name]
    rng = random.Random(chosen.seed)

    for j, spec in enumerate(SETS[name][:50]):
        drawn = envs.sample_spec(rng, RANGES, chosen.person_seed + j, episode_id=j,
                                 test_set=name)
        settings = dataclasses.replace(
            spec.settings, facing_change=drawn.settings.facing_change, facing_change_at=None)
        info = dataclasses.replace(spec.info, facing_change_deg=drawn.info.facing_change_deg,
                                   turn_offset_sec=None)
        assert dataclasses.replace(spec, settings=settings, info=info) == drawn


@pytest.mark.parametrize("name", list(turns.TURN_SETS))
def test_every_episode_has_an_offset_in_range_written_to_its_row(name):
    for spec in SETS[name]:
        offset = spec.settings.facing_change_at
        assert 0.0 <= offset <= turns.TURN_OFFSET_MAX_SEC
        assert spec.info.turn_offset_sec == offset
        assert spec.info.facing_change_deg == pytest.approx(
            math.degrees(spec.settings.facing_change))


@pytest.mark.parametrize("name", ["D", "C_turn"])
def test_a_forced_turn_has_the_distributions_size_and_ends_in_the_facing_range(name):
    for spec in SETS[name]:
        change = spec.settings.facing_change
        if change == 0.0:
            continue
        assert RANGES.facing_change_min_rad <= abs(change) <= RANGES.facing_change_max_rad
        final = spec.settings.facing_yaw + change
        assert RANGES.facing_min_rad - 1e-9 <= final <= RANGES.facing_max_rad + 1e-9


def test_the_offsets_spread_over_the_whole_range():
    offsets = [spec.settings.facing_change_at for spec in SETS["C_turn"]]

    assert min(offsets) < 2.0 and max(offsets) > 38.0
    assert abs(sum(offsets) / len(offsets) - turns.TURN_OFFSET_MAX_SEC / 2) < 1.5


def test_an_unknown_set_is_refused():
    with pytest.raises(ValueError):
        turns.turn_set("B")


# ---- R021's held-out sets, built on C's specs (built only, never played) ----------------

def test_the_held_out_sets_are_confirmation_sets_and_turn_sets():
    assert turns.HELD_OUT_SETS == ("C_fast", "C_slow", "C_slow_limit", "C_old_trigger")
    assert set(turns.HELD_OUT_SETS) <= set(turns.CONFIRMATION_SETS)
    assert {"C", "C_turn"} <= set(turns.CONFIRMATION_SETS)
    assert "D" not in turns.CONFIRMATION_SETS
    assert turns.ALL_SETS == ("D", "C", "C_turn", *turns.HELD_OUT_SETS)


def test_the_delay_bands_are_stage_2s():
    assert turns.HELD_OUT_DELAYS == {
        "C_fast": (0.0, 0.4), "C_slow": (4.5, 6.5), "C_slow_limit": (6.0, 8.0)}


@pytest.mark.parametrize("name", ["C_fast", "C_slow", "C_slow_limit"])
def test_a_delay_set_is_c_with_only_the_delay_window_and_its_name_changed(name):
    band = turns.HELD_OUT_DELAYS[name]
    built = turns.turn_set(name)

    assert len(built) == len(SETS["C"])
    for spec, base in zip(built, SETS["C"]):
        assert spec.settings.reaction_delay == band
        assert (spec.info.reaction_delay, spec.info.test_set) == (band, name)
        settings = dataclasses.replace(spec.settings, reaction_delay=base.settings.reaction_delay)
        info = dataclasses.replace(spec.info, reaction_delay=base.info.reaction_delay,
                                   test_set="C")
        assert dataclasses.replace(spec, settings=settings, info=info) == base


def test_the_old_trigger_set_is_c_with_the_turn_on_its_drawn_delay():
    built = turns.turn_set(turns.OLD_TRIGGER)

    assert len(built) == len(SETS["C"])
    for spec, base in zip(built, SETS["C"]):
        assert spec.settings.facing_change_at is None and spec.info.turn_offset_sec is None
        assert spec.info.test_set == turns.OLD_TRIGGER
        # the size of the turn and the delay of the old trigger are C's own draws
        assert spec.settings.facing_change == base.settings.facing_change
        assert spec.settings.facing_change_delay == base.settings.facing_change_delay
        settings = dataclasses.replace(spec.settings,
                                       facing_change_at=base.settings.facing_change_at)
        info = dataclasses.replace(spec.info, turn_offset_sec=base.info.turn_offset_sec,
                                   test_set="C")
        assert dataclasses.replace(spec, settings=settings, info=info) == base
    delays = [spec.settings.facing_change_delay for spec in built]
    assert RANGES.facing_change_delay_min_sec <= min(delays)
    assert max(delays) <= RANGES.facing_change_delay_max_sec
