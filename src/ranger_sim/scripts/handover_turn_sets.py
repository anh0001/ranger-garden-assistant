"""
The fixed episode sets with the exogenous turn (Stage 4, refine-logs/EXPERIMENT_PLAN.md).

Each episode is one draw of the training distribution (handover_env.sample_spec)
whose facing change, if any, comes at a time drawn before the episode starts:
facing_change_at = U(0, TURN_OFFSET_MAX_SEC) after the baseline's AWAY phase
ended, whatever the decider does (handover_person.PersonScript). The same spec
gives every decider the same turn.

  D       500 episodes for development; every second one (the even indices) turns
  C       1000 episodes of the training distribution as it is (its own share of
          turns), for the confirmation
  C_turn  1000 episodes, each with a turn, for the confirmation

C and C_turn are opened once, after the selected method is frozen: generating
their specs runs no decider, and tools/run_handover_sim_batch.py refuses to play
them without --open-confirmation. So are R021's held-out sets, built on C's
specs (HELD_OUT_SETS): C_fast, C_slow, C_slow_limit (Stage 2's reaction delay
bands) and C_old_trigger (the turn on its old trigger).

The turn's draws (whether, by how much, when) come from a stream of their own,
random.Random("turn:<set>:<seed>"), three per episode in a fixed order, so the
distribution's draws are those of sample_spec, value for value. The seeds were
approved by the user on 2026-12-03 and go into the pre-stated record before
any run on D; they differ from set B's (20261127) and the validation set's.
D's first proposal (20261203, persons 5000000 + j) is spent: unit tests played
its episodes 0 to 3 on 2026-12-02, so it was replaced before any use.

Pure but for handover_env's imports (numpy). Simulation only.
"""

import dataclasses
import importlib.util
import math
from pathlib import Path
import random
from typing import Optional


def _load_sibling(name: str):
    # resolve(): with --symlink-install this file is a link into the source tree.
    path = Path(__file__).resolve().with_name(f"{name}.py")
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


envs = _load_sibling("handover_env")

TURN_OFFSET_MAX_SEC = 40.0
EVERY_SECOND, AS_DRAWN, EVERY = "every_second", "as_drawn", "every"


@dataclasses.dataclass(frozen=True)
class TurnSet:
    """One fixed set: its seed, size, the persons' first seed and which episodes turn."""

    seed: int
    episodes: int
    person_seed: int
    turns: str  # EVERY_SECOND, AS_DRAWN (the distribution's own share) or EVERY


TURN_SETS = {
    "D": TurnSet(20261206, 500, 8000000, EVERY_SECOND),
    "C": TurnSet(20261204, 1000, 6000000, AS_DRAWN),
    "C_turn": TurnSet(20261205, 1000, 7000000, EVERY),
}
# R021's held-out sets (refine-logs/R014_PRESTATED.md, open items 2 and 3), all built on C's
# specs: only the reaction delay window replaced (Stage 2's bands, run_handover_sim_batch's
# HELD_OUT_DELAYS), or the turn given back its old trigger (facing_change_delay after the
# robot first stood still nearby: the spec's own draw, the law the frozen weights were
# trained with). They are C's persons, so they are confirmation sets too.
HELD_OUT_DELAYS = {"C_fast": (0.0, 0.4), "C_slow": (4.5, 6.5), "C_slow_limit": (6.0, 8.0)}
OLD_TRIGGER = "C_old_trigger"
HELD_OUT_BASE = "C"
HELD_OUT_SETS = (*HELD_OUT_DELAYS, OLD_TRIGGER)
ALL_SETS = (*TURN_SETS, *HELD_OUT_SETS)
CONFIRMATION_SETS = ("C", "C_turn", *HELD_OUT_SETS)


def _turns(index: int, drawn_change: float, rule: str) -> bool:
    if rule == EVERY:
        return True
    if rule == EVERY_SECOND:
        return index % 2 == 0
    return drawn_change != 0.0


def with_exogenous_turn(spec, index: int, rule: str, rng: random.Random, ranges,
                        test_set: str):
    """
    Return `spec` with its turn made exogenous: whether, by how much and when from `rng`.

    Three draws whatever the outcome (a size, an offset, one reserved). The
    change's sign follows sample_spec's rule (the final facing stays in range);
    AS_DRAWN keeps the spec's own change and only times it.
    """
    size = float(rng.uniform(ranges.facing_change_min_rad, ranges.facing_change_max_rad))
    offset = float(rng.uniform(0.0, TURN_OFFSET_MAX_SEC))
    rng.random()  # reserved: the third draw of the episode's turn stream
    settings = spec.settings
    change = settings.facing_change
    if not _turns(index, change, rule):
        change = 0.0
    elif rule != AS_DRAWN:
        change = envs._facing_change(rng, settings.facing_yaw, size, ranges)
    return dataclasses.replace(
        spec,
        settings=dataclasses.replace(settings, facing_change=change, facing_change_at=offset),
        info=dataclasses.replace(spec.info, facing_change_deg=math.degrees(change),
                                 turn_offset_sec=offset, test_set=test_set))


def with_delay(spec, band: tuple[float, float], test_set: str):
    """`spec` with the reaction delay window `band` and the set name `test_set`, nothing else."""
    band = (float(band[0]), float(band[1]))
    return dataclasses.replace(
        spec, settings=dataclasses.replace(spec.settings, reaction_delay=band),
        info=dataclasses.replace(spec.info, reaction_delay=band, test_set=test_set))


def with_old_trigger(spec, test_set: str):
    """`spec` with its turn (if any) on the old trigger and the set name `test_set`."""
    return dataclasses.replace(
        spec, settings=dataclasses.replace(spec.settings, facing_change_at=None),
        info=dataclasses.replace(spec.info, turn_offset_sec=None, test_set=test_set))


def turn_set(name: str, ranges: Optional["envs.SamplerRanges"] = None) -> list:
    """Return the specs of set `name` (one of ALL_SETS); ValueError for another name."""
    if name in HELD_OUT_DELAYS:
        return [with_delay(spec, HELD_OUT_DELAYS[name], name)
                for spec in turn_set(HELD_OUT_BASE, ranges)]
    if name == OLD_TRIGGER:
        return [with_old_trigger(spec, name) for spec in turn_set(HELD_OUT_BASE, ranges)]
    if name not in TURN_SETS:
        raise ValueError(f"unknown turn set '{name}': one of {sorted(ALL_SETS)}")
    ranges = ranges or envs.SamplerRanges()
    chosen = TURN_SETS[name]
    rng = random.Random(chosen.seed)
    turn_rng = random.Random(f"turn:{name}:{chosen.seed}")
    return [with_exogenous_turn(
        envs.sample_spec(rng, ranges, chosen.person_seed + j, episode_id=j, test_set=name),
        j, chosen.turns, turn_rng, ranges, name) for j in range(chosen.episodes)]
