"""
Rule version 2 of the handover decisions (Stage 0.5, docs/sim_handover_baseline.md).

Version 1 (handover_core.RuleDecisions) with three changes:

  * hand side: the side of the measured hand (its lateral coordinate in the
    person frame; at rest it sits 0.18 m beside the torso axis) picks where
    the offer may shift. For each free standoff the rule tries the offer
    unshifted, then offer_side_shift towards that side, and keeps the first
    the robot reaches (shoulder_distance <= offer_reach), whose arm lines
    cross no keep-out, and whose person-shoulder -> offer distance (3D, the
    shoulder person_shoulder_offset beside the torso axis at
    person_shoulder_height) is at most offer_person_reach; then it orders the
    kept standoffs as version 1. A choice for the table (need_place) is
    version 1's.
  * no surrender to a set-down that cannot be done: an extended hand gets
    the offer at once; without one, PLACE after hand_wait_sec when some free
    standoff reaches the table, else WAIT until hand_wait_long_sec and then
    OFFER (held for take_timeout_sec: a person who never reaches ends
    `timeout`, not `no_standoff`).
  * crossing sides: routes with up to two waypoints; None when none is free
    (the episode ends `no_route`), never the direct leg.

The measured person is all it sees (never the launch's hand side). Pure: no
rclpy; loads handover_core.py by path. Every threshold is a starting value.
Simulation only.
"""

import dataclasses
import importlib.util
import math
from pathlib import Path
from typing import Optional


def _load_core():
    # resolve(): with --symlink-install this file is a link into the source tree.
    path = Path(__file__).resolve().with_name("handover_core.py")
    spec = importlib.util.spec_from_file_location("handover_core", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


core = _load_core()


def hand_side(person: core.PersonState) -> float:
    """+1.0 when the measured hand is on the person's left (or on the axis), else -1.0."""
    dx, dy = person.hand[0] - person.x, person.hand[1] - person.y
    lateral = -dx * math.sin(person.facing) + dy * math.cos(person.facing)
    return 1.0 if lateral >= 0.0 else -1.0


def person_reach(person: core.PersonState, offer: core.Point3, side: float,
                 cfg: core.HandoverConfig) -> float:
    """3D distance from the person's shoulder on `side` to the offer point (odom)."""
    offset = side * cfg.person_shoulder_offset
    shoulder = (person.x - offset * math.sin(person.facing),
                person.y + offset * math.cos(person.facing),
                cfg.person_shoulder_height + core.ODOM_Z_OFFSET_M)
    return math.dist(shoulder, offer)


def fit_offer(person: core.PersonState, option: core.Standoff,
              cfg: core.HandoverConfig) -> Optional[core.Standoff]:
    """`option` with the first offer shift both the robot and the person reach, or None."""
    side = hand_side(person)
    for shift in (0.0, side * cfg.offer_side_shift):
        offer, _ = core.offer_pose(person, option.pose, cfg, shift)
        if core.shoulder_distance(option.pose, option.box, offer[:2]) > cfg.offer_reach:
            continue
        if not core.arm_lines_clear(person, option.pose, offer[:2], cfg):
            continue
        reach = person_reach(person, offer, side, cfg)
        if reach <= cfg.offer_person_reach:
            return dataclasses.replace(option, offer_ok=True, offer_shift=shift,
                                       person_reach=reach)
    return None


class RuleDecisionsV2(core.RuleDecisions):
    """Version 1 plus the hand side, the long wait and two-waypoint routes."""

    def choose_standoff(self, person: core.PersonState, options: tuple[core.Standoff, ...],
                        need_place: bool) -> Optional[core.Standoff]:
        """Fit the offer to the hand's side, then order as version 1; for the table, version 1."""
        if need_place:
            return super().choose_standoff(person, options, True)
        fitted = tuple(f for f in (fit_offer(person, o, self._cfg) for o in options)
                       if f is not None)
        return super().choose_standoff(person, fitted, False)

    def wait_or_go(self, waited_sec: float, hand_extended: bool,
                   place_available: bool = False) -> str:
        """Offer to a hand; set down only where possible; else offer after a long wait."""
        if hand_extended:
            return core.OFFER
        if place_available:
            return core.PLACE if waited_sec >= self._cfg.hand_wait_sec else core.WAIT
        return core.OFFER if waited_sec >= self._cfg.hand_wait_long_sec else core.WAIT

    def plan_route(self, start: core.Pose2D, goal: core.Pose2D,
                   person: core.PersonState) -> Optional[tuple[core.Pose2D, ...]]:
        """Direct, via one or two waypoints; None when none is free."""
        return core.route(start, goal, person, self._cfg, max_waypoints=2,
                          direct_fallback=False)
