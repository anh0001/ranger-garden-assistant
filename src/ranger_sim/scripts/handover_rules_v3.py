"""
Rule versions 3 and 4 of the handover decisions (Stage 1, docs/sim_handover_policy.md).

Comparison baselines for the learned policy (Stage 1 runs them in the
kinematic simulator only):

  * version 3, "in view first": version 2, but without need_place the
    fitted standoffs are ordered by |bearing|, distance, bearing; a standoff
    that also reaches the table is no longer preferred. When a set-down turns
    out to be needed, the episode's re-choice (need_place) takes version 1's
    table standoff.
  * version 4: version 3's choice when the measured person is idle, version
    2's when occupied (the occupied cue of handover_person.py). wait_or_go
    gets no person: only the choice reads the cue.

make_rules(version, cfg) maps rule_version 1 to 4 to its Decisions. Pure: no
rclpy; loads handover_rules_v2.py by path and uses its core. Every
threshold is a starting value. Simulation only.
"""

import importlib.util
from pathlib import Path
from typing import Optional


def _load_rules_v2():
    # resolve(): with --symlink-install this file is a link into the source tree.
    path = Path(__file__).resolve().with_name("handover_rules_v2.py")
    spec = importlib.util.spec_from_file_location("handover_rules_v2", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


rules_v2 = _load_rules_v2()
core = rules_v2.core
RULE_VERSIONS = core.RULE_VERSIONS


class RuleDecisionsV3(rules_v2.RuleDecisionsV2):
    """Version 2 with the fitted offers ordered in view first (|bearing|, distance)."""

    def choose_standoff(self, person: core.PersonState, options: tuple[core.Standoff, ...],
                        need_place: bool) -> Optional[core.Standoff]:
        """Fit the offer to the hand's side, then |bearing|, distance; for the table, v1."""
        if need_place:
            return super().choose_standoff(person, options, True)
        fitted = [f for f in (rules_v2.fit_offer(person, o, self._cfg) for o in options)
                  if f is not None]
        if not fitted:
            return None
        return min(fitted, key=lambda s: (abs(s.bearing), s.distance, s.bearing))


class RuleDecisionsV4(RuleDecisionsV3):
    """Version 3 for an idle person, version 2 for an occupied one (the measured cue)."""

    def choose_standoff(self, person: core.PersonState, options: tuple[core.Standoff, ...],
                        need_place: bool) -> Optional[core.Standoff]:
        """Choose as version 2 when the measured person is occupied, else as version 3."""
        if person.occupied:
            return rules_v2.RuleDecisionsV2.choose_standoff(self, person, options, need_place)
        return super().choose_standoff(person, options, need_place)


def make_rules(version: int, cfg: core.HandoverConfig) -> core.Decisions:
    """Return rule version `version`'s Decisions; ValueError naming rule_version otherwise."""
    core.check_choice("rule_version", version, RULE_VERSIONS)
    rules = {1: core.RuleDecisions, 2: rules_v2.RuleDecisionsV2, 3: RuleDecisionsV3,
             4: RuleDecisionsV4}
    return rules[version](cfg)
