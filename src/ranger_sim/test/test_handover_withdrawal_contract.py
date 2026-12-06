"""
Parity of the Gazebo driver's protocol and admission with the kinematic episode's.

refine-logs/R026_PRESTATED.md, item 2: handover_withdrawal.py's admits() and
wait_answers() must give, for the same measured inputs, the admission and the
valid answers handover_contract_episode.ContractEpisode._point gives. Synthetic
episodes only (the nominal scene, rule version 2, a turn at a range of times):
none of the fixed sets (D, C, C_turn) is played here.
"""

import importlib.util
import math
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location("handover_withdrawal",
                                               PKG / "scripts" / "handover_withdrawal.py")
wd = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(wd)
# The driver's own instance of the kinematic modules: persons and standoffs pass as they are.
ce = wd.contract_sim
sim, cc, core = ce.sim, ce.cc, ce.core
RULE_2 = sim.rules_v2.RuleDecisionsV2
CFG = core.default_config()
TURN_TIMES = [float(t) for t in range(0, 42, 3)]


def _spec_of(facing_deg, change_deg, at):
    settings = sim.script_settings(
        math.radians(facing_deg), "left", True, (0.5, 1.0), math.radians(change_deg),
        CFG.footprint, facing_change_at=at)
    return sim.EpisodeSpec(settings=settings, seed=0)


def _points(spec, contract):
    """Play `spec` under `contract`; return what each decision point held when it was asked."""
    episode = ce.ContractEpisode(spec, CFG, RULE_2, sim.SimTiming(), contract, None)
    seen = []
    point_of = episode._point

    def recorded(kind):
        point = point_of(kind)
        admitted = ({id(o): point.admit(o) for o in point.options}
                    if point.admit is not None else None)
        seen.append(dict(point=point, admitted=admitted, refreshes=episode.refreshes,
                         blocked=episode._blocked, need_place=episode.need_place))
        return point

    episode._point = recorded
    steps = episode.steps()
    try:
        point = next(steps)
        while True:
            point = steps.send(ce.answer_of(episode.motion, point))
    except StopIteration:
        pass
    return seen


@pytest.mark.parametrize("mechanism", [cc.P0, cc.P_A, cc.P_AM])
@pytest.mark.parametrize("m_park", [0.0, 0.07])
def test_the_drivers_admission_and_valid_answers_are_the_kinematic_episodes(mechanism, m_park):
    contract = cc.Contract(mechanism, m_park)
    seen = [s for change in (45.8, -45.8) for at in TURN_TIMES
            for s in _points(_spec_of(0.0, change, at), contract)]
    chooses = [s for s in seen if s["point"].kind == sim.CHOOSE]
    waits = [s for s in seen if s["point"].kind == sim.WAIT_POINT]

    for s in chooses:
        p = s["point"]
        if not contract.admission:
            assert p.admit is None
            continue
        for option in p.options:
            assert wd.admits(option, p.person, s["need_place"], CFG, m_park, p.now) \
                == s["admitted"][id(option)]
    for s in waits:
        p = s["point"]
        allowed, blocked = wd.wait_answers(
            contract, p.person, p.base, p.standoff, p.waited_sec, p.place_available,
            p.rechoices, s["refreshes"], CFG, p.now)
        assert (allowed, blocked) == (p.allowed, s["blocked"])
    # The cases the parity must cover were met: a refused delivery, a refresh, and with a margin
    # a refused standoff (at m_park 0 rule 2 offers none the admission refuses: a search over
    # facing 0-90 deg, both hands, turns of +-45.8 deg and 0 at 0-20 s found none).
    if contract.admission:
        assert any(s["blocked"] for s in waits)
        assert any(s["refreshes"] > 0 for s in waits)
        if m_park > 0.0:
            assert any(not ok for s in chooses for ok in s["admitted"].values())
