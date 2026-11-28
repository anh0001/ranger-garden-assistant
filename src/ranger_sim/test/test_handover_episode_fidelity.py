"""
The fidelity gate of the kinematic simulator on the committed Gazebo rows (Stage 1, Task 4).

Plays rule versions 1 and 2 through scripts/handover_episode.py on the 34
conditions x 3 repetitions with Gazebo's seeds and checks the four rules of
tools/fit_handover_sim.py against test/data/handover_stage0_5_final_rows.csv
(the 204 final rows of Stage 0.5). A failure here is a no-go for training on
the simulator (docs/sim_handover_policy.md). About 30 s on 4 processes.
"""

import importlib.util
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location("fit_handover_sim",
                                               PKG / "tools" / "fit_handover_sim.py")
fit = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(fit)
JOBS = 4


@pytest.fixture(scope="module")
def results():
    gazebo = {fit.row_key(r): r for r in fit.read_fixture(fit.FIXTURE)}
    return gazebo, fit.gate_rules(gazebo, fit.simulate(JOBS))


def test_the_fixture_holds_the_204_final_rows(results):
    gazebo, _ = results

    assert len(gazebo) == 204
    assert {key[0] for key in gazebo} == {"1", "2"}
    assert {key[1] for key in gazebo} == {"0", "1", "2"}


@pytest.mark.parametrize("index, name", list(enumerate(fit.RULE_NAMES)))
def test_the_simulator_passes_the_rule(results, index, name):
    _, rules = results
    rule = rules[index]

    assert rule.name == name
    assert rule.passed, "\n".join(rule.lines)


def test_the_simulator_passes_the_survey_rule_of_the_delivery_measure():
    # Stage 1b: the simulator's delivery measure within 2 s of Gazebo's in the four episodes
    # of the scan survey (rule version 1, repetition 0), the only Gazebo data with a trajectory.
    gazebo = fit.read_fixture(fit.SURVEY_FIXTURE)

    rule = fit.survey_rule(gazebo, fit.simulate_survey(JOBS))

    assert rule.passed, "\n".join(rule.lines)
