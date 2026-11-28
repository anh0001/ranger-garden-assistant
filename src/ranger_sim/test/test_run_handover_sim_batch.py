"""
Unit tests for tools/run_handover_sim_batch.py (kinematic simulator only, no ROS graph).

The batch builds the Gazebo batch's episodes (the same seeds and settings),
plays them in handover_episode.py and writes the recorder's rows.
"""

import csv
import importlib.util
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


simbatch = _load("run_handover_sim_batch", PKG / "tools" / "run_handover_sim_batch.py")
batch, sim = simbatch.batch, simbatch.sim
CFG = sim.core.default_config()


def _rows(path):
    with (path / "episodes.csv").open(newline="") as handle:
        return list(csv.DictReader(handle))


def test_the_baseline_set_has_the_gazebo_seeds_and_settings():
    specs = simbatch.select_specs("baseline", "rule2", [0, 2], seed=0)

    assert len(specs) == 68
    first, last = specs[0], specs[-1]
    assert first.seed == batch.episode_seed(0, 0, 0) and first.info.rule_version == 2
    assert last.seed == batch.episode_seed(0, 33, 2) and last.info.repetition == 2
    assert last.settings.facing_change == pytest.approx(batch.FACING_CHANGE_RAD)
    assert first.settings.reaction_delay == (0.5, 1.0)


@pytest.mark.parametrize("name, version", [("rule1", 1), ("rule2", 2)])
def test_a_rule_name_gives_its_version(name, version):
    decisions = simbatch.decisions_factory(name)(CFG)

    assert simbatch.RULE_VERSION_OF[name] == version
    assert hasattr(decisions, "choose_standoff")


def test_an_unknown_decider_is_refused():
    with pytest.raises(ValueError, match="rule9"):
        simbatch.decisions_factory("rule9")


def test_main_writes_the_rows_of_the_selected_episodes(tmp_path):
    out = tmp_path / "sim"

    code = simbatch.main(["--set", "baseline", "--decisions", "rule2", "--repetitions", "0",
                          "--only", "4", "28", "--out", str(out)])

    assert code == 0
    rows = _rows(out)
    assert [(r["episode_id"], r["outcome"]) for r in rows] == [("4", "handover"),
                                                               ("28", "handover")]
    assert tuple(rows[0]) == simbatch.metrics_model.COLUMNS


def test_parallel_jobs_give_the_rows_of_one_job(tmp_path):
    args = ["--set", "baseline", "--decisions", "rule1", "--repetitions", "1", "--only", "2", "9"]

    simbatch.main([*args, "--out", str(tmp_path / "one")])
    simbatch.main([*args, "--jobs", "2", "--out", str(tmp_path / "two")])

    assert _rows(tmp_path / "one") == _rows(tmp_path / "two")


def test_an_existing_results_file_is_refused(tmp_path):
    args = ["--set", "baseline", "--decisions", "rule2", "--only", "4", "--out", str(tmp_path)]
    simbatch.main(args)

    with pytest.raises(SystemExit, match="exists"):
        simbatch.main(args)


# ---- the test sets and the policy decider (Stage 1, Task 10) ------------------------------


def test_set_a_plays_each_condition_idle_and_occupied():
    specs = simbatch.select_specs("A", "rule4")

    assert len(specs) == 204
    assert sum(s.settings.occupied for s in specs) == 102
    assert {s.info.test_set for s in specs} == {"A"}
    assert {s.info.rule_version for s in specs} == {4}
    assert not any(s.settings.extend_from_occupied for s in specs)  # the hand: the condition


def test_set_b_is_the_environments_fixed_set_with_the_policys_name(tmp_path):
    weights = tmp_path / "seed3" / "policy.npz"
    weights.parent.mkdir()
    simbatch.policy.save_weights(weights, simbatch.policy.random_weights(3), {})

    specs = simbatch.select_specs("B", f"policy:{weights}", only=[0, 1, 2])

    assert [s.seed for s in specs] == [3000000, 3000001, 3000002]
    assert {(s.info.policy, s.info.rule_version, s.info.test_set) for s in specs} == {
        ("seed3", 2, "B")}


def test_a_policy_plays_and_names_its_rows(tmp_path):
    weights = tmp_path / "random.npz"
    simbatch.policy.save_weights(weights, simbatch.policy.random_weights(1), {})

    simbatch.main(["--set", "A", "--decisions", f"policy:{weights}", "--only", "4",
                   "--out", str(tmp_path / "out")])

    rows = _rows(tmp_path / "out")
    assert len(rows) == 6  # 3 repetitions x idle, occupied
    assert {r["policy"] for r in rows} == {"random"} and {r["backend"] for r in rows} == {
        "kinematic"}
    assert sorted(r["occupied"] for r in rows) == ["0", "0", "0", "1", "1", "1"]


def test_a_bad_weights_file_fails_before_any_episode(tmp_path):
    with pytest.raises(ValueError, match="policy weights"):
        simbatch.main(["--set", "A", "--decisions", f"policy:{tmp_path / 'none.npz'}",
                       "--out", str(tmp_path / "out")])
    assert not (tmp_path / "out" / "episodes.csv").exists()
