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


def test_set_a_plays_each_condition_with_the_flag_that_agrees_with_the_hand():
    # Changed by design in Stage 1b: set A was every condition idle and occupied (204).
    specs = simbatch.select_specs("A", "rule4")

    assert len(specs) == 102
    assert all(s.settings.occupied == (not s.settings.hand_extends) for s in specs)
    assert {s.info.test_set for s in specs} == {"A"}
    assert {s.info.rule_version for s in specs} == {4}
    assert not any(s.settings.extend_from_occupied for s in specs)  # the hand: the condition
    assert all(s.occupied_error_prob == 0.0 for s in specs)  # no misreading


def test_the_stress_set_has_the_disagreeing_flags_paired_one_to_one_with_set_a():
    agreeing = simbatch.select_specs("A", "rule2")
    stress = simbatch.select_specs("A_stress", "rule2")

    assert len(stress) == 102
    assert all(s.settings.occupied == s.settings.hand_extends for s in stress)
    assert {s.info.test_set for s in stress} == {"A_stress"}

    def key(spec):
        return spec.info.episode_id, spec.seed, spec.info.repetition

    assert [key(s) for s in stress] == [key(s) for s in agreeing]


def test_set_b_is_unchanged():
    specs = simbatch.select_specs("B", "rule2")

    assert [s.seed for s in specs] == [s.seed for s in simbatch.envs.test_set_b()]
    assert len(specs) == 1000


def test_a_label_names_a_policys_rows(tmp_path):
    weights = tmp_path / "seed0" / "policy.npz"
    weights.parent.mkdir()
    simbatch.policy.save_weights(weights, simbatch.policy.random_weights(0), {})

    simbatch.main(["--set", "A", "--decisions", f"policy:{weights}", "--only", "4",
                   "--label", "stage1b_seed0", "--out", str(tmp_path / "out")])

    assert {r["policy"] for r in _rows(tmp_path / "out")} == {"stage1b_seed0"}


@pytest.mark.parametrize("decider, label", [("rule2", "stage1b_seed0"),
                                            ("policy:x.npz", "rule2_copy"),
                                            ("policy:x.npz", "")])
def test_a_label_is_refused_for_a_rule_or_a_rule_like_name(decider, label):
    with pytest.raises(ValueError, match="label"):
        simbatch.row_label(decider, label)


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
    # Changed by design in Stage 1b: 3 repetitions with the flag that agrees (was x 2 flags).
    assert len(rows) == 3
    assert {r["policy"] for r in rows} == {"random"} and {r["backend"] for r in rows} == {
        "kinematic"}
    assert {(r["hand_extends"], r["occupied"]) for r in rows} == {("1", "0")}


def test_a_bad_weights_file_fails_before_any_episode(tmp_path):
    with pytest.raises(ValueError, match="policy weights"):
        simbatch.main(["--set", "A", "--decisions", f"policy:{tmp_path / 'none.npz'}",
                       "--out", str(tmp_path / "out")])
    assert not (tmp_path / "out" / "episodes.csv").exists()


# ---- Stage 2: held-out reaction delays ---------------------------------------------------


@pytest.mark.parametrize("name", ["B_fast", "B_slow", "B_slow_limit"])
def test_a_held_out_set_is_set_b_with_only_the_delay_replaced(name):
    import dataclasses

    band = simbatch.HELD_OUT_DELAYS[name]
    held_out = simbatch.select_specs(name, "rule2")
    set_b = simbatch.select_specs("B", "rule2")

    assert len(held_out) == len(set_b) == 1000
    for spec, base in zip(held_out, set_b):
        expected = dataclasses.replace(
            base, settings=dataclasses.replace(base.settings, reaction_delay=band),
            info=dataclasses.replace(base.info, reaction_delay=band, test_set=name))
        assert spec == expected


def test_the_held_out_bands_lie_outside_the_trained_delays():
    ranges = simbatch.envs.SamplerRanges()
    longest = ranges.delay_start_max_sec + ranges.delay_span_max_sec

    assert simbatch.HELD_OUT_DELAYS["B_fast"][1] < ranges.delay_start_min_sec
    assert simbatch.HELD_OUT_DELAYS["B_slow"][0] > longest
    assert simbatch.HELD_OUT_DELAYS["B_slow_limit"][0] > longest
    assert set(simbatch.HELD_OUT_DELAYS) <= set(simbatch.SETS)


def test_a_held_out_row_carries_its_band_and_set(tmp_path):
    out = tmp_path / "out"

    assert simbatch.main(["--set", "B_slow", "--decisions", "rule2", "--only", "0", "1", "2",
                          "--out", str(out)]) == 0

    rows = _rows(out)
    assert len(rows) == 3
    assert {(r["reaction_delay_min"], r["reaction_delay_max"], r["test_set"])
            for r in rows} == {("4.5", "6.5", "B_slow")}
