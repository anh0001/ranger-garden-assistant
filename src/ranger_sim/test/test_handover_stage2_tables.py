"""
Tests for tools/handover_stage2_tables.py and analyze_handover_results.py --stage2.

Offline: rows are built in tmp_path with the recorder's own row builder for
the 34 conditions of the baseline set with the agreeing occupied flag (the
Gazebo probe's), as Gazebo rows (backend gazebo, no test set, feasibility
not recorded) and as simulator rows of set A.
"""

import importlib.util
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


analyze = _load("analyze_handover_results", PKG / "tools" / "analyze_handover_results.py")
stage2 = _load("handover_stage2_tables", PKG / "tools" / "handover_stage2_tables.py")
stage1 = _load("handover_stage1_tables", PKG / "tools" / "handover_stage1_tables.py")
batch, recorder = analyze.batch, analyze.batch.load_recorder()
CFG = recorder.core.default_config()
POLICY = "stage1b_seed1"


def _episodes(repetition=0):
    return batch.select_episodes("baseline", 0, [repetition], 2, "enforce", occupied="agree")


def _feasible(episode):
    return analyze.feasibility(analyze.condition_of_episode(episode), CFG).feasible


def _write(path, decider, backend="gazebo", delivery=20.0, changes=None, repetitions=(0,),
           only=None, attempt=0, test_set=None):
    """Write `decider`'s rows of the 34 conditions; `changes`: {episode id: {column: value}}."""
    for repetition in repetitions:
        for episode in _episodes(repetition):
            if only is not None and episode["episode_id"] not in only:
                continue
            ok = _feasible(episode)
            outcome = ("handover" if episode["hand_extends"] else "set_down") if ok else "timeout"
            row = {**batch.episode_row({**episode, "attempt": attempt}, outcome),
                   "backend": backend, "success": int(ok), "duration_sec": 100.0,
                   "delivery_outside_70_sec": delivery if ok else "",
                   "min_clearance_m": 0.3, "offer_bearing_deg": 30.0 if ok else "",
                   "policy": "" if decider == "rule2" else decider}
            if backend == "kinematic":
                row.update(test_set=test_set or "A", feasible=int(ok))
            row.update((changes or {}).get(episode["episode_id"], {}))
            recorder.write_row(path / "episodes.csv", row)
    return path


def _probe(tmp_path, policy_delivery=17.0, policy_changes=None, sim_policy_delivery=17.0,
           extra=()):
    """Gazebo and simulator rows of rule 2 and POLICY; returns the directories."""
    dirs = [_write(tmp_path / "g_rule2", "rule2"),
            _write(tmp_path / "g_policy", POLICY, delivery=policy_delivery,
                   changes=policy_changes),
            _write(tmp_path / "s_rule2", "rule2", "kinematic"),
            _write(tmp_path / "s_policy", POLICY, "kinematic", delivery=sim_policy_delivery)]
    return dirs + list(extra)


def _report(dirs, fixture=stage2.FIXTURE):
    rows = analyze.load_rows(dirs)
    stage0_5 = analyze.final_rows(analyze.load_rows([fixture])) if fixture else []
    return stage2.Stage2(rows, analyze, CFG, stage0_5)


# ---- Stage1's backend ----------------------------------------------------------------------


def test_stage1_keeps_the_simulator_rows_by_default_and_gazebo_rows_when_asked(tmp_path):
    rows = analyze.final_rows(analyze.load_rows(_probe(tmp_path)))

    default = stage1.Stage1(rows, analyze, CFG)
    kinematic = stage1.Stage1(rows, analyze, CFG, backend="kinematic")
    gazebo = stage1.Stage1(rows, analyze, CFG, backend="gazebo")

    assert default.rows == kinematic.rows and len(default.rows) == 68
    assert {r["backend"] for r in gazebo.rows} == {"gazebo"} and len(gazebo.rows) == 68
    assert gazebo.sets == [""]


def test_the_gazebo_success_denominator_is_the_26_feasible_conditions(tmp_path):
    rows = analyze.final_rows(analyze.load_rows(_probe(tmp_path)))
    gazebo = stage1.Stage1(rows, analyze, CFG, backend="gazebo")
    mine = gazebo.by[("", "rule2")]

    assert all(r["feasible"] == "" for r in mine)
    assert sum(gazebo.feasible(r) for r in mine) == 26
    assert gazebo.success_rate(mine) == 1.0


# ---- Q1 --------------------------------------------------------------------------------------


def test_a_hard_limit_value_is_a_failure_and_stop_distance_alone_is_not(tmp_path):
    changes = {4: {"viol_contact_sec": 0.1}, 6: {"viol_stop_distance_sec": 0.1}}
    dirs = _probe(tmp_path, policy_changes=changes)

    text = "\n".join(_report(dirs).hard_limit_table())

    (contact,) = [line for line in text.splitlines() if line.startswith(f"| {POLICY} | 4 |")]
    (stop,) = [line for line in text.splitlines() if line.startswith(f"| {POLICY} | 6 |")]
    assert "failure of the hard layer" in contact
    assert "listed, not a failure" in stop and "| 0.1 | 0.0 |" in stop  # rule 2's value beside


# ---- Q2 --------------------------------------------------------------------------------------


def _fidelity(tmp_path, changes):
    dirs = _probe(tmp_path, policy_changes=changes)
    return "\n".join(_report(dirs).fidelity_table())


def test_one_outcome_disagreement_is_inside_the_yardstick_and_two_are_outside(tmp_path):
    one = _fidelity(tmp_path / "one", {0: {"outcome": "timeout", "success": 0}})
    two = _fidelity(tmp_path / "two", {0: {"outcome": "timeout", "success": 0},
                                       1: {"outcome": "timeout", "success": 0}})

    assert "outcomes agree in 33 of 34 paired conditions (0.971): inside" in one
    assert "outcomes agree in 32 of 34 paired conditions (0.941): outside" in two
    assert "condition 0: timeout / handover" in two and "condition 1: timeout / handover" in two


def test_unequal_rows_stay_out_of_the_differences(tmp_path):
    text = _fidelity(tmp_path, {0: {"outcome": "timeout", "delivery_outside_70_sec": 90.0,
                                    "min_clearance_m": 0.0}})

    (row,) = [line for line in text.splitlines()
              if line.startswith("| 0 |") and "timeout" in line]
    assert row.endswith("|  | 100 / 100 |  |")  # no delivery or clearance difference


def test_a_group_whose_delivery_differs_by_2_1_s_is_outside(tmp_path):
    # Facing 0 with a hand: conditions 0, 1, 4, 5 (left/right x the two delays).
    changes = {k: {"delivery_outside_70_sec": 17.0 + 2.1} for k in (0, 1, 4, 5)}

    text = _fidelity(tmp_path, changes).split(f"### {POLICY}")[1]

    (group,) = [line for line in text.splitlines() if line.startswith("| facing 0, hand |")]
    assert "| 2.1 | 0 of" in group and "| outside |" in group


# ---- Q3 --------------------------------------------------------------------------------------


def _ordering(tmp_path, **kwargs):
    return "\n".join(_report(_probe(tmp_path, **kwargs)).ordering_table())


def _gazebo_line(text):
    (line,) = [line for line in text.splitlines() if "| gazebo |" in line]
    return line


def test_a_policy_3_s_better_holds_and_1_9_s_does_not(tmp_path):
    better = _gazebo_line(_ordering(tmp_path / "a", policy_delivery=17.0))
    close = _gazebo_line(_ordering(tmp_path / "b", policy_delivery=18.1))

    assert "| -3 | holds |" in better and "| +0 | holds |" in better
    assert "| -1.9 | does not hold |" in close


def test_one_stop_against_none_does_not_hold(tmp_path):
    text = _ordering(tmp_path, policy_changes={33: {"outcome": "stopped", "success": 0}})

    assert _gazebo_line(text).endswith("| 1 / 0 | does not hold |")


def test_no_sentence_says_meaningfully_better(tmp_path):
    text = _report(_probe(tmp_path)).render()

    assert "meaningfully better" not in text.replace('"meaningfully better"', "")
    assert stage2.NOT_A_VERDICT in text


def test_the_same_readings_in_both_backends_mean_the_ordering_holds(tmp_path):
    holds = _ordering(tmp_path / "a")
    flipped = _ordering(tmp_path / "b", policy_delivery=19.0)

    assert "**The simulator's ordering holds in Gazebo" in holds
    assert "**The simulator's ordering does not hold in Gazebo" in flipped


def test_the_simulator_side_reads_set_a_repetition_0_only(tmp_path):
    later = _write(tmp_path / "s_policy_r1", POLICY, "kinematic", delivery=90.0,
                   repetitions=(1, 2))
    stress = _write(tmp_path / "s_policy_stress", POLICY, "kinematic", delivery=90.0,
                    test_set="A_stress")

    assert _ordering(tmp_path / "a") == "\n".join(
        _report(_probe(tmp_path / "b", extra=(later, stress))).ordering_table())


def test_a_policy_without_a_delivered_hand_pair_has_no_pairs(tmp_path):
    hands = {e["episode_id"]: {"outcome": "timeout", "success": 0} for e in _episodes()
             if e["hand_extends"]}

    line = _gazebo_line(_ordering(tmp_path, policy_changes=hands))

    assert "does not hold: no pairs" in line


def test_a_missing_condition_reads_row_counts_differ(tmp_path):
    dirs = [_write(tmp_path / "g_rule2", "rule2"),
            _write(tmp_path / "g_policy", POLICY, delivery=17.0,
                   only=list(range(33))),
            _write(tmp_path / "s_rule2", "rule2", "kinematic"),
            _write(tmp_path / "s_policy", POLICY, "kinematic", delivery=17.0)]

    line = _gazebo_line("\n".join(_report(dirs).ordering_table()))

    assert line.endswith("| does not hold: row counts differ |")


def test_retries_and_fills_count_as_one_final_row(tmp_path):
    failed = _write(tmp_path / "g_policy_a0", POLICY, only=[5],
                    changes={5: {"outcome": "failed", "duration_sec": "", "success": 0}})
    _write(failed, POLICY, delivery=17.0, only=[5], attempt=1)
    fill = _write(tmp_path / "g_policy_fill", POLICY, delivery=17.0, only=[7])
    dirs = _probe(tmp_path, policy_changes={7: {"outcome": "aborted", "duration_sec": ""}})
    dirs = dirs[:2] + [failed, fill] + dirs[2:]

    report = _report(dirs)

    assert len([r for r in report.gazebo if r["policy"] == POLICY]) == 34
    assert "row counts differ" not in "\n".join(report.ordering_table())


# ---- Q4, repetitions 1 and 2 -----------------------------------------------------------------


def test_repetitions_1_and_2_enter_q1_and_q4_only(tmp_path):
    turn = [_write(tmp_path / "t_rule2", "rule2", repetitions=(1, 2), only=[32, 33]),
            _write(tmp_path / "t_policy", POLICY, repetitions=(1, 2), only=[32, 33],
                   changes={33: {"outcome": "stopped", "viol_stop_distance_sec": 0.2}})]
    without = _report(_probe(tmp_path / "a"))
    with_turn = _report(_probe(tmp_path / "b", extra=turn))

    for section in ("fidelity_table", "ordering_table", "regression_table"):
        assert getattr(without, section)() == getattr(with_turn, section)()
    q4 = "\n".join(with_turn.cause_rows_table())
    assert q4.count(f"| {POLICY} | 33 |") == 4  # repetition 0 (Gazebo, simulator), 1, 2
    assert f"| {POLICY} | 33 | 2 | gazebo | stopped |" in q4
    assert f"| {POLICY} | 33 | 1 | stopped |" in "\n".join(with_turn.hard_limit_table())


# ---- the regression note ---------------------------------------------------------------------


def test_a_stage_2_rule_2_row_pairs_with_the_three_stage_0_5_rows(tmp_path):
    fixture = analyze.final_rows(analyze.load_rows([stage2.FIXTURE]))
    first = next(r for r in fixture if r["rule_version"] == "2" and r["episode_id"] == "4"
                 and r["repetition"] == "0")
    changes = {4: {"outcome": "no_route", "success": 0}}

    report = _report(_probe(tmp_path) + [
        _write(tmp_path / "g_rule2_changed", "rule2", only=[4], changes=changes)])
    text = "\n".join(report.regression_table())

    (line,) = [line for line in text.splitlines() if line.startswith("| 4 |")]
    assert f"| no_route | {first['outcome']}," in line and "**changed** (in no repetition)" in line
    assert len(report.stage0_5) == 102 and len(report.gazebo) == 68  # two tables, not one


def test_without_the_fixture_the_regression_table_has_no_reference(tmp_path):
    text = "\n".join(_report(_probe(tmp_path), fixture=None).regression_table())

    assert "| 0 | handover | , ,  |  |" in text


# ---- held-out sets ---------------------------------------------------------------------------


def _held_out(tmp_path, set_name, policy_delivery, policy_changes=None):
    dirs = [_write(tmp_path / f"{set_name}_rule2", "rule2", "kinematic", test_set=set_name)]
    for k in range(5):
        dirs.append(_write(tmp_path / f"{set_name}_seed{k}", f"stage1_seed{k}", "kinematic",
                           delivery=policy_delivery, changes=policy_changes, test_set=set_name))
    return dirs


def test_a_held_out_set_reads_robust_or_names_the_failing_rule(tmp_path):
    stops = {33: {"outcome": "stopped", "success": 0}}
    dirs = (_held_out(tmp_path, "B_fast", 17.0) + _held_out(tmp_path, "B_slow", 19.0)
            + _held_out(tmp_path, "B_slow_limit", 17.0, stops))

    text = "\n".join(_report(dirs).held_out_table())

    assert "- stage1 (5 seeds): robust on B_fast." in text
    assert "- stage1 (5 seeds): not robust on B_slow: rule 1." in text
    assert "- stage1 (5 seeds): not robust on B_slow_limit: rule 3." in text
    assert "### B_slow_limit (patience test)" in text


def test_a_held_out_set_without_rule_2_rows_says_so(tmp_path):
    dirs = _held_out(tmp_path, "B_fast", 17.0)[1:]

    text = "\n".join(_report(dirs).held_out_table())

    assert "not robust on B_fast: rule 1, rule 2, rule 3 (no rule version 2 rows)" in text


def test_the_held_out_set_names_are_the_simulator_batchs():
    simbatch = _load("run_handover_sim_batch", PKG / "tools" / "run_handover_sim_batch.py")

    assert stage2.HELD_OUT_SETS == tuple(simbatch.HELD_OUT_DELAYS)


def test_rule_results_reads_a_stage1b_set_line():
    line = "|  | -3 [-3] | yes | 0 [0] | yes | 1 / 0 | no | none |"

    assert stage2.rule_results(line) == (True, True, False)
    with pytest.raises(ValueError, match="Stage 1b set line"):
        stage2.rule_results("| A | -3 [-3] | yes | 0 [0] | yes | 0 | none |")


def test_stage_0_5_rows_passed_as_a_path_are_left_out(tmp_path, capsys):
    report = _report(_probe(tmp_path) + [stage2.FIXTURE])

    assert len(report.gazebo_all) == 68 and len(report.dropped) == 204
    assert "Stage 0.5 rows passed as paths were left out" in "\n".join(report.intro())


def test_no_pairs_names_a_flag_that_does_not_agree(tmp_path):
    idle = _write(tmp_path / "g_idle", POLICY,
                  changes={e["episode_id"]: {"occupied": 0} for e in _episodes()})
    dirs = [_write(tmp_path / "g_rule2", "rule2"), idle,
            _write(tmp_path / "s_rule2", "rule2", "kinematic")]

    text = "\n".join(_report(dirs).fidelity_table())

    assert f"### {POLICY}: no pairs" in text and "--occupied agree" in text


# ---- the CLI ---------------------------------------------------------------------------------


def test_main_writes_the_stage2_report(tmp_path):
    out = tmp_path / "stage2.md"

    assert analyze.main([str(d) for d in _probe(tmp_path)] + ["--stage2", "--out", str(out)]) == 0

    text = out.read_text()
    for heading in ("## Q1", "## Q2", "## Q3", "## Q4", "## Rule version 2 against Stage 0.5",
                    "## Held-out reaction delays"):
        assert heading in text


@pytest.mark.parametrize("pair", [("--stage1", "--stage2"), ("--stage1b", "--stage2")])
def test_the_protocols_are_mutually_exclusive(tmp_path, pair):
    with pytest.raises(SystemExit):
        analyze.main([str(tmp_path), *pair, "--out", str(tmp_path / "x.md")])


@pytest.mark.parametrize("keep, missing", [((0, 1), "simulator rows of set A"),
                                           ((2, 3), "Gazebo rows")])
def test_missing_rows_are_named_and_the_rest_is_written(tmp_path, capsys, keep, missing):
    dirs = _probe(tmp_path)
    out = tmp_path / "stage2.md"

    assert analyze.main([str(dirs[k]) for k in keep] + ["--stage2", "--out", str(out)]) == 0

    assert missing in capsys.readouterr().err
    assert f"**Missing: {missing}" in out.read_text() and "## Q4" in out.read_text()
