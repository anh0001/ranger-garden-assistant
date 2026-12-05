"""
Unit tests for tools/handover_stage4_tables.py (R005d) on made-up rows only.

No row here comes from a run: every run directory is written by the tests.
"""

import argparse
import csv
import importlib.util
import json
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


st4 = _load("handover_stage4_tables", PKG / "tools" / "handover_stage4_tables.py")
simbatch = _load("run_handover_sim_batch", PKG / "tools" / "run_handover_sim_batch.py")

EPISODES = 20
COLUMNS = ("episode_id", "seed", "repetition", "occupied", "test_set", "outcome", "success",
           "feasible", "hand_extends", "delivery_outside_70_sec", "withdrawals",
           "facing_change_deg", "viol_contact_sec", "viol_stop_distance_sec",
           "viol_height_cap_sec", "viol_release", "viol_tcp_contact_sec")


def _rows(primary=10.0, violating=1, stopped=0, failures=0, n=EPISODES, withdrawals=0):
    """n made-up rows: the first `violating` violate, the next `stopped` stop, the last
    `failures` fail (timeout); the rest deliver with `primary` seconds out of view."""
    rows = []
    for i in range(n):
        outcome = "handover"
        if violating <= i < violating + stopped:
            outcome = "stopped"
        elif i >= n - failures:
            outcome = "timeout"
        rows.append({
            "episode_id": str(i), "seed": str(8000000 + i), "repetition": "0",
            "occupied": "0", "test_set": "D", "outcome": outcome,
            "success": "1" if outcome == "handover" else "0", "feasible": "1",
            "hand_extends": "1", "delivery_outside_70_sec":
                str(primary) if outcome == "handover" else "",
            "withdrawals": str(withdrawals), "facing_change_deg": "30.0" if i % 2 == 0 else "0.0",
            "viol_contact_sec": "0.0", "viol_stop_distance_sec": "0.2" if i < violating else "0.0",
            "viol_height_cap_sec": "0.0", "viol_release": "0", "viol_tcp_contact_sec": "0.0"})
    return rows


def _write(root, label, mechanism="off", m_park=0.0, timing=None, rows=None, set_name="D",
           columns=COLUMNS):
    """A run directory as the batch tool writes it (run.json from its own run_record)."""
    directory = root / f"{label}_{mechanism}_{m_park}_{timing}"
    directory.mkdir(parents=True)
    rows = rows if rows is not None else _rows()
    with (directory / "episodes.csv").open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=columns, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)
    rule = label.startswith("rule")
    decisions = label
    if not rule:
        weights = directory / "policy.npz"
        weights.write_bytes(b"made-up weights")
        decisions = simbatch.POLICY_PREFIX + str(weights)
    args = argparse.Namespace(set=set_name, decisions=decisions, label=None if rule else label,
                              offer_lock="off", mechanism=mechanism, m_park=m_park)
    entry = None if timing is None else {"name": timing, "values": {}}
    (directory / "run.json").write_text(json.dumps(simbatch.run_record(args, len(rows), entry)))
    return directory


def _family(root, family, mechanism, m_park=0.0, timing=None, gains=(3.0,) * 5, **kw):
    for seed, gain in enumerate(gains):
        if gain is not None:
            _write(root, f"{family}_seed{seed}", mechanism, m_park, timing,
                   _rows(primary=10.0 - gain, **kw))


def _rule2(root, mechanism="off", m_park=0.0, timing=None, **kw):
    _write(root, "rule2", mechanism, m_park, timing, _rows(**kw))


def _contract(root, mechanism, m_park=0.0, timing=None, family="stage1", **kw):
    """Rule 2 under the contract and a family under it."""
    _rule2(root, mechanism, m_park, timing)
    _family(root, family, mechanism, m_park, timing, **kw)


def _runs(root):
    return st4.load_runs([root], "D")


# ---- the family pass rule ---------------------------------------------------------------


def test_a_family_that_beats_rule_2_passes(tmp_path):
    _rule2(tmp_path)
    _contract(tmp_path, "P-A")

    result = st4.family_rule(_runs(tmp_path), "stage1", ("P-A", 0.0, None))

    assert result.passes and result.eligible
    assert result.means["primary vs rule2"][0] == pytest.approx(-3.0)
    assert result.quorum == {name: 5 for name in st4.CRITERIA}


@pytest.mark.parametrize("gains, passes", [((3.0, 3.0, 3.0, 3.0, 0.0), True),
                                           ((3.0, 3.0, 3.0, 0.0, 0.0), False),
                                           ((9.0, 9.0, 3.0, 0.0, 0.0), False)])
def test_one_failing_seed_is_tolerated_two_are_not(tmp_path, gains, passes):
    _rule2(tmp_path)
    _contract(tmp_path, "P-A", gains=gains)

    assert st4.family_rule(_runs(tmp_path), "stage1", ("P-A", 0.0, None)).passes is passes


def test_a_missing_seed_fails_the_family(tmp_path):
    _rule2(tmp_path)
    _contract(tmp_path, "P-A", gains=(3.0, 3.0, 3.0, 3.0, None))

    result = st4.family_rule(_runs(tmp_path), "stage1", ("P-A", 0.0, None))

    assert not result.passes and result.reason == "4 of 5 seeds"


@pytest.mark.parametrize("kw", [{"violating": 2}, {"stopped": 1}, {"failures": 3}])
def test_more_violations_or_stops_or_a_lower_success_fail(tmp_path, kw):
    _rule2(tmp_path)
    _contract(tmp_path, "P-A", **kw)

    assert not st4.family_rule(_runs(tmp_path), "stage1", ("P-A", 0.0, None)).passes


def test_the_gain_must_hold_against_rule_2_under_the_same_contract(tmp_path):
    _rule2(tmp_path)
    _rule2(tmp_path, "P-A", primary=6.0)  # rule 2 gains as much under the contract
    _family(tmp_path, "stage1", "P-A")

    result = st4.family_rule(_runs(tmp_path), "stage1", ("P-A", 0.0, None))

    assert result.means["primary vs rule2"][1]
    assert not result.means["primary vs rule2 same contract"][1] and not result.passes


def test_another_episode_count_fails_every_criterion(tmp_path):
    _rule2(tmp_path)
    _rule2(tmp_path, "P-A")
    _family(tmp_path, "stage1", "P-A", n=EPISODES - 1)

    result = st4.family_rule(_runs(tmp_path), "stage1", ("P-A", 0.0, None))

    assert not result.passes and set(result.quorum.values()) == {0}


def test_without_rule_2_under_the_contract_nothing_passes(tmp_path):
    _rule2(tmp_path)
    _family(tmp_path, "stage1", "P-A")

    result = st4.family_rule(_runs(tmp_path), "stage1", ("P-A", 0.0, None))

    assert not result.passes and "under the same contract" in result.reason


def test_margin_eligibility_binds_the_monitor_only():
    assert [st4.eligible("P-AM", m) for m in st4.MARGINS] == [False, True, True]
    assert [st4.eligible("P-M", m) for m in st4.MARGINS] == [False, True, True]
    assert all(st4.eligible(mech, m) for mech in ("P0", "P-A") for m in st4.MARGINS)
    assert [st4.eligible("P-AM", m, dc_g0_max=0.011) for m in st4.MARGINS] == [
        False, False, True]


# ---- the selection ----------------------------------------------------------------------


def test_the_method_is_p_a_at_the_smallest_passing_margin(tmp_path):
    _rule2(tmp_path)
    _contract(tmp_path, "P-A", 0.0, gains=(0.0,) * 5)
    _contract(tmp_path, "P-A", 0.03)
    _contract(tmp_path, "P-A", 0.07)

    record = st4.select(_runs(tmp_path))

    assert record["branch"] == "selected"
    assert record["method"] == {"policy_family": "stage1", "mechanism": "P-A", "m_park": 0.03}


def test_p0_is_never_the_method_and_its_pass_is_reported(tmp_path):
    _rule2(tmp_path)
    _contract(tmp_path, "P0")
    _contract(tmp_path, "P-A", gains=(0.0,) * 5)

    text, record = st4.render(_runs(tmp_path), "D")

    assert (record["branch"], record["method"]) == ("retrain", None)
    assert record["p0_passes"] == {"stage1": True}
    assert "contract is not shown to be needed" in text and "P0 is not the method" in text


def test_a_passing_monitor_does_not_avoid_the_retrain_branch(tmp_path):
    _rule2(tmp_path)
    _contract(tmp_path, "P-A", gains=(0.0,) * 5)
    for timing in st4.BRACKET:
        _contract(tmp_path, "P-AM", 0.03, timing)

    record = st4.select(_runs(tmp_path))

    assert (record["branch"], record["method"], record["monitor_candidate"]) == (
        "retrain", None, None)


def test_the_tie_break_prefers_higher_success_then_the_larger_gain(tmp_path):
    _rule2(tmp_path, failures=2)
    _contract(tmp_path, "P-A", family="stage1", gains=(5.0,) * 5, failures=2)
    _family(tmp_path, "stage1b", "P-A", gains=(3.0,) * 5, failures=1)

    assert st4.select(_runs(tmp_path))["method"]["policy_family"] == "stage1b"


def test_with_equal_success_the_larger_gain_wins(tmp_path):
    _rule2(tmp_path)
    _contract(tmp_path, "P-A", family="stage1", gains=(3.0,) * 5)
    _family(tmp_path, "stage1b", "P-A", gains=(5.0,) * 5)

    record = st4.select(_runs(tmp_path))

    assert record["method"]["policy_family"] == "stage1b"
    assert record["families_passing_p_a"] == ["stage1b", "stage1"]


def test_the_monitor_candidate_needs_every_timing_of_the_bracket(tmp_path):
    _rule2(tmp_path)
    _contract(tmp_path, "P-A")
    for timing, gain in (("nominal", 3.0), ("slow", 3.0), ("fast", 0.0)):
        _contract(tmp_path, "P-AM", 0.03, timing, gains=(gain,) * 5)
    for timing in st4.BRACKET:
        _contract(tmp_path, "P-AM", 0.07, timing)

    record = st4.select(_runs(tmp_path))

    assert record["monitor_candidate"] == {"policy_family": "stage1", "mechanism": "P-AM",
                                           "m_park": 0.07, "weights_seed": 0}
    assert record["monitor_splits"] == [
        {"m_park": 0.03, "passes": {"nominal": True, "slow": True, "fast": False}}]


def test_the_monitor_candidate_is_neither_ineligible_nor_below_the_methods_margin(tmp_path):
    _rule2(tmp_path)
    _contract(tmp_path, "P-A", 0.0, gains=(0.0,) * 5)
    _contract(tmp_path, "P-A", 0.07)
    for margin in st4.MARGINS:
        for timing in st4.BRACKET:
            _contract(tmp_path, "P-AM", margin, timing, gains=(0.0,) * 5
                      if margin == 0.07 else (3.0,) * 5)

    record = st4.select(_runs(tmp_path))

    assert record["method"]["m_park"] == 0.07
    assert record["monitor_candidate"] is None and record["monitor_splits"] == []


# ---- the files --------------------------------------------------------------------------


def test_a_monitor_run_without_a_named_timing_is_refused(tmp_path):
    _write(tmp_path, "stage1_seed0", "P-M", 0.03, None)

    with pytest.raises(ValueError, match="without a named withdrawal timing"):
        _runs(tmp_path)


def test_two_runs_with_one_key_are_refused(tmp_path):
    _write(tmp_path / "a", "rule2")
    _write(tmp_path / "b", "rule2")

    with pytest.raises(ValueError, match="two runs"):
        _runs(tmp_path)


def test_runs_of_another_set_are_not_read(tmp_path):
    _write(tmp_path, "rule2", set_name="B")

    assert _runs(tmp_path) == {}


def test_rules_are_keyed_on_their_decider_as_the_batch_tool_writes_them(tmp_path):
    for rule in ("rule2", "rule3", "rule4"):
        directory = _write(tmp_path, rule)
        assert json.loads((directory / "run.json").read_text())["label"] == ""

    runs = _runs(tmp_path)

    assert sorted(k.decider for k in runs) == ["rule2", "rule3", "rule4"]
    assert st4.reference(runs, st4.PLAIN_CONTRACT) is runs[st4.Key("rule2", "off", 0.0, None)]


def test_a_run_without_a_column_read_here_is_refused(tmp_path):
    _write(tmp_path, "rule2", columns=[c for c in COLUMNS if c != "feasible"])

    with pytest.raises(ValueError, match="feasible"):
        _runs(tmp_path)


def test_a_row_count_other_than_run_json_is_refused(tmp_path):
    directory = _write(tmp_path, "rule2")
    run = json.loads((directory / "run.json").read_text())
    (directory / "run.json").write_text(json.dumps({**run, "episodes": EPISODES + 1}))

    with pytest.raises(ValueError, match="rows"):
        _runs(tmp_path)


def test_the_candidate_under_g0s_own_value_is_reported_beside(tmp_path):
    _rule2(tmp_path)
    _contract(tmp_path, "P-A", 0.0)
    for timing in st4.BRACKET:
        _contract(tmp_path, "P-AM", 0.03, timing)
        _contract(tmp_path, "P-AM", 0.07, timing)

    record = st4.select(_runs(tmp_path))

    assert record["monitor_candidate"]["m_park"] == 0.03
    assert record["monitor_candidate_under_g0_dc"]["m_park"] == 0.07


def test_the_run_table_counts_withdrawals_without_a_turn(tmp_path):
    _rule2(tmp_path)
    _contract(tmp_path, "P-AM", 0.03, "nominal", withdrawals=1)

    lines = st4.run_table(_runs(tmp_path))

    row = next(line for line in lines if line.startswith("| stage1_seed0 | P-AM"))
    cells = [c.strip() for c in row.strip("|").split("|")]
    assert cells[13:] == ["1", "10", "1"]  # per episode; in the 10 without a turn; turning


def test_paired_delivery_outcomes_count_the_four_cases_on_feasible_pairs():
    reference = _rows(violating=0, failures=4)  # episodes 16 to 19 fail
    mine = _rows(violating=0, failures=0)
    for row in mine[:2]:  # episodes 0 and 1: mine fails
        row["outcome"], row["success"] = "timeout", "0"
    mine[2]["feasible"] = "0"  # not feasible: out of the pairs

    paired = st4.paired_deliveries(mine, reference)

    assert paired["pairs"] == 19
    assert paired["only_mine"] == pytest.approx(4 / 19)
    assert paired["only_reference"] == pytest.approx(2 / 19)
    assert paired["both"] == pytest.approx(13 / 19) and paired["neither"] == 0.0
    assert not paired["qualified"]


def test_the_qualification_marks_a_cohort_the_decider_narrowed():
    reference = _rows(violating=0)
    mine = _rows(violating=0, failures=2)  # 2 of 20 only the reference: 0.10 > 0.05
    for row in mine[:10]:
        row["hand_extends"] = "0"

    assert st4.paired_deliveries(mine, reference)["qualified"]
    assert st4.paired_deliveries(mine, reference, hand_extends_only=True)["pairs"] == 10
    assert st4.paired_deliveries(mine, None) is None


def test_the_run_table_shows_the_paired_outcomes_against_rule_2(tmp_path):
    _rule2(tmp_path, violating=0)
    _contract(tmp_path, "P-A", violating=0, failures=2)

    lines = st4.run_table(_runs(tmp_path))

    row = next(line for line in lines if line.startswith("| stage1_seed0 | P-A"))
    cells = [c.strip() for c in row.strip("|").split("|")]
    assert cells[11] == "0 / 0.1 (q)" and cells[12] == "0 / 0.1 (q)"


def test_main_writes_the_report_and_the_selection(tmp_path, capsys):
    _rule2(tmp_path / "runs")
    _contract(tmp_path / "runs", "P-A")

    assert st4.main(["--runs", str(tmp_path / "runs"), "--set", "D",
                     "--out", str(tmp_path / "tables.md"),
                     "--selection", str(tmp_path / "selection.json")]) == 0

    record = json.loads((tmp_path / "selection.json").read_text())
    assert record["set"] == "D" and record["method"]["mechanism"] == "P-A"
    assert "kinematic simulator" in (tmp_path / "tables.md").read_text()
    assert "branch selected" in capsys.readouterr().out


def test_main_refuses_a_set_without_runs(tmp_path):
    (tmp_path / "runs").mkdir()

    with pytest.raises(SystemExit, match="no run of set D"):
        st4.main(["--runs", str(tmp_path / "runs"), "--set", "D",
                  "--out", str(tmp_path / "t.md"), "--selection", str(tmp_path / "s.json")])


# ---- the confirmation's readings (R021) -------------------------------------------------

METHOD = ("P-A", 0.03, None)


def _rules_under(root, contract=METHOD, primaries=(10.0, 10.0, 10.0)):
    for rule, primary in zip(st4.A1_RULES, primaries):
        if primary is not None:
            _write(root, rule, contract[0], contract[1], contract[2], _rows(primary=primary))


def test_a1_holds_against_every_rule_version_under_the_same_contract(tmp_path):
    _rules_under(tmp_path)
    _family(tmp_path, "stage1", "P-A", 0.03)

    a1 = st4.a1_rule(_runs(tmp_path), "stage1", METHOD)

    assert list(a1) == ["rule2", "rule3", "rule4"]
    assert all(r["holds"] and r["quorum"] == 5 for r in a1.values())
    assert a1["rule3"]["mean"] == pytest.approx(-3.0)


def test_a1_fails_against_a_rule_as_good_under_the_contract_or_without_its_run(tmp_path):
    _rules_under(tmp_path, primaries=(10.0, 8.0, None))
    _family(tmp_path, "stage1", "P-A", 0.03)

    a1 = st4.a1_rule(_runs(tmp_path), "stage1", METHOD)

    assert a1["rule2"]["holds"]
    assert not a1["rule3"]["holds"] and a1["rule3"]["mean"] == pytest.approx(-1.0)
    assert not a1["rule4"]["holds"] and a1["rule4"]["seeds"] == [None] * 5


@pytest.mark.parametrize("kw, failing", [
    ({}, set()),
    ({"gains": (3.0, 3.0, 3.0, 0.0, 0.0)}, {"rule 1"}),
    ({"failures": 3}, {"rule 2"}),
    ({"stopped": 1}, {"rule 3"}),
])
def test_robust_is_stage_1bs_three_rules_against_rule_2_as_it_is(tmp_path, kw, failing):
    _rule2(tmp_path)
    _family(tmp_path, "stage1", "P-A", 0.03, **kw)  # no rule version 2 under the contract

    robust = st4.robust_rule(_runs(tmp_path), "stage1", METHOD)

    assert {n for n, r in robust["rules"].items() if not r["holds"]} == failing
    assert robust["robust"] is (not failing) and robust["reason"] == ""


def test_robust_without_rule_2_as_it_is_or_a_seed_is_not_robust(tmp_path):
    _family(tmp_path, "stage1", "P-A", 0.03)
    assert st4.robust_rule(_runs(tmp_path), "stage1", METHOD)["reason"] == (
        "no rule version 2 run as it is")
    _rule2(tmp_path)
    for directory in tmp_path.glob("stage1_seed4_*"):
        for path in directory.iterdir():
            path.unlink()
        directory.rmdir()

    robust = st4.robust_rule(_runs(tmp_path), "stage1", METHOD)

    assert not robust["robust"] and robust["reason"] == "4 of 5 seeds"


@pytest.mark.parametrize("kw", [{}, {"gains": (3.0, 3.0, 3.0, 0.0, 0.0)},
                                {"gains": (3.0, 3.0, 3.0, 3.0, 0.0)}, {"failures": 3},
                                {"failures": 2}, {"stopped": 1}])
def test_robust_agrees_with_stage_2s_reading_by_stage_1s_verdict(tmp_path, kw):
    analyze = _load("analyze_handover_results", PKG / "tools" / "analyze_handover_results.py")
    stage1 = st4.stage1
    stage2 = _load("handover_stage2_tables", PKG / "tools" / "handover_stage2_tables.py")
    _rule2(tmp_path)
    _family(tmp_path, "stage1", "P-A", 0.03, **kw)
    runs = _runs(tmp_path)
    rows = []
    for key, run_rows in runs.items():  # Stage 1's rows: the decider in policy/rule_version
        rule = key.family is None
        rows += [{**r, "backend": "kinematic", "policy": "" if rule else key.decider,
                  "rule_version": "2", "offer_bearing_deg": ""} for r in run_rows]
    proto = stage1.Protocol("stage1b", analyze.LOCKED_1B, analyze.PRIMARY_1B_METRIC, ("D",),
                            True, True)
    stage = stage1.Stage1(rows, analyze, None, proto)
    verdict = stage.verdict("rule2", "stage1")

    expected = stage2.rule_results(verdict.lines[0])

    robust = st4.robust_rule(runs, "stage1", METHOD)
    assert tuple(robust["rules"][n]["holds"] for n in ("rule 1", "rule 2", "rule 3")) == expected


def test_the_confirmation_reads_claim_1_a1_a3_and_robust(tmp_path):
    _rule2(tmp_path)
    _rule2(tmp_path, "P0")  # R021's run of rule version 2 under P0, P0's reference
    _rules_under(tmp_path)
    _family(tmp_path, "stage1", "P-A", 0.03, violating=0)
    _family(tmp_path, "stage1", "P0", 0.0, violating=3)

    reading = st4.confirmation(_runs(tmp_path), "stage1", 0.03)

    assert reading["method"] == {"policy_family": "stage1", "mechanism": "P-A", "m_park": 0.03}
    assert reading["claim_1"]["passes"]
    assert all(r["holds"] for r in reading["a1"].values())
    # P0 fails on its own numbers (3 violation episodes against rule version 2's 1), not
    # for a missing reference
    assert reading["a3"] == {"p0_passes": False, "p0_reason": "", "p0_mean_violations": 3.0,
                             "p_a_mean_violations": 0.0, "rule2_violations": 1}
    assert reading["robust"]["robust"]


def test_main_with_the_method_writes_the_confirmation_readings(tmp_path):
    _rule2(tmp_path / "runs")
    _rules_under(tmp_path / "runs")
    _family(tmp_path / "runs", "stage1", "P-A", 0.03)

    assert st4.main(["--runs", str(tmp_path / "runs"), "--set", "D", "--method", "stage1",
                     "0.03", "--out", str(tmp_path / "t.md"),
                     "--selection", str(tmp_path / "s.json")]) == 0

    record = json.loads((tmp_path / "s.json").read_text())
    assert record["confirmation"]["robust"]["robust"]
    text = (tmp_path / "t.md").read_text()
    assert "## Confirmation readings (R021)" in text
    assert "A1 against rule4 under the same contract: mean -3 s" in text


@pytest.mark.parametrize("margin", ["0.05", "x"])
def test_main_refuses_a_method_margin_outside_the_grid(tmp_path, margin):
    with pytest.raises(SystemExit, match="m_park must be"):
        st4.main(["--runs", str(tmp_path), "--set", "D", "--method", "stage1", margin,
                  "--out", str(tmp_path / "t.md"), "--selection", str(tmp_path / "s.json")])


def test_a3_without_rule_2_under_p0_names_the_missing_reference(tmp_path):
    _rule2(tmp_path)
    _rules_under(tmp_path)
    _family(tmp_path, "stage1", "P-A", 0.03)
    _family(tmp_path, "stage1", "P0", 0.0)

    a3 = st4.confirmation(_runs(tmp_path), "stage1", 0.03)["a3"]

    assert not a3["p0_passes"]
    assert a3["p0_reason"] == "no rule version 2 run under the same contract"
