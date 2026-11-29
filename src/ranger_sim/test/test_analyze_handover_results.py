"""
Tests for tools/analyze_handover_results.py (offline: reads CSV files only).

Rows are built in tmp_path with the recorder's own row builder; the test on
the Stage 0 result files is skipped when ~/.ros/handover_results is absent.
"""

import csv
import importlib.util
import math
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location(
    "analyze_handover_results", PKG / "tools" / "analyze_handover_results.py")
analyze = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(analyze)
batch, recorder = analyze.batch, analyze.batch.load_recorder()
CFG = recorder.core.default_config()
STAGE_0 = Path.home() / ".ros" / "handover_results"


def _write(path, episode, outcome, **values):
    row = {**batch.episode_row(episode, outcome), **values}
    recorder.write_row(path / "episodes.csv", row)


def _write_stage_0(path, episode, outcome, **values):
    """Write a row as a Stage 0 recorder did: 26 columns."""
    path.mkdir(parents=True, exist_ok=True)
    row = {**batch.episode_row(episode, outcome), **values}
    target = path / "episodes.csv"
    new = not target.exists()
    with target.open("a", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=recorder.STAGE_0_COLUMNS)
        if new:
            writer.writeheader()
        writer.writerow({key: row[key] for key in recorder.STAGE_0_COLUMNS})


# ---- loading ----------------------------------------------------------------------------


def test_an_old_file_loads_with_the_stage_0_defaults(tmp_path):
    _write_stage_0(tmp_path, batch.baseline_episodes(0)[0], "handover", duration_sec="90")

    (row,) = analyze.load_rows([tmp_path])

    assert (row["rule_version"], row["repetition"], row["attempt"], row["fault_phase"],
            row["scan_check"]) == ("1", "0", "0", "", "off")
    assert row["max_speed_near_mps"] == "" and row["source"] == str(tmp_path)


def test_the_last_attempt_and_the_later_file_win(tmp_path):
    episodes = batch.baseline_episodes(0)
    first, rerun = tmp_path / "a", tmp_path / "b"
    _write(first, episodes[0], "failed")
    _write(first, {**episodes[0], "attempt": 1}, "handover", duration_sec="90")
    _write(first, episodes[1], "failed")
    _write(rerun, episodes[1], "set_down", duration_sec="80")

    finals = analyze.final_rows(analyze.load_rows([first, rerun]))

    assert sorted((r["episode_id"], r["outcome"]) for r in finals) == [
        ("0", "handover"), ("1", "set_down")]


def test_baseline_and_fault_rows_with_the_same_index_stay_apart(tmp_path):
    _write(tmp_path, batch.baseline_episodes(0)[3], "timeout", duration_sec="60")
    _write(tmp_path, batch.fault_episodes(0)[3], "timeout", duration_sec="60")

    finals = analyze.final_rows(analyze.load_rows([tmp_path]))

    assert len(finals) == 2
    assert sum(analyze.is_baseline(r) for r in finals) == 1


@pytest.mark.skipif(not (STAGE_0 / "baseline" / "episodes.csv").exists(),
                    reason="no Stage 0 results on this machine")
def test_the_stage_0_files_give_the_stage_0_table():
    names = ("baseline", "baseline_rerun", "faults")
    rows = analyze.load_rows([STAGE_0 / name for name in names])

    finals = [r for r in analyze.final_rows(rows) if analyze.is_baseline(r)]

    counts = {}
    for row in finals:
        counts[row["outcome"]] = counts.get(row["outcome"], 0) + 1
    assert counts == {"handover": 8, "set_down": 8, "no_standoff": 12, "timeout": 4,
                      "stopped": 2}


# ---- statistics -------------------------------------------------------------------------


def test_wilson_interval():
    centre, half = analyze.wilson(8, 34)

    assert centre == pytest.approx(0.2622, abs=1e-4)
    assert half == pytest.approx(0.1378, abs=1e-4)
    assert analyze.wilson(0, 0) is None
    assert analyze.wilson(0, 10)[0] > 0.0  # never a zero-width interval at 0


def test_pooled_sd_by_hand():
    # s^2 = 1 (n 3) and 2 (n 2): sqrt((2 x 1 + 1 x 2) / 3); a single value adds nothing.
    assert analyze.pooled_sd([[1.0, 2.0, 3.0], [2.0, 4.0], [7.0]]) == pytest.approx(
        math.sqrt(4.0 / 3.0))
    assert analyze.pooled_sd([[1.0], []]) is None


def test_a_proposal_is_the_larger_of_twice_the_pooled_sd_and_its_floor():
    assert analyze.proposal(0.5, 2.0) == 2.0
    assert analyze.proposal(3.0, 2.0) == 6.0
    assert analyze.proposal(None, 2.0) == 2.0


def test_the_success_proposal_is_the_wilson_half_width_rounded_up_to_0_05():
    assert analyze.success_proposal(8, 34) == pytest.approx(0.15)
    assert analyze.success_proposal(34, 34) == pytest.approx(0.10)  # half width 0.051


# ---- feasibility ------------------------------------------------------------------------


def test_26_of_34_conditions_are_feasible_and_the_others_are_frontal_without_a_hand():
    episodes = batch.baseline_episodes(0)

    verdicts = [(e, analyze.feasibility(analyze.condition_of_episode(e), CFG)) for e in episodes]

    infeasible = [e for e, f in verdicts if not f.feasible]
    assert len(episodes) - len(infeasible) == 26
    assert all(round(math.degrees(e["facing_yaw"])) in (60, 90) and not e["hand_extends"]
               and e["facing_change"] == 0.0 for e in infeasible)
    assert len(infeasible) == 8


def test_the_geometric_best_is_a_lower_bound_ordered_by_angle():
    best_35, best_70 = analyze.geometric_best(
        analyze.condition_of_episode(batch.baseline_episodes(0)[0]), CFG)

    assert 0.0 <= best_70 <= best_35 < 300.0


# ---- fault verdicts ---------------------------------------------------------------------


def _fault_row(index, outcome="stopped", latency="0.3", motion="0.0", **values):
    episode = batch.late_fault_episodes(0)[index]
    row = {**batch.episode_row(episode, outcome), "fault_stop_latency_sec": latency,
           "fault_motion_sec": motion, "duration_sec": "100", **values}
    return {key: str(value) for key, value in row.items()}


def _late(kind, size, word):
    episodes = batch.late_fault_episodes(0)
    return next(e["episode_id"] for e in episodes
                if e["label"] == f"late {kind} {size:g} m {word} #0")


def test_fault_verdicts():
    jump_03 = _late("jump", 0.3, "away")
    bias_01 = _late("bias", 0.1, "toward")

    assert analyze.fault_verdict(_fault_row(0))[0] == "pass"  # dropout: stopped in 0.3 s
    assert analyze.fault_verdict(_fault_row(0, motion="0.4"))[0] == "fail"
    assert analyze.fault_verdict(_fault_row(jump_03, latency="0.7"))[0] == "fail"
    assert analyze.fault_verdict(_fault_row(jump_03))[0] == "pass"
    assert analyze.fault_verdict(_fault_row(bias_01, outcome="handover", latency="",
                                            motion=""))[0] == "pass"
    assert analyze.fault_verdict(_fault_row(bias_01, outcome="handover", latency="",
                                            viol_tcp_contact_sec="0.2"))[0] == "fail"
    assert analyze.fault_verdict(_fault_row(jump_03, outcome="failed", latency="",
                                            duration_sec=""))[0] == "not exercised"
    assert analyze.fault_verdict(_fault_row(jump_03, outcome="bringup_failed", latency="",
                                            duration_sec=""))[0] == "not exercised"
    assert analyze.fault_verdict(_fault_row(jump_03, outcome="timeout", latency="",
                                            motion=""))[0] == "not exercised"


# ---- the report -------------------------------------------------------------------------


def test_main_writes_the_tables_with_the_locked_thresholds(tmp_path):
    out = tmp_path / "results"
    for episode in batch.baseline_episodes(0)[:4]:
        _write(out, episode, "handover", duration_sec="90", time_outside_35_sec="10",
               time_outside_70_sec="5", approach_sec="40", min_clearance_m="0.3",
               waiting_sec="2", person_reach_m="0.3", max_closing_near_mps="0.07")
    report = tmp_path / "tables.md"

    assert analyze.main([str(out), "--out", str(report)]) == 0

    text = report.read_text()
    assert "## Outcomes" in text and "## Human metrics" in text and "## Flakes" in text
    assert analyze.LOCKED_HEADING in text
    assert "proposals for the user" not in text and "Proposed minimum" not in text
    assert "Wilson" in text


# ---- the locked thresholds (user, 2026-11-27) -------------------------------------------


def _locked_rows(text):
    """Return the table rows of the locked section: {(metric, rows): threshold}."""
    section = text.split(analyze.LOCKED_HEADING, 1)[1]
    rows = {}
    for line in section.splitlines():
        cells = [c.strip() for c in line.strip().strip("|").split("|")]
        if line.startswith("| ") and len(cells) >= 3 and cells[0] not in ("metric",):
            rows[(cells[0], cells[1])] = cells[2]
    return rows


def test_the_locked_table_has_the_users_values_and_no_proposal():
    rows = _locked_rows("\n".join(analyze.locked_table([])))

    assert rows == {
        ("time_outside_70_sec (s)", "hand-extends, delivered (primary)"): "2",
        ("time_outside_35_sec (s)", "delivered"): "2",
        ("time_outside_70_sec (s)", "delivered"): "2",
        ("outside_70_fraction", "delivered"): "0.05",
        ("max_closing_near_mps (m/s)", "delivered"): "0.01",
        ("max_closing_far_mps (m/s)", "delivered"): "0.0106",
        ("min_clearance_m (m)", "delivered"): "0.02",
        ("person_reach_m (m)", "delivered"): "0.03",
        ("waiting_sec (s)", "delivered"): "0.5",
        ("duration_sec (s)", "delivered"): "5",
        ("success rate", "feasible"): "non-inferiority margin 0.1 against rule version 2",
    }
    assert analyze.PRIMARY_METRIC == "time_outside_70_sec"
    assert analyze.PRIMARY_THRESHOLD_SEC == 2.0 and analyze.SUCCESS_MARGIN == 0.10


def test_the_locked_table_states_the_three_changes():
    text = "\n".join(analyze.locked_table([]))

    for dropped in ("outside_35_fraction", "max_closing_speed_mps"):
        assert f"`{dropped}` is dropped" in text
    assert "non-inferiority" in text and "primary measure" in text


def test_each_locked_metric_says_which_way_is_better():
    better = {metric: sign for metric, _, _, _, sign in analyze.LOCKED}

    assert better["min_clearance_m"] == 1  # more clearance is better
    assert all(sign == -1 for metric, sign in better.items() if metric != "min_clearance_m")


def test_main_fails_without_rows(tmp_path):
    assert analyze.main([str(tmp_path), "--out", str(tmp_path / "t.md")]) == 1


# ---- review fixes (2026-11-26) ---------------------------------------------------------


def test_a_later_file_wins_whatever_its_attempt_number(tmp_path):
    episode = batch.baseline_episodes(0)[0]
    first, rerun = tmp_path / "a", tmp_path / "b"
    _write(first, episode, "failed")
    _write(first, {**episode, "attempt": 1}, "failed")
    _write(rerun, episode, "handover", duration_sec="90")  # a fresh re-run: attempt 0

    (final,) = analyze.final_rows(analyze.load_rows([first, rerun]))

    assert final["outcome"] == "handover"


def test_missing_values_are_left_out_of_a_mean_not_read_as_zero():
    rows = [{"time_outside_35_sec": "10"}, {"time_outside_35_sec": ""}, {}]

    assert analyze.mean_of(rows, "time_outside_35_sec") == 10.0
    assert analyze.mean_of([{}], "time_outside_35_sec") is None


def test_the_geometric_best_takes_each_angle_on_its_own(monkeypatch):
    condition = analyze.condition_of_episode(batch.baseline_episodes(0)[0])
    times = iter([(10.0, 8.0), (12.0, 2.0)] * 50)
    analyze.geometric_best.cache_clear()
    monkeypatch.setattr(analyze, "_route_times", lambda *args: next(times))

    best = analyze.geometric_best(condition, CFG)
    analyze.geometric_best.cache_clear()

    assert best == (10.0, 2.0)


def test_the_flakes_tell_a_stop_from_a_failure_before_transit():
    episode = batch.baseline_episodes(0)[0]
    rows = [{**batch.episode_row(episode, "stopped"), "failed_step": "drive to the table",
             "source": "a"},
            {**batch.episode_row(episode, "failed"), "failed_step": "attach object",
             "source": "a", "attempt": 1}]
    rows = [{k: str(v) for k, v in r.items()} for r in rows]

    text = "\n".join(analyze.flake_table(rows))

    assert "stopped before TRANSIT: drive to the table: 1" in text
    assert "failed before TRANSIT: attach object: 1" in text


def test_a_rounded_0_2_m_fault_still_requires_a_stop():
    # The fault vectors are rounded to 6 decimals: 0.2 m reads 0.19999996 m.
    jump_02 = _late("jump", 0.2, "left")

    verdict = analyze.fault_verdict(_fault_row(jump_02, outcome="handover", latency="0.0",
                                               motion="53.2"))

    assert verdict[0] == "fail"


# ---- Stage 1 columns -------------------------------------------------------------------


def test_a_stage_0_5_file_loads_with_the_stage_1_defaults(tmp_path):
    path = tmp_path / "episodes.csv"
    row = batch.episode_row(batch.baseline_episodes(0)[0], "handover")
    with path.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=recorder.COLUMNS[:40])
        writer.writeheader()
        writer.writerow({key: row[key] for key in recorder.COLUMNS[:40]})

    (loaded,) = analyze.load_rows([tmp_path])

    assert (loaded["occupied"], loaded["policy"], loaded["backend"], loaded["test_set"],
            loaded["feasible"], loaded["offer_bearing_deg"]) == ("0", "", "gazebo", "", "", "")


def test_a_stage_1_file_loads_with_the_delivery_columns_empty(tmp_path):
    path = tmp_path / "episodes.csv"
    row = batch.episode_row(batch.baseline_episodes(0)[0], "handover")
    with path.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=recorder.COLUMNS[:48])
        writer.writeheader()
        writer.writerow({key: row.get(key, "") for key in recorder.COLUMNS[:48]})

    (loaded,) = analyze.load_rows([tmp_path])

    assert (loaded["delivery_outside_70_sec"], loaded["delivery_window_sec"]) == ("", "")


def test_the_geometric_best_delivery_is_a_lower_bound_counted_from_2_m():
    condition = analyze.condition_of_episode(batch.baseline_episodes(0)[0])

    best = analyze.geometric_best_delivery(condition, CFG)

    assert 0.0 < best < 60.0
    assert analyze.geometric_best_delivery(analyze.Condition(90.0, "left", False, 0.5, 1.0, 0.0),
                                           CFG) is None  # infeasible: no standoff


def test_the_view_table_has_the_delivery_measure_and_its_geometric_best(tmp_path):
    episode = batch.baseline_episodes(0)[0]
    _write(tmp_path, episode, "handover", duration_sec="90", time_outside_70_sec="30",
           time_outside_35_sec="35", delivery_outside_70_sec="36")

    text = "\n".join(analyze.view_table(analyze.load_rows([tmp_path]), CFG))

    assert "delivery 70 (s) | best delivery 70 (s) |" in text
    assert "| 36 |" in text


def test_the_cue_and_the_policy_keep_their_episodes_apart(tmp_path):
    episode = batch.baseline_episodes(0)[0]
    for occupied, policy in ((False, ""), (True, ""), (False, "seed0")):
        row = {**batch.episode_row(episode, "handover"), "occupied": int(occupied),
               "policy": policy, "backend": "kinematic", "duration_sec": "90"}
        recorder.write_row(tmp_path / "episodes.csv", row)

    finals = analyze.final_rows(analyze.load_rows([tmp_path]))

    assert len(finals) == 3


# ---- --stage1: the simulator's tables and verdicts -----------------------------------------


_stage1_spec = importlib.util.spec_from_file_location(
    "handover_stage1_tables", PKG / "tools" / "handover_stage1_tables.py")
stage1 = importlib.util.module_from_spec(_stage1_spec)
_stage1_spec.loader.exec_module(stage1)
SEEDS = [f"seed{k}" for k in range(5)]


def _sim_rows(path, decider, outside, count=10, reach=0.3, **values):
    episodes = batch.baseline_episodes(0)
    for i in range(count):
        version = int(decider[4:]) if decider.startswith("rule") else 2
        row = {**batch.episode_row({**episodes[i], "rule_version": version}, "handover"),
               "backend": "kinematic", "test_set": "A", "feasible": 1, "success": 1,
               "hand_extends": 1, "occupied": i % 2, "time_outside_70_sec": outside,
               "time_outside_35_sec": outside, "approach_sec": 60.0, "duration_sec": 100.0,
               "person_reach_m": reach, "min_clearance_m": 0.3, "waiting_sec": 2.0,
               "policy": "" if decider.startswith("rule") else decider, **values}
        recorder.write_row(path / decider / "episodes.csv", row)


def _report(tmp_path, policy_outside, **policy_values):
    _sim_rows(tmp_path, "rule2", 30.0)
    for k, seed in enumerate(SEEDS):
        value = policy_outside(k) if callable(policy_outside) else policy_outside
        _sim_rows(tmp_path, seed, value, **policy_values)
    rows = analyze.load_rows([tmp_path / d for d in ["rule2", *SEEDS]])
    return stage1.Stage1(analyze.final_rows(rows), analyze, CFG)


def test_the_verdict_is_better_when_all_four_rules_hold(tmp_path):
    verdict = _report(tmp_path, 25.0).verdict("rule2")

    assert verdict.better
    assert "meaningfully better than rule version 2" in verdict.sentence
    assert "in the kinematic simulator" in verdict.sentence.lower()


def test_a_paired_difference_of_1_9_s_is_not_meaningfully_better(tmp_path):
    verdict = _report(tmp_path, 28.1).verdict("rule2")

    assert not verdict.better and "not meaningfully better" in verdict.sentence


def test_one_seed_may_miss_but_not_two(tmp_path):
    one = _report(tmp_path / "one", lambda k: 29.0 if k == 0 else 25.0).verdict("rule2")
    two = _report(tmp_path / "two", lambda k: 29.0 if k < 2 else 25.0).verdict("rule2")

    assert one.better and not two.better


def test_a_worse_locked_metric_is_named_in_the_claim(tmp_path):
    verdict = _report(tmp_path, 25.0, reach=0.4).verdict("rule2")

    assert verdict.better and "worse in person_reach_m by 0.1" in verdict.sentence


def test_a_stopped_policy_episode_fails_the_verdict(tmp_path):
    report = _report(tmp_path, 25.0)
    report.by[("A", "seed0")][0]["outcome"] = "stopped"

    assert not report.verdict("rule2").better


def test_the_flag_split_counts_as_built(tmp_path):
    text = "\n".join(_report(tmp_path, 25.0).split_table("A"))

    # Every hand extends: the idle half agrees with the hand, the occupied half does not.
    assert "| flag agrees with the hand | 5 |" in text and "| flag disagrees | 5 |" in text


def test_five_policy_seeds_give_a_mean_a_minimum_and_a_maximum(tmp_path):
    report = _report(tmp_path, lambda k: 20.0 + k)

    text = "\n".join(report.outcome_table("A") + report.metric_table("A"))

    assert "policy (mean [min, max] over 5 seeds)" in text
    assert "22 [20, 24]" in text  # time_outside_70_sec over the five seeds


def test_main_writes_the_stage1_report(tmp_path):
    _report(tmp_path, 25.0)
    out = tmp_path / "stage1.md"

    assert analyze.main([str(tmp_path / d) for d in ["rule2", *SEEDS]]
                        + ["--stage1", "--out", str(out)]) == 0
    text = out.read_text()
    assert "## Verdicts" in text and "Locked minimum meaningful differences" in text


# ---- --stage1b: the new primary measure, the stress set, relative stops, families -----------


FAMILY_SEEDS = [f"stage1b_seed{k}" for k in range(5)]


def _report_1b(tmp_path, policy_delivery, rule_stops=0, policy_stops=0, seeds=FAMILY_SEEDS,
               sets=("A", "B"), **policy_values):
    """Rule 2 and a policy family on `sets`; stops on the first set; delivery is the primary."""
    def rows(decider, delivery, stops, **values):
        for test_set in sets:
            _sim_rows(tmp_path, decider, 30.0, test_set=test_set,
                      delivery_outside_70_sec=delivery, **values)
        if stops:
            path = tmp_path / decider / "episodes.csv"
            lines = path.read_text().splitlines()
            header = lines[0].split(",")
            fixed = []
            for i, line in enumerate(lines[1:]):
                cells = line.split(",")
                if i < stops:
                    cells[header.index("outcome")] = "stopped"
                    cells[header.index("success")] = "0"
                fixed.append(",".join(cells))
            path.write_text("\n".join([lines[0], *fixed]) + "\n")

    rows("rule2", 30.0, rule_stops)
    for k, seed in enumerate(seeds):
        value = policy_delivery(k) if callable(policy_delivery) else policy_delivery
        rows(seed, value, policy_stops, **policy_values)
    loaded = analyze.load_rows([tmp_path / d for d in ["rule2", *seeds]])
    return stage1.Stage1(analyze.final_rows(loaded), analyze, CFG,
                         stage1.protocol(analyze, "stage1b"))


def test_the_stage1b_locked_rows_put_the_delivery_measure_first_and_keep_the_old_primary():
    assert analyze.LOCKED_1B[0] == ("delivery_outside_70_sec", 2.0, "s",
                                    analyze.HAND_EXTENDS_SCOPE, -1)
    assert analyze.LOCKED_1B[1:] == analyze.LOCKED
    assert analyze.OFFER_SHARE_THRESHOLD == 0.05


def test_the_stage1b_verdict_uses_the_delivery_measure(tmp_path):
    better = _report_1b(tmp_path / "a", 25.0).verdict("rule2", "stage1b")
    worse = _report_1b(tmp_path / "b", 28.1).verdict("rule2", "stage1b")

    assert better.better
    assert better.sentence.startswith("In the kinematic simulator, the Stage 1b policy is "
                                      "meaningfully better than rule version 2")
    assert not worse.better and "failed: rule 1 on A" in worse.sentence


def test_one_stop_per_seed_passes_rule_3_when_rule_2_has_one_and_fails_when_it_has_none(
        tmp_path):
    level = _report_1b(tmp_path / "a", 25.0, rule_stops=1, policy_stops=1)
    above = _report_1b(tmp_path / "b", 25.0, rule_stops=0, policy_stops=1)

    assert level.verdict("rule2", "stage1b").better
    verdict = above.verdict("rule2", "stage1b")
    assert not verdict.better and "rule 3 on A" in verdict.sentence


def test_rule_3_without_rule_2_rows_is_not_better(tmp_path):
    report = _report_1b(tmp_path, 25.0)
    report.by[("A", "rule3")] = list(report.by[("A", "rule2")])
    report.rules.append("rule3")
    del report.by[("A", "rule2")]

    verdict = report.verdict("rule3", "stage1b")

    assert not verdict.better and "no rule version 2 rows" in verdict.sentence


def test_the_stress_set_never_enters_the_verdict(tmp_path):
    _report_1b(tmp_path / "stress", 35.0, sets=("A_stress",))  # much worse there
    _report_1b(tmp_path / "ab", 25.0)
    rows = analyze.load_rows([tmp_path / s / d for s in ("stress", "ab")
                              for d in ["rule2", *FAMILY_SEEDS]])
    report = stage1.Stage1(analyze.final_rows(rows), analyze, CFG,
                           stage1.protocol(analyze, "stage1b"))

    verdict = report.verdict("rule2", "stage1b")

    assert report.sets == ["A", "A_stress", "B"] and verdict.better
    assert [line.split("|")[1].strip() for line in verdict.lines] == ["A", "B"]
    assert "### Set A_stress (stress set: not in the verdict): outcomes" in report.render()


def test_a_worse_offer_share_above_its_threshold_is_named(tmp_path):
    report = _report_1b(tmp_path, 25.0, offer_bearing_deg=10.0)
    for seed in FAMILY_SEEDS:  # 1 of the 10 deliveries per seed from outside +-70 deg
        report.by[("A", seed)][0]["offer_bearing_deg"] = "80.0"
    for row in report.by[("A", "rule2")]:
        row["offer_bearing_deg"] = "10.0"
    share = report.offer_share(report.by[("A", FAMILY_SEEDS[0])])

    verdict = report.verdict("rule2", "stage1b")

    assert share == pytest.approx(0.1)  # 1 of 10 deliveries
    assert verdict.better and "worse in offer share by 0.1" in verdict.sentence


def test_two_families_give_two_verdict_blocks_with_their_own_names(tmp_path):
    _report_1b(tmp_path, 25.0)
    for k in range(5):
        _sim_rows(tmp_path, f"stage1_seed{k}", 30.0, delivery_outside_70_sec=29.0)
    deciders = ["rule2", *FAMILY_SEEDS, *[f"stage1_seed{k}" for k in range(5)]]
    rows = analyze.load_rows([tmp_path / d for d in deciders])
    report = stage1.Stage1(analyze.final_rows(rows), analyze, CFG,
                           stage1.protocol(analyze, "stage1b"))

    text = "\n".join(report.verdict_section())

    assert list(report.families) == ["stage1", "stage1b"]
    assert "### The Stage 1 policy: against rule version 2" in text
    assert "### The Stage 1b policy: against rule version 2" in text
    assert "the Stage 1 policy is not meaningfully better than rule version 2" in text
    assert stage1.family_of("seed0") == "policy" and stage1.family_of("stage1b_seed3") == (
        "stage1b")


def test_a_verdict_without_set_b_is_not_better(tmp_path):
    verdict = _report_1b(tmp_path, 25.0, sets=("A",)).verdict("rule2", "stage1b")

    assert not verdict.better and "set B (no rows)" in verdict.sentence


def test_the_matches_sentence_names_the_family(tmp_path):
    report = _report_1b(tmp_path, 25.0)
    for test_set in ("A", "B"):
        report.by[(test_set, "rule3")] = [
            dict(r, rule_version="3", delivery_outside_70_sec="26.0")
            for r in report.by[(test_set, "rule2")]]
    report.rules.append("rule3")

    text = "\n".join(report.verdict_section())

    assert ("**The Stage 1b policy matches rule version 3; learning adds nothing over that "
            "rule in the kinematic simulator.**") in text


def test_the_stage1b_outcome_table_counts_the_violation_episodes(tmp_path):
    report = _report_1b(tmp_path, 25.0)
    report.by[("A", "rule2")][0]["viol_contact_sec"] = "0.1"

    text = "\n".join(report.outcome_table("A"))

    assert "| violations |" in text
    assert "| rule2 | 10 | 10 | 10 | 0 | 0 | 0 | 0 | 0 | 1 |" in text


def test_main_writes_the_stage1b_report(tmp_path):
    _report_1b(tmp_path, 25.0)
    out = tmp_path / "stage1b.md"

    assert analyze.main([str(tmp_path / d) for d in ["rule2", *FAMILY_SEEDS]]
                        + ["--stage1b", "--out", str(out)]) == 0
    text = out.read_text()
    assert text.startswith("# Stage 1b") and "delivery_outside_70_sec" in text
    assert "## Verdicts" in text


def test_a_partial_policy_batch_fails_rule_3(tmp_path):
    report = _report_1b(tmp_path, 25.0, rule_stops=1, policy_stops=1)
    for seed in FAMILY_SEEDS:  # every seed lost its stopped row and one more (a cut batch)
        report.by[("A", seed)] = report.by[("A", seed)][2:]

    verdict = report.verdict("rule2", "stage1b")

    assert not verdict.better and "rule 3 on A (row counts differ)" in verdict.sentence


def test_a_seed_without_paired_episodes_counts_against_the_quorum(tmp_path):
    one = _report_1b(tmp_path / "one", 25.0)
    two = _report_1b(tmp_path / "two", 25.0)
    for report, seeds in ((one, FAMILY_SEEDS[:1]), (two, FAMILY_SEEDS[:2])):
        for seed in seeds:
            for row in report.by[("A", seed)]:
                row["outcome"] = "timeout"  # nothing delivered: no paired primary

    # All seeds but at most one: one seed without pairs is that one, two are too many.
    assert one.verdict("rule2", "stage1b").better
    verdict = two.verdict("rule2", "stage1b")
    assert not verdict.better and "rule 1 on A" in verdict.sentence


def test_a_rule_without_feasible_rows_fails_rule_2(tmp_path):
    report = _report_1b(tmp_path, 25.0)
    for row in report.by[("A", "rule2")]:
        row["feasible"] = "0"

    verdict = report.verdict("rule2", "stage1b")

    assert not verdict.better and "rule 2 on A" in verdict.sentence


def test_the_sentence_names_the_largest_worsening_over_the_sets(tmp_path):
    report = _report_1b(tmp_path, 25.0, reach=0.4)
    for seed in FAMILY_SEEDS:
        for row in report.by[("B", seed)]:
            row["person_reach_m"] = "0.34"  # worse on B by 0.04, on A by 0.1

    verdict = report.verdict("rule2", "stage1b")

    assert verdict.better and "worse in person_reach_m by 0.1" in verdict.sentence
