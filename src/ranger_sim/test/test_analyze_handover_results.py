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


def test_main_writes_the_tables_and_says_the_proposals_are_not_decisions(tmp_path):
    out = tmp_path / "results"
    for episode in batch.baseline_episodes(0)[:4]:
        _write(out, episode, "handover", duration_sec="90", time_outside_35_sec="10",
               time_outside_70_sec="5", approach_sec="40", min_clearance_m="0.3",
               waiting_sec="2", person_reach_m="0.3", max_closing_near_mps="0.07")
    report = tmp_path / "tables.md"

    assert analyze.main([str(out), "--out", str(report)]) == 0

    text = report.read_text()
    assert "## Outcomes" in text and "## Human metrics" in text and "## Flakes" in text
    assert analyze.NOT_DECISIONS in text
    assert "Wilson" in text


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
