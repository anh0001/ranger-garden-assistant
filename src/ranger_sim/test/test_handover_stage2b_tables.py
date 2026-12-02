"""
Tests for tools/handover_stage2b_tables.py and analyze_handover_results.py --stage2b.

Offline: rows are built in tmp_path with the recorder's own row builder for
the 34 conditions of the baseline set with the agreeing occupied flag, as
simulator rows (backend kinematic) of a test set: rule version 2, five
unlocked seeds of a family, five locked seeds per variant. No episode is
played and no trained policy is read.
"""

import functools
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
stage2b = _load("handover_stage2b_tables", PKG / "tools" / "handover_stage2b_tables.py")
stage2 = _load("handover_stage2_tables", PKG / "tools" / "handover_stage2_tables.py")
batch, recorder = analyze.batch, analyze.batch.load_recorder()
CFG = recorder.core.default_config()
SEEDS = range(5)
VARIANTS = ("lock", "lockplace")


@functools.lru_cache(maxsize=None)
def _base_rows(repetition):
    """Return the 34 conditions' rows of one repetition (delivered where feasible)."""
    rows = []
    for episode in batch.select_episodes("baseline", 0, [repetition], 2, "enforce",
                                         occupied="agree"):
        ok = analyze.feasibility(analyze.condition_of_episode(episode), CFG).feasible
        outcome = ("handover" if episode["hand_extends"] else "set_down") if ok else "timeout"
        rows.append({**batch.episode_row({**episode, "attempt": 0}, outcome),
                     "backend": "kinematic", "success": int(ok), "duration_sec": 100.0,
                     "delivery_outside_70_sec": 20.0 if ok else "", "min_clearance_m": 0.3,
                     "offer_bearing_deg": 30.0 if ok else "", "waiting_sec": 2.0,
                     "person_reach_m": 0.5, "feasible": int(ok)})
    return tuple(rows)


def _write(path, decider, test_set, delivery=20.0, changes=None, repetitions=(0,)):
    """Write `decider`'s rows of the 34 conditions; `changes`: {episode id: {column: value}}."""
    for repetition in repetitions:
        for base in _base_rows(repetition):
            row = dict(base, test_set=test_set, policy="" if decider == "rule2" else decider)
            if row["delivery_outside_70_sec"] != "":
                row["delivery_outside_70_sec"] = delivery
            row.update((changes or {}).get(row["episode_id"], {}))
            recorder.write_row(path / "episodes.csv", row)
    return path


def _family(tmp_path, test_set, label, delivery, changes=None, repetitions=(0,)):
    """Five seeds `label.format(k)`; `changes`: {seed: {episode id: {column: value}}}."""
    return [_write(tmp_path / f"{label.format(k)}_{test_set}", label.format(k), test_set,
                   delivery, (changes or {}).get(k), repetitions) for k in SEEDS]


def _study(tmp_path, test_set, unlocked=14.0, locked=17.0, unlocked_changes=None,
           locked_changes=None, rule=True, variants=VARIANTS, repetitions=(0,)):
    """Rule 2, five unlocked seeds of stage1b, five locked seeds per variant on a set."""
    dirs = [_write(tmp_path / f"rule2_{test_set}", "rule2", test_set,
                   repetitions=repetitions)] if rule else []
    dirs += _family(tmp_path, test_set, "stage1b_seed{}", unlocked, unlocked_changes,
                    repetitions)
    for variant in variants:
        dirs += _family(tmp_path, test_set, f"stage1b_{variant}_seed{{}}", locked,
                        locked_changes, repetitions)
    return dirs


def _report(dirs):
    return stage2b.Stage2b(analyze.load_rows(dirs), analyze, CFG)


def _text(lines):
    return "\n".join(lines)


# ---- pure helpers --------------------------------------------------------------------------


@pytest.mark.parametrize("unlocked, locked, reference, word", [
    (0, 0, 0, "absent without the lock"), (0, 1, 1, "absent without the lock"),
    (3, 0, 0, "removed"), (6, 1, 1, "removed"), (6, 3, 1, "reduced"), (6, 6, 1, "unchanged"),
    (0, 2, 0, "increased"), (3, 5, 0, "increased")])
def test_the_five_words(unlocked, locked, reference, word):
    assert stage2b.word(unlocked, locked, reference) == word


def test_a_missing_count_has_no_word():
    assert stage2b.word(None, 0, 0) == stage2b.MISSING
    assert stage2b.word(1, 0, None) == stage2b.NO_REFERENCE


@pytest.mark.parametrize("family, variant", [
    ("stage1_lock", ("stage1", "hand")), ("stage1b_lock", ("stage1b", "hand")),
    ("stage1_lockplace", ("stage1", "hand_and_place")),
    ("stage1b_lockplace", ("stage1b", "hand_and_place")), ("stage1b", None)])
def test_a_family_names_its_variant(family, variant):
    assert stage2b.variant_of(family) == variant


def test_a_locked_decider_names_its_unlocked_partner():
    assert stage2b.unlocked_of("stage1b_lock_seed1") == "stage1b_seed1"
    assert stage2b.unlocked_of("stage1_lockplace_seed4") == "stage1_seed4"
    assert stage2b.unlocked_of("stage1b_seed1") == "stage1b_seed1"


def test_differs_ignores_the_columns_not_given():
    assert not stage2b.differs({"a": "1", "b": "2"}, {"a": "1", "b": "3"}, ["a"])
    assert stage2b.differs({"a": "1", "b": "2"}, {"a": "1", "b": "3"}, ["a", "b"])


def test_a_lock_written_after_the_seed_is_refused(tmp_path):
    dirs = [_write(tmp_path / "x", "stage1b_seed1_lock", "A")]

    with pytest.raises(ValueError, match="stage1b_seed1_lock"):
        _report(dirs)


# ---- reading (a) ---------------------------------------------------------------------------


def test_set_a_stops_removed_by_the_lock(tmp_path):
    stopped = {33: {"outcome": "stopped", "success": 0, "delivery_outside_70_sec": ""}}
    dirs = _study(tmp_path, "A", unlocked_changes={k: stopped for k in (0, 1, 2, 4)},
                  repetitions=(0, 1, 2))

    text = _text(_report(dirs).symptom_table())

    assert ("| A: `stopped` | 0 | 3 → 0: removed | 3 → 0: removed | 3 → 0: removed | "
            "0 → 0: absent without the lock | 3 → 0: removed | 2.4 → 0: removed |") in text


def test_the_timeouts_count_hand_extends_feasible_rows_only(tmp_path):
    report = _report(_study(tmp_path, "B_slow_limit"))
    rows = [dict(r) for r in report.by[("B_slow_limit", "rule2")]]
    hand, infeasible = [r for r in rows if r["hand_extends"] == "1" and r["feasible"] == "1"][:2]
    no_hand = next(r for r in rows if r["hand_extends"] == "0" and r["feasible"] == "1")
    infeasible.update(outcome="timeout", feasible="0")
    no_hand["outcome"] = "timeout"

    assert any(r["outcome"] == "timeout" and r["hand_extends"] == "0" for r in rows)
    assert report.timeouts(rows) == 0
    hand["outcome"] = "timeout"
    assert report.timeouts(rows) == 1


def test_the_held_out_counts_have_no_word(tmp_path):
    dirs = _study(tmp_path, "B_fast") + _study(tmp_path, "B_slow")

    text = _text(_report(dirs).symptom_table())

    assert "| B_fast: `stopped` | 0 | 0 → 0 |" in text
    assert "| B_slow: `stopped` | 0 | 0 → 0 |" in text
    held = [x for x in text.splitlines() if x.startswith(("| B_fast", "| B_slow:"))]
    assert held and not any(w in x for x in held for w in stage2b.WORDS)


def test_the_patience_set_reads_the_success_margin(tmp_path):
    lost = {k: {e: {"outcome": "timeout", "success": 0, "delivery_outside_70_sec": ""}
                for e in (0, 1, 4, 5)} for k in SEEDS}
    dirs = _study(tmp_path, "B_slow_limit", unlocked_changes=lost)

    text = _text(_report(dirs).symptom_table())

    assert "without the lock -0.154 [-0.154, -0.154]: not within" in text
    assert "with the lock 0 [0, 0]: within" in text


# ---- reading (b) ---------------------------------------------------------------------------


def test_a_locked_family_three_seconds_better_would_pass(tmp_path):
    dirs = _study(tmp_path, "A", locked=17.0) + _study(tmp_path, "B", locked=17.0)

    text = _text(_report(dirs).gain_table())

    assert "- stage1b_lock: would pass (diagnostic, not a verdict)." in text
    assert ("| A | -6 [-6, -6]; seeds -6, -6, -6, -6, -6 | -3 [-3, -3]; seeds -3, -3, -3, -3, "
            "-3 | 0.5 |") in text


def test_a_missing_seed_is_named_and_the_share_kept_uses_the_seeds_with_both(tmp_path):
    dirs = _study(tmp_path, "A", unlocked=14.0, locked=17.0) + _study(tmp_path, "B")
    report = _report([d for d in dirs if d.name != "stage1b_seed0_A"])

    text = _text(report.gain_table())

    assert ("| A | -6 [-6, -6] (4 of 5 seeds); seeds none, -6, -6, -6, -6 | -3 [-3, -3]; seeds "
            "-3, -3, -3, -3, -3 | 0.5 (4 of 5 seeds) |") in text


def test_a_locked_family_1_9_seconds_better_on_a_would_not_pass_rule_1(tmp_path):
    dirs = _study(tmp_path, "A", locked=18.1) + _study(tmp_path, "B", locked=17.0)

    text = _text(_report(dirs).gain_table())

    assert "- stage1b_lock: would not pass: rule 1 on A (diagnostic, not a verdict)." in text


def test_one_stop_above_rule_2_on_b_would_not_pass_rule_3(tmp_path):
    stopped = {k: {6: {"outcome": "stopped", "success": 0}} for k in SEEDS}
    dirs = _study(tmp_path, "A") + _study(tmp_path, "B", locked_changes=stopped)

    text = _text(_report(dirs).gain_table())

    assert "- stage1b_lock: would not pass: rule 3 on B (diagnostic, not a verdict)." in text


def test_rule_3_needs_every_row_of_the_set(tmp_path):
    dirs = _study(tmp_path, "A") + _study(tmp_path, "B")
    short = tmp_path / "stage1b_lock_seed0_B" / "episodes.csv"
    lines = short.read_text().splitlines()
    short.write_text("\n".join(lines[:-1]) + "\n")

    text = _text(_report(dirs).gain_table())

    assert "rule 3 on B (row counts differ)" in text


def test_the_comparison_means_run_over_delivered_rows(tmp_path):
    report = _report(_study(tmp_path, "A"))
    rows = [dict(r) for r in report.by[("A", "rule2")]]
    delivered = [r for r in rows if r["outcome"] in ("handover", "set_down")]
    failed = next(r for r in rows if r["outcome"] == "timeout")
    failed.update(outcome="no_route", min_clearance_m="0.01", duration_sec="999")
    delivered[0].update(min_clearance_m="0.2", offer_bearing_deg="-75")
    delivered[1].update(offer_bearing_deg="70")

    values = report.measures(rows)

    assert values["duration_sec"] == pytest.approx(100.0)
    assert values["min_clearance_m (minimum)"] == pytest.approx(0.2)
    assert values["offer share (outside ±70°)"] == pytest.approx(1 / len(delivered))
    assert values["outcome no_route"] == 1 and values["outcome stopped"] == 0


# ---- reading (c) ---------------------------------------------------------------------------


def test_equal_rows_do_not_differ(tmp_path):
    report = _report(_study(tmp_path, "A", unlocked=17.0, locked=17.0))

    lean = report.lean("A", "stage1b_lock_seed0")

    assert lean["all"] == (0, 0, 34) and lean["unpaired"] == 0


def test_one_row_that_differs_in_waiting_only(tmp_path):
    later = {k: {4: {"waiting_sec": 3.5}} for k in SEEDS}
    report = _report(_study(tmp_path, "A", unlocked=17.0, locked=17.0, locked_changes=later))

    lean = report.lean("A", "stage1b_lock_seed0")
    text = _text(report.lean_table())

    assert lean["all"] == (1, 0, 34) and lean["hand extends"][0] == 1
    assert lean["no hand"][0] == 0
    assert "1/34" in text


def test_the_outcome_share_counts_outcome_changes_only(tmp_path):
    changed = {k: {4: {"outcome": "timeout", "success": 0, "delivery_outside_70_sec": ""},
                   5: {"waiting_sec": 3.5}} for k in SEEDS}
    report = _report(_study(tmp_path, "A", unlocked=17.0, locked=17.0, locked_changes=changed))

    assert report.lean("A", "stage1b_lock_seed0")["all"] == (2, 1, 34)


def test_a_locked_row_without_a_partner_is_unpaired(tmp_path):
    dirs = _study(tmp_path, "A", unlocked=17.0, locked=17.0)
    _write(tmp_path / "extra", "stage1b_lock_seed0", "A", 17.0, repetitions=(1,))
    report = _report(dirs + [tmp_path / "extra"])

    lean = report.lean("A", "stage1b_lock_seed0")

    assert lean["all"] == (0, 0, 34) and lean["unpaired"] == 34
    assert "unpaired" in _text(report.intro())


# ---- the report ----------------------------------------------------------------------------


def test_other_sets_and_rule_versions_are_left_out_and_counted(tmp_path):
    dirs = _study(tmp_path, "A") + [_write(tmp_path / "stress", "rule2", "A_stress"),
                                    _write(tmp_path / "r1", "rule2", "A")]
    rows = analyze.load_rows(dirs)
    for row in rows:
        if row["source"].endswith("r1"):
            row["rule_version"] = "1"

    report = stage2b.Stage2b(rows, analyze, CFG)
    text = _text(report.intro())

    assert "set A_stress: 34" in text and "rule1: 34" in text
    assert all(stage2b.decider_of(r) != "rule1" for r in report.rows)


def test_the_text_is_marked_as_no_verdict_with_its_limits(tmp_path):
    dirs = _study(tmp_path, "A") + _study(tmp_path, "B")

    text = stage2b.render(analyze.load_rows(dirs), analyze, CFG)

    assert stage2b.NOT_A_VERDICT in text
    for limit in stage2b.LIMITS:
        assert limit in text
    assert "meaningfully" not in text
    assert "in the kinematic simulator" in text


def test_missing_locked_or_rule_rows_are_named_and_the_rest_written(tmp_path):
    no_lock = _study(tmp_path / "x", "A", variants=())
    no_rule = _study(tmp_path / "y", "B", rule=False)

    first = stage2b.render(analyze.load_rows(no_lock), analyze, CFG)
    second = stage2b.render(analyze.load_rows(no_rule), analyze, CFG)

    assert "no locked rows" in first and "## Reading (c)" in first
    assert "no rule version 2 rows on B" in second and "## Reading (c)" in second


def test_the_held_out_section_is_stage_2s(tmp_path):
    dirs = _study(tmp_path, "B_fast") + _study(tmp_path, "B_slow_limit")
    rows = analyze.load_rows(dirs)

    text = stage2b.render(rows, analyze, CFG)
    expected = stage2.Stage2(rows, analyze, CFG).held_out_table()

    assert _text(expected) in text
    assert "- stage1b_lock (5 seeds): robust on B_fast." in text


def test_the_turn_rows_list_conditions_32_and_33_only(tmp_path):
    report = _report(_study(tmp_path, "A", repetitions=(0, 1)))

    lines = [x for x in report.turn_rows_table() if x.startswith("| stage1b")]

    assert len(lines) == 5 * 2 * 3  # seeds x conditions x (off, hand, hand_and_place)
    assert {x.split("|")[2].strip() for x in lines} == {"32", "33"}
    assert {x.split("|")[3].strip() for x in lines} == {"off", "hand", "hand_and_place"}


# ---- the CLI -------------------------------------------------------------------------------


def test_main_writes_the_stage2b_report(tmp_path):
    out = tmp_path / "stage2b.md"
    dirs = _study(tmp_path, "A") + _study(tmp_path, "B")

    assert analyze.main([str(d) for d in dirs] + ["--stage2b", "--out", str(out)]) == 0

    text = out.read_text()
    for heading in ("## Reading (a)", "## Reading (b)", "## Locked against unlocked",
                    "## Reading (c)", "## Conditions 32 and 33", "## Held-out reaction delays"):
        assert heading in text


@pytest.mark.parametrize("other", ["--stage1", "--stage1b", "--stage2"])
def test_stage2b_is_exclusive_with_the_other_protocols(tmp_path, other):
    with pytest.raises(SystemExit):
        analyze.main([str(tmp_path), "--stage2b", other, "--out", str(tmp_path / "x.md")])
