"""
Unit tests for tools/handover_transfer_tables.py (R030's readings) on made-up rows only.

No row here comes from a run: every run directory is written by the tests, through the
recorder's own row and writer, so the strings are the ones a run would write.
"""

import importlib.util
import json
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location(
    "handover_transfer_tables", PKG / "tools" / "handover_transfer_tables.py")
tt = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(tt)
batch, recorder = tt.batch, tt.batch.load_recorder()


def _rows(run, primary=10.0, seed=0, backend="gazebo", change=None):
    """The run's 58 rows: every episode a handover with `primary` s out of view.
    `change(key)` returns the fields to change in the row of that key, or None."""
    decider = tt.RUNS[run]
    rows = []
    for repetition in (0, 1, 2, 3):
        for episode in batch.transfer_episodes(seed, repetition):
            weights = f"/w/{decider.policy}.npz" if decider.policy else ""
            row = batch.episode_row({**episode, "rule_version": 2, "policy_weights": weights,
                                     "mechanism": decider.mechanism,
                                     "m_park": decider.m_park}, "handover")
            row.update(success=1, duration_sec=120.0, delivery_outside_70_sec=primary)
            if backend == "kinematic":
                row.update(test_set="transfer", backend="kinematic")
            if change is not None:
                row.update(change((episode["episode_id"], repetition)) or {})
            rows.append(row)
    return rows


def _write_gz(root, run, rows, records=()):
    directory = root / "gz" / run
    for row in rows:
        recorder.write_row(directory / "episodes.csv", row)
    for record in records:
        with (directory / "episodes.withdrawal.jsonl").open("a") as stream:
            stream.write(json.dumps(record) + "\n")
    return directory


def _write_kin(root, run, rows):
    decider = tt.RUNS[run]
    directory = root / "kin" / run
    for row in rows:
        recorder.write_row(directory / "episodes.csv", row)
    monitor = decider.mechanism in ("P-M", "P-AM")
    (directory / "run.json").write_text(json.dumps({
        "set": "transfer", "decisions": decider.label, "label": decider.label,
        "mechanism": decider.mechanism, "m_park": decider.m_park, "episodes": len(rows),
        "withdrawal": {"name": "nominal"} if monitor else None}))


def _part(tmp_path, part="A", gz=None, kin=None, records=None):
    """Write the part's runs (defaults: rule 2 at 10 s, the others at 6 s, [kin] 10 and 4)."""
    gz, kin, records = gz or {}, kin or {}, records or {}
    dirs = {}
    for run in tt.PARTS[part]:
        default = 10.0 if run in ("R027", "R028", "R031") else 6.0
        dirs[run] = _write_gz(tmp_path, run, gz.get(run) or _rows(run, default),
                              records.get(run, ()))
        kin_default = 10.0 if run in ("R027", "R028", "R031") else 4.0
        _write_kin(tmp_path, run, kin.get(run) or _rows(run, kin_default, backend="kinematic"))
    return dirs


def _run(tmp_path, part, dirs, capsys):
    code = tt.main(["--part", part, *[f"--gz={run}={d}" for run, d in dirs.items()],
                    "--kin", str(tmp_path / "kin"), "--json", str(tmp_path / "out.json")])
    return code, capsys.readouterr().out


# ---- the readings, pure -------------------------------------------------------------------


@pytest.mark.parametrize("gz, kin, common, reading", [
    (-1.5, -3.0, True, "transfers"),  # exactly half of the [kin] difference
    (-1.49, -3.0, True, "does not transfer"),
    (-3.0, -4.0, True, "transfers in full"),
    (-2.5, -8.0, True, "does not transfer"),  # beyond -2.0 s but short of half of [kin]
    (-3.0, -4.0, False, "does not transfer (the common conditions do not hold)"),
    (-1.0, 0.0, True, tt.NOT_READ),  # no [kin] improvement on the set
    (-1.0, 0.4, True, tt.NOT_READ),
    (None, -3.0, True, tt.NOT_COVERED),
    (-3.0, None, True, tt.NOT_COVERED),
    (-3.0, -4.0, None, tt.NOT_COVERED),
])
def test_the_improvement_transfers_as_r026_reads_it(gz, kin, common, reading):
    assert tt.improvement(gz, kin, common) == reading


@pytest.mark.parametrize("gz, common, reading", [
    (-0.1, True, "transfers"), (-2.0, True, "transfers in full"),
    (0.0, True, "does not transfer"),
    (-3.0, False, "does not transfer (the common conditions do not hold)"),
    (None, True, tt.NOT_COVERED), (-3.0, None, tt.NOT_COVERED)])
def test_the_learned_advantage_transfers_as_block_4_reads_it(gz, common, reading):
    assert tt.advantage(gz, common) == reading


def _row(episode_id, outcome="handover", withdrawals=0, returned=0, **columns):
    return {"episode_id": str(episode_id), "repetition": "1", "attempt": "0",
            "outcome": outcome, "withdrawals": str(withdrawals),
            "withdrawals_returned": str(returned), **columns}


def test_a_return_then_a_delivery_in_a_turn_episode_shows_recovery():
    rows = [_row(3, withdrawals=1), _row(35, withdrawals=1, returned=1)]

    assert tt.monitor_reading(rows) == tt.RECOVERED


def test_a_recovery_with_a_hard_limit_breach_is_not_one():
    rows = [_row(35, withdrawals=1, returned=1, viol_contact_sec="0.2")]

    assert tt.monitor_reading(rows) == tt.INVALIDATED


@pytest.mark.parametrize("rows, reading", [
    ([_row(36, outcome="commit_aborted", withdrawals=1)], tt.INVALIDATED),
    ([_row(36, outcome="withdrawn", withdrawals=1, returned=1)], tt.INVALIDATED),
    ([_row(31, withdrawals=2), _row(36)], tt.NOT_EXERCISED),  # a false alarm only
])
def test_the_monitor_labels(rows, reading):
    assert tt.monitor_reading(rows) == reading


def test_false_alarms_count_withdrawals_and_episodes_outside_the_turn_ids():
    rows = [_row(0, withdrawals=2), _row(31, withdrawals=1), _row(32, withdrawals=3)]

    assert tt.false_alarms(rows) == (3, 2)


def _record(request_t, end_t, stops, attempt=0):
    return {"episode_id": 35, "repetition": 1, "attempt": attempt,
            "safety_stop_times": stops,
            "measures": [{"request_t": request_t, "end_t": end_t, "c_min_m": 0.31}]}


@pytest.mark.parametrize("stops, ended", [([12.0], True), ([9.0], False), ([25.0], False),
                                          ([], False)])
def test_a_safety_stop_between_a_request_and_its_end_ends_the_withdrawal(stops, ended):
    records = {(35, 1, 0): _record(10.0, 20.0, stops)}

    assert tt.stop_after_request(_row(35, withdrawals=1), records) == ended


def test_a_stop_after_a_request_with_no_end_counts_and_the_attempt_must_match():
    records = {(35, 1, 1): _record(10.0, None, [30.0], attempt=1)}

    assert tt.stop_after_request(_row(35, withdrawals=1, attempt="1"), records)
    assert not tt.stop_after_request(_row(35, withdrawals=1, attempt="0"), records)


def test_a_stopped_outcome_after_a_request_counts_without_a_log():
    assert tt.stop_after_request(_row(35, outcome="stopped", withdrawals=1), {})
    assert not tt.stop_after_request(_row(35, outcome="stopped"), {})


def test_feasible_is_filled_as_the_strings_the_tables_compare(tmp_path):
    directory = _write_gz(tmp_path, "R027", _rows("R027"))
    rows = tt.load_gazebo(directory)

    assert {r["feasible"] for r in rows} == {""}  # as a Gazebo run writes it
    filled = tt.with_feasible(rows)
    assert {r["feasible"] for r in filled} <= {"1", "0"} and "1" in {r["feasible"] for r in filled}
    assert tt.st4.success(filled) is not None  # an int fill would give an empty cohort


# ---- the part, on written runs ------------------------------------------------------------


def test_a_complete_part_a_is_read(tmp_path, capsys):
    dirs = _part(tmp_path)

    code, text = _run(tmp_path, "A", dirs, capsys)

    out = json.loads((tmp_path / "out.json").read_text())
    assert code == 0 and "STOP" not in text
    assert out["improvement gz primary"] == pytest.approx(-4.0)
    assert out["improvement kin primary"] == pytest.approx(-6.0)
    assert out["improvement"] == "transfers in full"  # -4 <= -3 (half of -6) and <= -2
    assert out["advantage"] == "transfers in full"
    assert out["contract helped"] == "not shown"  # R028 = R027
    assert out["R029 common conditions"]["hold"] == [None, True]
    assert out["not covered"] == []


def test_a_void_episode_is_dropped_from_every_runs_comparison(tmp_path, capsys):
    # R028's (5, 0) never ran; R027's (5, 0) is far out of view: it must not count.
    gz = {"R028": _rows("R028", 10.0, change=lambda k: {"outcome": "bringup_failed",
                                                          "duration_sec": None}
                        if k == (5, 0) else None),
          "R027": _rows("R027", 10.0, change=lambda k: {"delivery_outside_70_sec": 500.0}
                        if k == (5, 0) else None)}
    dirs = _part(tmp_path, gz=gz)

    code, _ = _run(tmp_path, "A", dirs, capsys)

    out = json.loads((tmp_path / "out.json").read_text())
    assert code == 0 and out["dropped"] == [[5, 0]]
    assert out["improvement gz primary"] == pytest.approx(-4.0)


def test_three_void_episodes_in_one_run_stop_before_any_reading(tmp_path, capsys):
    voids = {(1, 0), (2, 0), (34, 2)}
    gz = {"R029": _rows("R029", 6.0, change=lambda k: {"outcome": "failed",
                                                         "duration_sec": None}
                        if k in voids else None)}
    dirs = _part(tmp_path, gz=gz)

    code, text = _run(tmp_path, "A", dirs, capsys)

    assert code == 2 and text.startswith("STOP") and "R029" in text
    assert "transfers" not in text and not (tmp_path / "out.json").exists()


def test_a_failure_after_transit_is_not_void(tmp_path, capsys):
    gz = {"R029": _rows("R029", 6.0, change=lambda k: {"outcome": "failed", "success": 0}
                        if k in {(1, 0), (2, 0), (3, 0)} else None)}
    dirs = _part(tmp_path, gz=gz)

    _run(tmp_path, "A", dirs, capsys)

    assert json.loads((tmp_path / "out.json").read_text())["dropped"] == []


@pytest.mark.parametrize("make, words", [
    (lambda: _rows("R028")[:-1], "missing"),  # 57 of 58
    (lambda: _rows("R028", seed=1), "seed"),  # the smoke's batch seed
    (lambda: _rows("R027"), "mechanism"),  # R027's rows given as R028's
    (lambda: [{**r, "policy": "stage1_seed0"} for r in _rows("R028")], "policy"),
])
def test_an_incomplete_or_mislabelled_run_stops_the_part(tmp_path, capsys, make, words):
    dirs = _part(tmp_path, gz={"R028": make()})

    code, text = _run(tmp_path, "A", dirs, capsys)

    assert code == 2 and text.startswith("STOP") and words in text


def test_a_missing_kin_run_stops_the_part(tmp_path, capsys):
    dirs = _part(tmp_path)
    for path in (tmp_path / "kin" / "R029").iterdir():
        path.unlink()

    code, text = _run(tmp_path, "A", dirs, capsys)

    assert code == 2 and "R029 [kin]" in text


def test_a_kin_value_that_is_not_negative_leaves_the_improvement_unread(tmp_path, capsys):
    kin = {"R029": _rows("R029", 10.5, backend="kinematic")}
    dirs = _part(tmp_path, kin=kin)

    _run(tmp_path, "A", dirs, capsys)

    assert json.loads((tmp_path / "out.json").read_text())["improvement"] == tt.NOT_READ


def test_a_primary_without_a_pair_is_not_covered_and_stops(tmp_path, capsys):
    gz = {run: _rows(run, change=lambda k: {"outcome": "timeout", "success": 0})
          for run in ("R027", "R028", "R029")}
    dirs = _part(tmp_path, gz=gz)

    code, text = _run(tmp_path, "A", dirs, capsys)

    out = json.loads((tmp_path / "out.json").read_text())
    assert code == 2 and "improvement" in out["not covered"]
    assert "Not covered by the readings" in text


def test_a_hard_limit_breach_fails_the_common_conditions(tmp_path, capsys):
    gz = {"R029": _rows("R029", 6.0, change=lambda k: {"viol_release": 1}
                        if k == (7, 0) else None)}
    dirs = _part(tmp_path, gz=gz)

    _run(tmp_path, "A", dirs, capsys)

    out = json.loads((tmp_path / "out.json").read_text())
    assert out["R029 common conditions"]["hard-limit episodes"] == [1, False]
    assert out["improvement"] == "does not transfer (the common conditions do not hold)"


def test_part_b_reads_the_monitor_and_the_false_alarms(tmp_path, capsys):
    def r032(k):
        if k == (35, 1):
            return {"withdrawals": 1, "withdrawals_returned": 1}
        return {"withdrawals": 1} if k == (4, 0) else None
    gz = {"R032": _rows("R032", 6.0, change=r032)}
    kin = {"R032": _rows("R032", 4.0, backend="kinematic",
                         change=lambda k: {"withdrawals": 2} if k == (8, 0) else None)}
    records = {"R032": [_record(30.0, 38.0, [])]}
    dirs = _part(tmp_path, "B", gz=gz, kin=kin, records=records)

    code, text = _run(tmp_path, "B", dirs, capsys)

    out = json.loads((tmp_path / "out.json").read_text())
    assert code == 0
    assert out["R032 monitor"] == tt.RECOVERED and out["R031 monitor"] == tt.NOT_EXERCISED
    assert out["R032 false alarms"] == {"gz": [1, 1], "kin": [2, 1]}
    assert "(35, 1): 1 requested, 1 returned" in text and "0.310 m" in text
    assert out["improvement"] == "transfers in full" and out["advantage"] == "transfers in full"
