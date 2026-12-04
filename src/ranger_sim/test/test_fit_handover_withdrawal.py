"""
Unit tests for tools/fit_handover_withdrawal.py: the kinematic withdrawal's fit and check.

Made-up records only. The kinematic counterparts played here are of the development
set's cells (g0b): no counterpart of a cell of the check's set (calib) is played by a test.
"""

import csv
import dataclasses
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


fw = _load("fit_handover_withdrawal", PKG / "tools" / "fit_handover_withdrawal.py")
ce, cc, sim, batch = fw.ce, fw.cc, fw.sim, fw.batch
FULL = ce.slide_sec(sim.RETREAT_DISTANCE_M)
TRUE = {"latency_moving_sec": 0.7, "latency_still_sec": 0.4, "hand_back_settle_sec": 0.1,
        "advance_rate_mps": 0.10, "carry_sec": 2.0, "carry_per_progress_sec": 1.0,
        "hand_back_base_m": 0.06, "base_back_still_sec": 0.3}
PROGRESS = {fw.EARLY: 0.2, fw.MIDDLE: 0.6, fw.LATE: 1.0}


def _obs(latency=0.5, hand_back=4.0, carry=2.5, base_back=1.0, c_min=0.5, completed=True,
         lost=0.0, **gazebo):
    return fw.Observation(completed, latency, hand_back, carry, base_back,
                          hand_back + carry + base_back, c_min + lost, c_min, **gazebo)


def _made_up(early_advance=0.10):
    """The 12 cells of the development set as TRUE would produce them, one run each."""
    runs = []
    for episode, where in fw.cells(fw.DEV_SET).items():
        latency = TRUE[f"latency_{where.latency_class}_sec"]
        slide = ce.slide_sec(early_advance) if where.phase == fw.EARLY else FULL
        late = where.phase == fw.LATE
        seen = _obs(latency, latency + slide + TRUE["hand_back_settle_sec"],
                    carry=2.0 + PROGRESS[where.phase],
                    hand_back_base_m=0.06 if late else 0.01,
                    base_back_travel_m=0.2 if late else 0.01,
                    base_back_start_sec=0.3 if late else 0.9)
        runs.append(fw.Run("made up", fw.DEV_SET, episode, where, seen, PROGRESS[where.phase]))
    return runs


def _record(episode, attempt=0, latency=0.5, measures=1, repetition=0):
    measure = {"attempt": 1, "hand_back_latency_sec": latency, "c_min_m": 0.4,
               "c_request_m": 0.41, "legs_sec": {"HAND_BACK": 4.0, "CARRY": 2.5, "BASE_BACK": 1.5},
               "request_t": 100.0, "end_t": 108.0, "ended": "returned"}
    events = [{"event": name, "leg": leg, "attempt": 1, "t": t} for name, leg, t in (
        ("leg_start", "HAND_BACK", 100.0), ("leg_end", "HAND_BACK", 104.0),
        ("leg_start", "BASE_BACK", 106.5), ("leg_end", "BASE_BACK", 108.0))]
    # The base moves 0.05 m/s through HAND_BACK; in BASE_BACK it stands 0.5 s, then 0.08 m/s.
    samples = [{"t": 100.0 + 0.5 * i, "base_speed_mps": 0.05} for i in range(9)] \
        + [{"t": 106.5, "base_speed_mps": 0.0}, {"t": 107.0, "base_speed_mps": 0.08},
           {"t": 107.5, "base_speed_mps": 0.08}, {"t": 108.0, "base_speed_mps": 0.0}]
    return {"attempt": attempt, "episode_id": episode, "repetition": repetition,
            "events": events, "samples": samples, "measures": [measure] * measures}


def _write(directory, records, rows):
    directory.mkdir(parents=True, exist_ok=True)
    with (directory / fw.RECORDS_NAME).open("w") as handle:
        for record in records:
            handle.write(json.dumps(record, sort_keys=True) + "\n")
    with (directory / fw.ROWS_NAME).open("w", newline="") as handle:
        writer = csv.DictWriter(handle, ["episode_id", "attempt", "repetition", "outcome"])
        writer.writeheader()
        writer.writerows(rows)


def _row(episode, attempt=0, outcome="withdrawn", repetition=0):
    return {"episode_id": episode, "attempt": attempt, "repetition": repetition,
            "outcome": outcome}


# ---- the cells ---------------------------------------------------------------------------------


def test_a_cell_is_read_from_the_script():
    cell = fw.cells(fw.DEV_SET)

    assert [cell[e].phase for e in (0, 1, 2)] == [fw.EARLY, fw.MIDDLE, fw.LATE]
    assert [e for e in cell if cell[e].paused] == [1, 7]
    # Still: after the reach ended, or under the pause. Moving: every other request.
    assert [e for e in cell if cell[e].latency_class == ce.STILL] == [1, 2, 5, 7, 8, 11]


def test_the_checks_set_has_the_same_cells_on_conditions_no_gate_used():
    assert fw.cells(fw.CHECK_SET) == fw.cells(fw.DEV_SET)
    conditions = [e["condition"] for e in batch.calib_episodes(0)[:12]]
    assert conditions == [4] * 3 + [9] * 3 + [16] * 3 + [25] * 3
    assert not set(conditions) & {0, 8, 12, 20, 24, 29, 32, 33}


def test_the_gates_scripts_are_unchanged_by_the_new_set():
    assert [("pause" in e["poll_script"]) for e in batch.g0b_episodes(0)[:12]] == \
        [i in (1, 7) for i in range(12)]
    assert [("pause" in e["poll_script"]) for e in batch.g0_episodes(0)[:12]] == \
        [i in (1, 7) for i in range(12)]


def test_a_script_without_one_request_has_no_cell():
    with pytest.raises(ValueError, match="one request"):
        fw.cell_of(json.dumps([{"field": "valid", "value": True, "clock": "delivery",
                                "from": 0.0}]))


# ---- the fit --------------------------------------------------------------------------------


def test_the_fit_recovers_the_parameters_that_made_the_runs():
    params, notes = fw.fit(_made_up())

    assert params == pytest.approx(TRUE, abs=1e-3)
    assert not any("NOT below" in note for note in notes)


def test_each_latency_is_the_mean_of_its_own_class():
    runs = _made_up()
    slow = dataclasses.replace(runs[0].seen, latency_sec=1.5)  # episode 0: early, moving
    runs[0] = dataclasses.replace(runs[0], seen=slow)

    params, _ = fw.fit(runs)

    assert params["latency_moving_sec"] == pytest.approx((0.7 * 5 + 1.5) / 6, abs=1e-3)
    assert params["latency_still_sec"] == pytest.approx(0.4)


def test_an_early_request_with_a_full_slide_is_reported_as_unsupported():
    _, notes = fw.fit(_made_up(early_advance=sim.RETREAT_DISTANCE_M))

    assert sum("NOT below" in note for note in notes) == 4


def test_the_base_share_is_of_late_runs_and_the_start_of_runs_that_travelled():
    runs = _made_up()  # the others: a share of 0.01 m, a start of 0.9 s after 0.01 m

    params, notes = fw.fit(runs)

    assert (params["hand_back_base_m"], params["base_back_still_sec"]) == (0.06, 0.3)
    assert "4 late runs" in notes[-1] and "4 runs" in notes[-1]


def test_the_fit_needs_every_kind_of_run():
    with pytest.raises(ValueError, match="settling"):
        fw.fit([r for r in _made_up() if r.cell.phase != fw.LATE])


# ---- the records ----------------------------------------------------------------------------


def test_an_observation_is_the_records_first_request():
    seen = fw.observation(_record(3, latency=0.6), "withdrawn")

    assert (seen.completed, seen.latency_sec, seen.duration_sec) == (True, 0.6, 8.0)
    assert seen.clearance_lost_m == pytest.approx(0.01)
    assert seen.hand_back_base_m == pytest.approx(0.05 * 4.0)
    assert seen.base_back_travel_m == pytest.approx(0.08)
    assert seen.base_back_start_sec == pytest.approx(0.5)
    assert fw.observation(_record(3), "failed").completed is False
    assert fw.observation(_record(3, measures=2), "withdrawn") == fw.observation(
        _record(3), "withdrawn")


def test_the_final_attempt_of_the_asked_episode_and_repetition_is_read(tmp_path):
    _write(tmp_path, [_record(1, 0, 0.9), _record(1, 1, 0.3), _record(11, 0, 0.8),
                      _record(1, 0, 0.7, repetition=1)],
           [_row(1, 0, "bringup_failed"), _row(1, 1), _row(11), _row(1, repetition=1)])

    assert fw.observe(tmp_path, 1).latency_sec == 0.3
    assert fw.observe(tmp_path, 1, repetition=1).latency_sec == 0.7
    assert fw.observe(tmp_path, 2) is None


def test_a_run_without_a_request_is_not_a_measurement(tmp_path):
    _write(tmp_path / "run1", [_record(3, measures=0)], [_row(3, outcome="failed")])
    _write(tmp_path / "run2", [_record(3, latency=0.6)], [_row(3)])
    _write(tmp_path / "run3", [_record(3, latency=0.9)], [_row(3)])
    runs = [tmp_path / name for name in ("run1", "run2", "run3", "none")]

    assert fw.observe(tmp_path / "run1", 3) is None
    assert fw.first_with_request(runs, 3).latency_sec == 0.6  # the first with a request
    assert fw.first_with_request(runs[:1], 3) is None


# ---- the criteria ---------------------------------------------------------------------------


def _holds(gazebo, kinematic):
    return {name: holds for name, _, _, _, holds in fw.criteria(gazebo, kinematic)}


def _kin(completed, latency, duration, lost):
    return fw.Observation(completed, latency, 0, 0, 0, duration, 0.3 + lost, 0.3)


def test_the_criteria_hold_at_their_tolerances_and_fail_past_them():
    gazebo = _obs(0.5, 4.0, 2.5, 1.5, 0.50, lost=0.005)  # 8.0 s: 1.6 s of tolerance

    assert all(_holds(gazebo, _kin(True, 0.75, 9.6, 0.025)).values())
    assert not any(_holds(gazebo, _kin(False, 0.76, 9.7, 0.026)).values())


def test_the_absolute_clearance_is_not_judged():
    gazebo = _obs(c_min=0.55)

    assert all(_holds(gazebo, _kin(True, 0.5, gazebo.duration_sec, 0.0)).values())


def test_a_short_withdrawal_has_one_second_of_duration_tolerance():
    gazebo = _obs(0.5, 2.0, 1.0, 0.5)  # 3.5 s: 20 % is 0.7 s

    assert _holds(gazebo, _kin(True, 0.5, 4.5, 0.0))["duration_sec"]
    assert not _holds(gazebo, _kin(True, 0.5, 4.6, 0.0))["duration_sec"]


def test_a_cell_without_a_request_on_either_side_fails_the_completion():
    assert fw.criteria(_obs(), None) == [("completion", True, None, "equal", False)]
    assert fw.criteria(None, _kin(True, 0.5, 8.0, 0.0)) == [
        ("completion", None, True, "equal", False)]


def test_the_check_refuses_to_run_twice(tmp_path, capsys):
    (tmp_path / fw.CHECK_NAME).write_text("seen\n")

    assert fw.run_check(tmp_path / "params.json", [tmp_path], tmp_path) == 2
    assert "one time" in capsys.readouterr().err
    assert (tmp_path / fw.CHECK_NAME).read_text() == "seen\n"


# ---- the kinematic counterpart (the development set's cells only) -----------------------------


@pytest.fixture(scope="module")
def timing():
    return ce.withdrawal_from_values(TRUE)


def test_an_early_request_finds_the_reach_moving_and_slides_what_it_advanced(timing):
    seen, latency_class, progress = fw.counterpart(fw.DEV_SET, 3, timing)

    advanced = TRUE["advance_rate_mps"] * batch.G0_EARLY_SEC
    assert latency_class == ce.MOVING and seen.completed and 0.0 < progress < 0.5
    assert seen.latency_sec == 0.7
    assert seen.hand_back_sec == pytest.approx(0.7 + ce.slide_sec(advanced) + 0.1, abs=0.051)
    assert seen.carry_sec == pytest.approx(2.0 + progress, abs=0.051)
    assert seen.clearance_lost_m == pytest.approx(0.0, abs=1e-9)


def test_a_request_under_the_pause_finds_the_tool_still(timing):
    seen, latency_class, progress = fw.counterpart(fw.DEV_SET, 1, timing)

    # 2.0 s in motion before the pause: 0.20 m advanced, so the slide is the full one.
    assert latency_class == ce.STILL and seen.completed
    assert seen.hand_back_sec == pytest.approx(0.4 + FULL + 0.1, abs=0.051)
    # The pause holds the reach from 2.0 s: the request at 3.0 s finds no more of it done.
    assert progress == fw.progress_of(fw.DEV_SET, 1) < 0.3


def test_a_late_request_slides_the_whole_distance_and_the_base_takes_its_share(timing):
    seen, latency_class, progress = fw.counterpart(fw.DEV_SET, 2, timing)
    plain, _, _ = fw.counterpart(fw.DEV_SET, 2, dataclasses.replace(
        timing, hand_back_base_m=0.0, base_back_still_sec=None))

    assert latency_class == ce.STILL and seen.completed and progress == 1.0
    assert seen.hand_back_sec == pytest.approx(0.4 + FULL + 0.1, abs=0.051)
    assert seen.carry_sec == pytest.approx(3.0, abs=0.051)
    assert seen.duration_sec == pytest.approx(
        seen.hand_back_sec + seen.carry_sec + seen.base_back_sec, abs=1e-6)
    # 0.06 m less to drive at 0.078 m/s, and 0.45 s less of standing: BASE_BACK is shorter.
    assert plain.base_back_sec - seen.base_back_sec == pytest.approx(
        0.06 / (0.26 * 0.3 * 0.94) + 0.45, abs=0.16)
    assert seen.clearance_lost_m == pytest.approx(0.0, abs=1e-9)


def test_a_request_whose_withdrawal_did_not_finish_fails_every_criterion():
    record = _record(1)
    record["measures"] = [dict(record["measures"][0], end_t=None, ended=None)]

    seen = fw.observation(record, "failed")

    assert not seen.completed
    assert not any(holds for *_, holds in fw.criteria(seen, _kin(True, 0.5, 8.0, 0.0)))
