"""
Unit tests for tools/fit_handover_withdrawal.py: the kinematic withdrawal's fit and check.

Made-up records only. The kinematic counterparts played here are of fit cells (1, 2, 3):
no counterpart of a check episode (0, 5, 7, 10) is played by a test.
"""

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


fw = _load("fit_handover_withdrawal", PKG / "tools" / "fit_handover_withdrawal.py")
ce, cc, sim, batch = fw.ce, fw.cc, fw.sim, fw.batch
FULL = ce.slide_sec(sim.RETREAT_DISTANCE_M)
TRUE = {"latency_moving_sec": 0.7, "latency_still_sec": 0.4, "hand_back_settle_sec": 0.1,
        "advance_rate_mps": 0.10, "carry_sec": 2.5}


def _obs(latency=0.5, hand_back=4.0, carry=2.5, base_back=1.0, c_min=0.5, completed=True):
    return fw.Observation(completed, latency, hand_back, carry, base_back,
                          hand_back + carry + base_back, c_min)


def _made_up(early_advance=0.10):
    """The 8 fit episodes as TRUE would produce them (early requests advanced 0.10 m)."""
    cell = fw.cells(fw.FIT_EPISODES)
    observed = {}
    for episode, where in cell.items():
        latency = TRUE[f"latency_{where.latency_class}_sec"]
        slide = ce.slide_sec(early_advance) if where.phase == fw.EARLY else FULL
        observed[episode] = _obs(latency, latency + slide + TRUE["hand_back_settle_sec"])
    return observed, cell


def _record(episode, attempt=0, latency=0.5, measures=1):
    measure = {"attempt": 1, "hand_back_latency_sec": latency, "c_min_m": 0.4,
               "legs_sec": {"HAND_BACK": 4.0, "CARRY": 2.5, "BASE_BACK": 1.5},
               "request_t": 100.0, "end_t": 108.0, "ended": "returned"}
    return {"attempt": attempt, "episode_id": episode, "repetition": 0,
            "measures": [measure] * measures}


def _write(directory, records, rows):
    directory.mkdir(parents=True, exist_ok=True)
    with (directory / fw.RECORDS_NAME).open("w") as handle:
        for record in records:
            handle.write(json.dumps(record, sort_keys=True) + "\n")
    with (directory / fw.ROWS_NAME).open("w", newline="") as handle:
        writer = csv.DictWriter(handle, ["episode_id", "attempt", "repetition", "outcome"])
        writer.writeheader()
        writer.writerows(rows)


def _row(episode, attempt=0, outcome="withdrawn"):
    return {"episode_id": episode, "attempt": attempt, "repetition": 0, "outcome": outcome}


# ---- the split and the cells ----------------------------------------------------------------


def test_fit_and_check_split_the_twelve_withdrawals_as_the_note_says():
    assert sorted(fw.FIT_EPISODES + fw.CHECK_EPISODES) == list(range(12))
    assert fw.CHECK_EPISODES == (0, 5, 7, 10)


def test_a_cell_is_read_from_the_script():
    cell = fw.cells(tuple(range(12)))

    assert [cell[e].phase for e in (0, 1, 2)] == [fw.EARLY, fw.MIDDLE, fw.LATE]
    assert [e for e in cell if cell[e].paused] == [1, 7]
    # Still: after the reach ended, or under the pause. Moving: every other request.
    assert [e for e in cell if cell[e].latency_class == ce.STILL] == [1, 2, 5, 7, 8, 11]


def test_a_script_without_one_request_has_no_cell():
    with pytest.raises(ValueError, match="one request"):
        fw.cell_of(json.dumps([{"field": "valid", "value": True, "clock": "delivery",
                                "from": 0.0}]))


# ---- the fit --------------------------------------------------------------------------------


def test_the_fit_recovers_the_parameters_that_made_the_records():
    observed, cell = _made_up()

    params, notes = fw.fit(observed, cell)

    assert params == pytest.approx(TRUE, abs=1e-3)
    assert not any("NOT below" in note for note in notes)


def test_each_latency_is_the_mean_of_its_own_class():
    observed, cell = _made_up()
    observed[3] = _obs(1.5, observed[3].hand_back_sec)  # one moving episode reads slower

    params, _ = fw.fit(observed, cell)

    assert params["latency_moving_sec"] == pytest.approx((0.7 * 3 + 1.5) / 4, abs=1e-3)
    assert params["latency_still_sec"] == pytest.approx(0.4)


def test_an_early_request_with_a_full_slide_is_reported_as_unsupported():
    observed, cell = _made_up(early_advance=sim.RETREAT_DISTANCE_M)

    _, notes = fw.fit(observed, cell)

    assert sum("NOT below" in note for note in notes) == 3


def test_the_fit_needs_every_kind_of_episode():
    observed, cell = _made_up()
    late = [e for e in observed if cell[e].phase == fw.LATE]

    with pytest.raises(ValueError, match="settling"):
        fw.fit({e: o for e, o in observed.items() if e not in late}, cell)


# ---- the records ----------------------------------------------------------------------------


def test_an_observation_is_the_records_one_request():
    seen = fw.observation(_record(3, latency=0.6), "withdrawn")

    assert seen == fw.Observation(True, 0.6, 4.0, 2.5, 1.5, 8.0, 0.4)
    assert fw.observation(_record(3), "failed").completed is False
    with pytest.raises(ValueError, match="2 requests"):
        fw.observation(_record(3, measures=2), "withdrawn")


def test_the_final_attempt_of_the_asked_episode_alone_is_read(tmp_path):
    _write(tmp_path, [_record(1, 0, 0.9), _record(1, 1, 0.3), _record(11, 0, 0.8)],
           [_row(1, 0, "bringup_failed"), _row(1, 1), _row(11)])

    assert fw.observe(tmp_path, 1).latency_sec == 0.3
    with pytest.raises(ValueError, match="no row or no record"):
        fw.observe(tmp_path, 2)


def test_episode_4_is_read_from_the_deviations_run(tmp_path):
    _write(tmp_path / "g0b", [_record(e, 0, 0.5) for e in (1, 2)], [_row(1), _row(2)])
    _write(tmp_path / "d1", [_record(4, 0, 0.6)], [_row(4)])

    seen = fw.observations(tmp_path / "g0b", tmp_path / "d1", (1, 4))

    assert (seen[1].latency_sec, seen[4].latency_sec) == (0.5, 0.6)
    with pytest.raises(ValueError, match="D1"):
        fw.observations(tmp_path / "g0b", None, (4,))


# ---- the criteria ---------------------------------------------------------------------------


def _holds(gazebo, kinematic):
    return {name: holds for name, _, _, _, holds in fw.criteria(gazebo, kinematic)}


def test_the_criteria_hold_at_their_tolerances_and_fail_past_them():
    gazebo = _obs(0.5, 4.0, 2.5, 1.5, 0.50)  # 8.0 s: its duration tolerance is 1.6 s

    at = fw.Observation(True, 0.75, 0, 0, 0, 9.6, 0.47)
    past = fw.Observation(False, 0.76, 0, 0, 0, 9.7, 0.46)

    assert all(_holds(gazebo, at).values())
    assert not any(_holds(gazebo, past).values())


def test_a_short_withdrawal_has_one_second_of_duration_tolerance():
    gazebo = _obs(0.5, 2.0, 1.0, 0.5)  # 3.5 s: 20 % is 0.7 s

    assert _holds(gazebo, fw.Observation(True, 0.5, 0, 0, 0, 4.5, 0.5))["duration_sec"]
    assert not _holds(gazebo, fw.Observation(True, 0.5, 0, 0, 0, 4.6, 0.5))["duration_sec"]


def test_a_counterpart_without_a_withdrawal_fails_the_completion():
    assert fw.criteria(_obs(), None) == [("completion", True, None, "equal", False)]


def test_the_check_refuses_to_run_twice(tmp_path, capsys):
    (tmp_path / fw.CHECK_NAME).write_text("seen\n")

    assert fw.run_check(tmp_path / "params.json", tmp_path, tmp_path) == 2
    assert "one time" in capsys.readouterr().err
    assert (tmp_path / fw.CHECK_NAME).read_text() == "seen\n"


# ---- the kinematic counterpart (fit cells only) -----------------------------------------------


@pytest.fixture(scope="module")
def timing():
    return ce.withdrawal_from_values(TRUE)


def test_an_early_request_finds_the_reach_moving_and_slides_what_it_advanced(timing):
    seen, latency_class = fw.counterpart(3, timing)

    advanced = TRUE["advance_rate_mps"] * batch.G0_EARLY_SEC
    assert latency_class == ce.MOVING and seen.completed
    assert seen.latency_sec == 0.7
    assert seen.hand_back_sec == pytest.approx(0.7 + ce.slide_sec(advanced) + 0.1, abs=0.051)
    assert seen.carry_sec == pytest.approx(2.5, abs=0.051)


def test_a_request_under_the_pause_finds_the_tool_still(timing):
    seen, latency_class = fw.counterpart(1, timing)

    # 2.0 s in motion before the pause: 0.20 m advanced, so the slide is the full one.
    assert latency_class == ce.STILL and seen.completed
    assert seen.hand_back_sec == pytest.approx(0.4 + FULL + 0.1, abs=0.051)


def test_a_late_request_finds_the_tool_still_and_slides_the_whole_distance(timing):
    seen, latency_class = fw.counterpart(2, timing)

    assert latency_class == ce.STILL and seen.completed
    assert seen.hand_back_sec == pytest.approx(0.4 + FULL + 0.1, abs=0.051)
    assert seen.duration_sec == pytest.approx(
        seen.hand_back_sec + seen.carry_sec + seen.base_back_sec, abs=1e-6)
    assert 0.17 < seen.c_min_m < 2.0
