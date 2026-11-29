"""
Unit tests for tools/fit_handover_sim.py: the log parser, the fits and the gate's rules.

Synthetic log lines and rows only; the tests that read the Stage 0.5 result
directories (the logs) skip when ~/.ros/handover_results/stage0_5 is absent.
The gate on the committed fixture is test_handover_episode_fidelity.py.
"""

import csv
import importlib.util
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location("fit_handover_sim",
                                               PKG / "tools" / "fit_handover_sim.py")
fit = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(fit)
RESULTS = fit.RESULTS_ROOT
HAVE_RESULTS = (RESULTS / "v2_r0" / "episodes.csv").exists()


def _line(t, message):
    return f"[handover_baseline.py-6] [INFO] [{t:.6f}] [handover_baseline]: {message}"


LOG = "\n".join([
    "[INFO] [handover_baseline.py-6]: process started with pid [1]",
    _line(100.0, "phase AWAY"),
    _line(100.04, "drive away -> (-2.000, 0.000, 180 deg)"),
    "\x1b[0m" + _line(130.0, "drive away: base at (-1.996, 0.002, -180 deg)"),
    _line(130.0, "phase TRANSIT"),
    _line(130.05, "standoff: bearing -60 deg, 0.70 m, base (1.051, -1.805, 120 deg) "
                  "(offer ok, place ok, offer shift +0.10 m; 13 free)"),
    _line(130.35, "drive to the pre-standoff: via (0.193, -2.017, 120 deg)"),
    _line(130.36, "drive to the pre-standoff (via) -> (0.193, -2.017, 120 deg)"),
    _line(167.0, "drive to the pre-standoff (via): base at (0.190, -2.014, 120 deg)"),
    _line(167.0, "drive to the pre-standoff -> (1.201, -2.065, 120 deg)"),
    _line(183.0, "drive to the pre-standoff: base at (1.199, -2.065, 120 deg)"),
    _line(183.0, "phase APPROACH"),
    _line(183.4, "phase OFFER"),
    _line(183.4, "MPC: offer -> TCP (0.729, -1.148, 0.810) in odom"),
    _line(191.4, "MPC: offer: REACHED, base at (1.135, -1.845, 121 deg)"),
    _line(191.4, "phase WAIT"),
    _line(194.0, "phase RELEASE"),
    _line(194.1, "phase RETREAT"),
    _line(194.1, "MPC: back off -> TCP (0.804, -1.278, 0.810) in odom, 0.150 m at 0.030 m/s"),
    _line(199.4, "MPC: back off: REACHED, base at (1.168, -1.902, 121 deg)"),
    _line(199.8, "Arm -> carry pose"),
    _line(202.2, "carry pose: executed -> SUCCESS"),
    _line(250.0, "phase DONE: handover"),
])


# ---- the log parser ---------------------------------------------------------------------


def test_the_parser_strips_colours_and_keeps_the_baselines_lines():
    events = fit.log_events(LOG)

    assert events[0] == (100.0, "phase AWAY")
    assert (130.0, "drive away: base at (-1.996, 0.002, -180 deg)") in events
    assert all("process started" not in message for _, message in events)


def test_legs_pair_a_start_with_its_arrival():
    legs = fit.legs_of(fit.log_events(LOG))

    assert [leg.label for leg in legs] == ["drive away", "drive to the pre-standoff (via)",
                                           "drive to the pre-standoff"]
    via = legs[1]
    assert via.duration == pytest.approx(167.0 - 130.36)
    assert via.target == pytest.approx((0.193, -2.017, 2.0944), abs=1e-4)
    assert via.end == pytest.approx((0.190, -2.014, 2.0944), abs=1e-4)


def test_the_spans_of_an_episode():
    spans = fit.episode_spans(fit.log_events(LOG))

    assert spans["approach_switch"] == pytest.approx(0.4)
    assert spans["offer_reach"] == pytest.approx(8.0)
    assert spans["release"] == pytest.approx(0.1)
    assert spans["back_off"] == pytest.approx(5.3)
    assert spans["hand_back"] == pytest.approx(0.4)
    assert spans["carry"] == pytest.approx(2.4)
    assert spans["plan"] == [(pytest.approx(0.30), 1)]  # standoff -> drive, one waypoint
    assert spans["offer_travel"] == pytest.approx(((1.201 - 1.135) ** 2
                                                   + (-2.065 + 1.845) ** 2) ** 0.5)


def test_the_log_of_a_row_is_its_final_attempts():
    row = {"episode_id": "17", "repetition": "1", "attempt": "1"}

    assert fit.log_name(row) == "episode_17_r1_a1.log"
    assert fit.log_name({"episode_id": "3", "repetition": "0", "attempt": "0"}) == \
        "episode_3.log"


def test_a_line_fit_recovers_its_line():
    a, b = fit.line_fit([0.1, 0.2, 0.3], [3.0, 7.0, 11.0])

    assert (a, b) == pytest.approx((-1.0, 40.0))


# ---- the gate's rules -------------------------------------------------------------------


def _row(version, rep, eid, outcome="handover", facing="0.0", hand="1", out70="30.0",
         duration="100.0", **values):
    row = {"rule_version": str(version), "repetition": str(rep), "episode_id": str(eid),
           "outcome": outcome, "success": "1" if outcome in ("handover", "set_down") else "0",
           "facing_deg": facing, "hand_side": "left", "hand_extends": hand,
           "reaction_delay_min": "0.5", "reaction_delay_max": "1.0", "facing_change_deg": "0.0",
           "time_outside_70_sec": out70, "duration_sec": duration, "approach_sec": "40.0"}
    return {**row, **values}


def _pairs(rows, changes=None):
    sim_rows = {fit.row_key(r): {**r, **(changes or {}).get(fit.row_key(r), {})} for r in rows}
    return {fit.row_key(r): r for r in rows}, sim_rows


def test_identical_rows_pass_every_rule():
    rows = [_row(v, rep, i) for v in (1, 2) for rep in (0, 1, 2) for i in range(4)]

    results = fit.gate_rules(*_pairs(rows))

    assert [r.name for r in results] == list(fit.RULE_NAMES)
    assert all(r.passed for r in results)


def test_outcome_agreement_under_0_95_fails():
    rows = [_row(v, rep, i) for v in (1, 2) for rep in (0, 1, 2) for i in range(10)]
    changes = {("1", "0", "0"): {"outcome": "timeout"}, ("1", "1", "0"): {"outcome": "timeout"}}

    outcomes = fit.gate_rules(*_pairs(rows, changes))[0]

    assert not outcomes.passed  # 28 of 30 = 0.93 for version 1
    assert any("28/30" in line for line in outcomes.lines)


def test_the_primary_error_counts_repetition_2_only():
    rows = [_row(v, rep, i) for v in (1, 2) for rep in (0, 1, 2) for i in range(2)]
    off_fit = {("1", "0", "0"): {"time_outside_70_sec": "40.0"}}
    off_check = {("1", "2", "0"): {"time_outside_70_sec": "35.0"}}

    assert fit.gate_rules(*_pairs(rows, off_fit))[1].passed
    assert not fit.gate_rules(*_pairs(rows, off_check))[1].passed  # MAE 2.5 s over 2 rows


def test_a_duration_off_by_more_than_10_percent_fails():
    rows = [_row(v, 2, i) for v in (1, 2) for i in range(2)]
    changes = {("2", "2", "0"): {"duration_sec": "125.0"},
               ("2", "2", "1"): {"duration_sec": "120.0"}}

    assert not fit.gate_rules(*_pairs(rows, changes))[2].passed


def test_the_ranking_rule_needs_the_sign_or_a_small_difference():
    rows = ([_row(1, 0, i, out70="40.0") for i in range(3)]
            + [_row(2, 0, i, out70="30.0") for i in range(3)])
    flipped = {("2", "0", str(i)): {"time_outside_70_sec": "45.0"} for i in range(3)}
    ranking = fit.gate_rules(*_pairs(rows, flipped))[3]

    assert not ranking.passed
    assert any("time_outside_70_sec" in line and "FAIL" in line for line in ranking.lines)
    assert fit.gate_rules(*_pairs(rows))[3].passed


# ---- the fixture and the logs (skipped without the Stage 0.5 results) -------------------------


@pytest.mark.skipif(not HAVE_RESULTS, reason="no Stage 0.5 results on this machine")
def test_the_result_directories_give_the_fixtures_rows(tmp_path):
    path = tmp_path / "rows.csv"

    fit.write_fixture(fit.final_gazebo_rows(RESULTS), path)

    with path.open(newline="") as handle:
        rows = list(csv.DictReader(handle))
    assert len(rows) == 204
    assert rows == fit.read_fixture(fit.FIXTURE)


@pytest.mark.skipif(not HAVE_RESULTS, reason="no Stage 0.5 results on this machine")
def test_the_fit_reads_repetitions_0_and_1_only():
    rows = fit.final_gazebo_rows(RESULTS)

    episodes = fit.fit_episodes(rows, RESULTS)

    assert episodes and {e.row["repetition"] for e in episodes} == {"0", "1"}


# ---- Stage 1b: the delivery measure against the scan survey's bags ------------------------------


try:  # the replay decodes the bags with the ROS Python
    from rclpy.serialization import deserialize_message
except ImportError:
    deserialize_message = None

HAVE_BAGS = all((fit.SURVEY_ROOT / f"bag_{e}" / f"bag_{e}_0.db3").exists()
                for e in fit.SURVEY_EPISODES)


def test_the_detach_offset_is_the_logs_release_to_detach_time():
    events = fit.log_events("\n".join([
        _line(10.0, "grasp -> release 'vitamin_bottle' (already detached)"),
        _line(194.0, "phase RELEASE"),
        _line(194.001, "release permitted: the person takes the object"),
        _line(194.11, "grasp -> release 'vitamin_bottle' (detached)"),
        _line(194.12, "phase RETREAT"),
    ]))

    assert fit.detach_offset(events) == pytest.approx(0.11)
    with pytest.raises(ValueError, match="detach"):
        fit.detach_offset(fit.log_events(LOG))  # a RELEASE phase, no detach line


def test_the_survey_fixture_has_the_four_episodes_and_passes_the_self_check():
    rows = fit.read_fixture(fit.SURVEY_FIXTURE)

    assert [r["episode_id"] for r in rows] == [str(e) for e in fit.SURVEY_EPISODES]
    assert list(rows[0]) == list(fit.SURVEY_COLUMNS)
    assert fit.self_check(rows) == []
    assert all(float(r["delivery_window_sec"]) >= float(r["delivery_outside_70_sec"]) >= 0.0
               for r in rows)


def test_the_self_check_names_a_replay_more_than_0_3_s_off():
    rows = [{"episode_id": "4", "time_outside_70_sec": "35.952",
             "replayed_time_outside_70_sec": "36.3"}]

    assert fit.self_check(rows) and "4" in fit.self_check(rows)[0]


def test_the_survey_rule_passes_within_2_s_and_fails_beyond():
    gazebo = [{"episode_id": "4", "facing_deg": "0.0", "delivery_outside_70_sec": "40.0",
               "delivery_window_sec": "54.0"},
              {"episode_id": "12", "facing_deg": "30.0", "delivery_outside_70_sec": "50.0",
               "delivery_window_sec": "51.0"}]

    def simulated(a, b):
        return {"4": {"delivery_outside_70_sec": a, "delivery_window_sec": "52",
                      "outcome": "handover"},
                "12": {"delivery_outside_70_sec": b, "delivery_window_sec": "52",
                       "outcome": "handover"}}

    assert fit.survey_rule(gazebo, simulated("41.9", "48.1")).passed
    assert not fit.survey_rule(gazebo, simulated("42.1", "50")).passed
    assert not fit.survey_rule(gazebo, {"4": simulated("40", "50")["4"]}).passed  # a missing row


def test_the_bags_are_opened_read_only(tmp_path):
    path = tmp_path / "bag.db3"
    import sqlite3
    with sqlite3.connect(path) as writable:
        writable.execute("CREATE TABLE topics (id INTEGER, name TEXT)")

    connection = fit.open_read_only(path)
    try:
        with pytest.raises(sqlite3.OperationalError, match="readonly"):
            connection.execute("INSERT INTO topics VALUES (1, '/odom')")
    finally:
        connection.close()


@pytest.mark.skipif(deserialize_message is None or not HAVE_BAGS,
                    reason="needs rclpy and the Stage 0.5 scan survey's bags")
def test_the_replay_of_the_bags_gives_the_fixture():
    rows = fit.survey_rows(fit.SURVEY_ROOT)

    assert [{k: str(v) for k, v in r.items()} for r in rows] == fit.read_fixture(
        fit.SURVEY_FIXTURE)


def test_a_release_after_the_last_message_still_ends_the_delivery():
    class Metrics:
        def __init__(self):
            self.released = None

        def on_phase(self, phase, now):
            pass

        def on_release(self, now):
            self.released = now

    message = type("Msg", (), {"data": "RELEASE"})()

    metrics = fit.survey.replay([(fit.survey.PHASE_TOPIC, 10.0, message)], 0.11, Metrics(),
                                None)

    assert metrics.released == pytest.approx(10.11)


def test_a_bag_path_with_uri_characters_opens_read_only(tmp_path):
    import sqlite3
    path = tmp_path / "a?b#c.db3"
    with sqlite3.connect(path) as writable:
        writable.execute("CREATE TABLE topics (id INTEGER, name TEXT)")

    connection = fit.open_read_only(path)
    try:
        assert connection.execute("SELECT COUNT(*) FROM topics").fetchone() == (0,)
    finally:
        connection.close()
