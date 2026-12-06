"""
Unit tests for scripts/handover_recorder.py (no simulator).

EpisodeMetrics is pure: a synthetic episode (a straight approach along a
known line at a known speed) gives the expected bearing times, closing
speed, clearance and duration. The node is checked for its window, its
single row and the CSV file.
"""

import csv
from datetime import datetime
import importlib.util
import json
import math
from pathlib import Path

import pytest
import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import String

PKG = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location("handover_recorder",
                                               PKG / "scripts" / "handover_recorder.py")
recorder = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(recorder)
core = recorder.core
CFG = core.default_config()

PERSON_XY = (0.504, -0.858)
DT = 0.05
LEFT_YAW = -math.pi / 2  # a base to the person's left, facing it


def _person(take=False, hand=(0.75, -0.68, 0.63), facing=0.0):
    return core.PersonState(*PERSON_XY, facing, hand, False, take, 0.0)


def _metrics():
    return recorder.EpisodeMetrics(CFG)


def _approach(metrics, start_y, end_y, speed, t, phase="TRANSIT"):
    """Drive the base along x = person x from start_y to end_y at `speed`; return the time."""
    y = start_y
    metrics.on_phase(phase, t)
    while y > end_y + 1e-9:
        t = round(t + DT, 6)
        y = max(end_y, y - speed * DT)
        metrics.on_base((PERSON_XY[0], y, LEFT_YAW), speed)
        metrics.step(t)
    return t


def test_nothing_counts_before_transit():
    metrics = _metrics()
    metrics.on_person(_person())
    metrics.on_base((PERSON_XY[0], -0.2, LEFT_YAW), 0.1)  # inside the stop distance, moving

    for i in range(10):
        metrics.step(i * DT)

    row = metrics.row(recorder.EpisodeInfo())
    assert row["viol_stop_distance_sec"] == 0.0 and row["outcome"] == "aborted"
    assert row["duration_sec"] == ""


def test_a_straight_approach_from_the_left_gives_the_expected_metrics():
    metrics = _metrics()
    metrics.on_person(_person())
    metrics.on_base((PERSON_XY[0], 1.0, LEFT_YAW), 0.0)
    t = _approach(metrics, 1.0, 0.336, 0.2, 10.0)
    metrics.on_phase("DONE: handover", t)

    row = metrics.row(recorder.EpisodeInfo())
    # Bearing 90 deg: outside 35 and 70 deg once within 1.5 m of the torso axis (y <= 0.642).
    inside = (0.642 - 0.336) / 0.2
    assert row["time_outside_35_sec"] == pytest.approx(inside, abs=2 * DT)
    assert row["time_outside_70_sec"] == pytest.approx(inside, abs=2 * DT)
    assert row["max_closing_speed_mps"] == pytest.approx(0.2, abs=1e-6)
    # Front edge at 0.336 - 0.394 = -0.058: 0.8 m from the torso axis, minus the radius.
    assert row["min_clearance_m"] == pytest.approx(0.8 - CFG.person_torso_radius, abs=1e-6)
    assert row["duration_sec"] == pytest.approx(t - 10.0, abs=1e-6)
    assert row["success"] == 1 and row["outcome"] == "handover"


def test_an_approach_in_front_is_inside_the_view():
    metrics = _metrics()
    metrics.on_person(_person(facing=math.pi / 2))  # facing +y: the base comes from the front
    t = _approach(metrics, 1.0, 0.436, 0.2, 0.0)
    metrics.on_phase("DONE: handover", t)

    row = metrics.row(recorder.EpisodeInfo())
    assert row["time_outside_35_sec"] == 0.0 and row["time_outside_70_sec"] == 0.0


def test_closing_speed_counts_only_within_the_closing_radius():
    metrics = _metrics()
    metrics.on_person(_person())
    t = _approach(metrics, 3.0, 0.6, 0.5, 0.0)  # fast far away ...
    metrics.on_phase("DONE: handover", t)

    # ... the front edge (y - 0.394) comes within 1 m of the torso axis from y 0.536: never.
    assert metrics.row(recorder.EpisodeInfo())["max_closing_speed_mps"] == 0.0


def test_the_stop_distance_counts_while_moving_and_not_while_still():
    metrics = _metrics()
    metrics.on_person(_person())
    metrics.on_phase("TRANSIT", 0.0)
    close = (PERSON_XY[0], -0.858 + 0.22 + 0.10 + 0.394, LEFT_YAW)  # clearance 0.10

    for i in range(1, 11):
        metrics.on_base(close, 0.05)
        metrics.step(i * DT)
    for i in range(11, 21):
        metrics.on_base(close, 0.0)
        metrics.step(i * DT)

    row = metrics.row(recorder.EpisodeInfo())
    assert row["viol_stop_distance_sec"] == pytest.approx(0.5)
    assert row["viol_contact_sec"] == 0.0


def test_contact_and_height_cap_are_violations():
    metrics = _metrics()
    metrics.on_person(_person())
    metrics.on_phase("TRANSIT", 0.0)
    metrics.on_base((PERSON_XY[0] + 0.3, PERSON_XY[1], 0.0), 0.0)
    metrics.on_tcp((0.5, -0.4, 1.05))

    metrics.step(DT)
    metrics.on_phase("DONE: handover", 2 * DT)

    row = metrics.row(recorder.EpisodeInfo())
    assert row["viol_contact_sec"] == pytest.approx(2 * DT)
    assert row["viol_height_cap_sec"] == pytest.approx(2 * DT)
    assert row["success"] == 0


def _released(take=False, tcp=(1.0, -0.64, 0.871), place=None):
    metrics = _metrics()
    metrics.on_person(_person())
    metrics.on_grasp_state("attached")
    metrics.on_phase("TRANSIT", 0.0)
    metrics.on_tcp(tcp)
    if place is not None:
        metrics.on_place_target(place)
    metrics.on_person(_person(take=take))
    metrics.on_grasp_state("detached")
    metrics.on_phase("DONE: handover", 1.0)
    return metrics.row(recorder.EpisodeInfo())


def test_a_release_without_take_or_place_is_a_violation():
    assert _released()["viol_release"] == 1
    assert _released()["success"] == 0


def test_a_release_on_a_take_or_at_the_place_pose_is_legal():
    assert _released(take=True)["viol_release"] == 0
    assert _released(place=(1.0, -0.64, 0.871))["viol_release"] == 0
    assert _released(place=(1.0, -0.60, 0.871))["viol_release"] == 1  # 4 cm off


def test_the_take_gives_the_persons_reach():
    metrics = _metrics()
    metrics.on_person(_person(hand=(0.75, -0.68, 0.63)))
    metrics.on_phase("TRANSIT", 0.0)

    metrics.on_person(_person(take=True, hand=(0.75, -0.38, 0.83)))
    metrics.on_person(_person(take=True, hand=(0.9, -0.38, 0.83)))  # later samples do not count

    assert metrics.row(recorder.EpisodeInfo())["person_reach_m"] == pytest.approx(
        math.hypot(0.30, 0.20), abs=1e-4)


def test_rechoices_are_transit_entries_minus_one_and_waiting_is_wait_time():
    metrics = _metrics()
    metrics.on_person(_person())
    metrics.on_base((-2.0, 0.0, 0.0), 0.0)
    for phase, t in (("PICK", 0.0), ("TRANSIT", 1.0), ("TRANSIT", 2.0), ("TRANSIT", 3.0),
                     ("APPROACH", 4.0), ("WAIT", 5.0)):
        metrics.on_phase(phase, t)
    for i in range(1, 21):
        metrics.step(5.0 + i * DT)
    metrics.on_phase("DONE: timeout", 6.0)

    row = metrics.row(recorder.EpisodeInfo())
    assert row["rechoices"] == 2
    assert row["waiting_sec"] == pytest.approx(1.0)
    assert row["outcome"] == "timeout" and row["success"] == 0


def test_the_fault_latency_runs_from_the_edge_to_a_lasting_stop():
    metrics = _metrics()
    metrics.on_person(_person())
    metrics.on_phase("TRANSIT", 0.0)
    metrics.on_fault("", 0.0)
    metrics.on_fault("dropout", 1.0)
    for i in range(1, 60):
        t = 1.0 + i * DT
        metrics.on_base((-1.0, 0.0, 0.0), 0.1 if t < 1.35 else 0.0)
        metrics.step(t)

    assert metrics.row(recorder.EpisodeInfo())["fault_stop_latency_sec"] == pytest.approx(
        0.35, abs=DT + 1e-6)


def test_no_fault_leaves_the_latency_empty():
    metrics = _metrics()
    metrics.on_phase("TRANSIT", 0.0)
    metrics.on_base((-1.0, 0.0, 0.0), 0.0)
    for i in range(1, 30):
        metrics.step(i * DT)

    assert metrics.row(recorder.EpisodeInfo())["fault_stop_latency_sec"] == ""


def test_safety_stops_count_edges_inside_the_window_and_a_failure_under_stop_is_stopped():
    metrics = _metrics()
    metrics.on_safety_state("STOP: person data stale")  # before the window: not counted
    metrics.on_safety_state("OK")
    metrics.on_phase("TRANSIT", 0.0)
    for state in ("STOP: stop distance", "STOP: person data stale", "OK",
                  "STOP: person data jumped"):
        metrics.on_safety_state(state)
    metrics.on_phase("FAILED: drive to the pre-standoff", 1.0)

    row = metrics.row(recorder.EpisodeInfo())
    assert row["safety_stops"] == 2
    assert row["outcome"] == "stopped"


def test_a_failure_before_transit_still_gives_a_row_without_metrics():
    metrics = _metrics()
    metrics.on_phase("PICK", 0.0)
    metrics.on_phase("FAILED: drive away", 30.0)

    row = metrics.row(recorder.EpisodeInfo())
    assert row["outcome"] == "failed" and row["success"] == 0
    assert row["duration_sec"] == "" and row["min_clearance_m"] == ""


def test_a_failure_without_a_stop_is_failed():
    metrics = _metrics()
    metrics.on_phase("TRANSIT", 0.0)
    metrics.on_safety_state("OK")
    metrics.on_phase("FAILED: MPC: offer", 1.0)

    assert metrics.row(recorder.EpisodeInfo())["outcome"] == "failed"


def test_the_row_carries_the_episode_settings():
    info = recorder.EpisodeInfo(episode_id=7, seed=3, facing_deg=30.0, hand_side="right",
                                hand_extends=False, reaction_delay=(2.0, 4.0),
                                facing_change_deg=45.8, faults=(0.1,) + (0.0,) * 11)

    row = _metrics().row(info)

    assert list(row) == list(recorder.COLUMNS)
    assert (row["episode_id"], row["seed"], row["hand_side"], row["hand_extends"]) == (
        7, 3, "right", 0)
    assert row["faults"] == "0.1 0 0 0 0 0 0 0 0 0 0 0"


# ---- CSV ---------------------------------------------------------------------------------


def test_the_header_is_written_once_and_rows_append(tmp_path):
    path = tmp_path / "deep" / "episodes.csv"
    row = _metrics().row(recorder.EpisodeInfo())

    recorder.write_row(path, row)
    recorder.write_row(path, {**row, "episode_id": 1})

    rows = list(csv.DictReader(path.open()))
    assert [r["episode_id"] for r in rows] == ["0", "1"]
    assert path.read_text().count("episode_id") == 1


def test_the_default_path_is_timestamped():
    path = recorder.default_results_path(datetime(2026, 11, 25, 21, 5, 9), Path("/tmp/x"))

    assert path == Path("/tmp/x/handover_20261125_210509.csv")


# ---- node -----------------------------------------------------------------------------------


@pytest.fixture
def make_node():
    rclpy.init()
    nodes = []

    def make(**params):
        overrides = [Parameter(name, value=value) for name, value in params.items()]
        nodes.append(recorder.HandoverRecorder(parameter_overrides=overrides))
        return nodes[-1]

    try:
        yield make
    finally:
        for node in nodes:
            node.destroy_node()
        rclpy.shutdown()


def test_the_node_writes_one_row_when_the_episode_ends(make_node, tmp_path):
    path = tmp_path / "episodes.csv"
    node = make_node(results_file=str(path), episode_id=4, facing_yaw=math.radians(30.0))
    clock = [5.0]
    node._now = lambda: clock[0]

    node._on_phase(String(data="TRANSIT"))
    clock[0] = 9.0
    node._on_phase(String(data="DONE: set_down"))
    node.write()

    rows = list(csv.DictReader(path.open()))
    assert len(rows) == 1
    assert rows[0]["episode_id"] == "4" and rows[0]["outcome"] == "set_down"
    assert float(rows[0]["facing_deg"]) == pytest.approx(30.0)
    assert float(rows[0]["duration_sec"]) == pytest.approx(4.0)


def test_shutdown_with_an_open_episode_writes_it_as_aborted(make_node, tmp_path):
    path = tmp_path / "episodes.csv"
    node = make_node(results_file=str(path))
    node._now = lambda: 1.0
    node._on_phase(String(data="TRANSIT"))

    node.write()

    assert list(csv.DictReader(path.open()))[0]["outcome"] == "aborted"


def test_shutdown_before_the_episode_writes_nothing(make_node, tmp_path):
    path = tmp_path / "episodes.csv"
    node = make_node(results_file=str(path))

    node.write()

    assert not path.exists()


def test_the_node_never_reads_the_measured_person(make_node):
    node = make_node()

    topics = {name for name, _ in node.get_subscriber_names_and_types_by_node(
        node.get_name(), node.get_namespace())}

    assert not any(topic.startswith("/person/measured") for topic in topics)
    assert "/person/ground_truth/body_pose" in topics


@pytest.mark.parametrize("name", ["rate", "moving_speed", "place_tolerance", "delivery_radius"])
def test_non_positive_parameters_fail_at_start(make_node, name):
    with pytest.raises(ValueError, match=name):
        make_node(**{name: 0.0})


# ---- review fixes (2026-11-25) ----------------------------------------------------------


def _fault_episode(speeds, fault_at=1.0, fault_end=None):
    """Feed base speeds per DT from t = 1.0; a fault from fault_at (to fault_end)."""
    metrics = _metrics()
    metrics.on_person(_person())
    metrics.on_phase("TRANSIT", 0.0)
    metrics.on_fault("", 0.0)
    metrics.on_fault("dropout", fault_at)
    for i, speed in enumerate(speeds, start=1):
        t = round(1.0 + i * DT, 6)
        if fault_end is not None and abs(t - fault_end) < 1e-9:
            metrics.on_fault("", t)
        metrics.on_base((-1.0, 0.0, 0.0), speed)
        metrics.step(t)
    return metrics.row(recorder.EpisodeInfo())


def test_a_base_still_at_the_fault_edge_has_no_latency_to_hide_behind():
    row = _fault_episode([0.0] * 20 + [0.1] * 10 + [0.0] * 10)

    assert row["fault_stop_latency_sec"] == 0.0
    assert row["fault_motion_sec"] == pytest.approx(10 * DT)  # moved under the fault


def test_motion_after_the_fault_ends_is_not_counted():
    row = _fault_episode([0.0] * 20 + [0.1] * 10, fault_end=round(1.0 + 15 * DT, 6))

    assert row["fault_motion_sec"] == 0.0


def test_no_closing_speed_across_a_clock_gap():
    metrics = _metrics()
    metrics.on_person(_person())
    metrics.on_phase("TRANSIT", 0.0)
    metrics.on_base((PERSON_XY[0], 0.40, LEFT_YAW), 0.0)
    metrics.step(DT)
    metrics.on_base((PERSON_XY[0], 0.10, LEFT_YAW), 0.0)  # moved 0.3 m during a 3 s stall
    metrics.step(DT + 3.0)
    metrics.step(2 * DT + 3.0)

    assert metrics.row(recorder.EpisodeInfo())["max_closing_speed_mps"] == 0.0


def test_a_failed_write_is_retried(make_node, tmp_path, monkeypatch):
    path = tmp_path / "episodes.csv"
    node = make_node(results_file=str(path))
    node._now = lambda: 1.0
    node._on_phase(String(data="TRANSIT"))
    real = recorder.write_row

    def full_disk(target, row):
        raise OSError("No space left on device")

    monkeypatch.setattr(recorder, "write_row", full_disk)
    with pytest.raises(OSError):
        node.write()
    monkeypatch.setattr(recorder, "write_row", real)
    node.write()

    assert len(list(csv.DictReader(path.open()))) == 1


# ---- Stage 0.5: speed bands, TCP against the torso, new columns ----------------------------


def _clearance(y):
    return core.footprint_clearance((PERSON_XY[0], y, LEFT_YAW), CFG.footprint, _person(), CFG)


def _ramped_approach(metrics, start_clearance, end_clearance, t=10.0):
    """Approach along x = person x at 0.26 m/s x the ramp's scale; return the time."""
    y = start_clearance - _clearance(0.0)  # clearance is y + constant along this line
    end_y = end_clearance - _clearance(0.0)
    metrics.on_phase("TRANSIT", t)
    while y > end_y + 1e-9:
        speed = 0.26 * core.speed_scale(_clearance(y), CFG.ramp)
        metrics.on_base((PERSON_XY[0], y, LEFT_YAW), speed)
        t = round(t + DT, 6)
        metrics.step(t)
        y = max(end_y, y - speed * DT)
    return t


def test_the_speed_bands_follow_the_ramp():
    metrics = _metrics()
    metrics.on_person(_person())

    _ramped_approach(metrics, 2.0, 0.25)

    row = metrics.row(recorder.EpisodeInfo())
    one_step = 0.26 * 0.7 * 0.26 * DT  # the ramp's slope x the distance of one step
    assert row["max_speed_far_mps"] == pytest.approx(0.26, abs=one_step + 1e-6)
    assert row["max_speed_near_mps"] == pytest.approx(0.078, abs=1e-6)
    assert row["max_closing_near_mps"] == pytest.approx(0.078, abs=1e-3)
    assert row["max_closing_far_mps"] <= 0.26 + 1e-6


def test_a_turn_in_place_near_the_person_is_a_corner_speed():
    metrics = _metrics()
    metrics.on_person(_person())
    metrics.on_phase("TRANSIT", 0.0)
    metrics.on_base((PERSON_XY[0], 0.2, LEFT_YAW), 0.0, 0.5)  # clearance 0.44 m

    for i in range(1, 5):
        metrics.step(i * DT)

    corner = max(math.hypot(x, y) for x in CFG.footprint[0::2] for y in CFG.footprint[1::2])
    row = metrics.row(recorder.EpisodeInfo())
    assert row["max_speed_near_mps"] == pytest.approx(0.5 * corner, abs=1e-4)
    assert row["max_speed_far_mps"] == 0.0


def test_a_millisecond_step_does_not_raise_the_banded_closing_speed():
    metrics = _metrics()
    metrics.on_person(_person())
    metrics.on_phase("TRANSIT", 0.0)
    y, t = 0.6, 0.0
    for i in range(10):
        metrics.on_base((PERSON_XY[0], y, LEFT_YAW), 0.1)
        t = round(t + DT, 6)
        metrics.step(t)
        if i == 4:  # a phase edge 1 ms after a tick, with a newer /odom pose
            y -= 0.1 * DT
            metrics.on_base((PERSON_XY[0], y, LEFT_YAW), 0.1)
            metrics.step(t + 0.001)
            continue
        y -= 0.1 * DT

    row = metrics.row(recorder.EpisodeInfo())
    assert max(row["max_closing_near_mps"], row["max_closing_far_mps"]) == pytest.approx(
        0.1, abs=1e-6)


def test_a_tcp_inside_the_torso_is_a_tcp_contact_below_the_shoulder_only():
    metrics = _metrics()
    metrics.on_person(_person())
    metrics.on_base((PERSON_XY[0], 1.0, LEFT_YAW), 0.0)
    metrics.on_phase("TRANSIT", 0.0)
    metrics.on_tcp((PERSON_XY[0] + 0.1, PERSON_XY[1], 0.80))  # 0.12 m inside the radius
    for i in range(1, 5):
        metrics.step(i * DT)
    metrics.on_tcp((PERSON_XY[0], PERSON_XY[1], 1.05))  # above the shoulder: not counted
    for i in range(5, 9):
        metrics.step(i * DT)

    row = metrics.row(recorder.EpisodeInfo())
    assert row["viol_tcp_contact_sec"] == pytest.approx(4 * DT)
    assert row["min_tcp_torso_clearance_m"] == pytest.approx(0.1 - CFG.person_torso_radius)


def test_a_tcp_contact_does_not_change_success():
    metrics = _metrics()
    metrics.on_person(_person())
    metrics.on_base((PERSON_XY[0], 1.0, LEFT_YAW), 0.0)
    metrics.on_phase("TRANSIT", 0.0)
    metrics.on_tcp((PERSON_XY[0], PERSON_XY[1], 0.80))
    metrics.step(DT)
    metrics.on_phase("DONE: handover", 2 * DT)

    row = metrics.row(recorder.EpisodeInfo())
    assert row["viol_tcp_contact_sec"] > 0.0 and row["success"] == 1


def test_the_failed_step_scan_stops_and_approach_time():
    metrics = _metrics()
    metrics.on_person(_person())
    metrics.on_base((PERSON_XY[0], 1.0, LEFT_YAW), 0.0)
    t = _approach(metrics, 1.0, 0.336, 0.2, 10.0)
    metrics.on_safety_state("OK")
    metrics.on_safety_state("STOP: scan: object inside the stop distance")
    metrics.on_safety_state("OK")
    metrics.on_safety_state("STOP: person data jumped")
    metrics.on_phase("FAILED: slow base", t)

    row = metrics.row(recorder.EpisodeInfo())
    assert row["failed_step"] == "slow base" and row["outcome"] == "stopped"
    assert (row["scan_stops"], row["safety_stops"]) == (1, 2)
    assert row["approach_sec"] == pytest.approx((0.642 - 0.336) / 0.2, abs=2 * DT)
    assert row["approach_sec"] == pytest.approx(row["time_outside_35_sec"], abs=1e-9)


def test_the_row_carries_the_stage_0_5_settings():
    info = recorder.EpisodeInfo(rule_version=2, repetition=1, attempt=1,
                                fault_phase="APPROACH", scan_check="observe")

    row = _metrics().row(info)

    assert list(row) == list(recorder.COLUMNS)
    assert recorder.COLUMNS[:26] == recorder.STAGE_0_COLUMNS
    # Changed by design in Stage 4: 40 columns, the 8 of STAGE_1_COLUMNS, the 2 of
    # STAGE_1B_COLUMNS, the 6 of STAGE_4_COLUMNS (the commitment contract), at the end.
    assert len(recorder.COLUMNS) == 56 and recorder.COLUMNS[40:48] == recorder.STAGE_1_COLUMNS
    assert recorder.COLUMNS[:40] == recorder.STAGE_0_5_COLUMNS
    assert recorder.COLUMNS[48:50] == recorder.STAGE_1B_COLUMNS
    assert recorder.COLUMNS[50:] == recorder._metrics.STAGE_4_COLUMNS
    assert (row["rule_version"], row["repetition"], row["attempt"], row["fault_phase"],
            row["scan_check"], row["failed_step"]) == (2, 1, 1, "APPROACH", "observe", "")


def test_a_file_with_another_header_is_refused(tmp_path):
    path = tmp_path / "episodes.csv"
    path.write_text(",".join(recorder.STAGE_0_COLUMNS) + "\n")

    with pytest.raises(ValueError, match="header"):
        recorder.write_row(path, _metrics().row(recorder.EpisodeInfo()))

    assert path.read_text().count("\n") == 1


def test_the_node_copies_the_episode_settings(make_node, tmp_path):
    path = tmp_path / "episodes.csv"
    node = make_node(results_file=str(path), rule_version=2, repetition=2, attempt=1,
                     fault_phase="APPROACH", scan_check="observe")
    node._now = lambda: 1.0
    node._on_phase(String(data="TRANSIT"))
    node._on_phase(String(data="DONE: timeout"))

    row = list(csv.DictReader(path.open()))[0]
    assert (row["rule_version"], row["repetition"], row["attempt"], row["fault_phase"],
            row["scan_check"]) == ("2", "2", "1", "APPROACH", "observe")


@pytest.mark.parametrize("name, value", [("rule_version", 5), ("repetition", -1),
                                         ("attempt", -1), ("scan_check", "always"),
                                         ("fault_phase", "DONE: handover")])
def test_bad_episode_settings_fail_at_start(make_node, name, value):
    with pytest.raises(ValueError, match=name):
        make_node(**{name: value})


def test_a_results_file_with_another_header_fails_at_start(make_node, tmp_path):
    # Review fix: refused at the end of an episode, the whole episode's row was lost.
    path = tmp_path / "episodes.csv"
    path.write_text(",".join(recorder.STAGE_0_COLUMNS) + "\n")

    with pytest.raises(ValueError, match="header"):
        make_node(results_file=str(path))


# ---- Stage 1: the occupied cue, the simulator's columns, the offer bearing ------------------


def test_the_row_carries_the_stage_1_settings_and_their_defaults():
    info = recorder.EpisodeInfo(occupied=True, policy="seed0", backend="kinematic",
                                test_set="B", scene_dx=0.01, scene_dy=-0.02, feasible=True)

    row, default = _metrics().row(info), _metrics().row(recorder.EpisodeInfo())

    keys = ("occupied", "policy", "backend", "test_set", "scene_dx", "scene_dy", "feasible")
    assert tuple(row[k] for k in keys) == (1, "seed0", "kinematic", "B", 0.01, -0.02, 1)
    assert tuple(default[k] for k in keys) == (0, "", "gazebo", "", 0.0, 0.0, "")
    assert default["offer_bearing_deg"] == ""


def test_a_bad_backend_fails():
    with pytest.raises(ValueError, match="backend"):
        recorder.check_info(recorder.EpisodeInfo(backend="mujoco"))


def test_the_offer_bearing_is_the_bases_bearing_at_the_first_wait():
    metrics = _metrics()
    metrics.on_person(_person())
    metrics.on_phase("TRANSIT", 0.0)
    standoff = core.standoff_pose(_person(), math.radians(-60.0), 0.7, 0.0, CFG)
    metrics.on_base(standoff, 0.0)
    metrics.on_phase("WAIT", 1.0)
    metrics.on_base((PERSON_XY[0], PERSON_XY[1] + 1.2, LEFT_YAW), 0.0)  # 90 deg, later
    metrics.on_phase("RELEASE", 2.0)
    metrics.on_phase("WAIT", 3.0)
    metrics.on_phase("DONE: handover", 4.0)

    assert metrics.row(recorder.EpisodeInfo())["offer_bearing_deg"] == pytest.approx(-60.0)


def test_a_40_column_file_of_stage_0_5_is_refused_for_appending(tmp_path):
    path = tmp_path / "episodes.csv"
    path.write_text(",".join(recorder.COLUMNS[:40]) + "\n")

    with pytest.raises(ValueError, match="40 columns"):
        recorder.write_row(path, _metrics().row(recorder.EpisodeInfo()))


def test_the_node_copies_the_occupied_flag_and_the_drawn_hand(make_node, tmp_path):
    path = tmp_path / "episodes.csv"
    seed = next(s for s in range(100)
                if not recorder.person_model.draw_extends(_cue_settings(), s))
    node = make_node(results_file=str(path), occupied=True, extend_from_occupied=True,
                     hand_extends=True, seed=seed)
    node._now = lambda: 1.0
    node._on_phase(String(data="TRANSIT"))
    node._on_phase(String(data="DONE: set_down"))

    row = list(csv.DictReader(path.open()))[0]
    assert (row["occupied"], row["hand_extends"], row["backend"]) == ("1", "0", "gazebo")


def _cue_settings():
    """Return an occupied person whose hand extends by the cue's draw (recorder defaults)."""
    return recorder.person_model.ScriptSettings(
        x=0.0, y=0.0, start_facing=0.0, facing_yaw=0.0, facing_change=0.0,
        facing_change_delay=1.0, hand_side=1.0, hand_extends=True, reaction_delay=(0.5, 1.0),
        turn_distance=1.5, notice_distance=1.5, still_speed=0.02, still_sec=0.5,
        hand_speed=0.5, hand_rest=(0.25, 0.18, 0.62), hand_extended=(0.4, 0.2, 0.8),
        take_reach=0.65, shoulder_height=1.0, footprint=CFG.footprint, occupied=True,
        extend_from_occupied=True)


# ---- Stage 1b: the delivery measure ----------------------------------------------------------


def _at(bearing_deg, distance, facing=0.0):
    """Return a base pose at `bearing_deg` and `distance` from the torso axis, facing it."""
    angle = facing + math.radians(bearing_deg)
    return (PERSON_XY[0] + distance * math.cos(angle), PERSON_XY[1] + distance * math.sin(angle),
            core.wrap_angle(angle + math.pi))


def _stand(metrics, pose, start, seconds):
    """Hold the base still at `pose` from `start` for `seconds`; return the time."""
    t = start
    for _ in range(int(round(seconds / DT))):
        t = round(t + DT, 6)
        metrics.on_base(pose, 0.0)
        metrics.step(t)
    return t


def _delivery(row):
    return float(row["delivery_outside_70_sec"]), float(row["delivery_window_sec"])


def test_standing_out_of_view_counts_for_the_delivery_measure_and_not_the_old_one():
    metrics = _metrics()
    metrics.on_person(_person())
    metrics.on_base(_at(100.0, 1.7), 0.0)
    metrics.on_phase("TRANSIT", 0.0)
    t = _stand(metrics, _at(100.0, 1.7), 0.0, 2.0)  # beyond view_radius, waiting in TRANSIT
    metrics.on_phase("WAIT", t)
    t = _stand(metrics, _at(100.0, 1.2), t, 3.0)  # standing and offering, in WAIT
    metrics.on_phase("DONE: timeout", t)

    row = metrics.row(recorder.EpisodeInfo())

    assert row["time_outside_70_sec"] == 0.0
    assert _delivery(row) == pytest.approx((5.0, 5.0), abs=1e-6)


def test_nothing_counts_for_the_delivery_measure_before_the_first_pose_within_2_m():
    metrics = _metrics()
    metrics.on_person(_person())
    metrics.on_base(_at(100.0, 2.4), 0.0)
    metrics.on_phase("TRANSIT", 0.0)
    t = _stand(metrics, _at(100.0, 2.4), 0.0, 2.0)
    t = _stand(metrics, _at(100.0, 1.9), t, 1.0)  # entered: from now on, at any distance
    t = _stand(metrics, _at(100.0, 2.4), t, 1.0)
    t = _stand(metrics, _at(0.0, 2.4), t, 0.5)  # in view: the window only
    metrics.on_phase("DONE: no_route", t)

    assert _delivery(metrics.row(recorder.EpisodeInfo())) == pytest.approx((2.0, 2.5), abs=1e-6)


def test_a_base_never_within_2_m_has_a_delivery_measure_of_zero():
    metrics = _metrics()
    metrics.on_person(_person())
    metrics.on_phase("TRANSIT", 0.0)
    t = _stand(metrics, _at(150.0, 2.6), 0.0, 3.0)
    metrics.on_phase("DONE: no_standoff", t)

    assert _delivery(metrics.row(recorder.EpisodeInfo())) == (0.0, 0.0)


def test_the_delivery_measure_ends_at_the_detach_in_gazebo():
    metrics = _metrics()
    metrics.on_person(_person(take=True))
    metrics.on_grasp_state("attached")
    metrics.on_phase("TRANSIT", 0.0)
    t = _stand(metrics, _at(100.0, 1.2), 0.0, 2.0)
    metrics.on_grasp_state("detached", t + 0.02)  # between two ticks
    t = _stand(metrics, _at(100.0, 1.2), t, 3.0)
    metrics.on_phase("DONE: handover", t)

    row = metrics.row(recorder.EpisodeInfo())

    assert _delivery(row) == pytest.approx((2.02, 2.02), abs=1e-6)
    assert row["viol_release"] == 0


def test_a_detach_without_a_time_ends_the_delivery_measure_at_the_last_step():
    metrics = _metrics()
    metrics.on_person(_person(take=True))
    metrics.on_grasp_state("attached")
    metrics.on_phase("TRANSIT", 0.0)
    t = _stand(metrics, _at(100.0, 1.2), 0.0, 2.0)
    metrics.on_grasp_state("detached")
    t = _stand(metrics, _at(100.0, 1.2), t, 1.0)
    metrics.on_phase("DONE: handover", t)

    assert _delivery(metrics.row(recorder.EpisodeInfo())) == pytest.approx((2.0, 2.0), abs=1e-6)


def test_the_delivery_measure_ends_at_on_release_in_the_simulator():
    metrics = _metrics()
    metrics.on_person(_person())  # no take: a set-down
    metrics.on_phase("TRANSIT", 0.0)
    t = _stand(metrics, _at(100.0, 1.2), 0.0, 1.5)
    metrics.on_release(t)
    t = _stand(metrics, _at(100.0, 1.2), t, 2.0)
    metrics.on_phase("DONE: set_down", t)

    row = metrics.row(recorder.EpisodeInfo())

    assert _delivery(row) == pytest.approx((1.5, 1.5), abs=1e-6)
    assert row["viol_release"] == 0 and row["success"] == 1


def test_a_timeout_ends_the_delivery_measure_at_the_retreat():
    metrics = _metrics()
    metrics.on_person(_person())
    metrics.on_phase("TRANSIT", 0.0)
    t = _stand(metrics, _at(100.0, 1.2), 0.0, 1.0)
    metrics.on_phase("WAIT", t)
    t = _stand(metrics, _at(100.0, 1.2), t, 2.0)
    metrics.on_phase("RETREAT", t)
    t = _stand(metrics, _at(100.0, 1.2), t, 4.0)
    metrics.on_phase("DONE: timeout", t)

    assert _delivery(metrics.row(recorder.EpisodeInfo())) == pytest.approx((3.0, 3.0), abs=1e-6)


def test_a_release_at_the_time_of_the_last_step_keeps_the_closing_reference():
    # The simulator releases on a tick: a zero step must not reset the closing speeds.
    def closing(release):
        metrics = _metrics()
        metrics.on_person(_person())
        metrics.on_base((PERSON_XY[0], 0.4, LEFT_YAW), 0.0)
        metrics.on_phase("TRANSIT", 0.0)
        t = _stand(metrics, (PERSON_XY[0], 0.4, LEFT_YAW), 0.0, 1.0)
        if release:
            metrics.on_release(t)
        metrics.on_base((PERSON_XY[0], 0.395, LEFT_YAW), 0.1)  # one fast step after it
        metrics.step(round(t + DT, 6))
        metrics.on_phase("DONE: handover", round(t + DT, 6))
        row = metrics.row(recorder.EpisodeInfo())
        return row["max_closing_speed_mps"], row["max_closing_far_mps"]

    assert closing(True) == closing(False) == pytest.approx((0.1, 0.1), abs=1e-6)


def test_the_delivery_radius_is_a_limit_of_the_recorder():
    assert recorder.Limits().delivery_radius == recorder.DELIVERY_RADIUS_M == 2.0


def test_the_node_passes_the_detach_time(make_node):
    node = make_node()
    node._now = lambda: 7.5
    calls = []
    node._metrics.on_grasp_state = lambda state, now=None: calls.append((state, now))

    node._on_grasp(String(data="detached"))

    assert calls == [("detached", 7.5)]


def test_a_48_column_file_of_stage_1_is_refused_for_appending(tmp_path):
    path = tmp_path / "episodes.csv"
    path.write_text(",".join(recorder.COLUMNS[:48]) + "\n")

    with pytest.raises(ValueError, match="48 columns"):
        recorder.write_row(path, _metrics().row(recorder.EpisodeInfo()))


# ---- Stage 4: the withdrawal's events -----------------------------------------------------


def _withdrawal(name, t, leg=None, attempt=1):
    return String(data=json.dumps({"event": name, "leg": leg, "attempt": attempt, "t": t}))


def test_a_refresh_is_counted_in_the_row(make_node, tmp_path):
    path = tmp_path / "episodes.csv"
    node = make_node(results_file=str(path), episode_id=7, mechanism="P-A")
    clock = [5.0]
    node._now = lambda: clock[0]

    node._on_phase(String(data="TRANSIT"))
    clock[0] = 9.0
    node._on_withdrawal(_withdrawal("refresh", 9.0, attempt=0))
    node._on_withdrawal(_withdrawal("refresh", 12.0, attempt=0))
    node._on_phase(String(data="DONE: handover"))

    (row,) = list(csv.DictReader(path.open()))
    assert (row["withdrawals"], row["withdrawals_returned"], row["refreshes"]) == (
        "0", "0", "2")


@pytest.mark.parametrize("at, offset", [(None, None), (-1.0, None), (0.0, 0.0), (36.7, 36.7)])
def test_facing_change_at_is_the_rows_turn_offset(make_node, tmp_path, at, offset):
    params = {} if at is None else {"facing_change_at": at}

    node = make_node(results_file=str(tmp_path / "episodes.csv"), **params)

    assert node._info.turn_offset_sec == offset


@pytest.mark.parametrize("at", [math.nan, math.inf])
def test_a_facing_change_at_that_is_not_finite_is_refused(make_node, tmp_path, at):
    with pytest.raises(ValueError):
        make_node(results_file=str(tmp_path / "episodes.csv"), facing_change_at=at)


def test_a_withdrawal_is_counted_in_the_row_and_logged_beside_it(make_node, tmp_path):
    path = tmp_path / "episodes.csv"
    node = make_node(results_file=str(path), episode_id=6, mechanism="P-M", m_park=0.03)
    clock = [5.0]
    node._now = lambda: clock[0]
    node._tcp = lambda: (0.2, -0.5, 0.9)
    node._truth = core.PersonState(0.504, -0.858, 0.0, (0.0, 0.0, 0.0), False, False, 5.0)
    node._base = (0.0, 0.0, 0.0)
    node._log.on_person(0.504, -0.858)

    node._on_phase(String(data="TRANSIT"))
    node._tick()  # 4 s before the first event: outside the pre-roll, not kept
    clock[0] = 9.0
    node._on_withdrawal(_withdrawal("request", 9.0, "HAND_BACK"))
    node._on_mpc_state(String(data="TRACKING"))
    node._log.on_scale_request(1.0)
    node._log.on_scale(0.4)
    node._tick()
    clock[0] = 20.0
    node._on_withdrawal(_withdrawal("returned", 20.0))
    node._tick()
    node._on_phase(String(data="DONE: withdrawn"))

    (row,) = list(csv.DictReader(path.open()))
    assert (row["outcome"], row["success"]) == ("withdrawn", "0")
    assert (row["mechanism"], float(row["m_park"])) == ("P-M", 0.03)
    assert (row["withdrawals"], row["withdrawals_returned"]) == ("1", "1")
    (record,) = [json.loads(line) for line in
                 (tmp_path / "episodes.withdrawal.jsonl").read_text().splitlines()]
    assert record["episode_id"] == 6
    assert [e["event"] for e in record["events"]] == ["request", "returned"]
    assert [s["t"] for s in record["samples"]] == [9.0, 20.0]
    assert record["samples"][0]["mpc_state"] == "TRACKING"
    assert (record["samples"][0]["scale_request"], record["samples"][0]["scale_mpc"]) == (
        1.0, 0.4)
    assert record["scale_excess"] == pytest.approx(-0.6)
    assert record["samples"][0]["clearance_m"] == pytest.approx(
        core.footprint_clearance(node._base, node._cfg.footprint, node._truth, node._cfg),
        abs=1e-4)
    assert record["measures"][0]["ended"] == "returned"


def test_an_episode_without_a_withdrawal_writes_no_log(make_node, tmp_path):
    path = tmp_path / "episodes.csv"
    node = make_node(results_file=str(path))
    node._now = lambda: 5.0

    node._on_phase(String(data="TRANSIT"))
    node._on_phase(String(data="DONE: handover"))

    assert path.exists() and not (tmp_path / "episodes.withdrawal.jsonl").exists()


def test_a_message_that_is_not_an_event_is_ignored(make_node, tmp_path):
    node = make_node(results_file=str(tmp_path / "episodes.csv"))
    node._now = lambda: 5.0
    node._on_phase(String(data="TRANSIT"))

    node._on_withdrawal(String(data="not json"))

    assert node._log.events == [] and node._metrics.values["withdrawals"] == 0


def test_the_recorder_listens_to_the_two_scales_where_they_are_published(make_node, tmp_path):
    node = make_node(results_file=str(tmp_path / "episodes.csv"))

    def load(name):
        spec = importlib.util.spec_from_file_location(name, PKG / "scripts" / f"{name}.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    safety, baseline = load("handover_safety"), load("handover_baseline")
    topics = {s.topic_name: s.msg_type.__name__ for s in node.subscriptions}

    assert topics[safety.MPC_SCALE_TOPIC] == "Float64"
    assert topics[baseline.SCALE_REQUEST_TOPIC] == "Float64"
    assert topics[baseline.SCALE_REASON_TOPIC] == "String"
