"""
Tests for tools/handover_stage2_bags.py (the cause C trace) and handover_survey.bag_messages.

The trace is tested on hand-built event lists (no rclpy); one test reads a
real Stage 0.5 survey bag and is skipped without rclpy or without the bag.
"""

import csv
import importlib.util
import math
from pathlib import Path
import sqlite3
from types import SimpleNamespace

import pytest

PKG = Path(__file__).resolve().parents[1]


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


bags = _load("handover_stage2_bags", PKG / "tools" / "handover_stage2_bags.py")
core = bags.core
CFG = core.default_config()
SURVEY = Path.home() / ".ros" / "handover_results" / "stage0_5" / "scan_survey"
try:
    from rclpy.serialization import serialize_message
except ImportError:  # the ROS Python is not sourced
    serialize_message = None

PERSON = (0.0, 0.0)
FRONT = CFG.footprint[2]  # the footprint's front edge, ahead of the base's origin
STEP = 0.1


def _base_at(clearance_to_knees, facing=0.0):
    """Return the base facing the knees, `clearance_to_knees` in front of them (person at 0)."""
    knees = CFG.person_leg_length + CFG.person_torso_radius
    x = knees + clearance_to_knees + FRONT
    return (x * math.cos(facing), x * math.sin(facing), facing + math.pi)


def _episode(turn_at=None, approach_at=10.0, offer_at=10.4, retreat_at=None, end=30.0,
             near=0.30, after_turn=0.14, turn_deg=45.8, reasons=(), scale_zero=(), mpc=(),
             legs=(), phases=None):
    """Events at STEP: the phases, the base `near` from the knees, the person turning."""
    edges = phases or [(0.0, "TRANSIT"), (approach_at, "APPROACH"), (offer_at, "OFFER")]
    if retreat_at is not None and phases is None:
        edges.append((retreat_at, "RETREAT"))
    events = [(t, "phase", name) for t, name in edges]
    events.append((-1.0, "phase", "AWAY"))
    turned = math.radians(turn_deg)
    for k in range(int(end / STEP) + 1):
        t = round(k * STEP, 6)
        turning = turn_at is not None and t >= turn_at
        facing = turned if turning else 0.0
        # The base stays put; after the turn it is `after_turn` from the turned knees.
        clearance = after_turn if turning else near
        events.append((t, "person", (*PERSON, facing)))
        events.append((t, "base", _base_at(clearance, facing)))
        scale = 0.0 if any(a <= t < b for a, b in scale_zero) else 1.0
        events.append((t, "scale", scale))
        state = next((s for a, b, s in mpc if a <= t < b), "TRACKING")
        events.append((t, "mpc", state))
        speed = next((v for a, b, v in legs if a <= t < b), 0.0)
        events.append((t, "cmd", (speed, 0.0)))
    for t, reason in reasons:
        events.append((t, "reason", reason))
    return events


def test_the_built_base_has_the_built_clearance():
    person = core.PersonState(0.0, 0.0, 0.3, (0.0, 0.0, 0.0), False, False, 0.0)

    assert core.footprint_clearance(_base_at(0.3, 0.3), CFG.footprint, person, CFG) == \
        pytest.approx(0.3, abs=1e-6)


def test_a_turn_after_the_decision_that_brings_the_base_under_the_stop_is_reproduced():
    out = bags.trace(_episode(turn_at=12.0, retreat_at=11.0), CFG)

    assert out["reading"] == "stop reproduced"
    assert out["t_first_under_stop"] == pytest.approx(12.0)
    assert out["first_under_stop_phase"] == "RETREAT"
    assert out["under_stop_sec"] == pytest.approx(18.0)  # 12 s to the end at 30 s
    assert out["turn_deg"] == pytest.approx(45.8) and out["t_turn"] == pytest.approx(12.0)
    assert out["min_clearance_retreat"] == pytest.approx(0.14, abs=1e-4)
    assert out["min_clearance_approach"] == pytest.approx(0.30, abs=1e-4)


def test_a_turn_between_the_approach_and_the_offer_edge_is_still_reproduced():
    out = bags.trace(_episode(turn_at=10.2), CFG)

    assert out["reading"] == "stop reproduced"


def test_a_turn_before_the_approach_edge_flips_the_order():
    out = bags.trace(_episode(turn_at=9.0), CFG)

    assert out["reading"] == "order flipped"


def test_the_last_approach_edge_is_the_decision():
    phases = [(0.0, "TRANSIT"), (5.0, "APPROACH"), (8.0, "TRANSIT"), (14.0, "APPROACH"),
              (14.4, "OFFER")]

    out = bags.trace(_episode(turn_at=9.0, phases=phases), CFG)

    assert out["t_approach"] == pytest.approx(14.0) and out["approach_edges"] == 2
    assert out["reading"] == "order flipped"  # the re-choice saw the turn
    assert out["t_offer"] == pytest.approx(14.4)


def test_a_reach_that_stays_above_the_stop_distance():
    out = bags.trace(_episode(turn_at=12.0, after_turn=0.16, reasons=[(0.0, "")]), CFG)

    assert out["reading"] == "reach stays above"
    assert out["under_stop_sec"] == 0.0 and out["t_first_under_stop"] is None


def test_the_measured_stop_counts_at_a_true_clearance_of_0_16_m():
    out = bags.trace(_episode(turn_at=12.0, after_turn=0.16,
                              reasons=[(0.0, ""), (13.0, "stop distance"), (15.0, "")]), CFG)

    assert out["reading"] == "stop reproduced"
    assert out["stop_reason_sec"] == pytest.approx(2.0)
    assert out["t_first_stop_reason"] == pytest.approx(13.0)
    assert out["reasons"] == "stop distance"


def test_a_stop_reason_before_the_decision_does_not_count():
    out = bags.trace(_episode(turn_at=12.0, after_turn=0.16,
                              reasons=[(3.0, "stop distance"), (4.0, "")]), CFG)
    assert out["reasons"] == ""

    assert out["reading"] == "reach stays above" and out["stop_reason_sec"] == 0.0


def test_a_paused_mpc_under_a_zero_gate_scale_in_retreat_is_blocked():
    paused = bags.trace(_episode(turn_at=12.0, retreat_at=20.0, scale_zero=[(21.0, 24.0)],
                                 mpc=[(21.0, 24.0, "PAUSED")]), CFG)
    tracking = bags.trace(_episode(turn_at=12.0, retreat_at=20.0, scale_zero=[(21.0, 24.0)]),
                          CFG)

    assert paused["blocked_mpc_sec_retreat"] == pytest.approx(3.0)
    assert paused["scale_zero_sec_retreat"] == pytest.approx(3.0)
    assert paused["blocked_mpc_sec_offer"] == 0.0
    assert tracking["blocked_mpc_sec_retreat"] == 0.0


def test_a_leg_commanded_under_a_zero_gate_scale_in_retreat_is_blocked():
    moving = bags.trace(_episode(turn_at=12.0, retreat_at=20.0, scale_zero=[(21.0, 24.0)],
                                 legs=[(21.0, 24.0, 0.2)]), CFG)
    still = bags.trace(_episode(turn_at=12.0, retreat_at=20.0, scale_zero=[(21.0, 24.0)]), CFG)

    assert moving["blocked_leg_sec"] == pytest.approx(3.0)
    assert still["blocked_leg_sec"] == 0.0


def test_an_episode_without_a_facing_change_has_no_turn():
    out = bags.trace(_episode(), CFG)

    assert out["reading"] == "no turn" and out["t_turn"] is None and out["turn_deg"] == 0.0


def test_an_episode_without_an_approach_edge():
    out = bags.trace(_episode(turn_at=12.0, phases=[(0.0, "TRANSIT")]), CFG)

    assert out["reading"] == "no approach" and out["t_approach"] is None


def test_a_topic_the_bag_lacks_is_not_recorded_not_zero():
    events = [e for e in _episode(turn_at=12.0) if e[1] not in ("scale", "mpc", "reason")]

    out = bags.trace(events, CFG)

    assert out["reading"] == "stop reproduced"  # the clearance alone shows the stop
    assert out["scale_zero_sec_offer"] is None and out["blocked_mpc_sec_retreat"] is None
    assert out["blocked_leg_sec"] is None and out["stop_reason_sec"] is None
    assert out["reasons"] is None
    assert bags.markdown([{**out, "decider": "rule2", "episode_id": "32"}]).count(
        bags.NOT_RECORDED) >= 4


def test_events_take_header_stamps_and_carry_unstamped_messages_on_them():
    stamp = SimpleNamespace(sec=100, nanosec=500000000)
    odom = SimpleNamespace(header=SimpleNamespace(stamp=stamp), pose=SimpleNamespace(
        pose=SimpleNamespace(position=SimpleNamespace(x=1.0, y=2.0),
                             orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))))
    phase = SimpleNamespace(data="APPROACH")
    twist = SimpleNamespace(linear=SimpleNamespace(x=0.3, y=0.4), angular=SimpleNamespace(z=-0.1))

    events = bags.events_of([("/handover_baseline/phase", 5.0, phase), ("/odom", 7.0, odom),
                             ("/cmd_vel", 7.25, twist), ("/scan", 7.3, None)])

    assert events[0] == (98.5, "phase", "APPROACH")  # 2 s of receive time before the stamp
    assert events[1] == (100.5, "base", (1.0, 2.0, 0.0))
    assert events[2][0] == pytest.approx(100.75) and events[2][2] == pytest.approx((0.5, 0.1))
    assert len(events) == 3


def test_a_latched_message_before_the_first_stamp_stays_on_the_sim_clock():
    # rosbag2's receive times are wall clock (~1.8e9 s); the stamps are sim time.
    stamp = SimpleNamespace(sec=40, nanosec=0)
    odom = SimpleNamespace(header=SimpleNamespace(stamp=stamp), pose=SimpleNamespace(
        pose=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0),
                             orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))))
    wall = 1.795e9

    events = bags.events_of([("/handover_safety/scale_reason", wall, SimpleNamespace(data="")),
                             ("/handover_baseline/phase", wall + 0.1,
                              SimpleNamespace(data="TRANSIT")),
                             ("/odom", wall + 0.5, odom)])

    assert [round(t, 6) for t, _, _ in events] == [39.5, 39.6, 40.0]
    assert sorted(events, key=lambda e: e[0]) == events


def test_without_odom_the_reach_is_not_recorded_not_above():
    no_base = [e for e in _episode(turn_at=12.0, after_turn=0.16) if e[1] != "base"]
    no_reason = _episode(turn_at=12.0, after_turn=0.16)  # it has no reason events

    assert bags.trace(no_base, CFG)["reading"] == bags.NOT_RECORDED
    assert bags.trace(no_reason, CFG)["reading"] == bags.NOT_RECORDED


def test_bag_directories_join_their_rows_and_older_runs_are_skipped(tmp_path):
    with (tmp_path / "episodes.csv").open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=["episode_id", "repetition", "attempt",
                                                    "outcome", "policy", "rule_version"])
        writer.writeheader()
        writer.writerow({"episode_id": "32", "repetition": "0", "attempt": "0",
                         "outcome": "handover", "policy": "stage1_seed4", "rule_version": "2"})
        writer.writerow({"episode_id": "33", "repetition": "1", "attempt": "1",
                         "outcome": "stopped", "policy": "", "rule_version": "2"})
    for name in ("bag_32", "bag_33_r1_a1", "bag_32.previous0"):
        (tmp_path / name).mkdir()

    found = bags.episodes(tmp_path)

    assert [(k, row["outcome"], bag.name) for k, row, bag in found] == [
        (("32", "0", "0"), "handover", "bag_32"), (("33", "1", "1"), "stopped", "bag_33_r1_a1")]
    assert [k for k, _, _ in bags.episodes(tmp_path, only=[33])] == [("33", "1", "1")]


def test_a_missing_bag_is_listed_not_a_crash(tmp_path):
    with (tmp_path / "episodes.csv").open("w", newline="") as handle:
        handle.write("episode_id,repetition,attempt,outcome,policy,rule_version\n"
                     "12,0,0,handover,,2\n")

    (row,) = bags.trace_directory(tmp_path, CFG)

    assert row["reading"] == "bag missing" and row["decider"] == "rule2"
    assert "Missing or unreadable bags: 1." in bags.markdown([row])


def _bag(path, records):
    """Write a minimal rosbag2 sqlite3 file of (topic, type, stamp ns, serialized message)."""
    with sqlite3.connect(path) as db:
        db.execute("CREATE TABLE topics (id INTEGER PRIMARY KEY, name TEXT, type TEXT, "
                   "serialization_format TEXT, offered_qos_profiles TEXT)")
        db.execute("CREATE TABLE messages (id INTEGER PRIMARY KEY, topic_id INTEGER, "
                   "timestamp INTEGER, data BLOB)")
        ids = {}
        for topic, kind, stamp, data in records:
            if topic not in ids:
                ids[topic] = len(ids) + 1
                db.execute("INSERT INTO topics VALUES (?, ?, ?, 'cdr', '')",
                           (ids[topic], topic, kind))
            db.execute("INSERT INTO messages (topic_id, timestamp, data) VALUES (?, ?, ?)",
                       (ids[topic], stamp, data))


@pytest.mark.skipif(serialize_message is None, reason="needs rclpy")
def test_bag_messages_keeps_its_default_topics_and_reads_given_ones(tmp_path):
    from std_msgs.msg import Bool, String

    survey = bags.survey
    path = tmp_path / "bag.db3"
    _bag(path, [("/handover_baseline/phase", "std_msgs/msg/String", 1_000_000_000,
                 serialize_message(String(data="TRANSIT"))),
                ("/person/measured/occupied", "std_msgs/msg/Bool", 2_000_000_000,
                 serialize_message(Bool(data=True)))])

    default = survey.bag_messages(path)
    given = survey.bag_messages(path, {"/person/measured/occupied": Bool})
    none = survey.bag_messages(path, {"/odom": Bool})

    assert [(t, s, m.data) for t, s, m in default] == [("/handover_baseline/phase", 1.0,
                                                        "TRANSIT")]
    assert [(t, s, m.data) for t, s, m in given] == [("/person/measured/occupied", 2.0, True)]
    assert none == []


@pytest.mark.skipif(serialize_message is None or not (SURVEY / "bag_4").is_dir(),
                    reason="needs rclpy and the Stage 0.5 scan survey's bags")
def test_a_real_survey_bag_traces_with_its_rows_clearance_and_no_gate_scale():
    rows = {r["episode_id"]: r for r in csv.DictReader((SURVEY / "episodes.csv").open())}
    before = sorted(p.name for p in (SURVEY / "bag_4").iterdir())

    (out,) = bags.trace_directory(SURVEY, CFG, only=[4])

    assert out["reading"] == "no turn" and out["released"]
    traced = min(out[f"min_clearance_{p.lower()}"] for p in bags.TRACED_PHASES
                 if out[f"min_clearance_{p.lower()}"] is not None)
    assert traced == pytest.approx(float(rows["4"]["min_clearance_m"]), abs=1e-4)
    assert out["scale_zero_sec_offer"] is None  # the survey recorded no gate scale
    assert sorted(p.name for p in (SURVEY / "bag_4").iterdir()) == before  # read-only
