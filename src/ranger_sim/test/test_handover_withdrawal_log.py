"""Unit tests for scripts/handover_withdrawal_log.py: the recorder's log of a withdrawal."""

import importlib.util
import json
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location(
    "handover_withdrawal_log", PKG / "scripts" / "handover_withdrawal_log.py")
wl = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(wl)


def _event(name, t, leg=None, attempt=1):
    return {"event": name, "leg": leg, "attempt": attempt, "t": t}


def _sample(t, clearance=0.3, tool=0.5, state="TRACKING"):
    return {"t": t, "clearance_m": clearance, "tool_person_m": tool, "tcp": [0.0, 0.0, 0.9],
            "base_speed_mps": 0.0, "mpc_state": state, "scale_request": 1.0,
            "scale_mpc": 1.0, "scale_reason": ""}


WITHDRAWAL = [
    _event("request", 10.0, "HAND_BACK"), _event("leg_start", 10.0, "HAND_BACK"),
    _event("leg_end", 15.0, "HAND_BACK"), _event("leg_start", 15.0, "CARRY"),
    _event("leg_end", 18.0, "CARRY"), _event("leg_start", 18.0, "BASE_BACK"),
    _event("leg_end", 24.0, "BASE_BACK"), _event("returned", 24.0)]


# ---- events -------------------------------------------------------------------------------


def test_an_event_is_parsed_as_the_driver_sends_it():
    text = json.dumps(_event("request", 12.35, "HAND_BACK"))

    assert wl.parse_event(text) == _event("request", 12.35, "HAND_BACK")


@pytest.mark.parametrize("text", [
    "request", "[]", '{"event": "request"}',
    '{"event": "jump", "leg": null, "attempt": 1, "t": 1.0}',
    '{"event": "request", "leg": null, "attempt": 1, "t": "now"}',
    '{"event": "request", "leg": null, "attempt": 1, "t": true}'])
def test_a_message_that_is_not_an_event_is_refused(text):
    with pytest.raises(ValueError):
        wl.parse_event(text)


def test_a_refresh_is_an_event_that_ends_no_attempt():
    text = json.dumps(_event("refresh", 30.0))

    assert wl.REFRESH == "refresh"
    assert wl.parse_event(text) == _event("refresh", 30.0)
    assert wl.REFRESH not in wl.ENDS


def test_the_log_is_beside_the_results_file():
    assert wl.log_path(Path("/r/episodes.csv")) == Path("/r/episodes.withdrawal.jsonl")


# ---- the log ------------------------------------------------------------------------------


def test_without_an_event_there_is_no_sample_and_no_record():
    log = wl.WithdrawalLog()
    log.step(1.0)

    assert log.samples == [] and log.record(0, 0, 0) is None


def test_the_samples_begin_one_second_before_the_first_event():
    log = wl.WithdrawalLog()
    for tick in range(100):  # 5 s at 20 Hz before the request
        log.on_scale_request(tick / 100)
        log.step(round(tick * 0.05, 3))

    log.on_event(_event("request", 4.96, "HAND_BACK"))
    log.step(5.0)
    log.on_event(_event("returned", 5.02))
    log.step(5.05)

    times = [s["t"] for s in log.samples]
    assert times[0] == pytest.approx(4.0) and times[-2:] == [5.0, 5.05]
    assert len(times) == 22 and times == sorted(times)
    assert log.samples[0]["scale_request"] == 0.8  # as it was then, not at the event


def test_a_sample_holds_the_ground_truth_at_its_tick():
    log = wl.WithdrawalLog()
    log.on_event(_event("request", 10.0, "HAND_BACK"))
    log.on_person(1.0, 0.0)
    log.on_tcp((0.6, 0.3, 0.9))
    log.on_clearance(0.21234)
    log.on_base_speed(0.05)
    log.on_mpc_state("TRACKING")
    log.on_scale_request(0.61234)
    log.on_scale(0.5)
    log.on_scale_reason("ramp")

    log.step(10.05)

    assert log.samples == [{"t": 10.05, "clearance_m": 0.2123, "tool_person_m": 0.5,
                            "tcp": [0.6, 0.3, 0.9], "base_speed_mps": 0.05,
                            "mpc_state": "TRACKING", "scale_request": 0.6123,
                            "scale_mpc": 0.5, "scale_reason": "ramp"}]


def test_a_sample_without_a_measurement_keeps_its_place():
    log = wl.WithdrawalLog()
    log.on_event(_event("pause", 3.0))

    log.step(3.1)

    assert log.samples[0]["clearance_m"] is None and log.samples[0]["tool_person_m"] is None
    assert log.samples[0]["scale_request"] is None and log.samples[0]["scale_mpc"] is None
    assert log.record(4, 1, 2)["scale_excess"] is None
    assert log.record(4, 1, 2)["measures"] == []  # a pause is not a request


def test_the_record_carries_the_episodes_identity_and_round_trips_as_one_line(tmp_path):
    log = wl.WithdrawalLog()
    for event in WITHDRAWAL:
        log.on_event(event)
    log.on_clearance(0.3)
    log.step(10.1)
    path = tmp_path / "deep" / "episodes.withdrawal.jsonl"

    wl.write_record(path, log.record(4, 1, 2))
    wl.write_record(path, log.record(5, 1, 2))

    lines = path.read_text().splitlines()
    first = json.loads(lines[0])
    assert len(lines) == 2 and json.loads(lines[1])["episode_id"] == 5
    assert (first["episode_id"], first["repetition"], first["attempt"]) == (4, 1, 2)
    assert first["events"] == WITHDRAWAL and len(first["samples"]) == 1
    assert first["motion_threshold_m"] == wl.MOTION_THRESHOLD_M


def test_the_scale_excess_is_the_most_the_mpc_got_above_the_request():
    samples = [{**_sample(1.0), "scale_request": 1.0, "scale_mpc": 0.4},
               {**_sample(1.1), "scale_request": 0.0, "scale_mpc": 0.0},
               {**_sample(1.2), "scale_request": 0.5, "scale_mpc": None}]

    assert wl.scale_excess(samples) == 0.0
    assert wl.scale_excess([{**_sample(1.0), "scale_request": 0.2, "scale_mpc": 0.5}]) == 0.3
    assert wl.scale_excess([]) is None


# ---- the measures -------------------------------------------------------------------------


def test_the_measures_of_a_complete_withdrawal():
    samples = [_sample(9.9, 0.50, 0.40), _sample(10.1, 0.22, 0.40),
               _sample(10.6, 0.20, 0.405), _sample(11.2, 0.19, 0.42),
               _sample(20.0, 0.35, 0.80), _sample(25.0, 0.10, 0.10)]

    (measure,) = wl.measures(WITHDRAWAL, samples)

    assert (measure["request_t"], measure["leg"], measure["attempt"]) == (10.0, "HAND_BACK", 1)
    assert (measure["ended"], measure["end_t"]) == ("returned", 24.0)
    assert measure["c_request_m"] == 0.22  # the first sample from the request on
    assert measure["c_min_m"] == 0.19  # the sample after the end is not counted
    assert (measure["tool_request_m"], measure["tool_min_m"]) == (0.40, 0.40)
    assert measure["hand_back_latency_sec"] == pytest.approx(1.2)  # 0.42 >= 0.40 + 0.01
    assert measure["paused_latency_sec"] is None
    assert measure["legs_sec"] == {"HAND_BACK": 5.0, "CARRY": 3.0, "BASE_BACK": 6.0}


def test_the_threshold_decides_the_first_motion_away():
    samples = [_sample(10.1, tool=0.40), _sample(10.6, tool=0.405), _sample(11.2, tool=0.42)]

    (fine,) = wl.measures(WITHDRAWAL, samples, motion_threshold=0.005)
    (coarse,) = wl.measures(WITHDRAWAL, samples, motion_threshold=0.05)

    assert fine["hand_back_latency_sec"] == pytest.approx(0.6)
    assert coarse["hand_back_latency_sec"] is None


def test_a_pause_of_the_mpc_is_timed_from_the_request():
    samples = [_sample(10.1), _sample(10.3, state="PAUSED: scale 0.00"), _sample(10.6)]

    (measure,) = wl.measures(WITHDRAWAL, samples)

    assert measure["paused_latency_sec"] == pytest.approx(0.3)


def test_each_request_is_measured_to_its_own_end():
    events = [_event("request", 10.0, "HAND_BACK"), _event("leg_start", 10.0, "HAND_BACK"),
              _event("cancel", 12.0),
              _event("request", 14.0, "HAND_BACK", attempt=2),
              _event("leg_start", 14.0, "HAND_BACK", attempt=2),
              _event("leg_end", 19.0, "HAND_BACK", attempt=2)]
    samples = [_sample(10.5, 0.30), _sample(11.5, 0.25), _sample(13.0, 0.05),
               _sample(14.5, 0.28), _sample(21.0, 0.26)]

    first, second = wl.measures(events, samples)

    assert (first["ended"], first["c_min_m"], first["legs_sec"]) == ("cancel", 0.25, {})
    assert (second["attempt"], second["ended"], second["end_t"]) == (2, None, None)
    assert second["c_min_m"] == 0.26  # to the last sample: the episode ended first
    assert second["legs_sec"] == {"HAND_BACK": 5.0}


def test_a_request_without_samples_has_no_measurement():
    (measure,) = wl.measures(WITHDRAWAL, [])

    assert measure["c_request_m"] is None and measure["c_min_m"] is None
    assert measure["hand_back_latency_sec"] is None


def test_a_threshold_that_is_not_positive_is_refused():
    with pytest.raises(ValueError):
        wl.measures(WITHDRAWAL, [], motion_threshold=0.0)


def test_the_hard_layers_stops_are_kept_with_their_times_over_the_whole_episode():
    log = wl.WithdrawalLog()
    log.on_safety_state("OK", 1.0)
    log.on_safety_state("STOP: person data stale", 2.5)  # before any event
    log.on_safety_state("STOP: scan: too close", 2.6)  # still stopped: not a second stop
    log.on_safety_state("OK", 3.0)
    log.on_event({"event": "request", "leg": "HAND_BACK", "attempt": 1, "t": 10.0})
    log.on_safety_state("STOP: person data stale", 12.3456)
    log.on_safety_state("OK", 12.5)

    assert log.record(0, 0, 0)["safety_stop_times"] == [2.5, 12.346]


def test_an_episode_without_a_stop_records_none():
    log = wl.WithdrawalLog()
    log.on_safety_state("OK", 1.0)
    log.on_event({"event": "request", "leg": "HAND_BACK", "attempt": 1, "t": 10.0})

    assert log.record(0, 0, 0)["safety_stop_times"] == []
