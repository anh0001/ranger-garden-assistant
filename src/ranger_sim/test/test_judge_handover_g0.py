"""Unit tests for tools/judge_handover_g0.py: the verdict of G0 from its results."""

import csv
import importlib.util
import json
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location(
    "judge_handover_g0", PKG / "tools" / "judge_handover_g0.py")
judge = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(judge)

ROW = {"attempt": "0", "outcome": "withdrawn", "safety_stops": "0", "viol_contact_sec": "0.0",
       "viol_stop_distance_sec": "0.0", "viol_height_cap_sec": "0.0", "viol_release": "0"}


def _event(name, t, leg=None, attempt=1):
    return {"event": name, "leg": leg, "attempt": attempt, "t": t}


def _sample(t, clearance=0.60, tcp=(0.5, 0.0, 0.9), speed=0.0, request=1.0, mpc=1.0):
    return {"t": t, "clearance_m": clearance, "tool_person_m": 0.5, "tcp": list(tcp),
            "base_speed_mps": speed, "mpc_state": "TRACKING", "scale_request": request,
            "scale_mpc": mpc, "scale_reason": ""}


def _ticks(start, end, **fields):
    count = round((end - start) / 0.05)
    return [_sample(round(start + 0.05 * i, 3), **fields) for i in range(count + 1)]


def _record(events, samples, latency=0.7, index=0):
    return {"episode_id": index, "repetition": 0, "attempt": 0, "motion_threshold_m": 0.01,
            "events": events, "samples": samples,
            "measures": [{"hand_back_latency_sec": latency, "tool_request_m": 0.5,
                          "tool_min_m": 0.49, "c_request_m": 0.60, "c_min_m": 0.58}]}


def _withdrawal(latency=0.7, took=11.0, **fields):
    events = [_event("request", 10.0, "HAND_BACK"), _event("leg_start", 10.0, "HAND_BACK"),
              _event("leg_end", 15.0, "HAND_BACK"), _event("leg_start", 15.0, "CARRY"),
              _event("leg_end", 17.5, "CARRY"), _event("leg_start", 17.5, "BASE_BACK"),
              _event("leg_end", 10.0 + took, "BASE_BACK"), _event("returned", 10.0 + took)]
    return _record(events, _ticks(9.0, 10.0 + took, **fields), latency)


def _cancelled(leg, cancel_t, again, extra=()):
    """A withdrawal cancelled at `cancel_t` and requested again at leg `again` at 30 s."""
    events = [_event("request", 10.0, "HAND_BACK"), _event("leg_start", 10.0, "HAND_BACK")]
    if leg != "HAND_BACK":
        events += [_event("leg_end", 15.0, "HAND_BACK"), _event("leg_start", 15.0, "CARRY"),
                   _event("leg_end", 17.5, "CARRY")]
    if leg == "BASE_BACK":
        events += [_event("leg_start", 17.5, "BASE_BACK")]
    events += [_event("cancel", cancel_t), _event("pause", cancel_t),
               _event("request", 30.0, again, 2), _event("leg_start", 30.0, again, 2),
               *extra, _event("leg_end", 34.0, "BASE_BACK", 2), _event("returned", 34.0)]
    return events


def _failed(checks):
    return sorted(name for name, (holds, _) in checks.items() if holds is False)


def _all_passing():
    rows = {index: dict(ROW) for index in range(16)}
    records = {index: _withdrawal() for index in range(12)}
    for index in judge.PAUSED:
        record = _withdrawal()
        for sample in record["samples"]:
            if sample["t"] <= 10.1:
                sample["scale_request"] = sample["scale_mpc"] = 0.0
        records[index] = record
    still = _ticks(9.0, 34.0)
    records[12] = _record(_cancelled("HAND_BACK", 11.0, "HAND_BACK", extra=[
        _event("leg_end", 31.0, "HAND_BACK", 2), _event("leg_start", 31.0, "CARRY", 2),
        _event("leg_end", 32.0, "CARRY", 2), _event("leg_start", 32.0, "BASE_BACK", 2)]), still)
    records[13] = _record(_cancelled("BASE_BACK", 18.5, "BASE_BACK"), still)
    records[14] = _record(_cancelled("CARRY", 17.55, "BASE_BACK"), still)
    records[15] = _record(_cancelled("BASE_BACK", 18.5, "BASE_BACK"), still)
    return rows, records


# ---- the 12 withdrawals -------------------------------------------------------------------


def test_a_clean_withdrawal_meets_every_condition():
    assert _failed(judge.judge_withdrawal(ROW, _withdrawal(), paused=False)) == []


@pytest.mark.parametrize("change, name", [
    ({"latency": 1.05}, "latency"),
    ({"latency": None}, "latency"),
    ({"took": 15.5}, "returned within 15 s"),
    ({"clearance": 0.16}, "clearance at least 0.17 m"),
    ({"mpc": 1.0, "request": 0.5}, "scale at the MPC not above the request"),
])
def test_one_missed_condition_is_named(change, name):
    assert _failed(judge.judge_withdrawal(ROW, _withdrawal(**change), paused=False)) == [name]


def test_a_clearance_that_drops_too_far_under_the_requests_fails():
    record = _withdrawal()
    record["samples"][-1]["clearance_m"] = 0.54

    assert _failed(judge.judge_withdrawal(ROW, record, False)) == [
        "clearance loss at most 0.05 m"]


def test_a_second_request_is_not_one_request_with_the_legs_in_order():
    record = _withdrawal()
    record["events"].insert(2, _event("cancel", 11.0))

    assert "one request, the legs in order" in _failed(
        judge.judge_withdrawal(ROW, record, False))


def test_the_hard_layers_stop_and_a_violation_fail_from_the_row():
    row = {**ROW, "safety_stops": "1", "viol_stop_distance_sec": "0.2"}

    assert _failed(judge.judge_withdrawal(row, _withdrawal(), False)) == [
        "no hard-layer stop", "violation columns 0"]


def test_without_a_record_no_request_came():
    assert _failed(judge.judge_withdrawal(ROW, None, False)) == ["a request came"]


def test_the_scale_is_compared_with_the_requests_of_the_window_before():
    samples = [_sample(10.0, request=1.0, mpc=1.0), _sample(10.05, request=0.2, mpc=1.0),
               _sample(10.3, request=0.2, mpc=0.2)]

    assert judge.scale_check(samples, 10.0, 10.3)[0]
    assert not judge.scale_check(samples + [_sample(10.6, request=0.2, mpc=0.3)], 10.0, 11.0)[0]
    assert not judge.scale_check([], 10.0, 11.0)[0]  # nothing to compare is not a pass


def test_a_paused_episode_needs_scale_zero_at_the_request_and_the_request_restored():
    _, records = _all_passing()
    never_paused = _withdrawal()
    not_restored = _withdrawal(request=0.0, mpc=0.0)

    assert _failed(judge.judge_withdrawal(ROW, records[1], paused=True)) == []
    assert _failed(judge.judge_withdrawal(ROW, never_paused, paused=True)) == [
        "paused: scale at the MPC 0 at the request"]
    assert _failed(judge.judge_withdrawal(ROW, not_restored, paused=True)) == [
        "paused: the request restored within 0.2 s"]


# ---- the 4 interruption checks ------------------------------------------------------------


def test_the_four_interruption_checks_pass_on_clean_records():
    rows, records = _all_passing()

    for index in judge.INTERRUPTIONS:
        assert _failed(judge.judge_interruption(index, rows[index], records[index])) == []


def test_12_fails_when_the_tool_moves_after_the_cancel():
    _, records = _all_passing()
    samples = [dict(s) for s in records[12]["samples"]]
    for sample in samples:
        if sample["t"] >= 20.0:
            sample["tcp"] = [0.52, 0.0, 0.9]

    checks = judge.judge_interruption(12, ROW, {**records[12], "samples": samples})

    assert _failed(checks) == ["the tool stays within 0.01 m"]


def test_13_fails_when_the_base_moves_or_the_request_starts_elsewhere():
    _, records = _all_passing()
    moving = [{**s, "base_speed_mps": 0.02} for s in records[13]["samples"]]
    elsewhere = _record(_cancelled("BASE_BACK", 18.5, "HAND_BACK"), records[13]["samples"])

    assert _failed(judge.judge_interruption(13, ROW, {**records[13], "samples": moving})) == [
        "the base stands still"]
    assert _failed(judge.judge_interruption(13, ROW, elsewhere)) == [
        "the second request starts at BASE_BACK"]


@pytest.mark.parametrize("cancel_t", [17.0, 17.9])
def test_14_fails_when_the_cancel_is_before_carry_ends_or_late_after_it(cancel_t):
    _, records = _all_passing()
    events = [e if e["event"] not in ("cancel", "pause") else {**e, "t": cancel_t}
              for e in records[14]["events"]]
    events.sort(key=lambda e: e["t"])

    checks = judge.judge_interruption(14, ROW, {**records[14], "events": events})

    assert _failed(checks) == ["the cancel takes effect when CARRY ends"]


def test_14_reports_the_legs_after_the_cancel_without_gating_them():
    _, records = _all_passing()
    record = _record(_cancelled("CARRY", 17.55, "HAND_BACK"), records[14]["samples"])

    checks = judge.judge_interruption(14, ROW, record)

    assert _failed(checks) == [] and checks["the legs after the cancel"][0] is None


def test_15_fails_on_a_second_carry_and_only_reports_the_bases_speed():
    _, records = _all_passing()
    moving = [{**s, "base_speed_mps": 0.02} for s in records[15]["samples"]]
    carried = _record(_cancelled("BASE_BACK", 18.5, "BASE_BACK", extra=[
        _event("leg_start", 31.0, "CARRY", 2)]), records[15]["samples"])

    assert _failed(judge.judge_interruption(15, ROW, {**records[15], "samples": moving})) == []
    assert _failed(judge.judge_interruption(15, ROW, carried)) == [
        "the second request starts at BASE_BACK, no second HAND_BACK or CARRY"]


def test_an_interruption_without_a_cancel_or_without_samples_fails():
    _, records = _all_passing()

    assert _failed(judge.judge_interruption(13, ROW, None)) == ["a cancel came"]
    assert _failed(judge.judge_interruption(13, ROW, _withdrawal())) == ["a cancel came"]
    assert "the base stands still" in _failed(
        judge.judge_interruption(13, ROW, {**records[13], "samples": []}))
    assert "the tool stays within 0.01 m" in _failed(
        judge.judge_interruption(12, ROW, {**records[12], "samples": []}))


def test_a_withdrawal_that_does_not_return_fails_the_interruption():
    _, records = _all_passing()
    events = [e for e in records[13]["events"] if e["event"] != "returned"]

    assert "returned" in _failed(judge.judge_interruption(13, ROW, {**records[13],
                                                                    "events": events}))


# ---- the verdict --------------------------------------------------------------------------


def test_sixteen_clean_episodes_pass():
    results, verdict = judge.judge(*_all_passing())

    assert verdict == "passed" and len(results) == 16


def test_a_latency_miss_alone_is_a_latency_only_failure():
    rows, records = _all_passing()
    records[3] = _withdrawal(latency=1.2)
    records[9] = _withdrawal(latency=None)

    assert judge.judge(rows, records)[1] == "latency-only failure"


def test_a_latency_miss_with_anything_else_is_a_hard_failure():
    rows, records = _all_passing()
    records[3] = _withdrawal(latency=1.2)
    records[4] = _withdrawal(took=16.0)

    assert judge.judge(rows, records)[1] == "hard failure"


@pytest.mark.parametrize("index", [0, 13])
def test_a_missing_row_or_record_is_a_hard_failure(index):
    rows, records = _all_passing()
    without_row = {k: v for k, v in rows.items() if k != index}
    without_record = {k: v for k, v in records.items() if k != index}

    assert judge.judge(without_row, records)[1] == "hard failure"
    assert judge.judge(rows, without_record)[1] == "hard failure"


def test_an_interruption_that_fails_is_a_hard_failure():
    rows, records = _all_passing()
    rows[14] = {**ROW, "safety_stops": "2"}

    assert judge.judge(rows, records)[1] == "hard failure"


def test_the_largest_clearance_loss_is_over_the_twelve_withdrawals():
    _, records = _all_passing()
    records[5]["measures"][0]["c_min_m"] = 0.55
    records[13]["measures"][0]["c_min_m"] = 0.10  # an interruption check: not counted

    assert judge.loss_max(records) == 0.05
    assert judge.loss_max({}) is None


# ---- the files ----------------------------------------------------------------------------


def _write(directory, rows, records):
    with (directory / "episodes.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=["episode_id", *ROW])
        writer.writeheader()
        writer.writerows(rows)
    (directory / "episodes.withdrawal.jsonl").write_text(
        "".join(json.dumps(record) + "\n" for record in records))


def test_a_retrys_row_and_record_replace_the_attempt_before(tmp_path):
    first = {**_withdrawal(latency=1.5), "attempt": 0}
    second = {**_withdrawal(latency=0.6), "attempt": 1}
    _write(tmp_path, [{"episode_id": 0, **ROW}, {"episode_id": 0, **ROW, "attempt": "1"}],
           [first, second])

    rows, records = judge.load(tmp_path)

    assert rows[0]["attempt"] == "1" and records[0]["attempt"] == 1


def test_a_record_of_another_attempt_or_threshold_is_refused(tmp_path):
    _write(tmp_path, [{"episode_id": 0, **ROW, "attempt": "1"}], [_withdrawal()])
    with pytest.raises(ValueError, match="attempt"):
        judge.load(tmp_path)

    _write(tmp_path, [{"episode_id": 0, **ROW}],
           [{**_withdrawal(), "motion_threshold_m": 0.02}])
    with pytest.raises(ValueError, match="threshold"):
        judge.load(tmp_path)


def test_the_command_prints_the_verdict_and_exits_nonzero_unless_passed(tmp_path, capsys):
    rows, records = _all_passing()
    for index, record in records.items():
        record["episode_id"] = index
    _write(tmp_path, [{"episode_id": i, **row} for i, row in rows.items()], records.values())

    assert judge.main([str(tmp_path)]) == 0
    assert "G0: passed" in capsys.readouterr().out

    records[2]["measures"][0]["hand_back_latency_sec"] = 1.4
    _write(tmp_path, [{"episode_id": i, **row} for i, row in rows.items()], records.values())

    assert judge.main([str(tmp_path)]) == 1
    out = capsys.readouterr().out
    assert "G0: latency-only failure" in out and "FAIL latency" in out


# ---- the second gate: a budget per leg (refine-logs/G0B_PRESTATED.md) -----------------------


def _legs(hand_back=5.0, carry=2.5, base_back=8.0, ended=True):
    """A withdrawal whose legs take the given seconds; `ended` False: BASE_BACK never ends."""
    t1 = 10.0 + hand_back
    t2 = t1 + carry
    t3 = t2 + base_back
    events = [_event("request", 10.0, "HAND_BACK"), _event("leg_start", 10.0, "HAND_BACK"),
              _event("leg_end", t1, "HAND_BACK"), _event("leg_start", t1, "CARRY"),
              _event("leg_end", t2, "CARRY"), _event("leg_start", t2, "BASE_BACK")]
    if ended:
        events += [_event("leg_end", t3, "BASE_BACK"), _event("returned", t3)]
    return _record(events, _ticks(9.0, t3))


def test_the_second_gate_passes_a_withdrawal_longer_than_15_s_inside_its_leg_budgets():
    record = _legs(hand_back=5.2, carry=3.1, base_back=11.0)  # 19.3 s, as G0's episode 8

    assert _failed(judge.judge_withdrawal(ROW, record, False)) == ["returned within 15 s"]
    assert _failed(judge.judge_withdrawal(ROW, record, False, judge.G0B)) == []


@pytest.mark.parametrize("legs, name", [
    ({"hand_back": 7.05}, "HAND_BACK within 7 s"),
    ({"carry": 5.05}, "CARRY within 5 s"),
    ({"base_back": 20.05}, "BASE_BACK within 20 s"),
])
def test_the_second_gate_names_the_leg_past_its_budget(legs, name):
    assert _failed(judge.judge_withdrawal(ROW, _legs(**legs), False, judge.G0B)) == [name]


def test_the_second_gate_keeps_a_leg_at_its_budget():
    record = _legs(hand_back=7.0, carry=5.0, base_back=20.0)

    assert _failed(judge.judge_withdrawal(ROW, record, False, judge.G0B)) == []


def test_the_second_gate_fails_a_leg_that_did_not_end():
    failed = _failed(judge.judge_withdrawal(ROW, _legs(ended=False), False, judge.G0B))

    assert failed == ["BASE_BACK within 20 s", "one request, the legs in order", "returned"]


def test_the_second_gate_keeps_the_other_conditions():
    late = _legs()
    late["measures"][0]["hand_back_latency_sec"] = 1.05
    close = _legs()
    for sample in close["samples"]:
        sample["clearance_m"] = 0.16

    assert _failed(judge.judge_withdrawal(ROW, late, False, judge.G0B)) == ["latency"]
    assert _failed(judge.judge_withdrawal(ROW, close, False, judge.G0B)) == [
        "clearance at least 0.17 m"]


def test_the_second_gates_verdicts_are_the_first_gates():
    rows, records = _all_passing()
    assert judge.judge(rows, records, judge.G0B)[1] == "passed"
    records[2]["measures"][0]["hand_back_latency_sec"] = 1.02
    assert judge.judge(rows, records, judge.G0B)[1] == "latency-only failure"
    records[8] = _legs(base_back=21.0)
    assert judge.judge(rows, records, judge.G0B)[1] == "hard failure"
    with pytest.raises(ValueError):
        judge.judge(rows, records, "g1")


def test_the_command_judges_by_the_note_it_is_given(tmp_path, capsys):
    rows, records = _all_passing()
    records[8] = _legs(hand_back=5.2, carry=3.1, base_back=11.0)
    for index, record in records.items():
        record["episode_id"] = index
    _write(tmp_path, [{"episode_id": i, **row} for i, row in rows.items()], records.values())

    assert judge.main([str(tmp_path)]) == 1
    assert capsys.readouterr().out.rstrip().endswith("G0: hard failure")
    assert judge.main(["--note", "g0b", str(tmp_path)]) == 0
    assert capsys.readouterr().out.rstrip().endswith("G0b: passed")


# ---- the second gate: a hard-layer stop before the request ----------------------------------

STOPPED_ROW = {**ROW, "safety_stops": "1"}


def _with_stops(record, times):
    return {**record, "safety_stop_times": times}


def test_a_stop_before_the_request_is_its_own_failure_under_the_second_gate():
    record = _with_stops(_legs(), [4.0])  # the request is at 10.0

    first = judge.judge_withdrawal(STOPPED_ROW, _with_stops(_withdrawal(), [4.0]), False)
    second = judge.judge_withdrawal(STOPPED_ROW, record, False, judge.G0B)

    assert _failed(first) == ["no hard-layer stop"]  # the first gate: as it was
    assert _failed(second) == [judge.STOP_BEFORE]


@pytest.mark.parametrize("times", [[12.0], [4.0, 12.0], [9.95], [], None])
def test_a_stop_from_the_request_on_or_without_a_time_stays_the_hard_layers(times):
    record = _legs() if times is None else _with_stops(_legs(), times)

    failed = _failed(judge.judge_withdrawal(STOPPED_ROW, record, False, judge.G0B))

    assert failed == ["no hard-layer stop"]


def test_an_episode_that_ended_stopped_before_any_request_is_a_stop_before_the_request():
    row = {**STOPPED_ROW, "outcome": "stopped"}

    assert _failed(judge.judge_withdrawal(row, None, False, judge.G0B)) == [judge.STOP_BEFORE]
    assert _failed(judge.judge_interruption(13, row, None, judge.G0B)) == [judge.STOP_BEFORE]
    # The first gate, and any other outcome without a request, as before.
    assert _failed(judge.judge_withdrawal(row, None, False)) == [
        "a request came", "no hard-layer stop"]
    failed = _failed(judge.judge_withdrawal({**STOPPED_ROW, "outcome": "failed"}, None, False,
                                            judge.G0B))
    assert failed == ["a request came", "no hard-layer stop"]


def test_a_stop_before_the_request_does_not_excuse_a_violation():
    row = {**STOPPED_ROW, "outcome": "stopped", "viol_stop_distance_sec": "0.2"}

    assert _failed(judge.judge_withdrawal(row, None, False, judge.G0B)) == [
        judge.STOP_BEFORE, "violation columns 0"]


def test_an_interruption_with_a_stop_before_its_request_is_judged_on_the_rest():
    _, records = _all_passing()
    record = _with_stops(records[13], [4.0])

    assert _failed(judge.judge_interruption(13, STOPPED_ROW, record, judge.G0B)) == [
        judge.STOP_BEFORE]
    assert _failed(judge.judge_interruption(13, STOPPED_ROW, _with_stops(records[13], [20.0]),
                                            judge.G0B)) == ["no hard-layer stop"]


def test_the_verdict_names_a_stop_before_the_request_and_nothing_harder():
    rows, records = _all_passing()
    rows[13] = dict(STOPPED_ROW)
    records[13] = _with_stops(records[13], [4.0])
    assert judge.judge(rows, records, judge.G0B)[1] == "stop-before-request failure"
    assert judge.judge(rows, records)[1] == "hard failure"  # the first gate has no such kind
    records[2]["measures"][0]["hand_back_latency_sec"] = 1.02
    assert judge.judge(rows, records, judge.G0B)[1] == "stop-before-request failure"
    records[8] = _legs(base_back=21.0)
    assert judge.judge(rows, records, judge.G0B)[1] == "hard failure"


def test_one_episode_can_be_judged_alone_by_the_same_conditions(tmp_path, capsys):
    rows, records = _all_passing()
    only_row, only_record = {4: rows[4]}, {4: _legs()}

    results, verdict = judge.judge(only_row, only_record, judge.G0B, only=[4])
    assert list(results) == [4] and verdict == "passed"
    assert judge.judge(only_row, only_record, judge.G0B)[1] == "hard failure"  # 15 rows missing
    only_record[4]["measures"][0]["hand_back_latency_sec"] = 1.2
    assert judge.judge(only_row, only_record, judge.G0B, only=[4])[1] == "latency-only failure"
    assert judge.judge(only_row, {}, judge.G0B, only=[4])[1] == "hard failure"  # no request

    record = {**_legs(), "episode_id": 4}
    _write(tmp_path, [{"episode_id": 4, **ROW}], [record])
    assert judge.main([str(tmp_path), "--note", "g0b", "--only", "4"]) == 0
    assert capsys.readouterr().out.rstrip().endswith("G0b (episodes [4] alone): passed")
