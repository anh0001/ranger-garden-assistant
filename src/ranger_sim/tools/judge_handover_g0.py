#!/usr/bin/env python3
"""
Judge the gate G0 from a results directory, as its pre-stated note states it.

  python3 tools/judge_handover_g0.py ~/.ros/handover_results/stage4_g0/<route>
  python3 tools/judge_handover_g0.py --note g0b ~/.ros/handover_results/stage4_g0b

`--note g0` (the default) is refine-logs/G0_PRESTATED.md, the gate that was run on
2026-12-03: the withdrawal returns within 15 s. `--note g0b` is
refine-logs/G0B_PRESTATED.md: each leg ends within its own budget. Nothing else
differs between the two; the first stays as it was so that its verdicts can be
reproduced.

Reads episodes.csv and episodes.withdrawal.jsonl (the set `g0` of
run_handover_batch.py: episodes 0 to 11 are the scripted withdrawals, 12 to 15 the
interruption checks) and prints, per episode, each condition with its number, then
the verdict: passed, a hard failure, or a latency-only failure. Written before any
G0 episode ran; it decides nothing the note does not. A line marked `note` is a
number the note asks to report, or one printed for the reader; it is not gated.

Exit code 0 when G0 passed, 1 otherwise. Simulation results only.
"""

import argparse
import csv
import json
import math
from pathlib import Path
import sys
from typing import Optional

WITHDRAWALS, INTERRUPTIONS = range(0, 12), range(12, 16)
PAUSED = (1, 7)  # the two that start from a governor pause
LATENCY_SEC, COMPLETE_SEC = 1.0, 15.0
G0, G0B = "g0", "g0b"
# G0b's condition 2: a leg's seconds from its start to its end. BASE_BACK's is the
# cap; the contract's own budget for its route is at most that, and a leg past it is
# cancelled, which the order of the events shows.
LEG_BUDGETS_SEC = {"HAND_BACK": 7.0, "CARRY": 5.0, "BASE_BACK": 20.0}
CLEARANCE_MIN_M, CLEARANCE_LOSS_M = 0.17, 0.05  # d_stop + 0.02; under the request's
SCALE_EXCESS, SCALE_WINDOW_SEC = 0.001, 0.2
RESTORE_SEC = 0.2  # a paused episode: the requested scale is back above 0
SETTLE_SEC = 0.5  # an interruption: the tool or the base has stopped by then
TOOL_STAYS_M, BASE_STILL_MPS = 0.01, 0.005
CANCEL_AFTER_CARRY_SEC = 0.2
VIOLATIONS = ("viol_contact_sec", "viol_stop_distance_sec", "viol_height_cap_sec",
              "viol_release")
MOTION_THRESHOLD_M = 0.01  # condition 1's "further from the person"
FULL = [("request", "HAND_BACK"), ("leg_start", "HAND_BACK"), ("leg_end", "HAND_BACK"),
        ("leg_start", "CARRY"), ("leg_end", "CARRY"), ("leg_start", "BASE_BACK"),
        ("leg_end", "BASE_BACK"), ("returned", None)]
LATENCY = "latency"  # the one condition whose miss alone is not a hard failure
# G0b only: a hard-layer stop that came before the episode's first request. It fails
# the gate without being a hard failure (the note's third kind of failure).
STOP_BEFORE = "no hard-layer stop before the request"
STOP_SLACK_SEC = 0.1  # a stop this close before the request counts as from the request on
STOPPED = "stopped"  # the row's outcome when a step failed under a hard-layer stop


def load(directory: Path) -> tuple[dict, dict]:
    """Return ({episode_id: its last row}, {episode_id: its last withdrawal record})."""
    rows, records = {}, {}
    with (directory / "episodes.csv").open(newline="") as stream:
        for row in csv.DictReader(stream):
            rows[int(row["episode_id"])] = row  # a retry's row replaces the attempt before
    log = directory / "episodes.withdrawal.jsonl"
    if log.exists():
        for line in log.read_text().splitlines():
            record = json.loads(line)
            records[record["episode_id"]] = record
    for index, record in records.items():
        _same_attempt(index, rows.get(index), record)
    return rows, records


def _same_attempt(index: int, row: Optional[dict], record: dict) -> None:
    """Refuse a record that is not its row's, or was measured with another threshold."""
    if row is not None and int(row["attempt"]) != record["attempt"]:
        raise ValueError(f"episode {index}: the row is attempt {row['attempt']}, "
                         f"its withdrawal record attempt {record['attempt']}")
    if record["motion_threshold_m"] != MOTION_THRESHOLD_M:
        raise ValueError(f"episode {index}: measured with the threshold "
                         f"{record['motion_threshold_m']} m, G0 states {MOTION_THRESHOLD_M} m")


def _names(events: list[dict]) -> list[tuple]:
    return [(e["event"], e["leg"]) for e in events]


def _event(events: list[dict], name: str, after: float = -math.inf,
           leg: Optional[str] = None) -> Optional[dict]:
    return next((e for e in events if e["event"] == name and e["t"] >= after
                 and (leg is None or e["leg"] == leg)), None)


def _between(samples: list[dict], start: float, end: float) -> list[dict]:
    return [s for s in samples if start <= s["t"] <= end]


def row_checks(row: dict) -> dict:
    """The hard layer's part of the row: no stop, no violation (the whole episode)."""
    stops = int(float(row.get("safety_stops") or 0))
    violations = {key: float(row.get(key) or 0.0) for key in VIOLATIONS}
    return {"no hard-layer stop": (stops == 0, f"safety_stops {stops}"),
            "violation columns 0": (not any(violations.values()),
                                    ", ".join(f"{k} {v:g}" for k, v in violations.items()
                                              if v) or "all 0")}


def _stops(row: dict) -> int:
    return int(float(row.get("safety_stops") or 0))


def stop_before_request(row: dict, record: Optional[dict]) -> bool:
    """
    Whether the row's hard-layer stops all came before the episode's first request (G0b).

    With a request: the record names when each stop came, and none is at or after the
    request (less STOP_SLACK_SEC). Without one: the episode ended `stopped` and no
    event of the withdrawal exists. A record without the stops' times does not count.
    """
    if _stops(row) == 0:
        return False
    request = None if record is None else _event(record["events"], "request")
    if request is None:
        return record is None and row.get("outcome") == STOPPED
    times = record.get("safety_stop_times")
    return bool(times) and all(t < request["t"] - STOP_SLACK_SEC for t in times)


def _relabel(checks: dict) -> dict:
    """Name the row's stop as one before the request, keeping the order of the checks."""
    return {(STOP_BEFORE if name == "no hard-layer stop" else name): value
            for name, value in checks.items()}


def scale_check(samples: list[dict], start: float, end: float) -> tuple[bool, str]:
    """No sample's scale at the MPC is above the largest request of the 0.2 s before it."""
    worst, compared = -math.inf, 0
    for sample in _between(samples, start, end):
        requests = [s["scale_request"]
                    for s in _between(samples, sample["t"] - SCALE_WINDOW_SEC, sample["t"])
                    if s["scale_request"] is not None]
        if sample["scale_mpc"] is None or not requests:
            continue
        compared += 1
        worst = max(worst, sample["scale_mpc"] - max(requests))
    if not compared:
        return False, "no sample with both scales"
    return worst <= SCALE_EXCESS, f"largest excess {worst:.4f} over {compared} samples"


def clearance_checks(samples: list[dict], start: float, end: float) -> dict:
    values = [s["clearance_m"] for s in _between(samples, start, end)
              if s["clearance_m"] is not None]
    if not values:
        return {"clearance": (False, "no clearance sample")}
    at_request, smallest = values[0], min(values)
    loss = max(0.0, at_request - smallest)
    return {
        "clearance at least 0.17 m": (smallest >= CLEARANCE_MIN_M, f"smallest {smallest:.4f} m"),
        "clearance loss at most 0.05 m": (loss <= CLEARANCE_LOSS_M,
                                          f"{at_request:.4f} -> {smallest:.4f} m "
                                          f"(loss {loss:.4f})"),
    }


def leg_checks(events: list[dict]) -> dict:
    """G0b's condition 2: each leg of the first request ended within its budget."""
    checks = {}
    for leg, budget in LEG_BUDGETS_SEC.items():
        start = _event(events, "leg_start", leg=leg)
        end = None if start is None else _event(events, "leg_end", after=start["t"], leg=leg)
        took = None if end is None else end["t"] - start["t"]
        checks[f"{leg} within {budget:g} s"] = (
            took is not None and took <= budget,
            "did not end" if took is None else f"{took:.2f} s")
    return checks


def judge_withdrawal(row: dict, record: Optional[dict], paused: bool,
                     note: str = G0) -> dict:
    """Return {condition: (holds, detail)} of one of the 12 scripted withdrawals."""
    checks = dict(row_checks(row))
    before = note == G0B and stop_before_request(row, record)
    if before:
        checks = _relabel(checks)
    if record is None or _event(record["events"], "request") is None:
        if before:  # the stop ended the episode before any request: nothing more to judge
            return checks
        return {**checks, "a request came": (False, f"outcome {row.get('outcome')}")}
    events, samples = record["events"], record["samples"]
    request = _event(events, "request")
    returned = _event(events, "returned")
    end = returned["t"] if returned else events[-1]["t"]
    measure = record["measures"][0]
    latency = measure["hand_back_latency_sec"]
    checks[LATENCY] = (latency is not None and latency <= LATENCY_SEC,
                       f"{latency} s (tool {measure['tool_request_m']} m at the request, "
                       f"{measure['tool_min_m']} m at its smallest)")
    took = None if returned is None else returned["t"] - request["t"]
    checks["one request, the legs in order"] = (_names(events) == FULL,
                                                " ".join(e["event"] for e in events))
    spent = "not returned" if took is None else f"{took:.2f} s"
    if note == G0:
        checks["returned within 15 s"] = (took is not None and took <= COMPLETE_SEC, spent)
    else:
        checks["returned"] = (returned is not None, spent)
        checks.update(leg_checks(events))
    checks.update(clearance_checks(samples, request["t"], end))
    checks["scale at the MPC not above the request"] = scale_check(samples, request["t"], end)
    if paused:
        # The driver restores the governor's request at the first leg's start, which is
        # the request's own time: the sample that shows the pause is the last one up to it.
        before = [s for s in samples if s["t"] <= request["t"]]
        first = before[-1] if before else next(iter(samples), None)
        start = _event(events, "leg_start")
        restored = start is not None and any(
            (s["scale_request"] or 0.0) > 0.0
            for s in _between(samples, start["t"], start["t"] + RESTORE_SEC))
        checks["paused: scale at the MPC 0 at the request"] = (
            first is not None and first["scale_mpc"] == 0.0,
            f"{None if first is None else first['scale_mpc']}")
        checks["paused: the request restored within 0.2 s"] = (restored, "")
    return checks


def _held(events: list[dict], samples: list[dict], cancel: dict) -> list[dict]:
    """The samples from 0.5 s after the cancel to the next leg's start."""
    resume = _event(events, "leg_start", after=cancel["t"])
    last = resume["t"] if resume else (samples[-1]["t"] if samples else cancel["t"])
    return _between(samples, cancel["t"] + SETTLE_SEC, last)


def _second_request(events: list[dict], cancel: dict) -> dict:
    """Whether the request after the cancel starts at BASE_BACK, and the legs after it."""
    again = _event(events, "request", after=cancel["t"])
    legs = [e["leg"] for e in events if e["t"] >= cancel["t"] and e["event"] == "leg_start"]
    return {"starts": again is not None and again["leg"] == "BASE_BACK",
            "only": bool(legs) and all(leg == "BASE_BACK" for leg in legs),
            "detail": f"request at {None if again is None else again['leg']}, legs {legs}"}


def _carry_check(events: list[dict], samples: list[dict], cancel: dict) -> tuple[bool, str]:
    carry_start = _event(events, "leg_start", leg="CARRY")
    carry_end = _event(events, "leg_end", leg="CARRY")
    if carry_start is None or carry_end is None:
        return False, "CARRY did not start and end"
    after = cancel["t"] - carry_end["t"]
    during = [s["clearance_m"] for s in _between(samples, carry_start["t"], carry_end["t"])
              if s["clearance_m"] is not None]
    return (0.0 <= after <= CANCEL_AFTER_CARRY_SEC,
            f"CARRY {carry_end['t'] - carry_start['t']:.2f} s, the cancel {after:.2f} s after "
            f"its end, smallest clearance in it {min(during, default=math.nan):.4f} m")


def judge_interruption(index: int, row: dict, record: Optional[dict],
                       note: str = G0) -> dict:
    """
    Return {condition: (holds, detail)} of interruption check `index` (12 to 15).

    `holds` is None for a number that is printed and not gated.
    """
    checks = dict(row_checks(row))
    before = note == G0B and stop_before_request(row, record)
    if before:
        checks = _relabel(checks)
    cancel = None if record is None else _event(record["events"], "cancel")
    if before and record is None:
        return checks
    if cancel is None:
        return {**checks, "a cancel came": (False, f"outcome {row.get('outcome')}")}
    events, samples = record["events"], record["samples"]
    held = _held(events, samples, cancel)
    returned = _event(events, "returned")
    second = _second_request(events, cancel)
    checks["returned"] = (returned is not None, events[-1]["event"])
    if index == 12:
        tools = [s["tcp"] for s in held if s["tcp"] is not None]
        drift = max((math.dist(tools[0], t) for t in tools), default=math.inf)
        checks["the tool stays within 0.01 m"] = (
            drift <= TOOL_STAYS_M, f"{drift:.4f} m over {len(tools)} samples")
    speeds = [s["base_speed_mps"] for s in held if s["base_speed_mps"] is not None]
    fastest = (max(speeds, default=math.inf), len(speeds))
    if index == 13:
        checks["the base stands still"] = (
            fastest[0] < BASE_STILL_MPS, f"{fastest[0]:.4f} m/s over {fastest[1]} samples")
        checks["the second request starts at BASE_BACK"] = (second["starts"], second["detail"])
    if index == 14:
        checks["the cancel takes effect when CARRY ends"] = _carry_check(events, samples, cancel)
        request = _event(events, "request")
        end = returned["t"] if returned else events[-1]["t"]
        checks.update(clearance_checks(samples, request["t"], end))
        checks["scale at the MPC not above the request"] = scale_check(
            samples, request["t"], end)
        checks["the legs after the cancel"] = (None, second["detail"])
    if index == 15:
        checks["the second request starts at BASE_BACK, no second HAND_BACK or CARRY"] = (
            second["starts"] and second["only"], second["detail"])
        checks["the base's speed in the pause"] = (
            None, f"{fastest[0]:.4f} m/s over {fastest[1]} samples")
    return checks


def judge(rows: dict, records: dict, note: str = G0,
          only: Optional[list[int]] = None) -> tuple[dict, str]:
    """
    Return ({episode: checks}, verdict).

    `passed`, `latency-only failure` or `hard failure`; under the note g0b also
    `stop-before-request failure`: nothing is missed but a hard-layer stop before a
    request (and perhaps the latency). `only` judges those episodes alone, by the same
    conditions (the deviation D1 of the second gate: one episode run again).
    """
    if note not in (G0, G0B):
        raise ValueError(f"note must be {G0!r} or {G0B!r}, got {note!r}")
    results = {}
    for index in (*WITHDRAWALS, *INTERRUPTIONS):
        if only is not None and index not in only:
            continue
        if index not in rows:
            results[index] = {"the episode has a row": (False, "missing")}
        elif index in WITHDRAWALS:
            results[index] = judge_withdrawal(rows[index], records.get(index),
                                              index in PAUSED, note)
        else:
            results[index] = judge_interruption(index, rows[index], records.get(index), note)
    failed = {(index, name) for index, checks in results.items()
              for name, (holds, _) in checks.items() if holds is False}
    if not failed:
        return results, "passed"
    if all(name == LATENCY and index in WITHDRAWALS for index, name in failed):
        return results, "latency-only failure"
    if all(name == STOP_BEFORE or (name == LATENCY and index in WITHDRAWALS)
           for index, name in failed):
        return results, "stop-before-request failure"
    return results, "hard failure"


def loss_max(records: dict) -> Optional[float]:
    """Return dc_G0_max over the 12 withdrawals' first requests, None without one."""
    losses = [max(0.0, m["c_request_m"] - m["c_min_m"])
              for index in WITHDRAWALS if index in records
              for m in records[index]["measures"][:1]
              if m["c_request_m"] is not None and m["c_min_m"] is not None]
    return round(max(losses), 4) if losses else None


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument("directory", type=Path)
    parser.add_argument("--note", choices=(G0, G0B), default=G0,
                        help="the pre-stated note to judge by (default: g0, the first gate)")
    parser.add_argument("--only", type=int, nargs="+", choices=range(16), metavar="EPISODE",
                        help="judge these episodes alone (default: all 16)")
    args = parser.parse_args(argv)
    rows, records = load(args.directory.expanduser())
    results, verdict = judge(rows, records, args.note, args.only)
    for index, checks in results.items():
        row = rows.get(index, {})
        state = ""
        if index in records and _event(records[index]["events"], "request"):
            at = _event(records[index]["events"], "request")["t"]
            first = next((s for s in records[index]["samples"] if s["t"] >= at), None)
            state = f", MPC {first['mpc_state']} at the request" if first else ""
        print(f"episode {index} (attempt {row.get('attempt', '?')}, outcome "
              f"{row.get('outcome', '?')}{state})")
        for name, (holds, detail) in checks.items():
            mark = "note" if holds is None else "ok  " if holds else "FAIL"
            print(f"  {mark} {name}: {detail}")
    gate = "G0" if args.note == G0 else "G0b"
    print(f"dc_{gate}_max = {loss_max(records)} m")
    print(f"{gate}{'' if args.only is None else f' (episodes {args.only} alone)'}: {verdict}")
    return 0 if verdict == "passed" else 1


if __name__ == "__main__":
    sys.exit(main())
