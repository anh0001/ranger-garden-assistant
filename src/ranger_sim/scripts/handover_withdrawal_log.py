"""
The log of a withdrawal in Gazebo: its events, the ground truth around it, its measures.

Pure (no rclpy): handover_recorder.py feeds it and writes its record beside the
results file, one JSON line per episode that had an event of the commitment
contract (`<results>.withdrawal.jsonl`). The CSV row keeps its columns.

A record holds
  events    what handover_withdrawal.py published on ~/withdrawal, as sent
            (event, leg, attempt, t on the node clock)
  samples   from PRE_ROLL_SEC before the first event to the end of the episode,
            one per recorder tick (the scale's check looks 0.2 s back from the
            request, so the samples must begin before it): t, the footprint's
            clearance to the person (ground truth),
            the tool's planar distance to the person, the tool, the base speed,
            the MPC's state, and the speed scale three times: as the baseline
            requests it, as handover_safety sends it to the MPC (never above
            the request), and handover_safety's reason when it lowers it
  measures  one entry per request (measures()), for G0's calibration
  safety_stop_times  when handover_safety went from OK to STOP, over the whole
            episode (also before the first event), so that a stop can be placed
            before or after the request

The acceptance of G0 is not decided here: which clearance, which threshold of
"first motion away" and which times count are the pre-stated note's choices.
The samples are kept so that any of them can be computed afterwards.
"""

import json
import math
from pathlib import Path
from typing import Optional

REQUEST, PAUSE, CANCEL, RETURNED, ABORTED = "request", "pause", "cancel", "returned", "aborted"
LEG_START, LEG_END = "leg_start", "leg_end"
REFRESH = "refresh"  # a refreshed commitment (R026): the admission's or the forced one
EVENTS = (REQUEST, LEG_START, LEG_END, CANCEL, PAUSE, RETURNED, ABORTED, REFRESH)
ENDS = (CANCEL, RETURNED, ABORTED)  # what ends the attempt a request began
PAUSED = "PAUSED"  # whole_body_mpc's state while the speed scale holds it
STOP = "STOP"  # handover_safety's state while the hard layer stops the robot
MOTION_THRESHOLD_M = 0.01  # the tool's first motion away from the person
SUFFIX = ".withdrawal.jsonl"
PRE_ROLL_SEC = 1.0  # the samples kept from before the first event
EVENT_KEYS = {"event", "leg", "attempt", "t"}


def parse_event(text: str) -> dict:
    """Return the event of one ~/withdrawal message; ValueError when it is not one."""
    try:
        event = json.loads(text)
    except json.JSONDecodeError as exc:
        raise ValueError(f"withdrawal event is not JSON: {text!r}") from exc
    if not isinstance(event, dict) or set(event) != EVENT_KEYS:
        raise ValueError(f"withdrawal event needs the keys {sorted(EVENT_KEYS)}: {text!r}")
    if event["event"] not in EVENTS:
        raise ValueError(f"unknown withdrawal event {event['event']!r}")
    if isinstance(event["t"], bool) or not isinstance(event["t"], (int, float)):
        raise ValueError(f"withdrawal event without a time: {text!r}")
    return event


def log_path(results_file: Path) -> Path:
    """Return the log's file beside `results_file`."""
    return results_file.with_name(results_file.stem + SUFFIX)


class WithdrawalLog:
    """Keep the events of one episode and the samples from its first event on."""

    def __init__(self) -> None:
        self.events: list[dict] = []
        self.samples: list[dict] = []
        self._pre_roll: list[dict] = []  # the last PRE_ROLL_SEC, until the first event
        self._clearance: Optional[float] = None
        self._person_xy: Optional[tuple[float, float]] = None
        self._tcp: Optional[tuple[float, float, float]] = None
        self._speed: Optional[float] = None
        self._mpc_state: Optional[str] = None
        self._scale_request: Optional[float] = None
        self._scale_mpc: Optional[float] = None
        self._scale_reason: Optional[str] = None
        self._safety_stopped = False
        self.safety_stop_times: list[float] = []

    def on_event(self, event: dict) -> None:
        if not self.events:
            since = event["t"] - PRE_ROLL_SEC
            self.samples = [s for s in self._pre_roll if s["t"] > since]
            self._pre_roll = []
        self.events.append(dict(event))

    def on_person(self, x: float, y: float) -> None:
        self._person_xy = (x, y)

    def on_clearance(self, clearance: Optional[float]) -> None:
        """Take the footprint's clearance to the person (ground truth), None when unknown."""
        self._clearance = clearance

    def on_base_speed(self, speed: float) -> None:
        self._speed = speed

    def on_tcp(self, xyz: Optional[tuple[float, float, float]]) -> None:
        self._tcp = xyz

    def on_mpc_state(self, state: str) -> None:
        self._mpc_state = state

    def on_scale_request(self, scale: float) -> None:
        """Take the scale the baseline asks handover_safety for."""
        self._scale_request = scale

    def on_scale(self, scale: float) -> None:
        """Take the scale handover_safety sends to the MPC."""
        self._scale_mpc = scale

    def on_scale_reason(self, reason: str) -> None:
        self._scale_reason = reason

    def on_safety_state(self, state: str, now: float) -> None:
        """Take /handover_safety/state at `now`; an OK -> STOP edge is kept with its time."""
        stopped = state.startswith(STOP)
        if stopped and not self._safety_stopped:
            self.safety_stop_times.append(round(now, 3))
        self._safety_stopped = stopped

    def _tool_distance(self) -> Optional[float]:
        if self._tcp is None or self._person_xy is None:
            return None
        return math.hypot(self._tcp[0] - self._person_xy[0], self._tcp[1] - self._person_xy[1])

    def step(self, now: float) -> None:
        """Take one sample at `now`; before the first event only the pre-roll is kept."""
        distance = self._tool_distance()
        if not self.events:
            self._pre_roll = [s for s in self._pre_roll if s["t"] > now - PRE_ROLL_SEC]
        (self.samples if self.events else self._pre_roll).append({
            "t": round(now, 3),
            "clearance_m": None if self._clearance is None else round(self._clearance, 4),
            "tool_person_m": None if distance is None else round(distance, 4),
            "tcp": None if self._tcp is None else [round(v, 4) for v in self._tcp],
            "base_speed_mps": None if self._speed is None else round(self._speed, 4),
            "mpc_state": self._mpc_state,
            "scale_request": _rounded(self._scale_request),
            "scale_mpc": _rounded(self._scale_mpc),
            "scale_reason": self._scale_reason,
        })

    def record(self, episode_id: int, repetition: int, attempt: int,
               motion_threshold: float = MOTION_THRESHOLD_M) -> Optional[dict]:
        """Return the episode's record, None when it had no event."""
        if not self.events:
            return None
        return {"episode_id": episode_id, "repetition": repetition, "attempt": attempt,
                "motion_threshold_m": motion_threshold, "events": self.events,
                "samples": self.samples,
                "safety_stop_times": list(self.safety_stop_times),
                "scale_excess": scale_excess(self.samples),
                "measures": measures(self.events, self.samples, motion_threshold)}


def _rounded(value: Optional[float]) -> Optional[float]:
    return None if value is None else round(value, 4)


def scale_excess(samples: list[dict]) -> Optional[float]:
    """
    Return the largest scale_mpc - scale_request over the samples that have both.

    Not above 0 when the MPC never got more than was requested; None without a pair.
    The two are sampled at the tick, not at the same instant: a request that has just
    dropped can show a small positive value for one sample.
    """
    pairs = [s["scale_mpc"] - s["scale_request"] for s in samples
             if s.get("scale_mpc") is not None and s.get("scale_request") is not None]
    return round(max(pairs), 4) if pairs else None


def _first(samples: list[dict], key: str, start: float, end: float, test) -> Optional[dict]:
    for sample in samples:
        if start <= sample["t"] <= end and sample[key] is not None and test(sample[key]):
            return sample
    return None


def _minimum(samples: list[dict], key: str, start: float, end: float) -> Optional[float]:
    values = [s[key] for s in samples if start <= s["t"] <= end and s[key] is not None]
    return min(values) if values else None


def _leg_durations(events: list[dict], start: float, end: float) -> dict:
    """Seconds from a leg's start to its end, per leg, for the legs inside [start, end]."""
    began, durations = {}, {}
    for event in events:
        if not start <= event["t"] <= end:
            continue
        if event["event"] == LEG_START:
            began[event["leg"]] = event["t"]
        elif event["event"] == LEG_END and event["leg"] in began:
            durations[event["leg"]] = round(event["t"] - began.pop(event["leg"]), 3)
    return durations


def measures(events: list[dict], samples: list[dict],
             motion_threshold: float = MOTION_THRESHOLD_M) -> list[dict]:
    """
    Return one entry per request, in order.

    request_t          the request's time (the node clock of the driver)
    leg, attempt       the leg the request began with and its attempt
    ended, end_t       cancel / returned / aborted and its time; None while the
                       episode ended first (the samples then run to their end)
    c_request_m        the footprint's clearance at the first sample from the request on
    c_min_m            its minimum from the request to the end
    tool_request_m     the tool's planar distance to the person at the request
    tool_min_m         its minimum from the request to the end
    hand_back_latency_sec  from the request to the first sample whose tool is
                       `motion_threshold` further from the person than at the
                       request; None when it never is
    paused_latency_sec from the request to the first sample with the MPC PAUSED;
                       None when it never pauses
    legs_sec           the duration of each completed leg
    """
    if motion_threshold <= 0.0:
        raise ValueError(f"motion_threshold must be positive, got {motion_threshold}")
    last = samples[-1]["t"] if samples else math.inf
    out = []
    for index, event in enumerate(events):
        if event["event"] != REQUEST:
            continue
        start = event["t"]
        end_event = next((e for e in events[index + 1:] if e["event"] in ENDS), None)
        end = end_event["t"] if end_event is not None else last
        at_request = _first(samples, "clearance_m", start, end, lambda value: True)
        tool = _first(samples, "tool_person_m", start, end, lambda value: True)
        away = None if tool is None else _first(
            samples, "tool_person_m", start, end,
            lambda value: value >= tool["tool_person_m"] + motion_threshold)
        paused = _first(samples, "mpc_state", start, end,
                        lambda value: value.startswith(PAUSED))
        out.append({
            "request_t": start, "leg": event["leg"], "attempt": event["attempt"],
            "ended": None if end_event is None else end_event["event"],
            "end_t": None if end_event is None else end,
            "c_request_m": None if at_request is None else at_request["clearance_m"],
            "c_min_m": _minimum(samples, "clearance_m", start, end),
            "tool_request_m": None if tool is None else tool["tool_person_m"],
            "tool_min_m": _minimum(samples, "tool_person_m", start, end),
            "hand_back_latency_sec": None if away is None else round(away["t"] - start, 3),
            "paused_latency_sec": None if paused is None else round(paused["t"] - start, 3),
            "legs_sec": _leg_durations(events, start, end),
        })
    return out


def write_record(path: Path, record: dict) -> None:
    """Append `record` to `path` as one JSON line."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a", encoding="utf-8") as stream:
        stream.write(json.dumps(record, sort_keys=True) + "\n")
