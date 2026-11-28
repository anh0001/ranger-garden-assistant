#!/usr/bin/env python3
r"""
Fit the kinematic simulator to the Stage 0.5 Gazebo logs and check it against their rows.

See docs/sim_handover_policy.md ("The fidelity gate").

  python3 src/ranger_sim/tools/fit_handover_sim.py fit
  python3 src/ranger_sim/tools/fit_handover_sim.py check --out /tmp/gate.md --jobs 8
  python3 src/ranger_sim/tools/fit_handover_sim.py check --results ~/.ros/handover_results/stage0_5
  python3 src/ranger_sim/tools/fit_handover_sim.py fixture
  python3 src/ranger_sim/tools/fit_handover_sim.py survey-fixture
  python3 src/ranger_sim/tools/fit_handover_sim.py check-survey --out /tmp/survey.md

fixture  writes the 204 final Gazebo rows of rule versions 1 and 2 (the
         result directories CHUNKS, in that order, through
         analyze_handover_results' load_rows and final_rows) to
         test/data/handover_stage0_5_final_rows.csv, the gate's committed data
fit      reads the baseline's log of every final row of repetitions 0 and 1
         (never repetition 2) and prints the fitted `timing` block of
         config/handover_sim.yaml: means of the logged spans, a line fit of the
         offer reach in the base's travel, a grid over the leg model (stand
         before translating, speed factor) and over the MPC park reaches (by
         the clearance error at the logged park pose)
check    plays rule versions 1 and 2 through the simulator on the 34
         conditions x 3 repetitions with Gazebo's seeds and compares with the
         final Gazebo rows (the fixture, or --results): exit 0 when all four
         rules pass, 1 otherwise
survey-fixture  (Stage 1b) replays the four bags of the Stage 0.5 scan survey
         (rule version 1, facings 0, 30, 60, 90 deg, right hand; the only Gazebo
         data with a base trajectory) through EpisodeMetrics and writes
         test/data/handover_stage0_5_survey_delivery.csv; exit 1 when a
         replayed time_outside_70_sec is more than SURVEY_SELF_CHECK_SEC off
         the survey row's (the replay does not reproduce the recorder)
check-survey  plays the four episodes with rule version 1 (repetition 0) and
         compares delivery_outside_70_sec: exit 0 when each is within
         SURVEY_MAX_ERROR_SEC of Gazebo's

The four rules (the plan's go / no-go before any training):
  outcomes        agreement of at least 0.95 over the final rows, per version
  primary measure on repetition 2, per version and condition group, the mean
                  absolute error of time_outside_70_sec over rows with equal
                  outcomes is at most 2 s
  duration        on repetition 2, per version and group, the simulator's mean
                  duration_sec (rows with equal outcomes) is within 10 % of Gazebo's
  ranking         for every locked metric (means over delivered rows) and the
                  success rate: where Gazebo's versions differ by at least the
                  locked threshold the simulator has the same sign, else its
                  difference is under the threshold too

The episode logs are wall time (the sim ran at about 0.995 of real time). The
replay's clock is the messages' header stamps (sim time, the recorder's own
clock); a phase, which has no stamp, takes the last stamp plus the receive
time since it. The bags are opened read-only (sqlite3 mode=ro). Reads files
only. Simulation results only.
"""

import argparse
from collections import defaultdict
import csv
import dataclasses
import importlib.util
import math
from pathlib import Path
import re
import statistics
import sys
from typing import NamedTuple, Optional

PKG = Path(__file__).resolve().parents[1]
RESULTS_ROOT = Path.home() / ".ros" / "handover_results" / "stage0_5"
# The final Gazebo rows (v1_r0_b1stop and v2_r0_b1stop are invalid: never read them).
CHUNKS = ("v1_r0", "v1_r0_fill", "v1_r1", "v1_r1_fill", "v1_r2",
          "v2_r0", "v2_r0_fill", "v2_r1", "v2_r2", "v2_r2_fill")
FIXTURE = PKG / "test" / "data" / "handover_stage0_5_final_rows.csv"
FIT_REPETITIONS = ("0", "1")
CHECK_REPETITION = "2"
MIN_OUTCOME_AGREEMENT = 0.95
MAX_DURATION_ERROR = 0.10
RULE_NAMES = ("outcomes", "primary measure", "duration", "ranking")
LEG_LIMIT_SEC = 200.0
SPEED_FACTORS = (0.90, 0.92, 0.94, 0.96, 0.98, 1.00)
LEG_STANDS_SEC = (0.0, 0.25, 0.5, 0.75, 1.0, 1.25, 1.5)
PARK_REACHES_M = tuple(round(0.40 + 0.005 * i, 3) for i in range(81))  # 0.40 .. 0.80

ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
LINE = re.compile(r"\[(?:INFO|WARN|ERROR)\] \[(\d+(?:\.\d+)?)\] \[handover_baseline\]: (.*)$")
POSE = re.compile(r"\((-?\d+\.\d+), (-?\d+\.\d+), (-?\d+) deg\)")
TCP = re.compile(r"TCP \((-?\d+\.\d+), (-?\d+\.\d+), (-?\d+\.\d+)\)")
STANDOFF = re.compile(r"^standoff: bearing (-?\d+) deg, (\d+\.\d+) m")
LEG_START = re.compile(r"^(?!MPC)(.+?) -> (\(-?\d+\.\d+, -?\d+\.\d+, -?\d+ deg\))$")
LEG_END = re.compile(r"^(.+?): base at (\(-?\d+\.\d+, -?\d+\.\d+, -?\d+ deg\))$")
PRE_LEG = "drive to the pre-standoff"
# Stage 1b: the scan survey (docs/sim_handover_policy.md, "Stage 1b").
SURVEY_ROOT = RESULTS_ROOT / "scan_survey"
SURVEY_FIXTURE = PKG / "test" / "data" / "handover_stage0_5_survey_delivery.csv"
SURVEY_EPISODES = (4, 12, 20, 28)
SURVEY_COLUMNS = ("episode_id", "rule_version", "repetition", "seed", "facing_deg", "hand_side",
                  "time_outside_70_sec", "replayed_time_outside_70_sec",
                  "delivery_outside_70_sec", "delivery_window_sec")
SURVEY_SELF_CHECK_SEC = 0.3
SURVEY_MAX_ERROR_SEC = 2.0


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


analyze = _load("analyze_handover_results", PKG / "tools" / "analyze_handover_results.py")
survey = _load("handover_survey", PKG / "tools" / "handover_survey.py")  # Stage 1b: the bags
open_read_only = survey.open_read_only
simbatch = _load("run_handover_sim_batch", PKG / "tools" / "run_handover_sim_batch.py")
sim = simbatch.sim
core = sim.core
CFG = core.default_config()
# The Gazebo rows have Stage 0.5's 40 columns: the fixture keeps exactly those.
FIXTURE_COLUMNS = sim.metrics_model.STAGE_0_5_COLUMNS
LOWER_M = CFG.place_hover_height - CFG.place_tcp_height


# ---- the Gazebo rows ------------------------------------------------------------------------


def row_key(row: dict) -> tuple[str, str, str]:
    """(rule_version, repetition, episode_id) of a row, as strings."""
    return str(row["rule_version"]), str(row["repetition"]), str(row["episode_id"])


def final_gazebo_rows(root: Path) -> list[dict]:
    """Return the final baseline rows of the Stage 0.5 chunks by version, repetition, id."""
    rows = analyze.final_rows(analyze.load_rows([root / chunk for chunk in CHUNKS]))
    rows = [r for r in rows if analyze.is_baseline(r)]
    return sorted(rows, key=lambda r: tuple(int(v) for v in row_key(r)))


def write_fixture(rows: list[dict], path: Path) -> None:
    """Write the rows' Stage 0.5 recorder columns (not their source) to a CSV."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=FIXTURE_COLUMNS)
        writer.writeheader()
        for row in rows:
            writer.writerow({key: row[key] for key in FIXTURE_COLUMNS})


def read_fixture(path: Path) -> list[dict]:
    """Return the rows of a fixture CSV."""
    with Path(path).open(newline="") as handle:
        return list(csv.DictReader(handle))


# ---- the logs ----------------------------------------------------------------------------------


def log_events(text: str) -> list[tuple[float, str]]:
    """(wall time, message) of every handover_baseline line, colours stripped."""
    events = []
    for raw in text.splitlines():
        match = LINE.search(ANSI.sub("", raw))
        if match:
            events.append((float(match.group(1)), match.group(2).strip()))
    return events


def _pose(text: str) -> tuple[float, float, float]:
    x, y, deg = POSE.search(text).groups()
    return float(x), float(y), math.radians(float(deg))


@dataclasses.dataclass(frozen=True)
class Leg:
    """A scripted base leg of the log: its label, start and arrival times, target, end pose."""

    label: str
    start: float
    finish: float
    target: tuple[float, float, float]
    end: tuple[float, float, float]

    @property
    def duration(self) -> float:
        """Wall seconds from the leg's start line to its arrival line."""
        return self.finish - self.start


def legs_of(events: list[tuple[float, str]]) -> list[Leg]:
    """Every leg `<label> -> (pose)` ... `<label>: base at (pose)` of an episode."""
    legs, opened = [], None
    for t, message in events:
        start = LEG_START.match(message)
        if start:
            opened = (t, start.group(1), _pose(start.group(2)))
            continue
        end = LEG_END.match(message)
        if end and opened is not None and end.group(1) == opened[1]:
            legs.append(Leg(opened[1], opened[0], t, opened[2], _pose(end.group(2))))
            opened = None
    return legs


def _span(events, start: str, end: str, after: float = -math.inf) -> Optional[float]:
    """Seconds from the first line starting `start` (after `after`) to the next `end` line."""
    first = next((t for t, m in events if t >= after and m.startswith(start)), None)
    if first is None:
        return None
    last = next((t for t, m in events if t >= first and m.startswith(end)), None)
    return None if last is None else last - first


def _plans(events) -> list[tuple[float, int]]:
    """(seconds, waypoints) from each `standoff:` line to its drive's first line."""
    plans = []
    for i, (t, message) in enumerate(events):
        if not STANDOFF.match(message):
            continue
        later = [(t2, m2) for t2, m2 in events[i + 1:] if m2.startswith(PRE_LEG)]
        if not later:
            continue
        vias = 0
        for _, m2 in later:
            if not m2.startswith(f"{PRE_LEG}: via"):
                break
            vias += 1
        plans.append((later[0][0] - t, vias))
    return plans


def episode_spans(events: list[tuple[float, str]]) -> dict:
    """Return the logged spans the fit uses (s), the plans and the MPC's poses and targets."""
    spans = {"plan": _plans(events)}
    named = {
        "approach_switch": ("phase APPROACH", ("phase OFFER", "phase PLACE")),
        "offer_reach": ("MPC: offer -> TCP", ("MPC: offer: REACHED",)),
        "hover_reach": ("MPC: above the place -> TCP", ("MPC: above the place: REACHED",)),
        "lower": ("MPC: lower to the table -> TCP", ("MPC: lower to the table: REACHED",)),
        "set_down": ("MPC: set down -> TCP", ("MPC: set down: REACHED",)),
        "release": ("phase RELEASE", ("phase RETREAT",)),
        "back_off": ("MPC: back off -> TCP", ("MPC: back off: REACHED",)),
    }
    for key, (start, ends) in named.items():
        values = [v for v in (_span(events, start, end) for end in ends) if v is not None]
        if values:
            spans[key] = min(values)
    backed = next((t for t, m in events if m.startswith("MPC: back off: REACHED")), None)
    if backed is not None:
        hand_back = _span(events, "MPC: back off: REACHED", "Arm -> carry pose", backed)
        carry = _span(events, "Arm -> carry pose", "carry pose: executed", backed)
        spans.update({k: v for k, v in (("hand_back", hand_back), ("carry", carry))
                      if v is not None})
    for key, prefix in (("offer", "MPC: offer"), ("place", "MPC: above the place")):
        target = next((m for _, m in events if m.startswith(f"{prefix} -> TCP")), None)
        reached = next((m for _, m in events if m.startswith(f"{prefix}: REACHED")), None)
        if target is not None and reached is not None:
            spans[f"{key}_target"] = tuple(float(v) for v in TCP.search(target).groups())
            spans[f"{key}_base"] = _pose(reached)
    pre = [leg for leg in legs_of(events) if leg.label == PRE_LEG]
    if pre and "offer_base" in spans:
        spans["offer_travel"] = math.dist(pre[-1].target[:2], spans["offer_base"][:2])
    standoffs = [STANDOFF.match(m).groups() for _, m in events if STANDOFF.match(m)]
    if standoffs:
        spans["standoff"] = (math.radians(float(standoffs[-1][0])), float(standoffs[-1][1]))
    return spans


def log_name(row: dict) -> str:
    """episode_<id>[_r<repetition>][_a<attempt>].log of a row (run_handover_batch.log_tag)."""
    tag = simbatch.batch.log_tag({k: int(row[k]) for k in ("episode_id", "repetition",
                                                           "attempt")})
    return f"episode_{tag}.log"


class FitEpisode(NamedTuple):
    """A final Gazebo row of repetition 0 or 1 and its log's events."""

    row: dict
    events: list


def fit_episodes(rows: list[dict], root: Path) -> list[FitEpisode]:
    """Return the fit's episodes: final rows of repetitions 0 and 1 whose log exists."""
    episodes = []
    for row in rows:
        if row["repetition"] not in FIT_REPETITIONS:
            continue
        prefix = f"v{row['rule_version']}_r{row['repetition']}"
        sources = ([Path(row["source"])] if row.get("source")
                   else [root / c for c in CHUNKS if c.startswith(prefix)])
        path = next((s / log_name(row) for s in sources if (s / log_name(row)).exists()), None)
        if path is not None:
            episodes.append(FitEpisode(row, log_events(path.read_text(errors="replace"))))
    return episodes


# ---- the fit ------------------------------------------------------------------------------------


def line_fit(xs: list[float], ys: list[float]) -> tuple[float, float]:
    """Least-squares intercept and slope of ys over xs."""
    mx, my = statistics.fmean(xs), statistics.fmean(ys)
    slope = (sum((x - mx) * (y - my) for x, y in zip(xs, ys))
             / sum((x - mx) ** 2 for x in xs))
    return my - slope * mx, slope


def _person(row: dict) -> core.PersonState:
    return analyze._person(analyze.condition_of_row(row))


def kinematic_leg_sec(start, target, person, timing) -> float:
    """Seconds the simulator's leg takes from `start` to `target` next to `person`."""
    leg, pose, t = sim.ScriptedLeg(target, timing), start, 0.0
    while not leg.arrived(pose) and t < LEG_LIMIT_SEC:
        clearance = core.footprint_clearance(pose, CFG.footprint, person, CFG)
        pose, _, _ = leg.advance(pose, core.speed_scale(clearance, CFG.ramp), timing.tick_sec)
        t += timing.tick_sec
    return t


def _fit_legs(episodes: list[FitEpisode]) -> tuple[dict, list[str]]:
    """Fit the leg model by a grid over the distinct legs of the window (no `back to` leg)."""
    distinct = defaultdict(list)
    for episode in episodes:
        if float(episode.row["facing_change_deg"]):
            continue
        transit = next((t for t, m in episode.events if m == "phase TRANSIT"), None)
        legs, previous = legs_of(episode.events), None
        for leg in legs:
            if transit is not None and leg.start >= transit and previous is not None \
                    and not leg.label.startswith("back to"):
                key = (tuple(round(v, 3) for v in previous.end), leg.target,
                       episode.row["facing_deg"])
                distinct[key].append((leg.duration, episode.row))
            previous = leg
    best = None
    for factor in SPEED_FACTORS:
        for stand in LEG_STANDS_SEC:
            timing = sim.SimTiming(speed_factor=factor, leg_start_still_sec=stand)
            squares, n = 0.0, 0
            for (start, target, _), logged in distinct.items():
                kinematic = kinematic_leg_sec(start, target, _person(logged[0][1]), timing)
                gazebo = statistics.fmean(d for d, _ in logged)
                squares += len(logged) * (gazebo - kinematic) ** 2
                n += len(logged)
            rmse = math.sqrt(squares / n)
            if best is None or rmse < best[0] - 1e-9:
                best = (rmse, factor, stand)
    rmse, factor, stand = best
    return ({"speed_factor": factor, "leg_start_still_sec": stand},
            [f"legs: {len(distinct)} distinct legs; RMSE {rmse:.2f} s per leg at speed factor "
             f"{factor:g}, stand {stand:g} s"])


def _fit_park(episodes: list[FitEpisode], kind: str) -> tuple[Optional[float], str]:
    """
    Fit the park reach of `kind` (offer / place): the least clearance error at the park.

    The error is the footprint clearance at the model's park pose against the
    clearance at the base pose the log reports as REACHED: the row's
    min_clearance_m is set on the route in some conditions (facing 30 deg:
    0.38 m on the route, 0.58 m parked), which no park reach can change.
    """
    cases = []
    for episode in episodes:
        spans, row = episode_spans(episode.events), episode.row
        if f"{kind}_target" not in spans or "standoff" not in spans \
                or float(row["facing_change_deg"]):
            continue
        person = _person(row)
        bearing, distance = spans["standoff"]
        pose = core.standoff_pose(person, bearing, distance, 0.0, CFG)
        logged = core.footprint_clearance(spans[f"{kind}_base"], CFG.footprint, person, CFG)
        cases.append((core.pre_standoff_pose(person, pose, CFG), pose,
                      spans[f"{kind}_target"][:2], person, logged))
    if not cases:
        return None, f"park reach ({kind}): no episodes"
    scored = []
    for reach in PARK_REACHES_M:
        errors = [abs(core.footprint_clearance(sim.park_pose(pre, pose, target, reach),
                                               CFG.footprint, person, CFG) - logged)
                  for pre, pose, target, person, logged in cases]
        scored.append((statistics.fmean(errors), max(errors), reach))
    error, worst, reach = min(scored)
    return reach, (f"park reach ({kind}): {reach:g} m over {len(cases)} episodes; "
                   f"park clearance error mean {error:.3f} m, max {worst:.3f} m")


def _mean(spans: list[dict], key: str) -> tuple[Optional[float], int]:
    values = [s[key] for s in spans if key in s]
    return (statistics.fmean(values) if values else None), len(values)


def fit_timing(episodes: list[FitEpisode]) -> tuple[dict, list[str]]:
    """Fit the `timing` values on the episodes (repetitions 0 and 1); the values and a report."""
    values, report = dict(sim.SIM_DEFAULTS), [f"{len(episodes)} episodes (repetitions 0, 1)"]
    spans = [episode_spans(e.events) for e in episodes]
    slides = {"lower": LOWER_M / sim.RETREAT_SPEED_MPS,
              "back_off": sim.RETREAT_DISTANCE_M / sim.RETREAT_SPEED_MPS}
    for key, span in (("approach_switch_sec", "approach_switch"), ("release_sec", "release"),
                      ("hover_reach_sec", "hover_reach"), ("set_down_sec", "set_down"),
                      ("hand_back_sec", "hand_back"), ("carry_sec", "carry"),
                      ("slide_overhead_sec", "lower"), ("back_off_overhead_sec", "back_off")):
        mean, n = _mean(spans, span)
        if mean is not None:
            values[key] = round(mean - slides.get(span, 0.0), 2)
            report.append(f"{key}: {values[key]:g} s (n {n})")
    plans = defaultdict(list)
    for s in spans:
        for seconds, vias in s["plan"]:
            plans[vias].append(seconds)
    for vias, key in ((0, "plan_direct_sec"), (1, "plan_one_waypoint_sec"),
                      (2, "plan_two_waypoint_sec")):
        if plans[vias]:
            values[key] = round(statistics.fmean(plans[vias]), 2)
            report.append(f"{key}: {values[key]:g} s (n {len(plans[vias])})")
    reaches = [(s["offer_travel"], s["offer_reach"]) for s in spans
               if "offer_travel" in s and "offer_reach" in s]
    if len(reaches) >= 2:
        base, per_m = line_fit([t for t, _ in reaches], [d for _, d in reaches])
        values.update(offer_reach_base_sec=round(base, 2), offer_reach_per_m=round(per_m, 1),
                      offer_reach_min_sec=round(min(d for _, d in reaches), 1))
        report.append(f"offer reach: {base:.2f} s + {per_m:.1f} s/m x travel, at least "
                      f"{values['offer_reach_min_sec']:g} s (n {len(reaches)})")
    legs, lines = _fit_legs(episodes)
    values.update(legs)
    report += lines
    for kind in ("offer", "place"):
        reach, line = _fit_park(episodes, kind)
        if reach is not None:
            values[f"park_reach_{kind}_m"] = reach
        report.append(line)
    report.append("tcp_shortfall_m, pick_end_pose, tick_sec, drive_timeout_sec: kept "
                  "(the doc's tracking error, the config, the code)")
    return values, report


def timing_block(values: dict) -> str:
    """Return the `timing:` YAML block of the values (the comments are the YAML file's)."""
    lines = ["timing:"]
    for key in sim.SIM_DEFAULTS:
        value = values[key]
        if isinstance(value, (list, tuple)):
            text = "[" + ", ".join(f"{v:g}" for v in value) + "]"
        else:
            text = f"{value:g}"
        lines.append(f"  {key}: {text}")
    return "\n".join(lines)


# ---- the gate -----------------------------------------------------------------------------------


class RuleResult(NamedTuple):
    """One rule of the gate: its name, whether it passed and its table lines."""

    name: str
    passed: bool
    lines: list


def _versions(rows: dict) -> list[str]:
    return sorted({key[0] for key in rows})


def _paired(gazebo: dict, simulated: dict, version: str, repetition: Optional[str] = None):
    return [(gazebo[k], simulated[k]) for k in sorted(gazebo)
            if k in simulated and k[0] == version and (repetition is None or k[1] == repetition)]


def _group(row: dict) -> str:
    return analyze.group_of(analyze.condition_of_row(row))


def _verdict(ok: bool) -> str:
    return "PASS" if ok else "FAIL"


def _outcome_rule(gazebo: dict, simulated: dict) -> RuleResult:
    lines, passed = ["| version | agree | rate | verdict |", "|---|---|---|---|"], True
    for version in _versions(gazebo):
        pairs = _paired(gazebo, simulated, version)
        agree = sum(g["outcome"] == s["outcome"] for g, s in pairs)
        rate = agree / len(pairs) if pairs else 0.0
        ok = rate >= MIN_OUTCOME_AGREEMENT
        passed &= ok
        lines.append(f"| {version} | {agree}/{len(pairs)} | {rate:.3f} | {_verdict(ok)} |")
    misses = [f"- v{k[0]} r{k[1]} #{k[2]} ({_group(g)}): Gazebo {g['outcome']}, "
              f"simulator {simulated[k]['outcome']}"
              for k, g in sorted(gazebo.items())
              if k in simulated and g["outcome"] != simulated[k]["outcome"]]
    return RuleResult(RULE_NAMES[0], passed, lines + ["", *misses])


def _by_group(gazebo, simulated, metric):
    """{(version, group): [(gazebo value, simulator value)]} on repetition 2, equal outcomes."""
    groups = defaultdict(list)
    for version in _versions(gazebo):
        for g, s in _paired(gazebo, simulated, version, CHECK_REPETITION):
            a, b = analyze.number(g, metric), analyze.number(s, metric)
            if g["outcome"] == s["outcome"] and a is not None and b is not None:
                groups[(version, _group(g))].append((a, b))
    return groups


def _primary_rule(gazebo: dict, simulated: dict) -> RuleResult:
    lines = ["| version | group | n | MAE (s) | verdict |", "|---|---|---|---|---|"]
    passed = True
    for (version, group), pairs in sorted(_by_group(gazebo, simulated,
                                                    analyze.PRIMARY_METRIC).items()):
        mae = statistics.fmean(abs(a - b) for a, b in pairs)
        ok = mae <= analyze.PRIMARY_THRESHOLD_SEC
        passed &= ok
        lines.append(f"| {version} | {group} | {len(pairs)} | {mae:.2f} | {_verdict(ok)} |")
    return RuleResult(RULE_NAMES[1], passed, lines)


def _duration_rule(gazebo: dict, simulated: dict) -> RuleResult:
    lines = ["| version | group | n | Gazebo (s) | simulator (s) | ratio | verdict |",
             "|---|---|---|---|---|---|---|"]
    passed = True
    for (version, group), pairs in sorted(_by_group(gazebo, simulated, "duration_sec").items()):
        a, b = statistics.fmean(p[0] for p in pairs), statistics.fmean(p[1] for p in pairs)
        ratio = b / a if a else math.inf
        ok = abs(ratio - 1.0) <= MAX_DURATION_ERROR
        passed &= ok
        lines.append(f"| {version} | {group} | {len(pairs)} | {a:.1f} | {b:.1f} | {ratio:.3f} | "
                     f"{_verdict(ok)} |")
    return RuleResult(RULE_NAMES[2], passed, lines)


def _locked_mean(rows: list[dict], metric: str, scope: str) -> Optional[float]:
    delivered = [r for r in rows if r["outcome"] in analyze.DELIVERED
                 and (scope != analyze.HAND_EXTENDS_SCOPE or analyze.hand_extends(r))]
    values = [v for v in (analyze._value(r, metric) for r in delivered) if v is not None]
    return statistics.fmean(values) if values else None


def _difference(rows: dict, versions: list[str], metric: str, scope: str) -> Optional[float]:
    means = [_locked_mean([r for k, r in rows.items() if k[0] == v], metric, scope)
             for v in versions]
    return None if None in means else means[-1] - means[0]


def _rank(gz: Optional[float], sm: Optional[float], threshold: float) -> Optional[bool]:
    if gz is None or sm is None:
        return None
    if abs(gz) >= threshold:
        return sm != 0.0 and math.copysign(1.0, sm) == math.copysign(1.0, gz)
    return abs(sm) < threshold


def _success_difference(rows: dict, versions: list[str]) -> float:
    rates = []
    for version in (versions[0], versions[-1]):
        mine = [r for k, r in rows.items() if k[0] == version]
        rates.append(sum(r["success"] == "1" for r in mine) / len(mine))
    return rates[1] - rates[0]


def _ranking_rule(gazebo: dict, simulated: dict) -> RuleResult:
    versions = _versions(gazebo)
    paired = {k: r for k, r in simulated.items() if k in gazebo}
    lines = [f"Differences are version {versions[-1]} minus version {versions[0]}.", "",
             "| metric | rows | threshold | Gazebo | simulator | verdict |",
             "|---|---|---|---|---|---|"]
    passed = True
    for metric, threshold, _, scope, _ in analyze.LOCKED:
        gz = _difference(gazebo, versions, metric, scope)
        sm = _difference(paired, versions, metric, scope)
        ok = _rank(gz, sm, threshold)
        passed &= ok is not False
        verdict = "n/a" if ok is None else _verdict(ok)
        lines.append(f"| {metric} | {scope} | {threshold:g} | {analyze._fmt(gz)} | "
                     f"{analyze._fmt(sm)} | {verdict} |")
    gz, sm = _success_difference(gazebo, versions), _success_difference(paired, versions)
    ok = _rank(gz, sm, analyze.SUCCESS_MARGIN)
    passed &= ok
    lines.append(f"| success rate | all | {analyze.SUCCESS_MARGIN:g} | {gz:.3f} | {sm:.3f} | "
                 f"{_verdict(ok)} |")
    return RuleResult(RULE_NAMES[3], passed, lines)


def gate_rules(gazebo: dict, simulated: dict) -> list[RuleResult]:
    """Evaluate the four rules on rows keyed by row_key (strings as in the CSV files)."""
    return [_outcome_rule(gazebo, simulated), _primary_rule(gazebo, simulated),
            _duration_rule(gazebo, simulated), _ranking_rule(gazebo, simulated)]


def _text(row: dict) -> dict:
    return {key: "" if value is None else str(value) for key, value in row.items()}


def simulate(jobs: int, timing=None) -> dict:
    """Rule versions 1 and 2 on the 34 conditions x 3 repetitions; rows keyed by row_key."""
    rows = {}
    for version in (1, 2):
        decider = f"rule{version}"
        specs = simbatch.select_specs("baseline", decider, [0, 1, 2])
        for row in simbatch.run_specs(specs, decider, jobs, timing):
            text = _text(row)
            rows[row_key(text)] = text
    return rows


# ---- Stage 1b: the scan survey's bags -----------------------------------------------------------


def detach_offset(events: list[tuple[float, str]]) -> float:
    """Wall seconds from the log's `phase RELEASE` to the detach line after it."""
    offset = _span(events, "phase RELEASE", "grasp -> release")
    if offset is None:
        raise ValueError("the log has no RELEASE phase followed by a detach line")
    return offset


def survey_rows(root: Path = SURVEY_ROOT) -> list[dict]:
    """Replay each survey bag; return the fixture's rows (survey row and replay side by side)."""
    gazebo = {r["episode_id"]: r for r in read_fixture(root / "episodes.csv")}
    rows = []
    for episode in map(str, SURVEY_EPISODES):
        row = gazebo[episode]
        offset = detach_offset(log_events((root / f"episode_{episode}.log").read_text()))
        messages = survey.bag_messages(root / f"bag_{episode}" / f"bag_{episode}_0.db3")
        values = survey.replay(messages, offset, sim.metrics_model.EpisodeMetrics(CFG),
                               core.PersonState).values
        rows.append({
            **{key: row[key] for key in SURVEY_COLUMNS[:7]},
            "replayed_time_outside_70_sec": round(values["time_outside_70_sec"], 4),
            "delivery_outside_70_sec": round(values["delivery_outside_70_sec"], 4),
            "delivery_window_sec": round(values["delivery_window_sec"], 4)})
    return rows


def self_check(rows: list[dict]) -> list[str]:
    """Return the episodes whose replayed time_outside_70_sec is off the survey row's."""
    return [f"episode {r['episode_id']}: replayed {r['replayed_time_outside_70_sec']} s, "
            f"survey {r['time_outside_70_sec']} s" for r in rows
            if abs(float(r["replayed_time_outside_70_sec"]) - float(r["time_outside_70_sec"]))
            > SURVEY_SELF_CHECK_SEC]


def write_rows(rows: list[dict], path: Path, columns: tuple) -> None:
    """Write `rows` (their `columns`) to a CSV."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=columns)
        writer.writeheader()
        for row in rows:
            writer.writerow({key: row[key] for key in columns})


def simulate_survey(jobs: int, timing=None) -> dict:
    """Play the survey's episodes with rule version 1 (repetition 0); rows by episode id."""
    specs = simbatch.select_specs("baseline", "rule1", [0], only=list(SURVEY_EPISODES))
    rows = simbatch.run_specs(specs, "rule1", jobs, timing)
    return {str(r["episode_id"]): _text(r) for r in rows}


def survey_rule(gazebo: list[dict], simulated: dict) -> RuleResult:
    """Check the simulator's delivery measure within SURVEY_MAX_ERROR_SEC of Gazebo's."""
    lines = ["| episode | facing (deg) | Gazebo (s) | simulator (s) | difference (s) | "
             "window Gazebo / simulator (s) | simulator outcome | verdict |",
             "|---|---|---|---|---|---|---|---|"]
    passed = True
    for row in gazebo:
        mine = simulated.get(row["episode_id"])
        if mine is None:
            passed = False
            lines.append(f"| {row['episode_id']} | {row['facing_deg']} | | | | | not played | "
                         "FAIL |")
            continue
        a, b = float(row["delivery_outside_70_sec"]), float(mine["delivery_outside_70_sec"])
        ok = abs(b - a) <= SURVEY_MAX_ERROR_SEC
        passed &= ok
        lines.append(f"| {row['episode_id']} | {row['facing_deg']} | {a:.2f} | {b:.2f} | "
                     f"{b - a:+.2f} | {float(row['delivery_window_sec']):.1f} / "
                     f"{float(mine['delivery_window_sec']):.1f} | {mine['outcome']} | "
                     f"{_verdict(ok)} |")
    return RuleResult("delivery measure", passed, lines)


def render_gate(results: list[RuleResult], source: str) -> str:
    """Return the gate's markdown report."""
    passed = all(r.passed for r in results)
    summary = ", ".join(f"{r.name} {_verdict(r.passed)}" for r in results)
    lines = ["# Fidelity gate of the kinematic simulator", "",
             f"Gazebo rows: `{source}`. Verdict: **{_verdict(passed)}** ({summary}).", ""]
    for result in results:
        lines += [f"## {result.name.capitalize()}: {_verdict(result.passed)}", "",
                  *result.lines, ""]
    return "\n".join(lines)


# ---- command line ----------------------------------------------------------------------------


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Fit and check the kinematic simulator.")
    commands = parser.add_subparsers(dest="command", required=True)
    fixture = commands.add_parser("fixture", help="write the final Gazebo rows to the fixture")
    fixture.add_argument("--results", type=Path, default=RESULTS_ROOT)
    fixture.add_argument("--out", type=Path, default=FIXTURE)
    fitting = commands.add_parser("fit", help="print the fitted timing block")
    fitting.add_argument("--results", type=Path, default=RESULTS_ROOT)
    check = commands.add_parser("check", help="the four rules; exit 0 when all pass")
    check.add_argument("--results", type=Path, default=None,
                       help="read the Gazebo rows from result directories (default: fixture)")
    check.add_argument("--out", type=Path, default=None, help="markdown file to write")
    check.add_argument("--jobs", type=int, default=8)
    survey = commands.add_parser("survey-fixture", help="replay the scan survey's bags")
    survey.add_argument("--survey", type=Path, default=SURVEY_ROOT)
    survey.add_argument("--out", type=Path, default=SURVEY_FIXTURE)
    check_survey = commands.add_parser("check-survey",
                                       help="the delivery measure against the survey")
    check_survey.add_argument("--out", type=Path, default=None, help="markdown file to write")
    check_survey.add_argument("--jobs", type=int, default=4)
    return parser


def _survey_command(args: argparse.Namespace) -> int:
    if args.command == "survey-fixture":
        rows = survey_rows(args.survey.expanduser())
        failures = self_check(rows)
        for line in failures:
            print(f"self-check failed: {line}", file=sys.stderr)
        if failures:
            return 1
        write_rows(rows, args.out, SURVEY_COLUMNS)
        print(f"{len(rows)} replayed survey episodes -> {args.out}")
        return 0
    result = survey_rule(read_fixture(SURVEY_FIXTURE), simulate_survey(args.jobs))
    text = render_gate([result], str(SURVEY_FIXTURE.relative_to(PKG))).replace(
        "# Fidelity gate of the kinematic simulator",
        "# The delivery measure against the Gazebo scan survey")
    if args.out is not None:
        args.out.expanduser().parent.mkdir(parents=True, exist_ok=True)
        args.out.expanduser().write_text(text)
    print(text)
    return 0 if result.passed else 1


def main(argv: Optional[list[str]] = None) -> int:
    """Run one command; check returns 1 when a rule fails."""
    args = _parser().parse_args(argv)
    if args.command in ("survey-fixture", "check-survey"):
        return _survey_command(args)
    if args.command == "fixture":
        rows = final_gazebo_rows(args.results.expanduser())
        write_fixture(rows, args.out)
        print(f"{len(rows)} final rows -> {args.out}")
        return 0
    if args.command == "fit":
        root = args.results.expanduser()
        values, report = fit_timing(fit_episodes(final_gazebo_rows(root), root))
        print("\n".join(f"# {line}" for line in report))
        print(timing_block(values))
        return 0
    if args.results is not None:
        source = str(args.results)
        gazebo_rows = final_gazebo_rows(args.results.expanduser())
    else:
        source, gazebo_rows = str(FIXTURE.relative_to(PKG)), read_fixture(FIXTURE)
    gazebo = {row_key(r): r for r in gazebo_rows}
    results = gate_rules(gazebo, simulate(args.jobs))
    text = render_gate(results, source)
    if args.out is not None:
        args.out.expanduser().parent.mkdir(parents=True, exist_ok=True)
        args.out.expanduser().write_text(text)
    print(text)
    return 0 if all(r.passed for r in results) else 1


if __name__ == "__main__":
    sys.exit(main())
