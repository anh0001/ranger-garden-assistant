#!/usr/bin/env python3
r"""
Fit the kinematic withdrawal to Gazebo's records and check it on new cells (R011b).

The form, the records, the estimator and the criteria are refine-logs/R011B_PRESTATED.md's
(which keeps refine-logs/R010A_PRESTATED.md's form and adds two corrections and a line
for CARRY). The first calibration (R011, which failed) used this tool at commit a7c1b14.

  python3 src/ranger_sim/tools/fit_handover_withdrawal.py fit \
      --g0b ~/.ros/handover_results/stage4_g0b \
      --d1 ~/.ros/handover_results/stage4_g0b_d1/run2 \
      --spread ~/.ros/handover_results/stage4_spread_r1 \
      --out src/ranger_sim/config/handover_withdrawal_fit.json
  python3 src/ranger_sim/tools/fit_handover_withdrawal.py check \
      --params src/ranger_sim/config/handover_withdrawal_fit.json \
      --results ~/.ros/handover_results/stage4_r011b --out ~/.ros/handover_results/stage4_r011b

fit    reads the 24 development runs (G0b's withdrawals, episode 4 from --d1, the
       repetition in --spread), writes the parameters and prints the fit's own residuals
check  reads the parameter file and the 12 cells of the set `calib` (for each cell the
       first of the --results directories whose run has a request), plays their
       kinematic counterparts once, writes check.txt in --out and refuses to run where
       one exists: exit 0 when every criterion holds in 12 of 12, 1 otherwise

The kinematic counterpart of a cell is the kinematic episode of its condition (batch
seed 0, rule version 2, mechanism P-M, m_park 0) playing the cell's own poll script;
its first withdrawal is compared with the record's first request. Reads files and plays
kinematic episodes only. Simulation results only.
"""

import argparse
import csv
import dataclasses
import functools
import importlib.util
import json
from pathlib import Path
import statistics
import sys
from typing import Optional

PKG = Path(__file__).resolve().parents[1]


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


sim_batch = _load("run_handover_sim_batch", PKG / "tools" / "run_handover_sim_batch.py")
batch, ce = sim_batch.batch, sim_batch.contract_sim
cc, sim = ce.cc, ce.sim

WITHDRAWALS = tuple(range(12))  # a scripted set's withdrawal cells
DEV_SET, CHECK_SET = "g0b", "calib"
D1_EPISODE = 4  # G0b's record of it is the deviation D1's
SEED, DECIDER, MECHANISM, M_PARK = 0, "rule2", "P-M", 0.0
RECORDS_NAME, ROWS_NAME, CHECK_NAME = "episodes.withdrawal.jsonl", "episodes.csv", "check.txt"
WITHDRAWN, RETURNED = "withdrawn", "returned"
EARLY, MIDDLE, LATE = "early", "middle", "late"
# The criteria of R011B_PRESTATED.md ("The check").
LATENCY_TOL_SEC = 0.25
DURATION_TOL_FRACTION, DURATION_TOL_SEC = 0.20, 1.0
CLEARANCE_LOST_TOL_M = 0.02
MOVING_SPEED_MPS = 0.01  # a base speed above this is the base moving
BASE_BACK_MIN_TRAVEL_M = 0.02  # a BASE_BACK that travelled less tells no start time


@dataclasses.dataclass(frozen=True)
class Observation:
    """What one withdrawal showed: Gazebo's from a record, the kinematic one from an episode."""

    completed: bool
    latency_sec: float
    hand_back_sec: float
    carry_sec: float
    base_back_sec: float
    duration_sec: float  # the request to `returned`
    c_request_m: float
    c_min_m: float
    hand_back_base_m: Optional[float] = None  # Gazebo: the base's travel during HAND_BACK
    base_back_travel_m: Optional[float] = None  # Gazebo: its travel during BASE_BACK
    base_back_start_sec: Optional[float] = None  # Gazebo: BASE_BACK's start to the base moving

    @property
    def clearance_lost_m(self) -> float:
        return self.c_request_m - self.c_min_m


@dataclasses.dataclass(frozen=True)
class Cell:
    """Where an episode's script puts its request."""

    phase: str  # EARLY, MIDDLE or LATE
    paused: bool

    @property
    def latency_class(self) -> str:
        return ce.STILL if self.phase == LATE or self.paused else ce.MOVING


@dataclasses.dataclass(frozen=True)
class Run:
    """One Gazebo run of a cell, with the kinematic reach's progress at its request."""

    label: str
    set_name: str
    episode: int
    cell: Cell
    seen: Observation
    progress: float


def cell_of(poll_script: str) -> Cell:
    """Read a withdrawal script's cell: the clock and time of its request, and a pause."""
    script = ce.parse_script(poll_script)
    requests = [o for o in script if o.field == "valid" and not o.value]
    if len(requests) != 1:
        raise ValueError(f"a withdrawal script has one request, got {len(requests)}")
    request = requests[0]
    paused = any(o.field == ce.PAUSE_FIELD and o.value for o in script)
    if request.clock == ce.CLOCK_REACHED:
        return Cell(LATE, paused)
    if request.clock != ce.CLOCK_DELIVERY:
        raise ValueError(f"a request on the clock {request.clock!r} has no cell")
    return Cell(EARLY if request.start <= batch.G0_EARLY_SEC else MIDDLE, paused)


@functools.lru_cache(maxsize=None)
def _episodes(set_name: str) -> tuple:
    return tuple(batch.SETS[set_name](SEED))


def cells(set_name: str, episodes: tuple = WITHDRAWALS) -> dict:
    return {e: cell_of(_episodes(set_name)[e]["poll_script"]) for e in episodes}


# ---- Gazebo's records ---------------------------------------------------------------------


def _final(items: list[dict], episode: int, repetition: int) -> Optional[dict]:
    """The item of `episode` in `repetition` with the highest attempt, or None."""
    mine = [i for i in items if int(i["episode_id"]) == episode
            and int(i.get("repetition") or 0) == repetition]
    return max(mine, key=lambda i: int(i.get("attempt") or 0)) if mine else None


def observe(directory: Path, episode: int, repetition: int = 0) -> Optional[Observation]:
    """
    Return what `episode`'s final attempt in `directory` showed.

    None when that attempt has no request (no row, no record, or a record without a
    measure): the run is not a measurement of a withdrawal.
    """
    rows_file, records_file = directory / ROWS_NAME, directory / RECORDS_NAME
    if not rows_file.exists() or not records_file.exists():
        return None
    with rows_file.open(newline="") as handle:
        row = _final([r for r in csv.DictReader(handle) if r["episode_id"] == str(episode)],
                     episode, repetition)
    with records_file.open() as handle:
        # Only this episode's lines are parsed.
        records = [json.loads(line) for line in handle if f'"episode_id": {episode},' in line]
    record = _final(records, episode, repetition)
    if row is None or record is None or int(record["attempt"]) != int(row["attempt"]) \
            or not record["measures"]:
        return None
    return observation(record, row["outcome"])


def _travel(samples: list[dict]) -> float:
    return sum((b["t"] - a["t"]) * a["base_speed_mps"] for a, b in zip(samples, samples[1:]))


def _leg_samples(record: dict, attempt: int, leg: str) -> tuple[Optional[float], list[dict]]:
    """The start of `leg` in the request's attempt and the samples inside it."""
    times = {e["event"]: e["t"] for e in record.get("events", [])
             if e.get("leg") == leg and e.get("attempt") == attempt}
    start, end = times.get("leg_start"), times.get("leg_end")
    if start is None or end is None:
        return None, []
    return start, [s for s in record.get("samples", []) if start <= s["t"] <= end]


def observation(record: dict, outcome: str) -> Observation:
    """Return the Observation of a record's first request (its later ones are not read)."""
    m = record["measures"][0]
    legs = m["legs_sec"]
    needed = (m["hand_back_latency_sec"], m["c_min_m"], m["c_request_m"], m["end_t"])
    if any(value is None for value in needed):
        # A request whose withdrawal did not finish: not completed, and no criterion
        # holds against a missing value.
        nan = float("nan")
        return Observation(completed=False, latency_sec=nan, hand_back_sec=nan,
                           carry_sec=nan, base_back_sec=nan, duration_sec=nan,
                           c_request_m=nan, c_min_m=nan)
    _, slide = _leg_samples(record, m["attempt"], cc.HAND_BACK)
    start, back = _leg_samples(record, m["attempt"], cc.BASE_BACK)
    moving = [s["t"] for s in back if s["base_speed_mps"] > MOVING_SPEED_MPS]
    return Observation(
        completed=outcome == WITHDRAWN and m["ended"] == RETURNED,
        latency_sec=m["hand_back_latency_sec"],
        hand_back_sec=legs.get(cc.HAND_BACK, float("nan")),
        carry_sec=legs.get(cc.CARRY, float("nan")),
        base_back_sec=legs.get(cc.BASE_BACK, float("nan")),
        duration_sec=m["end_t"] - m["request_t"],
        c_request_m=m["c_request_m"], c_min_m=m["c_min_m"],
        hand_back_base_m=_travel(slide) if len(slide) > 1 else None,
        base_back_travel_m=_travel(back) if len(back) > 1 else None,
        base_back_start_sec=moving[0] - start if moving else None)


def development_runs(g0b: Path, d1: Path, spread: Path) -> list[Run]:
    """Return the 24 development runs; ValueError when one has no request."""
    cell = cells(DEV_SET)
    runs = []
    for label, directory, repetition, episodes in (
            ("G0b", g0b, 0, tuple(e for e in WITHDRAWALS if e != D1_EPISODE)),
            ("D1", d1, 0, (D1_EPISODE,)), ("repetition", spread, 1, WITHDRAWALS)):
        for episode in episodes:
            seen = observe(directory, episode, repetition)
            if seen is None:
                raise ValueError(f"{label}: episode {episode} has no request in {directory}")
            runs.append(Run(label, DEV_SET, episode, cell[episode], seen,
                            progress_of(DEV_SET, episode)))
    return runs


# ---- the fit ------------------------------------------------------------------------------


def fit(runs: list[Run]) -> tuple[dict, list[str]]:
    """
    Return the parameters and the fit's notes (R011B_PRESTATED.md, "The corrections").

    Each is an arithmetic mean over the runs named for it there, except CARRY's two,
    a least-squares line in the kinematic reach's progress at the request.
    """
    def mean(values: list[float], what: str) -> float:
        if not values:
            raise ValueError(f"no run for {what}")
        return statistics.fmean(values)

    latency = {name: mean([r.seen.latency_sec for r in runs if r.cell.latency_class == name],
                          f"the {name} latency") for name in (ce.MOVING, ce.STILL)}
    full = ce.slide_sec(sim.RETREAT_DISTANCE_M)
    late = [r for r in runs if r.cell.phase == LATE]
    settle = mean([r.seen.hand_back_sec - latency[r.cell.latency_class] - full for r in late],
                  "the settling")
    early = [r for r in runs if r.cell.phase == EARLY and not r.cell.paused]
    advanced = [(r, (r.seen.hand_back_sec - latency[ce.MOVING] - settle)
                 * sim.RETREAT_SPEED_MPS + ce.HAND_BACK_SHORT_M) for r in early]
    rate = mean([a for _, a in advanced], "the advance") / batch.G0_EARLY_SEC
    notes = [f"{r.label} episode {r.episode}: advanced {a:.4f} m at the early request"
             + ("" if a < sim.RETREAT_DISTANCE_M - 1e-6 else " (NOT below the retreat "
                "distance: the constant-rate assumption is not supported by this run)")
             for r, a in advanced]
    if len({r.progress for r in runs}) < 2:
        raise ValueError("CARRY's line needs runs at two different progresses")
    line = statistics.linear_regression([r.progress for r in runs],
                                        [r.seen.carry_sec for r in runs])
    shares = [r.seen.hand_back_base_m for r in late if r.seen.hand_back_base_m is not None]
    starts = [r.seen.base_back_start_sec for r in runs
              if r.seen.base_back_start_sec is not None
              and (r.seen.base_back_travel_m or 0.0) >= BASE_BACK_MIN_TRAVEL_M]
    params = {"latency_moving_sec": latency[ce.MOVING], "latency_still_sec": latency[ce.STILL],
              "hand_back_settle_sec": settle, "advance_rate_mps": rate,
              "carry_sec": line.intercept, "carry_per_progress_sec": line.slope,
              "hand_back_base_m": mean(shares, "the base's share of HAND_BACK"),
              "base_back_still_sec": mean(starts, "BASE_BACK's start")}
    notes.append(f"the base's share: {len(shares)} late runs; BASE_BACK's start: "
                 f"{len(starts)} runs")
    return {key: round(value, 4) for key, value in params.items()}, notes


# ---- the kinematic counterpart ------------------------------------------------------------


def counterpart(set_name: str, episode: int, timing) -> tuple[Optional[Observation], str, float]:
    """Play a cell's kinematic counterpart: its first withdrawal, latency class and progress."""
    source = _episodes(set_name)[episode]
    contract = cc.Contract(MECHANISM, M_PARK)
    spec = sim_batch.select_specs("baseline", DECIDER, [0], SEED, [source["condition"]],
                                  contract=contract)[0]
    played = ce.ContractEpisode(spec, sim_batch.CFG, sim_batch.decisions_factory(DECIDER),
                                sim.SimTiming(), contract, timing,
                                ce.parse_script(source["poll_script"]))
    ce.play(played)
    if not played.withdrawals:
        return None, "", 0.0
    w = played.withdrawals[0]
    legs = w["legs_sec"]
    seen = Observation(
        completed=w["ended"] == RETURNED, latency_sec=w["latency_sec"],
        hand_back_sec=legs.get(cc.HAND_BACK, float("nan")),
        carry_sec=legs.get(cc.CARRY, float("nan")),
        base_back_sec=legs.get(cc.BASE_BACK, float("nan")),
        duration_sec=w["end_t"] - w["request_t"],
        c_request_m=w["c_request_m"], c_min_m=w["c_min_m"])
    return seen, w["latency_class"], w["progress"]


@functools.lru_cache(maxsize=None)
def progress_of(set_name: str, episode: int) -> float:
    """The kinematic reach's progress at a cell's request (no parameter changes it)."""
    seen, _, progress = counterpart(set_name, episode, ce.default_withdrawal(sim.SimTiming()))
    if seen is None:
        raise ValueError(f"{set_name} episode {episode}: the counterpart has no request")
    return progress


def criteria(gazebo: Optional[Observation], kinematic: Optional[Observation]) -> list[tuple]:
    """Return the four criteria as (name, gazebo, kinematic, tolerance, holds)."""
    if gazebo is None or kinematic is None:
        return [("completion", None if gazebo is None else gazebo.completed,
                 None if kinematic is None else kinematic.completed, "equal", False)]
    duration_tol = max(DURATION_TOL_FRACTION * gazebo.duration_sec, DURATION_TOL_SEC)

    def line(name: str, a: float, b: float, tolerance: float) -> tuple:
        return name, a, b, round(tolerance, 3), abs(a - b) <= tolerance + 1e-9

    return [
        ("completion", gazebo.completed, kinematic.completed, "equal",
         gazebo.completed == kinematic.completed),
        line("latency_sec", gazebo.latency_sec, kinematic.latency_sec, LATENCY_TOL_SEC),
        line("duration_sec", gazebo.duration_sec, kinematic.duration_sec, duration_tol),
        line("clearance_lost_m", gazebo.clearance_lost_m, kinematic.clearance_lost_m,
             CLEARANCE_LOST_TOL_M),
    ]


def _number(value) -> str:
    return f"{value:.3f}" if isinstance(value, float) else str(value)


def compare(label: str, set_name: str, episode: int, cell: Cell,
            gazebo: Optional[Observation], timing) -> tuple[list[str], bool]:
    """Play a cell's counterpart; return its lines of the report and whether all hold."""
    kinematic, kinematic_class, _ = counterpart(set_name, episode, timing)
    differs = "" if kinematic_class == cell.latency_class else \
        f" (the script's class is {cell.latency_class}: the kinematic state is used)"
    lines = [f"{label} episode {episode} ({cell.phase}{', from a pause' if cell.paused else ''}"
             f"; kinematic latency class {kinematic_class or 'none'}{differs})"]
    if gazebo is None:
        lines.append("  no run with a request")
    all_hold = True
    for name, a, b, tolerance, holds in criteria(gazebo, kinematic):
        all_hold = all_hold and holds
        both = isinstance(a, float) and isinstance(b, float)
        lines.append(f"  {'ok  ' if holds else 'FAIL'} {name}: Gazebo {_number(a)}, kinematic "
                     f"{_number(b)},{f' diff {b - a:+.3f}' if both else ''} tolerance {tolerance}")
    if gazebo is not None and kinematic is not None:
        lines.append("  not judged: " + ", ".join(
            f"{name} Gazebo {_number(a)} / kinematic {_number(b)}" for name, a, b in (
                ("c_min_m", gazebo.c_min_m, kinematic.c_min_m),
                ("HAND_BACK", gazebo.hand_back_sec, kinematic.hand_back_sec),
                ("CARRY", gazebo.carry_sec, kinematic.carry_sec),
                ("BASE_BACK", gazebo.base_back_sec, kinematic.base_back_sec))))
    return lines, all_hold


# ---- the command line ---------------------------------------------------------------------


def run_fit(g0b: Path, d1: Path, spread: Path, out: Path) -> int:
    runs = development_runs(g0b, d1, spread)
    params, notes = fit(runs)
    out.write_text(json.dumps(params, indent=2, sort_keys=True) + "\n")
    timing = ce.withdrawal_from_values(params)
    report, held = [], 0
    for run in runs:
        lines, all_hold = compare(run.label, run.set_name, run.episode, run.cell, run.seen,
                                  timing)
        report += lines
        held += all_hold
    print("\n".join([f"parameters ({out}):", json.dumps(params, sort_keys=True), *notes,
                     "the fit's own residuals (they decide nothing):", *report,
                     f"{held} of {len(runs)} development runs hold every criterion"]))
    return 0


def first_with_request(directories: list[Path], episode: int) -> Optional[Observation]:
    """What the first directory whose run of `episode` has a request showed, or None."""
    for directory in directories:
        seen = observe(directory, episode)
        if seen is not None:
            return seen
    return None


def run_check(params_file: Path, results: list[Path], out: Path) -> int:
    report = out / CHECK_NAME
    if report.exists():
        print(f"{report} exists: the check is run one time", file=sys.stderr)
        return 2
    timing = ce.withdrawal_from_values(json.loads(params_file.read_text()))
    lines, held = [], 0
    for episode, cell in cells(CHECK_SET).items():
        cell_lines, all_hold = compare(CHECK_SET, CHECK_SET, episode, cell,
                                       first_with_request(results, episode), timing)
        lines += cell_lines
        held += all_hold
    total = len(WITHDRAWALS)
    verdict = (f"R011b check: every criterion holds in {held} of {total}" if held == total
               else f"R011b check: NOT PASSED ({held} of {total} cells hold every criterion)")
    out.mkdir(parents=True, exist_ok=True)
    text = "\n".join([f"parameters: {json.dumps(dataclasses.asdict(timing), sort_keys=True)}",
                      *lines, verdict]) + "\n"
    report.write_text(text)
    print(text, end="")
    return 0 if held == total else 1


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    modes = parser.add_subparsers(dest="mode", required=True)
    fit_mode = modes.add_parser("fit")
    fit_mode.add_argument("--g0b", type=Path, required=True, help="G0b's result directory")
    fit_mode.add_argument("--d1", type=Path, required=True, help="the deviation D1's run")
    fit_mode.add_argument("--spread", type=Path, required=True, help="the repetition's")
    fit_mode.add_argument("--out", type=Path, required=True, help="the parameter file")
    check_mode = modes.add_parser("check")
    check_mode.add_argument("--params", type=Path, required=True)
    check_mode.add_argument("--results", type=Path, nargs="+", required=True,
                            help="the calib runs' directories, the first run first")
    check_mode.add_argument("--out", type=Path, required=True, help="directory of check.txt")
    args = parser.parse_args(argv)
    try:
        if args.mode == "fit":
            return run_fit(args.g0b.expanduser(), args.d1.expanduser(),
                           args.spread.expanduser(), args.out.expanduser())
        return run_check(args.params.expanduser(), [d.expanduser() for d in args.results],
                         args.out.expanduser())
    except (OSError, ValueError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
