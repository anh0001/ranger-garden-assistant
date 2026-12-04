#!/usr/bin/env python3
r"""
Fit the kinematic withdrawal to the second gate's Gazebo records and check it (R010a).

The form, the records, the estimator and the criteria are refine-logs/R010A_PRESTATED.md's;
nothing here chooses among them.

  python3 src/ranger_sim/tools/fit_handover_withdrawal.py fit \
      --g0b ~/.ros/handover_results/stage4_g0b \
      --d1 ~/.ros/handover_results/stage4_g0b_d1/run2 \
      --out src/ranger_sim/config/handover_withdrawal_fit.json
  python3 src/ranger_sim/tools/fit_handover_withdrawal.py check \
      --params src/ranger_sim/config/handover_withdrawal_fit.json \
      --g0b ~/.ros/handover_results/stage4_g0b --out ~/.ros/handover_results/stage4_r010a

fit    reads the records of the 8 fit episodes only (episode 4 from --d1, the deviation
       D1's run), writes the five parameters and prints the fit's own residuals
check  reads the parameter file and the records of the 4 check episodes, plays their
       kinematic counterparts once, writes check.txt in --out and refuses to run where
       one exists: exit 0 when every criterion holds in 4 of 4, 1 otherwise

The kinematic counterpart of an episode is the kinematic episode of its condition
(batch seed 0, rule version 2, mechanism P-M, m_park 0) playing the episode's own
poll script. Reads files and plays kinematic episodes only. Simulation results only.
"""

import argparse
import csv
import dataclasses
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

FIT_EPISODES = (1, 2, 3, 4, 6, 8, 9, 11)
CHECK_EPISODES = (0, 5, 7, 10)
D1_EPISODE = 4  # its record is the deviation D1's, not G0b's
SEED, RULE, DECIDER, MECHANISM, M_PARK = 0, 2, "rule2", "P-M", 0.0
RECORDS_NAME, ROWS_NAME, CHECK_NAME = "episodes.withdrawal.jsonl", "episodes.csv", "check.txt"
WITHDRAWN, RETURNED = "withdrawn", "returned"
EARLY, MIDDLE, LATE = "early", "middle", "late"
# The criteria of G0B_PRESTATED.md ("Calibration (R010a)").
LATENCY_TOL_SEC = 0.25
DURATION_TOL_FRACTION, DURATION_TOL_SEC = 0.20, 1.0
CLEARANCE_TOL_M = 0.03


@dataclasses.dataclass(frozen=True)
class Observation:
    """What one withdrawal showed: Gazebo's from a record, the kinematic one from an episode."""

    completed: bool
    latency_sec: float
    hand_back_sec: float
    carry_sec: float
    base_back_sec: float
    duration_sec: float  # the request to `returned`
    c_min_m: float


@dataclasses.dataclass(frozen=True)
class Cell:
    """Where an episode's script puts its request."""

    phase: str  # EARLY, MIDDLE or LATE
    paused: bool

    @property
    def latency_class(self) -> str:
        return ce.STILL if self.phase == LATE or self.paused else ce.MOVING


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


def cells(episodes: tuple) -> dict:
    scripts = {e["episode_id"]: e["poll_script"] for e in batch.g0b_episodes(SEED)}
    return {episode: cell_of(scripts[episode]) for episode in episodes}


# ---- Gazebo's records ---------------------------------------------------------------------


def _final(items: list[dict], episode: int) -> Optional[dict]:
    """The item of `episode` (repetition 0) with the highest attempt, or None."""
    mine = [i for i in items if int(i["episode_id"]) == episode
            and int(i.get("repetition") or 0) == 0]
    return max(mine, key=lambda i: int(i.get("attempt") or 0)) if mine else None


def observe(directory: Path, episode: int) -> Observation:
    """Return what `episode`'s final attempt in `directory` showed; ValueError when unusable."""
    with (directory / ROWS_NAME).open(newline="") as handle:
        row = _final([r for r in csv.DictReader(handle) if r["episode_id"] == str(episode)],
                     episode)
    with (directory / RECORDS_NAME).open() as handle:
        # Only this episode's lines are parsed: the fit never holds a check episode's record.
        records = [json.loads(line) for line in handle
                   if f'"episode_id": {episode},' in line or f'"episode_id": {episode}}}' in line]
    record = _final(records, episode)
    if row is None or record is None:
        raise ValueError(f"episode {episode}: no row or no record in {directory}")
    if int(record["attempt"]) != int(row["attempt"]):
        raise ValueError(f"episode {episode}: the record is not of the row's attempt")
    return observation(record, row["outcome"])


def observation(record: dict, outcome: str) -> Observation:
    """Return the Observation of a recorder's record with one request."""
    measures = record["measures"]
    if len(measures) != 1:
        raise ValueError(f"episode {record['episode_id']}: {len(measures)} requests, not 1")
    m = measures[0]
    legs = m["legs_sec"]
    needed = (m["hand_back_latency_sec"], m["c_min_m"], *(legs.get(leg) for leg in cc.LEGS))
    if any(value is None for value in needed):
        raise ValueError(f"episode {record['episode_id']}: a measure is missing")
    return Observation(
        completed=outcome == WITHDRAWN and m["ended"] == RETURNED,
        latency_sec=m["hand_back_latency_sec"], hand_back_sec=legs[cc.HAND_BACK],
        carry_sec=legs[cc.CARRY], base_back_sec=legs[cc.BASE_BACK],
        duration_sec=m["end_t"] - m["request_t"], c_min_m=m["c_min_m"])


def observations(g0b: Path, d1: Optional[Path], episodes: tuple) -> dict:
    """Return {episode: Observation}; episode 4 is read from `d1` (the deviation's run)."""
    if D1_EPISODE in episodes and d1 is None:
        raise ValueError("episode 4 is the deviation D1's: --d1 is needed")
    return {e: observe(d1 if e == D1_EPISODE else g0b, e) for e in episodes}


# ---- the fit ------------------------------------------------------------------------------


def fit(observed: dict, cell: dict) -> tuple[dict, list[str]]:
    """
    Return the five parameters and the fit's notes (R010A_PRESTATED.md, "The form").

    Every parameter is an arithmetic mean over the episodes named for it there.
    """
    def mean(values: list[float], what: str) -> float:
        if not values:
            raise ValueError(f"no fit episode for {what}")
        return statistics.fmean(values)

    of_class = {name: [e for e in observed if cell[e].latency_class == name]
                for name in (ce.MOVING, ce.STILL)}
    latency = {name: mean([observed[e].latency_sec for e in members], f"the {name} latency")
               for name, members in of_class.items()}
    full = ce.slide_sec(sim.RETREAT_DISTANCE_M)
    late = [e for e in observed if cell[e].phase == LATE]
    settle = mean([observed[e].hand_back_sec - latency[cell[e].latency_class] - full
                   for e in late], "the settling")
    early = [e for e in observed if cell[e].phase == EARLY and not cell[e].paused]
    advanced = {e: (observed[e].hand_back_sec - latency[ce.MOVING] - settle)
                * sim.RETREAT_SPEED_MPS + ce.HAND_BACK_SHORT_M for e in early}
    rate = mean(list(advanced.values()), "the advance") / batch.G0_EARLY_SEC
    notes = [f"moving: {of_class[ce.MOVING]}; still: {of_class[ce.STILL]}; "
             f"late: {late}; early: {early}"]
    for episode, value in advanced.items():
        supported = value < sim.RETREAT_DISTANCE_M - 1e-6
        notes.append(f"episode {episode}: advanced {value:.4f} m at the early request"
                     + ("" if supported else " (NOT below the retreat distance: the "
                        "constant-rate assumption is not supported by this episode)"))
    params = {"latency_moving_sec": latency[ce.MOVING], "latency_still_sec": latency[ce.STILL],
              "hand_back_settle_sec": settle, "advance_rate_mps": rate,
              "carry_sec": mean([o.carry_sec for o in observed.values()], "the carry")}
    return {key: round(value, 4) for key, value in params.items()}, notes


# ---- the kinematic counterpart ------------------------------------------------------------


def counterpart(episode: int, timing) -> tuple[Optional[Observation], str]:
    """Play `episode`'s kinematic counterpart; its first withdrawal and its latency class."""
    source = batch.g0b_episodes(SEED)[episode]
    contract = cc.Contract(MECHANISM, M_PARK)
    spec = sim_batch.select_specs("baseline", DECIDER, [0], SEED, [source["condition"]],
                                  contract=contract)[0]
    played = ce.ContractEpisode(spec, sim_batch.CFG, sim_batch.decisions_factory(DECIDER),
                                sim.SimTiming(), contract, timing,
                                ce.parse_script(source["poll_script"]))
    ce.play(played)
    if not played.withdrawals:
        return None, ""
    w = played.withdrawals[0]
    legs = w["legs_sec"]
    return Observation(
        completed=w["ended"] == RETURNED, latency_sec=w["latency_sec"],
        hand_back_sec=legs.get(cc.HAND_BACK, float("nan")),
        carry_sec=legs.get(cc.CARRY, float("nan")),
        base_back_sec=legs.get(cc.BASE_BACK, float("nan")),
        duration_sec=w["end_t"] - w["request_t"], c_min_m=w["c_min_m"]), w["latency_class"]


def criteria(gazebo: Observation, kinematic: Optional[Observation]) -> list[tuple]:
    """Return the four criteria as (name, gazebo, kinematic, tolerance, holds)."""
    if kinematic is None:
        return [("completion", gazebo.completed, None, "equal", False)]
    duration_tol = max(DURATION_TOL_FRACTION * gazebo.duration_sec, DURATION_TOL_SEC)

    def within(a: float, b: float, tolerance: float) -> bool:
        return abs(a - b) <= tolerance + 1e-9

    return [
        ("completion", gazebo.completed, kinematic.completed, "equal",
         gazebo.completed == kinematic.completed),
        ("latency_sec", gazebo.latency_sec, kinematic.latency_sec, LATENCY_TOL_SEC,
         within(gazebo.latency_sec, kinematic.latency_sec, LATENCY_TOL_SEC)),
        ("duration_sec", gazebo.duration_sec, kinematic.duration_sec, round(duration_tol, 3),
         within(gazebo.duration_sec, kinematic.duration_sec, duration_tol)),
        ("c_min_m", gazebo.c_min_m, kinematic.c_min_m, CLEARANCE_TOL_M,
         within(gazebo.c_min_m, kinematic.c_min_m, CLEARANCE_TOL_M)),
    ]


def _number(value) -> str:
    return f"{value:.3f}" if isinstance(value, float) else str(value)


def compare(observed: dict, cell: dict, timing) -> tuple[list[str], bool]:
    """Play each episode's counterpart; return the report's lines and whether all hold."""
    lines, all_hold = [], True
    for episode in sorted(observed):
        gazebo = observed[episode]
        kinematic, kinematic_class = counterpart(episode, timing)
        script_class = cell[episode].latency_class
        differs = "" if kinematic_class == script_class else \
            f" (the script's class is {script_class}: the kinematic state is used)"
        lines.append(f"episode {episode} ({cell[episode].phase}"
                     f"{', from a pause' if cell[episode].paused else ''}; "
                     f"kinematic latency class {kinematic_class or 'none'}{differs})")
        for name, a, b, tolerance, holds in criteria(gazebo, kinematic):
            all_hold = all_hold and holds
            difference = "" if isinstance(a, bool) or b is None else f" diff {b - a:+.3f}"
            lines.append(f"  {'ok  ' if holds else 'FAIL'} {name}: Gazebo {_number(a)}, "
                         f"kinematic {_number(b)},{difference} tolerance {tolerance}")
        if kinematic is not None:
            lines.append("  legs (not criteria): " + ", ".join(
                f"{name} Gazebo {_number(a)} / kinematic {_number(b)}" for name, a, b in (
                    ("HAND_BACK", gazebo.hand_back_sec, kinematic.hand_back_sec),
                    ("CARRY", gazebo.carry_sec, kinematic.carry_sec),
                    ("BASE_BACK", gazebo.base_back_sec, kinematic.base_back_sec))))
    return lines, all_hold


# ---- the command line ---------------------------------------------------------------------


def run_fit(g0b: Path, d1: Path, out: Path) -> int:
    cell = cells(FIT_EPISODES)
    observed = observations(g0b, d1, FIT_EPISODES)
    params, notes = fit(observed, cell)
    out.write_text(json.dumps(params, indent=2, sort_keys=True) + "\n")
    lines, _ = compare(observed, cell, ce.withdrawal_from_values(params))
    print("\n".join([f"parameters ({out}):", json.dumps(params, sort_keys=True), *notes,
                     "the fit's own residuals (they decide nothing):", *lines]))
    return 0


def run_check(params_file: Path, g0b: Path, out: Path) -> int:
    report = out / CHECK_NAME
    if report.exists():
        print(f"{report} exists: the check is run one time", file=sys.stderr)
        return 2
    timing = ce.withdrawal_from_values(json.loads(params_file.read_text()))
    cell = cells(CHECK_EPISODES)
    lines, all_hold = compare(observations(g0b, None, CHECK_EPISODES), cell, timing)
    verdict = ("R010a check: every criterion holds in 4 of 4" if all_hold
               else "R010a check: FAILED (a criterion does not hold)")
    out.mkdir(parents=True, exist_ok=True)
    text = "\n".join([f"parameters: {json.dumps(dataclasses.asdict(timing), sort_keys=True)}",
                      *lines, verdict]) + "\n"
    report.write_text(text)
    print(text, end="")
    return 0 if all_hold else 1


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    modes = parser.add_subparsers(dest="mode", required=True)
    fit_mode = modes.add_parser("fit")
    fit_mode.add_argument("--g0b", type=Path, required=True, help="G0b's result directory")
    fit_mode.add_argument("--d1", type=Path, required=True, help="the deviation D1's run")
    fit_mode.add_argument("--out", type=Path, required=True, help="the parameter file")
    check_mode = modes.add_parser("check")
    check_mode.add_argument("--params", type=Path, required=True)
    check_mode.add_argument("--g0b", type=Path, required=True)
    check_mode.add_argument("--out", type=Path, required=True, help="directory of check.txt")
    args = parser.parse_args(argv)
    try:
        if args.mode == "fit":
            return run_fit(args.g0b.expanduser(), args.d1.expanduser(), args.out.expanduser())
        return run_check(args.params.expanduser(), args.g0b.expanduser(), args.out.expanduser())
    except (OSError, ValueError) as error:
        print(f"error: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
