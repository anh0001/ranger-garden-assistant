#!/usr/bin/env python3
r"""
Stage 4's development grid (R015 to R018; refine-logs/R014_PRESTATED.md), kinematic only.

  python3 src/ranger_sim/tools/run_handover_stage4_grid.py --set D \
      --root ~/.ros/handover_results/stage4/D --jobs 48

Each decider runs under 23 contracts: as it is (off); P0 at m_park 0; P-A at m_park 0,
0.03, 0.07; P-M and P-AM at m_park 0, 0.03, 0.07 under each withdrawal timing of the
bracket (config/handover_withdrawal_bracket/{nominal,slow,fast}.json). The deciders:
rule versions 2 to 4, and the frozen `stage1` and `stage1b` weights of seeds 0 to 4
(<weights-root>/<family>/train/seed<k>/policy.npz, labelled <family>_seed<k>): 13 x 23 =
299 runs. Every run is run_handover_sim_batch.py's main with the same options, written to
<root>/<decider>/<contract> (off, P0_m0.00, P-A_m0.03, P-AM_m0.07_slow, ...).

A run whose run.json exists is skipped (a crash is resumed by running the grid again); a
run directory with rows but no run.json is refused, to be deleted by hand and re-run.
--deciders selects a part (rule2, rules, stage1, stage1b_seed3, ...); --only passes episode
indices through (the dry run on set B); --list prints the runs and plays nothing. C,
C_turn and C's held-out sets need --open-confirmation, as in the batch tool.
--confirmation FAMILY M_PARK replaces the grid with R021's 15 runs for the frozen method:
rule version 2 as it is and under P0, rule versions 2 to 4 under P-A at M_PARK, and the
family's five seeds under P0 at 0 and P-A at M_PARK. Reads and writes files only: it
opens no ROS topic and commands nothing. Simulation results only.
"""

import argparse
import dataclasses
import importlib.util
from pathlib import Path
import sys
import time
from typing import Optional

PKG = Path(__file__).resolve().parents[1]
RESULTS_NAME, RUN_NAME = "episodes.csv", "run.json"


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


simbatch = _load("run_handover_sim_batch", PKG / "tools" / "run_handover_sim_batch.py")
turn_sets = simbatch.turn_sets

RULES = ("rule2", "rule3", "rule4")
FAMILIES = ("stage1", "stage1b")
SEEDS = tuple(range(5))
MARGINS = (0.0, 0.03, 0.07)
BRACKET = ("nominal", "slow", "fast")
BRACKET_DIR = PKG / "config" / "handover_withdrawal_bracket"
WEIGHTS_ROOT = Path("~/.ros/handover_results")


@dataclasses.dataclass(frozen=True)
class Run:
    """One run of the grid: a decider under one contract (and the monitor's timing)."""

    label: str  # rule2 .. rule4 or <family>_seed<k>
    decider: str  # the batch tool's --decisions
    mechanism: str
    m_park: float
    timing: Optional[str]  # the bracket's name; None without the monitor

    @property
    def name(self) -> str:
        """The run's directory under the grid's root."""
        if self.mechanism == "off":
            return f"{self.label}/off"
        tail = f"_{self.timing}" if self.timing else ""
        return f"{self.label}/{self.mechanism}_m{self.m_park:.2f}{tail}"


def contracts() -> list[tuple[str, float, Optional[str]]]:
    """The 23 contracts every decider runs under, as (mechanism, m_park, timing)."""
    rows = [("off", 0.0, None), ("P0", 0.0, None)]
    rows += [("P-A", m, None) for m in MARGINS]
    for mechanism in ("P-M", "P-AM"):
        rows += [(mechanism, m, timing) for m in MARGINS for timing in BRACKET]
    return rows


def all_deciders() -> list[str]:
    return [*RULES, *(f"{family}_seed{k}" for family in FAMILIES for k in SEEDS)]


def expand_deciders(names: list[str]) -> list[str]:
    """Return the decider labels `names` selects (rules, a family, or one label)."""
    known = all_deciders()
    chosen: list[str] = []
    for name in names:
        if name == "rules":
            group = list(RULES)
        elif name in FAMILIES:
            group = [f"{name}_seed{k}" for k in SEEDS]
        elif name in known:
            group = [name]
        else:
            raise ValueError(f"unknown decider '{name}': rules, {', '.join(FAMILIES)} "
                             f"or one of {known}")
        chosen += [label for label in group if label not in chosen]
    return chosen


def _decider(label: str, weights_root: Path) -> str:
    if label in RULES:
        return label
    family, seed = label.rsplit("_seed", 1)
    return (simbatch.POLICY_PREFIX
            + str(weights_root / family / "train" / f"seed{seed}" / "policy.npz"))


def grid(weights_root: Path, deciders: Optional[list[str]] = None) -> list[Run]:
    """Return the grid's runs, decider by decider in the order of `deciders`."""
    labels = deciders if deciders is not None else all_deciders()
    return [Run(label, _decider(label, weights_root), mechanism, m_park, timing)
            for label in labels for mechanism, m_park, timing in contracts()]


def confirmation_runs(family: str, m_park: float, weights_root: Path) -> list[Run]:
    """
    R021's 15 runs on one confirmation set for the frozen method (`family`, P-A, `m_park`).

    Rule version 2 as it is and under P0 (the reference of P0's family pass rule, A3);
    rule versions 2 to 4 under the method's contract; the family's five seeds under P0 at
    0 and under P-A at `m_park`. ValueError for a family or margin outside the grid's.
    """
    if family not in FAMILIES:
        raise ValueError(f"unknown family '{family}': one of {list(FAMILIES)}")
    if m_park not in MARGINS:
        raise ValueError(f"m_park must be one of {list(MARGINS)}, got {m_park}")
    runs = [Run("rule2", "rule2", "off", 0.0, None), Run("rule2", "rule2", "P0", 0.0, None)]
    runs += [Run(rule, rule, "P-A", m_park, None) for rule in RULES]
    for label in (f"{family}_seed{k}" for k in SEEDS):
        decider = _decider(label, weights_root)
        runs += [Run(label, decider, "P0", 0.0, None), Run(label, decider, "P-A", m_park, None)]
    return runs


def argv_of(run: Run, set_name: str, root: Path, bracket: Path, jobs: int,
            only: Optional[list[int]] = None, open_confirmation: bool = False) -> list[str]:
    """Return the batch tool's arguments for `run`."""
    argv = ["--set", set_name, "--decisions", run.decider, "--mechanism", run.mechanism,
            "--m-park", f"{run.m_park:g}", "--jobs", str(jobs), "--out", str(root / run.name)]
    if run.label not in RULES:
        argv += ["--label", run.label]
    if run.timing is not None:
        argv += ["--withdrawal", str(bracket / f"{run.timing}.json")]
    if only is not None:
        argv += ["--only", *(str(index) for index in only)]
    if open_confirmation:
        argv.append("--open-confirmation")
    return argv


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Play Stage 4's development grid.")
    parser.add_argument("--set", required=True, choices=simbatch.SETS)
    parser.add_argument("--root", type=Path, required=True, help="the grid's result directory")
    parser.add_argument("--deciders", nargs="+", default=None,
                        help="rules | stage1 | stage1b | a label (default: all 13)")
    parser.add_argument("--weights-root", type=Path, default=WEIGHTS_ROOT)
    parser.add_argument("--bracket", type=Path, default=BRACKET_DIR)
    parser.add_argument("--jobs", type=int, default=1)
    parser.add_argument("--only", type=int, nargs="*", default=None)
    parser.add_argument("--open-confirmation", action="store_true")
    parser.add_argument("--confirmation", nargs=2, metavar=("FAMILY", "M_PARK"), default=None,
                        help="R021's 15 runs for the frozen method instead of the grid")
    parser.add_argument("--list", action="store_true", help="print the runs, play nothing")
    return parser


def runs_of(args: argparse.Namespace) -> list[Run]:
    """The runs `args` asks for: R021's 15 (--confirmation) or the grid (--deciders)."""
    weights_root = args.weights_root.expanduser()
    try:
        if args.confirmation is not None:
            if args.deciders:
                raise ValueError("--confirmation names its own deciders: drop --deciders")
            family, margin = args.confirmation
            return confirmation_runs(family, round(float(margin), 6), weights_root)
        deciders = expand_deciders(args.deciders) if args.deciders else None
    except ValueError as error:
        raise SystemExit(str(error)) from error
    return grid(weights_root, deciders)


def main(argv: Optional[list[str]] = None) -> int:
    """Play every run of the grid that is not done yet; 0 on success."""
    args = _parser().parse_args(argv)
    if args.set in turn_sets.CONFIRMATION_SETS and not args.open_confirmation:
        raise SystemExit(f"set {args.set} is a confirmation set, opened once after the "
                         f"freeze: pass --open-confirmation to play it")
    root = args.root.expanduser()
    runs = runs_of(args)
    if args.list:
        for run in runs:
            print(run.name)
        return 0
    for run in runs:  # a partial run is refused before anything is played
        out = root / run.name
        if (out / RESULTS_NAME).exists() and not (out / RUN_NAME).exists():
            raise SystemExit(f"{out} is partial (rows without run.json): delete it and "
                             f"run the grid again")
    for number, run in enumerate(runs, 1):
        if (root / run.name / RUN_NAME).exists():
            continue
        started = time.time()
        simbatch.main(argv_of(run, args.set, root, args.bracket.expanduser(), args.jobs,
                              args.only, args.open_confirmation))
        print(f"[{number}/{len(runs)}] {run.name} in {time.time() - started:.1f} s",
              flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
