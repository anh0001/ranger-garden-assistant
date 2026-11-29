#!/usr/bin/env python3
r"""
Play seeded sets of handover episodes in the kinematic simulator (no Gazebo, no ROS graph).

See docs/sim_handover_policy.md.

  python3 src/ranger_sim/tools/run_handover_sim_batch.py --set baseline --decisions rule2 \
      --repetitions 0 1 2 --jobs 8 --out ~/.ros/handover_results/stage1/sim/rule2_baseline

Sets:
  baseline  run_handover_batch.py's 34 conditions with its seeds (batch seed x 1000 +
            index + repetition x 100000), per --repetitions
  A         those 34 conditions x repetitions 0, 1, 2 with the occupied flag that
            agrees with the hand (occupied = not hand_extends, the cue's mode; the hand
            follows the condition, no misreading): test set A of Stage 1b, 102 episodes
  A_stress  the same 102 with the flag that disagrees (occupied = hand_extends):
            reported, never in the verdict (Stage 1's set A was A and A_stress together)
  B         handover_env.test_set_b(): 1000 episodes of the training distribution
  B_fast, B_slow, B_slow_limit  set B with only the reaction delay window replaced
            (HELD_OUT_DELAYS: [0.0, 0.4], [4.5, 6.5], [6.0, 8.0] s; trained delays lie
            in [0.5, 4.0] s): Stage 2's held-out sets; B_slow_limit is a patience test
Deciders (--decisions): rule1 (handover_core.RuleDecisions), rule2
  (handover_rules_v2.RuleDecisionsV2), rule3, rule4 (handover_rules_v3.py),
  policy:<policy.npz> (handover_policy.PolicyDecisions; the row's policy column is
  --label, else the file's stem, or its directory's name for policy.npz; rule_version 2).
  Give every policy a --label (stage1_seed0, stage1b_seed0): Stage 1's and Stage 1b's
  weights both live in seed<k>/ directories.

Each episode is scripts/handover_episode.py's run_episode with the decider,
the row goes to <out>/episodes.csv in the recorder's columns (an existing
results file is refused: one directory per run). --jobs N plays the episodes
in N forked processes; the rows are written in the set's order whatever N.
Reads and writes files only: it opens no ROS topic and commands nothing.
Simulation results only.
"""

import argparse
from collections import Counter
import dataclasses
import functools
import importlib.util
import math
import multiprocessing
from pathlib import Path
import sys
import time
from typing import Callable, Optional

PKG = Path(__file__).resolve().parents[1]
RESULTS_NAME = "episodes.csv"
RESULT_WAIT_SEC = 600.0  # one episode never takes this long; a dead worker does


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


sim = _load("handover_episode", PKG / "scripts" / "handover_episode.py")
rules_v3 = _load("handover_rules_v3", PKG / "scripts" / "handover_rules_v3.py")
policy = _load("handover_policy", PKG / "scripts" / "handover_policy.py")
envs = _load("handover_env", PKG / "scripts" / "handover_env.py")  # set B (no gymnasium needed)
batch = _load("run_handover_batch", PKG / "tools" / "run_handover_batch.py")
core, rules_v2 = sim.core, sim.rules_v2
person_model, metrics_model = sim.person_model, sim.metrics_model
CFG = core.default_config()
RULE_VERSION_OF = {"rule1": 1, "rule2": 2, "rule3": 3, "rule4": 4}
SIM_SCAN_CHECK = "off"  # the simulator has no scan check
POLICY_PREFIX = "policy:"
SET_A, SET_A_STRESS, SET_A_REPETITIONS = "A", "A_stress", (0, 1, 2)
# Stage 2: set B with only the reaction delay window replaced (s). Trained windows lie in
# [0.5, 4.0] s; B_slow_limit reaches the patience limits (a take needs about the delay
# plus 1.3 s, under take_timeout_sec 10 s).
HELD_OUT_DELAYS = {"B_fast": (0.0, 0.4), "B_slow": (4.5, 6.5), "B_slow_limit": (6.0, 8.0)}
SETS = ("baseline", SET_A, SET_A_STRESS, "B", *HELD_OUT_DELAYS)
POLICY_RULE_VERSION = 2  # a policy keeps version 2's speed scale and route


def decisions_factory(name: str) -> Callable:
    """
    Return the factory (cfg -> Decisions) of a decider name; ValueError for an unknown one.

    rule1 to rule4, or policy:<policy.npz> (handover_policy.PolicyDecisions;
    the file is read once, a bad one fails here).
    """
    factories = {"rule1": core.RuleDecisions, "rule2": rules_v2.RuleDecisionsV2,
                 "rule3": rules_v3.RuleDecisionsV3, "rule4": rules_v3.RuleDecisionsV4}
    if name.startswith(POLICY_PREFIX):
        weights = policy.load_weights(name[len(POLICY_PREFIX):])
        return lambda cfg: policy.PolicyDecisions(cfg, weights)
    if name not in factories:
        raise ValueError(f"unknown decider '{name}': one of {sorted(factories)} or "
                         f"{POLICY_PREFIX}<policy.npz>")
    return factories[name]


def policy_name(decider: str) -> str:
    """Return the row's policy column of a decider: the weights file's stem, or empty."""
    if not decider.startswith(POLICY_PREFIX):
        return ""
    path = Path(decider[len(POLICY_PREFIX):])
    return path.parent.name if path.stem == "policy" else path.stem


def row_label(decider: str, label: Optional[str] = None) -> str:
    """
    Return the row's policy column: `label` for a policy decider, else policy_name().

    ValueError for a label on a rule, an empty label, or one read as a rule (rule...).
    """
    if label is None:
        return policy_name(decider)
    if not decider.startswith(POLICY_PREFIX):
        raise ValueError(f"--label names a policy's rows only, not {decider}'s")
    if not label or label.startswith("rule"):
        raise ValueError(f"--label must be a non-empty name not starting with 'rule', "
                         f"got '{label}'")
    return label


def spec_of_episode(episode: dict, rule_version: int, occupied: bool = False,
                    test_set: str = "") -> "sim.EpisodeSpec":
    """Return the simulator's spec of one of run_handover_batch's episodes (the flag set)."""
    settings = sim.script_settings(
        episode["facing_yaw"], episode["hand_side"], bool(episode["hand_extends"]),
        tuple(episode["reaction_delay"]), episode["facing_change"], CFG.footprint,
        occupied=occupied)
    info = metrics_model.EpisodeInfo(
        episode_id=episode["episode_id"], seed=episode["seed"],
        facing_deg=math.degrees(episode["facing_yaw"]), hand_side=episode["hand_side"],
        hand_extends=bool(episode["hand_extends"]),
        reaction_delay=tuple(episode["reaction_delay"]),
        facing_change_deg=math.degrees(episode["facing_change"]),
        faults=tuple(episode["faults"]), rule_version=rule_version,
        repetition=episode.get("repetition", 0), attempt=0,
        fault_phase=episode.get("fault_phase", ""), scan_check=SIM_SCAN_CHECK,
        occupied=occupied, backend="kinematic", test_set=test_set)
    return sim.EpisodeSpec(settings=settings, seed=episode["seed"],
                           faults=person_model.parse_faults(episode["faults"]),
                           info=metrics_model.check_info(info))


def _for_decider(spec, decider: str, label: Optional[str] = None):
    """`spec` with the decider's rule version and policy name (or `label`) in its row."""
    version = RULE_VERSION_OF.get(decider, POLICY_RULE_VERSION)
    info = dataclasses.replace(spec.info, rule_version=version,
                               policy=row_label(decider, label))
    return dataclasses.replace(spec, info=info)


def with_delay(spec, band: tuple[float, float], test_set: str):
    """`spec` with the reaction delay window `band` and the set name `test_set`, nothing else."""
    band = (float(band[0]), float(band[1]))
    return dataclasses.replace(
        spec, settings=dataclasses.replace(spec.settings, reaction_delay=band),
        info=dataclasses.replace(spec.info, reaction_delay=band, test_set=test_set))


def select_specs(set_name: str, decider: str, repetitions: Optional[list[int]] = None,
                 seed: int = 0, only: Optional[list[int]] = None,
                 label: Optional[str] = None) -> list:
    """
    Return the specs of a set for `decider`'s rows (`label`: a policy's row name).

    baseline: the 34 conditions per repetition (default [0]); A: the 34
    conditions x repetitions 0, 1, 2 with the flag that agrees with the hand
    (102); A_stress: the same with the flag that disagrees (102); B: the 1000
    episodes of handover_env.test_set_b(); B_fast, B_slow, B_slow_limit: set B
    with HELD_OUT_DELAYS' window.
    """
    if set_name == "baseline":
        specs = [spec_of_episode(episode, 2)
                 for repetition in (repetitions or [0])
                 for episode in batch.baseline_episodes(seed, repetition)]
    elif set_name in (SET_A, SET_A_STRESS):
        agrees = set_name == SET_A
        specs = [spec_of_episode(episode, 2, bool(episode["hand_extends"]) != agrees, set_name)
                 for repetition in SET_A_REPETITIONS
                 for episode in batch.baseline_episodes(seed, repetition)]
    elif set_name == "B":
        specs = envs.test_set_b()
    elif set_name in HELD_OUT_DELAYS:
        specs = [with_delay(spec, HELD_OUT_DELAYS[set_name], set_name)
                 for spec in envs.test_set_b()]
    else:
        raise ValueError(f"unknown set '{set_name}': one of {list(SETS)}")
    return [_for_decider(spec, decider, label) for spec in specs
            if only is None or spec.info.episode_id in only]


def feasible(spec, row: dict) -> bool:
    """
    Whether a handover or a set-down was possible at all in the episode.

    analyze_handover_results.feasibility of the row's condition (the drawn hand,
    the final facing) in the episode's scene (shifted person, chair and table).
    """
    dx, dy = spec.scene_shift
    cfg = sim.shifted_config(CFG, dx, dy) if dx or dy else CFG
    text = {key: "" if value is None else str(value) for key, value in row.items()}
    xy = (round(spec.settings.x + dx, 9), round(spec.settings.y + dy, 9))
    return analyze().feasibility(analyze().condition_of_row(text), cfg, xy).feasible


@functools.lru_cache(maxsize=1)
def analyze():
    """Load tools/analyze_handover_results.py (feasibility)."""
    return _load("analyze_handover_results", PKG / "tools" / "analyze_handover_results.py")


def play(spec, decider: str, timing=None, factory: Optional[Callable] = None) -> dict:
    """Play one spec with a fresh decider (from `factory` if given); its row, with feasible."""
    row = sim.run_episode(spec, factory or decisions_factory(decider), CFG,
                          timing or sim.SimTiming())
    return {**row, "feasible": int(feasible(spec, row))}


def run_specs(specs: list, decider: str, jobs: int = 1, timing=None) -> list[dict]:
    """
    Play every spec; return the rows in the specs' order.

    jobs > 1: forked processes, each playing every jobs-th spec (fork: the
    modules loaded by path and the specs are inherited, nothing is pickled
    but the rows).
    """
    factory = decisions_factory(decider)  # a policy file is read once, before any fork
    if jobs <= 1 or len(specs) <= 1:
        return [play(spec, decider, timing, factory) for spec in specs]
    context = multiprocessing.get_context("fork")
    results = context.Queue()

    def work(first: int) -> None:
        for index in range(first, len(specs), jobs):
            try:
                results.put((index, play(specs[index], decider, timing, factory)))
            except Exception as error:  # reported by the parent, never swallowed
                results.put((index, f"{type(error).__name__}: {error}"))

    workers = [context.Process(target=work, args=(k,), daemon=True)
               for k in range(min(jobs, len(specs)))]
    for worker in workers:
        worker.start()
    rows: dict[int, dict] = {}
    try:
        while len(rows) < len(specs):
            index, row = results.get(timeout=RESULT_WAIT_SEC)
            if not isinstance(row, dict):
                raise RuntimeError(f"episode {index} failed in a worker: {row}")
            rows[index] = row
    finally:
        for worker in workers:
            worker.join(timeout=1.0)
            if worker.is_alive():
                worker.terminate()
    return [rows[i] for i in range(len(specs))]


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Play handover episodes in the simulator.")
    parser.add_argument("--set", choices=SETS, default="baseline")
    parser.add_argument("--decisions", default="rule2",
                        help="rule1 | rule2 | rule3 | rule4 | policy:<policy.npz>")
    parser.add_argument("--repetitions", type=int, nargs="+", default=None,
                        help="baseline set only (default 0)")
    parser.add_argument("--seed", type=int, default=0, help="batch seed (Gazebo's: 0)")
    parser.add_argument("--only", type=int, nargs="*", default=None,
                        help="episode indices to play (default: all)")
    parser.add_argument("--jobs", type=int, default=1)
    parser.add_argument("--label", default=None,
                        help="the rows' policy column (a policy decider only)")
    parser.add_argument("--out", type=Path, required=True, help="result directory")
    return parser


def main(argv: Optional[list[str]] = None) -> int:
    """Play the selected episodes and write their rows; 0 on success."""
    args = _parser().parse_args(argv)
    if any(r < 0 for r in args.repetitions or []) or args.jobs < 1:
        raise SystemExit("--repetitions must not be negative and --jobs must be positive")
    decisions_factory(args.decisions)  # an unknown decider fails before any episode
    row_label(args.decisions, args.label)  # so does a bad label
    out = args.out.expanduser()
    results = out / RESULTS_NAME
    if results.exists() and results.stat().st_size > 0:
        raise SystemExit(f"{results} exists: write each run to a fresh --out directory")
    specs = select_specs(args.set, args.decisions, args.repetitions, args.seed, args.only,
                         args.label)
    started = time.time()
    rows = run_specs(specs, args.decisions, args.jobs)
    for row in rows:
        metrics_model.write_row(results, row)
    outcomes = Counter(row["outcome"] for row in rows)
    print(f"{len(rows)} episodes in {time.time() - started:.1f} s -> {results}")
    print(", ".join(f"{name}: {n}" for name, n in sorted(outcomes.items())))
    return 0


if __name__ == "__main__":
    sys.exit(main())
