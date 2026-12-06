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
  D, C, C_turn  handover_turn_sets.py (Stage 4): the training distribution with the
            exogenous turn. D (500) is for development; C and C_turn (1000 each) are
            the confirmation sets, opened once after the selected method is frozen:
            they are refused without --open-confirmation
  C_fast, C_slow, C_slow_limit, C_old_trigger  handover_turn_sets.HELD_OUT_SETS:
            C with Stage 2's delay bands, or with the turn on its old trigger
            (R021's held-out sets); confirmation sets, refused as C is
  transfer  run_handover_batch.py's transfer set (R026, M7), its 58 episodes over
            repetitions 0 to 3 whatever --repetitions: the [kin] values of the Gazebo
            transfer; the monitor needs --withdrawal there, as on the turn sets
Deciders (--decisions): rule1 (handover_core.RuleDecisions), rule2
  (handover_rules_v2.RuleDecisionsV2), rule3, rule4 (handover_rules_v3.py),
  policy:<policy.npz> (handover_policy.PolicyDecisions; the row's policy column is
  --label, else the file's stem, or its directory's name for policy.npz; rule_version 2).
  Give every policy a --label (stage1_seed0, stage1b_seed0): Stage 1's and Stage 1b's
  weights both live in seed<k>/ directories.
  --offer-lock hand | hand_and_place (Stage 2b; a policy only, default off): the policy's
  waiting mask (handover_policy.wait_mask). A locked run needs a --label with the variant
  before the seed (stage1b_lock_seed1, stage1b_lockplace_seed1); an unlocked one may not.
  --mechanism off | P0 | P-A | P-M | P-AM and --m-park <m> (Stage 4, any decider, default
  off and 0): the commitment contract (handover_commitment.py) the episodes run under,
  written to every row (mechanism, m_park) and to run.json. A contract replaces the
  offer lock: the two together are refused.
  --withdrawal <timing.json> (P-M or P-AM only): the kinematic withdrawal's timing, a
  JSON object of handover_contract_episode.WithdrawalTiming values (the fitted file is
  config/handover_withdrawal_fit.json); without it the contract episode's placeholder
  is used, which is refused on D, C and C_turn. run.json names the file, its sha256
  and its values.

Each episode is scripts/handover_episode.py's run_episode with the decider,
the row goes to <out>/episodes.csv in the recorder's columns (an existing
results file is refused: one directory per run), and <out>/run.json records the
set, the decider, the label, the lock and the weights' sha256. --jobs N plays the episodes
in N forked processes; the rows are written in the set's order whatever N.
Reads and writes files only: it opens no ROS topic and commands nothing.
Simulation results only.
"""

import argparse
from collections import Counter
import dataclasses
import functools
import hashlib
import importlib.util
import json
import math
import multiprocessing
from pathlib import Path
import sys
import time
from typing import Callable, Optional

PKG = Path(__file__).resolve().parents[1]
RESULTS_NAME = "episodes.csv"
RUN_NAME = "run.json"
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
contract_sim = _load("handover_contract_episode", PKG / "scripts" / "handover_contract_episode.py")
turn_sets = _load("handover_turn_sets", PKG / "scripts" / "handover_turn_sets.py")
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
# Stage 4, M7 (refine-logs/R026_PRESTATED.md): run_handover_batch.py's transfer set, all of
# its repetitions (group S is 0, group T 1 to 3): the [kin] counterpart of the Gazebo rows.
SET_TRANSFER = "transfer"
SET_TRANSFER_REPETITIONS = (0, *batch.TRANSFER_REPETITIONS)
SETS = ("baseline", SET_A, SET_A_STRESS, "B", *HELD_OUT_DELAYS, *turn_sets.ALL_SETS,
        SET_TRANSFER)
# Where the monitor needs a fitted withdrawal timing (the placeholder is never played there).
TIMED_SETS = (*turn_sets.ALL_SETS, SET_TRANSFER)
commitment = contract_sim.cc
NO_CONTRACT = commitment.Contract()
POLICY_RULE_VERSION = 2  # a policy keeps version 2's speed scale and route
# Stage 2b: a locked policy's family carries its variant before "_seed" (family_of cuts there).
LOCK_FAMILY_SUFFIX = {policy.OFFER_LOCK_HAND: "_lock",
                      policy.OFFER_LOCK_HAND_AND_PLACE: "_lockplace"}
SEED_MARK = "_seed"


def decisions_factory(name: str, offer_lock: str = policy.OFFER_LOCK_OFF) -> Callable:
    """
    Return the factory (cfg -> Decisions) of a decider name; ValueError for an unknown one.

    rule1 to rule4, or policy:<policy.npz> (handover_policy.PolicyDecisions with
    `offer_lock`; the file is read once, a bad one fails here). A lock on a rule
    is a ValueError.
    """
    core.check_choice("offer_lock", offer_lock, policy.OFFER_LOCKS)
    factories = {"rule1": core.RuleDecisions, "rule2": rules_v2.RuleDecisionsV2,
                 "rule3": rules_v3.RuleDecisionsV3, "rule4": rules_v3.RuleDecisionsV4}
    if name.startswith(POLICY_PREFIX):
        weights = policy.load_weights(name[len(POLICY_PREFIX):])
        return lambda cfg: policy.PolicyDecisions(cfg, weights, offer_lock=offer_lock)
    if offer_lock != policy.OFFER_LOCK_OFF:
        raise ValueError(f"--offer-lock is a policy's switch, not {name}'s")
    if name not in factories:
        raise ValueError(f"unknown decider '{name}': one of {sorted(factories)} or "
                         f"{POLICY_PREFIX}<policy.npz>")
    return factories[name]


def _family_part(label: str) -> Optional[str]:
    """Return the text before "_seed" (handover_stage1_tables.family_of), or None."""
    index = label.find(SEED_MARK)
    return label[:index] if index > 0 else None


def check_lock(decider: str, label: Optional[str], offer_lock: str) -> None:
    """
    Refuse a lock that the rows' label would not carry into its own family (ValueError).

    A lock needs a policy decider and a --label <family><suffix>_seed<k> with the
    variant's suffix (_lock, _lockplace); without a lock, the row label (given or
    derived) may not carry either suffix before "_seed".
    """
    core.check_choice("offer_lock", offer_lock, policy.OFFER_LOCKS)
    name = label if label is not None else policy_name(decider)
    seed_at = name.find(SEED_MARK)
    if seed_at > 0 and "_lock" in name[seed_at:]:
        raise ValueError(f"the label '{name}' puts the lock after '_seed': its rows would "
                         f"join the unlocked family (write stage1b_lock_seed1)")
    if offer_lock == policy.OFFER_LOCK_OFF:
        family = _family_part(row_label(decider, label))
        if family and family.endswith(tuple(LOCK_FAMILY_SUFFIX.values())):
            raise ValueError(f"the label '{label or policy_name(decider)}' names a locked "
                             f"family, but --offer-lock is off")
        return
    if not decider.startswith(POLICY_PREFIX):
        raise ValueError(f"--offer-lock is a policy's switch, not {decider}'s")
    suffix = LOCK_FAMILY_SUFFIX[offer_lock]
    family = _family_part(label or "")
    if family is None or len(family) <= len(suffix) or not family.endswith(suffix):
        raise ValueError(f"--offer-lock {offer_lock} needs a --label <family>{suffix}_seed<k> "
                         f"(for example stage1b{suffix}_seed1), got {label!r}")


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
    turn_at = batch._turn_offset(episode)  # R026's exogenous turn; None: the old trigger
    settings = sim.script_settings(
        episode["facing_yaw"], episode["hand_side"], bool(episode["hand_extends"]),
        tuple(episode["reaction_delay"]), episode["facing_change"], CFG.footprint,
        occupied=occupied, facing_change_at=turn_at)
    info = metrics_model.EpisodeInfo(
        episode_id=episode["episode_id"], seed=episode["seed"],
        facing_deg=math.degrees(episode["facing_yaw"]), hand_side=episode["hand_side"],
        hand_extends=bool(episode["hand_extends"]),
        reaction_delay=tuple(episode["reaction_delay"]),
        facing_change_deg=math.degrees(episode["facing_change"]),
        faults=tuple(episode["faults"]), rule_version=rule_version,
        repetition=episode.get("repetition", 0), attempt=0,
        fault_phase=episode.get("fault_phase", ""), scan_check=SIM_SCAN_CHECK,
        occupied=occupied, backend="kinematic", test_set=test_set, turn_offset_sec=turn_at)
    return sim.EpisodeSpec(settings=settings, seed=episode["seed"],
                           faults=person_model.parse_faults(episode["faults"]),
                           info=metrics_model.check_info(info))


def _for_decider(spec, decider: str, label: Optional[str] = None, contract=NO_CONTRACT):
    """`spec` with the decider's rule version, policy name (or `label`) and contract."""
    version = RULE_VERSION_OF.get(decider, POLICY_RULE_VERSION)
    info = dataclasses.replace(spec.info, rule_version=version,
                               policy=row_label(decider, label),
                               mechanism=contract.mechanism, m_park=contract.m_park)
    return dataclasses.replace(spec, info=info)


def with_delay(spec, band: tuple[float, float], test_set: str):
    """`spec` with the reaction delay window `band` and the set name `test_set`, nothing else."""
    band = (float(band[0]), float(band[1]))
    return dataclasses.replace(
        spec, settings=dataclasses.replace(spec.settings, reaction_delay=band),
        info=dataclasses.replace(spec.info, reaction_delay=band, test_set=test_set))


def select_specs(set_name: str, decider: str, repetitions: Optional[list[int]] = None,
                 seed: int = 0, only: Optional[list[int]] = None,
                 label: Optional[str] = None, contract=NO_CONTRACT) -> list:
    """
    Return the specs of a set for `decider`'s rows (`label`: a policy's row name).

    D, C, C_turn and C's held-out sets: handover_turn_sets.turn_set(). `contract`
    goes into every row.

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
    elif set_name in turn_sets.ALL_SETS:
        specs = turn_sets.turn_set(set_name)
    elif set_name == SET_TRANSFER:
        specs = [spec_of_episode(episode, 2, test_set=SET_TRANSFER)
                 for repetition in SET_TRANSFER_REPETITIONS
                 for episode in batch.transfer_episodes(seed, repetition)]
    else:
        raise ValueError(f"unknown set '{set_name}': one of {list(SETS)}")
    return [_for_decider(spec, decider, label, contract) for spec in specs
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


def play(spec, decider: str, timing=None, factory: Optional[Callable] = None,
         contract=NO_CONTRACT, withdrawal=None) -> dict:
    """
    Play one spec with a fresh decider (from `factory` if given); its row, with feasible.

    `withdrawal`: the kinematic withdrawal's WithdrawalTiming (None: the contract
    episode's placeholder); it is reached only through the monitor.
    """
    row = contract_sim.run_episode(spec, factory or decisions_factory(decider), CFG,
                                   timing or sim.SimTiming(), contract, withdrawal)
    return {**row, "feasible": int(feasible(spec, row))}


def run_specs(specs: list, decider: str, jobs: int = 1, timing=None,
              offer_lock: str = policy.OFFER_LOCK_OFF, contract=NO_CONTRACT,
              withdrawal=None) -> list[dict]:
    """
    Play every spec; return the rows in the specs' order.

    jobs > 1: forked processes, each playing every jobs-th spec (fork: the
    modules loaded by path and the specs are inherited, nothing is pickled
    but the rows). `offer_lock` goes into the one factory the workers inherit,
    and `withdrawal` into every episode.
    """
    # A policy file is read once, before any fork; the lock is in this factory.
    factory = decisions_factory(decider, offer_lock)
    if jobs <= 1 or len(specs) <= 1:
        return [play(spec, decider, timing, factory, contract, withdrawal) for spec in specs]
    context = multiprocessing.get_context("fork")
    results = context.Queue()

    def work(first: int) -> None:
        for index in range(first, len(specs), jobs):
            try:
                results.put((index, play(specs[index], decider, timing, factory, contract,
                                         withdrawal)))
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
    parser.add_argument("--offer-lock", choices=policy.OFFER_LOCKS,
                        default=policy.OFFER_LOCK_OFF,
                        help="a policy's waiting mask (Stage 2b; default off)")
    parser.add_argument("--mechanism", choices=commitment.MECHANISMS,
                        default=commitment.MECHANISM_OFF,
                        help="the commitment contract (Stage 4; default off)")
    parser.add_argument("--m-park", type=float, default=0.0,
                        help="the contract's margin in m (0, 0.03 or 0.07; default 0)")
    parser.add_argument("--open-confirmation", action="store_true",
                        help="play set C or C_turn (once, after the freeze)")
    parser.add_argument("--withdrawal", type=Path, default=None,
                        help="the kinematic withdrawal's timing, a JSON file of "
                             "WithdrawalTiming values (P-M or P-AM only; required for "
                             "them on D, C and C_turn)")
    parser.add_argument("--out", type=Path, required=True, help="result directory")
    return parser


def contract_of(args: argparse.Namespace):
    """
    Return the run's Contract; ValueError for a combination that is refused.

    A margin without a mechanism, a margin outside the pre-stated candidates, a
    contract together with an offer lock, and a confirmation set without
    --open-confirmation are refused.
    """
    contract = commitment.Contract(args.mechanism, args.m_park)
    if not contract.protocol and contract.m_park:
        raise ValueError("--m-park needs a --mechanism other than off")
    if contract.m_park not in commitment.MARGINS_M:
        raise ValueError(f"--m-park must be one of {list(commitment.MARGINS_M)}, "
                         f"got {contract.m_park}")
    if contract.protocol and args.offer_lock != policy.OFFER_LOCK_OFF:
        raise ValueError("--mechanism replaces --offer-lock: give one of them")
    if args.set in turn_sets.CONFIRMATION_SETS and not args.open_confirmation:
        raise ValueError(f"set {args.set} is a confirmation set, opened once after the "
                         f"freeze: pass --open-confirmation to play it")
    return contract


def withdrawal_of(args: argparse.Namespace, contract) -> tuple:
    """
    Return (WithdrawalTiming or None, run.json's withdrawal entry or None).

    ValueError: a file without a mechanism that has the monitor, the monitor on
    a turn set (D, C, C_turn, C's held-out sets) without a file (the placeholder is
    never played there), and an
    unreadable file or one with an unknown, missing or bad value.
    """
    path = args.withdrawal
    if path is not None and not contract.monitor:
        raise ValueError("--withdrawal is the monitor's: give --mechanism P-M or P-AM")
    if path is None:
        if contract.monitor and args.set in TIMED_SETS:
            raise ValueError(f"--mechanism {args.mechanism} on set {args.set} needs "
                             f"--withdrawal (the placeholder timing is not played there)")
        return None, None
    path = path.expanduser()
    try:
        data = path.read_bytes()
        values = json.loads(data)
    except (OSError, json.JSONDecodeError) as error:
        raise ValueError(f"withdrawal file {path}: {error}") from error
    if not isinstance(values, dict):
        raise ValueError(f"withdrawal file {path}: a JSON object of values is needed")
    timing = contract_sim.withdrawal_from_values(values)
    entry = {"name": path.stem, "file": str(path),
             "sha256": hashlib.sha256(data).hexdigest(), "values": values}
    return timing, entry


def run_record(args: argparse.Namespace, episodes: int, withdrawal=None) -> dict:
    """Return run.json's content: the set, the decider, the label, the lock, the weights."""
    record = {"set": args.set, "decisions": args.decisions,
              "label": row_label(args.decisions, args.label), "offer_lock": args.offer_lock,
              "mechanism": args.mechanism, "m_park": args.m_park, "episodes": episodes,
              "withdrawal": withdrawal}
    if args.decisions.startswith(POLICY_PREFIX):
        weights = Path(args.decisions[len(POLICY_PREFIX):]).expanduser()
        record["weights_sha256"] = hashlib.sha256(weights.read_bytes()).hexdigest()
    return record


def main(argv: Optional[list[str]] = None) -> int:
    """Play the selected episodes and write their rows and run.json; 0 on success."""
    args = _parser().parse_args(argv)
    if any(r < 0 for r in args.repetitions or []) or args.jobs < 1:
        raise SystemExit("--repetitions must not be negative and --jobs must be positive")
    decisions_factory(args.decisions, args.offer_lock)  # a bad decider fails before any episode
    row_label(args.decisions, args.label)  # so does a bad label
    check_lock(args.decisions, args.label, args.offer_lock)  # and a lock its label hides
    try:
        contract = contract_of(args)  # and a contract that is refused
        withdrawal, withdrawal_entry = withdrawal_of(args, contract)  # and a bad timing
    except ValueError as error:
        raise SystemExit(str(error)) from error
    out = args.out.expanduser()
    results = out / RESULTS_NAME
    if results.exists() and results.stat().st_size > 0:
        raise SystemExit(f"{results} exists: write each run to a fresh --out directory")
    specs = select_specs(args.set, args.decisions, args.repetitions, args.seed, args.only,
                         args.label, contract)
    started = time.time()
    rows = run_specs(specs, args.decisions, args.jobs, offer_lock=args.offer_lock,
                     contract=contract, withdrawal=withdrawal)
    for row in rows:
        metrics_model.write_row(results, row)
    out.mkdir(parents=True, exist_ok=True)
    record = run_record(args, len(rows), withdrawal_entry)
    (out / RUN_NAME).write_text(json.dumps(record, indent=2) + "\n")
    outcomes = Counter(row["outcome"] for row in rows)
    print(f"{len(rows)} episodes in {time.time() - started:.1f} s -> {results}")
    print(", ".join(f"{name}: {n}" for name, n in sorted(outcomes.items())))
    return 0


if __name__ == "__main__":
    sys.exit(main())
