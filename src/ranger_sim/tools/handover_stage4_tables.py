#!/usr/bin/env python3
r"""
Stage 4's tables and selection on a development set (R005d; the rules of R014_PRESTATED.md).

  python3 src/ranger_sim/tools/handover_stage4_tables.py \
      --runs ~/.ros/handover_results/stage4/D --set D \
      --out ~/.ros/handover_results/stage4/D/tables.md \
      --selection ~/.ros/handover_results/stage4/D/selection.json

Reads every run directory under --runs (each holds run_handover_sim_batch.py's
episodes.csv and run.json) whose run.json names --set. A run is one decider (rule2 to
rule4, or a policy whose label is <family>_seed<k>) under one contract (mechanism,
m_park) and, for the monitor, one withdrawal timing (run.json's withdrawal name). Two
runs with the same key are refused, as is a monitor run without a named timing.

Per run: episodes, `stopped` episodes, violation episodes (any violation column above
zero, as in Stages 1b to 3), success on feasible episodes, deliveries over all episodes,
the paired primary (delivery_outside_70_sec, policy minus reference, hand-extends
feasible episodes both deliver) against rule version 2 as it is and against rule version
2 under the same contract and timing, the paired delivery outcomes against rule version 2
as it is ("only mine / only rule2" on the feasible episodes and on the hand-extends
feasible ones; "(q)" marks FINAL_PROPOSAL's qualification, "only the rule" above "only the
policy" by more than 0.05: the primary is then a difference on a cohort the decider
narrowed), withdrawals per episode, withdrawals in episodes without a turn, violation
episodes among the turning episodes. The paired outcomes are reported, never a criterion.

The family pass rule (FINAL_PROPOSAL.md, step 4), for a family under one contract and
timing: each of its five criteria holds for the mean over the five seeds and for at least
four of the five (a seed without the run or without a value fails that criterion, and a
seed whose episode count differs from its references' fails every criterion):
  stopped episodes at most rule version 2's as it is; violation episodes at most rule
  version 2's as it is; paired primary at most -2.0 s against rule version 2 as it is;
  the same against rule version 2 under the same contract and timing; success on
  feasible at least rule version 2's (as it is) minus 0.10.
Margin eligibility: a mechanism with the monitor needs m_park >= dc_G0_max + 0.02 m.

The selection (R014, under the amendment of 2026-12-05): the C1 method is P-A only. For
each family, the smallest m_park at which P-A passes; between families, the higher
success on feasible, then the more negative paired primary against rule version 2. P0 is
never the method; P0 passing is reported with Block 2's pre-stated reading. No P-A
passes: the retrain branch (a passing monitor does not count). The monitor candidate, if
a method was selected: the same family under P-AM at the smallest eligible m_park not
below the method's at which the family passes under every timing of the bracket
(nominal, slow, fast); passing under some but not all is a split and is not selectable.
Every number is in the kinematic simulator; a P-M or P-AM number selects and is never a
claim. dc_G0_max is 0.009 m (R014); the candidate under G0's own 0.0195 m is reported
beside it and selects nothing. A run is keyed on its label, or for a rule on its decider's
name; a run whose rows lack a column read here, or whose row count is not run.json's, is
refused. Reads files only.

--method FAMILY M_PARK (a confirmation set, R021): the frozen method's readings beside
the tables. Claim 1: the family pass rule under P-A at M_PARK. A1: the family's paired
primary against rule versions 2 to 4 under the same contract, each at most -2.0 s for the
mean over the five seeds and at least four of them. A3: P0 beside P-A (the family pass
rule of each, mean violation episodes against rule version 2's as it is). Robust: Stage
2's reading, Stage 1b's three rules against rule version 2 as it is (the paired primary,
success on feasible, `stopped` episodes), each for the mean and all seeds but at most one;
a test checks it against handover_stage1_tables' verdict.
"""

import argparse
from collections import Counter
import csv
import dataclasses
import importlib.util
import json
import math
from pathlib import Path
import statistics
import sys
from typing import Callable, Optional

PKG = Path(__file__).resolve().parents[1]


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


stage1 = _load("handover_stage1_tables", PKG / "tools" / "handover_stage1_tables.py")

RESULTS_NAME, RUN_NAME = "episodes.csv", "run.json"
REFERENCE = "rule2"
PRIMARY = "delivery_outside_70_sec"
DELIVERED = ("handover", "set_down")
SEED_MARK = "_seed"
SEEDS = 5  # the family pass rule's five seeds
QUORUM = 4  # and at least four of them
PRIMARY_THRESHOLD_SEC = 2.0
SUCCESS_MARGIN = 0.10
QUALIFICATION = 0.05  # paired delivery outcomes: "only the rule" minus "only the policy"
M_RESERVE_M = 0.02
DC_G0_MAX_M = 0.009  # R014: the largest clearance lost over the 36 Gazebo withdrawals
OFF, P0, P_A, P_M, P_AM = "off", "P0", "P-A", "P-M", "P-AM"
MONITOR = (P_M, P_AM)
MARGINS = (0.0, 0.03, 0.07)
BRACKET = ("nominal", "slow", "fast")  # the withdrawal timings' names (run.json)
EPS = 1e-9
STOPPED, VIOLATIONS, PRIMARY_PLAIN, PRIMARY_SAME, SUCCESS = (
    "stopped", "violations", "primary vs rule2", "primary vs rule2 same contract", "success")
CRITERIA = (STOPPED, VIOLATIONS, PRIMARY_PLAIN, PRIMARY_SAME, SUCCESS)
PLAIN_CONTRACT = (OFF, 0.0, None)
# Every column this tool reads; a run without one is refused (none is read with a default).
REQUIRED_COLUMNS = ("test_set", "episode_id", "seed", "repetition", "occupied", "outcome",
                    "success", "feasible", "hand_extends", PRIMARY, "withdrawals",
                    "facing_change_deg", *stage1.VIOLATION_COLUMNS)
DC_G0_FIRST_M = 0.0195  # G0's own value (the driver before plan item 31): reported only


@dataclasses.dataclass(frozen=True)
class Key:
    """What a run is: its decider and contract (and the monitor's timing)."""

    decider: str  # rule2 .. rule4, or a policy label <family>_seed<k>
    mechanism: str
    m_park: float
    timing: Optional[str]  # the withdrawal timing's name; None without the monitor

    @property
    def family(self) -> Optional[str]:
        """A policy's family (the text before `_seed`); None for a rule."""
        index = self.decider.find(SEED_MARK)
        return self.decider[:index] if index > 0 else None

    def contract(self) -> tuple:
        return (self.mechanism, self.m_park, self.timing)


def key_of(run: dict) -> Key:
    """
    Return a run's Key: its label, or for a rule (empty label) its decider's name.

    ValueError for a run without either, and for a monitor run without a named timing.
    """
    decider = run.get("label") or run.get("decisions") or ""
    if not decider:
        raise ValueError(f"a run without a label or a decider: {run}")
    mechanism = run.get("mechanism", OFF)
    entry = run.get("withdrawal")
    timing = entry["name"] if entry else None
    if mechanism in MONITOR and timing is None:
        raise ValueError(f"{decider}: {mechanism} without a named withdrawal timing "
                         f"(the placeholder is not read)")
    return Key(decider, mechanism, round(float(run.get("m_park", 0.0)), 6), timing)


def load_runs(roots: list[Path], set_name: str) -> dict:
    """
    Return {Key: rows} of every run under `roots` on `set_name`.

    ValueError on two runs with one key, on rows without a column this tool reads (no
    column is read with a default), and on a row count other than run.json's.
    """
    runs: dict[Key, list[dict]] = {}
    for root in roots:
        for path in sorted(root.expanduser().rglob(RUN_NAME)):
            run = json.loads(path.read_text())
            if run.get("set") != set_name:
                continue
            key = key_of(run)
            if key in runs:
                raise ValueError(f"two runs of {key} (one in {path.parent})")
            with (path.parent / RESULTS_NAME).open(newline="") as handle:
                reader = csv.DictReader(handle)
                missing = sorted(set(REQUIRED_COLUMNS) - set(reader.fieldnames or ()))
                rows = list(reader)
            if missing:
                raise ValueError(f"{path.parent}: no column {missing}")
            if "episodes" in run and len(rows) != run["episodes"]:
                raise ValueError(f"{path.parent}: {len(rows)} rows, run.json says "
                                 f"{run['episodes']}")
            runs[key] = rows
    return runs


# ---- per run ----------------------------------------------------------------------------


def _num(row: dict, column: str) -> Optional[float]:
    value = row.get(column, "")
    if value in ("", None):
        return None
    number = float(value)
    return None if math.isnan(number) else number


def _mean(values) -> Optional[float]:
    known = [v for v in values if v is not None]
    return statistics.fmean(known) if known else None


def turning(row: dict) -> bool:
    """Whether the episode's person turns (every D episode has an offset; only these turn)."""
    return (_num(row, "facing_change_deg") or 0.0) != 0.0


def stopped(rows: list[dict]) -> int:
    return sum(r["outcome"] == "stopped" for r in rows)


def violations(rows: list[dict]) -> int:
    return sum(stage1.violated(r) for r in rows)


def success(rows: list[dict]) -> Optional[float]:
    feasible = [r for r in rows if r.get("feasible") == "1"]
    return sum(r["success"] == "1" for r in feasible) / len(feasible) if feasible else None


def deliveries(rows: list[dict]) -> Optional[float]:
    return sum(r["outcome"] in DELIVERED for r in rows) / len(rows) if rows else None


def _primary_rows(rows: list[dict]) -> dict:
    return {stage1.pair_key(r): r for r in rows
            if r["hand_extends"] == "1" and r.get("feasible") == "1"
            and r["outcome"] in DELIVERED and _num(r, PRIMARY) is not None}


def paired_primary(rows: list[dict], reference: Optional[list[dict]]) -> Optional[float]:
    """The mean paired difference of the primary (rows minus reference); None if no pair."""
    if reference is None:
        return None
    mine, theirs = _primary_rows(rows), _primary_rows(reference)
    return _mean(_num(mine[k], PRIMARY) - _num(theirs[k], PRIMARY)
                 for k in mine.keys() & theirs.keys())


def paired_deliveries(rows: list[dict], reference: Optional[list[dict]],
                      hand_extends_only: bool = False) -> Optional[dict]:
    """
    The paired delivery outcomes against `reference` on the feasible episodes both played.

    {"pairs", "both", "only_mine", "only_reference", "neither", "qualified"} with the four
    outcomes as fractions of the pairs; `qualified` is FINAL_PROPOSAL's qualification:
    "only the rule" exceeds "only the policy" by more than 0.05 of the episodes, so the
    primary is a difference on a cohort the decider narrowed. None without a pair.
    """
    if reference is None:
        return None

    def keep(r: dict) -> bool:
        return r.get("feasible") == "1" and (not hand_extends_only or r["hand_extends"] == "1")
    mine = {stage1.pair_key(r): r["outcome"] in DELIVERED for r in rows if keep(r)}
    theirs = {stage1.pair_key(r): r["outcome"] in DELIVERED for r in reference if keep(r)}
    keys = mine.keys() & theirs.keys()
    if not keys:
        return None
    n = len(keys)
    count = Counter((mine[k], theirs[k]) for k in keys)
    out = {"pairs": n, "both": count[(True, True)] / n, "only_mine": count[(True, False)] / n,
           "only_reference": count[(False, True)] / n, "neither": count[(False, False)] / n}
    out["qualified"] = out["only_reference"] - out["only_mine"] > QUALIFICATION + EPS
    return out


def withdrawals(rows: list[dict], keep: Callable = lambda row: True) -> int:
    return int(sum(_num(r, "withdrawals") or 0.0 for r in rows if keep(r)))


# ---- the family pass rule ---------------------------------------------------------------


@dataclasses.dataclass
class FamilyResult:
    """The family pass rule for one family under one contract and timing."""

    family: str
    contract: tuple
    seeds: dict  # seed -> {criterion: (value, holds)}
    means: dict  # criterion -> (mean value, holds for the mean)
    quorum: dict  # criterion -> number of seeds that hold
    passes: bool
    eligible: bool
    reason: str


def eligible(mechanism: str, m_park: float, dc_g0_max: float = DC_G0_MAX_M) -> bool:
    """Margin eligibility: the monitor needs m_park >= dc_G0_max + M_RESERVE_M."""
    if mechanism not in MONITOR:
        return True
    return m_park + EPS >= dc_g0_max + M_RESERVE_M


def reference(runs: dict, contract: tuple) -> Optional[list[dict]]:
    """Rule version 2's rows under `contract` (PLAIN_CONTRACT: as it is)."""
    return runs.get(Key(REFERENCE, *contract))


def _holds(name: str, value: Optional[float], plain: list[dict]) -> bool:
    if value is None:
        return False
    if name == STOPPED:
        return value <= stopped(plain)
    if name == VIOLATIONS:
        return value <= violations(plain)
    if name == SUCCESS:
        return value >= -SUCCESS_MARGIN
    return value <= -PRIMARY_THRESHOLD_SEC


def seed_values(rows: list[dict], plain: list[dict], same: list[dict]) -> dict:
    """One seed's five criteria: {criterion: (value, holds)} (a None value fails)."""
    comparable = len(rows) == len(plain) == len(same)
    mine, theirs = success(rows), success(plain)
    values = {STOPPED: stopped(rows), VIOLATIONS: violations(rows),
              PRIMARY_PLAIN: paired_primary(rows, plain),
              PRIMARY_SAME: paired_primary(rows, same),
              SUCCESS: None if mine is None or theirs is None else mine - theirs}
    return {name: (value, comparable and _holds(name, value, plain))
            for name, value in values.items()}


def family_rule(runs: dict, family: str, contract: tuple,
                dc_g0_max: float = DC_G0_MAX_M) -> FamilyResult:
    """Apply the family pass rule to `family` under `contract` (mechanism, m_park, timing)."""
    plain, same = reference(runs, PLAIN_CONTRACT), reference(runs, contract)
    reason = ""
    if plain is None:
        reason = "no rule version 2 run as it is"
    elif same is None:
        reason = "no rule version 2 run under the same contract"
    seeds = {}
    if not reason:
        for seed in range(SEEDS):
            rows = runs.get(Key(f"{family}{SEED_MARK}{seed}", *contract))
            if rows is not None:
                seeds[seed] = seed_values(rows, plain, same)
        if len(seeds) < SEEDS:
            reason = f"{len(seeds)} of {SEEDS} seeds"
    means, quorum, passes = {}, {}, not reason
    for name in CRITERIA:
        values = [seeds[s][name][0] for s in seeds]
        complete = len(values) == SEEDS and None not in values
        mean = _mean(values) if complete else None
        holds = complete and _holds(name, mean, plain)
        count = sum(seeds[s][name][1] for s in seeds)
        means[name], quorum[name] = (mean, holds), count
        passes = passes and holds and count >= QUORUM
    return FamilyResult(family, contract, seeds, means, quorum, passes,
                        eligible(contract[0], contract[1], dc_g0_max), reason)


# ---- the selection ----------------------------------------------------------------------


def families_of(runs: dict) -> list[str]:
    return sorted({k.family for k in runs if k.family is not None})


def family_success(runs: dict, family: str, contract: tuple) -> Optional[float]:
    """The mean over the family's seeds of success on feasible episodes."""
    return _mean(success(runs[Key(f"{family}{SEED_MARK}{s}", *contract)])
                 for s in range(SEEDS) if Key(f"{family}{SEED_MARK}{s}", *contract) in runs)


def method_of_family(runs: dict, family: str) -> Optional[FamilyResult]:
    """The family's C1 candidate: P-A at the smallest m_park at which it passes, or None."""
    for margin in MARGINS:
        result = family_rule(runs, family, (P_A, margin, None))
        if result.passes and result.eligible:
            return result
    return None


def monitor_candidate(runs: dict, family: str, method_margin: float,
                      dc_g0_max: float = DC_G0_MAX_M) -> tuple:
    """(candidate or None, splits): P-AM passing under every timing, smallest eligible m."""
    splits = []
    for margin in MARGINS:
        if margin + EPS < method_margin or not eligible(P_AM, margin, dc_g0_max):
            continue
        outcomes = {t: family_rule(runs, family, (P_AM, margin, t)).passes for t in BRACKET}
        if all(outcomes.values()):
            return {"policy_family": family, "mechanism": P_AM, "m_park": margin,
                    "weights_seed": 0}, splits
        if any(outcomes.values()):
            splits.append({"m_park": margin, "passes": outcomes})
    return None, splits


def select(runs: dict) -> dict:
    """Return the selection record (method, P0's reading, monitor candidate, branch)."""
    families = families_of(runs)
    record = {"rules": "R014_PRESTATED.md", "branch": "retrain", "method": None,
              "families_passing_p_a": [],
              "p0_passes": {f: family_rule(runs, f, (P0, 0.0, None)).passes for f in families},
              "monitor_candidate": None, "monitor_splits": [],
              "monitor_candidate_under_g0_dc": None}
    candidates = []
    for family in families:
        result = method_of_family(runs, family)
        if result is not None:
            rate = family_success(runs, family, result.contract)
            primary = result.means[PRIMARY_PLAIN][0]
            candidates.append((-(rate if rate is not None else -1.0), primary, family, result))
    if not candidates:
        return record
    candidates.sort(key=lambda item: (item[0], item[1]))
    *_, family, method = candidates[0]
    margin = method.contract[1]
    record.update(branch="selected", families_passing_p_a=[c[2] for c in candidates],
                  method={"policy_family": family, "mechanism": P_A, "m_park": margin})
    record["monitor_candidate"], record["monitor_splits"] = monitor_candidate(
        runs, family, margin)
    record["monitor_candidate_under_g0_dc"], _ = monitor_candidate(  # reported only
        runs, family, margin, DC_G0_FIRST_M)
    return record


# ---- the confirmation's readings (R021: C, C_turn and C's held-out sets) ---------------


A1_RULES = ("rule2", "rule3", "rule4")
ROBUST_RULES = {"rule 1": PRIMARY_PLAIN, "rule 2": SUCCESS, "rule 3": STOPPED}


def a1_rule(runs: dict, family: str, contract: tuple) -> dict:
    """
    Block 2's A1: the family's paired primary against each rule version under `contract`.

    {rule: {"seeds", "mean", "quorum", "holds"}}: holds when the mean over the five seeds and
    at least four of them are at most -2.0 s. A seed without the run, without a pair, or
    whose episode count differs from the rule's fails; a rule without the run fails.
    """
    out = {}
    for rule in A1_RULES:
        theirs = runs.get(Key(rule, *contract))
        values = []
        for seed in range(SEEDS):
            rows = runs.get(Key(f"{family}{SEED_MARK}{seed}", *contract))
            comparable = rows is not None and theirs is not None and len(rows) == len(theirs)
            values.append(paired_primary(rows, theirs) if comparable else None)
        mean = _mean(values) if None not in values else None
        count = sum(v is not None and v <= -PRIMARY_THRESHOLD_SEC for v in values)
        out[rule] = {"seeds": values, "mean": mean, "quorum": count,
                     "holds": (mean is not None and mean <= -PRIMARY_THRESHOLD_SEC
                               and count >= QUORUM)}
    return out


def robust_rule(runs: dict, family: str, contract: tuple) -> dict:
    """
    Stage 2's "robust" on one set: Stage 1b's three rules against rule version 2 as it is.

    Rule 1 the paired primary at most -2.0 s, rule 2 success on feasible at most 0.10
    below, rule 3 `stopped` episodes not above; each for the mean over the seeds and for
    all seeds but at most one (4 of 5). They are the family pass rule's criteria of the
    same names, with rule version 2 as it is as the only reference.
    """
    plain = reference(runs, PLAIN_CONTRACT)
    seeds = {}
    if plain is not None:
        for seed in range(SEEDS):
            rows = runs.get(Key(f"{family}{SEED_MARK}{seed}", *contract))
            if rows is not None:
                seeds[seed] = seed_values(rows, plain, plain)
    rules = {}
    for number, name in ROBUST_RULES.items():
        values = [seeds[s][name][0] for s in seeds]
        complete = len(values) == SEEDS and None not in values
        mean = _mean(values) if complete else None
        count = sum(seeds[s][name][1] for s in seeds)
        rules[number] = {"criterion": name, "mean": mean, "quorum": count,
                         "holds": complete and _holds(name, mean, plain) and count >= QUORUM}
    reason = ("no rule version 2 run as it is" if plain is None
              else "" if len(seeds) == SEEDS else f"{len(seeds)} of {SEEDS} seeds")
    return {"rules": rules, "robust": not reason and all(r["holds"] for r in rules.values()),
            "reason": reason}


def confirmation(runs: dict, family: str, m_park: float) -> dict:
    """
    The readings of one confirmation set for the frozen method (`family`, P-A, `m_park`).

    claim_1: the family pass rule under P-A at `m_park`; a1: A1 under the same contract;
    a3: P0 at 0 beside P-A (the family pass rule of each, and violation episodes against
    rule version 2's as it is); robust: Stage 2's reading of P-A at `m_park`.
    """
    method = (P_A, m_park, None)
    plain = reference(runs, PLAIN_CONTRACT)

    def mean_violations(contract: tuple) -> Optional[float]:
        rows = [runs.get(Key(f"{family}{SEED_MARK}{s}", *contract)) for s in range(SEEDS)]
        return None if None in rows else _mean(violations(r) for r in rows)
    claim = family_rule(runs, family, method)
    p0 = family_rule(runs, family, (P0, 0.0, None))
    return {
        "method": {"policy_family": family, "mechanism": P_A, "m_park": m_park},
        "claim_1": {"passes": claim.passes, "reason": claim.reason,
                    "means": {c: claim.means[c][0] for c in CRITERIA},
                    "quorum": claim.quorum},
        "a1": a1_rule(runs, family, method),
        "a3": {"p0_passes": p0.passes, "p0_reason": p0.reason,
               "p0_mean_violations": mean_violations((P0, 0.0, None)),
               "p_a_mean_violations": mean_violations(method),
               "rule2_violations": None if plain is None else violations(plain)},
        "robust": robust_rule(runs, family, method),
    }


# ---- the report -------------------------------------------------------------------------


def _fmt(value, digits: int = 3) -> str:
    if value is None:
        return ""
    if isinstance(value, (int, bool)):
        return str(int(value))
    return f"{value:.{digits}g}"


def _paired_cell(rows: list[dict], plain: Optional[list[dict]], key: Key,
                 hand_extends_only: bool = False) -> str:
    """'only mine / only rule2' against rule version 2 as it is; '(q)' when qualified."""
    if key == Key(REFERENCE, *PLAIN_CONTRACT):
        return ""
    paired = paired_deliveries(rows, plain, hand_extends_only)
    if paired is None:
        return ""
    return (f"{_fmt(paired['only_mine'])} / {_fmt(paired['only_reference'])}"
            f"{' (q)' if paired['qualified'] else ''}")


def run_table(runs: dict) -> list[str]:
    """One line per run."""
    plain = reference(runs, PLAIN_CONTRACT)
    lines = ["## Runs", "",
             "| decider | mechanism | m_park | timing | n | stopped | violation ep. | "
             "success on feasible | deliveries / all | primary vs rule2 (s) | primary vs "
             "rule2 same contract (s) | only mine / only rule2, feasible | the same, "
             "hand extends | withdrawals / ep. | withdrawals, no turn | "
             "violation ep., turning |", "|---" * 16 + "|"]
    order = sorted(runs, key=lambda k: (k.family or "", k.decider, k.mechanism, k.m_park,
                                        k.timing or ""))
    for key in order:
        rows = runs[key]
        same = None if key.decider == REFERENCE else reference(runs, key.contract())
        lines.append(
            f"| {key.decider} | {key.mechanism} | {key.m_park:g} | {key.timing or ''} | "
            f"{len(rows)} | {stopped(rows)} | {violations(rows)} | {_fmt(success(rows))} | "
            f"{_fmt(deliveries(rows))} | {_fmt(paired_primary(rows, plain))} | "
            f"{_fmt(paired_primary(rows, same))} | "
            f"{_paired_cell(rows, plain, key)} | {_paired_cell(rows, plain, key, True)} | "
            f"{_fmt(withdrawals(rows) / len(rows) if rows else None)} | "
            f"{withdrawals(rows, lambda r: not turning(r))} | "
            f"{violations([r for r in rows if turning(r)])} |")
    return lines + [""]


def family_table(runs: dict) -> list[str]:
    """The family pass rule for every family under every contract and timing it ran."""
    contracts = sorted({k.contract() for k in runs if k.family is not None},
                       key=lambda c: (c[0], c[1], c[2] or ""))
    lines = ["## The family pass rule", "",
             "Each cell: the mean over the seeds, then how many seeds hold (of 5); x: the "
             "mean does not hold. A criterion holds for the family when the mean holds and "
             "at least 4 seeds do.", "",
             "| family | mechanism | m_park | timing | eligible | " + " | ".join(CRITERIA)
             + " | passes | note |", "|---" * (len(CRITERIA) + 7) + "|"]
    for family in families_of(runs):
        for contract in contracts:
            result = family_rule(runs, family, contract)
            cells = [f"{_fmt(result.means[c][0])} ({result.quorum[c]}/5)"
                     f"{'' if result.means[c][1] else ' x'}" for c in CRITERIA]
            lines.append(f"| {family} | {contract[0]} | {contract[1]:g} | {contract[2] or ''} "
                         f"| {'yes' if result.eligible else 'no'} | " + " | ".join(cells)
                         + f" | {'yes' if result.passes else 'no'} | {result.reason} |")
    return lines + [""]


def confirmation_section(reading: dict) -> list[str]:
    """The confirmation's readings of one set, as text."""
    method, claim, robust = reading["method"], reading["claim_1"], reading["robust"]
    lines = ["## Confirmation readings (R021)", "",
             f"The frozen method: {method['policy_family']} under P-A at m_park "
             f"{method['m_park']:g}.", "",
             f"- Claim 1, the family pass rule: {'passes' if claim['passes'] else 'fails'}"
             f"{' (' + claim['reason'] + ')' if claim['reason'] else ''}; "
             + "; ".join(f"{c} {_fmt(claim['means'][c])} ({claim['quorum'][c]}/5)"
                         for c in CRITERIA) + "."]
    for rule, a1 in reading["a1"].items():
        seeds = ", ".join(_fmt(v) for v in a1["seeds"])
        lines.append(f"- A1 against {rule} under the same contract: mean {_fmt(a1['mean'])} s "
                     f"[{seeds}], {a1['quorum']}/5 at most -{PRIMARY_THRESHOLD_SEC:g} s: "
                     f"{'holds' if a1['holds'] else 'does not hold'}.")
    a3 = reading["a3"]
    lines.append(f"- A3: P0 {'passes' if a3['p0_passes'] else 'fails'} the family pass rule; "
                 f"mean violation episodes P0 {_fmt(a3['p0_mean_violations'])}, P-A "
                 f"{_fmt(a3['p_a_mean_violations'])}, rule version 2 as it is "
                 f"{_fmt(a3['rule2_violations'])}.")
    lines.append("- Robust (Stage 1b's rules against rule version 2 as it is): "
                 + "; ".join(f"{n} ({r['criterion']}) mean {_fmt(r['mean'])}, "
                             f"{r['quorum']}/5, {'holds' if r['holds'] else 'does not hold'}"
                             for n, r in robust["rules"].items())
                 + f": {'robust' if robust['robust'] else 'not robust'}"
                 + (f" ({robust['reason']})" if robust["reason"] else "") + ".")
    return lines + [""]


def render(runs: dict, set_name: str,
           method: Optional[tuple] = None) -> tuple[str, dict]:
    """Return the report and the record; `method` (family, m_park) adds R021's readings."""
    record = {"set": set_name, **select(runs)}
    if method is not None:
        record["confirmation"] = confirmation(runs, *method)
    lines = [f"# Stage 4 on set {set_name}, in the kinematic simulator", "",
             f"{len(runs)} runs. Every number is in the kinematic simulator. A P-M or P-AM "
             "number selects the monitor candidate for Gazebo and is never a claim (amendment "
             "of 2026-12-05). The rules are R014_PRESTATED.md's.", "",
             f"Margin eligibility: the monitor needs m_park >= dc_G0_max + {M_RESERVE_M:g} m, "
             f"dc_G0_max = {DC_G0_MAX_M:g} m (the 36 Gazebo withdrawals of the driver after "
             f"plan item 31; G0 and G0b failed, G0b's episode 4 is the deviation D1's). "
             f"Reported only: the monitor candidate under G0's own {DC_G0_FIRST_M:g} m "
             f"(the driver before item 31), under which only 0.07 m is eligible.", ""]
    lines += run_table(runs) + family_table(runs)
    if method is not None:
        lines += confirmation_section(record["confirmation"])
    lines += ["## Selection", "", "```json", json.dumps(record, indent=2), "```", ""]
    passing_p0 = [f for f, ok in record["p0_passes"].items() if ok]
    if passing_p0:
        lines += [f"P0 passes for {', '.join(passing_p0)}. Block 2's pre-stated reading "
                  "applies: the hand-mode protocol was sufficient there, and the contract is "
                  "not shown to be needed. P0 is not the method.", ""]
    return "\n".join(lines) + "\n", record


def main(argv: Optional[list[str]] = None) -> int:
    """Write the report and the selection record; 0 on success."""
    parser = argparse.ArgumentParser(description="Stage 4's tables and selection (R014).")
    parser.add_argument("--runs", type=Path, nargs="+", required=True)
    parser.add_argument("--set", required=True)
    parser.add_argument("--out", type=Path, required=True, help="the report (markdown)")
    parser.add_argument("--selection", type=Path, required=True, help="the record (JSON)")
    parser.add_argument("--method", nargs=2, metavar=("FAMILY", "M_PARK"), default=None,
                        help="the frozen method: add R021's confirmation readings")
    args = parser.parse_args(argv)
    method = None
    if args.method is not None:
        family, margin = args.method
        try:
            method = (family, round(float(margin), 6))
        except ValueError as error:
            raise SystemExit(f"--method: m_park must be a number, got {margin}") from error
        if method[1] not in MARGINS:
            raise SystemExit(f"--method: m_park must be one of {list(MARGINS)}")
    try:
        runs = load_runs(args.runs, args.set)
    except (ValueError, OSError, json.JSONDecodeError) as error:
        raise SystemExit(str(error)) from error
    if not runs:
        raise SystemExit(f"no run of set {args.set} under {args.runs}")
    text, record = render(runs, args.set, method)
    args.out.expanduser().write_text(text)
    args.selection.expanduser().write_text(json.dumps(record, indent=2) + "\n")
    print(f"{len(runs)} runs; branch {record['branch']}; method {record['method']}; "
          f"monitor candidate {record['monitor_candidate']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
