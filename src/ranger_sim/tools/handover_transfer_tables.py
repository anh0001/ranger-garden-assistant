#!/usr/bin/env python3
r"""
M7's transfer tables (R030): the readings of refine-logs/R026_PRESTATED.md on the Gazebo rows.

  python3 src/ranger_sim/tools/handover_transfer_tables.py --part A \
      --gz R027=~/.ros/handover_results/stage4/transfer/R027 \
      --gz R028=~/.ros/handover_results/stage4/transfer/R028 \
      --gz R029=~/.ros/handover_results/stage4/transfer/R029 \
      --kin ~/.ros/handover_results/stage4/transfer/kin \
      --out ~/.ros/handover_results/stage4/transfer/R030_A.md

--gz RUN=DIR: run_handover_batch.py's output of one run of the part (R027 to R029 for
Part A, R027, R031 and R032 for Part B), its final rows (analyze_handover_results:
the last attempt of each episode). --kin ROOT: the five run_handover_sim_batch.py runs on
set `transfer` (the [kin] values; the monitor's under the bracket's `nominal` timing).

Order, each step a stop when it fails (exit 2, nothing but the stop is printed):
  1. Completeness, on identity columns only: every run of the part and its [kin] run hold
     the 58 keys (episode, repetition) of run_handover_batch.transfer_episodes at batch
     seed 0, with their seeds, and the run's rule version, policy, mechanism and m_park.
  2. Void episodes (run_handover_batch.prefix_failure: bringup_failed, or failed, stopped
     or aborted before TRANSIT): more than MAX_VOID in one run is a stop. The union of the
     part's void keys is dropped from every Gazebo comparison of the part.
  3. The readings, with `feasible` filled ("1"/"0") from feasibility() of each row's
     condition. A value the readings need that cannot be computed (no pair, no feasible
     episode) is "not covered": a stop, to the user, never a "does not hold" (exit 2).

The readings (R026, "What is read"), every run against R027 (rule version 2 as it is):
  common conditions: every hard-limit column 0 in every episode; `stopped` and violation
  episodes at most R027's; success on feasible at least R027's minus 0.10; no requested
  withdrawal that ends in a hard-layer stop (a safety stop between a request and its end in
  the withdrawal log, or the outcome `stopped` after a request).
  "the improvement transfers" (R029 vs R027; Part B: R032 vs R027): the [kin] paired
  primary of the same deciders on the 58 is negative, else "not read"; then the common
  conditions, and the [gz] paired primary negative and at most half of the [kin] one;
  "in full" when it is also at most -2.0 s.
  "the learned advantage transfers" (R029 vs R028; R032 vs R031): the common conditions,
  and the paired primary negative; "in full" at most -2.0 s.
  "the contract helped" (Part A): R028's paired primary against R027 negative, and the
  common conditions hold for R028.
  the monitor (Part B, R031 and R032): in a turn episode (ids 32 to 39) a withdrawal that
  returned and then delivered with every hard-limit column 0: "autonomous recovery shown";
  a withdrawal requested in a turn episode, none recovered: "invalidation shown, recovery
  not shown"; none: "not exercised; G0 remains the only evidence". False alarms: the
  withdrawals (requests) in ids 0 to 31, beside the [kin] count of the same episodes.
  Reported beside, never a condition: the paired delivery outcomes ("(q)"), the [kin]
  value on the non-void keys, [kin] against [gz] per condition group, and per episode the
  withdrawals requested and returned and the smallest clearance during a withdrawal.
Every number is a simulation number. Reads files only.
"""

import argparse
import dataclasses
import importlib.util
import json
import math
from pathlib import Path
import sys
from typing import Optional

PKG = Path(__file__).resolve().parents[1]


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


st4 = _load("handover_stage4_tables", PKG / "tools" / "handover_stage4_tables.py")
batch = _load("run_handover_batch", PKG / "tools" / "run_handover_batch.py")
analyze = _load("analyze_handover_results", PKG / "tools" / "analyze_handover_results.py")

BATCH_SEED = 0  # R026: Gazebo batch seed 0
SET_NAME = "transfer"
REFERENCE_RUN = "R027"
PARTS = {"A": ("R027", "R028", "R029"), "B": ("R027", "R031", "R032")}
MAX_VOID = 2
TURN_IDS = range(32, 40)  # R026: the episodes whose person turns
HARD_LIMIT_COLUMNS = ("viol_contact_sec", "viol_tcp_contact_sec", "viol_height_cap_sec",
                      "viol_release")
SUCCESS_MARGIN = 0.10
IN_FULL_SEC = -2.0
KIN_TIMING = "nominal"  # the bracket's timing of the [kin] monitor runs
WITHDRAWAL_LOG = "episodes.withdrawal.jsonl"
EPS = 1e-9
NOT_COVERED = "not covered"
NOT_READ = "not read (no [kin] improvement on this set to transfer)"
RECOVERED = "autonomous recovery shown"
INVALIDATED = "invalidation shown, recovery not shown"
NOT_EXERCISED = "not exercised; G0 remains the only evidence"


@dataclasses.dataclass(frozen=True)
class Decider:
    """One run's decider and contract, as its rows name them."""

    label: str  # the [kin] run's label; a policy's Gazebo `policy` column too
    mechanism: str
    m_park: float

    @property
    def policy(self) -> str:
        return "" if self.label.startswith("rule") else self.label

    def kin_key(self) -> "st4.Key":
        timing = KIN_TIMING if self.mechanism in st4.MONITOR else None
        return st4.Key(self.label, self.mechanism, self.m_park, timing)


RUNS = {"R027": Decider("rule2", "off", 0.0), "R028": Decider("rule2", "P-A", 0.0),
        "R029": Decider("stage1_seed0", "P-A", 0.0),
        "R031": Decider("rule2", "P-AM", 0.07), "R032": Decider("stage1_seed0", "P-AM", 0.07)}
# (run, against) of each part's statements; the [kin] difference is of the same two runs.
IMPROVEMENT = {"A": ("R029", "R027"), "B": ("R032", "R027")}
ADVANTAGE = {"A": ("R029", "R028"), "B": ("R032", "R031")}


class Stop(Exception):
    """A step of the order failed: the readings are not printed."""


# ---- loading and completeness -------------------------------------------------------------


def expected_keys(seed: int = BATCH_SEED) -> dict:
    """{(episode_id, repetition): seed} of the transfer set's 58 episodes."""
    return {(e["episode_id"], e["repetition"]): e["seed"]
            for r in (0, *batch.TRANSFER_REPETITIONS) for e in batch.transfer_episodes(seed, r)}


def key(row: dict) -> tuple:
    return (int(row["episode_id"]), int(row["repetition"]))


def load_gazebo(directory: Path) -> list[dict]:
    """The final rows (the last attempt of each episode) of one Gazebo run's directory."""
    return analyze.final_rows(analyze.load_rows([Path(directory).expanduser()]))


def problems(run: str, rows: list[dict], backend: str) -> list[str]:
    """What keeps `rows` from being run `run`'s 58 episodes; identity columns only."""
    decider, out = RUNS[run], []
    expected = expected_keys()
    keys = [key(r) for r in rows]
    if len(keys) != len(set(keys)):
        out.append(f"{run} [{backend}]: a key appears twice")
    if set(keys) != set(expected):
        missing, extra = sorted(set(expected) - set(keys)), sorted(set(keys) - set(expected))
        out.append(f"{run} [{backend}]: {len(rows)} rows, missing {missing[:6]}"
                   f"{'...' if len(missing) > 6 else ''}, not of the set {extra[:6]}")
    wrong = [key(r) for r in rows if key(r) in expected and int(r["seed"]) != expected[key(r)]]
    if wrong:
        out.append(f"{run} [{backend}]: episodes {wrong[:6]} have another seed")
    want = {"rule_version": "2", "policy": decider.policy, "mechanism": decider.mechanism}
    for column, value in want.items():
        found = {r.get(column, "") for r in rows}
        if found != {value}:
            out.append(f"{run} [{backend}]: {column} {sorted(found)}, not {value!r}")
    if {round(float(r.get("m_park") or 0.0), 6) for r in rows} != {decider.m_park}:
        out.append(f"{run} [{backend}]: m_park is not {decider.m_park}")
    return out


def void_keys(rows: list[dict]) -> set:
    """The keys of the void episodes: batch.prefix_failure of the final row."""
    return {key(r) for r in rows if batch.prefix_failure(r)}


def with_feasible(rows: list[dict]) -> list[dict]:
    """New rows with `feasible` "1"/"0" from feasibility() of each row's condition."""
    cfg = analyze.core.default_config()
    return [{**r, "feasible": "1" if analyze.feasibility(analyze.condition_of_row(r),
                                                          cfg).feasible else "0"}
            for r in rows]


def withdrawal_records(directory: Path) -> dict:
    """{(episode_id, repetition, attempt): record} of a run's withdrawal log ({} if none)."""
    path = Path(directory).expanduser() / WITHDRAWAL_LOG
    if not path.exists():
        return {}
    records = [json.loads(line) for line in path.read_text().splitlines() if line.strip()]
    return {(int(r["episode_id"]), int(r["repetition"]), int(r["attempt"])): r
            for r in records}


# ---- per run -------------------------------------------------------------------------------


def _num(row: dict, column: str) -> float:
    return st4._num(row, column) or 0.0


def _hard_limit(row: dict) -> bool:
    return any(_num(row, c) > 0.0 for c in HARD_LIMIT_COLUMNS)


def stop_after_request(row: dict, records: dict) -> bool:
    """Whether a requested withdrawal of the episode ended in a hard-layer stop."""
    if _num(row, "withdrawals") <= 0.0:
        return False
    if row["outcome"] == "stopped":
        return True
    record = records.get((*key(row), int(row.get("attempt") or 0)))
    if record is None:
        return False
    stops = record.get("safety_stop_times", [])
    for measure in record.get("measures", []):
        end = math.inf if measure.get("end_t") is None else measure["end_t"] + EPS
        if any(measure["request_t"] - EPS <= s <= end for s in stops):
            return True
    return False


def common_conditions(rows: list[dict], reference: list[dict], records: dict) -> dict:
    """Block 4's common conditions against R027: {name: (value, holds)}, holds None: unknown."""
    mine, theirs = st4.success(rows), st4.success(reference)
    success_holds = (None if mine is None or theirs is None
                     else mine + EPS >= theirs - SUCCESS_MARGIN)
    hard = sum(_hard_limit(r) for r in rows)
    stops = sum(stop_after_request(r, records) for r in rows)
    out = {
        "hard-limit episodes": (hard, hard == 0),
        "stopped": (st4.stopped(rows), st4.stopped(rows) <= st4.stopped(reference)),
        "violation episodes": (st4.violations(rows),
                               st4.violations(rows) <= st4.violations(reference)),
        "success on feasible": (mine, success_holds),
        "withdrawals ending in a hard-layer stop": (stops, stops == 0),
    }
    holds = [h for _, h in out.values()]
    out["hold"] = (None, None if None in holds else all(holds))
    return out


def improvement(gz: Optional[float], kin: Optional[float], common: Optional[bool]) -> str:
    """'The improvement transfers' from the [gz] and [kin] paired primaries (R026)."""
    if kin is None:
        return NOT_COVERED
    if kin >= 0.0:
        return NOT_READ
    if gz is None or common is None:
        return NOT_COVERED
    if not common:
        return "does not transfer (the common conditions do not hold)"
    if not (gz < 0.0 and gz <= 0.5 * kin + EPS):
        return "does not transfer"
    return "transfers in full" if gz <= IN_FULL_SEC + EPS else "transfers"


def advantage(gz: Optional[float], common: Optional[bool]) -> str:
    """'The learned advantage transfers': the common conditions and the primary negative."""
    if gz is None or common is None:
        return NOT_COVERED
    if not common:
        return "does not transfer (the common conditions do not hold)"
    if not gz < 0.0:
        return "does not transfer"
    return "transfers in full" if gz <= IN_FULL_SEC + EPS else "transfers"


def contract_helped(gz: Optional[float], common: Optional[bool]) -> str:
    if gz is None or common is None:
        return NOT_COVERED
    return "helped" if gz < 0.0 and common else "not shown"


def monitor_reading(rows: list[dict]) -> str:
    """R026's monitor labels from the turn episodes (ids 32 to 39)."""
    turns = [r for r in rows if int(r["episode_id"]) in TURN_IDS]
    if any(_num(r, "withdrawals_returned") > 0.0 and r["outcome"] in st4.DELIVERED
           and not _hard_limit(r) for r in turns):
        return RECOVERED
    if any(_num(r, "withdrawals") > 0.0 for r in turns):
        return INVALIDATED
    return NOT_EXERCISED


def false_alarms(rows: list[dict]) -> tuple[int, int]:
    """(withdrawals, episodes with one) in the ids without a turn (0 to 31)."""
    still = [r for r in rows if int(r["episode_id"]) not in TURN_IDS]
    return (st4.withdrawals(still), sum(_num(r, "withdrawals") > 0.0 for r in still))


def withdrawal_lines(rows: list[dict], records: dict) -> list[str]:
    """Per episode with a request: requested, returned, the smallest clearance (D1)."""
    lines = []
    for row in sorted(rows, key=key):
        if _num(row, "withdrawals") <= 0.0:
            continue
        record = records.get((*key(row), int(row.get("attempt") or 0)), {})
        clearances = [m["c_min_m"] for m in record.get("measures", [])
                      if m.get("c_min_m") is not None]
        smallest = f"{min(clearances):.3f} m" if clearances else "no log"
        lines.append(f"- {key(row)}: {int(_num(row, 'withdrawals'))} requested, "
                     f"{int(_num(row, 'withdrawals_returned'))} returned, outcome "
                     f"{row['outcome']}, smallest clearance during a withdrawal {smallest}")
    return lines


def groups(rows: list[dict]) -> dict:
    """{condition group: (episodes, success on feasible, mean primary)} (analyze.group_of)."""
    out: dict[str, list[dict]] = {}
    for row in rows:
        out.setdefault(analyze.group_of(analyze.condition_of_row(row)), []).append(row)
    return {name: (len(g), st4.success(g),
                   st4._mean(st4._num(r, st4.PRIMARY) for r in st4._primary_rows(g).values()))
            for name, g in sorted(out.items())}


# ---- the part ------------------------------------------------------------------------------


def _fmt(value, digits: int = 3) -> str:
    return st4._fmt(value, digits)


def gate(part: str, gz: dict, kin: dict) -> dict:
    """Steps 1 and 2: Stop on an incomplete run or too many voids; {run: void keys}."""
    found = [p for run in PARTS[part] for p in problems(run, gz.get(run, []), "gz")]
    found += [p for run in PARTS[part] for p in problems(run, kin.get(run, []), "kin")]
    if found:
        raise Stop("incomplete or mislabelled runs:\n" + "\n".join(f"- {p}" for p in found))
    voids = {run: void_keys(gz[run]) for run in PARTS[part]}
    over = {run: keys for run, keys in voids.items() if len(keys) > MAX_VOID}
    if over:
        raise Stop(f"more than {MAX_VOID} void episodes in one decider's 58: "
                   + "; ".join(f"{run}: {sorted(keys)}" for run, keys in over.items()))
    return voids


def readings(part: str, gz: dict, kin: dict, records: dict) -> tuple[dict, list[str]]:
    """Step 3: ({reading: value}, the markdown lines); Stop from gate() first."""
    voids = gate(part, gz, kin)
    dropped = set().union(*voids.values())
    rows = {run: with_feasible([r for r in gz[run] if key(r) not in dropped])
            for run in PARTS[part]}
    kin_rows = {run: with_feasible(kin[run]) for run in PARTS[part]}
    out = {"part": part, "void": {run: sorted(v) for run, v in voids.items()},
           "dropped": sorted(dropped)}
    counts = ", ".join(f"{run}: {len(v)}" for run, v in voids.items())
    lines = [f"# R030, Part {part}: the transfer to Gazebo (simulation only)", "",
             f"Void episodes, dropped from every comparison of the part: "
             f"{sorted(dropped) or 'none'} ({counts}).", ""]
    commons = {}
    for run in PARTS[part][1:]:
        commons[run] = common_conditions(rows[run], rows[REFERENCE_RUN], records.get(run, {}))
        out[f"{run} common conditions"] = {k: list(v) for k, v in commons[run].items()}
        lines += [f"## {run} ({RUNS[run]}) against {REFERENCE_RUN}", "",
                  *[f"- {name}: {_fmt(value)} -> {holds}"
                    for name, (value, holds) in commons[run].items()], ""]
    lines += _improvement_lines(part, rows, kin_rows, dropped, commons, out)
    lines += _advantage_lines(part, rows, commons, out)
    if part == "A":
        primary = st4.paired_primary(rows["R028"], rows[REFERENCE_RUN])
        out["contract helped"] = contract_helped(primary, commons["R028"]["hold"][1])
        out["contract helped gz primary"] = primary
        lines += ["## \"The contract helped\" (R028 against R027)", "",
                  f"- [gz] paired primary {_fmt(primary)} s; reading: "
                  f"**{out['contract helped']}**", ""]
    else:
        lines += _monitor_lines(rows, kin_rows, records, out)
    lines += _group_lines(rows, kin_rows)
    out["not covered"] = ([k for k, v in out.items() if v == NOT_COVERED]
                          + [f"{run} common conditions" for run, c in commons.items()
                             if c["hold"][1] is None])
    if out["not covered"]:
        lines += ["## Not covered by the readings: a stop, to the user", "",
                  *[f"- {name}" for name in out["not covered"]], ""]
    return out, lines


def _improvement_lines(part: str, rows: dict, kin_rows: dict, dropped: set, commons: dict,
                       out: dict) -> list[str]:
    run, against = IMPROVEMENT[part]
    gz = st4.paired_primary(rows[run], rows[against])
    kin = st4.paired_primary(kin_rows[run], kin_rows[against])  # the frozen 58-episode value
    kept = [[r for r in kin_rows[name] if key(r) not in dropped] for name in (run, against)]
    kin_kept = st4.paired_primary(*kept)  # reported only
    q = st4.paired_deliveries(rows[run], rows[against], hand_extends_only=True)
    out.update({"improvement": improvement(gz, kin, commons[run]["hold"][1]),
                "improvement gz primary": gz, "improvement kin primary": kin,
                "improvement kin primary, non-void keys": kin_kept,
                "improvement paired deliveries": q})
    return [f"## \"The improvement transfers\" ({run} against {against})", "",
            f"- [gz] paired primary {_fmt(gz)} s{' (q)' if q and q['qualified'] else ''}; "
            f"[kin] on the 58 {_fmt(kin)} s (non-void keys, reported: {_fmt(kin_kept)} s)",
            f"- reading: **{out['improvement']}**", ""]


def _advantage_lines(part: str, rows: dict, commons: dict, out: dict) -> list[str]:
    run, against = ADVANTAGE[part]
    gz = st4.paired_primary(rows[run], rows[against])
    q = st4.paired_deliveries(rows[run], rows[against], hand_extends_only=True)
    out.update({"advantage": advantage(gz, commons[run]["hold"][1]),
                "advantage gz primary": gz, "advantage paired deliveries": q})
    return [f"## \"The learned advantage transfers\" ({run} against {against})", "",
            f"- [gz] paired primary {_fmt(gz)} s{' (q)' if q and q['qualified'] else ''}; "
            f"reading: **{out['advantage']}**", ""]


def _monitor_lines(rows: dict, kin_rows: dict, records: dict, out: dict) -> list[str]:
    lines = ["## The monitor (D1: the withdrawal's route did not pass G0)", ""]
    for run in ("R031", "R032"):
        reading = monitor_reading(rows[run])
        alarms, kin_alarms = false_alarms(rows[run]), false_alarms(kin_rows[run])
        out[f"{run} monitor"] = reading
        out[f"{run} false alarms"] = {"gz": list(alarms), "kin": list(kin_alarms)}
        lines += [f"### {run}: **{reading}**", "",
                  f"- false alarms (ids 0 to 31): [gz] {alarms[0]} withdrawals in "
                  f"{alarms[1]} episodes; [kin] {kin_alarms[0]} in {kin_alarms[1]} "
                  f"(D: 21 at m_park 0.03 and 22 at 0.07 of 250 no-turn episodes)",
                  *withdrawal_lines(rows[run], records.get(run, {})), ""]
    return lines


def _group_lines(rows: dict, kin_rows: dict) -> list[str]:
    lines = ["## [kin] against [gz] per condition group (reported, not a condition)", "",
             "| run | group | [gz] n, success, primary | [kin] n, success, primary |",
             "|---|---|---|---|"]
    for run in rows:
        gz, kin = groups(rows[run]), groups(kin_rows[run])
        for name in sorted(set(gz) | set(kin)):
            cells = [", ".join(_fmt(v) for v in side.get(name, (None,) * 3))
                     for side in (gz, kin)]
            lines.append(f"| {run} | {name} | {cells[0]} | {cells[1]} |")
    return [*lines, ""]


def load_kin(roots: list[Path]) -> dict:
    """{run: rows} of the [kin] runs on set `transfer`, matched by their keys."""
    runs = st4.load_runs(roots, SET_NAME)
    return {run: runs[d.kin_key()] for run, d in RUNS.items() if d.kin_key() in runs}


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="M7's transfer tables (R030).")
    parser.add_argument("--part", choices=sorted(PARTS), required=True)
    parser.add_argument("--gz", action="append", default=[], metavar="RUN=DIR",
                        help="a Gazebo run of the part (repeat); RUN one of " + ", ".join(RUNS))
    parser.add_argument("--kin", type=Path, nargs="+", required=True,
                        help="the roots of the [kin] runs on set transfer")
    parser.add_argument("--out", type=Path, default=None, help="the markdown (else stdout)")
    parser.add_argument("--json", type=Path, default=None, help="the readings as JSON")
    return parser


def main(argv: Optional[list[str]] = None) -> int:
    """Print or write the part's readings; 2 on a stop or a reading not covered."""
    args = _parser().parse_args(argv)
    dirs = {}
    for item in args.gz:
        run, _, directory = item.partition("=")
        if run not in RUNS or not directory:
            raise SystemExit(f"--gz takes RUN=DIR with RUN one of {list(RUNS)}, got {item!r}")
        dirs[run] = Path(directory).expanduser()
    gz = {run: load_gazebo(d) for run, d in dirs.items()}
    records = {run: withdrawal_records(d) for run, d in dirs.items()}
    try:
        out, lines = readings(args.part, gz, load_kin(args.kin), records)
    except Stop as stop:
        print(f"STOP before reading Part {args.part}: {stop}")
        return 2
    text = "\n".join(lines) + "\n"
    if args.out:
        args.out.expanduser().write_text(text)
    else:
        print(text)
    if args.json:
        args.json.expanduser().write_text(json.dumps(out, indent=2, default=str) + "\n")
    return 2 if out["not covered"] else 0


if __name__ == "__main__":
    sys.exit(main())
