#!/usr/bin/env python3
"""
R043 (2026-12-08): the `rechoices` column, from rows already played. Reads only.

Post hoc, no criterion, no verdict. `rechoices` is "TRANSIT entries - 1" (the recorder).
Part A's stopped runs (R028, R029) are never opened: this script reads R032 and the
kinematic folders only.

1. The same 58 keys in both simulators: `stage1_seed0` under P-AM at 0.07, [kin] reference
   rows against [gz] R032.
2. Set C and set C_turn, initial facing under 30 degrees, delivered hand-extends rows of
   `stage1` under P-A at 0 and of rule 2 as it is: how many re-choices, and the delivery
   window for each count.
"""
import collections
import csv
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import R042_descriptive as d  # noqa: E402

tr = d.load("handover_transfer_tables")
TRANSFER = Path.home() / ".ros/handover_results/stage4/transfer"
KIN = TRANSFER / "kin" / "stage1_seed0_PAM_0.07_nominal" / "episodes.csv"


def count(row):
    return int(float(row["rechoices"]))


def same_keys():
    with open(KIN, newline="") as handle:
        kin = {tr.key(r): r for r in csv.DictReader(handle)}
    gz_rows = tr.load_gazebo(TRANSFER / "R032")
    void = tr.void_keys(gz_rows)
    gz = {tr.key(r): r for r in gz_rows if tr.key(r) not in void}
    keys = sorted(kin.keys() & gz.keys())
    table = collections.Counter()
    differ = 0
    for k in keys:
        a, b = kin[k], gz[k]
        differ += (a["outcome"], count(a)) != (b["outcome"], count(b))
        table[(a["outcome"], count(a), b["outcome"], count(b))] += 1
    out = ["## 1. The same keys in both simulators (`stage1_seed0`, P-AM at 0.07)", "",
           f"[kin] keys {len(kin)}, [gz] R032 keys after its void keys {len(gz)} "
           f"(void: {sorted(void)}), compared {len(keys)}. Keys whose outcome or re-choice "
           f"count differs: {differ}.", "",
           "| [kin] outcome | [kin] re-choices | [gz] outcome | [gz] re-choices | keys |",
           "|---|---|---|---|---|"]
    out += [f"| {a} | {b} | {c} | {e} | {n} |" for (a, b, c, e), n in sorted(table.items())]
    return out


def low_facing(name):
    by = d.runs_of(name)
    out = [f"## 2. [kin] {name}, initial facing under 30 degrees, delivered hand-extends rows",
           "", "| decider | sign | re-choices | rows per seed | outcome | delivery window (s) | "
           "abs. offer bearing (deg) |", "|---|---|---|---|---|---|---|"]
    deciders = [("stage1, P-A at 0", [(f"stage1_seed{s}", "P-A") for s in d.SEEDS]),
                ("rule 2 as it is", [("rule2", "off")])]
    for label, run_keys in deciders:
        cells = collections.defaultdict(lambda: collections.defaultdict(list))
        for index, run_key in enumerate(run_keys):
            for row in d.st4._primary_rows(by[run_key]).values():
                if d.band_of(row) == 0:
                    cells[(d.sign_of(row), count(row), row["outcome"])][index].append(row)
        for (sign, n, outcome), per_run in sorted(cells.items()):
            rows = [r for rs in per_run.values() for r in rs]
            per_seed = ", ".join(str(len(per_run.get(i, []))) for i in range(len(run_keys)))
            out.append(f"| {label} | {sign} | {n} | {per_seed} | {outcome} | "
                       f"{d.fmt(d.mean(d.num(r, d.WINDOW) for r in rows))} | "
                       f"{d.fmt(d.mean(abs(d.num(r, 'offer_bearing_deg') or 0.0) for r in rows), 0)}"
                       " |")
    return out


if __name__ == "__main__":
    print("# R043: the `rechoices` column, from rows already played (2026-12-08)\n")
    print("\n".join(same_keys()))
    for set_name in ("C", "C_turn"):
        print()
        print("\n".join(low_facing(set_name)))
