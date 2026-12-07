#!/usr/bin/env python3
"""
R042 (2026-12-08): post hoc descriptive quantities from [kin] rows already played.

Reads only; prints Markdown. No criterion, no verdict, nothing played. It uses the frozen
tools' own loaders and pairing (final delivered hand-extends rows). Part A's stopped runs
are never opened: this script reads the kinematic confirmation folders only.

Two parts:
1. where each C_turn person would end if the turn's sign were reversed (a count);
2. for C and C_turn, `stage1` under P-A at 0 against rules 2 to 4: the paired difference in
   time outside the limit, in the delivery window and in the share outside, with each
   decider's own values, the offer bearing column and the re-choices.
"""
import collections
import importlib.util
import statistics
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
TOOLS = REPO / "src/ranger_sim/tools"
RESULTS = Path.home() / ".ros/handover_results/stage4/confirmation"
SEEDS = range(5)
BANDS = ((0.0, 30.0), (30.0, 60.0), (60.0, 90.01))
SIGNS = ("no turn", "positive", "negative")
WINDOW = "delivery_window_sec"
REFERENCES = (("rule 2 as it is", ("rule2", "off")), ("rule 3, P-A", ("rule3", "P-A")),
              ("rule 4, P-A", ("rule4", "P-A")))


def load(name):
    spec = importlib.util.spec_from_file_location(name, TOOLS / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


st4 = load("handover_stage4_tables")
PRIMARY = st4.PRIMARY


def num(row, column):
    return float(row[column]) if row.get(column, "") not in ("", None) else None


def mean(values):
    values = [v for v in values if v is not None]
    return statistics.fmean(values) if values else None


def fmt(value, digits=1):
    return "" if value is None else f"{value:.{digits}f}"


def sign_of(row):
    change = num(row, "facing_change_deg") or 0.0
    return "no turn" if change == 0.0 else ("positive" if change > 0 else "negative")


def band_of(row):
    facing = num(row, "facing_deg")
    return next(i for i, (low, high) in enumerate(BANDS) if low <= facing < high)


def band_name(index):
    low, high = BANDS[index]
    return f"{low:.0f} to {min(high, 90):.0f}"


def share(row):
    window = num(row, WINDOW)
    return num(row, PRIMARY) / window if window else None


def pairs(rows, reference):
    mine, theirs = st4._primary_rows(rows), st4._primary_rows(reference)
    return [(mine[k], theirs[k]) for k in sorted(mine.keys() & theirs.keys())]


def runs_of(name):
    runs = st4.load_runs([RESULTS / name], name)
    return {(k.decider, k.mechanism): rows for k, rows in runs.items()}


def flip_count():
    rows = runs_of("C_turn")[("rule2", "off")]
    counts = collections.Counter()
    for row in rows:
        change = num(row, "facing_change_deg") or 0.0
        if change == 0.0:
            continue
        final = num(row, "facing_deg") - change
        counts[(band_of(row), sign_of(row), 0.0 <= final <= 90.0)] += 1
    out = ["## 1. C_turn's persons with the turn's sign reversed: where they would end", "",
           "Counted from `facing_deg` and `facing_change_deg` of the 1000 played specs "
           "(reversed final facing = initial facing minus the played change). Nothing played.", "",
           "| initial facing (deg) | played sign | persons | reversed turn ends inside 0 to 90 | "
           "ends outside |", "|---|---|---|---|---|"]
    for index in range(len(BANDS)):
        for sign in ("positive", "negative"):
            inside, outside = counts[(index, sign, True)], counts[(index, sign, False)]
            if inside + outside:
                out.append(f"| {band_name(index)} | {sign} | {inside + outside} | {inside} | "
                           f"{outside} |")
    return out


def cell(by, ref_key, keep):
    """Mean over the five seeds of each quantity, on the pairs both deciders delivered."""
    q = collections.defaultdict(list)
    for seed in SEEDS:
        ps = [p for p in pairs(by[(f"stage1_seed{seed}", "P-A")], by[ref_key]) if keep(p[0])]
        q["n"].append(len(ps))
        for name, f in (("out", lambda r: num(r, PRIMARY)), ("win", lambda r: num(r, WINDOW)),
                        ("share", share),
                        ("bearing", lambda r: abs(num(r, "offer_bearing_deg") or 0.0)),
                        ("rechoices", lambda r: num(r, "rechoices") or 0.0)):
            q[f"p_{name}"].append(mean(f(p[0]) for p in ps))
            q[f"r_{name}"].append(mean(f(p[1]) for p in ps))
    return q


def set_section(name):
    by = runs_of(name)
    out = [f"## 2. [kin] {name}: `stage1` under P-A at 0 against each reference", "",
           "Mean of the five seeds, on the pairs both deciders delivered. \"policy / ref\" gives "
           "each decider's own mean. The share is time outside the limit divided by the delivery "
           "window, per row. The bearing is the mean absolute value of the `offer_bearing_deg` "
           "column as recorded.", ""]
    for ref_name, ref_key in REFERENCES:
        out += [f"### against {ref_name}", "",
                "| initial facing (deg) | sign | pairs per seed | outside the limit, policy / ref "
                "(s) | difference (s) | delivery window, policy / ref (s) | difference (s) | "
                "share outside, policy / ref | abs. offer bearing, policy / ref (deg) | "
                "re-choices, policy / ref |", "|---|---|---|---|---|---|---|---|---|---|"]
        groups = [("all", "all", lambda r: True)]
        groups += [(band_name(i), s, lambda r, i=i, s=s: band_of(r) == i and sign_of(r) == s)
                   for i in range(len(BANDS)) for s in SIGNS]
        for band, sign, keep in groups:
            q = cell(by, ref_key, keep)
            if not any(q["n"]):
                continue
            m = {k: mean(v) for k, v in q.items() if k != "n"}
            out.append(
                f"| {band} | {sign} | {', '.join(map(str, q['n']))} | "
                f"{fmt(m['p_out'])} / {fmt(m['r_out'])} | {fmt(m['p_out'] - m['r_out'])} | "
                f"{fmt(m['p_win'])} / {fmt(m['r_win'])} | {fmt(m['p_win'] - m['r_win'])} | "
                f"{fmt(m['p_share'], 2)} / {fmt(m['r_share'], 2)} | "
                f"{fmt(m['p_bearing'], 0)} / {fmt(m['r_bearing'], 0)} | "
                f"{fmt(m['p_rechoices'], 2)} / {fmt(m['r_rechoices'], 2)} |")
        out.append("")
    return out


if __name__ == "__main__":
    print("# R042: post hoc descriptive quantities from [kin] rows already played "
          "(2026-12-08)\n")
    print("\n".join(flip_count()))
    for set_name in ("C", "C_turn"):
        print()
        print("\n".join(set_section(set_name)))
