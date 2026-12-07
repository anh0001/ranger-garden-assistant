#!/usr/bin/env python3
"""
Descriptive splits of rows already played (2026-12-08). Reads only; prints Markdown.

Not a reading of any pre-stated note: no criterion, no verdict. It uses the frozen tools'
own functions (paired primary, final rows, void keys, feasibility) so the pairs are theirs.
Part A's stopped runs (R028, R029) are never opened.
"""
import importlib.util
import statistics
import sys
from pathlib import Path

REPO = Path("/home/anhar/codes/ranger-garden-assistant")
TOOLS = REPO / "src/ranger_sim/tools"
RESULTS = Path.home() / ".ros/handover_results/stage4"
SEEDS = range(5)
BANDS = ((0.0, 30.0), (30.0, 60.0), (60.0, 90.01))


def load(name):
    spec = importlib.util.spec_from_file_location(name, TOOLS / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


tr = load("handover_transfer_tables")
st4, st1 = tr.st4, tr.st4.stage1
PRIMARY = st4.PRIMARY


def num(row, column):
    return float(row[column]) if row.get(column, "") not in ("", None) else None


def pairs(rows, reference):
    mine, theirs = st4._primary_rows(rows), st4._primary_rows(reference)
    return [(mine[k], theirs[k]) for k in sorted(mine.keys() & theirs.keys())]


def diff(pair):
    return num(pair[0], PRIMARY) - num(pair[1], PRIMARY)


def fmt(value, digits=2):
    return "" if value is None else f"{value:.{digits}f}"


def mean(values):
    values = [v for v in values if v is not None]
    return statistics.fmean(values) if values else None


def sign_of(row):
    change = num(row, "facing_change_deg") or 0.0
    return "no turn" if change == 0.0 else ("positive" if change > 0 else "negative")


# ---- [kin] C_turn -------------------------------------------------------------------------

def kin_section():
    runs = st4.load_runs([RESULTS / "confirmation" / "C_turn"], "C_turn")
    by = {(k.decider, k.mechanism): rows for k, rows in runs.items()}
    out = ["## [kin] C_turn (R023's rows), `stage1` under P-A at 0, by the turn's sign", ""]
    rows0 = by[("rule2", "off")]
    counts = {s: sum(sign_of(r) == s for r in rows0) for s in ("no turn", "positive", "negative")}
    out.append(f"Episodes of the set by sign of `facing_change_deg`: {counts}. Initial facing of "
               "the negative turns: "
               f"{fmt(min(num(r, 'facing_deg') for r in rows0 if sign_of(r) == 'negative'), 1)} to "
               f"{fmt(max(num(r, 'facing_deg') for r in rows0 if sign_of(r) == 'negative'), 1)} deg; "
               "of the positive turns: "
               f"{fmt(min(num(r, 'facing_deg') for r in rows0 if sign_of(r) == 'positive'), 1)} to "
               f"{fmt(max(num(r, 'facing_deg') for r in rows0 if sign_of(r) == 'positive'), 1)} deg.")
    out.append("")
    references = (("rule 2 as it is", ("rule2", "off")), ("rule 2, P-A", ("rule2", "P-A")),
                  ("rule 3, P-A", ("rule3", "P-A")), ("rule 4, P-A", ("rule4", "P-A")))
    out += ["| against | sign | pairs per seed | paired primary per seed (s) | mean (s) |",
            "|---|---|---|---|---|"]
    for name, ref_key in references:
        for sign in ("all", "no turn", "positive", "negative"):
            ns, values = [], []
            for seed in SEEDS:
                ps = pairs(by[(f"stage1_seed{seed}", "P-A")], by[ref_key])
                ps = [p for p in ps if sign == "all" or sign_of(p[0]) == sign]
                ns.append(len(ps))
                values.append(mean(diff(p) for p in ps))
            out.append(f"| {name} | {sign} | {', '.join(map(str, ns))} | "
                       f"{', '.join(fmt(v) for v in values)} | {fmt(mean(values))} |")
    out += ["", "### The same, against rule 2 as it is, within bands of the initial facing", "",
            "| initial facing (deg) | sign | pairs per seed | mean over seeds (s) | "
            "policy's own primary (s) | rule 2's own primary (s) |", "|---|---|---|---|---|---|"]
    for low, high in BANDS:
        for sign in ("no turn", "positive", "negative"):
            ns, values, mine, theirs = [], [], [], []
            for seed in SEEDS:
                ps = pairs(by[(f"stage1_seed{seed}", "P-A")], by[("rule2", "off")])
                ps = [p for p in ps if sign_of(p[0]) == sign
                      and low <= num(p[0], "facing_deg") < high]
                ns.append(len(ps))
                values.append(mean(diff(p) for p in ps))
                mine.append(mean(num(p[0], PRIMARY) for p in ps))
                theirs.append(mean(num(p[1], PRIMARY) for p in ps))
            out.append(f"| {low:.0f} to {min(high, 90):.0f} | {sign} | {', '.join(map(str, ns))} | "
                       f"{fmt(mean(values))} | {fmt(mean(mine))} | {fmt(mean(theirs))} |")
    return out


# ---- [gz] Part B --------------------------------------------------------------------------

def gz_section():
    transfer = RESULTS / "transfer"
    rows = {run: tr.load_gazebo(transfer / run) for run in ("R027", "R031", "R032")}
    void = set().union(*(tr.void_keys(r) for r in rows.values()))
    kept = {run: tr.with_feasible([r for r in rs if tr.key(r) not in void])
            for run, rs in rows.items()}
    out = ["## [gz] Part B (R027, R031, R032), the paired primary by group", "",
           f"Void keys dropped, as R030_B: {sorted(void)}.", "",
           "| comparison | group | pairs | paired primary (s) | min, max (s) |",
           "|---|---|---|---|---|"]
    for mine, ref in (("R032", "R027"), ("R032", "R031"), ("R031", "R027")):
        ps = pairs(kept[mine], kept[ref])
        for group, keep in (("all", lambda p: True),
                            ("static (ids 0 to 31)", lambda p: tr.key(p[0])[0] not in tr.TURN_IDS),
                            ("turning (ids 32 to 39)", lambda p: tr.key(p[0])[0] in tr.TURN_IDS)):
            ds = [diff(p) for p in ps if keep(p)]
            out.append(f"| {mine} - {ref} | {group} | {len(ds)} | {fmt(mean(ds), 3)} | "
                       f"{fmt(min(ds))}, {fmt(max(ds))} |")
    out += ["", "### Delivered hand-extends rows: time outside the limit against the delivery window",
            "", "| run | group | rows | re-choices | offer bearing (deg) | outside 70 (s) | "
            "delivery window (s) | share outside |", "|---|---|---|---|---|---|---|---|"]

    def group_of(row):
        episode = tr.key(row)[0]
        if episode in tr.TURN_IDS:
            return "turning"
        return f"static, facing {float(row['facing_deg']):.0f}"
    for run in ("R027", "R031", "R032"):
        delivered = list(st4._primary_rows(kept[run]).values())
        for group in sorted({group_of(r) for r in delivered}):
            rs = [r for r in delivered if group_of(r) == group]
            outside = mean(num(r, PRIMARY) for r in rs)
            window = mean(num(r, "delivery_window_sec") for r in rs)
            bearings = [num(r, "offer_bearing_deg") for r in rs]
            out.append(f"| {run} | {group} | {len(rs)} | "
                       f"{fmt(mean(num(r, 'rechoices') or 0.0 for r in rs), 2)} | "
                       f"{fmt(min(bearings), 0)} to {fmt(max(bearings), 0)} | {fmt(outside, 1)} | "
                       f"{fmt(window, 1)} | {fmt(outside / window if window else None, 2)} |")
    out += ["", "### Turning rows by the turn's time (ids 34 to 39 are id 32's person)", "",
            "| id | R027 outside / window (s) | R032 outside / window (s) | R032 offer bearing (deg) |",
            "|---|---|---|---|"]
    for episode in tr.TURN_IDS:
        cells = []
        for run in ("R027", "R032"):
            rs = [r for r in st4._primary_rows(kept[run]).values() if tr.key(r)[0] == episode]
            cells.append(f"{fmt(mean(num(r, PRIMARY) for r in rs), 1)} / "
                         f"{fmt(mean(num(r, 'delivery_window_sec') for r in rs), 1)} (n {len(rs)})")
        rs = [r for r in st4._primary_rows(kept['R032']).values() if tr.key(r)[0] == episode]
        cells.append(fmt(mean(num(r, "offer_bearing_deg") for r in rs), 1))
        out.append(f"| {episode} | " + " | ".join(cells) + " |")
    return out


if __name__ == "__main__":
    print("# Descriptive splits of rows already played (2026-12-08)\n")
    print("\n".join(gz_section()))
    print()
    print("\n".join(kin_section()))
