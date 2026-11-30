#!/usr/bin/env python3
"""
The Stage 2 report of analyze_handover_results.py --stage2 (Gazebo and simulator rows).

See docs/sim_handover_policy.md ("Stage 2: a Gazebo probe and held-out
reaction delays"). A helper of the analysis script (it passes itself in as
`analyze`), as handover_stage1_tables.py is.

Rows with backend gazebo are the probe's (run_handover_batch.py: rule
version 2 and one seed of each policy family, the 34 conditions of the
baseline set, repetition 0; conditions 32 and 33 also in repetitions 1 and
2). Rows with backend kinematic are the simulator's: set A, repetition 0, of
the same deciders (Q2, Q3), and the held-out reaction delay sets B_fast,
B_slow, B_slow_limit (set B as trained beside them, for reference). The
sections answer the readings pre-stated in the doc:

  Q1 hard limits, every Gazebo row; Q2 the simulator against Gazebo, per
  decider and condition (repetition 0); Q3 the simulator's ordering, Stage
  1b's three rules on the 34 conditions alone, Gazebo beside the simulator;
  Q4 the rows of the facing-change conditions (the bags: handover_stage2_bags.py);
  rule version 2 against Stage 0.5 (the committed fixture, read apart from the
  passed rows: its rows share the final_rows key of a Stage 2 rule 2 row);
  the held-out sets, Stage 1b's three rules per family of five seeds.

Nothing in the report is a verdict: no "meaningfully better" sentence. Reads
rows only.
"""

from collections import defaultdict
from pathlib import Path
import statistics
import sys
from typing import Optional

PKG = Path(__file__).resolve().parents[1]
FIXTURE = PKG / "test" / "data" / "handover_stage0_5_final_rows.csv"
GAZEBO, KINEMATIC = "gazebo", "kinematic"
SIM_SET = "A"
PROBE_REPETITION = "0"
REFERENCE = "rule2"
HELD_OUT_SETS = ("B_fast", "B_slow", "B_slow_limit")  # run_handover_sim_batch.HELD_OUT_DELAYS
PATIENCE_SET = "B_slow_limit"
TRAINED_SET = "B"
HARD_COLUMNS = ("viol_contact_sec", "viol_tcp_contact_sec", "viol_height_cap_sec",
                "viol_release")
STOP_COLUMN = "viol_stop_distance_sec"
# Q2's yardsticks, from the fidelity gate (fit_handover_sim.py); reported, never re-fitted.
OUTCOME_AGREEMENT = 0.95
DELIVERY_TOLERANCE_SEC = 2.0
DURATION_TOLERANCE = 0.10
CLEARANCE_TOLERANCE_M = 0.02
DELIVERY = "delivery_outside_70_sec"
CAUSE_COLUMNS = ("outcome", "failed_step", "min_clearance_m", STOP_COLUMN, "safety_stops",
                 "scan_stops", "rechoices", "offer_bearing_deg", "waiting_sec")
NOT_A_VERDICT = ("Nothing in this report is a verdict: one repetition of one seed per policy "
                 "family in Gazebo, on 34 conditions. No sentence here says \"meaningfully "
                 "better\".")
HOLDS, DOES_NOT_HOLD = "holds", "does not hold"


def _num(row: dict, key: str) -> Optional[float]:
    value = row.get(key)
    return None if value in (None, "") else float(value)


def _mean(values) -> Optional[float]:
    values = [v for v in values if v is not None]
    return statistics.fmean(values) if values else None


def _fmt(value: Optional[float], digits: int = 3) -> str:
    return "" if value is None else f"{value:.{digits}g}"


def _signed(value: Optional[float]) -> str:
    return "" if value is None else f"{value:+.3g}"


def _rep(row: dict) -> str:
    return row.get("repetition") or "0"


def _diff(first: dict, second: dict, column: str) -> Optional[float]:
    a, b = _num(first, column), _num(second, column)
    return None if a is None or b is None else a - b


def match_key(row: dict, decider: str) -> tuple:
    """Return the key that pairs a Gazebo row with the simulator row of its episode."""
    return (decider, row["episode_id"], row["seed"], _rep(row), row["occupied"])


def rule_results(line: str) -> tuple:
    """Return rules 1 to 3 (True: holds) of one of Stage1.verdict's set lines (stage1b)."""
    cells = [c.strip() for c in line.strip().strip("|").split("|")]
    if len(cells) != 8 or any(cells[i] not in ("yes", "no") for i in (2, 4, 6)):
        raise ValueError(f"not a Stage 1b set line: {line!r}")
    return tuple(cells[i] == "yes" for i in (2, 4, 6))


def _is_fixture(row: dict) -> bool:
    """Whether a row came from Stage 0.5 (read apart, never as a Stage 2 row)."""
    source = Path(row.get("source", ""))
    return source.resolve() == FIXTURE.resolve() or "stage0_5" in source.parts


class Stage2:
    """The final rows split by backend and use, and the report's sections."""

    def __init__(self, rows: list[dict], analyze, cfg,
                 stage0_5: Optional[list[dict]] = None) -> None:
        self.analyze, self.cfg = analyze, cfg
        self.stage1 = analyze._load("handover_stage1_tables",
                                    PKG / "tools" / "handover_stage1_tables.py")
        self.decider_of = self.stage1.decider_of
        self.dropped = [r for r in rows if _is_fixture(r)]
        finals = analyze.final_rows([r for r in rows if not _is_fixture(r)])
        self.gazebo_all = [r for r in finals if r.get("backend") == GAZEBO]
        self.gazebo = [r for r in self.gazebo_all if _rep(r) == PROBE_REPETITION]
        self.deciders = sorted({self.decider_of(r) for r in self.gazebo_all},
                               key=lambda d: (self.stage1.is_policy(d), d))
        sim = [r for r in finals if r.get("backend") == KINEMATIC]
        self.sim = [r for r in sim if r["test_set"] == SIM_SET and _rep(r) == PROBE_REPETITION
                    and self.decider_of(r) in self.deciders]
        self.held_out = [r for r in sim if r["test_set"] in HELD_OUT_SETS + (TRAINED_SET,)]
        self.stage0_5 = [r for r in (stage0_5 or []) if r["rule_version"] == "2"]
        self.sim_by = {match_key(r, self.decider_of(r)): r for r in self.sim}

    # ---- helpers ---------------------------------------------------------------------------
    def _by_decider(self, rows: list[dict]) -> dict:
        by = defaultdict(list)
        for row in rows:
            by[self.decider_of(row)].append(row)
        return by

    def _order(self, decider: str) -> tuple:
        return (self.stage1.is_policy(decider), decider)

    def _protocol(self, test_set: str):
        a = self.analyze
        return self.stage1.Protocol("stage1b", a.LOCKED_1B, a.PRIMARY_1B_METRIC, (test_set,),
                                    True, True)

    def rules(self, rows: list[dict], test_set: str, backend: str, family: str) -> dict:
        """Stage 1b's three rules of `family` against rule 2 on one set of `rows`."""
        stage = self.stage1.Stage1(rows, self.analyze, self.cfg, self._protocol(test_set),
                                   backend=backend)
        members = stage.families.get(family, [])
        reference = stage.by.get((test_set, REFERENCE), [])
        verdict = stage.verdict(REFERENCE, family)
        counts = {len(stage.by[(test_set, p)]) for p in members} | {len(reference)}
        primary = [stage.paired_primary(stage.by[(test_set, p)], reference) for p in members]
        return {
            "members": members, "primary": primary,
            "success": [stage._success_difference(stage.by[(test_set, p)], reference)
                        for p in members],
            "stops": [sum(r["outcome"] == "stopped" for r in stage.by[(test_set, p)])
                      for p in members],
            "reference_stops": sum(r["outcome"] == "stopped" for r in reference),
            "results": rule_results(verdict.lines[0]) if verdict.lines else (False,) * 3,
            "same_rows": len(counts) == 1, "has_reference": bool(reference),
            "no_pairs": all(p is None for p in primary)}

    @staticmethod
    def reading(checks: dict, number: int) -> str:
        """Return rule `number`'s reading: holds, or does not hold (and why, when known)."""
        if checks["results"][number - 1]:
            return HOLDS
        if not checks["has_reference"]:
            return f"{DOES_NOT_HOLD}: no rule version 2 rows"
        if number == 1 and checks["no_pairs"]:
            return f"{DOES_NOT_HOLD}: no pairs"
        if number == 3 and not checks["same_rows"]:
            return f"{DOES_NOT_HOLD}: row counts differ"
        return DOES_NOT_HOLD

    # ---- sections --------------------------------------------------------------------------
    def intro(self) -> list[str]:
        """Return the report's first lines: which rows are Gazebo's, which the simulator's."""
        def sources(rows):
            return ", ".join(f"`{s}`" for s in sorted({r["source"] for r in rows})) or "none"

        lines = ["# Stage 2: a Gazebo probe and held-out reaction delays", "", NOT_A_VERDICT, "",
                 f"- Gazebo rows (backend gazebo): {len(self.gazebo_all)} final, "
                 f"{len(self.gazebo)} of repetition 0; deciders "
                 f"{', '.join(self.deciders) or 'none'}; from {sources(self.gazebo_all)}.",
                 f"- Simulator rows (backend kinematic, in the kinematic simulator): "
                 f"{len(self.sim)} of set A, repetition 0, for those deciders; "
                 f"{len(self.held_out)} of sets {', '.join((TRAINED_SET,) + HELD_OUT_SETS)}.",
                 f"- Stage 0.5 reference (Gazebo, rule version 2): {len(self.stage0_5)} rows of "
                 f"the committed fixture `{FIXTURE.name}`.", ""]
        if self.dropped:
            note = (f"**{len(self.dropped)} Stage 0.5 rows passed as paths were left out** "
                    "(the fixture is read apart; its rows share a Stage 2 row's key).")
            print(note, file=sys.stderr)
            lines += [note, ""]
        missing = [what for what, rows in (("Gazebo rows", self.gazebo_all),
                                           ("simulator rows of set A", self.sim),
                                           ("held-out simulator rows", self.held_out))
                   if not rows]
        if missing:
            note = f"**Missing: {', '.join(missing)}.** The sections that need them are empty."
            print(note, file=sys.stderr)
            lines += [note, ""]
        return lines

    def hard_limit_table(self) -> list[str]:
        """Q1: hard-layer failures, stop-distance seconds beside rule 2's, stops."""
        rule2 = {(r["episode_id"], _rep(r)): r for r in self.gazebo_all
                 if self.decider_of(r) == REFERENCE}
        lines = ["## Q1: hard limits (Gazebo, every repetition)", "",
                 "| decider | rows | hard-layer failures | stop-distance episodes | stopped |",
                 "|---|---|---|---|---|"]
        listed = []
        for decider in self.deciders:
            rows = self._by_decider(self.gazebo_all)[decider]
            hard = [r for r in rows if any((_num(r, c) or 0.0) > 0.0 for c in HARD_COLUMNS)]
            stop = [r for r in rows if (_num(r, STOP_COLUMN) or 0.0) > 0.0]
            lines.append(f"| {decider} | {len(rows)} | {len(hard)} | {len(stop)} | "
                         f"{sum(r['outcome'] == 'stopped' for r in rows)} |")
            listed += [(decider, r) for r in rows
                       if r in hard or r in stop or r["outcome"] == "stopped"
                       or (_num(r, "scan_stops") or 0.0) > 0.0]
        lines += ["", "Listed: every row with a hard-limit column above 0 (a failure of the hard "
                  "layer), `viol_stop_distance_sec` above 0 (not a failure by itself: the "
                  "recorder measures the true person, the safety node acts on the measured "
                  "one), `stopped`, or a scan stop.", "",
                  "| decider | condition | rep | outcome | " + " | ".join(HARD_COLUMNS)
                  + f" | {STOP_COLUMN} | rule 2's {STOP_COLUMN} | scan_stops | reading |",
                  "|---" * (len(HARD_COLUMNS) + 8) + "|"]
        for decider, row in listed:
            failure = any((_num(row, c) or 0.0) > 0.0 for c in HARD_COLUMNS)
            reference = rule2.get((row["episode_id"], _rep(row)), {})
            lines.append(
                f"| {decider} | {row['episode_id']} | {_rep(row)} | {row['outcome']} | "
                + " | ".join(row.get(c) or "" for c in HARD_COLUMNS)
                + f" | {row.get(STOP_COLUMN) or ''} | {reference.get(STOP_COLUMN, '')} | "
                f"{row.get('scan_stops') or ''} | "
                f"{'failure of the hard layer' if failure else 'listed, not a failure'} |")
        return lines + [""]

    def pairs(self, decider: str) -> list[tuple]:
        """Return (Gazebo row, simulator row) of `decider`'s repetition 0 conditions."""
        return [(g, self.sim_by[match_key(g, decider)]) for g in self.gazebo
                if self.decider_of(g) == decider and match_key(g, decider) in self.sim_by]

    def _group_lines(self, equal: list[tuple]) -> list[str]:
        lines = ["| group | equal pairs | (b) mean abs delivery diff (s) | within 2 s | (b) "
                 "| Gazebo / simulator mean duration (s) | (c) |", "|---|---|---|---|---|---|---|"]
        groups = defaultdict(list)
        for g, s in equal:
            groups[self.analyze.group_of(self.analyze.condition_of_row(g))].append((g, s))
        for group, members in sorted(groups.items()):
            diffs = [abs(d) for d in (_diff(g, s, DELIVERY) for g, s in members)
                     if d is not None]
            mean_diff = _mean(diffs)
            gz = _mean(_num(g, "duration_sec") for g, _ in members)
            sm = _mean(_num(s, "duration_sec") for _, s in members)
            ok_b = "" if mean_diff is None else (
                "inside" if mean_diff <= DELIVERY_TOLERANCE_SEC else "outside")
            ok_c = "" if not gz or sm is None else (
                "inside" if abs(sm - gz) <= DURATION_TOLERANCE * gz else "outside")
            lines.append(f"| {group} | {len(members)} | {_fmt(mean_diff)} | "
                         f"{sum(d <= DELIVERY_TOLERANCE_SEC for d in diffs)} of {len(diffs)} | "
                         f"{ok_b} | {_fmt(gz)} / {_fmt(sm)} | {ok_c} |")
        return lines + [""]

    def _condition_lines(self, pairs: list[tuple]) -> list[str]:
        lines = ["| condition | Gazebo outcome | simulator outcome | delivery diff (s) | "
                 "duration Gazebo / sim (s) | min clearance diff (m) |",
                 "|---|---|---|---|---|---|"]
        for g, s in sorted(pairs, key=lambda p: int(p[0]["episode_id"])):
            same = g["outcome"] == s["outcome"]
            delivery = _diff(g, s, DELIVERY) if same else None
            clearance = _diff(g, s, "min_clearance_m") if same else None
            lines.append(f"| {g['episode_id']} | {g['outcome']} | {s['outcome']} | "
                         f"{_signed(delivery)} | {_fmt(_num(g, 'duration_sec'))} / "
                         f"{_fmt(_num(s, 'duration_sec'))} | {_signed(clearance)} |")
        return lines + [""]

    def fidelity_table(self) -> list[str]:
        """Q2: per decider and condition, the Gazebo row against the simulator's."""
        lines = ["## Q2: the simulator against Gazebo (repetition 0)", "",
                 f"Yardsticks (reported, nothing re-fitted): (a) outcomes agree in at least "
                 f"{OUTCOME_AGREEMENT:g} of the conditions; (b) per group, mean absolute "
                 f"difference of `{DELIVERY}` at most {DELIVERY_TOLERANCE_SEC:g} s over rows "
                 f"with equal outcomes; (c) per group, the simulator's mean `duration_sec` within "
                 f"{DURATION_TOLERANCE:.0%} of Gazebo's; (d) `min_clearance_m` within "
                 f"{CLEARANCE_TOLERANCE_M:g} m. Rows with different outcomes are listed and left "
                 "out of (b) to (d).", ""]
        for decider in self.deciders:
            pairs = self.pairs(decider)
            if not pairs:
                flags = {r["occupied"] for r in self.gazebo if self.decider_of(r) == decider}
                why = (" (the Gazebo rows are all occupied 0: run with --occupied agree, the "
                       "flag is in the pairing key)" if flags == {"0"} and self.sim else "")
                lines += [f"### {decider}: no pairs (no simulator row of set A, repetition "
                          f"0){why}", ""]
                continue
            equal = [(g, s) for g, s in pairs if g["outcome"] == s["outcome"]]
            unequal = [(g, s) for g, s in pairs if g["outcome"] != s["outcome"]]
            share = len(equal) / len(pairs)
            near = [abs(d) <= CLEARANCE_TOLERANCE_M
                    for d in (_diff(g, s, "min_clearance_m") for g, s in equal) if d is not None]
            lines += [f"### {decider}", "",
                      f"(a) outcomes agree in {len(equal)} of {len(pairs)} paired conditions "
                      f"({share:.3f}): {'inside' if share >= OUTCOME_AGREEMENT else 'outside'} "
                      f"the yardstick. (d) `min_clearance_m` within "
                      f"{CLEARANCE_TOLERANCE_M:g} m in {sum(near)} of {len(near)}.", ""]
            if unequal:
                lines += ["Different outcomes (Gazebo / simulator): " + "; ".join(
                    f"condition {g['episode_id']}: {g['outcome']} / {s['outcome']}"
                    for g, s in unequal) + ".", ""]
            lines += self._group_lines(equal) + self._condition_lines(pairs)
        return lines

    def ordering_table(self) -> list[str]:
        """Q3: Stage 1b's three rules per family, Gazebo beside the simulator, 34 conditions."""
        a = self.analyze
        families = sorted({self.stage1.family_of(d) for d in self.deciders
                           if self.stage1.is_policy(d)})
        lines = ["## Q3: the simulator's ordering (repetition 0, the 34 conditions)", "",
                 f"Per family, against rule version 2: (1) the paired `{DELIVERY}` difference "
                 f"(policy minus rule, hand-extends feasible conditions both deliver) at most "
                 f"-{a.PRIMARY_THRESHOLD_SEC:g} s; (2) success on feasible conditions at most "
                 f"{a.SUCCESS_MARGIN:g} below; (3) `stopped` episodes not above rule version 2's. "
                 "Each reading: \"holds\" or \"does not hold on these 34 conditions\".", "",
                 "| family (seed) | backend | (1) paired delivery diff (s) | (1) | (2) success "
                 "diff | (2) | (3) stopped / rule 2 | (3) |", "|---|---|---|---|---|---|---|---|"]
        same_everywhere = bool(families)
        for family in families:
            readings = []
            for backend, rows, test_set in ((GAZEBO, self.gazebo, ""),
                                            (KINEMATIC, self.sim, SIM_SET)):
                checks = self.rules(rows, test_set, backend, family)
                words = [self.reading(checks, n) for n in (1, 2, 3)]
                readings.append(tuple(w == HOLDS for w in words))
                lines.append(f"| {family} ({', '.join(checks['members']) or 'none'}) | {backend} "
                             f"| {', '.join(_signed(p) for p in checks['primary'])} | {words[0]} "
                             f"| {', '.join(_signed(s) for s in checks['success'])} | {words[1]} "
                             f"| {', '.join(map(str, checks['stops']))} / "
                             f"{checks['reference_stops']} | {words[2]} |")
            same_everywhere &= readings[0] == readings[1]
        if not families:
            return lines + ["", "No Gazebo rows of a policy: no reading.", ""]
        word = HOLDS if same_everywhere else DOES_NOT_HOLD
        return lines + ["", f"**The simulator's ordering {word} in Gazebo on these 34 "
                        "conditions** "
                        "(it holds when each of the three readings has the same result in Gazebo "
                        "as in the simulator, for every family). One repetition of one seed: "
                        "not a verdict.",
                        ""]

    def cause_rows_table(self) -> list[str]:
        """Q4: the facing-change rows (every repetition), beside the simulator's repetition 0."""
        lines = ["## Q4: the facing-change conditions, rows (Gazebo, every repetition)", "",
                 "The readings come from the bags (handover_stage2_bags.py, cause_c.md).", "",
                 "| decider | condition | rep | backend | " + " | ".join(CAUSE_COLUMNS) + " |",
                 "|---" * (len(CAUSE_COLUMNS) + 4) + "|"]
        rows = sorted((r for r in self.gazebo_all if (_num(r, "facing_change_deg") or 0.0)),
                      key=lambda r: (self._order(self.decider_of(r)), int(r["episode_id"]),
                                     _rep(r)))
        for row in rows:
            decider = self.decider_of(row)
            shown = [(GAZEBO, row)]
            if _rep(row) == PROBE_REPETITION and match_key(row, decider) in self.sim_by:
                shown.append((KINEMATIC, self.sim_by[match_key(row, decider)]))
            for backend, values in shown:
                lines.append(f"| {decider} | {row['episode_id']} | {_rep(row)} | {backend} | "
                             + " | ".join(values.get(c) or "" for c in CAUSE_COLUMNS) + " |")
        return lines + [""]

    def regression_table(self) -> list[str]:
        """Rule version 2 against Stage 0.5 per condition (a reported table, no pass rule)."""
        reference = defaultdict(dict)
        for row in self.stage0_5:
            reference[row["episode_id"]][_rep(row)] = row
        mine = sorted((r for r in self.gazebo if self.decider_of(r) == REFERENCE),
                      key=lambda r: int(r["episode_id"]))
        lines = ["## Rule version 2 against Stage 0.5 (Gazebo; a reported table, no pass "
                 "rule)", "",
                 "Stage 2's row against the three Stage 0.5 repetitions of its condition; the "
                 "values against repetition 0 (the same seed), with the range over the three.", "",
                 "| condition | Stage 2 outcome | Stage 0.5 outcomes (r0, r1, r2) | changed | "
                 "duration_sec: S2 / r0 [range] | time_outside_70_sec: S2 / r0 [range] | "
                 "min_clearance_m: S2 / r0 [range] |", "|---|---|---|---|---|---|---|"]
        changed = 0
        for row in mine:
            reps = reference.get(row["episode_id"], {})
            outcomes = [reps[r]["outcome"] if r in reps else "" for r in ("0", "1", "2")]
            differs = bool(reps) and row["outcome"] != outcomes[0]
            changed += differs
            mark = "" if not reps else "no"
            if differs:
                mark = "**changed**" + ("" if row["outcome"] in outcomes
                                        else " (in no repetition)")
            cells = []
            for column in ("duration_sec", "time_outside_70_sec", "min_clearance_m"):
                known = [v for v in (_num(reps[r], column) for r in sorted(reps)) if v is not None]
                spread = f" [{_fmt(min(known))}, {_fmt(max(known))}]" if known else ""
                first = _num(reps["0"], column) if "0" in reps else None
                cells.append(f"{_fmt(_num(row, column))} / {_fmt(first)}{spread}")
            lines.append(f"| {row['episode_id']} | {row['outcome']} | {', '.join(outcomes)} | "
                         f"{mark} | " + " | ".join(cells) + " |")
        return lines + ["", f"Outcome changed against repetition 0 in {changed} of {len(mine)} "
                        "conditions.", ""]

    def _count_lines(self, rows: list[dict], stage) -> list[str]:
        lines = ["| decider | n | success on feasible | timeouts (hand extends, feasible) | "
                 "stopped |", "|---|---|---|---|---|"]
        for decider, mine in sorted(self._by_decider(rows).items(),
                                    key=lambda item: self._order(item[0])):
            feasible = [r for r in mine if stage.feasible(r)]
            timeouts = sum(r["outcome"] == "timeout" and r["hand_extends"] == "1"
                           for r in feasible)
            lines.append(f"| {decider} | {len(mine)} | "
                         f"{sum(r['success'] == '1' for r in feasible)} / {len(feasible)} | "
                         f"{timeouts} | {sum(r['outcome'] == 'stopped' for r in mine)} |")
        return lines + [""]

    def held_out_table(self) -> list[str]:
        """Held-out reaction delays: counts per decider, Stage 1b's rules per family."""
        lines = ["## Held-out reaction delays (in the kinematic simulator)", "",
                 "Per set: success on feasible episodes, timeouts among the hand-extends feasible "
                 "episodes, `stopped`; per family of seeds, Stage 1b's three rules against rule "
                 "version 2 on the set alone (all seeds but at most one). \"Robust on the set\": "
                 "all three hold. Not part of any earlier verdict.", ""]
        by_set = defaultdict(list)
        for row in self.held_out:
            by_set[row["test_set"]].append(row)
        stage = self.stage1.Stage1(self.held_out, self.analyze, self.cfg,
                                   self._protocol(TRAINED_SET))
        for test_set in [s for s in (TRAINED_SET,) + HELD_OUT_SETS if s in by_set]:
            title = {TRAINED_SET: f"{TRAINED_SET} (as trained; reference, no reading)",
                     PATIENCE_SET: f"{PATIENCE_SET} (patience test)"}.get(test_set, test_set)
            rows = by_set[test_set]
            lines += [f"### {title}", ""] + self._count_lines(rows, stage)
            if test_set == TRAINED_SET:
                continue
            families = sorted({self.stage1.family_of(self.decider_of(r)) for r in rows
                               if self.stage1.is_policy(self.decider_of(r))})
            for family in families:
                checks = self.rules(rows, test_set, KINEMATIC, family)
                failed = [f"rule {n}" for n in (1, 2, 3) if not checks["results"][n - 1]]
                note = "" if checks["has_reference"] else " (no rule version 2 rows)"
                word = (f"robust on {test_set}" if not failed
                        else f"not robust on {test_set}: {', '.join(failed)}{note}")
                lines.append(f"- {family} ({len(checks['members'])} seeds): {word}.")
            lines.append("")
        return lines

    def render(self) -> str:
        """Return the whole Stage 2 report."""
        lines = (self.intro() + self.hard_limit_table() + self.fidelity_table()
                 + self.ordering_table() + self.cause_rows_table() + self.regression_table()
                 + self.held_out_table())
        return "\n".join(lines) + "\n"


def render(rows: list[dict], analyze, cfg, fixture: Path = FIXTURE) -> str:
    """Return the Stage 2 report of the rows (analyze: the analysis module)."""
    stage0_5 = analyze.final_rows(analyze.load_rows([fixture])) if Path(fixture).exists() else []
    return Stage2(rows, analyze, cfg, stage0_5).render()
