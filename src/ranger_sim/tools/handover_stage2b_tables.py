#!/usr/bin/env python3
"""
The Stage 2b report of analyze_handover_results.py --stage2b (simulator rows only).

See docs/sim_handover_policy.md ("Stage 2b: an offer lock in the simulator").
A helper of the analysis script (it passes itself in as `analyze`), as
handover_stage1_tables.py and handover_stage2_tables.py are.

The rows are run_handover_sim_batch.py's (backend kinematic) on sets A, B,
B_fast, B_slow and B_slow_limit, of rule version 2 and of policies. A locked
policy's label carries its variant before the seed (stage1b_lock_seed1:
--offer-lock hand; stage1b_lockplace_seed1: hand_and_place), so family_of
gives the locked families beside the unlocked ones; a locked decider's
unlocked partner is its label without the suffix (stage1b_seed1). The
sections answer the readings pre-stated in the doc: (a) four symptom counts,
one word each; (b) the paired delivery difference against rule version 2
with and without the lock, the share kept, and Stage 1b's three rules read
as "would pass" / "would not pass" (a diagnostic), then the locked rows
against the unlocked ones; (c) the share of rows the lock changed; the rows
of conditions 32 and 33 of set A; Stage 2's held-out section, unchanged.
Nothing in the report is a verdict. Reads rows only.
"""

from collections import Counter, defaultdict
import importlib.util
import math
from pathlib import Path
import statistics
from typing import Optional

PKG = Path(__file__).resolve().parents[1]
KINEMATIC = "kinematic"
SETS = ("A", "B", "B_fast", "B_slow", "B_slow_limit")
GAIN_SETS = ("A", "B")
PLAIN_SETS = ("B_fast", "B_slow")
PATIENCE_SET = "B_slow_limit"
REFERENCE = "rule2"
SEED_MARK = "_seed"
# The longer suffix first: "x_lockplace" does not end with "_lock", nor "x_lock" with
# "_lockplace"; the order only keeps that obvious (run_handover_sim_batch.LOCK_FAMILY_SUFFIX).
LOCK_SUFFIXES = (("_lockplace", "hand_and_place"), ("_lock", "hand"))
STOP_COLUMN = "viol_stop_distance_sec"
NAMED_OUTCOMES = ("handover", "set_down", "timeout", "no_standoff", "stopped")
DELIVERED_MEANS = ("duration_sec", "waiting_sec", "person_reach_m")
TURN_SET, TURN_CONDITIONS, TURN_REPETITION = "A", ("32", "33"), "0"
TURN_COLUMNS = ("outcome", "failed_step", "min_clearance_m", STOP_COLUMN, "safety_stops",
                "rechoices", "offer_bearing_deg", "waiting_sec")
SCOPES = ("all", "hand extends", "no hand")
ABSENT, REMOVED, REDUCED = "absent without the lock", "removed", "reduced"
UNCHANGED, INCREASED = "unchanged", "increased"
WORDS = (ABSENT, REMOVED, REDUCED, UNCHANGED, INCREASED)
MISSING, NO_REFERENCE = "missing rows", "no rule version 2 rows"
SIMULATOR = "in the kinematic simulator"
NOT_A_VERDICT = ("Nothing in this report is a verdict: Stage 1b's three rules are applied to "
                 "the locked families as a diagnostic (\"would pass\" / \"would not pass\").")
LIMITS = (
    "Sets A and B are used for the fourth time (Stages 1, 1b and 2 used them before).",
    "The policies were not trained with the lock: a locked policy acts off its training "
    "distribution.",
    "The simulator's MPC is a duration and a park pose (Stage 2: up to 0.07 m of park error "
    "against Gazebo), so stop counts near the 0.15 m stop distance are not reliable to the "
    "millimetre.",
    "The held-out bands were chosen after a probe of three unlocked deciders (Stage 2).",
    "Set A's stop count is one condition (33) repeated three times, a race of fractions of a "
    "second: reading (a) rests on set B's violation count and on B_slow_limit.")


def _load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


stage1 = _load("handover_stage1_tables", PKG / "tools" / "handover_stage1_tables.py")
stage2 = _load("handover_stage2_tables", PKG / "tools" / "handover_stage2_tables.py")
decider_of, family_of, pair_key = stage1.decider_of, stage1.family_of, stage1.pair_key


def _num(row: dict, key: str) -> Optional[float]:
    value = row.get(key)
    return None if value in (None, "") else float(value)


def _mean(values) -> Optional[float]:
    values = [v for v in values if v is not None]
    return statistics.fmean(values) if values else None


def _fmt(value: Optional[float], digits: int = 3) -> str:
    return "" if value is None else f"{value:.{digits}g}"


def _count(value: Optional[float]) -> str:
    if value is None:
        return "none"
    return str(int(value)) if float(value).is_integer() else _fmt(value)


def _of_seeds(known: int, total: int) -> str:
    """Return ` (k of n seeds)` when some seed has no value, else nothing."""
    return f" ({known} of {total} seeds)" if known < total else ""


def _spread(values: list) -> str:
    """Return `mean [min, max]` of the known values (naming missing seeds), empty without any."""
    known = [v for v in values if v is not None]
    if not known:
        return ""
    return (f"{_fmt(_mean(known))} [{_fmt(min(known))}, {_fmt(max(known))}]"
            + _of_seeds(len(known), len(values)))


def _listing(values: list) -> str:
    seeds = ", ".join("none" if v is None else _fmt(v) for v in values)
    return f"{_spread(values)}; seeds {seeds}"


def _yes(ok: bool) -> str:
    return "yes" if ok else "no"


def word(unlocked: Optional[float], locked: Optional[float],
         reference: Optional[float]) -> str:
    """Return reading (a)'s word for counts without the lock, with it, and rule 2's."""
    if reference is None:
        return NO_REFERENCE
    if unlocked is None or locked is None:
        return MISSING
    if locked <= reference:
        return ABSENT if unlocked <= reference else REMOVED
    if locked < unlocked:
        return REDUCED
    return UNCHANGED if locked == unlocked else INCREASED


def variant_of(family: str) -> Optional[tuple[str, str]]:
    """Return (unlocked family, lock) of a locked family, None for an unlocked one."""
    for suffix, lock in LOCK_SUFFIXES:
        if family.endswith(suffix) and len(family) > len(suffix):
            return family[:-len(suffix)], lock
    return None


def unlocked_of(decider: str) -> str:
    """Return a locked decider's unlocked partner (the label without the suffix)."""
    index = decider.find(SEED_MARK)
    variant = variant_of(decider[:index]) if index > 0 else None
    return decider if variant is None else variant[0] + decider[index:]


def differs(first: dict, second: dict, columns: list) -> bool:
    """Return whether two rows differ in any of `columns`."""
    return any(first.get(c) != second.get(c) for c in columns)


def check_label(decider: str) -> None:
    """Refuse a label with the lock after the seed: it would join the unlocked family."""
    index = decider.find(SEED_MARK)
    if index > 0 and "_lock" in decider[index:]:
        raise ValueError(f"policy label '{decider}': the lock's suffix goes before '_seed' "
                         f"(stage1b_lock_seed1), else its rows join the unlocked family")


def _seed_of(decider: str) -> str:
    index = decider.find(SEED_MARK)
    return decider[index + len(SEED_MARK):] if index > 0 else decider


def _seed_key(decider: str) -> tuple:
    seed = _seed_of(decider)
    return (int(seed) if seed.isdigit() else math.inf, decider)


def _left_out(row: dict) -> Optional[str]:
    """Return why a row is not part of Stage 2b, or None."""
    if row.get("backend") != KINEMATIC:
        return "not simulator rows"
    if row["test_set"] not in SETS:
        return f"set {row['test_set'] or '(none)'}"
    decider = decider_of(row)
    return None if stage1.is_policy(decider) or decider == REFERENCE else decider


def _in_scope(row: dict, scope: str) -> bool:
    return scope == "all" or (row["hand_extends"] == "1") == (scope == "hand extends")


class Stage2b:
    """The final rows by set and decider, and the report's sections."""

    def __init__(self, rows: list[dict], analyze, cfg) -> None:
        self.analyze, self.cfg = analyze, cfg
        self.left_out: Counter = Counter()
        self.rows = []
        for row in analyze.final_rows(rows):
            reason = _left_out(row)
            if reason:
                self.left_out[reason] += 1
            else:
                self.rows.append(row)
        self.by = defaultdict(list)
        for row in self.rows:
            self.by[(row["test_set"], decider_of(row))].append(row)
        deciders = {decider for _, decider in self.by}
        for decider in deciders:
            check_label(decider)
        self.sets = [s for s in SETS if any(key[0] == s for key in self.by)]
        self.families: dict[str, list[str]] = defaultdict(list)
        for decider in sorted(filter(stage1.is_policy, deciders), key=_seed_key):
            self.families[family_of(decider)].append(decider)
        self.locked = sorted(f for f in self.families if variant_of(f))
        self.calc = stage1.Stage1([], analyze, cfg, stage1.protocol(analyze, "stage1b"))
        self.helper = stage2.Stage2(self.rows, analyze, cfg)
        self.columns = [c for c in analyze.batch.load_recorder().COLUMNS if c != "policy"]
        self._leans: dict = {}

    # ---- counts and measures -------------------------------------------------------------
    def rows_of(self, test_set: str, decider: str) -> list[dict]:
        """Return a decider's final rows on a set (empty without any)."""
        return self.by.get((test_set, decider), [])

    @staticmethod
    def stops(rows: list[dict]) -> int:
        """Return the `stopped` episodes."""
        return sum(r["outcome"] == "stopped" for r in rows)

    @staticmethod
    def stop_distance_episodes(rows: list[dict]) -> int:
        """Return the episodes with viol_stop_distance_sec above 0."""
        return sum((_num(r, STOP_COLUMN) or 0.0) > 0.0 for r in rows)

    def timeouts(self, rows: list[dict]) -> int:
        """Return the timeouts among the hand-extends, feasible episodes."""
        return sum(r["outcome"] == "timeout" and r["hand_extends"] == "1"
                   and self.calc.feasible(r) for r in rows)

    def count(self, test_set: str, decider: str, how: str) -> Optional[int]:
        """Return a count of a decider's rows on a set; None without rows."""
        rows = self.rows_of(test_set, decider)
        return getattr(self, how)(rows) if rows else None

    def success_difference(self, test_set: str, decider: str) -> Optional[float]:
        """Return the success rate on feasible episodes minus rule 2's, None without both."""
        mine = self.calc.success_rate(self.rows_of(test_set, decider))
        theirs = self.calc.success_rate(self.rows_of(test_set, REFERENCE))
        return None if mine is None or theirs is None else mine - theirs

    def measures(self, rows: list[dict]) -> dict:
        """Return the comparison's measures of rows (the means over the delivered ones)."""
        delivered = [r for r in rows if r["outcome"] in self.analyze.DELIVERED]
        outcomes = Counter(r["outcome"] for r in rows)
        values = {"success on feasible": self.calc.success_rate(rows)}
        for name in NAMED_OUTCOMES + tuple(sorted(set(outcomes) - set(NAMED_OUTCOMES))):
            values[f"outcome {name}"] = outcomes.get(name, 0)
        for column in DELIVERED_MEANS:
            values[column] = _mean(_num(r, column) for r in delivered)
        clearances = [v for v in (_num(r, "min_clearance_m") for r in delivered) if v is not None]
        values["min_clearance_m (mean)"] = _mean(clearances)
        values["min_clearance_m (minimum)"] = min(clearances) if clearances else None
        values["offer share (outside ±70°)"] = self.calc.offer_share(rows)
        values["rechoices (mean, all episodes)"] = _mean(_num(r, "rechoices") for r in rows)
        return values

    def lean(self, test_set: str, decider: str) -> dict:
        """Return reading (c) of one locked decider on a set: (differ, outcome differs, pairs)."""
        key = (test_set, decider)
        if key not in self._leans:
            mine = {pair_key(r): r for r in self.rows_of(test_set, decider)}
            theirs = {pair_key(r): r for r in self.rows_of(test_set, unlocked_of(decider))}
            paired = mine.keys() & theirs.keys()
            result = {"unpaired": len(mine.keys() ^ theirs.keys())}
            for scope in SCOPES:
                keys = [k for k in paired if _in_scope(mine[k], scope)]
                result[scope] = (sum(differs(mine[k], theirs[k], self.columns) for k in keys),
                                 sum(mine[k]["outcome"] != theirs[k]["outcome"] for k in keys),
                                 len(keys))
            self._leans[key] = result
        return self._leans[key]

    # ---- sections ------------------------------------------------------------------------
    def intro(self) -> list[str]:
        """Return the report's first lines: what it is, its limits, which rows it read."""
        lines = ["# Stage 2b: an offer lock (in the kinematic simulator)", "",
                 f"Every number in this report is {SIMULATOR}; none is a Gazebo result. "
                 f"{NOT_A_VERDICT}", "", "What limits every reading:", ""]
        lines += [f"- {limit}" for limit in LIMITS] + [""]
        locked_rows = sum(len(self.rows_of(s, m)) for f in self.locked
                          for m in self.families[f] for s in SETS)
        lines.append(f"{len(self.rows)} rows kept: rule version 2 and unlocked policies "
                     f"{len(self.rows) - locked_rows}, locked policies {locked_rows}.")
        left = ", ".join(f"{reason}: {n}" for reason, n in sorted(self.left_out.items()))
        lines += [f"Left out: {left or 'none'}.", "",
                  "| family | variant | " + " | ".join(SETS) + " |",
                  "|---|---|" + "---|" * len(SETS)]
        groups = [(REFERENCE, "", [REFERENCE])] + [
            (f, (variant_of(f) or ("", "off"))[1], members)
            for f, members in sorted(self.families.items())]
        for name, lock, members in groups:
            counts = [sum(len(self.rows_of(s, m)) for m in members) for s in SETS]
            lines.append(f"| {name} | {lock} | " + " | ".join(map(str, counts)) + " |")
        missing = [] if self.locked else ["no locked rows"]
        missing += [f"no rule version 2 rows on {s}" for s in self.sets
                    if not self.rows_of(s, REFERENCE)]
        unpaired = 0
        for family in self.locked:
            for member in self.families[family]:
                for test_set in [s for s in self.sets if self.rows_of(s, member)]:
                    if not self.rows_of(test_set, unlocked_of(member)):
                        missing.append(f"{member} on {test_set}: no rows of "
                                       f"{unlocked_of(member)}")
                    unpaired += self.lean(test_set, member)["unpaired"]
        lines += ["", f"Missing: {'; '.join(missing) or 'nothing'}.",
                  f"Rows unpaired (a locked row without its unlocked partner's, or the reverse; "
                  f"never counted as a difference): {unpaired}.", ""]
        return lines

    def _symptom_line(self, test_set: str, name: str, how: str, members: list[str],
                      worded: bool) -> str:
        reference = self.count(test_set, REFERENCE, how)
        pairs = [(self.count(test_set, unlocked_of(m), how), self.count(test_set, m, how))
                 for m in members]
        pairs.append(tuple(None if any(p[i] is None for p in pairs) else _mean(p[i] for p in pairs)
                           for i in (0, 1)))
        cells = [f"{_count(u)} → {_count(lo)}" + (f": {word(u, lo, reference)}" if worded else "")
                 for u, lo in pairs]
        return f"| {test_set}: {name} | {_count(reference)} | " + " | ".join(cells) + " |"

    def _patience_line(self, members: list[str]) -> str:
        reference = self.rows_of(PATIENCE_SET, REFERENCE)
        feasible = [r for r in reference if self.calc.feasible(r)]
        parts = []
        for name, deciders in (("without the lock", [unlocked_of(m) for m in members]),
                               ("with the lock", members)):
            values = [self.success_difference(PATIENCE_SET, d) for d in deciders]
            mean = _mean(values)
            within = ("no rows" if mean is None else
                      "within" if mean >= -self.analyze.SUCCESS_MARGIN else "not within")
            parts.append(f"{name} {_spread(values)}: {within} "
                         f"(seeds {', '.join(_fmt(v) for v in values)})")
        return (f"{PATIENCE_SET}, success on feasible minus rule version 2's "
                f"({sum(r['success'] == '1' for r in feasible)} of {len(feasible)}), against "
                f"the {self.analyze.SUCCESS_MARGIN:g} margin: " + "; ".join(parts) + ".")

    def symptom_table(self) -> list[str]:
        """Return reading (a): the four symptom counts with their words, the held-out counts."""
        lines = [f"## Reading (a): do the symptoms go? ({SIMULATOR})", "",
                 "Per seed `u → l: word` (u without the lock, l with it), rule version 2's count "
                 "r in its own column; the last column is the family's mean over its seeds. "
                 f"{ABSENT}: u ≤ r and l ≤ r; {REMOVED}: u > r and l ≤ r; {REDUCED}: r < l < u; "
                 f"{UNCHANGED}: l = u > r; {INCREASED}: l > r and l > u. B_fast and B_slow: "
                 "the counts only, no word.", ""]
        if not self.locked:
            return lines + ["No locked rows: nothing to read.", ""]
        worded = (("A", "`stopped`", "stops"), ("B", "`stopped`", "stops"),
                  ("B", f"episodes with `{STOP_COLUMN}` > 0", "stop_distance_episodes"),
                  (PATIENCE_SET, "timeouts (hand extends, feasible)", "timeouts"))
        plain = [(s, name, how) for s in PLAIN_SETS if s in self.sets
                 for name, how in (("`stopped`", "stops"),
                                   (f"episodes with `{STOP_COLUMN}` > 0",
                                    "stop_distance_episodes"),
                                   ("timeouts (hand extends, feasible)", "timeouts"))]
        for family in self.locked:
            base, lock = variant_of(family)
            members = self.families[family]
            lines += [f"### {family} (`--offer-lock {lock}`; unlocked partner {base})", "",
                      "| count | rule 2 | " + " | ".join(f"seed {_seed_of(m)}" for m in members)
                      + " | family (mean) |", "|---|---|" + "---|" * (len(members) + 1)]
            lines += [self._symptom_line(*spec, members, True) for spec in worded]
            lines += [self._symptom_line(*spec, members, False) for spec in plain]
            lines += ["", self._patience_line(members), ""]
        return lines

    @staticmethod
    def _why(checks: dict, number: int) -> str:
        if not checks["has_reference"]:
            return " (no rule version 2 rows)"
        if number == 1 and checks["no_pairs"]:
            return " (no pairs)"
        return " (row counts differ)" if number == 3 and not checks["same_rows"] else ""

    def gain_table(self) -> list[str]:
        """Return reading (b): the delivery gain with and without the lock, Stage 1b's rules."""
        lines = [f"## Reading (b): how much of the gain stays? ({SIMULATOR})", "",
                 "Paired `delivery_outside_70_sec` against rule version 2 (policy minus rule, "
                 "hand-extends feasible episodes both deliver), mean [min, max] and per seed, "
                 "without the lock (the unlocked partner seeds) and with it; the share kept is "
                 "the locked mean over the unlocked mean (no threshold). Stage 1b's three rules "
                 "with the lock (1: at most -2.0 s; 2: success on feasible at most 0.10 below "
                 "rule version 2's; 3: no more `stopped` than rule version 2; each for the mean "
                 "and all seeds but at most one): \"would pass\" when all three hold on A and "
                 "on B. A diagnostic, not a verdict.", ""]
        if not self.locked:
            return lines + ["No locked rows: nothing to read.", ""]
        for family in self.locked:
            members = self.families[family]
            lines += [f"### {family} (`--offer-lock {variant_of(family)[1]}`)", "",
                      "| set | without the lock | with the lock | share kept | "
                      "rules 1, 2, 3 with the lock |", "|---|---|---|---|---|"]
            failed = []
            for test_set in GAIN_SETS:
                mine = [r for m in members for r in self.rows_of(test_set, m)]
                if not mine:
                    failed.append(f"no rows on {test_set}")
                    lines.append(f"| {test_set} | | | | no rows |")
                    continue
                reference = self.rows_of(test_set, REFERENCE)
                unlocked = [self.calc.paired_primary(self.rows_of(test_set, unlocked_of(m)),
                                                     reference) for m in members]
                locked = [self.calc.paired_primary(self.rows_of(test_set, m), reference)
                          for m in members]
                # The share kept compares the same seeds: those with both values.
                both = [(u, lo) for u, lo in zip(unlocked, locked)
                        if u is not None and lo is not None]
                before, after = _mean(u for u, _ in both), _mean(lo for _, lo in both)
                kept = after / before if before and after is not None else None
                checks = self.helper.rules(reference + mine, test_set, KINEMATIC, family)
                failed += [f"rule {n} on {test_set}{self._why(checks, n)}" for n in (1, 2, 3)
                           if not checks["results"][n - 1]]
                lines.append(f"| {test_set} | {_listing(unlocked)} | {_listing(locked)} | "
                             f"{_fmt(kept)}{_of_seeds(len(both), len(members))} | "
                             f"{', '.join(map(_yes, checks['results']))} |")
            reading = "would pass" if not failed else "would not pass: " + ", ".join(failed)
            lines += ["", f"- {family}: {reading} (diagnostic, not a verdict).", ""]
        return lines

    def comparison_table(self) -> list[str]:
        """Return the locked rows against the unlocked ones, per set (reading (b), continued)."""
        lines = [f"## Locked against unlocked ({SIMULATOR})", "",
                 "Per family and set, mean [min, max] over the seeds and per seed (without → "
                 "with the lock): success on feasible episodes, the outcome counts, the means "
                 "over the delivered episodes (`duration_sec`, `waiting_sec`, `person_reach_m`, "
                 "`min_clearance_m` and its minimum), the share of deliveries from outside ±70° "
                 "(`offer_bearing_deg`) and the mean `rechoices` over all episodes.", ""]
        if not self.locked:
            return lines + ["No locked rows: nothing to compare.", ""]
        for family in self.locked:
            members = self.families[family]
            for test_set in [s for s in self.sets
                             if any(self.rows_of(s, m) for m in members)]:
                before = [self.measures(self.rows_of(test_set, unlocked_of(m))) for m in members]
                after = [self.measures(self.rows_of(test_set, m)) for m in members]
                names = list(dict.fromkeys(k for d in before + after for k in d))
                lines += [f"### {family} on {test_set}", "",
                          "| measure | without the lock | with the lock | per seed |",
                          "|---|---|---|---|"]
                for name in names:
                    empty = 0 if name.startswith("outcome ") else None
                    u = [d.get(name, empty) for d in before]
                    lo = [d.get(name, empty) for d in after]
                    seeds = ", ".join(f"{_fmt(a)} → {_fmt(b)}" for a, b in zip(u, lo))
                    lines.append(f"| {name} | {_spread(u)} | {_spread(lo)} | {seeds} |")
                lines.append("")
        return lines

    def lean_table(self) -> list[str]:
        """Return reading (c): the share of rows the lock changed, per family, set and scope."""
        lines = [f"## Reading (c): how much do the policies lean on early offers? ({SIMULATOR})",
                 "", "Per seed, the paired rows that differ between the locked and the unlocked "
                 "run of the same seed (paired on set, episode id, seed, repetition and the "
                 "occupied flag; compared in every column but `policy`), as n/N; the mean "
                 "[min, max] of the shares; the same for the rows whose outcome differs. A lower "
                 "bound of \"the lock changed a decision\".", ""]
        if not self.locked:
            return lines + ["No locked rows: nothing to compare.", ""]
        for family in self.locked:
            members = self.families[family]
            lines += [f"### {family} (`--offer-lock {variant_of(family)[1]}`)", "",
                      "| set | episodes | differ, per seed | share | outcome differs, per seed "
                      "| share |", "|---|---|---|---|---|---|"]
            for test_set in [s for s in self.sets if any(self.rows_of(s, m) for m in members)]:
                for scope in SCOPES:
                    cells = [self.lean(test_set, m)[scope] for m in members]
                    shares = [[c[i] / c[2] if c[2] else None for c in cells] for i in (0, 1)]
                    lines.append(
                        f"| {test_set} | {scope} | {', '.join(f'{c[0]}/{c[2]}' for c in cells)} "
                        f"| {_spread(shares[0])} | {', '.join(f'{c[1]}/{c[2]}' for c in cells)} "
                        f"| {_spread(shares[1])} |")
            lines.append("")
        return lines

    def _turn_line(self, decider: str, condition: str, lock: str) -> str:
        rows = [r for r in self.rows_of(TURN_SET, decider) if r["episode_id"] == condition
                and (r.get("repetition") or "0") == TURN_REPETITION]
        cells = [rows[0].get(c, "") for c in TURN_COLUMNS] if rows else ["(no row)"] + [""] * (
            len(TURN_COLUMNS) - 1)
        return f"| {decider} | {condition} | {lock} | " + " | ".join(cells) + " |"

    def turn_rows_table(self) -> list[str]:
        """Set A, conditions 32 and 33, repetition 0: each seed unlocked beside both locks."""
        lines = [f"## Conditions 32 and 33 of set A (repetition 0, {SIMULATOR})", "",
                 "The person turns towards the robot in both; set A has no noise, so the other "
                 "repetitions repeat these rows.", "",
                 "| decider | condition | lock | " + " | ".join(TURN_COLUMNS) + " |",
                 "|---|---|---|" + "---|" * len(TURN_COLUMNS)]
        lines += [self._turn_line(REFERENCE, c, "(rule)") for c in TURN_CONDITIONS]
        bases = sorted({variant_of(f)[0] for f in self.locked})
        for base in bases:
            variants = [(lock, f"{base}{suffix}") for suffix, lock in reversed(LOCK_SUFFIXES)
                        if f"{base}{suffix}" in self.families]
            seeds = sorted({_seed_of(m) for _, f in variants for m in self.families[f]},
                           key=lambda s: _seed_key(f"x{SEED_MARK}{s}"))
            for seed in seeds:
                for condition in TURN_CONDITIONS:
                    lines.append(self._turn_line(f"{base}{SEED_MARK}{seed}", condition, "off"))
                    lines += [self._turn_line(f"{f}{SEED_MARK}{seed}", condition, lock)
                              for lock, f in variants]
        return lines + [""]

    def render(self) -> str:
        """Return the whole Stage 2b report."""
        lines = (self.intro() + self.symptom_table() + self.gain_table()
                 + self.comparison_table() + self.lean_table() + self.turn_rows_table()
                 + self.helper.held_out_table())
        return "\n".join(lines) + "\n"


def render(rows: list[dict], analyze, cfg) -> str:
    """Return the Stage 2b report of the rows (analyze: the analysis module)."""
    return Stage2b(rows, analyze, cfg).render()
