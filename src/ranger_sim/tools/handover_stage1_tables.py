#!/usr/bin/env python3
"""
The Stage 1 tables and verdicts of analyze_handover_results.py --stage1 (simulator rows).

See docs/sim_handover_policy.md ("Evaluation, reporting and the verdict"). A
helper of the analysis script (it passes itself in as `analyze`), split out
to keep both files under 800 lines.

The rows are run_handover_sim_batch.py's (backend kinematic). A decider is
rule<version>, or a policy (the row's policy column, one per training seed;
the policy's line is the mean over its seeds with the minimum and maximum).
Per test set: outcomes and success on feasible episodes, the primary measure
(time_outside_70_sec over the hand-extends, feasible, delivered episodes),
every other locked metric, the facing-change episodes, the splits by the
occupied flag and by whether it agreed with the hand, and where the
deliveries happened (offer_bearing_deg; outside +-70 deg is out of view: the
primary measure counts the approach within view_radius only).

"The policy is meaningfully better than rule version N" holds only when, on
every test set: (1) over the hand-extends, feasible episodes both deliver,
paired by episode, the mean of time_outside_70_sec (policy minus rule) is at
most -PRIMARY_THRESHOLD_SEC for the mean over the seeds and for all seeds but
at most one; (2) the success rate on feasible episodes is not more than
SUCCESS_MARGIN below the rule's, likewise; (3) no policy episode is `stopped`
or has a violation above zero; (4) every other locked metric is listed with
its difference, and one worse by more than its threshold is named in the
claim. Every sentence says "in the kinematic simulator". Reads rows only.
"""

from collections import defaultdict
import statistics
from typing import NamedTuple, Optional

SIMULATOR = "in the kinematic simulator"
VIOLATION_COLUMNS = ("viol_contact_sec", "viol_stop_distance_sec", "viol_height_cap_sec",
                     "viol_release", "viol_tcp_contact_sec")
OUT_OF_VIEW_DEG = 70.0


def decider_of(row: dict) -> str:
    """Return the row's decider: its policy's name, else rule<version>."""
    return row["policy"] or f"rule{row['rule_version']}"


def is_policy(decider: str) -> bool:
    """Return whether a decider is a learned policy (not rule<version>)."""
    return not decider.startswith("rule")


def pair_key(row: dict) -> tuple:
    """Return the key that pairs one episode across deciders."""
    return (row["test_set"], row["episode_id"], row["seed"], row["repetition"], row["occupied"])


def agrees(row: dict) -> bool:
    """Whether the true flag agreed with the hand (occupied and no hand, or idle and a hand)."""
    return (row["occupied"] == "1") == (row["hand_extends"] == "0")


def _mean(values) -> Optional[float]:
    values = [v for v in values if v is not None]
    return statistics.fmean(values) if values else None


def _fmt(value: Optional[float], digits: int = 3) -> str:
    return "" if value is None else f"{value:.{digits}g}"


class Verdict(NamedTuple):
    """The verdict against one rule version: the sentence and its four rules per set."""

    version: str
    better: bool
    sentence: str
    lines: list


class Stage1:
    """The simulator rows of every decider and set, and the tables and verdicts of them."""

    def __init__(self, rows: list[dict], analyze, cfg) -> None:
        self.analyze, self.cfg = analyze, cfg
        self.rows = [r for r in rows if r.get("backend") == "kinematic"]
        self.sets = sorted({r["test_set"] for r in self.rows})
        deciders = sorted({decider_of(r) for r in self.rows})
        self.rules = [d for d in deciders if not is_policy(d)]
        self.policies = [d for d in deciders if is_policy(d)]
        self.by = defaultdict(list)
        for row in self.rows:
            self.by[(row["test_set"], decider_of(row))].append(row)

    # ---- per decider -------------------------------------------------------------------------
    def feasible(self, row: dict) -> bool:
        """Return the row's feasibility (its column; computed for an older row)."""
        if row.get("feasible", "") != "":
            return row["feasible"] == "1"
        return self.analyze.feasibility(self.analyze.condition_of_row(row), self.cfg).feasible

    def success_rate(self, rows: list[dict]) -> Optional[float]:
        """Return the success rate over the feasible rows."""
        feasible = [r for r in rows if self.feasible(r)]
        return sum(r["success"] == "1" for r in feasible) / len(feasible) if feasible else None

    def primary_rows(self, rows: list[dict]) -> list[dict]:
        """Return the hand-extends, feasible, delivered rows (the primary measure's)."""
        return [r for r in rows if r["hand_extends"] == "1" and self.feasible(r)
                and r["outcome"] in self.analyze.DELIVERED]

    def metric_mean(self, rows: list[dict], metric: str, scope: str) -> Optional[float]:
        """Return a locked metric's mean over the delivered rows of its scope."""
        mine = (self.primary_rows(rows) if scope == self.analyze.HAND_EXTENDS_SCOPE
                else [r for r in rows if r["outcome"] in self.analyze.DELIVERED])
        return _mean(self.analyze._value(r, metric) for r in mine)

    def paired_primary(self, policy_rows: list[dict], rule_rows: list[dict]) -> Optional[float]:
        """Return the mean paired difference of the primary measure (policy minus rule)."""
        mine = {pair_key(r): r for r in self.primary_rows(policy_rows)}
        theirs = {pair_key(r): r for r in self.primary_rows(rule_rows)}
        diffs = [float(mine[k]["time_outside_70_sec"]) - float(theirs[k]["time_outside_70_sec"])
                 for k in mine.keys() & theirs.keys()]
        return _mean(diffs)

    def _policy_values(self, test_set: str, value) -> list[Optional[float]]:
        return [value(self.by[(test_set, p)]) for p in self.policies]

    # ---- tables ------------------------------------------------------------------------------
    def _spread(self, values: list) -> str:
        known = [v for v in values if v is not None]
        if not known:
            return ""
        return f"{_fmt(statistics.fmean(known))} [{_fmt(min(known))}, {_fmt(max(known))}]"

    def outcome_table(self, test_set: str) -> list[str]:
        """Outcomes and success on feasible episodes per decider."""
        outcomes = self.analyze.OUTCOMES[:6]
        lines = [f"### Set {test_set}: outcomes", "",
                 "| decider | n | feasible | " + " | ".join(outcomes)
                 + " | success on feasible (Wilson 95 %) |", "|---" * (len(outcomes) + 4) + "|"]
        for decider in self.rules + self.policies:
            rows = self.by[(test_set, decider)]
            feasible = [r for r in rows if self.feasible(r)]
            counts = " | ".join(str(sum(r["outcome"] == o for r in rows)) for o in outcomes)
            k = sum(r["success"] == "1" for r in feasible)
            lines.append(f"| {decider} | {len(rows)} | {len(feasible)} | {counts} | "
                         f"{self.analyze._interval(k, len(feasible))} |")
        if self.policies:
            rates = self._policy_values(test_set, self.success_rate)
            lines.append(f"| **policy (mean [min, max] over {len(self.policies)} seeds)** | | | "
                         + " | " * (len(outcomes) - 1) + f" | {self._spread(rates)} |")
        return lines + [""]

    def metric_table(self, test_set: str) -> list[str]:
        """Every locked metric per decider; the policy as the mean over its seeds."""
        heads = self.rules + (["policy (mean [min, max])"] if self.policies else [])
        lines = [f"### Set {test_set}: the locked metrics", "",
                 "| metric | rows | threshold | " + " | ".join(heads) + " |",
                 "|---" * (len(heads) + 3) + "|"]
        for metric, threshold, unit, scope, _ in self.analyze.LOCKED:
            cells = [_fmt(self.metric_mean(self.by[(test_set, d)], metric, scope))
                     for d in self.rules]
            if self.policies:
                cells.append(self._spread(self._policy_values(
                    test_set, lambda rows, m=metric, s=scope: self.metric_mean(rows, m, s))))
            lines.append(f"| {self.analyze._label(metric, unit)} | {scope} | {threshold:g} | "
                         + " | ".join(cells) + " |")
        return lines + [""]

    def split_table(self, test_set: str) -> list[str]:
        """Success and the primary measure split by the flag and by the flag's agreement."""
        splits = (("idle", lambda r: r["occupied"] == "0"),
                  ("occupied", lambda r: r["occupied"] == "1"),
                  ("flag agrees with the hand", agrees),
                  ("flag disagrees", lambda r: not agrees(r)),
                  ("facing change", lambda r: float(r["facing_change_deg"]) != 0.0))
        heads = self.rules + (["policy"] if self.policies else [])
        lines = [f"### Set {test_set}: splits", "",
                 "Success on feasible episodes / primary measure (s) per split; the policy: "
                 "mean over seeds.", "", "| split | n | " + " | ".join(heads) + " |",
                 "|---" * (len(heads) + 2) + "|"]
        for name, keep in splits:
            cells, count = [], None
            for group in [[r] for r in self.rules] + ([self.policies] if self.policies else []):
                rates, primaries = [], []
                for decider in group:
                    mine = [r for r in self.by[(test_set, decider)] if keep(r)]
                    count = len(mine) if count is None else count
                    rates.append(self.success_rate(mine))
                    primaries.append(_mean(float(r["time_outside_70_sec"])
                                           for r in self.primary_rows(mine)))
                cells.append(f"{_fmt(_mean(rates))} / {_fmt(_mean(primaries))}")
            lines.append(f"| {name} | {count or 0} | " + " | ".join(cells) + " |")
        return lines + [""]

    def bearing_table(self, test_set: str) -> list[str]:
        """Where the deliveries happened: offer_bearing_deg (the primary's blind spot)."""
        lines = [f"### Set {test_set}: where the deliveries happened", "",
                 "offer_bearing_deg: the base's bearing seen from the person when WAIT begins. "
                 "The primary measure counts the approach within view_radius only, so a "
                 "delivery from outside +-70 deg can score near 0 s.", "",
                 "| decider | deliveries | mean abs bearing (deg) | outside +-70 deg |",
                 "|---|---|---|---|"]
        for decider in self.rules + self.policies:
            bearings = [abs(float(r["offer_bearing_deg"])) for r in self.by[(test_set, decider)]
                        if r["outcome"] in self.analyze.DELIVERED and r["offer_bearing_deg"]]
            share = (sum(b > OUT_OF_VIEW_DEG for b in bearings) / len(bearings)
                     if bearings else None)
            lines.append(f"| {decider} | {len(bearings)} | {_fmt(_mean(bearings))} | "
                         f"{_fmt(share)} |")
        return lines + [""]

    # ---- verdicts ----------------------------------------------------------------------------
    def _set_checks(self, test_set: str, rule: str) -> dict:
        rule_rows = self.by[(test_set, rule)]
        primary = [self.paired_primary(self.by[(test_set, p)], rule_rows) for p in self.policies]
        rule_rate = self.success_rate(rule_rows) or 0.0
        success = [(self.success_rate(self.by[(test_set, p)]) or 0.0) - rule_rate
                   for p in self.policies]
        unsafe = sum(r["outcome"] == "stopped" or any(
            float(r.get(c) or 0.0) > 0.0 for c in VIOLATION_COLUMNS)
            for p in self.policies for r in self.by[(test_set, p)])
        worse = []
        for metric, threshold, _, scope, better in self.analyze.LOCKED[1:]:
            mine = _mean(self._policy_values(test_set, lambda rows, m=metric, s=scope:
                                             self.metric_mean(rows, m, s)))
            theirs = self.metric_mean(rule_rows, metric, scope)
            if mine is not None and theirs is not None and (mine - theirs) * better < -threshold:
                worse.append((metric, mine - theirs))
        return {"primary": primary, "success": success, "unsafe": unsafe, "worse": worse}

    def verdict(self, rule: str) -> Verdict:
        """Return the verdict of the policy against `rule` on every test set."""
        a = self.analyze
        quorum = max(1, len(self.policies) - 1)
        lines, holds, worse_all, gains = [], True, {}, []
        for test_set in self.sets:
            c = self._set_checks(test_set, rule)
            primary = [p for p in c["primary"] if p is not None]
            mean_primary = _mean(primary)
            ok1 = (mean_primary is not None and mean_primary <= -a.PRIMARY_THRESHOLD_SEC
                   and sum(p <= -a.PRIMARY_THRESHOLD_SEC for p in primary) >= quorum)
            mean_success = _mean(c["success"])
            ok2 = (mean_success is not None and mean_success >= -a.SUCCESS_MARGIN
                   and sum(s >= -a.SUCCESS_MARGIN for s in c["success"]) >= quorum)
            ok3 = c["unsafe"] == 0
            holds &= ok1 and ok2 and ok3
            gains.append(mean_primary)
            worse_all.update({m: d for m, d in c["worse"]})
            seeds_primary = ", ".join(_fmt(p) for p in c["primary"])
            lines.append(f"| {test_set} | {_fmt(mean_primary)} [{seeds_primary}] | "
                         f"{'yes' if ok1 else 'no'} "
                         f"| {_fmt(mean_success)} [{', '.join(_fmt(s) for s in c['success'])}] | "
                         f"{'yes' if ok2 else 'no'} | {c['unsafe']} | "
                         f"{', '.join(f'{m} {d:+.3g}' for m, d in c['worse']) or 'none'} |")
        version = rule[len("rule"):]
        if holds:
            gain = max(abs(g) for g in gains if g is not None)
            sentence = (f"{SIMULATOR.capitalize()}, the policy is meaningfully better than rule "
                        f"version {version}: in view by up to {gain:.3g} s")
            sentence += "".join(f", worse in {m} by {abs(d):.3g}" for m, d in worse_all.items())
        else:
            sentence = (f"{SIMULATOR.capitalize()}, the policy is not meaningfully better than "
                        f"rule version {version} (paired primary difference per set: "
                        + ", ".join(_fmt(g) for g in gains) + " s)")
        return Verdict(version, holds, sentence + ".", lines)

    def verdict_section(self) -> list[str]:
        """Return the verdict of the policy against every rule version."""
        if not self.policies:
            return []
        verdicts = [self.verdict(rule) for rule in self.rules]
        lines = ["## Verdicts", "",
                 f"Policy: {len(self.policies)} seeds ({', '.join(self.policies)}). Rule 1: the "
                 "paired primary difference (policy minus rule, hand-extends feasible episodes "
                 "both deliver) at most "
                 f"-{self.analyze.PRIMARY_THRESHOLD_SEC:g} s; rule 2: success on feasible "
                 f"episodes at most {self.analyze.SUCCESS_MARGIN:g} below; both for the mean "
                 "over the seeds and all seeds but at most one; rule 3: no stopped episode and "
                 "no violation; rule 4: worse locked metrics are named.", ""]
        for v in verdicts:
            lines += [f"### Against rule version {v.version}", "", f"**{v.sentence}**", "",
                      "| set | primary diff (s): mean [seeds] | rule 1 | success diff: mean "
                      "[seeds] | rule 2 | unsafe episodes | worse metrics |",
                      "|---|---|---|---|---|---|---|", *v.lines, ""]
        better = {v.version for v in verdicts if v.better}
        if "2" in better:
            for v in verdicts:
                if not v.better and v.version in ("3", "4"):
                    lines.append(f"**The policy matches rule version {v.version}; learning adds "
                                 f"nothing over that rule {SIMULATOR}.**")
            lines.append("")
        return lines

    def render(self) -> str:
        """Return the whole Stage 1 report."""
        lines = ["# Stage 1: rule versions and the learned policy, " + SIMULATOR, "",
                 f"{len(self.rows)} simulator rows; sets {', '.join(self.sets)}; deciders "
                 f"{', '.join(self.rules + self.policies)}. Every number is {SIMULATOR}; "
                 "nothing here is a Gazebo or real-robot result.", ""]
        for test_set in self.sets:
            lines += (self.outcome_table(test_set) + self.metric_table(test_set)
                      + self.split_table(test_set) + self.bearing_table(test_set))
        lines += self.analyze.locked_table([]) + self.verdict_section()
        return "\n".join(lines) + "\n"


def render(rows: list[dict], analyze, cfg) -> str:
    """Return the Stage 1 report of the rows (analyze: the analysis module)."""
    if not any(r.get("backend") == "kinematic" for r in rows):
        raise ValueError("no simulator rows (backend kinematic) for --stage1")
    return Stage1(analyze.final_rows(rows), analyze, cfg).render()
