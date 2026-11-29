#!/usr/bin/env python3
"""
The Stage 1 and 1b tables and verdicts of analyze_handover_results.py (simulator rows).

See docs/sim_handover_policy.md ("Evaluation, reporting and the verdict" and
"Stage 1b"). A helper of the analysis script (it passes itself in as
`analyze`), split out to keep both files under 800 lines.

The rows are run_handover_sim_batch.py's (backend kinematic). A decider is
rule<version>, or a policy (the row's policy column, one per training seed).
Policies form families by the text before `_seed` (stage1_seed0 and
stage1_seed1 are the family stage1; a name without `_seed`, as Stage 1's
seed0, is the family "policy"); a family's line is the mean over its seeds
with the minimum and maximum. Per test set: outcomes and success on feasible
episodes, the primary measure (over the hand-extends, feasible, delivered
episodes), every other locked metric, the facing-change episodes, the splits
by the occupied flag and by whether it agreed with the hand, and where the
deliveries happened (offer_bearing_deg: outside +-70 deg is out of view).

Two protocols (Protocol): `stage1` (--stage1, Stage 1's unchanged) and
`stage1b` (--stage1b, locked on 2026-11-28). "The policy is meaningfully
better than rule version N" holds only when, on every set of the verdict:
(1) over the hand-extends, feasible episodes both deliver, paired by
episode, the mean of the primary (policy minus rule) is at most
-PRIMARY_THRESHOLD_SEC for the mean over the seeds and for all seeds but at
most one; (2) the success rate on feasible episodes is not more than
SUCCESS_MARGIN below the rule's, likewise; (3) stage1: no policy episode is
`stopped` or has a violation above zero; stage1b: the number of `stopped`
episodes is not above rule version 2's on the set, likewise (no rule version
2 rows, or a seed with another number of rows on the set: not better; a
seed without a paired primary or a success rate fails rules 1 and 2; a set
of the verdict without rows: not better); (4)
every other locked metric is listed with its
difference, and one worse by more than its threshold is named in the claim
(stage1b also the offer share, threshold OFFER_SHARE_THRESHOLD, and the
violation episodes, threshold 0). stage1: primary time_outside_70_sec, every
set in the verdict. stage1b: primary delivery_outside_70_sec, sets A and B in
the verdict; A_stress is reported only. Every sentence says "in the
kinematic simulator". Reads rows only.
"""

from collections import defaultdict
import statistics
from typing import NamedTuple, Optional

SIMULATOR = "in the kinematic simulator"
VIOLATION_COLUMNS = ("viol_contact_sec", "viol_stop_distance_sec", "viol_height_cap_sec",
                     "viol_release", "viol_tcp_contact_sec")
OUT_OF_VIEW_DEG = 70.0
STRESS_NOTE = "stress set: not in the verdict"
STOPS_REFERENCE = "rule2"  # stage1b's rule 3 compares with rule version 2, whatever N
DEFAULT_FAMILY = "policy"
OFFER_SHARE = "offer share"
VIOLATION_EPISODES = "violation episodes"


class Protocol(NamedTuple):
    """How the verdict is taken: the locked rows (the first is the primary), sets, rules."""

    name: str
    locked: tuple
    primary: str
    verdict_sets: Optional[tuple]  # None: every set
    relative_stops: bool  # rule 3 against rule version 2's stops (else none at all)
    offer_share: bool  # rule 4 also names the offer share and the violation episodes


def protocol(analyze, name: str) -> Protocol:
    """Return the protocol `stage1` or `stage1b` of the analysis module's constants."""
    if name == "stage1":
        return Protocol(name, analyze.LOCKED, analyze.PRIMARY_METRIC, None, False, False)
    if name == "stage1b":
        return Protocol(name, analyze.LOCKED_1B, analyze.PRIMARY_1B_METRIC, ("A", "B"), True,
                        True)
    raise ValueError(f"unknown protocol '{name}': stage1 or stage1b")


def decider_of(row: dict) -> str:
    """Return the row's decider: its policy's name, else rule<version>."""
    return row["policy"] or f"rule{row['rule_version']}"


def is_policy(decider: str) -> bool:
    """Return whether a decider is a learned policy (not rule<version>)."""
    return not decider.startswith("rule")


def family_of(decider: str) -> str:
    """Return a policy's family: the text before `_seed`, else DEFAULT_FAMILY."""
    index = decider.find("_seed")
    return decider[:index] if index > 0 else DEFAULT_FAMILY


def family_title(family: str) -> str:
    """Return how a sentence names the family: the policy, the Stage 1b policy, ..."""
    if family == DEFAULT_FAMILY:
        return "the policy"
    if family.startswith("stage"):
        return f"the Stage {family[len('stage'):]} policy"
    return f"the {family} policy"


def _capital(text: str) -> str:
    return text[0].upper() + text[1:]


def pair_key(row: dict) -> tuple:
    """Return the key that pairs one episode across deciders."""
    return (row["test_set"], row["episode_id"], row["seed"], row["repetition"], row["occupied"])


def agrees(row: dict) -> bool:
    """Whether the true flag agreed with the hand (occupied and no hand, or idle and a hand)."""
    return (row["occupied"] == "1") == (row["hand_extends"] == "0")


def violated(row: dict) -> bool:
    """Whether any violation column of the row is above zero."""
    return any(float(row.get(c) or 0.0) > 0.0 for c in VIOLATION_COLUMNS)


def _num(row: dict, key: str) -> Optional[float]:
    value = row.get(key)
    return None if value in (None, "") else float(value)


def _mean(values) -> Optional[float]:
    values = [v for v in values if v is not None]
    return statistics.fmean(values) if values else None


def _fmt(value: Optional[float], digits: int = 3) -> str:
    return "" if value is None else f"{value:.{digits}g}"


def _yes(ok: bool) -> str:
    return "yes" if ok else "no"


class Verdict(NamedTuple):
    """The verdict against one rule version: the sentence and its four rules per set."""

    version: str
    better: bool
    sentence: str
    lines: list


class Stage1:
    """The simulator rows of every decider and set, and the tables and verdicts of them."""

    def __init__(self, rows: list[dict], analyze, cfg, proto: Optional[Protocol] = None,
                 backend: str = "kinematic") -> None:
        self.analyze, self.cfg = analyze, cfg
        self.proto = proto or protocol(analyze, "stage1")
        self.rows = [r for r in rows if r.get("backend") == backend]
        self.sets = sorted({r["test_set"] for r in self.rows})
        deciders = sorted({decider_of(r) for r in self.rows})
        self.rules = [d for d in deciders if not is_policy(d)]
        self.policies = [d for d in deciders if is_policy(d)]
        self.families: dict[str, list[str]] = {}
        for decider in self.policies:
            self.families.setdefault(family_of(decider), []).append(decider)
        self.by = defaultdict(list)
        for row in self.rows:
            self.by[(row["test_set"], decider_of(row))].append(row)

    @property
    def is_1b(self) -> bool:
        """Whether the protocol is Stage 1b's."""
        return self.proto.name == "stage1b"

    def in_verdict(self, test_set: str) -> bool:
        """Whether a set counts in the verdict."""
        return self.proto.verdict_sets is None or test_set in self.proto.verdict_sets

    def _title(self, test_set: str) -> str:
        return test_set if self.in_verdict(test_set) else f"{test_set} ({STRESS_NOTE})"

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
        metric = self.proto.primary
        mine = {pair_key(r): r for r in self.primary_rows(policy_rows)}
        theirs = {pair_key(r): r for r in self.primary_rows(rule_rows)}
        diffs = [_num(mine[k], metric) - _num(theirs[k], metric)
                 for k in mine.keys() & theirs.keys()
                 if _num(mine[k], metric) is not None and _num(theirs[k], metric) is not None]
        return _mean(diffs)

    def offer_share(self, rows: list[dict]) -> Optional[float]:
        """Return the share of deliveries whose offer_bearing_deg is outside +-70 deg."""
        bearings = self._bearings(rows)
        return sum(b > OUT_OF_VIEW_DEG for b in bearings) / len(bearings) if bearings else None

    def _bearings(self, rows: list[dict]) -> list[float]:
        return [abs(float(r["offer_bearing_deg"])) for r in rows
                if r["outcome"] in self.analyze.DELIVERED and r["offer_bearing_deg"]]

    def _values(self, test_set: str, members: list[str], value) -> list[Optional[float]]:
        return [value(self.by[(test_set, p)]) for p in members]

    # ---- tables ------------------------------------------------------------------------------
    def _spread(self, values: list) -> str:
        known = [v for v in values if v is not None]
        if not known:
            return ""
        return f"{_fmt(statistics.fmean(known))} [{_fmt(min(known))}, {_fmt(max(known))}]"

    def outcome_table(self, test_set: str) -> list[str]:
        """Outcomes and success on feasible episodes per decider (stage1b: violations too)."""
        outcomes = self.analyze.OUTCOMES[:6]
        heads = list(outcomes) + (["violations"] if self.is_1b else [])
        lines = [f"### Set {self._title(test_set)}: outcomes", "",
                 "| decider | n | feasible | " + " | ".join(heads)
                 + " | success on feasible (Wilson 95 %) |", "|---" * (len(heads) + 4) + "|"]
        for decider in self.rules + self.policies:
            rows = self.by[(test_set, decider)]
            feasible = [r for r in rows if self.feasible(r)]
            counts = [str(sum(r["outcome"] == o for r in rows)) for o in outcomes]
            if self.is_1b:
                counts.append(str(sum(violated(r) for r in rows)))
            k = sum(r["success"] == "1" for r in feasible)
            lines.append(f"| {decider} | {len(rows)} | {len(feasible)} | {' | '.join(counts)} | "
                         f"{self.analyze._interval(k, len(feasible))} |")
        for family, members in self.families.items():
            rates = self._values(test_set, members, self.success_rate)
            lines.append(f"| **{family} (mean [min, max] over {len(members)} seeds)** | | | "
                         + " | " * (len(heads) - 1) + f" | {self._spread(rates)} |")
        return lines + [""]

    def metric_table(self, test_set: str) -> list[str]:
        """Every locked metric per decider; a policy family as the mean over its seeds."""
        heads = self.rules + [f"{family} (mean [min, max])" for family in self.families]
        lines = [f"### Set {self._title(test_set)}: the locked metrics", "",
                 "| metric | rows | threshold | " + " | ".join(heads) + " |",
                 "|---" * (len(heads) + 3) + "|"]
        for metric, threshold, unit, scope, _ in self.proto.locked:
            cells = [_fmt(self.metric_mean(self.by[(test_set, d)], metric, scope))
                     for d in self.rules]
            for members in self.families.values():
                cells.append(self._spread(self._values(
                    test_set, members,
                    lambda rows, m=metric, s=scope: self.metric_mean(rows, m, s))))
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
        heads = self.rules + list(self.families)
        who = ("each policy family: mean over its seeds" if self.is_1b
               else "the policy: mean over seeds")
        lines = [f"### Set {self._title(test_set)}: splits", "",
                 f"Success on feasible episodes / primary measure (s) per split; {who}.", "",
                 "| split | n | " + " | ".join(heads) + " |", "|---" * (len(heads) + 2) + "|"]
        groups = [[r] for r in self.rules] + list(self.families.values())
        for name, keep in splits:
            cells, count = [], None
            for group in groups:
                rates, primaries = [], []
                for decider in group:
                    mine = [r for r in self.by[(test_set, decider)] if keep(r)]
                    count = len(mine) if count is None else count
                    rates.append(self.success_rate(mine))
                    primaries.append(_mean(_num(r, self.proto.primary)
                                           for r in self.primary_rows(mine)))
                cells.append(f"{_fmt(_mean(rates))} / {_fmt(_mean(primaries))}")
            lines.append(f"| {name} | {count or 0} | " + " | ".join(cells) + " |")
        return lines + [""]

    def bearing_table(self, test_set: str) -> list[str]:
        """Where the deliveries happened: offer_bearing_deg."""
        note = ("The delivery measure counts every tick from the first pose within 2 m to "
                "the release, so a delivery from outside +-70 deg adds to it."
                if self.is_1b else
                "The primary measure counts the approach within view_radius only, so a "
                "delivery from outside +-70 deg can score near 0 s.")
        lines = [f"### Set {self._title(test_set)}: where the deliveries happened", "",
                 "offer_bearing_deg: the base's bearing seen from the person when WAIT begins. "
                 + note, "",
                 "| decider | deliveries | mean abs bearing (deg) | outside +-70 deg |",
                 "|---|---|---|---|"]
        for decider in self.rules + self.policies:
            rows = self.by[(test_set, decider)]
            bearings = self._bearings(rows)
            lines.append(f"| {decider} | {len(bearings)} | {_fmt(_mean(bearings))} | "
                         f"{_fmt(self.offer_share(rows))} |")
        return lines + [""]

    # ---- verdicts ----------------------------------------------------------------------------
    def _worse(self, test_set: str, rule_rows: list[dict], members: list[str]) -> list:
        worse = []
        for metric, threshold, _, scope, better in self.proto.locked[1:]:
            mine = _mean(self._values(test_set, members, lambda rows, m=metric, s=scope:
                                      self.metric_mean(rows, m, s)))
            theirs = self.metric_mean(rule_rows, metric, scope)
            if mine is not None and theirs is not None and (mine - theirs) * better < -threshold:
                worse.append((metric, mine - theirs))
        if self.proto.offer_share:
            for name, value, threshold in (
                    (OFFER_SHARE, self.offer_share, self.analyze.OFFER_SHARE_THRESHOLD),
                    (VIOLATION_EPISODES, lambda rows: sum(violated(r) for r in rows), 0.0)):
                mine = _mean(self._values(test_set, members, value))
                theirs = value(rule_rows)
                if mine is not None and theirs is not None and mine - theirs > threshold:
                    worse.append((name, mine - theirs))
        return worse

    def _set_checks(self, test_set: str, rule: str, members: list[str]) -> dict:
        rule_rows = self.by[(test_set, rule)]
        primary = [self.paired_primary(self.by[(test_set, p)], rule_rows) for p in members]
        success = [self._success_difference(self.by[(test_set, p)], rule_rows) for p in members]
        unsafe = sum(r["outcome"] == "stopped" or violated(r)
                     for p in members for r in self.by[(test_set, p)])
        stops = [sum(r["outcome"] == "stopped" for r in self.by[(test_set, p)]) for p in members]
        reference_rows = self.by.get((test_set, STOPS_REFERENCE)) or []
        reference = (sum(r["outcome"] == "stopped" for r in reference_rows)
                     if reference_rows else None)
        # Raw counts compare only over the same episodes: a cut batch has fewer stops.
        same_rows = all(len(self.by[(test_set, p)]) == len(reference_rows) for p in members)
        return {"primary": primary, "success": success, "unsafe": unsafe, "stops": stops,
                "reference": reference, "same_rows": same_rows,
                "worse": self._worse(test_set, rule_rows, members)}

    def _success_difference(self, rows: list[dict], rule_rows: list[dict]) -> Optional[float]:
        """Return the success rate difference (policy minus rule); None when either has none."""
        mine, theirs = self.success_rate(rows), self.success_rate(rule_rows)
        if self.is_1b and (mine is None or theirs is None):
            return None
        return (mine or 0.0) - (theirs or 0.0)  # Stage 1's protocol, unchanged

    def _rule_3(self, c: dict, quorum: int) -> bool:
        if not self.proto.relative_stops:
            return c["unsafe"] == 0
        if c["reference"] is None or not c["stops"] or not c["same_rows"]:
            return False
        stops = c["stops"]
        return (_mean(stops) <= c["reference"]
                and sum(s <= c["reference"] for s in stops) >= quorum)

    def _set_line(self, test_set: str, c: dict, oks: tuple, mean_primary, mean_success) -> str:
        seeds_primary = ", ".join(_fmt(p) for p in c["primary"])
        worse = ", ".join(f"{m} {d:+.3g}" for m, d in c["worse"]) or "none"
        if self.proto.relative_stops:
            reference = "none" if c["reference"] is None else str(c["reference"])
            safety = f"{', '.join(map(str, c['stops']))} / {reference} | {_yes(oks[2])}"
        else:
            safety = str(c["unsafe"])
        return (f"| {test_set} | {_fmt(mean_primary)} [{seeds_primary}] | {_yes(oks[0])} "
                f"| {_fmt(mean_success)} [{', '.join(_fmt(s) for s in c['success'])}] | "
                f"{_yes(oks[1])} | {safety} | {worse} |")

    def verdict(self, rule: str, family: str = DEFAULT_FAMILY) -> Verdict:
        """Return the verdict of a policy family against `rule` on every set of the verdict."""
        a, members = self.analyze, self.families.get(family, [])
        quorum = max(1, len(members) - 1)
        lines, holds, worse_all, gains, failed = [], True, {}, [], []
        for test_set in self.proto.verdict_sets or ():
            if test_set not in self.sets:  # a verdict on fewer sets than the protocol's
                holds = False
                failed.append(f"set {test_set} (no rows)")
        for test_set in [s for s in self.sets if self.in_verdict(s)]:
            c = self._set_checks(test_set, rule, members)
            mean_primary = _mean(c["primary"])  # a seed without a value counts as failing
            ok1 = (mean_primary is not None and mean_primary <= -a.PRIMARY_THRESHOLD_SEC
                   and sum(p is not None and p <= -a.PRIMARY_THRESHOLD_SEC
                           for p in c["primary"]) >= quorum)
            mean_success = _mean(c["success"])
            ok2 = (mean_success is not None and mean_success >= -a.SUCCESS_MARGIN
                   and sum(s is not None and s >= -a.SUCCESS_MARGIN
                           for s in c["success"]) >= quorum)
            ok3 = self._rule_3(c, quorum)
            holds &= ok1 and ok2 and ok3
            gains.append(mean_primary)
            for metric, difference in c["worse"]:  # the largest worsening over the sets
                if metric not in worse_all or abs(difference) > abs(worse_all[metric]):
                    worse_all[metric] = difference
            for number, ok in ((1, ok1), (2, ok2), (3, ok3)):
                if not ok:
                    failed.append(f"rule {number} on {test_set}{self._why(number, c)}")
            lines.append(self._set_line(test_set, c, (ok1, ok2, ok3), mean_primary,
                                        mean_success))
        version = rule[len("rule"):]
        sentence = self._sentence(family, version, holds, gains, worse_all, failed)
        return Verdict(version, holds, sentence, lines)

    def _why(self, number: int, c: dict) -> str:
        if number != 3 or not self.is_1b:
            return ""
        if c["reference"] is None:
            return " (no rule version 2 rows)"
        return "" if c["same_rows"] else " (row counts differ)"

    def _sentence(self, family, version, holds, gains, worse_all, failed) -> str:
        title = family_title(family)
        if holds:
            gain = max(abs(g) for g in gains if g is not None)
            sentence = (f"{SIMULATOR.capitalize()}, {title} is meaningfully better than rule "
                        f"version {version}: in view by up to {gain:.3g} s")
            sentence += "".join(f", worse in {m} by {abs(d):.3g}" for m, d in worse_all.items())
            return sentence + "."
        sentence = (f"{SIMULATOR.capitalize()}, {title} is not meaningfully better than rule "
                    f"version {version} (paired primary difference per set: "
                    + ", ".join(_fmt(g) for g in gains) + " s")
        if self.is_1b:
            sentence += "; failed: " + ", ".join(failed)
        return sentence + ")."

    def _verdict_intro(self) -> list[str]:
        a = self.analyze
        if not self.is_1b:
            return [f"Policy: {len(self.policies)} seeds ({', '.join(self.policies)}). Rule 1: "
                    "the paired primary difference (policy minus rule, hand-extends feasible "
                    "episodes both deliver) at most "
                    f"-{a.PRIMARY_THRESHOLD_SEC:g} s; rule 2: success on feasible "
                    f"episodes at most {a.SUCCESS_MARGIN:g} below; both for the mean "
                    "over the seeds and all seeds but at most one; rule 3: no stopped episode "
                    "and no violation; rule 4: worse locked metrics are named.", ""]
        families = "; ".join(f"{family}: {len(m)} seeds ({', '.join(m)})"
                             for family, m in self.families.items())
        return [f"Policies: {families}. Rule 1: the paired difference of "
                f"`{self.proto.primary}` (policy minus rule, hand-extends feasible episodes "
                f"both deliver) at most -{a.PRIMARY_THRESHOLD_SEC:g} s; rule 2: success on "
                f"feasible episodes at most {a.SUCCESS_MARGIN:g} below; rule 3: no more "
                "`stopped` episodes than rule version 2 on the set (the stopped column: the "
                "seeds' counts / rule version 2's); all three for the mean over the seeds and "
                "all seeds but at most one; rule 4: worse locked metrics, the offer share "
                f"(threshold {a.OFFER_SHARE_THRESHOLD:g}) and the violation episodes "
                "(threshold 0) are named. Sets in the verdict: "
                f"{', '.join(self.proto.verdict_sets)}; any other set is reported only.", ""]

    def _family_block(self, family: str) -> list[str]:
        verdicts = [self.verdict(rule, family) for rule in self.rules]
        title = _capital(family_title(family))
        stops = ("stopped: seeds / rule 2 | rule 3" if self.proto.relative_stops
                 else "unsafe episodes")
        lines = []
        for v in verdicts:
            heading = (f"Against rule version {v.version}" if family == DEFAULT_FAMILY
                       else f"{title}: against rule version {v.version}")
            lines += [f"### {heading}", "", f"**{v.sentence}**", "",
                      "| set | primary diff (s): mean [seeds] | rule 1 | success diff: mean "
                      f"[seeds] | rule 2 | {stops} | worse metrics |",
                      "|---" * (8 if self.proto.relative_stops else 7) + "|", *v.lines, ""]
        if "2" in {v.version for v in verdicts if v.better}:
            for v in verdicts:
                if not v.better and v.version in ("3", "4"):
                    lines.append(f"**{title} matches rule version {v.version}; learning adds "
                                 f"nothing over that rule {SIMULATOR}.**")
            lines.append("")
        return lines

    def verdict_section(self) -> list[str]:
        """Return the verdict of every policy family against every rule version."""
        if not self.policies:
            return []
        lines = ["## Verdicts", "", *self._verdict_intro()]
        for family in self.families:
            lines += self._family_block(family)
        return lines

    def render(self) -> str:
        """Return the whole Stage 1 (or 1b) report."""
        heading = ("# Stage 1b: rule versions and the learned policies, " if self.is_1b
                   else "# Stage 1: rule versions and the learned policy, ")
        lines = [heading + SIMULATOR, "",
                 f"{len(self.rows)} simulator rows; sets {', '.join(self.sets)}; deciders "
                 f"{', '.join(self.rules + self.policies)}. Every number is {SIMULATOR}; "
                 "nothing here is a Gazebo or real-robot result.", ""]
        for test_set in self.sets:
            lines += (self.outcome_table(test_set) + self.metric_table(test_set)
                      + self.split_table(test_set) + self.bearing_table(test_set))
        lines += self.analyze.locked_table([], self.is_1b) + self.verdict_section()
        return "\n".join(lines) + "\n"


def render(rows: list[dict], analyze, cfg, protocol_name: str = "stage1") -> str:
    """Return the Stage 1 (or 1b) report of the rows (analyze: the analysis module)."""
    if not any(r.get("backend") == "kinematic" for r in rows):
        raise ValueError(f"no simulator rows (backend kinematic) for --{protocol_name}")
    return Stage1(analyze.final_rows(rows), analyze, cfg,
                  protocol(analyze, protocol_name)).render()
