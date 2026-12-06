"""
Unit tests for tools/run_handover_sim_batch.py (kinematic simulator only, no ROS graph).

The batch builds the Gazebo batch's episodes (the same seeds and settings),
plays them in handover_episode.py and writes the recorder's rows.
"""

import csv
import hashlib
import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest

PKG = Path(__file__).resolve().parents[1]


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


simbatch = _load("run_handover_sim_batch", PKG / "tools" / "run_handover_sim_batch.py")
batch, sim = simbatch.batch, simbatch.sim
CFG = sim.core.default_config()
PLACE_CONDITION = 2  # set A: facing 0, left hand, no hand, a table standoff (set_down)
# Set A: facing 60, left hand, extends, delay [0.5, 1.0] s; with the OFFER bias weights the
# hand is not yet out at the first waiting decision (in condition 4 it already is).
OFFER_CONDITION = 16


def _rows(path):
    with (path / "episodes.csv").open(newline="") as handle:
        return list(csv.DictReader(handle))


def test_the_baseline_set_has_the_gazebo_seeds_and_settings():
    specs = simbatch.select_specs("baseline", "rule2", [0, 2], seed=0)

    assert len(specs) == 68
    first, last = specs[0], specs[-1]
    assert first.seed == batch.episode_seed(0, 0, 0) and first.info.rule_version == 2
    assert last.seed == batch.episode_seed(0, 33, 2) and last.info.repetition == 2
    assert last.settings.facing_change == pytest.approx(batch.FACING_CHANGE_RAD)
    assert first.settings.reaction_delay == (0.5, 1.0)


@pytest.mark.parametrize("name, version", [("rule1", 1), ("rule2", 2)])
def test_a_rule_name_gives_its_version(name, version):
    decisions = simbatch.decisions_factory(name)(CFG)

    assert simbatch.RULE_VERSION_OF[name] == version
    assert hasattr(decisions, "choose_standoff")


def test_an_unknown_decider_is_refused():
    with pytest.raises(ValueError, match="rule9"):
        simbatch.decisions_factory("rule9")


def test_main_writes_the_rows_of_the_selected_episodes(tmp_path):
    out = tmp_path / "sim"

    code = simbatch.main(["--set", "baseline", "--decisions", "rule2", "--repetitions", "0",
                          "--only", "4", "28", "--out", str(out)])

    assert code == 0
    rows = _rows(out)
    assert [(r["episode_id"], r["outcome"]) for r in rows] == [("4", "handover"),
                                                               ("28", "handover")]
    assert tuple(rows[0]) == simbatch.metrics_model.COLUMNS


def test_parallel_jobs_give_the_rows_of_one_job(tmp_path):
    args = ["--set", "baseline", "--decisions", "rule1", "--repetitions", "1", "--only", "2", "9"]

    simbatch.main([*args, "--out", str(tmp_path / "one")])
    simbatch.main([*args, "--jobs", "2", "--out", str(tmp_path / "two")])

    assert _rows(tmp_path / "one") == _rows(tmp_path / "two")


def test_an_existing_results_file_is_refused(tmp_path):
    args = ["--set", "baseline", "--decisions", "rule2", "--only", "4", "--out", str(tmp_path)]
    simbatch.main(args)

    with pytest.raises(SystemExit, match="exists"):
        simbatch.main(args)


# ---- the test sets and the policy decider (Stage 1, Task 10) ------------------------------


def test_set_a_plays_each_condition_with_the_flag_that_agrees_with_the_hand():
    # Changed by design in Stage 1b: set A was every condition idle and occupied (204).
    specs = simbatch.select_specs("A", "rule4")

    assert len(specs) == 102
    assert all(s.settings.occupied == (not s.settings.hand_extends) for s in specs)
    assert {s.info.test_set for s in specs} == {"A"}
    assert {s.info.rule_version for s in specs} == {4}
    assert not any(s.settings.extend_from_occupied for s in specs)  # the hand: the condition
    assert all(s.occupied_error_prob == 0.0 for s in specs)  # no misreading


def test_the_stress_set_has_the_disagreeing_flags_paired_one_to_one_with_set_a():
    agreeing = simbatch.select_specs("A", "rule2")
    stress = simbatch.select_specs("A_stress", "rule2")

    assert len(stress) == 102
    assert all(s.settings.occupied == s.settings.hand_extends for s in stress)
    assert {s.info.test_set for s in stress} == {"A_stress"}

    def key(spec):
        return spec.info.episode_id, spec.seed, spec.info.repetition

    assert [key(s) for s in stress] == [key(s) for s in agreeing]


def test_set_b_is_unchanged():
    specs = simbatch.select_specs("B", "rule2")

    assert [s.seed for s in specs] == [s.seed for s in simbatch.envs.test_set_b()]
    assert len(specs) == 1000


def test_a_label_names_a_policys_rows(tmp_path):
    weights = tmp_path / "seed0" / "policy.npz"
    weights.parent.mkdir()
    simbatch.policy.save_weights(weights, simbatch.policy.random_weights(0), {})

    simbatch.main(["--set", "A", "--decisions", f"policy:{weights}", "--only", "4",
                   "--label", "stage1b_seed0", "--out", str(tmp_path / "out")])

    assert {r["policy"] for r in _rows(tmp_path / "out")} == {"stage1b_seed0"}


@pytest.mark.parametrize("decider, label", [("rule2", "stage1b_seed0"),
                                            ("policy:x.npz", "rule2_copy"),
                                            ("policy:x.npz", "")])
def test_a_label_is_refused_for_a_rule_or_a_rule_like_name(decider, label):
    with pytest.raises(ValueError, match="label"):
        simbatch.row_label(decider, label)


def test_set_b_is_the_environments_fixed_set_with_the_policys_name(tmp_path):
    weights = tmp_path / "seed3" / "policy.npz"
    weights.parent.mkdir()
    simbatch.policy.save_weights(weights, simbatch.policy.random_weights(3), {})

    specs = simbatch.select_specs("B", f"policy:{weights}", only=[0, 1, 2])

    assert [s.seed for s in specs] == [3000000, 3000001, 3000002]
    assert {(s.info.policy, s.info.rule_version, s.info.test_set) for s in specs} == {
        ("seed3", 2, "B")}


def test_a_policy_plays_and_names_its_rows(tmp_path):
    weights = tmp_path / "random.npz"
    simbatch.policy.save_weights(weights, simbatch.policy.random_weights(1), {})

    simbatch.main(["--set", "A", "--decisions", f"policy:{weights}", "--only", "4",
                   "--out", str(tmp_path / "out")])

    rows = _rows(tmp_path / "out")
    # Changed by design in Stage 1b: 3 repetitions with the flag that agrees (was x 2 flags).
    assert len(rows) == 3
    assert {r["policy"] for r in rows} == {"random"} and {r["backend"] for r in rows} == {
        "kinematic"}
    assert {(r["hand_extends"], r["occupied"]) for r in rows} == {("1", "0")}


# ---- Stage 2b: the offer lock ------------------------------------------------------------


def _weights_file(tmp_path, name="seed0/policy.npz", preferred=None):
    """Save synthetic weights (random, or biased to `preferred`): never a trained policy."""
    weights = simbatch.policy.random_weights(0)
    if preferred is not None:
        weights["action_w"] = np.zeros_like(weights["action_w"])
        weights["action_b"] = np.zeros_like(weights["action_b"])
        weights["action_b"][preferred] = 10.0
    path = tmp_path / name
    path.parent.mkdir(parents=True, exist_ok=True)
    simbatch.policy.save_weights(path, weights, {})
    return path


def _run(tmp_path, out, weights, *options):
    simbatch.main(["--set", "A", "--decisions", f"policy:{weights}", *options,
                   "--out", str(tmp_path / out)])
    return _rows(tmp_path / out)


def _run_json(path):
    return json.loads((path / "run.json").read_text())


def test_a_lock_on_a_rule_is_refused():
    with pytest.raises(ValueError, match="rule2"):
        simbatch.check_lock("rule2", None, "hand")
    with pytest.raises(ValueError, match="rule2"):
        simbatch.decisions_factory("rule2", "hand")


@pytest.mark.parametrize("label", [None, "stage1b_seed1", "stage1b_seed1_lock", "stage1b_lock"])
def test_a_locked_run_needs_a_label_with_the_variant_before_the_seed(label):
    with pytest.raises(ValueError, match="stage1b_lock_seed1"):
        simbatch.check_lock("policy:x.npz", label, "hand")


@pytest.mark.parametrize("label, lock", [("x_lockplace_seed0", "hand"),
                                         ("x_lock_seed0", "hand_and_place"),
                                         ("x_lock_seed0", "off"),
                                         ("x_lockplace_seed0", "off"),
                                         ("_lock_seed0", "hand"),  # no family before it
                                         ("stage1b_seed1_lock", "off")])  # after the seed
def test_a_variant_suffix_must_match_the_lock(label, lock):
    with pytest.raises(ValueError, match="lock"):
        simbatch.check_lock("policy:x.npz", label, lock)


def test_a_derived_lock_name_without_the_lock_is_refused():
    with pytest.raises(ValueError, match="lock"):
        simbatch.check_lock("policy:/w/stage1b_lock_seed1.npz", None, "off")


@pytest.mark.parametrize("decider, label, lock", [
    ("policy:x.npz", "stage1b_seed0", "off"), ("policy:x.npz", None, "off"),
    ("rule2", None, "off"), ("policy:x.npz", "stage1b_lock_seed0", "hand"),
    ("policy:x.npz", "stage1b_lockplace_seed0", "hand_and_place")])
def test_matching_labels_and_locks_pass(decider, label, lock):
    simbatch.check_lock(decider, label, lock)


def test_a_locked_run_writes_its_label_and_run_json(tmp_path):
    weights = _weights_file(tmp_path)

    rows = _run(tmp_path, "out", weights, "--only", "4", "--offer-lock", "hand",
                "--label", "random_lock_seed0")

    assert len(rows) == 3 and {r["policy"] for r in rows} == {"random_lock_seed0"}
    assert tuple(rows[0]) == simbatch.metrics_model.COLUMNS and len(rows[0]) == 56
    assert _run_json(tmp_path / "out") == {
        "set": "A", "decisions": f"policy:{weights}", "label": "random_lock_seed0",
        "offer_lock": "hand", "mechanism": "off", "m_park": 0.0, "episodes": 3,
        "withdrawal": None,
        "weights_sha256": hashlib.sha256(weights.read_bytes()).hexdigest()}


def test_the_default_run_is_unlocked_and_writes_run_json(tmp_path):
    weights = _weights_file(tmp_path)

    default = _run(tmp_path, "default", weights, "--only", "4", "28", "--label", "r_seed0")
    off = _run(tmp_path, "off", weights, "--only", "4", "28", "--label", "r_seed0",
               "--offer-lock", "off")

    assert default == off
    assert _run_json(tmp_path / "default")["offer_lock"] == "off"
    simbatch.main(["--set", "A", "--decisions", "rule2", "--only", "4",
                   "--out", str(tmp_path / "rule")])
    assert "weights_sha256" not in _run_json(tmp_path / "rule")


def test_a_refused_lock_writes_nothing(tmp_path):
    with pytest.raises(ValueError, match="rule2"):
        simbatch.main(["--set", "A", "--decisions", "rule2", "--offer-lock", "hand",
                       "--out", str(tmp_path / "out")])
    assert not (tmp_path / "out" / "episodes.csv").exists()
    assert not (tmp_path / "out" / "run.json").exists()


def test_the_lock_reaches_the_forked_workers(tmp_path):
    weights = _weights_file(tmp_path, preferred=simbatch.policy.OFFER_ACTION)
    only = ("--only", str(OFFER_CONDITION))
    locked = (*only, "--offer-lock", "hand", "--label", "offer_lock_seed0")

    one = _run(tmp_path, "one", weights, *locked, "--jobs", "1")
    two = _run(tmp_path, "two", weights, *locked, "--jobs", "2")
    free = _run(tmp_path, "free", weights, *only, "--label", "offer_seed0", "--jobs", "2")

    assert one == two
    for unlocked, row in zip(free, two):
        assert {k: v for k, v in unlocked.items() if k != "policy"} != {
            k: v for k, v in row.items() if k != "policy"}
        assert float(row["duration_sec"]) >= float(unlocked["duration_sec"])


def test_only_the_place_lock_holds_an_early_set_down(tmp_path):
    weights = _weights_file(tmp_path, preferred=simbatch.policy.PLACE_ACTION)
    only = ("--only", str(PLACE_CONDITION))

    free = _run(tmp_path, "free", weights, *only, "--label", "place_seed0")
    hand = _run(tmp_path, "hand", weights, *only, "--offer-lock", "hand",
                "--label", "place_lock_seed0")
    both = _run(tmp_path, "both", weights, *only, "--offer-lock", "hand_and_place",
                "--label", "place_lockplace_seed0")

    assert {r["outcome"] for r in free} == {"set_down"}
    unlabelled = [[{k: v for k, v in r.items() if k != "policy"} for r in rows]
                  for rows in (free, hand, both)]
    assert unlabelled[0] == unlabelled[1]  # the hand lock leaves PLACE as it is
    for row_hand, row_both in zip(hand, both):
        assert row_hand["hand_extends"] == "0" and row_both["outcome"] == "set_down"
        assert float(row_both["duration_sec"]) > float(row_hand["duration_sec"])


def test_a_bad_weights_file_fails_before_any_episode(tmp_path):
    with pytest.raises(ValueError, match="policy weights"):
        simbatch.main(["--set", "A", "--decisions", f"policy:{tmp_path / 'none.npz'}",
                       "--out", str(tmp_path / "out")])
    assert not (tmp_path / "out" / "episodes.csv").exists()


# ---- Stage 2: held-out reaction delays ---------------------------------------------------


@pytest.mark.parametrize("name", ["B_fast", "B_slow", "B_slow_limit"])
def test_a_held_out_set_is_set_b_with_only_the_delay_replaced(name):
    import dataclasses

    band = simbatch.HELD_OUT_DELAYS[name]
    held_out = simbatch.select_specs(name, "rule2")
    set_b = simbatch.select_specs("B", "rule2")

    assert len(held_out) == len(set_b) == 1000
    for spec, base in zip(held_out, set_b):
        expected = dataclasses.replace(
            base, settings=dataclasses.replace(base.settings, reaction_delay=band),
            info=dataclasses.replace(base.info, reaction_delay=band, test_set=name))
        assert spec == expected


def test_the_held_out_bands_lie_outside_the_trained_delays():
    ranges = simbatch.envs.SamplerRanges()
    longest = ranges.delay_start_max_sec + ranges.delay_span_max_sec

    assert simbatch.HELD_OUT_DELAYS["B_fast"][1] < ranges.delay_start_min_sec
    assert simbatch.HELD_OUT_DELAYS["B_slow"][0] > longest
    assert simbatch.HELD_OUT_DELAYS["B_slow_limit"][0] > longest
    assert set(simbatch.HELD_OUT_DELAYS) <= set(simbatch.SETS)


def test_a_held_out_row_carries_its_band_and_set(tmp_path):
    out = tmp_path / "out"

    assert simbatch.main(["--set", "B_slow", "--decisions", "rule2", "--only", "0", "1", "2",
                          "--out", str(out)]) == 0

    rows = _rows(out)
    assert len(rows) == 3
    assert {(r["reaction_delay_min"], r["reaction_delay_max"], r["test_set"])
            for r in rows} == {("4.5", "6.5", "B_slow")}


# ---- Stage 4: the turn sets and the commitment contract ---------------------------------
# No episode of D, C or C_turn is played here: their specs are only built. The
# contract's plumbing is played on set A.


def test_the_turn_sets_are_selectable_with_the_contract_in_their_rows():
    contract = simbatch.commitment.Contract("P-AM", 0.03)

    plain = simbatch.select_specs("D", "rule2", only=[0, 1])
    bound = simbatch.select_specs("D", "rule2", only=[0, 1], contract=contract)

    built = simbatch.turn_sets.turn_set("D")[:2]
    assert [spec.settings for spec in plain] == [spec.settings for spec in built]
    assert {(s.info.test_set, s.info.mechanism, s.info.m_park) for s in plain} == {
        ("D", "off", 0.0)}
    assert {(s.info.mechanism, s.info.m_park) for s in bound} == {("P-AM", 0.03)}
    assert all(s.info.turn_offset_sec == s.settings.facing_change_at for s in plain)
    assert {"D", "C", "C_turn"} <= set(simbatch.SETS)


@pytest.mark.parametrize("name", ["C_fast", "C_slow", "C_slow_limit", "C_old_trigger"])
def test_cs_held_out_sets_are_selectable_and_are_confirmation_sets(name):
    # Only built, never played.
    specs = simbatch.select_specs(name, "rule2", only=[0, 1])

    assert [s.info.episode_id for s in specs] == [0, 1]
    assert {s.info.test_set for s in specs} == {name}
    assert name in simbatch.SETS and name in simbatch.turn_sets.CONFIRMATION_SETS


def test_cs_delay_bands_are_stage_2s():
    assert {name[1:]: band for name, band in simbatch.turn_sets.HELD_OUT_DELAYS.items()} == {
        name[1:]: band for name, band in simbatch.HELD_OUT_DELAYS.items()}


def test_a_plain_run_says_the_contract_is_off(tmp_path):
    out = tmp_path / "out"

    assert simbatch.main(["--set", "A", "--decisions", "rule2", "--only", "4",
                          "--out", str(out)]) == 0

    assert {(r["mechanism"], r["m_park"], r["turn_offset_sec"]) for r in _rows(out)} == {
        ("off", "0.0", "")}
    run = _run_json(out)
    assert (run["mechanism"], run["m_park"]) == ("off", 0.0)


def test_a_mechanism_and_its_margin_reach_the_rows_and_run_json(tmp_path):
    out = tmp_path / "out"

    assert simbatch.main(["--set", "A", "--decisions", "rule2", "--only", "4", "28",
                          "--mechanism", "P-AM", "--m-park", "0.03", "--jobs", "2",
                          "--out", str(out)]) == 0

    rows = _rows(out)
    assert rows and {(r["mechanism"], r["m_park"]) for r in rows} == {("P-AM", "0.03")}
    assert all(r["withdrawals"] != "" and r["refreshes"] != "" for r in rows)
    run = _run_json(out)
    assert (run["mechanism"], run["m_park"]) == ("P-AM", 0.03)


def test_a_mechanism_plays_the_contracts_episode():
    contract = simbatch.commitment.Contract("P-M", 0.03)
    spec = simbatch.select_specs("A", "rule2", only=[4], contract=contract)[0]

    row = simbatch.play(spec, "rule2", contract=contract)

    expected = simbatch.contract_sim.run_episode(
        spec, simbatch.rules_v2.RuleDecisionsV2, simbatch.CFG, contract=contract)
    filled = {"feasible"}  # the batch's own column
    assert {k: row[k] for k in expected if k not in filled} == {
        k: v for k, v in expected.items() if k not in filled}
    assert row["mechanism"] == "P-M"


@pytest.mark.parametrize("name", ["C", "C_turn", "C_fast", "C_slow", "C_slow_limit",
                                  "C_old_trigger"])
def test_a_confirmation_set_is_refused_without_its_switch(tmp_path, never_play, name):
    # never_play: had the refusal failed, nothing of C's persons is played.
    out = tmp_path / "out"

    with pytest.raises(SystemExit, match="confirmation set"):
        simbatch.main(["--set", name, "--decisions", "rule2", "--only", "0",
                       "--out", str(out)])

    assert not out.exists()


@pytest.mark.parametrize("options, message", [
    (["--m-park", "0.03"], "needs a --mechanism"),
    (["--mechanism", "P-A", "--m-park", "0.05"], "must be one of"),
])
def test_a_bad_contract_is_refused_and_writes_nothing(tmp_path, options, message):
    out = tmp_path / "out"

    with pytest.raises(SystemExit, match=message):
        simbatch.main(["--set", "A", "--decisions", "rule2", "--only", "4", *options,
                       "--out", str(out)])

    assert not out.exists()


def test_a_contract_together_with_an_offer_lock_is_refused(tmp_path):
    weights = _weights_file(tmp_path)

    with pytest.raises(SystemExit, match="replaces --offer-lock"):
        _run(tmp_path, "out", weights, "--only", "4", "--offer-lock", "hand",
             "--label", "random_lock_seed0", "--mechanism", "P-AM")

    assert not (tmp_path / "out").exists()


# --withdrawal: the kinematic withdrawal's timing for the monitor's episodes. Made-up
# values only; no fitted file and no episode of D is played here.
MADE_UP_WITHDRAWAL = {"latency_moving_sec": 0.9, "latency_still_sec": 0.7,
                      "hand_back_settle_sec": -0.1, "advance_rate_mps": 0.2, "carry_sec": 3.5,
                      "carry_per_progress_sec": 1.0, "hand_back_base_m": 0.05,
                      "base_back_still_sec": 0.6}


def _withdrawal_file(tmp_path, values=None, name="made_up_slow.json"):
    path = tmp_path / name
    path.write_text(json.dumps(values or MADE_UP_WITHDRAWAL))
    return path


def test_a_withdrawal_file_reaches_the_monitors_episodes_in_every_worker(tmp_path):
    path = _withdrawal_file(tmp_path)
    timing = simbatch.contract_sim.withdrawal_from_values(MADE_UP_WITHDRAWAL)
    contract = simbatch.commitment.Contract("P-M", 0.03)
    out = tmp_path / "out"

    assert simbatch.main(["--set", "A", "--decisions", "rule2", "--only", "4", "28",
                          "--mechanism", "P-M", "--m-park", "0.03", "--withdrawal", str(path),
                          "--jobs", "2", "--out", str(out)]) == 0

    specs = simbatch.select_specs("A", "rule2", only=[4, 28], contract=contract)
    expected = [simbatch.contract_sim.run_episode(spec, simbatch.rules_v2.RuleDecisionsV2,
                                                  simbatch.CFG, contract=contract,
                                                  withdrawal=timing) for spec in specs]
    rows = _rows(out)
    assert [r["withdrawals"] for r in rows] == [str(e["withdrawals"]) for e in expected]
    assert [r["duration_sec"] for r in rows] == [str(e["duration_sec"]) for e in expected]


@pytest.mark.parametrize("mechanism", ["P0", "P-A"])
def test_without_the_monitor_the_withdrawal_timing_changes_no_row(mechanism):
    # The premise of the 2026-12-05 amendment: P0 and P-A never enter the withdrawal model.
    contract = simbatch.commitment.Contract(mechanism, 0.03 if mechanism == "P-A" else 0.0)
    extreme = simbatch.contract_sim.withdrawal_from_values(
        {**MADE_UP_WITHDRAWAL, "carry_sec": 30.0, "latency_moving_sec": 5.0,
         "latency_still_sec": 5.0, "base_back_still_sec": 9.0})
    specs = simbatch.select_specs("A", "rule2", only=[2, 4, 16, 28, 33], contract=contract)

    plain = [simbatch.play(spec, "rule2", contract=contract) for spec in specs]
    timed = [simbatch.play(spec, "rule2", contract=contract, withdrawal=extreme)
             for spec in specs]

    assert plain == timed


def test_the_withdrawal_file_is_named_and_checksummed_in_run_json(tmp_path):
    path = _withdrawal_file(tmp_path)
    out = tmp_path / "out"

    assert simbatch.main(["--set", "A", "--decisions", "rule2", "--only", "4",
                          "--mechanism", "P-AM", "--m-park", "0.03", "--withdrawal", str(path),
                          "--out", str(out)]) == 0

    run = _run_json(out)
    assert run["withdrawal"] == {"name": "made_up_slow", "file": str(path),
                                 "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                                 "values": MADE_UP_WITHDRAWAL}


def test_a_run_without_a_withdrawal_file_says_so(tmp_path):
    out = tmp_path / "out"

    assert simbatch.main(["--set", "A", "--decisions", "rule2", "--only", "4",
                          "--mechanism", "P-A", "--out", str(out)]) == 0

    assert _run_json(out)["withdrawal"] is None


@pytest.mark.parametrize("mechanism", ["off", "P0", "P-A"])
def test_a_withdrawal_file_is_refused_without_the_monitor(tmp_path, mechanism):
    out = tmp_path / "out"

    with pytest.raises(SystemExit, match="monitor"):
        simbatch.main(["--set", "A", "--decisions", "rule2", "--only", "4",
                       "--mechanism", mechanism, "--withdrawal", str(_withdrawal_file(tmp_path)),
                       "--out", str(out)])

    assert not out.exists()


@pytest.fixture
def never_play(monkeypatch):
    """Make any attempt to play an episode fail the test before the episode runs."""
    def refuse(*args, **kwargs):
        raise AssertionError("an episode was about to be played")
    monkeypatch.setattr(simbatch, "run_specs", refuse)
    monkeypatch.setattr(simbatch, "play", refuse)


@pytest.mark.parametrize("name", ["D", "C", "C_turn", "C_fast", "C_old_trigger"])
@pytest.mark.parametrize("mechanism", ["P-M", "P-AM"])
def test_the_monitor_on_a_turn_set_needs_a_withdrawal_file(
        tmp_path, never_play, name, mechanism):
    # never_play: a turn set's episode is never played by a test, not even a failing one.
    out = tmp_path / "out"

    with pytest.raises(SystemExit, match="--withdrawal"):
        simbatch.main(["--set", name, "--decisions", "rule2", "--only", "0",
                       "--mechanism", mechanism, "--m-park", "0.03", "--open-confirmation",
                       "--out", str(out)])

    assert not out.exists()


@pytest.mark.parametrize("values, message", [
    ({k: v for k, v in MADE_UP_WITHDRAWAL.items() if k != "carry_sec"}, "missing"),
    ({**MADE_UP_WITHDRAWAL, "latency_moving_sec": -0.1}, "must not be negative"),
    ({**MADE_UP_WITHDRAWAL, "spare": 1.0}, "unknown"),
])
def test_a_bad_withdrawal_file_is_refused_before_any_episode(tmp_path, values, message):
    out = tmp_path / "out"

    with pytest.raises(SystemExit, match=message):
        simbatch.main(["--set", "A", "--decisions", "rule2", "--only", "4",
                       "--mechanism", "P-M", "--m-park", "0.03",
                       "--withdrawal", str(_withdrawal_file(tmp_path, values)),
                       "--out", str(out)])

    assert not out.exists()


def test_a_missing_withdrawal_file_is_refused(tmp_path):
    out = tmp_path / "out"

    with pytest.raises(SystemExit, match="withdrawal"):
        simbatch.main(["--set", "A", "--decisions", "rule2", "--only", "4",
                       "--mechanism", "P-M", "--m-park", "0.03",
                       "--withdrawal", str(tmp_path / "absent.json"), "--out", str(out)])

    assert not out.exists()


# ---- Stage 4, M7: the transfer set's kinematic counterpart (R026) --------------------------
# Its specs are checked here; no test plays one of its episodes (the [kin] values are played
# once, after the code freeze, for the follow-up note).


def test_the_transfer_set_is_the_gazebo_tools_58_episodes(never_play):
    specs = simbatch.select_specs("transfer", "rule2")
    episodes = [e for r in (0, 1, 2, 3) for e in batch.transfer_episodes(0, r)]

    keys = [(s.info.episode_id, s.info.repetition) for s in specs]
    assert keys == [(e["episode_id"], e["repetition"]) for e in episodes]
    assert len(set(keys)) == 58
    assert [s.seed for s in specs] == [e["seed"] for e in episodes]
    assert {s.info.test_set for s in specs} == {"transfer"}


def test_the_transfer_sets_turn_times_reach_the_person_and_the_row(never_play):
    specs = {(s.info.episode_id, s.info.repetition): s
             for s in simbatch.select_specs("transfer", "rule2")}

    assert [specs[(i, 1)].settings.facing_change_at for i in range(34, 40)] == [
        3.3, 10.0, 16.7, 23.3, 30.0, 36.7]
    assert [specs[(i, 3)].info.turn_offset_sec for i in range(34, 40)] == [
        3.3, 10.0, 16.7, 23.3, 30.0, 36.7]
    for key in [(32, 0), (33, 2), (5, 0)]:
        assert specs[key].settings.facing_change_at is None
        assert specs[key].info.turn_offset_sec is None
    assert specs[(34, 1)].settings.facing_change == pytest.approx(0.8)
    assert specs[(34, 1)].settings.facing_yaw == specs[(32, 1)].settings.facing_yaw == 0.0


def test_the_transfer_sets_contract_goes_into_every_row(never_play):
    contract = simbatch.commitment.Contract("P-A", 0.0)

    specs = simbatch.select_specs("transfer", "rule2", contract=contract, only=[34])

    assert [(s.info.mechanism, s.info.m_park, s.info.repetition) for s in specs] == [
        ("P-A", 0.0, 1), ("P-A", 0.0, 2), ("P-A", 0.0, 3)]


@pytest.mark.parametrize("mechanism", ["P-M", "P-AM"])
def test_the_monitor_on_the_transfer_set_needs_a_withdrawal_file(
        tmp_path, never_play, mechanism):
    out = tmp_path / "out"

    with pytest.raises(SystemExit, match="--withdrawal"):
        simbatch.main(["--set", "transfer", "--decisions", "rule2", "--only", "34",
                       "--mechanism", mechanism, "--m-park", "0.07", "--out", str(out)])

    assert not out.exists()
