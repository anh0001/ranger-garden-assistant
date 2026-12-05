"""
Unit tests for tools/run_handover_stage4_grid.py (Stage 4's grid on D; kinematic only).

No test here plays an episode: the batch tool's main is replaced by a recorder (or by a
refusal) in every test that reaches it, so D, C and C_turn are never played.
"""

import importlib.util
import json
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


grid = _load("run_handover_stage4_grid", PKG / "tools" / "run_handover_stage4_grid.py")
BRACKET = PKG / "config" / "handover_withdrawal_bracket"
FIT = PKG / "config" / "handover_withdrawal_fit.json"


@pytest.fixture
def never_play(monkeypatch):
    def refuse(*args, **kwargs):
        raise AssertionError("an episode was about to be played")
    monkeypatch.setattr(grid.simbatch, "main", refuse)


@pytest.fixture
def recorder(monkeypatch):
    """Replace the batch tool's main by one that writes run.json and plays nothing."""
    calls = []

    def fake_main(argv):
        calls.append(list(argv))
        out = Path(argv[argv.index("--out") + 1])
        out.mkdir(parents=True, exist_ok=True)
        (out / "episodes.csv").write_text("seed\n")
        (out / "run.json").write_text(json.dumps({"argv": argv}))
        return 0
    monkeypatch.setattr(grid.simbatch, "main", fake_main)
    return calls


def test_every_decider_gets_twenty_three_contracts():
    contracts = grid.contracts()

    assert len(contracts) == 23
    assert contracts[0] == ("off", 0.0, None)
    assert contracts[1] == ("P0", 0.0, None)
    assert [c for c in contracts if c[0] == "P-A"] == [
        ("P-A", 0.0, None), ("P-A", 0.03, None), ("P-A", 0.07, None)]
    for mechanism in ("P-M", "P-AM"):
        mine = [c for c in contracts if c[0] == mechanism]
        assert len(mine) == 9
        assert {(m, t) for _, m, t in mine} == {
            (m, t) for m in (0.0, 0.03, 0.07) for t in ("nominal", "slow", "fast")}


def test_the_grid_is_rules_two_to_four_and_both_frozen_families(tmp_path):
    runs = grid.grid(tmp_path)

    deciders = sorted({run.label for run in runs})
    assert deciders == sorted(["rule2", "rule3", "rule4"]
                              + [f"stage1_seed{k}" for k in range(5)]
                              + [f"stage1b_seed{k}" for k in range(5)])
    assert len(runs) == 13 * 23
    assert len({run.name for run in runs}) == len(runs)


def test_only_the_monitor_runs_carry_a_timing(tmp_path):
    for run in grid.grid(tmp_path):
        assert (run.timing is not None) == (run.mechanism in ("P-M", "P-AM")), run


def test_a_monitor_run_names_its_bracket_file(tmp_path):
    run = next(r for r in grid.grid(tmp_path)
               if r.label == "stage1b_seed3" and r.mechanism == "P-AM" and r.m_park == 0.07
               and r.timing == "slow")

    argv = grid.argv_of(run, "D", tmp_path / "out", BRACKET, jobs=4)

    assert run.name == "stage1b_seed3/P-AM_m0.07_slow"
    assert argv[argv.index("--withdrawal") + 1] == str(BRACKET / "slow.json")
    assert argv[argv.index("--decisions") + 1] == (
        "policy:" + str(tmp_path / "stage1b" / "train" / "seed3" / "policy.npz"))
    assert argv[argv.index("--label") + 1] == "stage1b_seed3"
    assert argv[argv.index("--mechanism") + 1] == "P-AM"
    assert argv[argv.index("--m-park") + 1] == "0.07"
    assert argv[argv.index("--out") + 1] == str(tmp_path / "out" / run.name)
    assert "--open-confirmation" not in argv and "--only" not in argv


def test_a_rule_run_without_the_monitor_has_no_label_and_no_timing(tmp_path):
    run = next(r for r in grid.grid(tmp_path) if r.label == "rule3" and r.mechanism == "P-A"
               and r.m_park == 0.03)

    argv = grid.argv_of(run, "D", tmp_path, BRACKET, jobs=1)

    assert run.name == "rule3/P-A_m0.03"
    assert argv[argv.index("--decisions") + 1] == "rule3"
    assert "--label" not in argv and "--withdrawal" not in argv


def test_the_as_is_run_has_no_contract(tmp_path):
    run = next(r for r in grid.grid(tmp_path) if r.label == "rule2" and r.mechanism == "off")

    argv = grid.argv_of(run, "D", tmp_path, BRACKET, jobs=1, only=[0, 1],
                        open_confirmation=True)

    assert run.name == "rule2/off"
    assert argv[argv.index("--mechanism") + 1] == "off"
    assert argv[argv.index("--only") + 1:argv.index("--only") + 3] == ["0", "1"]
    assert "--open-confirmation" in argv


def test_the_bracket_files_are_the_fit_and_its_two_stated_ends():
    fit = json.loads(FIT.read_text())
    nominal, slow, fast = (json.loads((BRACKET / f"{name}.json").read_text())
                           for name in ("nominal", "slow", "fast"))

    assert nominal == fit
    assert slow == {**fit, "advance_rate_mps": 0.154, "base_back_dwell_sec": 2.80}
    assert fast == {**fit, "advance_rate_mps": 0.094,
                    "carry_sec": pytest.approx(fit["carry_sec"] - 1.25)}


def test_deciders_select_a_part_of_the_grid(tmp_path):
    runs = grid.grid(tmp_path, grid.expand_deciders(["rules", "stage1_seed2"]))

    assert sorted({run.label for run in runs}) == ["rule2", "rule3", "rule4", "stage1_seed2"]
    assert len(runs) == 4 * 23


def test_an_unknown_decider_is_refused():
    with pytest.raises(ValueError, match="stage9"):
        grid.expand_deciders(["stage9"])


def test_list_prints_the_runs_and_plays_nothing(tmp_path, capsys, never_play):
    assert grid.main(["--set", "D", "--root", str(tmp_path), "--list"]) == 0

    out = capsys.readouterr().out
    assert "rule2/off" in out and "stage1b_seed4/P-AM_m0.07_fast" in out
    assert not any(tmp_path.iterdir())


def test_the_grid_plays_each_missing_run_once_and_skips_the_done(tmp_path, recorder):
    done = tmp_path / "rule2" / "off"
    done.mkdir(parents=True)
    (done / "episodes.csv").write_text("seed\n")
    (done / "run.json").write_text("{}")

    assert grid.main(["--set", "B", "--root", str(tmp_path), "--deciders", "rule2",
                      "--only", "0", "1", "--jobs", "2"]) == 0

    names = [Path(argv[argv.index("--out") + 1]).relative_to(tmp_path).as_posix()
             for argv in recorder]
    assert len(names) == 22 and "rule2/off" not in names
    assert all(argv[argv.index("--set") + 1] == "B" for argv in recorder)
    assert all(argv[argv.index("--jobs") + 1] == "2" for argv in recorder)


def test_a_partial_run_is_refused_not_overwritten(tmp_path, never_play):
    partial = tmp_path / "rule2" / "off"
    partial.mkdir(parents=True)
    (partial / "episodes.csv").write_text("seed\n")

    with pytest.raises(SystemExit, match="partial"):
        grid.main(["--set", "D", "--root", str(tmp_path), "--deciders", "rule2"])


def test_a_confirmation_set_needs_the_confirmation_flag(tmp_path, never_play):
    with pytest.raises(SystemExit, match="open-confirmation"):
        grid.main(["--set", "C", "--root", str(tmp_path), "--deciders", "rule2"])


@pytest.mark.parametrize("name", ["C_fast", "C_slow", "C_slow_limit", "C_old_trigger"])
def test_cs_held_out_sets_need_the_confirmation_flag_too(tmp_path, never_play, name):
    with pytest.raises(SystemExit, match="open-confirmation"):
        grid.main(["--set", name, "--root", str(tmp_path), "--confirmation", "stage1", "0.03"])


def test_the_confirmation_is_r021s_fifteen_runs(tmp_path):
    runs = grid.confirmation_runs("stage1b", 0.03, tmp_path)

    assert len(runs) == 15
    assert [r.name for r in runs[:5]] == [
        "rule2/off", "rule2/P0_m0.00", "rule2/P-A_m0.03", "rule3/P-A_m0.03",
        "rule4/P-A_m0.03"]
    seeds = runs[5:]
    assert [r.name for r in seeds[:2]] == ["stage1b_seed0/P0_m0.00", "stage1b_seed0/P-A_m0.03"]
    assert {r.label for r in seeds} == {f"stage1b_seed{k}" for k in range(5)}
    assert {(r.mechanism, r.m_park) for r in seeds} == {("P0", 0.0), ("P-A", 0.03)}
    assert all(r.timing is None for r in runs)  # no monitor is played on C
    assert seeds[0].decider == "policy:" + str(tmp_path / "stage1b/train/seed0/policy.npz")


@pytest.mark.parametrize("family, margin", [("stage3_lockplace", 0.03), ("stage1", 0.05)])
def test_a_confirmation_outside_the_grid_is_refused(tmp_path, never_play, family, margin):
    with pytest.raises(ValueError):
        grid.confirmation_runs(family, margin, tmp_path)
    with pytest.raises(SystemExit):
        grid.main(["--set", "D", "--root", str(tmp_path), "--confirmation", family,
                   str(margin)])


def test_the_confirmation_plays_its_fifteen_runs_with_the_flag(tmp_path, recorder):
    # recorder: the batch tool's main is replaced, so C is not played here.
    assert grid.main(["--set", "C_fast", "--root", str(tmp_path), "--confirmation", "stage1",
                      "0", "--open-confirmation", "--jobs", "4"]) == 0

    assert len(recorder) == 15
    assert all("--open-confirmation" in argv and "--withdrawal" not in argv
               for argv in recorder)
    assert all(argv[argv.index("--set") + 1] == "C_fast" for argv in recorder)


def test_the_confirmation_does_not_take_deciders(tmp_path, never_play):
    with pytest.raises(SystemExit, match="drop --deciders"):
        grid.main(["--set", "D", "--root", str(tmp_path), "--confirmation", "stage1", "0",
                   "--deciders", "rules"])
