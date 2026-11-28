"""
Unit tests for scripts/handover_episode.py, the kinematic episode simulator (no ROS graph).

An episode runs handover_baseline.py's steps on a tick clock with the pure
person script and the recorder's metrics; these tests pin its outcomes on
the Stage 0.5 conditions whose Gazebo outcome is known, its determinism, its
row, its constants against the code they copy and its config mirror.
"""

import importlib.util
import math
from pathlib import Path
import subprocess
import sys

import pytest
import yaml

PKG = Path(__file__).resolve().parents[1]


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


sim = _load("handover_episode", PKG / "scripts" / "handover_episode.py")
core, rules_v2 = sim.core, sim.rules_v2
CFG = core.default_config()
FACING_CHANGE_RAD = 0.8  # run_handover_batch's facing-change pair


def _spec(facing_deg=0.0, side="left", extends=True, delay=(0.5, 1.0), change=0.0, seed=0,
          **spec_changes):
    settings = sim.script_settings(math.radians(facing_deg), side, extends, delay, change,
                                   CFG.footprint)
    return sim.EpisodeSpec(settings=settings, seed=seed, **spec_changes)


class Recording:
    """A Decisions object that remembers its standoff choices."""

    def __init__(self, inner):
        self.inner, self.chosen = inner, []

    def __getattr__(self, name):
        return getattr(self.inner, name)

    def choose_standoff(self, person, options, need_place):
        chosen = self.inner.choose_standoff(person, options, need_place)
        self.chosen.append(chosen)
        return chosen


def _v1():
    return core.RuleDecisions(CFG)


def _v2():
    return rules_v2.RuleDecisionsV2(CFG)


def _key(standoff):
    return round(math.degrees(standoff.bearing)), standoff.distance


# ---- config and constants ----------------------------------------------------------------


def test_sim_defaults_mirror_the_yaml():
    data = yaml.safe_load((PKG / "config" / "handover_sim.yaml").read_text())

    assert data["timing"] == sim.SIM_DEFAULTS


def test_the_constants_of_the_baseline_match_its_config():
    baseline = yaml.safe_load((PKG / "config" / "handover.yaml").read_text())[
        "handover_baseline"]["ros__parameters"]

    assert tuple(baseline["nav_away_pose"]) == sim.NAV_AWAY_POSE
    assert baseline["retreat_distance"] == sim.RETREAT_DISTANCE_M
    assert baseline["retreat_speed"] == sim.RETREAT_SPEED_MPS
    assert baseline["drive_timeout"] == sim.SimTiming().drive_timeout_sec


def test_the_leg_constants_are_pick_place_demos():
    pytest.importorskip("rclpy")
    demo = _load("pick_place_demo", PKG / "scripts" / "pick_place_demo.py")

    for name in ("BASE_TOLERANCE_M", "BASE_YAW_TOLERANCE_RAD", "BASE_YAW_REALIGN_RAD",
                 "BASE_GAIN", "BASE_MIN_SPEED_MPS", "BASE_MIN_LATERAL_SPEED_MPS",
                 "BASE_SPEED_MPS", "BASE_YAW_GAIN", "BASE_MAX_YAW_RATE", "BASE_MIN_YAW_RATE"):
        assert getattr(sim, name) == getattr(demo, name), name


def test_the_simulator_imports_without_rclpy():
    code = ("import sys, importlib.util as u; "
            f"s = u.spec_from_file_location('m', r'{PKG / 'scripts' / 'handover_episode.py'}'); "
            "m = u.module_from_spec(s); s.loader.exec_module(m); "
            "assert 'rclpy' not in sys.modules and 'numpy' not in sys.modules")
    subprocess.run([sys.executable, "-c", code], check=True)


@pytest.mark.parametrize("values, key", [
    ({"tick_sec": 0.0}, "tick_sec"), ({"speed_factor": math.nan}, "speed_factor"),
    ({"pick_end_pose": [0.5, 0.0]}, "pick_end_pose"), ({"unknown": 1.0}, "unknown"),
])
def test_a_bad_timing_value_names_its_key(values, key):
    with pytest.raises(ValueError, match=key):
        sim.timing_from_values({**sim.SIM_DEFAULTS, **values})


# ---- the leg ---------------------------------------------------------------------------


def test_a_leg_stands_before_it_translates_then_arrives():
    timing = sim.SimTiming()
    leg = sim.ScriptedLeg((1.0, 0.0, 0.0), timing)
    pose, dt, moved_at, t = (0.0, 0.0, 0.0), timing.tick_sec, None, 0.0

    while not leg.arrived(pose) and t < 30.0:
        pose, speed, _ = leg.advance(pose, 1.0, dt)
        t += dt
        if moved_at is None and speed > 0.0:
            moved_at = t

    assert leg.arrived(pose)
    assert moved_at == pytest.approx(timing.leg_start_still_sec + dt)
    # Cruise at the axis ceiling x the speed factor, then the gain and the floor.
    assert 1.0 / (0.25 * timing.speed_factor) < t < 1.0 / (0.25 * timing.speed_factor) + 5.0


def test_a_leg_turns_in_place_at_the_scaled_yaw_rate():
    timing = sim.SimTiming()
    leg = sim.ScriptedLeg((0.0, 0.0, math.pi / 2), timing)

    pose, speed, wz = leg.advance((0.0, 0.0, 0.0), 0.3, timing.tick_sec)

    assert speed == 0.0 and pose[:2] == (0.0, 0.0)
    assert wz == pytest.approx(sim.GATE_YAW_RATE_RPS * 0.3)


# ---- episodes -------------------------------------------------------------------------------


def test_version_1_hands_over_at_facing_0_to_a_right_hand():
    decisions = Recording(_v1())

    row = sim.run_episode(_spec(0.0, "right"), decisions, CFG)

    assert row["outcome"] == "handover" and row["success"] == 1
    assert _key(decisions.chosen[0]) == (-60, 0.7)
    assert tuple(row) == sim.metrics_model.COLUMNS
    assert float(row["duration_sec"]) > 60.0 and row["rechoices"] == 0


def test_the_same_spec_gives_the_same_row():
    spec = _spec(30.0, "left", seed=7)

    assert sim.run_episode(spec, _v2(), CFG) == sim.run_episode(spec, _v2(), CFG)


def test_without_a_hand_at_facing_90_version_1_finds_no_standoff_and_version_2_times_out():
    spec = _spec(90.0, "left", extends=False)

    assert sim.run_episode(spec, _v1(), CFG)["outcome"] == "no_standoff"
    assert sim.run_episode(spec, _v2(), CFG)["outcome"] == "timeout"


@pytest.mark.parametrize("facing_deg, side", [(0.0, "left"), (30.0, "right")])
def test_the_facing_change_pair_with_version_1_ends_stopped(facing_deg, side):
    row = sim.run_episode(_spec(facing_deg, side, change=FACING_CHANGE_RAD), _v1(), CFG)

    assert row["outcome"] == "stopped"
    assert float(row["viol_stop_distance_sec"]) > 0.0 and row["safety_stops"] == 1


def test_the_facing_change_with_version_2_hands_over_after_one_rechoice():
    row = sim.run_episode(_spec(0.0, "left", change=FACING_CHANGE_RAD, seed=32), _v2(), CFG)

    assert row["outcome"] == "handover" and row["rechoices"] == 1


class NoRouteDecisions:
    """Version 2, but no route is ever free."""

    def __init__(self):
        self._rules = _v2()

    def __getattr__(self, name):
        return getattr(self._rules, name)

    def plan_route(self, start, goal, person):
        return None


def test_without_a_route_the_episode_ends_no_route_at_once():
    row = sim.run_episode(_spec(), NoRouteDecisions(), CFG)

    assert row["outcome"] == "no_route" and row["duration_sec"] == ""


def test_choosing_none_ends_no_standoff_without_a_retreat():
    class NoStandoff(NoRouteDecisions):
        def plan_route(self, start, goal, person):
            return self._rules.plan_route(start, goal, person)

        def choose_standoff(self, person, options, need_place):
            return None

    row = sim.run_episode(_spec(), NoStandoff(), CFG)

    assert row["outcome"] == "no_standoff"
    assert float(row["duration_sec"]) < 1.0


def test_steps_yields_a_choice_then_waiting_points():
    episode = sim.KinematicEpisode(_spec(0.0, "right"), CFG, _v2())
    steps = episode.steps()

    point = next(steps)
    assert point.kind == sim.CHOOSE and point.options and not point.need_place
    chosen = _v2().choose_standoff(point.person, point.options, False)
    point = steps.send(chosen)
    assert point.kind == sim.WAIT_POINT and point.standoff == chosen
    assert point.waited_sec == 0.0 and point.options


# ---- scene shift ----------------------------------------------------------------------------


def test_a_shifted_config_moves_the_chair_and_the_table_together():
    dx, dy = 0.03, -0.02

    shifted = sim.shifted_config(CFG, dx, dy)

    def moved(rect):
        return (rect[0] + dx, rect[1] + dy, rect[2] + dx, rect[3] + dy)

    assert shifted.base_obstacles[0] == pytest.approx(moved(CFG.base_obstacles[0]))
    assert shifted.base_obstacles[1:] == CFG.base_obstacles[1:]  # refrigerator, wall
    assert shifted.table_top == pytest.approx(moved(CFG.table_top))
    for key in ("arm_keepouts", "base_keepouts", "table_keepouts"):
        for got, rect in zip(getattr(shifted, key), getattr(CFG, key), strict=True):
            assert got == pytest.approx(moved(rect)), key


def test_a_shifted_scene_needs_a_decisions_factory():
    spec = _spec(scene_shift=(0.02, 0.0))

    with pytest.raises(ValueError, match="factory"):
        sim.run_episode(spec, _v2(), CFG)
    row = sim.run_episode(spec, rules_v2.RuleDecisionsV2, CFG)
    assert row["outcome"] == "handover"


# ---- the geometric twin of the view metrics ---------------------------------------------------


def test_route_view_times_are_the_geometric_best_of_stage_0_5():
    # The value analyze_handover_results._route_times returned for this route (2026-11-27).
    facing, side = 0.0, 1.0
    hand = (sim.PERSON_XY[0] - side * 0.18 * math.sin(facing),
            sim.PERSON_XY[1] + side * 0.18 * math.cos(facing), 0.63)
    person = core.PersonState(*sim.PERSON_XY, facing, hand, True, False, 0.0)
    standoff = _v2().choose_standoff(person, core.candidates(person, CFG), False)
    legs = core.route(sim.NAV_AWAY_POSE, standoff.pre_pose, person, CFG) + (standoff.pose,)

    times = sim.route_view_times(person, sim.NAV_AWAY_POSE, legs, CFG)

    assert times == pytest.approx((39.96888518824414, 33.21238440832431))


# ---- Stage 1 settings in the row ----------------------------------------------------------


def test_the_row_has_the_drawn_hand_the_true_flag_and_the_backend():
    settings = sim.script_settings(0.0, "right", True, footprint=CFG.footprint, occupied=True,
                                   extend_from_occupied=True)
    seed = next(s for s in range(100) if not sim.person_model.draw_extends(settings, s))
    spec = sim.EpisodeSpec(settings=settings, seed=seed, scene_shift=(0.01, -0.02))

    row = sim.run_episode(spec, rules_v2.RuleDecisionsV2, CFG)

    assert (row["hand_extends"], row["occupied"], row["backend"]) == (0, 1, "kinematic")
    assert (row["scene_dx"], row["scene_dy"]) == (0.01, -0.02)
    assert row["outcome"] in ("set_down", "timeout")


def test_a_misread_flag_reaches_the_decisions():
    spec = _spec(occupied_error_prob=1.0)  # the person is idle; measured: occupied

    point = next(sim.KinematicEpisode(spec, CFG, _v2()).steps())

    assert point.person.occupied is True
