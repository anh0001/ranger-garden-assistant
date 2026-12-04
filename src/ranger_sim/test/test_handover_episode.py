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


def test_a_leg_arrives_within_its_own_tolerances():
    timing = sim.SimTiming()
    near = (0.012, 0.0, 0.012)

    assert not sim.ScriptedLeg((0.0, 0.0, 0.0), timing).arrived(near)
    assert sim.ScriptedLeg((0.0, 0.0, 0.0), timing, (0.02, 0.02)).arrived(near)
    # Translating, the looser leg does not turn back for a yaw inside 3 x its tolerance.
    _, _, wz = sim.ScriptedLeg((1.0, 0.0, 0.0), timing, (0.02, 0.02)).advance(
        (0.0, 0.0, 0.05), 1.0, timing.tick_sec)
    _, _, strict = sim.ScriptedLeg((1.0, 0.0, 0.0), timing).advance(
        (0.0, 0.0, 0.05), 1.0, timing.tick_sec)
    assert wz == 0.0 and strict != 0.0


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


# ---- Stage 1b: the delivery measure ------------------------------------------------------------


def test_the_delivery_radius_holds_every_pre_standoff_and_not_the_away_pose():
    radius = sim.metrics_model.DELIVERY_RADIUS_M
    for facing_deg in range(0, 91, 10):
        person = core.PersonState(*sim.PERSON_XY, math.radians(facing_deg), (0.0, 0.0, 0.6),
                                  True, False, 0.0)
        for bearing in CFG.candidate_bearings:
            for distance in CFG.candidate_distances:
                pose = core.standoff_pose(person, bearing, distance, 0.0, CFG)
                pre = core.pre_standoff_pose(person, pose, CFG)
                assert math.dist(pre[:2], sim.PERSON_XY) < radius
    for dx in (-0.05, 0.0, 0.05):
        for dy in (-0.05, 0.0, 0.05):
            torso = (sim.PERSON_XY[0] + dx, sim.PERSON_XY[1] + dy)
            assert math.dist(sim.NAV_AWAY_POSE[:2], torso) > radius


def test_a_handover_counts_the_delivery_from_2_m_to_the_release():
    episode = sim.KinematicEpisode(_spec(0.0, "right"), CFG, _v1())
    steps = episode.steps()
    try:
        point = next(steps)
        while True:
            point = steps.send(sim.answer_of(episode.motion, point))
    except StopIteration as done:
        row = done.value

    assert row["outcome"] == "handover"
    window, outside = float(row["delivery_window_sec"]), float(row["delivery_outside_70_sec"])
    # The release ends it: the retreat (back off, hand back, carry, two drives) is not in it.
    assert 0.0 < outside <= window < float(row["duration_sec"]) - 8.0
    assert outside >= float(row["time_outside_70_sec"]) - 1e-6


class ReleaseProbe(sim.KinematicEpisode):
    """Records whether the delivery measure had ended when the retreat began."""

    def _retreat(self):
        self.ended_before_retreat = self.metrics._delivery_over
        return super()._retreat()


def test_a_set_down_in_the_simulator_ends_the_delivery_and_is_a_legal_release():
    episode = ReleaseProbe(_spec(0.0, "left", extends=False), CFG, _v1())
    steps = episode.steps()
    try:
        point = next(steps)
        while True:
            point = steps.send(sim.answer_of(episode.motion, point))
    except StopIteration as done:
        row = done.value

    assert episode.ended_before_retreat  # on_release, not the RETREAT phase
    assert row["outcome"] == "set_down"
    assert row["viol_release"] == 0 and row["success"] == 1
    assert 0.0 < float(row["delivery_window_sec"]) < float(row["duration_sec"]) - 8.0


def test_the_delivery_time_counts_a_leg_beyond_view_radius_once_inside_2_m():
    person = core.PersonState(*sim.PERSON_XY, 0.0, (0.0, 0.0, 0.6), True, False, 0.0)

    def at(bearing_deg, distance):
        angle = math.radians(bearing_deg)
        return (person.x + distance * math.cos(angle), person.y + distance * math.sin(angle),
                angle + math.pi)

    start, legs = at(100.0, 1.8), (at(80.0, 1.8),)  # 1.8 m: beyond view_radius, within 2 m

    _, outside_70 = sim.route_view_times(person, start, legs, CFG)
    delivery = sim.route_delivery_time(person, start, legs, CFG)

    assert outside_70 == 0.0 and delivery > 0.0
    assert sim.route_delivery_time(person, start, legs, CFG, radius=1.7) == 0.0


def test_the_delivery_time_of_the_last_leg_of_a_side_standoff_is_its_whole_leg():
    person = core.PersonState(*sim.PERSON_XY, 0.0, (0.0, 0.0, 0.6), True, False, 0.0)
    pose = core.standoff_pose(person, math.radians(-90.0), 0.9, 0.0, CFG)
    pre = core.pre_standoff_pose(person, pose, CFG)

    delivery = sim.route_delivery_time(person, pre, (pose,), CFG)
    _, outside_70 = sim.route_view_times(person, pre, (pose,), CFG)

    # The pre-standoff (1.594 m) is beyond view_radius: the old twin misses the leg's start.
    assert delivery > outside_70 > 0.0


# ---- Stage 1b: the causes of the stops ---------------------------------------------------------


def _person_at(facing_deg):
    return core.PersonState(*sim.PERSON_XY, math.radians(facing_deg), (0.0, 0.0, 0.6), False,
                            False, 0.0)


class StillPerson(sim.KinematicEpisode):
    """The measured and the true person held at `person`: the geometry under the test's control."""

    def __init__(self, *args, person=None, **kwargs):
        self.fixed = person
        super().__init__(*args, **kwargs)

    def _sample(self):
        super()._sample()
        if self.fixed is not None:
            self.measured = self.truth = self.fixed


class DipOnce(sim.KinematicEpisode):
    """handover_safety's scale is 0 on the third tick of a leg only (one noisy sample)."""

    def _scale(self):
        self.calls = getattr(self, "calls", 0) + 1
        return 0.0 if self.calls == 3 else super()._scale()


def _leg_back(episode_class):
    episode = episode_class(_spec(), CFG, _v2())
    episode._set_phase(sim.TRANSIT)  # the window counts the stops
    target = (episode.base[0] - 0.3, episode.base[1], episode.base[2])
    return episode, episode._leg(target)


def test_a_leg_whose_clearance_dips_under_the_stop_distance_for_one_tick_arrives():
    plain, plain_arrived = _leg_back(sim.KinematicEpisode)
    dipped, dipped_arrived = _leg_back(DipOnce)

    assert plain_arrived and dipped_arrived
    assert dipped.now == pytest.approx(plain.now + sim.SimTiming().tick_sec)
    assert dipped.metrics.values["safety_stops"] == 1 and dipped.metrics._safety == "OK"
    assert plain.metrics.values["safety_stops"] == 0


def test_a_leg_held_under_the_stop_distance_stands_to_the_drive_timeout_and_stops():
    person = _person_at(0.0)
    episode = StillPerson(_spec(), CFG, _v2(), person=person)
    episode._set_phase(sim.TRANSIT)
    episode.base = core.standoff_pose(person, 0.0, 0.0, 0.0, CFG)  # front edge at the knees
    assert core.footprint_clearance(episode.base, CFG.footprint, person, CFG) < CFG.stop_distance
    start = episode.now

    arrived = episode._leg((episode.base[0] + 0.5, episode.base[1], episode.base[2]))

    assert not arrived
    assert episode.now - start == pytest.approx(sim.SimTiming().drive_timeout_sec)
    assert episode.metrics.values["safety_stops"] == 1
    assert episode.metrics._safety == sim.STOP_REASON


def test_an_mpc_move_into_the_person_holds_the_base_at_the_stop_distance():
    person = _person_at(0.0)
    episode = StillPerson(_spec(), CFG, _v2(), person=person)
    episode._set_phase(sim.TRANSIT)
    start = core.standoff_pose(person, 0.0, 0.9, 0.0, CFG)
    end = core.standoff_pose(person, 0.0, 0.3, 0.0, CFG)
    assert core.footprint_clearance(start, CFG.footprint, person, CFG) > CFG.stop_distance
    assert core.footprint_clearance(end, CFG.footprint, person, CFG) < 0.0
    episode.base, began = start, episode.now
    seconds, tick = 5.0, sim.SimTiming().tick_sec
    step = math.dist(start[:2], end[:2]) / round(seconds / tick)

    episode._mpc_move(end, seconds)

    clearance = core.footprint_clearance(episode.base, CFG.footprint, person, CFG)
    assert CFG.stop_distance - step - 1e-9 <= clearance < CFG.stop_distance
    assert episode.now - began == pytest.approx(seconds)  # the reach still lasts its time
    assert episode.metrics.values["safety_stops"] == 1 and episode._speed == 0.0


def test_an_mpc_move_away_from_a_near_person_is_not_held_once_clear():
    person = _person_at(0.0)
    episode = StillPerson(_spec(), CFG, _v2(), person=person)
    start = core.standoff_pose(person, 0.0, 0.3, 0.0, CFG)
    end = core.standoff_pose(person, 0.0, 0.9, 0.0, CFG)
    episode.base = start

    episode._mpc_move(end, 5.0)

    # Held while under the stop distance (all of it here): the base never reaches the end.
    assert episode.base == start


def _wait_episode(facing_deg, turn_deg, rechoices=0):
    chosen_for = _person_at(facing_deg)
    standoff = next(s for s in core.candidates(chosen_for, CFG)
                    if (round(math.degrees(s.bearing)), s.distance) == (60, 0.7))
    episode = StillPerson(_spec(), CFG, _v2(), person=_person_at(facing_deg + turn_deg))
    episode.standoff, episode.rechoices = standoff, rechoices
    episode.facing_at_choice = chosen_for.facing
    return episode, standoff


def _wait(episode, seconds):
    """Answer WAIT at the pre-standoff for `seconds`; the loop's answer and time, or None."""
    loop, start = episode._await_hand(), episode.now
    try:
        point = next(loop)
        while episode.now - start < seconds - 1e-9:
            assert point.kind == sim.WAIT_POINT
            point = loop.send(core.WAIT)
    except StopIteration as done:
        return done.value, episode.now - start
    return None


def test_a_standoff_made_non_free_by_a_30_deg_turn_is_rechosen_after_the_hold():
    episode, standoff = _wait_episode(30.0, 30.0)
    assert not core.is_free(standoff.pose, episode.measured, CFG)

    answer, waited = _wait(episode, 5.0)

    assert answer == sim.RECHOOSE
    assert waited == pytest.approx(core.NON_FREE_HOLD_SEC)


def test_a_free_standoff_or_no_rechoice_left_asks_the_decisions():
    free, _ = _wait_episode(30.0, 0.0)
    spent, _ = _wait_episode(30.0, 30.0, rechoices=CFG.max_rechoices)

    for episode in (free, spent):
        assert _wait(episode, 2.0) is None  # still waiting: the decisions answer


class Flicker(StillPerson):
    """The measured person turned on every other tick only (noise, not a turn)."""

    def _sample(self):
        super()._sample()
        if getattr(self, "turned", None) is not None and self.ticks % 2:
            self.measured = self.turned


def test_a_standoff_non_free_on_some_polls_only_is_not_rechosen():
    episode, standoff = _wait_episode(30.0, 0.0)
    flicker = Flicker(_spec(), CFG, _v2(), person=_person_at(30.0))
    flicker.turned = _person_at(60.0)
    flicker.standoff, flicker.facing_at_choice = standoff, math.radians(30.0)

    assert _wait(flicker, 3.0) is None


def test_a_route_via_a_fallback_heading_costs_the_two_waypoint_planning_time():
    episode = sim.KinematicEpisode(_spec(), CFG, _v2())
    t = sim.SimTiming()
    start, goal = sim.NAV_AWAY_POSE, (0.9, -2.1, 1.86)

    fallback = episode._plan_sec(start, goal, ((0.54, -2.1, 3 * math.pi / 4), goal))
    default = episode._plan_sec(start, goal, ((0.54, -2.1, start[2]), goal))

    assert fallback == t.plan_two_waypoint_sec and default == t.plan_one_waypoint_sec
