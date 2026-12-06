"""
Unit tests for scripts/handover_withdrawal.py: the monitor and the withdrawal's driver.

A node without a graph, as in test_handover_baseline.py: its actions only record,
a fake world keeps the clock, the measured person, the base and the tool. The
tool follows the last target at once (or stays, for a hand that never comes back).
"""

import importlib.util
import json
import math
from pathlib import Path
from types import SimpleNamespace

import pytest
import rclpy
from rclpy.parameter import Parameter

PKG = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location("handover_withdrawal",
                                               PKG / "scripts" / "handover_withdrawal.py")
wd = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(wd)
base, core, cc = wd.base, wd.core, wd.cc
_log_spec = importlib.util.spec_from_file_location(
    "handover_withdrawal_log", PKG / "scripts" / "handover_withdrawal_log.py")
wl = importlib.util.module_from_spec(_log_spec)
_log_spec.loader.exec_module(wl)

PERSON_XY = (0.504, -0.858)
SPIN_SEC = 0.05
REACH_SEC = 6.0  # the fake reach reports REACHED this long after its target
LEG_CYCLES = 30  # the fake BASE_BACK leg: cycles of 0.05 s before it arrives
EXTENDED = [0.4] * 6  # arm joints during a reach: not the carry pose
RETREAT = ["MPC: back off", "arm back to MoveIt", "base back to navigation", "carry pose",
           "back to the pre-standoff", "drive away"]


def _valid_false(at, clock="delivery"):
    return {"field": "valid", "value": False, "clock": clock, "from": at, "to": None}


class _World:
    """The node clock, the person, the base pose, the tool and the arm joints."""

    def __init__(self, tool_follows=True, take_after=0.0, reach_progress=None):
        self.t = 0.0
        self.take_after = take_after  # seconds from the reach's end to the take
        self.reached_at = None
        self.reach_progress = reach_progress  # None: the tool is at the target at once
        self.base = (0.0, 0.0, 0.0)
        # No tool pose before the reach unless the reach is a partial one: the driver
        # then slides the full retreat distance, as it does without a reach origin.
        self.tcp = None if reach_progress is None else (0.0, 0.0, 0.5)
        self.joints = None
        self.tool_follows = tool_follows
        self.node = None

    def spin(self, *args, **kwargs):
        self.t = round(self.t + SPIN_SEC, 6)
        if self.reached_at is not None and self.t >= self.reached_at + self.take_after:
            self.node._take = True  # the measured take, as the node's subscription sets it

    def person(self):
        return core.PersonState(*PERSON_XY, 0.0, (0.0, 0.0, 0.0), self.t >= 1.0,
                                self.t >= 1.0, self.t)


@pytest.fixture
def driven(monkeypatch):
    """Return a factory of (node, log, world): an executing node whose actions only record."""
    rclpy.init()
    nodes = []

    def make(script=(), world=None, **parameters):
        world = world or _World()
        parameters.setdefault("mechanism", "P-M")
        overrides = [Parameter(name, value=value) for name, value in parameters.items()]
        overrides += [Parameter("execute", value=True),
                      Parameter("poll_script", value=json.dumps(list(script)))]
        node = wd.HandoverWithdrawal(parameter_overrides=overrides)
        nodes.append(node)
        world.node = node
        log = SimpleNamespace(calls=[], events=[], scales=[], targets=[], phases=[],
                              retreats=[])

        def record(kind, value=None):
            log.calls.append((kind, value))
            return True

        def reach_pose(position, yaw, label):
            record("target", label)
            world.joints = EXTENDED
            if world.reach_progress is None:
                world.tcp = tuple(position)
            else:  # a reach that has only advanced this far along the approach
                x, y, z = world.tcp
                world.tcp = (x + world.reach_progress * math.cos(yaw),
                             y + world.reach_progress * math.sin(yaw), z)
            done_at = world.reached_at = world.t + REACH_SEC
            return node._spin_until(lambda: world.t >= done_at, 30.0)

        def drive_to_pose(pose, label, speed=None):
            record("drive", label)
            if label.startswith("withdraw"):
                log.retreats.append((node.base_tolerances, node._base_back_budget))
                try:
                    for _ in range(LEG_CYCLES):
                        world.spin()
                        node.leg_cycle((0.0, 0.0, 0.0))
                finally:
                    record("stop")
            world.base = tuple(pose)
            return True

        def move_arm(label, joints):
            world.joints = list(joints)
            return record("arm", label)

        def target(msg):
            p = msg.pose.position
            log.targets.append((world.t, (p.x, p.y, p.z)))
            if world.tool_follows:
                world.tcp = (p.x, p.y, p.z)

        def switch_arm(self, stream, strict=True):
            return record("stream", stream)

        monkeypatch.setattr(wd.reach.WbmpcReachDemo, "switch_arm", switch_arm)
        monkeypatch.setattr(rclpy, "spin_once", world.spin)
        for name, fake in {
            "_clock_sec": lambda: world.t, "person": world.person,
            "_odom_pose": lambda: world.base, "_tcp_in_odom": lambda: world.tcp,
            "_arm_positions": lambda: world.joints,
            "_wait_servers": lambda: None, "_wait_reach_servers": lambda: None,
            "_log_approach": lambda plan: None, "move_to_joint_state": move_arm,
            "set_gripper": lambda position, label: record("gripper", label),
            "grasp": lambda attach: record("grasp", attach),
            "drive_to_pose": drive_to_pose, "reach_pose": reach_pose,
            "slide": lambda start, end, yaw, speed, label: record("slide", label),
            "set_base_owner": lambda manipulate: record("base", manipulate),
            "stop_base": lambda: record("stop"), "_cancel_nav_goal": lambda: None,
            "publish_box": lambda standoff: record("box"),
            "_call": lambda client, request, label: (
                record("permit", label) and SimpleNamespace(success=True, message="permit")),
        }.items():
            monkeypatch.setattr(node, name, fake)
        node._offer_pub = SimpleNamespace(publish=target, get_subscription_count=lambda: 1)
        node._target_pub = node._offer_pub
        node._scale_pub = SimpleNamespace(
            publish=lambda msg: log.scales.append((world.t, msg.data)))
        node._phase_pub = SimpleNamespace(publish=lambda msg: log.phases.append(msg.data))
        node._event_pub = SimpleNamespace(
            publish=lambda msg: log.events.append(json.loads(msg.data)))
        return node, log, world

    yield make
    for node in nodes:
        node.destroy_node()
    rclpy.shutdown()


def _names(log):
    return [(e["event"], e["leg"]) for e in log.events]


FULL_WITHDRAWAL = [
    ("request", "HAND_BACK"), ("leg_start", "HAND_BACK"), ("leg_end", "HAND_BACK"),
    ("leg_start", "CARRY"), ("leg_end", "CARRY"),
    ("leg_start", "BASE_BACK"), ("leg_end", "BASE_BACK"), ("returned", None)]


# ---- poll_script --------------------------------------------------------------------------


def test_an_empty_script_has_no_override():
    assert wd.parse_script("") == () and wd.parse_script("[]") == ()


def test_an_override_holds_from_its_start_to_its_end_on_its_clock():
    script = wd.parse_script(json.dumps([
        {"field": "valid", "value": False, "clock": "delivery", "from": 2.0, "to": 4.0},
        {"field": "pre_free", "value": False, "clock": "BASE_BACK", "from": 0.0, "to": None}]))
    clocks = {"delivery": 10.0}

    assert wd.overridden(script, clocks, 11.9) == {}
    assert wd.overridden(script, clocks, 12.0) == {"valid": False}
    assert wd.overridden(script, clocks, 14.0) == {}
    assert wd.overridden(script, {**clocks, "BASE_BACK": 20.0}, 99.0) == {"pre_free": False}


@pytest.mark.parametrize("text", [
    "{", "{}", '[{"field": "speed", "value": false, "clock": "delivery", "from": 0}]',
    '[{"field": "valid", "value": 0, "clock": "delivery", "from": 0}]',
    '[{"field": "valid", "value": false, "clock": "reach", "from": 0}]',
    '[{"field": "valid", "value": false, "clock": "delivery", "from": -1}]',
    '[{"field": "valid", "value": false, "clock": "delivery", "from": 2, "to": 1}]',
    '[{"field": "valid", "value": false, "clock": "delivery", "from": 0, "at": 1}]'])
def test_a_malformed_script_is_refused(text):
    with pytest.raises(ValueError):
        wd.parse_script(text)


# ---- the delivery under the monitor -------------------------------------------------------


def test_the_mechanism_off_is_the_plain_baseline(driven):
    node, log, _ = driven([_valid_false(1.0)], mechanism="off")

    assert node.run()

    assert log.phases[-1] == "DONE: handover" and log.events == []
    assert node.captions[-len(RETREAT):] == RETREAT


def test_a_valid_reach_is_the_baselines_episode_call_for_call(driven):
    off, off_log, _ = driven(mechanism="off")
    assert off.run()
    node, log, _ = driven()

    assert node.run()

    assert log.phases[-1] == "DONE: handover" and log.events == []
    assert (log.calls, log.phases, node.captions) == (off_log.calls, off_log.phases,
                                                      off.captions)
    assert log.targets == []  # no target of the withdrawal's own


def test_an_invalid_reach_is_withdrawn_leg_by_leg(driven):
    node, log, world = driven([_valid_false(1.0)])

    assert node.run()

    assert _names(log) == FULL_WITHDRAWAL
    assert log.phases[-2:] == ["RETREAT", "DONE: withdrawn"]
    assert ("permit", "release permit") not in log.calls and ("slide", "MPC: back off") \
        not in log.calls
    after = log.calls[log.calls.index(("target", "MPC: offer")):]
    assert after[:6] == [("target", "MPC: offer"), ("stream", False), ("base", False),
                         ("arm", "carry pose"), ("drive", "withdraw to the pre-standoff"),
                         ("stop", None)]
    # After RETURNED only the drive away is left of the baseline's retreat.
    drives = [label for kind, label in after[6:] if kind == "drive"]
    assert drives and drives[-1] == "drive away"
    assert all(label.startswith("drive away") for label in drives)
    assert not [call for call in after[6:] if call[0] in ("arm", "slide", "target")]
    assert world.base == tuple(node._away())


def test_a_withdrawn_episode_ends_with_the_baselines_own_cleanup(driven):
    off, off_log, _ = driven(mechanism="off")
    off.run()
    node, log, _ = driven([_valid_false(1.0)])
    node.run()

    def tail(calls):
        last_drive = max(i for i, call in enumerate(calls) if call[0] == "drive")
        return calls[last_drive + 1:]

    assert tail(log.calls) == tail(off_log.calls)


def test_the_request_comes_on_the_first_poll_that_is_not_valid(driven):
    node, log, _ = driven([_valid_false(1.0)])
    node.run()

    delivery = node._clocks["delivery"]
    request = log.events[0]

    assert request["event"] == "request" and request["attempt"] == 1
    assert request["t"] - delivery == pytest.approx(1.0, abs=wd.POLL_SEC + 1e-6)


def test_hand_back_slides_from_the_measured_tool_back_along_the_approach(driven):
    node, log, _ = driven([_valid_false(1.0)])
    node.run()

    (_, first), (_, last) = log.targets[0], log.targets[-1]
    position, yaw = node._episode.target
    travelled = (position[0] - last[0], position[1] - last[1])

    # The first target leads the measured tool by hand_back_lead: outside the MPC's
    # tolerance, so the MPC does not answer REACHED to a target under its tool.
    assert math.dist(first, position) == pytest.approx(wd.HAND_BACK_LEAD_M, abs=1e-6)
    assert wd.HAND_BACK_LEAD_M > 0.015  # position_tolerance of the handover launch
    back = (position[0] - first[0], position[1] - first[1])
    assert math.atan2(back[1], back[0]) == pytest.approx(yaw, abs=1e-6)
    # The leg ends on the measured tool, within the tolerance of the slide's end.
    assert math.hypot(*travelled) == pytest.approx(
        base.RETREAT_DISTANCE_M, abs=wd.HAND_BACK_TOLERANCE_M + 1e-6)
    assert math.atan2(travelled[1], travelled[0]) == pytest.approx(yaw, abs=1e-6)
    assert last[2] == pytest.approx(position[2])
    start, end = (next(e["t"] for e in log.events if e["event"] == name and e["leg"] == "HAND_BACK")
                  for name in ("leg_start", "leg_end"))
    # A tool that follows its target at once is there early by the lead, and the leg
    # ends inside the tolerance of the slide's end.
    early = (wd.HAND_BACK_LEAD_M + wd.HAND_BACK_TOLERANCE_M) / base.RETREAT_SPEED_MPS
    assert end - start == pytest.approx(
        base.RETREAT_DISTANCE_M / base.RETREAT_SPEED_MPS - early, abs=0.15)


def test_an_early_request_slides_back_no_further_than_the_reach_advanced(driven):
    node, log, world = driven([_valid_false(1.0)], world=_World(reach_progress=0.04))
    origin = world.tcp
    world.tool_follows = True

    assert node.run()

    _, yaw = node._episode.target
    along = [(x - origin[0]) * math.cos(yaw) + (y - origin[1]) * math.sin(yaw)
             for _, (x, y, _) in log.targets]
    assert along and max(along) <= 0.04 + 1e-9  # no target is ahead of the measured tool
    assert min(along) >= -1e-9  # and none behind where the reach began
    assert _names(log) == FULL_WITHDRAWAL


def test_a_turn_while_waiting_for_the_take_is_withdrawn_and_nothing_is_released(driven):
    # The commitment lasts to the release: 2 s after the reach ended, no take yet.
    node, log, _ = driven([_valid_false(REACH_SEC + 2.0)], world=_World(take_after=1e9))

    assert node.run()

    assert "WAIT" in log.phases
    assert _names(log) == FULL_WITHDRAWAL
    assert ("permit", "release permit") not in log.calls
    assert log.phases[-1] == "DONE: withdrawn"


def test_a_request_can_be_timed_from_the_end_of_the_reach(driven):
    node, log, _ = driven([_valid_false(0.5, clock="reached")], world=_World(take_after=1e9))

    assert node.run()

    request = log.events[0]
    assert request["t"] - node._clocks["reached"] == pytest.approx(0.5, abs=wd.POLL_SEC + 1e-6)
    assert node._clocks["reached"] - node._clocks["delivery"] == pytest.approx(
        REACH_SEC, abs=2 * SPIN_SEC)
    assert _names(log) == FULL_WITHDRAWAL


def test_a_take_in_time_releases_under_the_monitor(driven):
    node, log, _ = driven(world=_World(take_after=3.0))

    assert node.run()

    assert log.events == [] and ("permit", "release permit") in log.calls
    assert log.phases[-1] == "DONE: handover"


def test_a_valid_watched_delivery_keeps_its_poll_count(driven):
    # A delivery the monitor finds valid leaves no event: the count shows that it polled.
    node, log, _ = driven(world=_World(take_after=3.0))

    assert node.run()

    assert log.events == [] and len(node.poll_counts) == 1
    assert node.poll_counts[0] >= int(REACH_SEC / wd.POLL_SEC) - 1  # 20 Hz through the reach


def test_after_a_return_each_delivery_keeps_its_own_poll_count(driven):
    node, _, _ = driven([_valid_false(1.0)], mechanism="P-AM", rule_version=2)

    assert node.run()

    first, second = node.poll_counts
    assert 1 <= first <= int(1.0 / wd.POLL_SEC) + 2  # up to the request at 1 s
    assert second >= int(REACH_SEC / wd.POLL_SEC) - 1


def test_a_hard_layer_stop_keeps_the_monitor_out(driven):
    node, log, _ = driven([_valid_false(1.0)])
    node._safety_state = "STOP: person within the stop distance"

    node.run()

    assert log.events == []  # the hard layer's outcome stands: no withdrawal is requested


# ---- the two routes into the MPC, and the governor's pause --------------------------------


def test_the_governors_scale_replaces_the_decisions_request_while_it_holds(driven):
    node, log, world = driven()
    world.t = 5.0

    node._governor_scale = 0.0
    node._request_scale()
    node._governor_scale = None
    node._request_scale()

    assert log.scales[0] == (5.0, 0.0)
    assert len(log.scales) == 2 and log.scales[1][1] > 0.0  # the decision's own again


def test_retargeting_while_tracking_requests_no_pause(driven):
    node, log, _ = driven([_valid_false(1.0)])
    node.run()

    assert log.scales == []  # the scale timer does not run without a graph


def test_a_governor_pause_is_restored_when_the_withdrawal_starts(driven):
    pause = {"field": "pause", "value": True, "clock": "delivery", "from": 0.5, "to": None}
    node, log, world = driven([pause, _valid_false(1.5)])
    held = []
    step = cc.step

    def watched(state, poll):
        held.append((poll.now - node._clocks["delivery"], node._governor_scale))
        return step(state, poll)

    cc.step = watched
    try:
        node.run()
    finally:
        cc.step = step

    during = [scale for t, scale in held if 0.6 <= t < 1.4]
    assert during and set(during) == {0.0}
    assert [scale for t, scale in held if t < 0.4] and all(
        scale is None for t, scale in held if t < 0.4)
    after_start = [scale for t, scale in held if t > 1.7]
    assert after_start and set(after_start) == {None}
    assert _names(log) == FULL_WITHDRAWAL


# ---- the interruption checks --------------------------------------------------------------


def test_a_cancel_during_hand_back_stops_the_slide_and_a_recovery_starts_it_again(driven):
    blocked = {"field": "pre_free", "value": False, "clock": "HAND_BACK", "from": 1.0,
               "to": 2.0}
    unrecoverable = {"field": "recoverable", "value": False, "clock": "HAND_BACK",
                     "from": 1.0, "to": 2.0}
    node, log, _ = driven([_valid_false(1.0), blocked, unrecoverable])

    assert node.run()

    names = _names(log)
    cancel = names.index(("cancel", None))
    assert names[:cancel] == [("request", "HAND_BACK"), ("leg_start", "HAND_BACK")]
    assert names[cancel + 1:] == FULL_WITHDRAWAL
    cancelled_at = log.events[cancel]["t"]
    resumed_at = log.events[cancel + 1]["t"]
    assert not [t for t, _ in log.targets if cancelled_at < t < resumed_at]  # the tool stays
    assert log.events[cancel + 1]["attempt"] == 2
    assert log.phases[-1] == "DONE: withdrawn"


def test_a_cancel_during_base_back_stops_the_base_and_resumes_at_base_back(driven):
    blocked = {"field": "pre_free", "value": False, "clock": "BASE_BACK", "from": 0.5,
               "to": 1.5}
    unrecoverable = {"field": "recoverable", "value": False, "clock": "BASE_BACK",
                     "from": 0.5, "to": 1.5}
    node, log, _ = driven([_valid_false(1.0), blocked, unrecoverable])

    assert node.run()

    names = _names(log)
    cancel = names.index(("cancel", None))
    assert names[:cancel] == FULL_WITHDRAWAL[:6]
    # The arm is at carry: the recovery does not repeat HAND_BACK and CARRY.
    assert names[cancel + 1:] == [("request", "BASE_BACK"), ("leg_start", "BASE_BACK"),
                                  ("leg_end", "BASE_BACK"), ("returned", None)]
    assert log.calls.count(("arm", "carry pose")) == 3  # the pick's two and CARRY's one
    stops = [i for i, call in enumerate(log.calls) if call == ("stop", None)]
    assert len(stops) >= 2  # the cancelled leg stopped the base, and the cancel itself


def test_base_back_drives_within_the_retreat_tolerances_and_restores_the_grasps(driven):
    node, log, _ = driven([_valid_false(1.0)])

    assert node.run()

    assert [tolerances for tolerances, _ in log.retreats] == [cc.RETREAT_TOLERANCES]
    assert node.base_tolerances == wd.pick.BASE_TOLERANCES  # the next leg is the baseline's


def test_base_back_plans_its_route_and_fixes_its_budget_once_per_start(driven, monkeypatch):
    node, log, world = driven([_valid_false(1.0)])
    pre = {}
    planned = []

    plain_route = node.route

    def route(pose, label):
        if not label.startswith("withdraw"):
            return plain_route(pose, label)
        planned.append(label)
        pre["start"], pre["pose"] = world.base, tuple(pose)
        pre["via"] = (world.base[0] + 0.3, world.base[1], world.base[2])
        return (pre["via"], pre["pose"])

    monkeypatch.setattr(node, "route", route)

    assert node.run()

    scale = node.cfg.ramp.scale_near
    expected = cc.base_back_budget(
        pre["start"], (pre["via"], pre["pose"]),
        wd.sim.GATE_SPEED_MPS * scale, wd.sim.GATE_YAW_RATE_RPS * scale)
    assert planned == ["withdraw to the pre-standoff"]  # once, not once per via-point
    budgets = [budget for _, budget in log.retreats]
    assert budgets == [pytest.approx(expected)] * 2  # the same for both legs of the route
    assert expected > 2 * cc.BASE_BACK_MARGIN_SEC + 0.3 / (wd.sim.GATE_SPEED_MPS * scale) - 1e-9


def test_a_reach_that_cannot_be_withdrawn_pauses_and_ends_commit_aborted(driven):
    unrecoverable = {"field": "recoverable", "value": False, "clock": "delivery",
                     "from": 0.0, "to": None}
    node, log, _ = driven([_valid_false(1.0), unrecoverable])

    assert node.run()

    assert _names(log) == [("pause", None), ("aborted", None)]
    assert log.events[1]["t"] - log.events[0]["t"] == pytest.approx(
        cc.ABORT_WAIT_SEC, abs=2 * wd.POLL_SEC)
    assert log.phases[-2:] == ["RETREAT", "DONE: commit_aborted"]
    assert node.captions[-len(RETREAT):] == RETREAT  # the baseline's retreat runs


def test_a_hand_that_never_comes_back_times_out_twice_and_aborts(driven):
    node, log, _ = driven([_valid_false(1.0)], world=_World(tool_follows=False))

    assert node.run()

    names = _names(log)
    assert names.count(("request", "HAND_BACK")) == 2 and names.count(("cancel", None)) == 2
    assert names[-1] == ("aborted", None)
    first, second = (e["t"] for e in log.events if e["event"] == "request")
    cancels = [e["t"] for e in log.events if e["event"] == "cancel"]
    assert cancels[0] - first == pytest.approx(cc.HAND_BACK_BUDGET_SEC, abs=0.2)
    assert cancels[1] - second == pytest.approx(cc.HAND_BACK_BUDGET_SEC, abs=0.2)
    assert log.phases[-1] == "DONE: commit_aborted"


# ---- the protocol, the admission, the second delivery (R026, items 2 and 3) ---------------


@pytest.mark.parametrize("mechanism", ["P0", "P-A"])
def test_the_protocol_mechanisms_deliver_without_a_monitor(driven, mechanism):
    node, log, _ = driven(mechanism=mechanism, rule_version=2)

    assert node.run()

    assert log.phases[-1] == "DONE: handover" and log.events == []
    assert node.captions[-len(RETREAT):] == RETREAT


def test_every_answer_under_the_protocol_is_one_of_its_valid_answers(driven, monkeypatch):
    seen, answer_of = [], wd.contract_sim.answer_of

    def spy(decisions, point):
        answer = answer_of(decisions, point)
        seen.append((point.kind, point.admit, point.allowed, answer))
        return answer

    monkeypatch.setattr(wd.contract_sim, "answer_of", spy)
    node, _, _ = driven(mechanism="P-A", rule_version=2)
    node.run()

    assert seen[0][0] == wd.sim.CHOOSE and seen[0][1] is not None  # the admission is given
    waits = [(allowed, answer) for kind, _, allowed, answer in seen if kind == wd.sim.WAIT_POINT]
    assert waits and all(answer in allowed for allowed, answer in waits)
    assert waits[-1][1] == core.OFFER


def test_p0_gives_no_admission_to_the_choice(driven, monkeypatch):
    seen, answer_of = [], wd.contract_sim.answer_of
    monkeypatch.setattr(wd.contract_sim, "answer_of",
                        lambda decisions, point: seen.append(point) or answer_of(decisions, point))
    node, _, _ = driven(mechanism="P0", rule_version=2)
    node.run()

    assert seen[0].kind == wd.sim.CHOOSE and seen[0].admit is None


def test_an_admission_that_takes_no_standoff_ends_the_episode_no_standoff(driven, monkeypatch):
    monkeypatch.setattr(wd, "admits", lambda *args: False)
    node, log, _ = driven(mechanism="P-A", rule_version=2)

    assert node.run()

    assert log.phases[-1] == "DONE: no_standoff"
    assert ("target", "MPC: offer") not in log.calls


def test_the_refresh_is_an_event_the_log_and_the_recorder_take():
    assert wd.REFRESH == wl.REFRESH
    assert wd.REFRESH in wl.EVENTS


def test_a_refused_delivery_is_refreshed_outside_max_rechoices(driven, monkeypatch):
    node, log, _ = driven(mechanism="P-A", rule_version=2)
    monkeypatch.setattr(wd, "delivery_admitted", lambda *args: node._refreshes >= 1)

    assert node.run()

    assert _names(log) == [("refresh", None)]
    assert log.phases.count("TRANSIT") == 2 and log.phases[-1] == "DONE: handover"
    assert node._episode.rechoices == 0


def test_after_a_return_the_forced_refresh_delivers_again(driven):
    # The poll script holds during the first delivery only: the second is polled as measured.
    node, log, _ = driven([_valid_false(1.0)], mechanism="P-AM", rule_version=2)

    assert node.run()

    assert _names(log) == FULL_WITHDRAWAL + [("refresh", None)]
    assert log.phases.count("TRANSIT") == 2 and log.phases.count("OFFER") == 2
    assert log.phases[-1] == "DONE: handover"
    assert log.calls.count(("target", "MPC: offer")) == 2
    assert node.captions[-len(RETREAT):] == RETREAT  # after the second delivery: the baseline's


def test_with_no_refresh_left_a_return_aborts(driven, monkeypatch):
    monkeypatch.setattr(wd.cc, "REFRESH_BUDGET", 0)
    node, log, world = driven([_valid_false(1.0)], mechanism="P-AM", rule_version=2)

    assert node.run()

    assert _names(log) == FULL_WITHDRAWAL
    assert log.phases[-2:] == ["RETREAT", "DONE: commit_aborted"]
    assert log.calls.count(("target", "MPC: offer")) == 1
    assert world.base == tuple(node._away())


def test_p_m_keeps_g0s_driver_a_return_ends_withdrawn(driven, monkeypatch):
    seen, answer_of = [], wd.contract_sim.answer_of
    monkeypatch.setattr(wd.contract_sim, "answer_of",
                        lambda decisions, point: seen.append(point) or answer_of(decisions, point))
    node, log, _ = driven([_valid_false(1.0)], mechanism="P-M", rule_version=2)

    assert node.run()

    assert seen == [] and _names(log) == FULL_WITHDRAWAL
    assert log.phases[-1] == "DONE: withdrawn"


# ---- parameters ---------------------------------------------------------------------------


@pytest.mark.parametrize("parameters", [
    {"mechanism": "P-X"}, {"hand_back_lead": -0.01}, {"m_park": -0.01}])
def test_a_bad_parameter_is_refused_at_start(driven, parameters):
    with pytest.raises(ValueError):
        driven(**parameters)


def test_the_kinematic_slide_is_short_by_the_drivers_lead_and_tolerance():
    assert wd.contract_sim.HAND_BACK_SHORT_M == pytest.approx(
        wd.HAND_BACK_LEAD_M + wd.HAND_BACK_TOLERANCE_M)
