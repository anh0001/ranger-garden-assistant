#!/usr/bin/env python3
"""
The handover baseline under a commitment contract's monitor, in Gazebo (Stage 4).

HandoverWithdrawal is handover_baseline.HandoverBaseline whose delivery (the
reach, the wait for the take) is polled by handover_commitment.step, the same
state machine the kinematic episode runs (handover_contract_episode.py). When a
poll finds the commitment not valid the reach ends and the withdrawal runs:

  HAND_BACK  targets that move back along the approach by retreat_distance from
             the MEASURED tool pose, on ~/target_request, the first already
             hand_back_lead back (outside the MPC's tolerance, so the MPC does
             not hold REACHED while the target creeps out of it); complete when
             the measured tool is within hand_back_tolerance of the slide's end
             (the MPC's reported state is not used)
  CARRY      the arm back to the trajectory controller, the base to navigation,
             the planned motion to the carry pose; not interrupted
  BASE_BACK  the scripted legs to the pre-standoff along the route search,
             planned once when the leg starts (its budget is the contract's
             base_back_budget of that route) and ended within its RETREAT_TOLERANCES,
             not the grasp's; the leg's per-cycle hook polls and ends it on a
             cancellation

Under P-M (G0's driver, unchanged) RETURNED ends the episode with the outcome
`withdrawn` (a drive away follows). Under P-AM it is followed, as in the
kinematic episode, by the forced refresh and the baseline's own choice, drive,
wait and approach, then a second delivery; with no refresh left the episode
ends `commit_aborted` (refine-logs/R026_PRESTATED.md, item 3). ABORTED ends it
`commit_aborted` after the baseline's retreat. A hard-layer stop keeps its own
outcome (`stopped`).

The delivery mode protocol and the admission (P0, P-A, P-AM; R026, item 2): the
choice and the wait at the pre-standoff ask the decisions through
handover_contract_episode.answer_of, the kinematic episode's own path, with
the admission (admits()) at the choice and the valid answers (wait_answers())
at the pre-standoff, computed from the measured person and the odometry pose
by the same pure functions (handover_commitment). A delivery the admission
refuses is refreshed outside max_rechoices while the refresh budget lasts.
The park pose is the kinematic model's prediction (a stated limit). P-M keeps
G0's driver: no protocol, as in G0.

Parameters (beside the baseline's):
  mechanism        off | P0 | P-A | P-M | P-AM (off: the plain baseline)
  m_park           the contract's margin in m
  hand_back_tolerance, hand_back_lead
  poll_script      G0's script: a JSON list of overrides of what a poll measures,
                   each {"field", "value", "clock", "from", "to"}:
                     field  valid | recoverable | pre_free (a poll's fields), or
                            pause (the governor requests scale 0 while it holds
                            and the reach is ACTIVE)
                     clock  delivery (the reach began) | request (the first
                            withdrawal request) | HAND_BACK | CARRY | BASE_BACK
                            (that leg first began); seconds of sim time on it
                     from, to  the override holds for from <= t < to (to: null =
                            for good)
                   The times are G0's pre-stated values: none is built in.

Events for the recorder and the bag, on ~/withdrawal (std_msgs/String, JSON):
  {"event": request | leg_start | leg_end | cancel | pause | returned | aborted,
   "leg": ..., "attempt": n, "t": sim seconds}

Simulation only. See refine-logs/FINAL_PROPOSAL.md, "The withdrawal".
"""

import importlib.util
import json
import math
from pathlib import Path
import time
from typing import Optional

import rclpy
from std_msgs.msg import Float64, String


def _load_sibling(name: str):
    # resolve(): with --symlink-install this file is a link into the source tree.
    path = Path(__file__).resolve().with_name(f"{name}.py")
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


base = _load_sibling("handover_baseline")
# The contract and the park pose's prediction. Their handover_core is another
# module instance than the baseline's: persons and poses pass by their fields.
contract_sim = _load_sibling("handover_contract_episode")
cc, sim = contract_sim.cc, contract_sim.sim
reach, core, pick = base.reach, base.core, base.pick

MECHANISMS = cc.MECHANISMS  # off, P0, P-A, P-M, P-AM
# The mechanisms whose choice and wait run the protocol here: P-M stays G0's driver.
PROTOCOL_MECHANISMS = (cc.P0, cc.P_A, cc.P_AM)
REFRESH = "refresh"  # the event of a refresh (counted into the row's `refreshes`)
# The park model of the admission and the commitment: the kinematic one (R026: a limit).
PARK_TIMING = sim.SimTiming()


def admits(option, person, need_place: bool, cfg, m_park: float, now: float) -> bool:
    """
    Whether the admission takes `option`: its reach from its pre-standoff would be valid.

    ContractEpisode._admit with the measured person passed in.
    """
    kind = cc.KIND_PLACE if need_place else cc.KIND_OFFER
    if kind == cc.KIND_OFFER and math.isinf(option.person_reach):  # a rule's raw option
        option = contract_sim.rules_v2.fit_offer(person, option, cfg) or option
    park = contract_sim.predict_park(option.pre_pose, option, person, kind, cfg, PARK_TIMING)
    if park is None:
        return False
    return cc.valid(cc.Commitment(kind, option.pose, park, person.facing, now), person, cfg,
                    m_park)


def delivery_admitted(standoff, base_pose, person, mode: str, cfg, m_park: float,
                      now: float) -> bool:
    """Whether the admission takes the delivery of `mode` from `base_pose` (_delivery_admitted)."""
    kind = cc.KIND_PLACE if mode == cc.MODE_SET_DOWN else cc.KIND_OFFER
    if kind == cc.KIND_PLACE and not standoff.place_ok:
        return True  # PLACE here re-chooses for the table: no reach is committed
    park = contract_sim.predict_park(base_pose, standoff, person, kind, cfg, PARK_TIMING)
    if park is None:
        return False
    return cc.valid(cc.Commitment(kind, standoff.pose, park, person.facing, now), person, cfg,
                    m_park)


def wait_answers(contract, person, base_pose, standoff, waited_sec: float,
                 place_available: bool, rechoices: int, refreshes: int, cfg,
                 now: float) -> tuple[frozenset, bool]:
    """
    The valid answers at the pre-standoff, and whether the admission blocks the delivery.

    ContractEpisode._point at a waiting point, with its state passed in.
    """
    mode, forced = cc.delivery_mode(bool(person.hand_extended), waited_sec, place_available,
                                    cfg)
    admitted = (mode is None or not contract.admission
                or delivery_admitted(standoff, base_pose, person, mode, cfg, contract.m_park,
                                     now))
    allowed = cc.allowed_answers(mode, forced, admitted, rechoices < cfg.max_rechoices,
                                 refreshes < cc.REFRESH_BUDGET)
    return allowed, not admitted


WITHDRAWN = "withdrawn"
ABORT_OUTCOME = contract_sim.ABORT_OUTCOME
POLL_SEC = 0.05  # 20 Hz
# Above the handover launch's MPC position tolerance (0.015 m): the MPC stops inside its
# own tolerance of the slide's end, so a tighter test here would never see the leg end.
HAND_BACK_TOLERANCE_M = 0.02
# The slide's first target is this far back: above the same MPC tolerance, so the MPC
# tracks from the first target on. At the retreat speed the target took 0.5 s to leave
# the tolerance, and a request made at REACHED moved the tool only after that (G0).
HAND_BACK_LEAD_M = 0.02
CARRY_TOLERANCE_RAD = 0.05
# The poll script is the kinematic episode's too: one parser, one set of clocks.
POLL_FIELDS, PAUSE_FIELD = contract_sim.POLL_FIELDS, contract_sim.PAUSE_FIELD
CLOCK_DELIVERY, CLOCK_REACHED, CLOCK_REQUEST = (
    contract_sim.CLOCK_DELIVERY, contract_sim.CLOCK_REACHED, contract_sim.CLOCK_REQUEST)
CLOCKS = contract_sim.CLOCKS
Override, parse_script, overridden = (
    contract_sim.Override, contract_sim.parse_script, contract_sim.overridden)


class _Invalidated(Exception):
    """The monitor left ACTIVE during the reach."""


class _LegEnded(Exception):
    """The monitor changed its state during BASE_BACK: the leg ends."""


class HandoverWithdrawal(base.HandoverBaseline):
    """handover_baseline with the contract's monitor and the withdrawal (module docstring)."""

    def __init__(self, decisions=None, **node_kwargs) -> None:
        super().__init__(decisions, **node_kwargs)
        p = self.declare_parameter
        mechanism = p("mechanism", cc.MECHANISM_OFF).value
        core.check_choice("mechanism", mechanism, MECHANISMS)
        self.contract = cc.Contract(mechanism, float(p("m_park", 0.0).value))
        self._hand_back_tolerance = float(p("hand_back_tolerance", HAND_BACK_TOLERANCE_M).value)
        self._hand_back_lead = float(p("hand_back_lead", HAND_BACK_LEAD_M).value)
        if self._hand_back_lead < 0.0:
            raise ValueError(f"hand_back_lead must not be negative, got {self._hand_back_lead}")
        self._base_back_budget: Optional[float] = None  # fixed when BASE_BACK starts
        self._script = parse_script(p("poll_script", "").value)
        self._event_pub = self.create_publisher(String, "~/withdrawal", 10)
        self._plan: Optional[pick.TransferPlan] = None
        self._commitment: Optional["cc.Commitment"] = None
        self._monitor: Optional["cc.MonitorState"] = None
        self._pending: tuple = ()
        self._watch = self._returned = False
        self._arm_streaming = False
        self._governor_scale: Optional[float] = None  # the governor's own request, or None
        self._clocks: dict = {}
        self._last_poll = -math.inf
        self._requests = 0  # withdrawal requests announced
        self._slide: Optional[tuple] = None  # HAND_BACK: start, end, yaw, began
        self._reach_origin: Optional[tuple] = None  # the tool before the reach
        # The protocol (P0, P-A, P-AM): the refreshes, the last wait's block, the options.
        self._protocol = self.contract.mechanism in PROTOCOL_MECHANISMS
        self._refreshes = 0
        self._blocked = False  # the last wait point's delivery was refused by the admission
        self._options: tuple = ()  # the free standoffs of the last choice
        self._deliveries = 0  # deliveries under the monitor; poll_script holds in the first
        # The polls of each watched delivery, logged at its end: a delivery the monitor
        # finds valid leaves no event, so the count is the record that it polled.
        self.poll_counts: list[int] = []

    # ---- what the node knows of itself --------------------------------------------------
    def switch_arm(self, stream: bool, strict: bool = True) -> bool:
        switched = super().switch_arm(stream, strict)
        if switched:
            self._arm_streaming = stream
        return switched

    def transfer_plan(self) -> "pick.TransferPlan":
        self._plan = super().transfer_plan()
        return self._plan

    def _request_scale(self) -> None:
        """The decision's speed scale, or the governor's own request while it holds one."""
        if self._governor_scale is None or not self.execute:
            super()._request_scale()
            return
        self._scale_pub.publish(Float64(data=self._governor_scale))

    def _arm_at_carry(self) -> bool:
        joints = self._arm_positions()
        if joints is None or self._plan is None:
            return False
        return all(abs(a - b) <= CARRY_TOLERANCE_RAD for a, b in zip(joints, self._plan.carry))

    def _emit(self, event: str, leg: Optional[str] = None) -> None:
        attempt = self._monitor.attempts if self._monitor is not None else 0
        record = json.dumps({"event": event, "leg": leg, "attempt": attempt,
                             "t": round(self._clock_sec(), 3)})
        self.get_logger().info(f"withdrawal: {record}")
        if self.execute:
            self._event_pub.publish(String(data=record))

    # ---- the poll -------------------------------------------------------------------------
    def _measure(self, leg_complete: bool = False, route_found: bool = True) -> "cc.Poll":
        """Return one poll: the measurements, then poll_script's overrides."""
        now = self._clock_sec()
        person, pose = self.person(), self._odom_pose()
        pre = self._episode.standoff.pre_pose
        known = person is not None and pose is not None
        values = {
            "valid": known and cc.valid(self._commitment, person, self.cfg,
                                        self.contract.m_park),
            "recoverable": known and cc.recoverable(pose, pre, person, self.cfg),
            "pre_free": known and route_found and cc.pre_standoff_free(pre, person, self.cfg),
        }
        # G0's script holds in the first delivery only: each delivery restarts the clocks.
        forced = overridden(self._script, self._clocks, now) if self._deliveries <= 1 else {}
        values.update({k: v for k, v in forced.items() if k in POLL_FIELDS})
        if self._monitor is not None and self._monitor.state == cc.ACTIVE:
            self._governor_scale = 0.0 if forced.get(PAUSE_FIELD, False) else None
        # While the MPC streams the arm it is not "at carry", wherever its joints are:
        # early in a reach they still read the carry pose, and the base is the MPC's.
        on_trajectory = not self._arm_streaming
        at_carry = on_trajectory and self._arm_at_carry()
        return cc.Poll(
            now=now, hard_stop=(self._safety_state or "").startswith(base.SAFETY_STOP),
            leg_complete=leg_complete, arm_at_carry=at_carry,
            arm_on_trajectory=on_trajectory and not at_carry,
            base_back_budget=self._base_back_budget, **values)

    def _due(self) -> bool:
        now = self._clock_sec()
        if now - self._last_poll < POLL_SEC - 1e-9:
            return False
        self._last_poll = now
        return True

    def _poll_reach(self) -> None:
        """Poll during the reach and the wait for the take; _Invalidated when ACTIVE ends."""
        if not self._watch or not self._due():
            return
        self.poll_counts[-1] += 1
        state, actions = cc.step(self._monitor, self._measure())
        if state != self._monitor:
            self._monitor, self._pending = state, actions
            raise _Invalidated()

    def _spin_until(self, done, timeout_sec: float) -> bool:
        def polled() -> bool:
            self._poll_reach()
            return done()

        return super()._spin_until(polled, timeout_sec)

    def _wait_clock(self, seconds: float, deadline: float) -> bool:
        """The base's wait on the node clock, in poll periods while the reach is watched."""
        if not self._watch:
            return super()._wait_clock(seconds, deadline)
        until = self._clock_sec() + seconds
        while True:
            self._poll_reach()
            left = until - self._clock_sec()
            if left <= 1e-9:
                return not self._faulted()
            if not super()._wait_clock(min(POLL_SEC, left), deadline):
                return False

    def await_take(self) -> bool:
        """The baseline's wait for the take, polled (the commitment lasts to the release)."""
        if not self.execute or not self._watch:
            return super().await_take()
        timeout = self.cfg.take_timeout_sec
        start = self._clock_sec()
        deadline = time.time() + timeout + base.TAKE_WAIT_WALL_MARGIN_SEC
        while rclpy.ok() and time.time() < deadline:
            if self._take:
                return True
            if self._clock_sec() - start >= timeout:
                break
            self._poll_reach()
            rclpy.spin_once(self, timeout_sec=reach.STATE_POLL_SEC)
        self.get_logger().warn(f"no take within {timeout:.0f} s: keeping the object")
        return False

    def set_phase(self, name: str, every_entry: bool = False) -> None:
        if name == base.RELEASE and self._watch:  # the commitment ends at the release
            self._watch, self._monitor = False, cc.released(self._monitor)
        if name == base.WAIT_PHASE and self._watch:
            self._clocks.setdefault(CLOCK_REACHED, self._clock_sec())
        super().set_phase(name, every_entry)

    # ---- the protocol and the admission (P0, P-A, P-AM) -------------------------------------
    def _decision_point(self, kind: str, episode, person, **contract) -> "sim.DecisionPoint":
        """The kinematic episode's decision point, from what this node measures now."""
        return sim.DecisionPoint(
            kind=kind, person=person, options=self._options, need_place=episode.need_place,
            waited_sec=episode.waited_sec, hand_extended=bool(person.hand_extended),
            place_available=episode.place_available,
            facing_at_choice=episode.facing_at_choice, rechoices=episode.rechoices,
            base=self._odom_pose(), standoff=episode.standoff, now=self._clock_sec(),
            **contract)

    def choose(self, episode):
        """The baseline's choice; under P-A and P-AM the decisions get the admission."""
        if not self._protocol:
            return super().choose(episode)
        person = self.person()
        if person is None:
            self.get_logger().warn("no measured person: no standoff")
            return None
        self._options = tuple(core.candidates(person, self.cfg))
        episode.place_available = any(s.offer_ok and s.place_ok for s in self._options)
        admit = None
        if self.contract.admission:
            need_place, now, m_park = episode.need_place, self._clock_sec(), self.contract.m_park

            def admit(option) -> bool:
                return admits(option, person, need_place, self.cfg, m_park, now)
        chosen = contract_sim.answer_of(
            self.decisions, self._decision_point(sim.CHOOSE, episode, person, admit=admit))
        if chosen is None:
            self.get_logger().warn(f"no standoff taken ({len(self._options)} free, "
                                   f"{self.contract.mechanism})")
            return None
        episode.standoff, episode.facing_at_choice = chosen, person.facing
        self.get_logger().info(
            f"standoff ({self.contract.mechanism}): bearing "
            f"{math.degrees(chosen.bearing):.0f} deg, {chosen.distance:.2f} m, base "
            f"{pick.format_pose(chosen.pose)}; {len(self._options)} free")
        return chosen

    def await_hand(self, episode) -> str:
        """The baseline's wait at the pre-standoff, answered inside the valid answers."""
        if not self._protocol or not self.execute:
            return super().await_hand(episode)
        start, deadline = self._clock_sec(), time.time() + base.HAND_WAIT_WALL_SEC
        non_free_since, self._blocked = None, False
        while rclpy.ok() and time.time() < deadline:
            person, now = self.person(), self._clock_sec()
            episode.waited_sec = now - start
            if person is not None and episode.rechoices < self.cfg.max_rechoices:
                # As the baseline: a standoff non-free on every poll for NON_FREE_HOLD_SEC.
                non_free_since = sim._non_free_since(
                    non_free_since, now, core.is_free(episode.standoff.pose, person, self.cfg))
                if (non_free_since is not None
                        and now - non_free_since >= core.NON_FREE_HOLD_SEC - 1e-9):
                    self.get_logger().info("the standoff is no longer free")
                    episode.rechoose_reason = "the standoff is no longer free"
                    return base.RECHOOSE
            if person is not None:
                answer = self._wait_answer(episode, person, now)
                if answer != core.WAIT:
                    return answer
            rclpy.spin_once(self, timeout_sec=reach.STATE_POLL_SEC)
        self.get_logger().error("no decision while waiting for the hand: out of time")
        return ""

    def _wait_answer(self, episode, person, now: float) -> str:
        """One waiting point: the valid answers, the decisions' answer inside them."""
        pose = self._odom_pose() or episode.standoff.pre_pose
        allowed, blocked = wait_answers(
            self.contract, person, pose, episode.standoff, episode.waited_sec,
            episode.place_available, episode.rechoices, self._refreshes, self.cfg, now)
        answer = contract_sim.answer_of(
            self.decisions, self._decision_point(sim.WAIT_POINT, episode, person,
                                                 allowed=allowed))
        if answer not in allowed:
            raise ValueError(f"not a valid answer under the contract: {answer!r} "
                             f"(valid: {sorted(allowed)})")
        if answer != core.WAIT:
            self._blocked = answer == base.RECHOOSE and blocked
        return answer

    def _transit(self, episode) -> Optional[str]:
        """The baseline's transit; a delivery the admission refused is refreshed."""
        if not self._protocol:
            return super()._transit(episode)
        while True:
            self.set_phase(base.TRANSIT, every_entry=True)
            standoff = self.choose(episode)
            if standoff is None:
                return None
            self._do("drive to the pre-standoff",
                     lambda: self.drive(standoff.pre_pose, "drive to the pre-standoff"))
            answer = self.await_hand(episode)
            if not answer:
                raise base.StepFailed("wait for the hand")
            if answer == base.RECHOOSE and self._blocked:
                self._refresh("the admission refused the delivery")  # outside max_rechoices
                continue
            if answer == base.RECHOOSE or (answer == core.PLACE and not standoff.place_ok):
                episode.rechoices += 1
                episode.need_place = episode.need_place or answer == core.PLACE
                why = ((episode.rechoose_reason or "the facing changed")
                       if answer == base.RECHOOSE else "the table is needed")
                episode.rechoose_reason = ""
                self.get_logger().info(f"re-choosing the standoff ({episode.rechoices}): {why}")
                continue
            return answer

    def _refresh(self, why: str) -> None:
        self._refreshes += 1
        self.get_logger().info(f"refreshing the commitment ({self._refreshes}): {why}")
        self._emit(REFRESH)

    def episode(self, plan) -> str:
        """The baseline's episode; under P-AM a return is refreshed and delivered again."""
        if not (self._protocol and self.contract.monitor):
            return super().episode(plan)
        episode = self._episode
        self.set_phase(base.PICK)
        for caption, action in self.prefix_steps(plan):
            self._do(caption, action)
        self.set_phase(base.AWAY)
        drive_away = True
        while True:
            try:  # as the baseline: NoRoute only from the drive away and the transit
                if drive_away:
                    self._do("drive away", lambda: self.drive(self._away(), "drive away"))
                    drive_away = False
                answer = self._transit(episode)
            except base.NoRoute:
                return base.NO_ROUTE  # no retreat drive: the base never left its last pose
            if answer is None:
                return base.NO_STANDOFF
            self._returned = False
            outcome = self._approach_and_deliver(episode, answer)
            if outcome != WITHDRAWN:
                break
            if self._refreshes >= cc.REFRESH_BUDGET:  # no refresh left after a return
                outcome = ABORT_OUTCOME
                break
            self._refresh("the forced refresh after a return")
        self._retreat(episode, plan)
        return outcome

    def _approach_and_deliver(self, episode, answer: str) -> str:
        """The baseline's episode() between the transit and the retreat."""
        self.set_phase(base.APPROACH)
        standoff = episode.standoff
        self._do("MPC base box", lambda: self.publish_box(standoff))
        self._do("base to the whole-body MPC", lambda: self.set_base_owner(True))
        self._do("arm to streamed setpoints", lambda: self.switch_arm(stream=True))
        return self._deliver_and_release(episode, answer)

    # ---- the delivery under the monitor ---------------------------------------------------
    def _commit(self, episode, answer: str) -> Optional["cc.Commitment"]:
        person, pose = self.person(), self._odom_pose()
        if person is None or pose is None:
            return None
        kind = cc.KIND_PLACE if answer == core.PLACE else cc.KIND_OFFER
        park = contract_sim.predict_park(pose, episode.standoff, person, kind, self.cfg,
                                         contract_sim.sim.SimTiming())
        if park is None:
            return None
        return cc.Commitment(kind, episode.standoff.pose, park, person.facing,
                             self._clock_sec())

    def _deliver_and_release(self, episode, answer: str) -> str:
        if not self.contract.monitor or not self.execute:
            return super()._deliver_and_release(episode, answer)
        commitment = self._commit(episode, answer)
        if commitment is None:
            return super()._deliver_and_release(episode, answer)
        self._commitment, self._monitor = commitment, cc.MonitorState()
        self._deliveries += 1
        self._clocks = {CLOCK_DELIVERY: self._clock_sec()}
        self._reach_origin = self._tcp_in_odom()  # where the tool is before the reach
        self._requests, self._watch = 0, True
        self.poll_counts.append(0)
        try:
            return super()._deliver_and_release(episode, answer)
        except _Invalidated:
            self._watch = False  # the continuation polls for itself from here on
            return self._continue(episode)
        finally:
            self._watch, self._governor_scale = False, None
            self.get_logger().info(
                f"monitor: {self.poll_counts[-1]} polls in delivery {self._deliveries}")

    def _retreat(self, episode, plan) -> None:
        if not self._returned:
            super()._retreat(episode, plan)
            return
        # The withdrawal was the retreat: the arm is at carry, the base at the pre-standoff.
        self.set_phase(base.RETREAT)
        try:
            self._do("drive away", lambda: self.drive(self._away(), "drive away"))
        except base.NoRoute as blocked:
            raise base.StepFailed(f"no route: {blocked}") from blocked

    # ---- the continuation's driver --------------------------------------------------------
    def _act(self, actions: tuple, episode) -> None:
        """Carry out the state machine's actions: PAUSE, CANCEL, the start of a leg."""
        for action in actions:
            leg = cc.leg_of(action)
            if leg is not None:
                self._start(leg, episode)
            elif action == cc.PAUSE:
                self._emit("pause")
                self._governor_scale = 0.0
            elif action == cc.CANCEL:
                self._emit("cancel")
                self._slide, self._governor_scale = None, 0.0
                self.stop_base()

    def _start(self, leg: str, episode) -> None:
        """Begin a leg the state machine asked for (request_withdrawal's part of it)."""
        now = self._clock_sec()
        self._clocks.setdefault(CLOCK_REQUEST, now)
        self._clocks.setdefault(leg, now)
        if self._monitor.attempts > self._requests:
            self._requests = self._monitor.attempts
            self._emit("request", leg)
        self._emit("leg_start", leg)
        if leg == cc.BASE_BACK:
            self._base_back_budget = None  # until _base_back has planned the route
        if leg == cc.HAND_BACK:
            position, yaw = episode.target
            start = self._tcp_in_odom() or position
            distance = self._hand_back_distance(start, yaw)
            end = (start[0] - distance * math.cos(yaw), start[1] - distance * math.sin(yaw),
                   start[2])
            self._slide = (tuple(start), end, yaw, self._clock_sec())
        self._governor_scale = None  # only the governor's own request is restored

    def _hand_back_distance(self, start, yaw: float) -> float:
        """
        How far the tool slides back: the retreat distance, at most what the reach advanced.

        An early request finds the tool close to where the reach began; a full
        retreat distance from there would ask for a pose behind the reach's start.
        """
        distance = self._settings["retreat_distance"]
        origin = self._reach_origin
        if origin is None:
            return distance
        advanced = ((start[0] - origin[0]) * math.cos(yaw)
                    + (start[1] - origin[1]) * math.sin(yaw))
        return min(distance, max(0.0, advanced))

    def _spin_clock(self, seconds: float) -> None:
        """Spin `seconds` of the node clock (a wall-clock guard for a paused sim)."""
        until = self._clock_sec() + seconds
        deadline = time.time() + seconds + self._value("reach_timeout")
        while rclpy.ok() and self._clock_sec() < until and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=reach.STATE_POLL_SEC)

    def _hand_back_cycle(self) -> bool:
        """Send the slide's next target and spin one poll period; True when the tool is there."""
        start, end, yaw, began = self._slide
        speed = self._settings["retreat_speed"]
        point = reach.slide_point(start, end, speed,
                                  self._clock_sec() - began + self._hand_back_lead / speed)
        self._offer_pub.publish(self.pose_message(point, yaw))
        self._spin_clock(POLL_SEC)
        tcp = self._tcp_in_odom()
        return tcp is not None and math.dist(tcp, end) <= self._hand_back_tolerance

    def _carry(self) -> bool:
        """The arm to the trajectory controller and the carry pose; not interrupted."""
        self._do("arm back to MoveIt", lambda: self.switch_arm(stream=False))
        self._do("base back to navigation", lambda: self.set_base_owner(False))
        self._do(*self._arm_step("carry pose", self._plan.carry))
        return True

    def leg_cycle(self, command) -> None:
        super().leg_cycle(command)
        monitor = self._monitor
        if monitor is None or monitor.state != cc.WITHDRAWING or monitor.leg != cc.BASE_BACK:
            return
        if not self._due():
            return
        state, actions = cc.step(monitor, self._measure())
        if state != monitor:
            self._monitor, self._pending = state, actions
            raise _LegEnded()

    def _base_back(self, episode) -> tuple[bool, bool]:
        """Drive back to the pre-standoff: (complete, route found); a cancel ends the leg."""
        label = "withdraw to the pre-standoff"
        try:
            legs = self.route(episode.standoff.pre_pose, label)
        except base.NoRoute:
            return False, False
        if self._base_back_budget is None:  # once per start of the leg
            scale = self.cfg.ramp.scale_near  # the lowest scale the governor moves at
            start = self._odom_pose() or legs[0]
            self._base_back_budget = cc.base_back_budget(
                start, legs, sim.GATE_SPEED_MPS * scale, sim.GATE_YAW_RATE_RPS * scale)
            self.get_logger().info(f"{label}: {len(legs)} leg(s), budget "
                                   f"{self._base_back_budget:.1f} s")
        self.base_tolerances = cc.RETREAT_TOLERANCES
        try:
            return self.follow(legs, label), True
        finally:
            self.base_tolerances = pick.BASE_TOLERANCES

    def _continue(self, episode) -> str:
        """Carry out the continuation after the reach ended: WITHDRAWN or ABORT_OUTCOME."""
        actions = self._pending
        while rclpy.ok():
            self._act(actions, episode)
            state = self._monitor
            if state.state == cc.RETURNED:
                self._emit("returned")
                self._returned = True
                return WITHDRAWN
            if state.state == cc.ABORTED:
                self._emit("aborted")
                return ABORT_OUTCOME
            complete, route_found = False, True
            try:
                if state.state == cc.ABORT_WAIT:
                    self._spin_clock(POLL_SEC)
                elif state.leg == cc.HAND_BACK:
                    complete = self._hand_back_cycle()
                elif state.leg == cc.CARRY:
                    complete = self._carry()
                else:
                    complete, route_found = self._base_back(episode)
            except _LegEnded:  # leg_cycle polled and the state changed: its actions pend
                actions = self._pending
                continue
            if complete:
                self._emit("leg_end", state.leg)
            self._monitor, actions = cc.step(self._monitor,
                                             self._measure(complete, route_found))
        raise base.StepFailed("withdrawal interrupted")


def main() -> None:
    """Run one episode under the contract's monitor (WbmpcReachDemo's entry point)."""
    reach.main(HandoverWithdrawal)


if __name__ == "__main__":
    main()
