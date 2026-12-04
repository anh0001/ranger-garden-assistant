"""
The kinematic episode under a commitment contract (Stage 4, refine-logs/FINAL_PROPOSAL.md).

ContractEpisode is handover_episode.KinematicEpisode with handover_commitment's
contract around the decider; with the contract off it is that episode, tick for
tick (run_episode() then calls handover_episode.run_episode itself).

  protocol   every waiting point carries the valid answers of the delivery mode
             protocol (DecisionPoint.allowed); an answer outside them is an error
  admission  a choice carries the admission of its standoffs (DecisionPoint.admit:
             the predicted park pose keeps stop_distance + m_park); a delivery the
             admission refuses leaves WAIT and a refresh (a re-choice outside
             max_rechoices, at most REFRESH_BUDGET per episode)
  monitor    from the admission of OFFER or PLACE to the release the commitment is
             polled on every tick (20 Hz); the first poll that is not valid ends
             the reach and the continuation state machine takes over: a withdrawal
             (hand back, carry pose, base back to the pre-standoff) and then a
             forced refresh, or an abort (outcome `commit_aborted`, then the
             baseline's retreat)

answer_of() asks a decider under the contract: a policy gets the admission and
the valid answers for its mask (its observation is unchanged); a rule gets the
admitted standoffs only and its answer is coerced (handover_commitment.coerce).

What the simulator does not model, and how it is read here:
  * The withdrawal is three durations and a scripted base leg. Its durations are
    WithdrawalTiming: until G0's calibration they are the baseline retreat's
    constants (UNFITTED), so no kinematic number about a withdrawal is a result.
  * A hard-layer stop is a held tick, not an outcome: the monitor defers on a
    tick whose measured clearance is under stop_distance (the hard layer keeps
    the last word), and only the scripted base leg reports one during a
    withdrawal; a base leg held to its drive timeout fails as any leg does.
  * The park pose of a commitment is a prediction (handover_episode.park_pose
    with the simulator's reach constants); both simulators' deciders share it.

Pure: no rclpy, no numpy; loads its siblings by path. Simulation only.
"""

import dataclasses
import importlib.util
import math
from pathlib import Path
from typing import Generator, Optional


def _load_sibling(name: str):
    # resolve(): with --symlink-install this file is a link into the source tree.
    path = Path(__file__).resolve().with_name(f"{name}.py")
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


sim = _load_sibling("handover_episode")
cc = _load_sibling("handover_commitment")
core, rules_v2 = sim.core, sim.rules_v2
Pose2D = core.Pose2D

ABORT_OUTCOME = "commit_aborted"  # not the recorder's `aborted` (a row without an outcome)
RETURNED_MARK = "returned"  # _deliver's result after a completed withdrawal
ARM_MPC, ARM_TRAJECTORY, ARM_CARRY = "mpc", "trajectory", "carry"
TIME_EPS_SEC = 1e-9


class _Invalidated(Exception):
    """The reach was ended by the continuation (raised from a tick, caught in _deliver)."""


@dataclasses.dataclass(frozen=True)
class WithdrawalTiming:
    """The kinematic withdrawal's durations. UNFITTED until G0's calibration (M2)."""

    latency_sec: float  # the request -> the hand's first motion away
    hand_back_sec: float  # the slide back along the approach
    carry_sec: float  # the planned arm motion to the carry pose


def default_withdrawal(timing: "sim.SimTiming") -> WithdrawalTiming:
    """Return the baseline retreat's constants as the withdrawal's (a placeholder)."""
    return WithdrawalTiming(
        latency_sec=timing.back_off_overhead_sec,
        hand_back_sec=sim.RETREAT_DISTANCE_M / sim.RETREAT_SPEED_MPS,
        carry_sec=timing.hand_back_sec + timing.carry_sec)


def predict_park(base: Pose2D, standoff: core.Standoff, person: core.PersonState, kind: str,
                 cfg: core.HandoverConfig, timing: "sim.SimTiming") -> Optional[Pose2D]:
    """
    Return where the reach of `kind` from `base` would park the base, or None.

    The simulator's own model (_offer, _set_down): the first pose towards the
    standoff whose shoulder reaches the target. None: a set-down without a place.
    """
    if kind == cc.KIND_PLACE:
        target = core.place_pose(person, standoff.pose, cfg)
        if target is None:
            return None
        return sim.park_pose(base, standoff.pose, target[0][:2], timing.park_reach_place_m)
    target, _ = core.offer_pose(person, standoff.pose, cfg, standoff.offer_shift)
    return sim.park_pose(base, standoff.pose, target[:2], timing.park_reach_offer_m)


class ContractEpisode(sim.KinematicEpisode):
    """One kinematic episode under a commitment contract (see the module docstring)."""

    def __init__(self, spec, cfg, motion, timing=sim.SimTiming(),
                 contract: "cc.Contract" = cc.Contract(),
                 withdrawal: Optional[WithdrawalTiming] = None) -> None:
        self.contract = contract
        self._w = withdrawal or default_withdrawal(timing)
        self.refreshes = 0
        self._blocked = self._refresh = self._watch = False
        self._commitment: Optional["cc.Commitment"] = None
        self._monitor: Optional["cc.MonitorState"] = None
        self._pending: tuple = ()
        self._arm = ARM_CARRY
        self._attempts_counted = 0
        self._base_back_budget: Optional[float] = None
        super().__init__(spec, cfg, motion, timing)

    # ---- admission and the protocol ---------------------------------------------------------
    def _commit(self, kind: str, base: Pose2D,
                standoff: core.Standoff) -> Optional["cc.Commitment"]:
        park = predict_park(base, standoff, self.measured, kind, self.cfg, self._t)
        if park is None:
            return None
        return cc.Commitment(kind, standoff.pose, park, self.measured.facing, self.now)

    def _admit(self, option: core.Standoff) -> bool:
        """Whether a standoff's commitment would be valid (its reach from its pre-standoff)."""
        kind = cc.KIND_PLACE if self.need_place else cc.KIND_OFFER
        if kind == cc.KIND_OFFER and math.isinf(option.person_reach):  # a rule's raw option
            option = rules_v2.fit_offer(self.measured, option, self.cfg) or option
        commitment = self._commit(kind, option.pre_pose, option)
        return commitment is not None and cc.valid(commitment, self.measured, self.cfg,
                                                   self.contract.m_park)

    def _delivery_admitted(self, mode: str) -> bool:
        kind = cc.KIND_PLACE if mode == cc.MODE_SET_DOWN else cc.KIND_OFFER
        if kind == cc.KIND_PLACE and not self.standoff.place_ok:
            return True  # PLACE here re-chooses for the table: no reach is committed
        commitment = self._commit(kind, self.base, self.standoff)
        return commitment is not None and cc.valid(commitment, self.measured, self.cfg,
                                                   self.contract.m_park)

    def _point(self, kind: str) -> "sim.DecisionPoint":
        point = super()._point(kind)
        if not self.contract.protocol:
            return point
        if kind == sim.CHOOSE:
            admit = self._admit if self.contract.admission else None
            return dataclasses.replace(point, admit=admit)
        mode, forced = cc.delivery_mode(point.hand_extended, point.waited_sec,
                                        point.place_available, self.cfg)
        admitted = (mode is None or not self.contract.admission
                    or self._delivery_admitted(mode))
        self._blocked = not admitted
        allowed = cc.allowed_answers(mode, forced, admitted,
                                     self.rechoices < self.cfg.max_rechoices,
                                     self.refreshes < cc.REFRESH_BUDGET)
        return dataclasses.replace(point, allowed=allowed)

    def _await_hand(self) -> Generator:
        if not self.contract.protocol:
            return (yield from super()._await_hand())
        start, non_free_since = self.now, None
        while self.now - start < sim.HAND_WAIT_LIMIT_SEC:
            self.waited_sec, self._refresh = self.now - start, False
            if self.rechoices < self.cfg.max_rechoices:
                non_free_since = sim._non_free_since(non_free_since, self.now, core.is_free(
                    self.standoff.pose, self.measured, self.cfg))
                if non_free_since is not None \
                        and self.now - non_free_since >= core.NON_FREE_HOLD_SEC - 1e-9:
                    return sim.RECHOOSE
            point = self._point(sim.WAIT_POINT)
            answer = yield point
            if answer not in point.allowed:
                raise ValueError(f"not a valid answer under the contract: {answer!r} "
                                 f"(valid: {sorted(point.allowed)})")
            if answer != core.WAIT:
                self._refresh = answer == sim.RECHOOSE and self._blocked
                return answer
            self._tick()
        return ""

    def _transit(self) -> Generator:
        if not self.contract.protocol:
            return (yield from super()._transit())
        while True:
            self._set_phase(sim.TRANSIT, every_entry=True)
            standoff = yield from self._choose()
            if standoff is None:
                return None
            driven = self._drive(standoff.pre_pose)
            if driven != "ok":
                return driven
            answer = yield from self._await_hand()
            if not answer:
                return "failed:wait for the hand"
            if answer == sim.RECHOOSE and self._refresh:
                self._count_refresh()  # outside max_rechoices
                continue
            if answer == sim.RECHOOSE or (answer == core.PLACE and not standoff.place_ok):
                self.rechoices += 1
                self.need_place = self.need_place or answer == core.PLACE
                continue
            return answer

    def _count_refresh(self) -> None:
        self.refreshes += 1
        self.metrics.on_contract("refreshes")

    # ---- the monitor --------------------------------------------------------------------------
    def _measure(self, leg_complete: bool = False, hard_stop: Optional[bool] = None,
                 route_found: bool = True) -> "cc.Poll":
        person, m_park = self.measured, self.contract.m_park
        pre = self.standoff.pre_pose
        if hard_stop is None:
            clearance = core.footprint_clearance(self.base, self.cfg.footprint, person, self.cfg)
            hard_stop = clearance < self.cfg.stop_distance
        return cc.Poll(
            now=self.now, hard_stop=hard_stop,
            valid=cc.valid(self._commitment, person, self.cfg, m_park),
            recoverable=cc.recoverable(self.base, pre, person, self.cfg),
            pre_free=route_found and cc.pre_standoff_free(pre, person, self.cfg),
            leg_complete=leg_complete, arm_at_carry=self._arm == ARM_CARRY,
            arm_on_trajectory=self._arm == ARM_TRAJECTORY,
            base_back_budget=self._base_back_budget)

    def _tick(self) -> None:
        super()._tick()
        if not self._watch:
            return
        state, actions = cc.step(self._monitor, self._measure())
        if state != self._monitor:
            self._monitor, self._pending = state, actions
            raise _Invalidated()

    def _set_phase(self, name: str, every_entry: bool = False) -> None:
        if name == sim.RELEASE and self._watch:  # the commitment ends at the release
            self._watch, self._monitor = False, cc.released(self._monitor)
        super()._set_phase(name, every_entry)

    def _deliver(self, answer: str) -> str:
        if not self.contract.monitor:
            return super()._deliver(answer)
        kind = cc.KIND_PLACE if answer == core.PLACE else cc.KIND_OFFER
        commitment = self._commit(kind, self.base, self.standoff)
        if commitment is None:
            return super()._deliver(answer)  # no place pose: the set-down fails as it does
        self._commitment, self._monitor = commitment, cc.MonitorState()
        self._arm, self._attempts_counted, self._watch = ARM_MPC, 0, True
        try:
            return super()._deliver(answer)
        except _Invalidated:
            self._watch = False  # the continuation polls for itself from here on
            return self._continue()
        finally:
            self._watch = False

    # ---- the continuation's driver ------------------------------------------------------------
    def _start_leg(self, leg: str):
        """Begin a withdrawal leg; return what _advance needs of it."""
        if self._monitor.attempts > self._attempts_counted:
            self._attempts_counted = self._monitor.attempts
            self.metrics.on_contract("withdrawals")
        if leg == cc.HAND_BACK:
            self._tcp = None  # the hand moves away: the person sees no still TCP
            return leg, self.now + self._w.latency_sec + self._w.hand_back_sec
        if leg == cc.CARRY:
            self._arm = ARM_TRAJECTORY
            return leg, self.now + self._w.carry_sec
        route = self.motion.plan_route(self.base, self.standoff.pre_pose, self.measured)
        self._base_back_budget = None
        if route is None:
            return leg, None, self.now + self._t.drive_timeout_sec
        scale = self.cfg.ramp.scale_near  # the lowest scale the governor moves at
        self._base_back_budget = cc.base_back_budget(
            self.base, tuple(route), sim.GATE_SPEED_MPS * scale, sim.GATE_YAW_RATE_RPS * scale)
        legs = [sim.ScriptedLeg(via, self._t, cc.RETREAT_TOLERANCES) for via in route]
        return leg, legs, self.now + self._t.drive_timeout_sec

    def _advance_base(self, run) -> tuple[Optional[bool], bool, bool]:
        """One tick of BASE_BACK: (complete or None when it failed, hard stop, route found)."""
        _, legs, deadline = run
        if legs is None:
            self._stand(self._t.tick_sec)
            return False, False, False
        while legs and legs[0].arrived(self.base):
            legs.pop(0)
        if not legs:
            self._speed = self._yaw_rate = 0.0
            return True, False, True
        if self.now >= deadline - TIME_EPS_SEC:
            return None, False, True
        scale = self._scale()
        if scale <= 0.0:
            self._hold()
            return False, True, True
        self._clear()
        self.base, self._speed, self._yaw_rate = legs[0].advance(self.base, scale,
                                                                 self._t.tick_sec)
        self._tick()
        return False, False, True

    def _advance(self, run) -> tuple[Optional[bool], bool, bool]:
        """One tick of the active leg (None: waiting): (complete, hard stop, route found)."""
        if run is not None and run[0] == cc.BASE_BACK:
            return self._advance_base(run)
        self._stand(self._t.tick_sec)
        if run is None:
            return False, False, True
        complete = self.now >= run[1] - TIME_EPS_SEC
        if complete:
            self._arm = ARM_TRAJECTORY if run[0] == cc.HAND_BACK else ARM_CARRY
        return complete, False, True

    def _continue(self) -> str:
        """Carry out the continuation after the reach ended: RETURNED_MARK, ABORT_OUTCOME."""
        self._speed = self._yaw_rate = 0.0
        actions, run = self._pending, None
        while True:
            for action in actions:
                leg = cc.leg_of(action)
                run = self._start_leg(leg) if leg is not None else None
            if self._monitor.state == cc.RETURNED:
                self.metrics.on_contract("withdrawals_returned")
                return RETURNED_MARK
            if self._monitor.state == cc.ABORTED:
                return ABORT_OUTCOME
            if self._monitor.state == cc.ABORT_WAIT:
                run = None
            complete, hard_stop, route_found = self._advance(run)
            if complete is None:
                return "failed:withdraw to the pre-standoff"
            poll = self._measure(complete, hard_stop, route_found)
            self._monitor, actions = cc.step(self._monitor, poll)

    # ---- the episode --------------------------------------------------------------------------
    def steps(self) -> Generator:
        """Run the episode, yielding each decision point; returns the recorder's row."""
        if not self.contract.protocol:
            return (yield from super().steps())
        self._set_phase(sim.AWAY)
        driven = self._drive(self.away)
        if driven == sim.NO_ROUTE:
            return self._end(sim.NO_ROUTE)
        if driven != "ok":
            return self._fail("drive away")
        while True:
            answer = yield from self._transit()
            if answer is None:
                return self._end(sim.NO_STANDOFF)
            if answer == sim.NO_ROUTE:
                return self._end(sim.NO_ROUTE)
            if answer == "failed":
                return self._fail("drive to the pre-standoff")
            if answer.startswith("failed:"):
                return self._fail(answer[len("failed:"):])
            outcome = self._deliver(answer)
            if outcome != RETURNED_MARK:
                break
            if self.refreshes >= cc.REFRESH_BUDGET:  # no refresh left after a return
                outcome = ABORT_OUTCOME
                break
            self._count_refresh()  # the forced refresh
        if outcome.startswith("failed:"):
            return self._fail(outcome[len("failed:"):])
        failed = self._retreat()
        if failed is not None:
            return self._fail(failed)
        return self._end(outcome)


def answer_of(decisions, point: "sim.DecisionPoint"):
    """
    Return the answer of `decisions` at `point` under the point's contract.

    A decider with `admit` and `allowed` attributes (a policy) is given both for
    its mask; any other gets the admitted options and its answer is coerced.
    """
    if point.kind == sim.CHOOSE:
        options = point.options
        if point.admit is not None:
            if hasattr(decisions, "admit"):
                decisions.admit = point.admit
            else:
                options = tuple(o for o in options if point.admit(o))
        return decisions.choose_standoff(point.person, options, point.need_place)
    if point.allowed is None:
        return sim.answer_of(decisions, point)
    if hasattr(decisions, "allowed"):
        decisions.allowed = point.allowed
    return cc.coerce(sim.answer_of(decisions, point), point.allowed)


def run_episode(spec, decisions, cfg: core.HandoverConfig, timing=sim.SimTiming(),
                contract: "cc.Contract" = cc.Contract(),
                withdrawal: Optional[WithdrawalTiming] = None) -> dict:
    """Play one episode under `contract`; with the contract off, handover_episode's own."""
    if not contract.protocol:
        return sim.run_episode(spec, decisions, cfg, timing)
    episode = ContractEpisode(spec, cfg, decisions, timing, contract, withdrawal)
    steps = episode.steps()
    try:
        point = next(steps)
        while True:
            point = steps.send(answer_of(episode.motion, point))
    except StopIteration as done:
        return done.value
