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
    WithdrawalTiming (the form of refine-logs/R010A_PRESTATED.md): a latency by
    whether the request finds the reach in motion, a slide whose length is what
    the reach had advanced, a settling time, a carry time. default_withdrawal()
    is the baseline retreat's constants (UNFITTED): with it no kinematic number
    about a withdrawal is a result. tools/fit_handover_withdrawal.py fits them.
  * A poll script (handover_withdrawal's overrides, for the calibration's
    counterparts of Gazebo's scripted episodes) forces what a poll measures on
    the clocks `delivery`, `reached`, `request` and each leg's; its `pause`
    holds the reach without a hard-layer stop.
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
import json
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


# What the slide's commanded travel is short of the retreat distance: handover_withdrawal's
# HAND_BACK_LEAD_M plus HAND_BACK_TOLERANCE_M (a test keeps the three equal).
HAND_BACK_SHORT_M = 0.04
MOVING, STILL = "moving", "still"
POLL_FIELDS = ("valid", "recoverable", "pre_free")
PAUSE_FIELD = "pause"
# delivery: the delivery answer; reached: the reach ended and the wait for the take began
# (a request "late in the reach" is timed from it); request: the first request; a leg: its
# first start.
CLOCK_DELIVERY, CLOCK_REACHED, CLOCK_REQUEST = "delivery", "reached", "request"
CLOCKS = (CLOCK_DELIVERY, CLOCK_REACHED, CLOCK_REQUEST, *cc.LEGS)


@dataclasses.dataclass(frozen=True)
class Override:
    """One line of poll_script: `field` reads `value` while `clock` is in [start, end)."""

    field: str
    value: bool
    clock: str
    start: float
    end: Optional[float] = None

    def holds(self, clocks: dict, now: float) -> bool:
        began = clocks.get(self.clock)
        if began is None:
            return False
        t = now - began
        return t >= self.start and (self.end is None or t < self.end)


def _time(value) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def parse_script(text: str) -> tuple[Override, ...]:
    """Return poll_script's overrides; ValueError for a malformed script."""
    if not text.strip():
        return ()
    try:
        lines = json.loads(text)
    except json.JSONDecodeError as error:
        raise ValueError(f"poll_script is not JSON: {error}") from error
    if not isinstance(lines, list):
        raise ValueError("poll_script must be a JSON list")
    overrides = []
    for line in lines:
        if not isinstance(line, dict) or set(line) - {"field", "value", "clock", "from", "to"}:
            raise ValueError(f"poll_script: not an override: {line!r}")
        field, clock = line.get("field"), line.get("clock")
        if field not in (*POLL_FIELDS, PAUSE_FIELD):
            raise ValueError(f"poll_script: unknown field {field!r}")
        if clock not in CLOCKS:
            raise ValueError(f"poll_script: unknown clock {clock!r} (one of {list(CLOCKS)})")
        if not isinstance(line.get("value"), bool):
            raise ValueError(f"poll_script: value must be true or false: {line!r}")
        start, end = line.get("from"), line.get("to")
        if not _time(start) or start < 0.0:
            raise ValueError(f"poll_script: from must be a time >= 0: {line!r}")
        if end is not None and (not _time(end) or end <= start):
            raise ValueError(f"poll_script: to must be null or after from: {line!r}")
        overrides.append(Override(field, line["value"], clock, float(start),
                                  None if end is None else float(end)))
    return tuple(overrides)


def overridden(overrides: tuple, clocks: dict, now: float) -> dict:
    """Return {field: value} of the overrides that hold now (a later line wins)."""
    return {o.field: o.value for o in overrides if o.holds(clocks, now)}


@dataclasses.dataclass(frozen=True)
class WithdrawalTiming:
    """The kinematic withdrawal's durations (the form of refine-logs/R010A_PRESTATED.md)."""

    latency_moving_sec: float  # the request -> the hand's first motion away, reach in motion
    latency_still_sec: float  # the same with the tool at rest (reach ended, or paused)
    hand_back_settle_sec: float  # HAND_BACK beyond the latency and the slide (may be < 0)
    advance_rate_mps: float  # the tool's advance per second of reach; inf: always a full slide
    carry_sec: float  # the planned arm motion to the carry pose, from the reach's start
    # The corrections of refine-logs/R011B_PRESTATED.md (off by default):
    carry_per_progress_sec: float = 0.0  # added to carry_sec per unit of the reach done
    hand_back_base_m: float = 0.0  # the base's travel back during HAND_BACK, reach ended
    base_back_still_sec: Optional[float] = None  # the retreat legs' stand; None: the timing's
    # The bracket's slow end (refine-logs/R014_PRESTATED.md; off by default): BASE_BACK
    # first stands this long, its budget and deadline extended by as much.
    base_back_dwell_sec: float = 0.0

    def carry(self, progress: float) -> float:
        """CARRY's duration for a request that found `progress` (0 to 1) of the reach done."""
        return self.carry_sec + self.carry_per_progress_sec * min(1.0, max(0.0, progress))

    def latency(self, moving: bool) -> float:
        return self.latency_moving_sec if moving else self.latency_still_sec

    def advance(self, motion_sec: float, reached: bool) -> float:
        """What the reach advanced after `motion_sec` in motion, at most the retreat distance."""
        if reached or math.isinf(self.advance_rate_mps):
            return sim.RETREAT_DISTANCE_M
        return min(sim.RETREAT_DISTANCE_M, self.advance_rate_mps * max(0.0, motion_sec))

    def hand_back(self, moving: bool, motion_sec: float, reached: bool) -> float:
        """HAND_BACK: the latency, the slide and the settling; never under the latency."""
        latency = self.latency(moving)
        slide = slide_sec(self.advance(motion_sec, reached))
        return max(latency, latency + slide + self.hand_back_settle_sec)


def slide_sec(advanced_m: float) -> float:
    """The slide's time for a reach that advanced `advanced_m` (the driver's cap and lead)."""
    travel = min(sim.RETREAT_DISTANCE_M, advanced_m) - HAND_BACK_SHORT_M
    return max(0.0, travel) / sim.RETREAT_SPEED_MPS


def default_withdrawal(timing: "sim.SimTiming") -> WithdrawalTiming:
    """Return the baseline retreat's constants as the withdrawal's (a placeholder)."""
    full = sim.RETREAT_DISTANCE_M / sim.RETREAT_SPEED_MPS
    return WithdrawalTiming(
        latency_moving_sec=timing.back_off_overhead_sec,
        latency_still_sec=timing.back_off_overhead_sec,
        hand_back_settle_sec=full - slide_sec(sim.RETREAT_DISTANCE_M),
        advance_rate_mps=math.inf,
        carry_sec=timing.hand_back_sec + timing.carry_sec)


WITHDRAWAL_KEYS = tuple(f.name for f in dataclasses.fields(WithdrawalTiming)
                        if f.default is dataclasses.MISSING)
WITHDRAWAL_OPTIONAL_KEYS = tuple(f.name for f in dataclasses.fields(WithdrawalTiming)
                                 if f.default is not dataclasses.MISSING)


SIGNED_KEYS = ("hand_back_settle_sec", "carry_per_progress_sec")


def withdrawal_from_values(values: dict) -> WithdrawalTiming:
    """Return the checked WithdrawalTiming of a fitted mapping; ValueError naming the bad key."""
    unknown = sorted(set(values) - set(WITHDRAWAL_KEYS) - set(WITHDRAWAL_OPTIONAL_KEYS))
    missing = sorted(set(WITHDRAWAL_KEYS) - set(values))
    if unknown or missing:
        raise ValueError(f"withdrawal timing: unknown {unknown}, missing {missing}")
    for key, value in values.items():
        if isinstance(value, bool) or not isinstance(value, (int, float)) or math.isnan(value):
            raise ValueError(f"{key} must be a number, got {value!r}")
        if key not in SIGNED_KEYS and value < 0.0:
            raise ValueError(f"{key} must not be negative, got {value}")
    return WithdrawalTiming(**{key: float(value) for key, value in values.items()})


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
                 withdrawal: Optional[WithdrawalTiming] = None, script: tuple = ()) -> None:
        self.contract = contract
        self._w = withdrawal or default_withdrawal(timing)
        # The poll script: objects with field, value and holds(clocks, now).
        self._poll_script, self._clocks = tuple(script), {}
        self._pause = self._reached = False
        self._paused_sec = 0.0
        self.withdrawals: list[dict] = []  # one per request: times, legs, smallest clearance
        self._leg_open: Optional[tuple] = None
        self._hand_back_sec = self._carry_sec = 0.0
        self._reach: Optional[tuple] = None  # (start, seconds) of the delivery's MPC move
        self._base_step: Optional[tuple] = None  # (dx, dy, ticks left) of HAND_BACK's share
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
            hard_stop = self._clearance() < self.cfg.stop_distance
        values = {
            "valid": cc.valid(self._commitment, person, self.cfg, m_park),
            "recoverable": cc.recoverable(self.base, pre, person, self.cfg),
            "pre_free": route_found and cc.pre_standoff_free(pre, person, self.cfg),
        }
        forced = overridden(self._poll_script, self._clocks, self.now)
        values.update({k: v for k, v in forced.items() if k in POLL_FIELDS})
        if self._monitor.state == cc.ACTIVE:  # the script's pause is the governor's, in the reach
            self._pause = bool(forced.get(PAUSE_FIELD, False))
        return cc.Poll(
            now=self.now, hard_stop=hard_stop,
            leg_complete=leg_complete, arm_at_carry=self._arm == ARM_CARRY,
            arm_on_trajectory=self._arm == ARM_TRAJECTORY,
            base_back_budget=self._base_back_budget, **values)

    def _clearance(self) -> float:
        return core.footprint_clearance(self.base, self.cfg.footprint, self.measured, self.cfg)

    def _true_clearance(self) -> float:
        """The footprint's clearance to the true person: what Gazebo's recorder samples."""
        return core.footprint_clearance(self.base, self.cfg.footprint, self.truth, self.cfg)

    def _paused(self) -> bool:
        return self._watch and self._pause

    def _mpc_move(self, end, seconds: float) -> None:
        if self._watch and self._reach is None:
            self._reach = (self.now, seconds)
        super()._mpc_move(end, seconds)

    def _progress(self) -> float:
        """How much of the delivery's reach was done (0 to 1), pauses not counted."""
        if self._reached:
            return 1.0
        if self._reach is None:
            return 0.0
        start, seconds = self._reach
        return min(1.0, max(0.0, (self.now - start - self._paused_sec) / seconds))

    def _tick(self) -> None:
        super()._tick()
        if not self._watch:
            return
        if self._pause:
            self._paused_sec += self._t.tick_sec
        state, actions = cc.step(self._monitor, self._measure())
        if state != self._monitor:
            self._monitor, self._pending = state, actions
            raise _Invalidated()

    def _set_phase(self, name: str, every_entry: bool = False) -> None:
        if name == sim.RELEASE and self._watch:  # the commitment ends at the release
            self._watch, self._monitor = False, cc.released(self._monitor)
        if name == sim.WAIT_PHASE and self._watch:  # the reach ended
            self._reached = True
            self._clocks.setdefault(CLOCK_REACHED, self.now)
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
        self._clocks = {CLOCK_DELIVERY: self.now}
        self._pause, self._reached, self._paused_sec = False, False, 0.0
        self._reach = self._base_step = None
        try:
            return super()._deliver(answer)
        except _Invalidated:
            self._watch = False  # the continuation polls for itself from here on
            return self._continue()
        finally:
            self._watch = self._pause = False

    # ---- the continuation's driver ------------------------------------------------------------
    def _start_leg(self, leg: str):
        """Begin a withdrawal leg; return what _advance needs of it."""
        self._clocks.setdefault(CLOCK_REQUEST, self.now)
        self._clocks.setdefault(leg, self.now)
        if self._monitor.attempts > self._attempts_counted:
            self._request()
        self._open_leg(leg)
        if leg == cc.HAND_BACK:
            self._tcp = None  # the hand moves away: the person sees no still TCP
            return leg, self.now + self._hand_back_sec
        if leg == cc.CARRY:
            self._arm = ARM_TRAJECTORY
            return leg, self.now + self._carry_sec
        route = self.motion.plan_route(self.base, self.standoff.pre_pose, self.measured)
        self._base_back_budget = None
        if route is None:
            return leg, None, self.now + self._t.drive_timeout_sec, self.now
        scale = self.cfg.ramp.scale_near  # the lowest scale the governor moves at
        self._base_back_budget = cc.base_back_budget(
            self.base, tuple(route), sim.GATE_SPEED_MPS * scale, sim.GATE_YAW_RATE_RPS * scale)
        still = self._w.base_back_still_sec
        timing = self._t if still is None else dataclasses.replace(
            self._t, leg_start_still_sec=still)
        legs = [sim.ScriptedLeg(via, timing, cc.RETREAT_TOLERANCES) for via in route]
        dwell = self._w.base_back_dwell_sec
        self._base_back_budget += dwell
        return leg, legs, self.now + self._t.drive_timeout_sec + dwell, self.now + dwell

    def _request(self) -> None:
        """Count a request and fix its HAND_BACK: the latency's class, the slide's length."""
        first = self._attempts_counted == 0
        self._attempts_counted = self._monitor.attempts
        self.metrics.on_contract("withdrawals")
        # A later request finds the tool at rest and, as an assumption, a full slide to do.
        moving = first and not self._reached and not self._pause
        motion_sec = self.now - self._clocks[CLOCK_DELIVERY] - self._paused_sec
        self._hand_back_sec = self._w.hand_back(moving, motion_sec, self._reached or not first)
        progress = self._progress() if first else 1.0
        self._carry_sec = self._w.carry(progress)
        self._base_step = self._share(first)
        self.withdrawals.append({
            "attempt": self._monitor.attempts, "request_t": self.now,
            "latency_class": MOVING if moving else STILL, "progress": progress,
            "latency_sec": self._w.latency(moving), "legs_sec": {},
            "c_request_m": self._true_clearance(), "c_min_m": self._true_clearance(),
            "ended": None,
            "end_t": None})

    def _share(self, first: bool) -> Optional[tuple]:
        """The base's steps back during HAND_BACK: only when the request found the reach ended."""
        pre = self.standoff.pre_pose
        distance = math.dist(self.base[:2], pre[:2])
        travel = min(self._w.hand_back_base_m, distance)
        ticks = int(round(self._hand_back_sec / self._t.tick_sec))
        if not (first and self._reached) or travel <= 0.0 or ticks < 1:
            return None
        f = travel / distance / ticks
        return (pre[0] - self.base[0]) * f, (pre[1] - self.base[1]) * f, ticks

    def _open_leg(self, leg: Optional[str]) -> None:
        """Close the running leg's duration into its withdrawal and open `leg`'s."""
        if self._leg_open is not None and self.withdrawals:
            name, start = self._leg_open
            self.withdrawals[-1]["legs_sec"][name] = self.now - start
        self._leg_open = None if leg is None else (leg, self.now)

    def _end_withdrawal(self, ended: str) -> None:
        self._open_leg(None)
        if self.withdrawals and self.withdrawals[-1]["ended"] is None:
            self.withdrawals[-1].update(ended=ended, end_t=self.now)

    def _advance_base(self, run) -> tuple[Optional[bool], bool, bool]:
        """One tick of BASE_BACK: (complete or None when it failed, hard stop, route found)."""
        _, legs, deadline, dwell_end = run
        if legs is None:
            self._stand(self._t.tick_sec)
            return False, False, False
        if self.now < dwell_end - TIME_EPS_SEC:  # the bracket's dwell: the base stands
            self._speed = self._yaw_rate = 0.0
            self._stand(self._t.tick_sec)
            return False, False, True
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
        if run is not None and run[0] == cc.HAND_BACK and self._base_step is not None:
            self._step_back()
        else:
            self._stand(self._t.tick_sec)
        if run is None:
            return False, False, True
        complete = self.now >= run[1] - TIME_EPS_SEC
        if complete:
            self._arm = ARM_TRAJECTORY if run[0] == cc.HAND_BACK else ARM_CARRY
        return complete, False, True

    def _step_back(self) -> None:
        """One tick of HAND_BACK with the base moving its share back (away from the person)."""
        dx, dy, left = self._base_step
        self.base = (self.base[0] + dx, self.base[1] + dy, self.base[2])
        self._speed, self._yaw_rate = math.hypot(dx, dy) / self._t.tick_sec, 0.0
        self._base_step = (dx, dy, left - 1) if left > 1 else None
        self._tick()
        self._speed = 0.0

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
                self._end_withdrawal("returned")
                return RETURNED_MARK
            if self._monitor.state == cc.ABORTED:
                self._end_withdrawal("aborted")
                return ABORT_OUTCOME
            if self._monitor.state == cc.ABORT_WAIT:
                if run is not None:
                    self._end_withdrawal("cancelled")
                run = None
            complete, hard_stop, route_found = self._advance(run)
            if self.withdrawals and self.withdrawals[-1]["ended"] is None:
                self.withdrawals[-1]["c_min_m"] = min(self.withdrawals[-1]["c_min_m"],
                                                      self._true_clearance())
            if complete is None:
                self._end_withdrawal("failed")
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
    return play(ContractEpisode(spec, cfg, decisions, timing, contract, withdrawal))


def play(episode: ContractEpisode) -> dict:
    """Play a built episode with its own decider to its row (episode.withdrawals stays)."""
    steps = episode.steps()
    try:
        point = next(steps)
        while True:
            point = steps.send(answer_of(episode.motion, point))
    except StopIteration as done:
        return done.value
