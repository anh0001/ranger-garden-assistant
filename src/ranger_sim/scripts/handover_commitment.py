"""
The commitment contract of the handover study (Stage 4, refine-logs/FINAL_PROPOSAL.md).

A decider's long-running decisions (a standoff for the transit, an offer or a
set-down for the reach) are revocable commitments: each is admitted, continued,
withdrawn or aborted by deterministic conditions that the decider does not
control. The decider keeps the preference (where and when), this module holds
validity, handover_safety keeps the hard limits. Every decider (the rule
versions, a learned policy) runs under the same contract.

  Contract          the mechanism and the margin of a run:
                      off   today's behaviour, nothing of this module
                      P0    the delivery mode protocol only
                      P-A   the protocol and the admission (the action mask)
                      P-M   the protocol and the monitor (the continuation)
                      P-AM  both
  Commitment        the record fixed at admission: kind, standoff pose, park
                    pose (world), the facing and the time of the admission
  valid()           the standoff pose is free and the park pose keeps
                    stop_distance + m_park, against the person as measured now
                    (the committed physical pose: the slot is not re-read)
  recoverable()     the base keeps stop_distance (no margin) where it is and the
                    pre-standoff is free: a withdrawal may start
  delivery_mode()   the hand decides between handing over and setting down
  allowed_answers() the valid answers at the pre-standoff under the protocol
  coerce()          a rule's answer brought inside the valid ones
  step()            one poll of the continuation state machine (pure: a state
                    and a Poll in, the next state and the actions out)

The driver (handover_contract_episode.py in the kinematic simulator) measures,
polls at 20 Hz during the reach and carries out the actions; nothing here
moves anything. A poll with a hard-layer stop changes nothing: the hard layer
keeps the last word in every state.

m_park is a pre-stated parameter (0, 0.03 or 0.07 m), not an error bound.
Pure: no rclpy, no numpy; loads handover_core.py by path. Simulation only.
"""

import dataclasses
import importlib.util
import math
from pathlib import Path
from typing import Optional


def _load_core():
    # resolve(): with --symlink-install this file is a link into the source tree.
    path = Path(__file__).resolve().with_name("handover_core.py")
    spec = importlib.util.spec_from_file_location("handover_core", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


core = _load_core()
Pose2D = core.Pose2D

MECHANISM_OFF, P0, P_A, P_M, P_AM = "off", "P0", "P-A", "P-M", "P-AM"
MECHANISMS = (MECHANISM_OFF, P0, P_A, P_M, P_AM)
MARGINS_M = (0.0, 0.03, 0.07)  # the pre-stated candidates of m_park
KIND_STANDOFF, KIND_OFFER, KIND_PLACE = "STANDOFF", "OFFER", "PLACE"
MODE_HANDOVER, MODE_SET_DOWN = "handover", "set_down"
RECHOOSE = "rechoose"  # handover_episode.RECHOOSE, handover_baseline.RECHOOSE
# A wait has reached a limit within this (handover_policy.LOCK_REACHED_TOLERANCE_SEC).
REACHED_TOLERANCE_SEC = 1e-9
# Bounds of the proposal: no loop is unbounded.
REFRESH_BUDGET = 2  # refreshed commitments per episode
WITHDRAWAL_ATTEMPTS = 2  # per commitment
ABORT_WAIT_SEC = 5.0
# A budget per leg, counted from the leg's start (G0 of 2026-12-03 showed that one
# 15 s limit for the whole withdrawal cannot hold a leg back along a route with a
# waypoint). HAND_BACK: the retreat distance at the retreat speed (0.15 m at
# 0.03 m/s) and 2 s. CARRY: the arm's switch and its planned motion, not interrupted.
# BASE_BACK: base_back_budget() of the route the driver plans when the leg starts,
# at most the cap; the cap alone when the driver gives none. No loop is unbounded.
HAND_BACK_BUDGET_SEC = 7.0
CARRY_BUDGET_SEC = 5.0
BASE_BACK_CAP_SEC = 20.0
# Per leg of the route: the wheels steer twice (about 0.7 s each), the gain's tail. 3.0 s
# and not 2.0 s is the user's choice of 2026-12-04, made knowing G0's episode 8.
BASE_BACK_MARGIN_SEC = 3.0
# BASE_BACK ends within these (m, rad), not within pick_place_demo's 5 mm and 0.005 rad:
# those are the grasp's, and at them the leg back alternated between turning and
# translating without moving (G0, episode 1). The next reach starts from here: the MPC
# takes the base from where it stands, and 0.02 rad moves a footprint corner 9 mm.
RETREAT_TOLERANCES = (0.02, 0.02)
# The continuation's states and the withdrawal's legs.
ACTIVE, WITHDRAWING, ABORT_WAIT = "ACTIVE", "WITHDRAWING", "ABORT_WAIT"
RELEASED, RETURNED, ABORTED = "RELEASED", "RETURNED", "ABORTED"
TERMINAL = frozenset({RELEASED, RETURNED, ABORTED})
HAND_BACK, CARRY, BASE_BACK = "HAND_BACK", "CARRY", "BASE_BACK"
LEGS = (HAND_BACK, CARRY, BASE_BACK)
LEG_BUDGETS_SEC = {HAND_BACK: HAND_BACK_BUDGET_SEC, CARRY: CARRY_BUDGET_SEC,
                   BASE_BACK: BASE_BACK_CAP_SEC}
# Actions for the driver. PAUSE: request scale 0 once. CANCEL: cancel_withdrawal.
PAUSE, CANCEL = "pause", "cancel"
_START = "start:"


def start(leg: str) -> str:
    """Return the action that starts `leg` of the withdrawal."""
    return _START + leg


def leg_of(action: str) -> Optional[str]:
    """Return the leg a start action names, or None for another action."""
    return action[len(_START):] if action.startswith(_START) else None


@dataclasses.dataclass(frozen=True)
class Contract:
    """The mechanism and the margin of a run (see the module docstring)."""

    mechanism: str = MECHANISM_OFF
    m_park: float = 0.0  # m, added to stop_distance in valid()

    def __post_init__(self) -> None:
        core.check_choice("mechanism", self.mechanism, MECHANISMS)
        margin = self.m_park
        if isinstance(margin, bool) or not isinstance(margin, (int, float)) \
                or not math.isfinite(margin) or margin < 0.0:
            raise ValueError(f"m_park must be a finite, non-negative number, got {margin!r}")

    @property
    def protocol(self) -> bool:
        """Whether the delivery mode protocol decides the valid answers."""
        return self.mechanism != MECHANISM_OFF

    @property
    def admission(self) -> bool:
        """Whether a commitment must be valid to be admitted (the action mask)."""
        return self.mechanism in (P_A, P_AM)

    @property
    def monitor(self) -> bool:
        """Whether the reach is polled and withdrawn when it turns invalid."""
        return self.mechanism in (P_M, P_AM)


@dataclasses.dataclass(frozen=True)
class Commitment:
    """What is fixed when a decision is admitted (poses in world coordinates)."""

    kind: str  # KIND_STANDOFF, KIND_OFFER or KIND_PLACE
    standoff_pose: Pose2D
    park_pose: Pose2D
    facing_at_admission: float
    t_admit: float


# ---- validity -------------------------------------------------------------------------------


def keeps_margin(pose: Pose2D, person: core.PersonState, cfg: core.HandoverConfig,
                 m_park: float) -> bool:
    """Whether the footprint at `pose` keeps stop_distance + m_park to the person."""
    clearance = core.footprint_clearance(pose, cfg.footprint, person, cfg)
    return clearance >= cfg.stop_distance + m_park


def pre_standoff_free(pose: Pose2D, person: core.PersonState, cfg: core.HandoverConfig) -> bool:
    """Whether the footprint at a pre-standoff is free, as the route search checks a pose."""
    return core._pose_free(pose, person, cfg, cfg.static_margin)


def valid(commitment: Commitment, person: core.PersonState, cfg: core.HandoverConfig,
          m_park: float) -> bool:
    """Whether `commitment` holds against the person as measured now."""
    return (core.is_free(commitment.standoff_pose, person, cfg)
            and keeps_margin(commitment.park_pose, person, cfg, m_park))


def recoverable(base: Pose2D, pre_pose: Pose2D, person: core.PersonState,
                cfg: core.HandoverConfig) -> bool:
    """
    Whether a withdrawal may start: the stop distance at the base, a free pre-standoff.

    Amended on 2026-12-03 (the user's decision): the base may back off from
    inside the margin band, so m_park is not asked here, only the hard layer's
    own stop distance. The proposal asked stop_distance + m_park and aborted.
    """
    return keeps_margin(base, person, cfg, 0.0) and pre_standoff_free(pre_pose, person, cfg)


# ---- the delivery mode protocol -----------------------------------------------------------


def delivery_mode(hand_extended: bool, waited_sec: float, place_available: bool,
                  cfg: core.HandoverConfig) -> tuple[Optional[str], bool]:
    """
    Return the delivery mode the measured hand decides, and whether it is forced.

    An extended hand: handover. Without one: set-down once the wait reached
    hand_wait_sec where a table standoff exists; without a table standoff a
    handover once it reached hand_wait_long_sec, and then forced (no WAIT).
    """
    if hand_extended:
        return MODE_HANDOVER, False
    reached = waited_sec + REACHED_TOLERANCE_SEC
    if place_available:
        return (MODE_SET_DOWN if reached >= cfg.hand_wait_sec else None), False
    if reached >= cfg.hand_wait_long_sec:
        return MODE_HANDOVER, True
    return None, False


def allowed_answers(mode: Optional[str], forced: bool, admitted: bool, rechoices_left: bool,
                    refresh_left: bool) -> frozenset:
    """
    Return the valid answers at the pre-standoff (never empty, never OFFER with PLACE).

    A delivery the mode allows but the admission refuses leaves WAIT and a
    refresh: a RECHOOSE outside max_rechoices, while the refresh budget lasts.
    """
    if mode is not None and not admitted:
        return frozenset({core.WAIT} | ({RECHOOSE} if refresh_left else set()))
    if mode is None:
        return frozenset({core.WAIT} | ({RECHOOSE} if rechoices_left else set()))
    delivery = core.OFFER if mode == MODE_HANDOVER else core.PLACE
    if forced:
        return frozenset({delivery})
    return frozenset({delivery, core.WAIT} | ({RECHOOSE} if rechoices_left else set()))


def coerce(answer: str, allowed: frozenset) -> str:
    """
    Return `answer` when it is valid, else a valid one: RECHOOSE, then WAIT, then the delivery.

    A rule cannot read the mask: its delivery that the admission refuses becomes
    the refresh while one is left, then WAIT.
    """
    if answer in allowed:
        return answer
    for fallback in (RECHOOSE, core.WAIT, core.OFFER, core.PLACE):
        if fallback in allowed:
            return fallback
    raise ValueError("no valid answer")


# ---- the continuation ---------------------------------------------------------------------


@dataclasses.dataclass(frozen=True)
class Poll:
    """What the driver measured for one poll of the continuation."""

    now: float
    hard_stop: bool  # the hard layer reports a stop
    valid: bool  # valid(commitment, person)
    recoverable: bool  # recoverable(base, pre-standoff, person)
    pre_free: bool  # the pre-standoff is free and a route to it exists
    leg_complete: bool  # the active leg is complete (measured after it began)
    arm_at_carry: bool  # the arm is at the carry pose
    arm_on_trajectory: bool  # the arm is on the trajectory controller, not at carry
    # BASE_BACK's budget as the driver fixed it when the leg started; None: the cap.
    base_back_budget: Optional[float] = None


@dataclasses.dataclass(frozen=True)
class MonitorState:
    """The continuation's state of one OFFER or PLACE commitment."""

    state: str = ACTIVE
    leg: Optional[str] = None  # the active leg while WITHDRAWING
    attempts: int = 0  # withdrawals requested for this commitment
    t_w: float = 0.0  # when the current withdrawal was requested
    t_leg: float = 0.0  # when the active leg started
    t_abort: float = 0.0  # when ABORT_WAIT was entered


def released(state: MonitorState) -> MonitorState:
    """Return the state after the release: the commitment is over."""
    return dataclasses.replace(state, state=RELEASED, leg=None)


def _leg_from_measurement(poll: Poll) -> str:
    if poll.arm_at_carry:
        return BASE_BACK
    return CARRY if poll.arm_on_trajectory else HAND_BACK


def _withdraw(state: MonitorState, poll: Poll) -> tuple[MonitorState, tuple]:
    leg = _leg_from_measurement(poll)
    requested = dataclasses.replace(state, state=WITHDRAWING, leg=leg,
                                    attempts=state.attempts + 1, t_w=poll.now,
                                    t_leg=poll.now)
    return requested, (start(leg),)


def _abort_wait(state: MonitorState, poll: Poll, *actions: str) -> tuple[MonitorState, tuple]:
    waiting = dataclasses.replace(state, state=ABORT_WAIT, leg=None, t_abort=poll.now)
    return waiting, tuple(actions)


def base_back_budget(start: Pose2D, legs: tuple, speed: float, yaw_rate: float) -> float:
    """
    Return BASE_BACK's budget for the route `start` -> `legs` (poses, the last the goal).

    Each leg turns in place to its yaw at `yaw_rate`, translates at `speed`
    (the gate's limits at the lowest speed scale that moves), and has
    BASE_BACK_MARGIN_SEC; the sum is at most BASE_BACK_CAP_SEC.
    """
    if speed <= 0.0 or yaw_rate <= 0.0:
        raise ValueError(f"speed and yaw_rate must be positive, got {speed}, {yaw_rate}")
    total, here = 0.0, start
    for leg in legs:
        total += (abs(core.wrap_angle(leg[2] - here[2])) / yaw_rate
                  + math.dist(here[:2], leg[:2]) / speed + BASE_BACK_MARGIN_SEC)
        here = leg
    return min(BASE_BACK_CAP_SEC, total)


def leg_budget(leg: str, poll: Poll) -> float:
    """Return the active leg's budget in seconds."""
    if leg == BASE_BACK and poll.base_back_budget is not None:
        return min(BASE_BACK_CAP_SEC, poll.base_back_budget)
    return LEG_BUDGETS_SEC[leg]


def _step_withdrawing(state: MonitorState, poll: Poll) -> tuple[MonitorState, tuple]:
    if state.leg == CARRY and not poll.leg_complete:
        return state, ()  # not interrupted: judged when the motion ends
    if poll.now - state.t_leg >= leg_budget(state.leg, poll) - REACHED_TOLERANCE_SEC:
        if state.attempts >= WITHDRAWAL_ATTEMPTS:
            return dataclasses.replace(state, state=ABORTED, leg=None), (CANCEL,)
        return _abort_wait(state, poll, CANCEL)
    if not poll.pre_free:
        return _abort_wait(state, poll, CANCEL)
    if not poll.leg_complete:
        return state, ()
    if state.leg == BASE_BACK:
        return dataclasses.replace(state, state=RETURNED, leg=None), ()
    following = LEGS[LEGS.index(state.leg) + 1]
    return dataclasses.replace(state, leg=following, t_leg=poll.now), (start(following),)


def step(state: MonitorState, poll: Poll) -> tuple[MonitorState, tuple]:
    """
    Return the state after one poll and the actions for the driver.

    The first condition that applies decides: a hard-layer stop (nothing
    changes), the state's timeout, the retry budget, then validity and
    recovery. A withdrawal is requested on the first poll that is not valid.
    """
    if state.state in TERMINAL or poll.hard_stop:
        return state, ()
    if state.state == ACTIVE:
        if poll.valid:
            return state, ()
        if poll.recoverable:
            return _withdraw(state, poll)
        return _abort_wait(state, poll, PAUSE)
    if state.state == WITHDRAWING:
        return _step_withdrawing(state, poll)
    if poll.now - state.t_abort >= ABORT_WAIT_SEC - REACHED_TOLERANCE_SEC:
        return dataclasses.replace(state, state=ABORTED), ()
    if state.attempts >= WITHDRAWAL_ATTEMPTS or not poll.recoverable:
        return state, ()
    return _withdraw(state, poll)
