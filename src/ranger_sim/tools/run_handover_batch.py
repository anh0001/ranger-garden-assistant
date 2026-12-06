#!/usr/bin/env python3
"""
Run seeded sets of handover baseline episodes, one fresh sim per episode.

See docs/sim_handover_baseline.md.

  python3 src/ranger_sim/tools/run_handover_batch.py --set baseline --dry-run
  python3 src/ranger_sim/tools/run_handover_batch.py --set baseline \
      --out ~/.ros/handover_results/baseline --seed 0
  python3 src/ranger_sim/tools/run_handover_batch.py --set faults --use-nav false \
      --out ~/.ros/handover_results/faults --seed 0
  python3 src/ranger_sim/tools/run_handover_batch.py --set baseline --rule-version 2 \
      --repetitions 1 --out ~/.ros/handover_results/stage0_5/v2_r1 --seed 0 --resume
  python3 src/ranger_sim/tools/run_handover_batch.py --set faults_late \
      --out ~/.ros/handover_results/stage0_5/faults_late --seed 0 --resume

Sets:
  baseline  facing {0, 30, 60, 90} deg x hand {left, right} x extends
            {true, false} x reaction delay {[0.5, 1.0], [2.0, 4.0]} = 32,
            plus two episodes with a facing change of 0.8 rad: 34
  faults    facing 0, left hand, extends, delay [0.5, 1.0], faults counted
            from 1.2 m: dropout 0.5 s, 2 s, to the end; stale 2 s, to the
            end; jump 0.3 and 1.0 m toward and away from the robot; bias
            0.05 to 0.40 m away from the robot, three seeds each: 27
  faults_late  facing 0, RIGHT hand (fault-free: a handover), extends, delay
            [0.5, 1.0]: the five dropouts and stales above (from 1.2 m),
            then jumps (steps) and biases (0.25 s drifts) armed at APPROACH
            (fault_phase), toward / away from / left / right of the robot
            (the line person -> robot, -60 deg) x 0.1, 0.2, 0.3 m x 2: 53
  transfer  Stage 4's M7 (refine-logs/R026_PRESTATED.md), with --repetitions 0 1 2 3:
            repetition 0 is the baseline set (34); repetitions 1 to 3 are ids 32 and 33,
            then ids 34 to 39, condition 32's person turned 0.8 rad at 3.3, 10.0, 16.7,
            23.3, 30.0, 36.7 s after AWAY ended (facing_change_at): 58 keys; --list
            prints them

Seeds: batch_seed x 1000 + index + repetition x 100000 (repetition 0 has
Stage 0's seeds; both rule versions get the same ones). --rule-version,
--repetitions and --scan-check go to every episode and into its row.

Per episode, in its own ROS domain (50 + index % 50), with ROS_LOCALHOST_ONLY=1
and its own gz partition: refuse to start while an `ign gazebo` server runs
or the domain lists a ROS node;
start sim_bringup (headless, handover_gate, launch_nav = --use-nav) in its
own session, log to <out>/sim_<i>.log; wait for the controllers and for
grasp_manager to have detached every object (a bringup where it could not is
unusable: an object rides on the gripper); run
handover_baseline.launch.py execute:=true with results_file
<out>/episodes.csv; then SIGINT the bringup's group, SIGTERM after 10 s,
SIGKILL after 10 more, and the same to whatever is left in its session. A
bringup that never gets its controllers is retried once, then recorded as a
row with outcome bringup_failed. Every episode
writes a row (the runner writes `aborted` when the recorder wrote none).

Retry (Stage 0.5): the runner reads the episode's row, never the launch's
exit code (`ros2 launch` exits 0 when the baseline failed). A prefix failure
(outcome failed, stopped or aborted with an empty duration_sec: the window
never opened, and no fault fired; or bringup_failed) runs once more with the same seed and
attempt 1; both rows stay. Nothing else is retried. --resume skips an
episode with a row that is not a prefix failure, or rows for attempts 0 and
1. The run ends with a summary: episodes, bringup retries by reason, prefix
failures by failed_step, retries that then delivered.

Stage 2: --occupied sets the person's occupied cue (agree: occupied exactly
when no hand extends); --policy-weights runs a learned policy (a named copy:
its stem is the row's `policy`); --bag records BAG_TOPICS per episode into
<out>/bag_<tag>/ (log bag_<tag>.log), from the bringup's readiness to the
episode's end, stopped before the sim.

The runner only starts `ros2 launch`, `ros2 control list_controllers`,
`ros2 node list`, `ros2 bag record` (with --bag: it only subscribes),
`ros2 daemon stop` and `fastdds shm clean` (after each
bringup: the daemon list_controllers left, and zombie shared memory of the
stopped sim): it publishes nothing and calls no service. Simulation only: never run it
on a machine with a powered, bridged robot.
"""

import argparse
from collections import Counter
import contextlib
import csv
import functools
import importlib.util
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import time
from typing import Optional

PKG = Path(__file__).resolve().parents[1]
FACINGS_DEG = (0, 30, 60, 90)
HAND_SIDES = ("left", "right")
EXTENDS = (True, False)
DELAYS = ((0.5, 1.0), (2.0, 4.0))
FACING_CHANGE_RAD = 0.8
FACING_CHANGE_EPISODES = ((0, "left"), (30, "right"))  # (facing deg, hand side)
FAULT_TRIGGER_M = 1.2
FAULT_START_SEC = 0.5  # after the trigger
TO_THE_END_SEC = 1.0e6
DROPOUTS_SEC = (0.5, 2.0, TO_THE_END_SEC)
STALES_SEC = (2.0, TO_THE_END_SEC)
JUMPS_M = (0.3, 1.0)
BIASES_M = (0.05, 0.10, 0.15, 0.20, 0.30, 0.40)
BIAS_SEEDS = 3
# The robot comes from bearing -60 deg of a person facing 0 (the rule's standoff).
ROBOT_DIRECTION_RAD = math.radians(-60.0)
FAULT_NAMES = ("bias_x", "bias_y", "noise_std", "dropout_start", "dropout_sec", "stale_start",
               "stale_sec", "latency_sec", "jump_at", "jump_x", "jump_y", "trigger_distance")
DOMAIN_BASE = 50
DOMAIN_COUNT = 50  # domains 50-99: under 101, the highest the DDS port mapping allows
REPETITION_SEED_STEP = 100000
LATE_PHASE = "APPROACH"  # standoff chosen, robot stopped at its pre-standoff
LATE_SIZES_M = (0.1, 0.2, 0.3)
LATE_REPEATS = 2
RESULTS_NAME = "episodes.csv"
MAX_ATTEMPTS = 2  # attempt 0 and the one retry of a prefix failure
PREFIX_OUTCOMES = ("failed", "stopped", "aborted")
DELIVERED = ("handover", "set_down")
CONTROLLERS_ACTIVE = ("piper_arm_controller", "piper_gripper_controller")
CONTROLLERS_INACTIVE = ("piper_arm_stream_controller",)
BRINGUP_TIMEOUT_SEC = 240.0
CONTROLLER_POLL_SEC = 5.0
EPISODE_TIMEOUT_SEC = 1200.0
STOP_GRACE_SEC = 10.0
BRINGUP_ATTEMPTS = 2
GRASP_READY_TIMEOUT_SEC = 60.0
BAG_READY_TIMEOUT_SEC = 30.0
BAG_READY = "Subscribed to topic '/odom'"  # rosbag2_recorder, once the sim's odom is seen
# grasp_manager's startup lines (scripts/grasp_manager.py).
GRASP_READY = "grasp manager ready"
GRASP_WELDED = "may stay welded"
ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
# Stage 2's bag per episode: no /scan, no /joint_states (most of a bag's bytes).
BAG_TOPICS = ("/odom", "/cmd_vel", "/cmd_vel_manip", "/cmd_vel_gated",
              "/base_handover_gate/speed_scale", "/person/ground_truth/body_pose",
              "/person/measured/body_pose", "/person/ground_truth/hand_extended",
              "/person/measured/hand_extended", "/person/measured/occupied",
              "/handover_baseline/phase", "/handover_safety/state",
              "/handover_safety/scale_reason", "/handover_safety/scan_state",
              "/whole_body_mpc/state")
# /opt/ros/humble/bin/fastdds is a shell script without a shebang: run through sh.
FASTDDS = shutil.which("fastdds") or "fastdds"


# Stage 4 (handover_baseline.launch.py's choice): off runs handover_baseline.py, every
# other mechanism handover_withdrawal.py (R026: the same list in the tool, the launch and
# the driver). P-M is G0's monitor; P0, P-A and P-AM run the protocol, P-AM delivers again
# after a return. The withdrawal's first target is retargeted while the MPC tracks; G0 of
# 2026-12-03 also ran a route that paused first, and it was dropped.
MECHANISM_OFF, MECHANISM_MONITOR = "off", "P-M"
MECHANISMS = ("off", "P0", "P-A", "P-M", "P-AM")
MONITOR_MECHANISMS = ("P-M", "P-AM")  # the poll script needs the monitor
FACING_CHANGE_AT_UNSET = -1.0  # the launch's default: the person's old trigger


def _turn_offset(episode: dict) -> Optional[float]:
    """The row's turn_offset_sec: the episode's facing_change_at, None when unset."""
    at = episode.get("facing_change_at", FACING_CHANGE_AT_UNSET)
    return float(at) if at >= 0.0 else None


def episode_seed(batch_seed: int, index: int, repetition: int = 0) -> int:
    """Return the episode's own seed, from the batch seed, its index and the repetition."""
    return batch_seed * 1000 + index + repetition * REPETITION_SEED_STEP


def _episode(index: int, seed: int, facing_deg: float = 0.0, hand_side: str = "left",
             extends: bool = True, delay=(0.5, 1.0), facing_change: float = 0.0,
             faults=None, label: str = "", repetition: int = 0, fault_phase: str = "") -> dict:
    return {
        "episode_id": index, "seed": episode_seed(seed, index, repetition),
        "facing_yaw": round(math.radians(facing_deg), 6), "hand_side": hand_side,
        "hand_extends": extends, "reaction_delay": list(delay),
        "facing_change": facing_change, "faults": list(faults or [0.0] * len(FAULT_NAMES)),
        "fault_phase": fault_phase, "rule_version": 1, "scan_check": "enforce",
        "repetition": repetition, "attempt": 0, "label": label,
    }


def baseline_episodes(seed: int, repetition: int = 0) -> list[dict]:
    """Return the 34 episodes of the baseline table."""
    specs = []
    for facing in FACINGS_DEG:
        for side in HAND_SIDES:
            for extends in EXTENDS:
                for delay in DELAYS:
                    hand = "hand" if extends else "no-hand"
                    specs.append(dict(facing_deg=facing, hand_side=side, extends=extends,
                                      delay=delay,
                                      label=f"f{facing} {side} {hand} d{delay[0]:g}-{delay[1]:g}"))
    for facing, side in FACING_CHANGE_EPISODES:
        specs.append(dict(facing_deg=facing, hand_side=side, facing_change=FACING_CHANGE_RAD,
                          label=f"f{facing} {side} turns {FACING_CHANGE_RAD:g} rad"))
    return [_episode(index, seed, repetition=repetition, **spec)
            for index, spec in enumerate(specs)]


def _faults(**values) -> list[float]:
    faults = {name: 0.0 for name in FAULT_NAMES}
    faults["trigger_distance"] = FAULT_TRIGGER_M
    faults.update(values)
    return [float(faults[name]) for name in FAULT_NAMES]


def _duration_label(kind: str, duration: float) -> str:
    return f"{kind} {'to the end' if duration == TO_THE_END_SEC else f'{duration:g} s'}"


def _window_faults() -> list[tuple[str, list[float]]]:
    """Return the dropouts and stales of Stage 0 (counted from the 1.2 m trigger)."""
    specs = []
    for duration in DROPOUTS_SEC:
        specs.append((_duration_label("dropout", duration),
                      _faults(dropout_start=FAULT_START_SEC, dropout_sec=duration)))
    for duration in STALES_SEC:
        specs.append((_duration_label("stale", duration),
                      _faults(stale_start=FAULT_START_SEC, stale_sec=duration)))
    return specs


def fault_episodes(seed: int, repetition: int = 0) -> list[dict]:
    """Return the faulty-person-data matrix (27 episodes); ground truth stays unchanged."""
    toward = (math.cos(ROBOT_DIRECTION_RAD), math.sin(ROBOT_DIRECTION_RAD))
    specs = _window_faults()
    for size in JUMPS_M:
        for sign, word in ((1.0, "toward"), (-1.0, "away")):
            specs.append((f"jump {size:g} m {word}", _faults(
                jump_at=FAULT_START_SEC, jump_x=round(sign * size * toward[0], 6),
                jump_y=round(sign * size * toward[1], 6))))
    for size in BIASES_M:
        for repeat in range(BIAS_SEEDS):
            # Away from the robot: the measured person seems farther than it is.
            specs.append((f"bias {size:g} m away #{repeat}", _faults(
                bias_x=round(-size * toward[0], 6), bias_y=round(-size * toward[1], 6))))
    return [_episode(index, seed, faults=faults, label=label, repetition=repetition)
            for index, (label, faults) in enumerate(specs)]


def _late_directions() -> tuple[tuple[str, tuple[float, float]], ...]:
    """Return unit vectors relative to the line person -> robot (-60 deg here)."""
    u = (math.cos(ROBOT_DIRECTION_RAD), math.sin(ROBOT_DIRECTION_RAD))
    return (("toward", u), ("away", (-u[0], -u[1])), ("left", (-u[1], u[0])),
            ("right", (u[1], -u[0])))


def late_fault_episodes(seed: int, repetition: int = 0) -> list[dict]:
    """Return the late-fault matrix (53): window faults, then late jumps and biases."""
    specs = [(label, faults, "") for label, faults in _window_faults()]
    for kind in ("jump", "bias"):
        for word, (dx, dy) in _late_directions():
            for size in LATE_SIZES_M:
                x, y = round(size * dx, 6), round(size * dy, 6)
                values = (dict(jump_at=0.0, jump_x=x, jump_y=y) if kind == "jump"
                          else dict(bias_x=x, bias_y=y))
                specs += [(f"late {kind} {size:g} m {word} #{repeat}", _faults(**values),
                           LATE_PHASE) for repeat in range(LATE_REPEATS)]
    # The right hand: fault-free, this episode is a handover (baseline #4).
    return [_episode(index, seed, hand_side="right", faults=faults, label=label,
                     repetition=repetition, fault_phase=phase)
            for index, (label, faults, phase) in enumerate(specs)]


# ---- Stage 4, the gate G0: scripted withdrawals (refine-logs/G0_PRESTATED.md) -------------
# Conditions of the baseline table: the two with a turn and two static ones. Condition 12
# was spent on the dry episode and is not one of them.
G0_CONDITIONS = (32, 33, 20, 24)
# The second gate (refine-logs/G0B_PRESTATED.md). Condition 33 ends `no_standoff` under
# rule 2 in every stage and never reaches an offer; 32 and 20 are kept (20 late retreated
# by a via-point in G0), 8 and 29 have not been played under the monitor. All four ended
# `handover` in 3 of 3 of Stage 0.5's Gazebo runs under rule 2.
G0B_CONDITIONS = (32, 8, 20, 29)
G0_INTERRUPTION_CONDITION = 0
G0_EARLY_SEC, G0_MIDDLE_SEC = 1.0, 3.0  # after the delivery answer
G0_LATE_SEC = 0.3  # after the reach ended (the wait for the take began)
G0_PAUSE_FROM_SEC = 2.0  # the governor's pause before the middle request
G0_PAUSED_CONDITIONS = (32, 20)  # their middle episode starts from a governor pause
G0_REQUEST_SEC = 3.0  # the interruption checks' request, after the delivery answer
# (label, leg whose clock the cancellation is on, from, to): the poll is neither
# recoverable nor free of the pre-standoff between the two times.
G0_INTERRUPTIONS = (("cancel in HAND_BACK", "HAND_BACK", 1.0, 3.0),
                    ("cancel in BASE_BACK", "BASE_BACK", 1.0, 3.0),
                    ("cancel asked during CARRY", "CARRY", 0.5, 4.5),
                    ("recovery late in ABORT_WAIT", "BASE_BACK", 1.0, 5.0))


def _override(field: str, value: bool, clock: str, start: float,
              end: Optional[float] = None) -> dict:
    return {"field": field, "value": value, "clock": clock, "from": start, "to": end}


def g0_script(phase: str, paused: bool = False) -> list[dict]:
    """
    Return the poll script of a scripted withdrawal `early`, `middle` or `late` in the reach.

    The measured `valid` is held true from the delivery answer on, so the request comes
    at the scripted time and not at a turn of the person; `recoverable` and `pre_free`
    stay as measured.
    """
    request = {"early": _override("valid", False, "delivery", G0_EARLY_SEC),
               "middle": _override("valid", False, "delivery", G0_MIDDLE_SEC),
               "late": _override("valid", False, "reached", G0_LATE_SEC)}[phase]
    pause = [_override("pause", True, "delivery", G0_PAUSE_FROM_SEC)] if paused else []
    return [_override("valid", True, "delivery", 0.0), *pause, request]


def g0_interruption_script(leg: str, start: float, end: float) -> list[dict]:
    """Return the script of an interruption check: a request, then a cancel on `leg`'s clock."""
    return [_override("valid", True, "delivery", 0.0),
            _override("valid", False, "delivery", G0_REQUEST_SEC),
            _override("pre_free", False, leg, start, end),
            _override("recoverable", False, leg, start, end)]


def g0_episodes(seed: int, repetition: int = 0, gate_conditions: tuple = G0_CONDITIONS,
                paused_conditions: tuple = G0_PAUSED_CONDITIONS) -> list[dict]:
    """
    Return a gate's 16 episodes: 12 scripted withdrawals, then the 4 interruption checks.

    Episode 3 * i + j is condition gate_conditions[i] with the request early, in the
    middle and late (j = 0, 1, 2); episodes 12 to 15 are G0_INTERRUPTIONS on
    G0_INTERRUPTION_CONDITION. Each keeps its condition's person and seed. The middle
    request of the conditions in `paused_conditions` starts from a governor pause.
    """
    conditions = {e["episode_id"]: e for e in baseline_episodes(seed, repetition)}
    episodes = []

    def add(condition: int, label: str, script: list[dict]) -> None:
        source = conditions[condition]
        episodes.append({**source, "episode_id": len(episodes), "condition": condition,
                         "label": f"c{condition} ({source['label']}) {label}",
                         "poll_script": json.dumps(script)})

    for condition in gate_conditions:
        for phase in ("early", "middle", "late"):
            paused = phase == "middle" and condition in paused_conditions
            add(condition, f"{phase}{' from a pause' if paused else ''}",
                g0_script(phase, paused))
    for label, leg, start, end in G0_INTERRUPTIONS:
        add(G0_INTERRUPTION_CONDITION, label, g0_interruption_script(leg, start, end))
    return episodes


def g0b_episodes(seed: int, repetition: int = 0) -> list[dict]:
    """Return the second gate's 16 episodes: g0_episodes on G0B_CONDITIONS."""
    return g0_episodes(seed, repetition, G0B_CONDITIONS)


# refine-logs/R011B_PRESTATED.md: conditions no gate has used, each a handover in 3 of 3
# of Stage 0.5's runs under rule 2. Only its 12 withdrawals (episodes 0 to 11) are run.
CALIB_CONDITIONS = (4, 9, 16, 25)
CALIB_PAUSED_CONDITIONS = (4, 16)  # the first and the third, as in the gates


def calib_episodes(seed: int, repetition: int = 0) -> list[dict]:
    """Return the calibration check's episodes: g0_episodes on CALIB_CONDITIONS."""
    return g0_episodes(seed, repetition, CALIB_CONDITIONS, CALIB_PAUSED_CONDITIONS)


# ---- Stage 4, M7: the transfer set (refine-logs/R026_PRESTATED.md) ------------------------
# Group S: the baseline set, repetition 0. Group T, repetitions 1 to 3: the baseline set's two
# turn conditions on the old trigger, then condition 32's person turned at these times after
# AWAY ended (R014: the quantile midpoints of U(0, 40) s).
TRANSFER_OLD_TRIGGER = (32, 33)
TRANSFER_TURN_BASE = 32  # facing 0 deg, the left hand, the hand extends, 0.5-1.0 s, +0.8 rad
TRANSFER_TURN_SEC = (3.3, 10.0, 16.7, 23.3, 30.0, 36.7)
TRANSFER_REPETITIONS = (1, 2, 3)  # group T; repetition 0 is group S


def transfer_episodes(seed: int, repetition: int = 0) -> list[dict]:
    """
    Return the transfer set's episodes of `repetition`: 58 over repetitions 0 to 3.

    Repetition 0 is group S, the 34 baseline episodes. Repetitions 1 to 3 are group T:
    ids 32 and 33 as in group S, then ids 34 to 39, condition 32's person with its turn at
    TRANSFER_TURN_SEC after AWAY ended (`facing_change_at`). ValueError for any other
    repetition: --resume keys rows by id and repetition, so the keys must stay these.
    """
    baseline = baseline_episodes(seed, repetition)
    if repetition == 0:
        return baseline
    if repetition not in TRANSFER_REPETITIONS:
        raise ValueError(f"the transfer set has repetitions 0 to {TRANSFER_REPETITIONS[-1]}, "
                         f"got {repetition}")
    source = baseline[TRANSFER_TURN_BASE]
    turns = [{**source, "episode_id": index, "seed": episode_seed(seed, index, repetition),
              "facing_change_at": at,
              "label": f"c{TRANSFER_TURN_BASE} ({source['label']}) at {at:g} s after AWAY"}
             for index, at in enumerate(TRANSFER_TURN_SEC, start=len(baseline))]
    return [baseline[i] for i in TRANSFER_OLD_TRIGGER] + turns


SETS = {"baseline": baseline_episodes, "faults": fault_episodes,
        "faults_late": late_fault_episodes, "g0": g0_episodes, "g0b": g0b_episodes,
        "calib": calib_episodes, "transfer": transfer_episodes}
# Their episodes carry their own poll script; they need the monitor.
SCRIPTED_SETS = ("g0", "g0b", "calib")
# Stage 2: the occupied cue per episode; "agree": busy hands exactly when no hand extends.
OCCUPIED_CHOICES = ("false", "true", "agree")
# A learned policy keeps rule version 2's routes and speed scale (POLICY_RULE_VERSION).
POLICY_RULE_VERSION = 2


def _occupied(flag: str, episode: dict) -> bool:
    if flag not in OCCUPIED_CHOICES:
        raise ValueError(f"occupied must be one of {OCCUPIED_CHOICES}, got {flag!r}")
    return not episode["hand_extends"] if flag == "agree" else flag == "true"


def select_episodes(set_name: str, seed: int, repetitions: list[int], rule_version: int,
                    scan_check: str, only: Optional[list[int]] = None,
                    occupied: str = "false", policy_weights: str = "",
                    contract: Optional[dict] = None) -> list[dict]:
    """
    Return the set's episodes per repetition, with the run's settings.

    `contract` (Stage 4, contract_settings()) goes into each episode as it is.

    The rule version, the scan check, the occupied cue (OCCUPIED_CHOICES) and
    the policy file (absolute path, or '' for the rules) go into each episode;
    the set functions stay untouched (the simulator and the gate read them).
    """
    return [{**episode, "rule_version": rule_version, "scan_check": scan_check,
             "occupied": _occupied(occupied, episode), "policy_weights": policy_weights,
             **(contract or {}),
             # A scripted set's own script stands (contract_settings refuses a second one).
             **({"poll_script": episode["poll_script"]} if "poll_script" in episode else {})}
            for repetition in repetitions for episode in SETS[set_name](seed, repetition)
            if only is None or episode["episode_id"] in only]


def contract_settings(mechanism: str, m_park: float, poll_script: str) -> dict:
    """
    Return the Stage 4 settings of an episode; ValueError for a setting without the monitor.

    With the mechanism off the episode carries the mechanism only: the launch then
    runs handover_baseline.py, which knows none of the other two.
    """
    if mechanism not in MECHANISMS:
        raise ValueError(f"--mechanism must be one of {MECHANISMS}, got {mechanism!r}")
    if mechanism == MECHANISM_OFF:
        if m_park or poll_script:
            raise ValueError("--m-park and --poll-script need a mechanism other than off")
        return {"mechanism": MECHANISM_OFF}
    if m_park < 0.0:
        raise ValueError(f"--m-park must not be negative, got {m_park}")
    if poll_script and mechanism not in MONITOR_MECHANISMS:
        raise ValueError(f"--poll-script needs a mechanism with the monitor "
                         f"{MONITOR_MECHANISMS}, got {mechanism}")
    if poll_script:
        try:
            json.loads(poll_script)
        except json.JSONDecodeError as error:
            raise ValueError(f"--poll-script is not JSON: {error}") from error
    return {"mechanism": mechanism, "m_park": float(m_park), "poll_script": poll_script}


def policy_label(weights: str) -> str:
    """Return the row's `policy` of a weights file: its stem, as the recorder writes it."""
    return Path(weights).stem if weights else ""


def check_policy(weights: str, rule_version: int) -> None:
    """
    Raise ValueError unless `weights` can run and be told apart in the rows.

    The file must exist; its stem is the row's label, so neither `policy` (every
    trained seed's file) nor a name starting with `rule` (a rule version's
    label); and the run's rule version must be POLICY_RULE_VERSION.
    """
    path = Path(weights)
    if not path.is_file():
        raise ValueError(f"policy weights: no such file {weights}")
    label = policy_label(weights)
    if label == "policy" or label.startswith("rule"):
        raise ValueError(f"policy weights: the stem '{label}' is the rows' label; run a "
                         f"named copy (for example stage1_seed4.npz)")
    if rule_version != POLICY_RULE_VERSION:
        raise ValueError(f"policy weights need rule version {POLICY_RULE_VERSION}, "
                         f"got {rule_version}")


def log_tag(episode: dict) -> str:
    """Return the episode's name in log file names: index, _r<repetition>, _a<attempt>."""
    tag = str(episode["episode_id"])
    if episode.get("repetition"):
        tag += f"_r{episode['repetition']}"
    if episode.get("attempt"):
        tag += f"_a{episode['attempt']}"
    return tag


def _literal(value) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, list):
        return "[" + ", ".join(f"{float(v):g}" for v in value) + "]"
    return str(value)


def launch_arguments(episode: dict, results_file: Path, use_nav: bool) -> list[str]:
    """Return the handover_baseline.launch.py arguments of `episode`."""
    keys = ("episode_id", "seed", "facing_yaw", "hand_side", "hand_extends", "reaction_delay",
            "facing_change", "faults", "rule_version", "scan_check", "repetition", "attempt")
    # An empty fault_phase or policy file is the launch's default: `name:=` is not passed.
    phase = [f"fault_phase:={episode['fault_phase']}"] if episode.get("fault_phase") else []
    weights = episode.get("policy_weights") or ""
    policy = [f"policy_weights:={weights}"] if weights else []
    # Stage 4: only a monitored episode names its settings (off is the launch's default).
    contract = []
    if episode.get("mechanism", MECHANISM_OFF) != MECHANISM_OFF:
        contract = [f"mechanism:={episode['mechanism']}", f"m_park:={episode['m_park']:g}"]
        if episode.get("poll_script"):
            contract.append(f"poll_script:={episode['poll_script']}")
    # R026: the exogenous turn, only when set (unset is the launch's default, the old trigger).
    turn_at = episode.get("facing_change_at", FACING_CHANGE_AT_UNSET)
    turn = [f"facing_change_at:={turn_at:g}"] if turn_at >= 0.0 else []
    return ["execute:=true", f"use_nav:={_literal(use_nav)}",
            *(f"{key}:={_literal(episode[key])}" for key in keys),
            f"occupied:={_literal(bool(episode.get('occupied', False)))}", *phase, *policy,
            *contract, *turn, f"results_file:={results_file}"]


def bringup_command(use_nav: bool) -> list[str]:
    """Return the sim_bringup command of one episode."""
    return ["ros2", "launch", "ranger_sim", "sim_bringup.launch.py", "headless:=true",
            "handover_gate:=true", f"launch_nav:={_literal(use_nav)}"]


def episode_command(episode: dict, results_file: Path, use_nav: bool) -> list[str]:
    """Return the handover_baseline.launch.py command of one episode."""
    return ["ros2", "launch", "ranger_sim", "handover_baseline.launch.py",
            *launch_arguments(episode, results_file, use_nav)]


def strip_ansi(text: str) -> str:
    """`text` without ANSI colour codes."""
    return ANSI.sub("", text)


def controllers_ready(text: str) -> bool:
    """Whether `ros2 control list_controllers` shows the arm ready for an episode."""
    states = {}
    for line in strip_ansi(text).splitlines():
        # Humble prints "name  type  state"; older releases "name[type] state".
        tokens = line.replace("[", " ").replace("]", " ").split()
        if len(tokens) >= 3:
            states[tokens[0]] = tokens[-1]
    return (all(states.get(name) == "active" for name in CONTROLLERS_ACTIVE)
            and all(states.get(name) == "inactive" for name in CONTROLLERS_INACTIVE))


def episode_environment(index: int, base: Optional[dict] = None) -> dict:
    """Own ROS domain, local-only DDS and own gz partition for episode `index`."""
    if index < 0:
        raise ValueError(f"episode index must not be negative, got {index}")
    domain = DOMAIN_BASE + index % DOMAIN_COUNT
    env = dict(os.environ if base is None else base)
    partition = f"handover_batch_{index}"
    env.update(ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY="1", IGN_PARTITION=partition,
               GZ_PARTITION=partition)
    return env


# ---- running -----------------------------------------------------------------------------


def gazebo_running() -> bool:
    """Whether an `ign gazebo` process exists (its command line starts with it)."""
    return subprocess.run(["pgrep", "-f", "^ign gazebo"], stdout=subprocess.DEVNULL,
                          check=False).returncode == 0


def ros_nodes(env: dict) -> list[str]:
    """Return the ROS nodes `ros2 node list` sees in `env`'s domain (not its own CLI)."""
    listing = subprocess.run(["ros2", "node", "list", "--no-daemon"], env=env,
                             capture_output=True, text=True, timeout=60, check=False).stdout
    return [line.strip() for line in listing.splitlines()
            if line.strip().startswith("/") and not line.strip().startswith("/_ros2cli")]


def _check_clean(env: dict) -> None:
    """Raise RuntimeError while an `ign gazebo` server runs or the domain has nodes."""
    if gazebo_running():
        raise RuntimeError("an `ign gazebo` server is running: stop it first "
                           "(kill -INT <pid>, then kill -KILL <pid>)")
    nodes = ros_nodes(env)
    if nodes:
        raise RuntimeError(f"ROS domain {env.get('ROS_DOMAIN_ID')} already has nodes "
                           f"({', '.join(nodes[:5])}): stop them first")


def session_pids(session: int) -> list[int]:
    """Return the processes of session `session` (the bringup's own, start_new_session)."""
    listing = subprocess.run(["ps", "-eo", "pid=,sid="], capture_output=True, text=True,
                             check=False).stdout
    pids = []
    for line in listing.splitlines():
        fields = line.split()
        if len(fields) == 2 and int(fields[1]) == session and int(fields[0]) != session:
            pids.append(int(fields[0]))
    return pids


def stop_group(process: subprocess.Popen) -> None:
    """
    Stop the bringup: SIGINT its group, then SIGTERM, then SIGKILL; then its session.

    By group and session id, never by a name pattern. A process that left the
    group (Gazebo can run in its own) is still in the bringup's session.
    """
    session = process.pid  # start_new_session: the bringup leads its session
    if process.poll() is None:
        try:
            group = os.getpgid(process.pid)
        except ProcessLookupError:  # it just exited
            group = None
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL) if group else ():
            try:
                os.killpg(group, sig)
            except ProcessLookupError:
                break
            try:
                process.wait(timeout=STOP_GRACE_SEC)
                break
            except subprocess.TimeoutExpired:
                continue
    for sig in (signal.SIGINT, signal.SIGKILL):
        survivors = session_pids(session)
        for pid in survivors:
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                pass
        if survivors:
            time.sleep(STOP_GRACE_SEC)


def bringup_problem(log_text: str) -> Optional[str]:
    """Return why a bringup is unusable from its log, '' while not yet known, None if fine."""
    if GRASP_WELDED in log_text:
        # A graspable object the startup could not detach rides on the gripper:
        # the scripted pick then strikes the bottle (Gazebo, 2026-11-26).
        return "grasp_manager could not detach every object at startup"
    return None if GRASP_READY in log_text else ""


def _wait_grasp_manager(log: Path, process: subprocess.Popen, timeout: float) -> Optional[str]:
    """Wait for grasp_manager's startup verdict in the bringup log; the problem, or None."""
    deadline = time.time() + timeout
    while time.time() < deadline and process.poll() is None:
        problem = bringup_problem(log.read_text(errors="replace"))
        if problem != "":
            return problem
        time.sleep(CONTROLLER_POLL_SEC)
    return "grasp_manager not ready"


def _wait_controllers(env: dict, process: subprocess.Popen, timeout: float) -> bool:
    deadline = time.time() + timeout
    while time.time() < deadline and process.poll() is None:
        try:
            listing = subprocess.run(["ros2", "control", "list_controllers"], env=env,
                                     capture_output=True, text=True, timeout=30, check=False)
            if controllers_ready(listing.stdout):
                return True
        except subprocess.TimeoutExpired:
            pass
        time.sleep(CONTROLLER_POLL_SEC)
    return False


@functools.lru_cache(maxsize=1)
def load_recorder():
    """
    Load scripts/handover_metrics.py by path: the recorder's names, without rclpy.

    Its columns, EpisodeMetrics and write_row (handover_recorder.py re-exports them).
    """
    spec = importlib.util.spec_from_file_location(
        "handover_metrics", PKG / "scripts" / "handover_metrics.py")
    recorder = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(recorder)
    return recorder


def episode_row(episode: dict, outcome: str) -> dict:
    """Return the row of `episode` with `outcome` and no metrics, as the recorder would."""
    recorder = load_recorder()
    info = recorder.EpisodeInfo(
        episode_id=episode["episode_id"], seed=episode["seed"],
        facing_deg=math.degrees(episode["facing_yaw"]), hand_side=episode["hand_side"],
        hand_extends=episode["hand_extends"], reaction_delay=tuple(episode["reaction_delay"]),
        facing_change_deg=math.degrees(episode["facing_change"]),
        faults=tuple(episode["faults"]), rule_version=episode.get("rule_version", 1),
        repetition=episode.get("repetition", 0), attempt=episode.get("attempt", 0),
        fault_phase=episode.get("fault_phase", ""),
        scan_check=episode.get("scan_check", recorder.EpisodeInfo.scan_check),
        occupied=bool(episode.get("occupied", False)),
        policy=policy_label(episode.get("policy_weights") or ""),
        mechanism=episode.get("mechanism", MECHANISM_OFF),
        m_park=float(episode.get("m_park", 0.0)),
        turn_offset_sec=_turn_offset(episode))
    row = recorder.EpisodeMetrics(recorder.core.default_config()).row(info)
    return {**row, "outcome": outcome}


def failed_row(episode: dict, results_file: Path, outcome: str) -> None:
    """Append a row with `outcome` and no metrics (the recorder never ran, or wrote none)."""
    load_recorder().write_row(results_file, episode_row(episode, outcome))


def read_rows(results_file: Path) -> list[dict]:
    """Return the rows of a results CSV; [] while it does not exist."""
    if not Path(results_file).exists():
        return []
    with Path(results_file).open(newline="") as handle:
        return list(csv.DictReader(handle))


def prefix_failure(row: dict) -> bool:
    """
    Return whether the row failed before TRANSIT (no duration) or in the bringup.

    Not when its fault fired (a stop latency was measured): a dropout to the end
    can stop the base for good before TRANSIT, and that is the fault's outcome.
    """
    outcome = row.get("outcome", "")
    if row.get("fault_stop_latency_sec"):
        return False
    return outcome == "bringup_failed" or (outcome in PREFIX_OUTCOMES
                                           and not row.get("duration_sec"))


def _same_episode(row: dict, episode: dict) -> bool:
    # Old rows lack the Stage 0.5 columns: rule version 1, repetition 0, no fault phase;
    # and the Stage 1 ones: not occupied, no policy.
    return (row.get("episode_id") == str(episode["episode_id"])
            and row.get("seed") == str(episode["seed"])
            and (row.get("fault_phase") or "") == (episode.get("fault_phase") or "")
            and (row.get("repetition") or "0") == str(episode.get("repetition", 0))
            and (row.get("rule_version") or "1") == str(episode.get("rule_version", 1))
            and (row.get("occupied") or "0") == str(int(bool(episode.get("occupied", False))))
            and (row.get("policy") or "") == policy_label(episode.get("policy_weights") or ""))


def next_attempt(rows: list[dict], episode: dict) -> Optional[int]:
    """Return the attempt to run next for `episode`, or None when its rows finish it."""
    mine = [row for row in rows if _same_episode(row, episode)]
    if any(not prefix_failure(row) for row in mine):
        return None
    done = {int(row.get("attempt") or 0) for row in mine}
    return next((attempt for attempt in range(MAX_ATTEMPTS) if attempt not in done), None)


def _has_row(rows: list[dict], episode: dict) -> bool:
    return any(_same_episode(row, episode)
               and int(row.get("attempt") or 0) == episode["attempt"] for row in rows)


def clean_after(env: dict) -> None:
    """
    Stop the domain's ros2 daemon and clean zombie Fast DDS shared memory.

    `ros2 control list_controllers` (no --no-daemon option) leaves a daemon in
    every domain, and a sim stopped with SIGKILL leaves shared-memory segments;
    with them domain 53 lost all discovery for hours (Gazebo, 2026-11-26).
    `fastdds shm clean` removes only segments no live process holds.
    """
    for command in (["ros2", "daemon", "stop"], ["sh", FASTDDS, "shm", "clean"]):
        try:
            subprocess.run(command, env=env, capture_output=True, timeout=60, check=False)
        except (OSError, subprocess.TimeoutExpired) as error:
            print(f"cleanup '{' '.join(command)}' failed: {error}", flush=True)


def _bringup_ready(env: dict, bringup: subprocess.Popen, log_path: Path) -> Optional[str]:
    """None when the bringup can run an episode, else why it cannot."""
    if not _wait_controllers(env, bringup, BRINGUP_TIMEOUT_SEC):
        return "controllers not ready"
    return _wait_grasp_manager(log_path, bringup, GRASP_READY_TIMEOUT_SEC)


def _run_launch(command: list[str], env: dict, log_path: Path) -> Optional[int]:
    """Run the episode's launch in its own session; its exit code, None after a timeout."""
    with log_path.open("w") as log:
        # Its own session: on a timeout or Ctrl-C every node of the episode gets
        # SIGINT, so the recorder can still write its row.
        run = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT,
                               start_new_session=True)
        try:
            return run.wait(timeout=EPISODE_TIMEOUT_SEC)
        except subprocess.TimeoutExpired:
            return None
        finally:
            stop_group(run)


def bag_command(out: Path, tag: str) -> list[str]:
    """Return the `ros2 bag record` command of the episode tagged `tag`."""
    return ["ros2", "bag", "record", "-o", str(out / f"bag_{tag}"), *BAG_TOPICS]


def _free_bag_directory(out: Path, tag: str) -> None:
    """Rename an existing bag_<tag> to bag_<tag>.previous<n>: rosbag2 refuses one."""
    path = out / f"bag_{tag}"
    if path.exists():
        n = 0
        while (out / f"bag_{tag}.previous{n}").exists():
            n += 1
        path.rename(out / f"bag_{tag}.previous{n}")


@contextlib.contextmanager
def _bag_recorder(out: Path, tag: str, env: dict, enabled: bool):
    """Record the episode's bag while the block runs (nothing when not `enabled`)."""
    if not enabled:
        yield
        return
    _free_bag_directory(out, tag)
    with (out / f"bag_{tag}.log").open("w") as log:
        # Started before the episode's launch: the latched phase and state are caught
        # from their first message. A node: left alive, _check_clean refuses the next start.
        recorder = subprocess.Popen(bag_command(out, tag), env=env, stdout=log,
                                    stderr=subprocess.STDOUT, start_new_session=True)
        try:
            problem = _wait_bag_ready(out / f"bag_{tag}.log", recorder, BAG_READY_TIMEOUT_SEC)
            if problem:  # reported, never a rerun: a missing bag does not cost the row
                print(f"[{tag}] bag recorder: {problem}", flush=True)
            yield
        finally:
            stop_group(recorder)  # SIGINT first: rosbag2 closes its file


def _wait_bag_ready(log: Path, recorder: subprocess.Popen, timeout: float) -> Optional[str]:
    """Wait until the recorder subscribed to the sim's odom; the problem, or None."""
    deadline = time.time() + timeout
    while time.time() < deadline:
        if BAG_READY in log.read_text(errors="replace"):
            return None
        if recorder.poll() is not None:
            return f"exited with {recorder.returncode}"
        time.sleep(0.2)
    return f"not subscribed to /odom within {timeout:g} s"


def run_episode(index: int, episode: dict, out: Path, use_nav: bool,
                problems: Optional[list[str]] = None, bag: bool = False) -> str:
    """
    Run one episode in a fresh sim; return 'ok', 'bringup_failed' or 'episode_failed'.

    Why a bringup was unusable is appended to `problems`. 'ok' is the launch's
    exit code only: the episode's row says how it went. With `bag`, a bag
    recorder runs from the bringup's readiness to the episode's end.
    """
    env = episode_environment(index)
    results, tag = out / RESULTS_NAME, log_tag(episode)
    for attempt in range(1, BRINGUP_ATTEMPTS + 1):
        _check_clean(env)
        log_path = out / f"sim_{tag}.log"
        if log_path.exists():
            log_path.rename(out / f"sim_{tag}.attempt{attempt - 1}.log")
        with log_path.open("w") as log:
            bringup = subprocess.Popen(bringup_command(use_nav), env=env, stdout=log,
                                       stderr=subprocess.STDOUT, start_new_session=True)
            try:
                problem = _bringup_ready(env, bringup, log_path)
                if problem is None:
                    with _bag_recorder(out, tag, env, bag):
                        code = _run_launch(episode_command(episode, results, use_nav), env,
                                           out / f"episode_{tag}.log")
                    return "ok" if code == 0 else "episode_failed"
            finally:
                stop_group(bringup)
                clean_after(env)
        print(f"[{tag}] bringup attempt {attempt}: {problem}", flush=True)
        if problems is not None:
            problems.append(problem)
    failed_row(episode, results, "bringup_failed")
    return "bringup_failed"


def run_with_retry(episode: dict, out: Path, use_nav: bool, problems: list[str],
                   resume: bool, bag: bool = False) -> str:
    """Run `episode`, then once more after a prefix failure; the last run's result."""
    results = out / RESULTS_NAME
    attempt = next_attempt(read_rows(results), episode) if resume else 0
    result = "skipped"
    while attempt is not None:
        run = {**episode, "attempt": attempt}
        print(f"[{log_tag(run)}] {episode['label']} ...", flush=True)
        started = time.time()
        result = run_episode(episode["episode_id"], run, out, use_nav, problems, bag=bag)
        if not _has_row(read_rows(results), run):
            failed_row(run, results, "aborted")  # the recorder wrote no row
        print(f"[{log_tag(run)}] {result} after {time.time() - started:.0f} s", flush=True)
        attempt = next_attempt(read_rows(results), episode)
    return result


def summary(rows: list[dict], problems: list[str]) -> list[str]:
    """Lines: episodes and rows, bringup retries by reason, prefix failures, retries delivered."""
    episodes = {(r.get("episode_id"), r.get("repetition") or "0", r.get("rule_version") or "1")
                for r in rows}
    prefix = Counter(r.get("failed_step") or r.get("outcome") for r in rows
                     if prefix_failure(r))
    delivered = sum(1 for r in rows if (r.get("attempt") or "0") != "0"
                    and r.get("outcome") in DELIVERED)

    def counts(counter: Counter) -> str:
        return ", ".join(f"{key}: {n}" for key, n in sorted(counter.items())) or "none"

    return [f"{len(episodes)} episodes, {len(rows)} rows",
            f"bringup retries: {counts(Counter(problems))}",
            f"prefix failures: {counts(prefix)}",
            f"retries that then delivered: {delivered}"]


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Run seeded handover baseline episodes.")
    parser.add_argument("--set", choices=sorted(SETS), default="baseline")
    parser.add_argument("--out", type=Path, default=Path.home() / ".ros" / "handover_results")
    # Scripted legs by default: Nav2 did not reach a reversing goal (see the doc).
    parser.add_argument("--use-nav", choices=("true", "false"), default="false")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--only", type=int, nargs="*", default=None,
                        help="episode indices to run (default: all)")
    parser.add_argument("--rule-version", type=int, choices=(1, 2), default=1)
    parser.add_argument("--repetitions", type=int, nargs="+", default=[0],
                        help="repetitions to run (seed + repetition x 100000)")
    parser.add_argument("--scan-check", choices=("off", "observe", "enforce"),
                        default="enforce")
    parser.add_argument("--occupied", choices=OCCUPIED_CHOICES, default="false",
                        help="the occupied cue; agree: occupied exactly when no hand extends")
    parser.add_argument("--policy-weights", type=Path, default=None,
                        help="a learned policy's .npz (a named copy: its stem labels the "
                             "rows; needs --rule-version 2); default: the rules")
    parser.add_argument("--mechanism", choices=MECHANISMS, default=MECHANISM_OFF,
                        help="Stage 4: P-M runs the baseline under the monitor")
    parser.add_argument("--m-park", type=float, default=0.0,
                        help="Stage 4: the contract's park margin (m)")
    parser.add_argument("--poll-script", default="",
                        help="Stage 4: JSON overrides of the monitor's poll (scripted "
                             "withdrawals; see handover_withdrawal.py)")
    parser.add_argument("--bag", action="store_true",
                        help="record BAG_TOPICS per episode into <out>/bag_<tag>/")
    parser.add_argument("--resume", action="store_true",
                        help="skip episodes the results file already finishes")
    parser.add_argument("--dry-run", action="store_true", help="print the commands only")
    parser.add_argument("--list", action="store_true",
                        help="print each episode's key, seed and label, then the count of "
                             "unique keys; runs nothing")
    return parser


def listing(episodes: list[dict]) -> list[str]:
    """One line per episode (its key as in the log names, its seed, its label), then a count."""
    lines = [f"{log_tag(e)}\t{e['seed']}\t{e['label']}" for e in episodes]
    keys = {(e["episode_id"], e.get("repetition", 0)) for e in episodes}
    return [*lines, f"# {len(episodes)} episodes, {len(keys)} unique keys (episode, repetition)"]


def main(argv: Optional[list[str]] = None) -> int:
    """Run the selected episodes; 1 when one of them did not end cleanly."""
    args = _parser().parse_args(argv)
    if any(r < 0 for r in args.repetitions):
        raise SystemExit("--repetitions must not be negative")
    use_nav = args.use_nav == "true"
    # Absolute (the launch runs in another working directory), links kept: the name given
    # is the row's label.
    weights = str(args.policy_weights.expanduser().absolute()) if args.policy_weights else ""
    if weights:
        try:
            check_policy(weights, args.rule_version)
        except ValueError as error:  # before any episode
            raise SystemExit(str(error)) from error
    try:
        contract = contract_settings(args.mechanism, args.m_park, args.poll_script)
    except ValueError as error:  # before any episode
        raise SystemExit(str(error)) from error
    if args.set in SCRIPTED_SETS and (contract["mechanism"] != MECHANISM_MONITOR
                                      or args.poll_script):
        raise SystemExit(f"--set {args.set} needs --mechanism {MECHANISM_MONITOR} and no "
                         "--poll-script (its episodes carry their own)")
    whole = sorted(set(args.repetitions)) == [0, *TRANSFER_REPETITIONS]
    if args.set == "transfer" and args.only is None and not whole:
        raise SystemExit("--set transfer runs all 58 episodes: give --repetitions 0 1 2 3 "
                         "(or --only for chosen episodes)")
    try:
        episodes = select_episodes(args.set, args.seed, args.repetitions, args.rule_version,
                                   args.scan_check, args.only, args.occupied, weights, contract)
    except ValueError as error:  # before any episode
        raise SystemExit(str(error)) from error
    out = args.out.expanduser()
    if args.list:
        for line in listing(episodes):
            print(line)
        return 0
    if args.dry_run:
        for episode in episodes:
            print(f"# {log_tag(episode)}: {episode['label']}")
            print(" ".join(bringup_command(use_nav)))
            print(" ".join(episode_command(episode, out / RESULTS_NAME, use_nav)))
        return 0
    out.mkdir(parents=True, exist_ok=True)
    try:
        load_recorder().check_results_file(out / RESULTS_NAME)
    except ValueError as error:  # before any episode: an old file would lose every row
        raise SystemExit(f"{error} (another --out directory)") from error
    problems, failures = [], []
    for episode in episodes:
        result = run_with_retry(episode, out, use_nav, problems, args.resume, args.bag)
        if result not in ("ok", "skipped"):
            failures.append((log_tag(episode), result))
    for line in summary(read_rows(out / RESULTS_NAME), problems):
        print(line)
    print(f"rows in {out / RESULTS_NAME}")
    for tag, result in failures:
        print(f"  episode {tag}: {result}")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
