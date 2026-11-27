"""
Unit tests for scripts/handover_scan.py (no simulator).

A synthetic nav_scan (360 rays of 1 deg from the base origin, cast against
rectangles and discs) of the house scene: the chair's armrests and backrest,
the proxy's torso and lap, the table, a stranger. Checks the point classes,
the blind sector and the blocked beams, the expectation, and the
consecutive-scan rules of ScanCheck.
"""

import dataclasses
import importlib.util
import math
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location("handover_scan",
                                               PKG / "scripts" / "handover_scan.py")
scan = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(scan)
core = scan.core
CFG = core.default_config()
SCAN_CFG = scan.default_scan_config()
OPEN = dataclasses.replace(SCAN_CFG, blind_half_angle=0.05)  # no arm in front
SECTOR = dataclasses.replace(SCAN_CFG, blind_half_angle=0.45)  # the plan's carry-pose estimate

PERSON_XY = (0.504, -0.858)
ARMRESTS = ((0.336, -1.093, 0.691, -1.037), (0.332, -0.681, 0.688, -0.620))
BACKREST = (0.271, -1.06, 0.352, -0.66)
TABLE_FRAME = (1.082, -1.045, 1.418, 0.439)
RAYS = 360


def _person(facing_deg=0.0):
    return core.PersonState(*PERSON_XY, math.radians(facing_deg), (0.0, 0.0, 0.0), False,
                            False, 0.0)


def _lap(person):
    """Return the lap box (person_proxy.sdf) of a person facing 0: x 0.17-0.45 ahead, 0.32 wide."""
    assert person.facing == 0.0
    return (person.x + 0.17, person.y - 0.16, person.x + 0.45, person.y + 0.16)


def _ray_rect(origin, direction, rect):
    t_low, t_high = -math.inf, math.inf
    for o, d, low, high in ((origin[0], direction[0], rect[0], rect[2]),
                            (origin[1], direction[1], rect[1], rect[3])):
        if abs(d) < 1e-12:
            if not low <= o <= high:
                return math.inf
            continue
        t1, t2 = sorted(((low - o) / d, (high - o) / d))
        t_low, t_high = max(t_low, t1), min(t_high, t2)
    if t_high < max(t_low, 0.0):
        return math.inf
    return max(t_low, 0.0)


def _ray_disc(origin, direction, disc):
    cx, cy, r = disc
    fx, fy = origin[0] - cx, origin[1] - cy
    b = fx * direction[0] + fy * direction[1]
    c = fx * fx + fy * fy - r * r
    root = b * b - c
    if root < 0.0:
        return math.inf
    t = -b - math.sqrt(root)
    return t if t >= 0.0 else math.inf


def _scan(base, rects=(), discs=(), own=()):
    """Ranges seen from `base` (odom pose); `own`: rectangles in the base frame (the arm)."""
    ranges = []
    for i in range(RAYS):
        local_angle = -math.pi + i * 2.0 * math.pi / RAYS
        angle = base[2] + local_angle
        direction = (math.cos(angle), math.sin(angle))
        hits = [_ray_rect(base[:2], direction, rect) for rect in rects]
        hits += [_ray_disc(base[:2], direction, disc) for disc in discs]
        hits += [_ray_rect((0.0, 0.0), (math.cos(local_angle), math.sin(local_angle)), rect)
                 for rect in own]
        r = min(hits, default=math.inf)
        ranges.append(-math.inf if r < 0.15 else (r if r <= 20.0 else math.inf))
    return scan.Scan(tuple(ranges), -math.pi, 2.0 * math.pi / RAYS, 0.15, 20.0)


def _standoff(person, bearing_deg, distance=0.7):
    return core.standoff_pose(person, math.radians(bearing_deg), distance, 0.0, CFG)


def _scene(person, stranger=None):
    rects = (*ARMRESTS, BACKREST, TABLE_FRAME, _lap(person))
    discs = ((person.x, person.y, 0.17),) + ((stranger,) if stranger else ())
    return rects, discs


# ---- classification ---------------------------------------------------------------------


def test_the_scene_seen_from_the_facing_0_standoff():
    person = _person()
    base = _standoff(person, -60)
    rects, discs = _scene(person, stranger=(0.95, -0.25, 0.05))  # 0.39 m off the capsule

    view = scan.classify(_scan(base, rects, discs), base, person, CFG, OPEN)

    assert view.static >= 3  # armrests, backrest
    assert view.person >= SCAN_CFG.min_points  # the lap
    assert view.strangers_in_zone >= SCAN_CFG.min_points  # the disc beyond the lap
    assert view.near == 0 and view.expected


def test_without_the_stranger_nothing_is_unexplained_but_the_person():
    person = _person()
    base = _standoff(person, -60)
    rects, discs = _scene(person)

    view = scan.classify(_scan(base, rects, discs), base, person, CFG, OPEN)

    assert view.strangers_in_zone == 0 and view.stranger == 0


def test_the_blind_sector_removes_points_and_the_expectation():
    person = _person()
    base = _standoff(person, -60)  # the lap is 4-23 deg right of the heading
    rects, discs = _scene(person)

    view = scan.classify(_scan(base, rects, discs), base, person, CFG, SECTOR)

    assert view.blind > 0 and view.person < SCAN_CFG.min_points
    assert not view.expected


def test_without_a_fixed_sector_the_lap_shows_from_the_facing_0_standoff():
    # The Gazebo survey's default: the arm's shadow comes from the blocked beams only.
    person = _person()
    base = _standoff(person, -60)
    rects, discs = _scene(person)

    view = scan.classify(_scan(base, rects, discs), base, person, CFG, SCAN_CFG)

    assert SCAN_CFG.blind_half_angle == 0.0 and view.blind == 0
    assert view.person >= SCAN_CFG.min_points and view.expected


def test_beams_the_arm_blocks_are_unseen_too():
    person = _person()
    base = _standoff(person, -60)
    rects, discs = _scene(person)
    arm = ((0.16, -0.40, 0.22, 0.40),)  # inside the footprint, across the whole lap

    view = scan.classify(_scan(base, rects, discs, own=arm), base, person, CFG, OPEN)

    assert view.own > 0 and view.person == 0
    assert not view.expected


def test_a_reading_under_the_minimum_range_blocks_its_beam():
    person = _person()
    base = _standoff(person, -60)
    rects, discs = _scene(person)
    arm = ((0.05, -0.40, 0.10, 0.40),)  # closer than range_min: -inf readings

    view = scan.classify(_scan(base, rects, discs, own=arm), base, person, CFG, OPEN)

    assert view.person == 0 and not view.expected


def test_nothing_is_expected_behind_the_table():
    person = _person()
    base = (2.0, -0.858, math.pi)  # across the table, facing the person
    rects, discs = _scene(person)

    view = scan.classify(_scan(base, rects, discs), base, person, CFG, OPEN)

    assert not view.expected


def test_an_object_inside_the_stop_distance_is_near():
    person = _person()
    base = _standoff(person, -60)
    corner = core.from_frame(base, (0.50, -0.30))  # 0.11 m off the footprint, ahead-right

    view = scan.classify(_scan(base, discs=((*corner, 0.03),)), base, person, CFG, OPEN)

    assert view.near >= 1


def test_points_beyond_scan_range_and_non_finite_readings_are_dropped():
    person = _person()
    base = (-2.0, 0.0, 0.0)
    far = scan.Scan((math.nan, math.inf, 3.0, 0.5) + (math.inf,) * 356, -math.pi,
                    2.0 * math.pi / RAYS, 0.15, 20.0)

    view = scan.classify(far, base, person, CFG, OPEN)

    assert (view.person, view.stranger, view.static, view.near) == (0, 1, 0, 0)


def test_without_a_measured_person_every_unexplained_point_is_a_stranger():
    person = _person()
    base = _standoff(person, -60)
    rects, discs = _scene(person)

    view = scan.classify(_scan(base, rects, discs), base, None, CFG, OPEN)

    assert view.person == 0 and view.stranger > 0 and not view.expected


# ---- the consecutive-scan rules ----------------------------------------------------------


def _view(**values):
    fields = dict(expected=True, person=5, strangers_in_zone=0, near=0, stranger=0, static=0,
                  own=0, blind=0, stranger_box=None)
    fields.update(values)
    return scan.ScanView(**fields)


@pytest.mark.parametrize("view, reason", [
    (_view(near=1), scan.REASON_NEAR),
    (_view(strangers_in_zone=4), scan.REASON_STRANGER),
])
def test_each_stopping_rule_needs_two_scans(view, reason):
    check = scan.ScanCheck(SCAN_CFG)
    check.update(view, 1.0)
    assert check.reason(1.0) == ""

    check.update(view, 1.07)

    assert check.reason(1.07) == reason
    assert check.state(1.07) == scan.MISMATCH + reason


def test_agreement_needs_two_scans_and_a_mismatch_breaks_it():
    check = scan.ScanCheck(SCAN_CFG)
    check.update(_view(), 1.0)
    assert not check.agrees(1.0) and check.state(1.0) == scan.UNSURE

    check.update(_view(), 1.07)
    assert check.agrees(1.07) and check.state(1.07) == scan.AGREE

    check.update(_view(person=1), 1.13)
    assert not check.agrees(1.13)


def test_a_view_without_the_person_in_sight_is_blind_never_agreement():
    check = scan.ScanCheck(SCAN_CFG)
    for t in (1.0, 1.07, 1.13):
        check.update(_view(expected=False, person=0), t)

    assert check.state(1.13) == scan.BLIND and not check.agrees(1.13)
    assert check.reason(1.13) == ""


def test_no_fresh_scan_is_stale():
    check = scan.ScanCheck(SCAN_CFG)
    assert check.state(0.0) == scan.STALE and check.reason(0.0) == scan.REASON_STALE

    check.update(_view(), 1.0)
    check.update(_view(), 1.07)

    assert check.reason(1.5) == ""
    assert check.reason(1.6) == scan.REASON_STALE and not check.agrees(1.6)
    assert check.reason(0.5) == scan.REASON_STALE  # a clock jump back is stale too


# ---- config -------------------------------------------------------------------------------


def test_the_defaults_parse_and_name_a_bad_key():
    assert scan.scan_config_from_parameters(scan.SCAN_DEFAULTS) == SCAN_CFG
    for key, value in (("scan_min_points", 0), ("scan_confirm", 1.5), ("scan_range", -1.0),
                       ("scan_static", [1.0, 2.0, 3.0]), ("scan_blind_half_angle", 4.0)):
        with pytest.raises(ValueError, match=key):
            scan.scan_config_from_parameters({**scan.SCAN_DEFAULTS, key: value})


def test_the_proxys_lap_is_in_the_scan_plane():
    import xml.etree.ElementTree as ET

    model = ET.parse(PKG / "models" / "person_proxy.sdf").getroot().find("model")
    lap = next(v for v in model.iter("visual") if v.get("name") == "lap")
    x, _, z = (float(v) for v in lap.findtext("pose").split()[:3])
    size = [float(v) for v in lap.find("geometry/box/size").text.split()]

    assert z - size[2] / 2 < 0.62 < z + size[2] / 2  # nav_scan's plane, world z
    assert (x - size[0] / 2, x + size[0] / 2) == pytest.approx((0.17, 0.45))
    assert lap.find("collision") is None and model.find(".//collision") is None


def test_nothing_at_the_measured_person_blocks_agreement_but_never_stops():
    # Stage 0.5: as a stop it froze the base where an armrest hides the lap (the offer
    # start of the facing-0 standoff, 1.35 m out), and a frozen base never saw more.
    check = scan.ScanCheck(SCAN_CFG)
    for t in (1.0, 1.07, 1.13):
        check.update(_view(person=2), t)

    assert check.reason(1.13) == ""
    assert not check.agrees(1.13)
    assert check.state(1.13) == scan.MISMATCH + scan.REASON_MISSING
