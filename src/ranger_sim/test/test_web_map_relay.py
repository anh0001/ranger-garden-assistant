"""
The map relay of the web bridge: tools/web_map_relay.py.

No simulator, no ROS graph: only the argument parsing and the throttle rule.
Not registered in CMakeLists.txt, which is in the frozen code manifest of
R026: run it with
`python3 -m pytest src/ranger_sim/test/test_web_map_relay.py`.
"""

import importlib.util
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


relay = _load("web_map_relay", PKG / "tools" / "web_map_relay.py")


def test_the_arguments_name_the_source_and_the_target_and_the_period_defaults_to_two_seconds():
    args = relay.parse_args(["--source", "/global_costmap/costmap", "--target", "/map"])

    assert (args.source, args.target) == ("/global_costmap/costmap", "/map")
    assert args.min_period == 2.0


def test_a_period_of_zero_is_accepted_and_forwards_every_message():
    args = relay.parse_args(["--source", "/a", "--target", "/b", "--min-period", "0"])

    assert args.min_period == 0.0
    assert relay.due(5.0, 5.0, args.min_period)


def test_a_negative_period_is_refused():
    with pytest.raises(SystemExit):
        relay.parse_args(["--source", "/a", "--target", "/b", "--min-period", "-1"])


def test_a_relay_onto_its_own_source_is_refused():
    with pytest.raises(ValueError, match="/map"):
        relay.parse_args(["--source", "/map", "--target", "/map"])


def test_the_first_message_is_due():
    assert relay.due(None, 100.0, 2.0)


def test_a_message_inside_the_period_is_not_due():
    assert not relay.due(100.0, 101.9, 2.0)


def test_a_message_at_the_period_is_due():
    assert relay.due(100.0, 102.0, 2.0)
