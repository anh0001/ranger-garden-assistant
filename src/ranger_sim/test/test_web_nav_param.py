"""
The Nav2 parameter setter of the web bridge: tools/web_nav_param.py.

No simulator, no ROS graph: only the argument parsing and the reading of the
answer. Not registered in CMakeLists.txt, which is in the frozen code manifest
of R026: run it with
`python3 -m pytest src/ranger_sim/test/test_web_nav_param.py`.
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


nav_param = _load("web_nav_param", PKG / "tools" / "web_nav_param.py")

ARGS = ["--node", "/controller_server",
        "--name", "FollowPath.GoalAngleCritic.threshold_to_consider"]


def test_the_arguments_name_one_node_one_parameter_and_one_number():
    args = nav_param.parse_args([*ARGS, "--value", "0.0"])

    assert (args.node, args.name, args.value) == (
        "/controller_server", "FollowPath.GoalAngleCritic.threshold_to_consider", 0.0)


def test_the_service_is_the_set_parameters_service_of_that_node():
    args = nav_param.parse_args([*ARGS, "--value", "0.5"])

    assert nav_param.service_name(args.node) == "/controller_server/set_parameters"


@pytest.mark.parametrize("value", ["", "abc", "nan", "inf", "-0.1", "1e9"])
def test_a_value_that_is_not_a_small_non_negative_number_is_refused(value):
    with pytest.raises(ValueError, match="value"):
        nav_param.parse_args([*ARGS, f"--value={value}"])


@pytest.mark.parametrize("node", ["controller_server", "/a b", "/a;b", "/"])
def test_a_node_name_that_is_not_absolute_and_plain_is_refused(node):
    with pytest.raises(ValueError, match="node"):
        nav_param.parse_args(["--node", node, "--name", "x.y", "--value", "0"])


@pytest.mark.parametrize("name", ["", "a b", "a;b", ".a", "a/b"])
def test_a_parameter_name_that_is_not_plain_is_refused(name):
    with pytest.raises(ValueError, match="name"):
        nav_param.parse_args(["--node", "/controller_server", f"--name={name}", "--value", "0"])


def test_an_accepted_answer_is_success_and_a_refused_one_carries_the_reason():
    assert nav_param.outcome([(True, "")]) == (True, "")
    assert nav_param.outcome([(False, "parameter is read-only")]) == (
        False, "parameter is read-only")
    assert nav_param.outcome([]) == (False, "the node answered with no result")
