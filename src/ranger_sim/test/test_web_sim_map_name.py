"""
The simulated map name of the web bridge: tools/web_sim_map_name.py.

No simulator, no ROS graph: only the argument parsing and the service answer.
Not registered in CMakeLists.txt, which is in the frozen code manifest of
R026: run it with
`python3 -m pytest src/ranger_sim/test/test_web_sim_map_name.py`.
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


map_name = _load("web_sim_map_name", PKG / "tools" / "web_sim_map_name.py")


def test_the_arguments_default_to_the_service_the_dashboard_calls():
    args = map_name.parse_args(["--name", "ranger_sim"])

    assert (args.name, args.service) == ("ranger_sim", "/get_current_database")


@pytest.mark.parametrize("name", ["", "a b", "../maps/x", "x.db", "kitchen;drop", "é"])
def test_a_name_that_is_not_a_plain_word_is_refused(name):
    with pytest.raises(ValueError, match="name"):
        map_name.parse_args(["--name", name])


def test_the_answer_names_the_map_as_the_database_file_the_dashboard_expects():
    # The dashboard strips the folder and ".db" and compares the rest without case.
    assert map_name.answer("ranger_sim") == {"success": True, "message": "ranger_sim.db"}


def test_the_answer_says_it_is_simulated_nowhere_the_dashboard_would_compare():
    answer = map_name.answer("Small_House-1")

    assert answer["message"] == "Small_House-1.db"
    assert set(answer) == {"success", "message"}
