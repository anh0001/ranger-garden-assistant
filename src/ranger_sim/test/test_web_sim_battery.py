"""
The simulated battery of the web bridge: tools/web_sim_battery.py.

No simulator, no ROS graph: only the argument parsing and the message fields.
Not registered in CMakeLists.txt, which is in the frozen code manifest of
R026: run it with
`python3 -m pytest src/ranger_sim/test/test_web_sim_battery.py`.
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


battery = _load("web_sim_battery", PKG / "tools" / "web_sim_battery.py")


def test_the_arguments_default_to_the_topic_the_dashboard_reads():
    args = battery.parse_args(["--percent", "100"])

    assert (args.percent, args.topic, args.period) == (100.0, "/battery", 1.0)


@pytest.mark.parametrize("percent", ["0", "-5", "100.5", "nan"])
def test_a_percentage_outside_0_to_100_is_refused(percent):
    with pytest.raises(ValueError, match="percent"):
        battery.parse_args(["--percent", percent])


def test_a_period_that_is_not_positive_is_refused():
    with pytest.raises(ValueError, match="period"):
        battery.parse_args(["--percent", "80", "--period", "0"])


def test_the_percentage_is_sent_as_the_fraction_the_dashboard_multiplies_by_100():
    fields = battery.battery_fields(80.0)

    assert fields["percentage"] == pytest.approx(0.8)


def test_the_message_says_it_is_simulated_and_not_charging():
    fields = battery.battery_fields(100.0)

    assert fields["location"] == "simulated"
    assert fields["present"] is True
    assert fields["power_supply_status"] == battery.DISCHARGING == 2
