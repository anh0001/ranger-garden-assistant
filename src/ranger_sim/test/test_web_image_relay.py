"""
The image relay of the web bridge: tools/web_image_relay.py.

No simulator, no ROS graph: only the argument parsing and the format rule.
Not registered in CMakeLists.txt, which is in the frozen code manifest of
R026: run it with
`python3 -m pytest src/ranger_sim/test/test_web_image_relay.py`.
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


relay = _load("web_image_relay", PKG / "tools" / "web_image_relay.py")


def test_the_arguments_name_the_source_and_the_target():
    args = relay.parse_args(["--source", "/web_bridge/front/compressed",
                             "--target", "/compressed_camera"])

    assert (args.source, args.target) == ("/web_bridge/front/compressed", "/compressed_camera")


def test_a_relay_onto_its_own_source_is_refused():
    with pytest.raises(ValueError, match="/compressed_camera"):
        relay.parse_args(["--source", "/compressed_camera", "--target", "/compressed_camera"])


def test_the_format_image_transport_writes_becomes_the_one_word_the_dashboard_draws():
    # Seen on the running bridge: `image_transport republish raw compressed` writes this
    # string, and the dashboard draws a frame only when the format is exactly "jpeg".
    assert relay.dashboard_format("rgb8; jpeg compressed bgr8") == "jpeg"


@pytest.mark.parametrize("written", ["jpeg", "JPEG", "jpg", "bgr8; jpeg compressed bgr8"])
def test_every_jpeg_spelling_becomes_jpeg(written):
    assert relay.dashboard_format(written) == "jpeg"


@pytest.mark.parametrize("written", ["rgb8; png compressed bgr8", "16UC1; compressedDepth", ""])
def test_a_format_the_dashboard_cannot_draw_is_refused(written):
    with pytest.raises(ValueError, match="JPEG"):
        relay.dashboard_format(written)
