"""The seated-visitor wrapper models keep the stand-in's contract (models/person_proxy.sdf)."""

import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

PKG = Path(__file__).resolve().parents[1]
MODELS = PKG / "models"
CREDITS = MODELS / "THIRD_PARTY_PERSON_ASSETS.md"
WRAPPERS = {"person_visitor_female": "FemaleVisitorSit", "person_visitor_male": "MaleVisitorSit"}
MOVED_MODEL_NAME = "person_proxy"  # the model scripts/person_proxy.py turns by set_pose
CONTRACT_TOLERANCE_M = 0.005
KNEES_AHEAD_M = 0.30


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


measure = _load("measure_person_mesh", PKG / "tools" / "measure_person_mesh.py")


def _model(wrapper):
    return ET.parse(MODELS / wrapper / "model.sdf").getroot().find("model")


def _visual_pose(wrapper):
    return [float(value) for value in _model(wrapper).find("link/visual/pose").text.split()]


@pytest.mark.parametrize("wrapper", sorted(WRAPPERS))
def test_wrapper_carries_the_name_the_person_script_moves(wrapper):
    assert _model(wrapper).get("name") == MOVED_MODEL_NAME


@pytest.mark.parametrize("wrapper", sorted(WRAPPERS))
def test_wrapper_is_static_and_visual_only(wrapper):
    model = _model(wrapper)

    assert model.findtext("static") == "true"
    assert len(model.findall("link")) == 1
    for tag in ("collision", "sensor", "plugin", "include"):
        assert model.find(f".//{tag}") is None, tag


@pytest.mark.parametrize("wrapper, fuel_name", sorted(WRAPPERS.items()))
def test_wrapper_shows_the_fetched_mesh_directly(wrapper, fuel_name):
    visuals = _model(wrapper).findall("link/visual")

    assert len(visuals) == 1
    assert visuals[0].findtext("geometry/mesh/uri") == (
        f"model://{fuel_name}/meshes/{fuel_name}.obj")


@pytest.mark.parametrize("wrapper", sorted(WRAPPERS))
def test_wrapper_only_turns_the_mesh_about_the_vertical(wrapper):
    roll, pitch = _visual_pose(wrapper)[3:5]

    assert (roll, pitch) == (0.0, 0.0)


@pytest.mark.parametrize("wrapper, fuel_name", sorted(WRAPPERS.items()))
def test_wrapper_pose_seats_the_mesh_where_the_stand_in_sits(wrapper, fuel_name):
    mesh_file = MODELS / "third_party" / fuel_name / "meshes" / f"{fuel_name}.obj"
    if not mesh_file.is_file():
        pytest.skip(f"{fuel_name} not fetched (tools/fetch_person_assets.py)")
    pose = _visual_pose(wrapper)

    seated = measure.seated_figure(measure.place(measure.load_obj(mesh_file), pose[:3], pose[5]))

    assert seated.seat_z == pytest.approx(measure.SEAT_HEIGHT_M, abs=CONTRACT_TOLERANCE_M)
    assert seated.hip_rear_x == pytest.approx(-measure.TORSO_RADIUS_M, abs=CONTRACT_TOLERANCE_M)
    assert seated.hip_mid_y == pytest.approx(0.0, abs=CONTRACT_TOLERANCE_M)
    assert seated.lap_front_x > KNEES_AHEAD_M


@pytest.mark.parametrize("wrapper", sorted(WRAPPERS))
def test_wrapper_has_a_model_config(wrapper):
    config = ET.parse(MODELS / wrapper / "model.config").getroot()

    assert config.findtext("sdf") == "model.sdf"


@pytest.mark.parametrize("fuel_name", sorted(WRAPPERS.values()))
def test_credit_file_names_the_model_its_owner_and_its_licence(fuel_name):
    text = CREDITS.read_text()

    assert fuel_name in text
    assert "OpenRobotics" in text
    assert "https://creativecommons.org/licenses/by/4.0/" in text
