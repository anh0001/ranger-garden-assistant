"""Tests for tools/measure_person_mesh.py: a seated person's mesh against the stand-in."""

import importlib.util
import math
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


measure = _load("measure_person_mesh", PKG / "tools" / "measure_person_mesh.py")

BOX_FACES = ((1, 2, 4, 3), (5, 7, 8, 6), (1, 5, 6, 2), (3, 4, 8, 7), (1, 3, 7, 5), (2, 6, 8, 4))
# A seated block figure facing +x: hips and torso, then thighs out to the knees.
TORSO = ((-0.10, -0.15, 0.40), (0.10, 0.15, 1.00))
THIGHS = ((0.10, -0.15, 0.40), (0.50, 0.15, 0.55))


def _box_lines(low, high, first_index):
    corners = [(x, y, z) for x in (low[0], high[0]) for y in (low[1], high[1])
               for z in (low[2], high[2])]
    lines = [f"v {x} {y} {z}" for x, y, z in corners]
    lines += ["f " + " ".join(f"{first_index + i - 1}/1/1" for i in face) for face in BOX_FACES]
    return lines


def _write_obj(tmp_path, boxes=(TORSO, THIGHS)):
    lines = ["# test", "mtllib x.mtl", "vt 0 0", "vn 0 0 1", "usemtl a"]
    for number, (low, high) in enumerate(boxes):
        lines += _box_lines(low, high, 1 + 8 * number)
    path = tmp_path / "figure.obj"
    path.write_text("\n".join(lines) + "\n")
    return path


@pytest.fixture
def figure(tmp_path):
    return measure.load_obj(_write_obj(tmp_path))


def test_load_obj_reads_vertices_and_faces_and_skips_the_rest(figure):
    assert len(figure.vertices) == 16
    assert len(figure.faces) == 12
    assert figure.faces[0] == (0, 1, 3, 2)


def test_load_obj_resolves_indices_counted_from_the_end(tmp_path):
    path = tmp_path / "tri.obj"
    path.write_text("v 0 0 0\nv 1 0 0\nv 0 1 0\nf -3 -2 -1\n")

    assert measure.load_obj(path).faces == ((0, 1, 2),)


def test_load_obj_counts_back_from_the_vertices_read_so_far(tmp_path):
    path = tmp_path / "two.obj"
    path.write_text("v 0 0 0\nv 1 0 0\nv 0 1 0\nf -3 -2 -1\n"
                    "v 5 0 0\nv 6 0 0\nv 5 1 0\nf -3 -2 -1\n")

    assert measure.load_obj(path).faces == ((0, 1, 2), (3, 4, 5))


def test_load_obj_rejects_a_vertex_line_that_is_cut_short(tmp_path):
    path = tmp_path / "short.obj"
    path.write_text("v 0 0\nf 1 1 1\n")

    with pytest.raises(ValueError, match="short.obj"):
        measure.load_obj(path)


def test_load_obj_rejects_a_face_that_names_a_missing_vertex(tmp_path):
    path = tmp_path / "bad.obj"
    path.write_text("v 0 0 0\nv 1 0 0\nf 1 2 9\n")

    with pytest.raises(ValueError, match="vertex"):
        measure.load_obj(path)


def test_triangle_count_splits_each_quad_in_two(figure):
    assert measure.triangle_count(figure) == 24


def test_bounds_span_the_whole_figure(figure):
    assert measure.bounds(figure) == ((-0.10, -0.15, 0.40), (0.50, 0.15, 1.00))


def test_place_turns_then_scales_then_moves(tmp_path):
    path = tmp_path / "point.obj"
    path.write_text("v 0 -1 2\nv 0 -1 2\nv 0 -1 2\nf 1 2 3\n")

    placed = measure.place(measure.load_obj(path), (10.0, 20.0, 30.0), math.pi / 2, scale=2.0)

    assert placed.vertices[0] == pytest.approx((12.0, 20.0, 34.0))


def test_slice_points_trace_the_outline_at_that_height(figure):
    points = measure.slice_points(figure, 0.50, spacing=0.01)

    assert min(p[0] for p in points) == pytest.approx(-0.10)
    assert max(p[0] for p in points) == pytest.approx(0.50)
    assert min(p[1] for p in points) == pytest.approx(-0.15)
    assert max(p[1] for p in points) == pytest.approx(0.15)


def test_slice_points_above_the_thighs_show_only_the_torso(figure):
    points = measure.slice_points(figure, 0.80, spacing=0.01)

    assert max(p[0] for p in points) == pytest.approx(0.10)


def test_slice_points_are_empty_where_the_plane_misses_the_mesh(figure):
    assert measure.slice_points(figure, 1.50, spacing=0.01) == []


def test_seated_figure_reports_the_seat_the_back_and_the_knees(figure):
    seated = measure.seated_figure(figure)

    assert seated.seat_z == pytest.approx(0.40)
    assert seated.hip_rear_x == pytest.approx(-0.10)
    assert seated.hip_mid_y == pytest.approx(0.0, abs=1e-9)
    assert seated.lap_front_x == pytest.approx(0.50)
    assert seated.top_z == pytest.approx(1.00)
    assert seated.lowest_z == pytest.approx(0.40)


def test_contract_offset_puts_the_seat_and_the_back_where_the_stand_in_has_them(figure):
    offset = measure.contract_offset(measure.seated_figure(figure))

    placed = measure.seated_figure(measure.place(figure, offset, 0.0))
    assert placed.seat_z == pytest.approx(measure.SEAT_HEIGHT_M)
    assert placed.hip_rear_x == pytest.approx(-measure.TORSO_RADIUS_M)
    assert placed.hip_mid_y == pytest.approx(0.0, abs=1e-9)


def test_capsule_excess_is_negative_inside_and_positive_beyond_the_capsule():
    inside, beyond_knees, beside = (0.20, 0.0), (0.80, 0.0), (0.20, 0.50)

    assert measure.capsule_excess([inside], leg_length=0.45, radius=0.22) == pytest.approx(-0.22)
    assert measure.capsule_excess([inside, beyond_knees], 0.45, 0.22) == pytest.approx(0.13)
    assert measure.capsule_excess([beside], 0.45, 0.22) == pytest.approx(0.28)


def test_scan_slice_counts_the_points_the_scan_check_would_not_explain(figure):
    report = measure.scan_slice(figure, height=0.50, leg_length=0.20, radius=0.22,
                                tolerance=0.08, spacing=0.01)

    # The capsule ends 0.20 + 0.22 + 0.08 = 0.50 m ahead of the axis: the knees' corners
    # at (0.50, +-0.15) lie beyond it, the torso behind it lies inside.
    assert report["points"] > 0
    assert 0 < report["unexplained"] < report["points"]
    assert report["max_excess"] == pytest.approx(math.hypot(0.30, 0.15) - 0.22, abs=0.005)


def test_scan_slice_of_an_empty_plane_reports_no_points(figure):
    report = measure.scan_slice(figure, height=1.50, leg_length=0.45, radius=0.22,
                                tolerance=0.08, spacing=0.01)

    assert report == {"points": 0, "unexplained": 0, "max_excess": None, "bounds": None}


def test_scan_parameters_come_from_the_handover_config():
    values = measure.scan_parameters()

    assert set(values) == set(measure.SCAN_KEYS)
    assert all(isinstance(value, float) and value > 0 for value in values.values())


def test_scan_parameters_name_the_key_the_file_does_not_have(tmp_path):
    config = tmp_path / "handover.yaml"
    config.write_text("node:\n  ros__parameters:\n    person_leg_length: 0.45\n")

    with pytest.raises(ValueError, match="person_torso_radius"):
        measure.scan_parameters(config)


def test_report_places_the_figure_on_the_stand_ins_seat(tmp_path):
    result = measure.report(_write_obj(tmp_path), facing_yaw=0.0, scan_height=0.62)

    assert result["triangles"] == 24
    assert result["placed"]["seat_z"] == pytest.approx(measure.SEAT_HEIGHT_M, abs=1e-3)
    assert result["placed"]["hip_rear_x"] == pytest.approx(-measure.TORSO_RADIUS_M, abs=1e-3)
    assert result["visual_pose"][3:] == [0.0, 0.0, 0.0]
    assert result["scan_plane"]["height"] == 0.62


def test_main_prints_one_report_per_mesh(tmp_path, capsys):
    mesh = _write_obj(tmp_path)

    code = measure.main([str(mesh), "--facing-yaw", "0"])

    assert code == 0
    assert '"triangles": 24' in capsys.readouterr().out


def test_main_reports_a_mesh_it_cannot_read(tmp_path, capsys):
    code = measure.main([str(tmp_path / "missing.obj")])

    assert code == 1
    assert "measure_person_mesh:" in capsys.readouterr().err
