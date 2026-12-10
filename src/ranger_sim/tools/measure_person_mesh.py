#!/usr/bin/env python3
"""
Measure a seated person's OBJ mesh against the handover stand-in.

  python3 src/ranger_sim/tools/measure_person_mesh.py \
      src/ranger_sim/models/third_party/FemaleVisitorSit/meshes/FemaleVisitorSit.obj

The stand-in (models/person_proxy.sdf) has its model frame on the floor under
the torso axis, faces +x, sits at 0.435 m and has its back 0.17 m behind the
axis. This tool reads a mesh, turns it to face +x (--facing-yaw: the yaw that
does so, pi/2 for a mesh that faces -y), and prints as JSON

  - its triangle count and bounds,
  - where its seat, the back of its hips and its lap are,
  - the visual pose that puts the seat and the back where the stand-in has
    them (the pose of a wrapper model's visual), and
  - its outline in the 2D scan's plane, placed so, against the capsule the
    scan check explains points with (scripts/handover_scan.py: a point farther
    than scan_person_tolerance outside the capsule counts as a stranger).

The scan numbers are geometry only: they say what a lidar could hit in that
plane, not what a run's scan check does. No simulator is involved.
"""

import argparse
import json
import math
from pathlib import Path
import sys
from typing import Iterator, NamedTuple, Optional, Sequence

import yaml

PKG = Path(__file__).resolve().parents[1]
HANDOVER_CONFIG = PKG / "config" / "handover.yaml"
# models/person_proxy.sdf: seat height, and the torso cylinder's radius (its back).
SEAT_HEIGHT_M = 0.435
TORSO_RADIUS_M = 0.17
SCAN_PLANE_M = 0.62  # height of the base lidar's plane (person_proxy.sdf, the lap box)
SAMPLE_SPACING_M = 0.01
LOWER_BODY_FRACTION = 0.7  # of the figure's height: hips and legs, below the shoulders
SPINE_HALF_WIDTH_M = 0.06  # band about the lateral middle that holds the spine
HIP_HALF_WIDTH_M = 0.15    # band that holds the hips but not a hand hanging beside them
HIP_DEPTH_M = 0.15         # from the back of the hips forward: the part that sits
HIP_SLICE_ABOVE_SEAT_M = 0.08
LAP_HEIGHT_M = 0.20        # above the seat: thighs, and what rests on them
SCAN_KEYS = ("person_leg_length", "person_torso_radius", "scan_person_tolerance")

Point2 = tuple[float, float]
Point3 = tuple[float, float, float]


class Mesh(NamedTuple):
    vertices: tuple[Point3, ...]
    faces: tuple[tuple[int, ...], ...]  # vertex indices, from 0


class SeatedFigure(NamedTuple):
    """A seated mesh facing +x: the heights and edges the stand-in's contract names."""

    seat_z: float       # underside of the hips
    hip_rear_x: float   # back of the hips, a little above the seat
    hip_mid_y: float    # lateral middle of the hips
    lap_front_x: float  # front of the knees, or of what lies on the lap
    top_z: float
    lowest_z: float


def _vertex_index(token: str, count: int, read_so_far: int) -> int:
    """Index from 0 of a face's vertex; a negative number counts back from the face's line."""
    number = int(token.split("/")[0])
    index = number - 1 if number > 0 else read_so_far + number
    if number == 0 or not 0 <= index < count:
        raise ValueError(f"face names vertex {number}, the mesh has {count}")
    return index


def load_obj(path: Path) -> Mesh:
    """Read the vertices and faces of a Wavefront OBJ file; everything else is skipped."""
    vertices: list[Point3] = []
    face_tokens: list[tuple[list[str], int]] = []
    try:
        for line in Path(path).read_text().splitlines():
            fields = line.split()
            if not fields:
                continue
            if fields[0] == "v":
                vertices.append((float(fields[1]), float(fields[2]), float(fields[3])))
            elif fields[0] == "f":
                face_tokens.append((fields[1:], len(vertices)))
        faces = tuple(tuple(_vertex_index(token, len(vertices), read_so_far)
                            for token in tokens)
                      for tokens, read_so_far in face_tokens)
    except (IndexError, ValueError) as exc:
        raise ValueError(f"{path}: {exc}") from exc
    return Mesh(tuple(vertices), faces)


def _triangles(mesh: Mesh) -> Iterator[tuple[Point3, Point3, Point3]]:
    for face in mesh.faces:
        first = mesh.vertices[face[0]]
        for second, third in zip(face[1:], face[2:]):
            yield first, mesh.vertices[second], mesh.vertices[third]


def triangle_count(mesh: Mesh) -> int:
    """Triangles after splitting every polygon into a fan."""
    return sum(len(face) - 2 for face in mesh.faces)


def bounds(mesh: Mesh) -> tuple[Point3, Point3]:
    """Lowest and highest corner of the mesh's box."""
    low = tuple(min(vertex[axis] for vertex in mesh.vertices) for axis in range(3))
    high = tuple(max(vertex[axis] for vertex in mesh.vertices) for axis in range(3))
    return low, high


def place(mesh: Mesh, xyz: Sequence[float], yaw: float, scale: float = 1.0) -> Mesh:
    """Return the mesh turned by `yaw` about z, scaled, then moved by `xyz`."""
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    moved = tuple(
        (xyz[0] + scale * (cos_yaw * x - sin_yaw * y),
         xyz[1] + scale * (sin_yaw * x + cos_yaw * y),
         xyz[2] + scale * z)
        for x, y, z in mesh.vertices)
    return Mesh(moved, mesh.faces)


def _crossing(low: Point3, high: Point3, z: float) -> Point2:
    share = (z - low[2]) / (high[2] - low[2])
    return low[0] + share * (high[0] - low[0]), low[1] + share * (high[1] - low[1])


def slice_segments(mesh: Mesh, z: float) -> list[tuple[Point2, Point2]]:
    """Where the mesh's triangles cross the horizontal plane at `z`."""
    segments = []
    for triangle in _triangles(mesh):
        ends = [_crossing(a, b, z) for a, b in zip(triangle, triangle[1:] + triangle[:1])
                if (a[2] < z) != (b[2] < z)]
        if len(ends) == 2:
            segments.append((ends[0], ends[1]))
    return segments


def slice_points(mesh: Mesh, z: float, spacing: float = SAMPLE_SPACING_M) -> list[Point2]:
    """Points at most `spacing` apart along the mesh's outline at height `z`."""
    points = []
    for start, end in slice_segments(mesh, z):
        steps = max(1, math.ceil(math.dist(start, end) / spacing))
        points += [(start[0] + (end[0] - start[0]) * step / steps,
                    start[1] + (end[1] - start[1]) * step / steps)
                   for step in range(steps + 1)]
    return points


def surface_points(mesh: Mesh, spacing: float = SAMPLE_SPACING_M) -> list[Point3]:
    """Points at most about `spacing` apart over every triangle, corners included."""
    points = []
    for a, b, c in _triangles(mesh):
        steps = max(1, math.ceil(max(math.dist(a, b), math.dist(a, c), math.dist(b, c))
                                 / spacing))
        for i in range(steps + 1):
            for j in range(steps + 1 - i):
                u, v = i / steps, j / steps
                points.append(tuple(a[axis] + u * (b[axis] - a[axis]) + v * (c[axis] - a[axis])
                                    for axis in range(3)))
    return points


def seated_figure(mesh: Mesh, spacing: float = SAMPLE_SPACING_M) -> SeatedFigure:
    """Find the seat, the back of the hips and the lap of a seated mesh that faces +x."""
    points = surface_points(mesh, spacing)
    low, high = bounds(mesh)
    middle_y = (low[1] + high[1]) / 2.0
    lower_body_top = low[2] + LOWER_BODY_FRACTION * (high[2] - low[2])
    back_x = min(x for x, y, z in points
                 if z < lower_body_top and abs(y - middle_y) <= SPINE_HALF_WIDTH_M)
    seat_z = min(z for x, y, z in points
                 if x <= back_x + HIP_DEPTH_M and abs(y - middle_y) <= HIP_HALF_WIDTH_M)
    hips = [(x, y) for x, y in slice_points(mesh, seat_z + HIP_SLICE_ABOVE_SEAT_M, spacing)
            if x <= back_x + HIP_DEPTH_M and abs(y - middle_y) <= HIP_HALF_WIDTH_M]
    hip_ys = [y for _, y in hips]
    return SeatedFigure(
        seat_z=seat_z,
        hip_rear_x=min(x for x, _ in hips),
        hip_mid_y=(min(hip_ys) + max(hip_ys)) / 2.0,
        lap_front_x=max(x for x, _, z in points if seat_z <= z <= seat_z + LAP_HEIGHT_M),
        top_z=high[2], lowest_z=low[2])


def contract_offset(seated: SeatedFigure) -> Point3:
    """The move that puts the seat and the back of the hips where the stand-in has them."""
    return (-TORSO_RADIUS_M - seated.hip_rear_x, -seated.hip_mid_y,
            SEAT_HEIGHT_M - seated.seat_z)


def capsule_excess(points: Sequence[Point2], leg_length: float, radius: float) -> float:
    """How far the farthest point lies outside the capsule (axis to knees along +x)."""
    def outside(point: Point2) -> float:
        along = min(max(point[0], 0.0), leg_length)
        return math.hypot(point[0] - along, point[1]) - radius
    return max(outside(point) for point in points)


def scan_slice(mesh: Mesh, height: float, leg_length: float, radius: float, tolerance: float,
               spacing: float = SAMPLE_SPACING_M) -> dict:
    """Describe the outline at `height` against the capsule the scan check explains."""
    points = slice_points(mesh, height, spacing)
    if not points:
        return {"points": 0, "unexplained": 0, "max_excess": None, "bounds": None}
    excess = [capsule_excess([point], leg_length, radius) for point in points]
    return {
        "points": len(points),
        "unexplained": sum(value > tolerance for value in excess),
        "max_excess": round(max(excess), 4),
        "bounds": [[round(min(p[axis] for p in points), 4) for axis in range(2)],
                   [round(max(p[axis] for p in points), 4) for axis in range(2)]],
    }


def _find_value(node: object, key: str) -> Optional[object]:
    """The first value of `key` anywhere in the YAML tree."""
    if isinstance(node, dict):
        if key in node:
            return node[key]
        for child in node.values():
            found = _find_value(child, key)
            if found is not None:
                return found
    return None


def scan_parameters(path: Path = HANDOVER_CONFIG) -> dict:
    """The capsule's and the scan check's numbers from config/handover.yaml."""
    tree = yaml.safe_load(Path(path).read_text())
    values = {key: _find_value(tree, key) for key in SCAN_KEYS}
    missing = [key for key, value in values.items() if value is None]
    if missing:
        raise ValueError(f"{path}: no {', '.join(missing)}")
    return {key: float(value) for key, value in values.items()}


def report(mesh_file: Path, facing_yaw: float, scan_height: float) -> dict:
    """Everything the tool prints, for one mesh."""
    raw = load_obj(mesh_file)
    facing_x = place(raw, (0.0, 0.0, 0.0), facing_yaw)
    as_shipped = seated_figure(facing_x)
    offset = contract_offset(as_shipped)
    placed = place(facing_x, offset, 0.0)
    scan = scan_parameters()
    low, high = bounds(placed)
    return {
        "mesh": str(mesh_file),
        "triangles": triangle_count(raw),
        "as_shipped_facing_x": {key: round(value, 4)
                                for key, value in as_shipped._asdict().items()},
        "visual_pose": [round(value, 4) for value in (*offset, 0.0, 0.0, facing_yaw)],
        "placed": {key: round(value, 4)
                   for key, value in seated_figure(placed)._asdict().items()},
        "placed_bounds": [[round(v, 4) for v in low], [round(v, 4) for v in high]],
        "scan_plane": {"height": scan_height, **scan,
                       **scan_slice(placed, scan_height, scan["person_leg_length"],
                                    scan["person_torso_radius"],
                                    scan["scan_person_tolerance"])},
    }


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0].strip())
    parser.add_argument("mesh", type=Path, nargs="+", help="OBJ file(s) of a seated person")
    parser.add_argument("--facing-yaw", type=float, default=math.pi / 2,
                        help="yaw (rad) that turns the mesh to face +x (default: it faces -y)")
    parser.add_argument("--scan-height", type=float, default=SCAN_PLANE_M)
    args = parser.parse_args(argv)
    try:
        reports = [report(mesh, args.facing_yaw, args.scan_height) for mesh in args.mesh]
    except (OSError, ValueError) as exc:
        print(f"measure_person_mesh: {exc}", file=sys.stderr)
        return 1
    print(json.dumps(reports, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
