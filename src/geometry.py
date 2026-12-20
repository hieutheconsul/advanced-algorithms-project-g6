"""Shared 2D point-robot geometry and collision policy.

Rules:
- Workspace is a closed axis-aligned rectangle.
- Polygon *interiors* are forbidden; boundaries may be touched or followed.
- A segment is collision-free iff it stays in the workspace and does not
  intersect any obstacle interior. Since the workspace is convex, checking
  both endpoints lie inside is sufficient for the workspace condition.
- The robot has zero radius. No arbitrary epsilon is used to grant clearance.
"""
import json
from math import hypot, isfinite
from pathlib import Path

from shapely.geometry import LineString, Point, Polygon, box

def _point(value, label):
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise ValueError(f"{label} must contain exactly two coordinates")
    if any(isinstance(x, bool) or not isinstance(x, (int, float)) or not isfinite(x) for x in value):
        raise ValueError(f"{label} coordinates must be finite numbers")
    return value

def in_bounds(instance, p):
    xmin, ymin, xmax, ymax = instance["bounds"]
    return xmin <= p[0] <= xmax and ymin <= p[1] <= ymax

def free_point(instance, p):
    """True for workspace or obstacle boundaries, false in obstacle interior."""
    if not in_bounds(instance, p):
        return False
    return all(not Polygon(poly).contains(Point(p)) for poly in instance["obstacles"])

def free_segment(instance, a, b):
    """Allow contact with obstacle vertices/edges, but never enter its interior."""
    if not free_point(instance, a) or not free_point(instance, b):
        return False
    line = LineString([a, b])
    # DE-9IM [0] is interior(line) ∩ interior(polygon); F = empty.
    return all(line.relate(Polygon(poly))[0] == "F" for poly in instance["obstacles"])

def length(path):
    return sum(hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))

def validate_instance(instance):
    """Validate JSON map shape, geometry and free start/goal; raise ValueError."""
    if not isinstance(instance, dict):
        raise ValueError("Map must be a JSON object")
    if not isinstance(instance.get("name"), str) or not instance["name"].strip():
        raise ValueError("Missing nonempty map name")
    bounds = instance.get("bounds")
    if not isinstance(bounds, (list, tuple)) or len(bounds) != 4 or any(
        isinstance(x, bool) or not isinstance(x, (int, float)) or not isfinite(x)
        for x in bounds
    ):
        raise ValueError("bounds must be four finite numbers")
    xmin, ymin, xmax, ymax = bounds
    if not (xmin < xmax and ymin < ymax):
        raise ValueError("Invalid workspace bounds")
    obstacles = instance.get("obstacles")
    if not isinstance(obstacles, list):
        raise ValueError("obstacles must be a list of polygons")
    workspace = box(xmin, ymin, xmax, ymax)
    shapes = []
    for idx, vertices in enumerate(obstacles):
        if not isinstance(vertices, list) or len(vertices) < 3:
            raise ValueError(f"Obstacle {idx} needs at least 3 vertices")
        for v in vertices:
            _point(v, f"obstacle {idx} vertex")
        shape = Polygon(vertices)
        if not shape.is_valid or shape.area <= 0 or not workspace.covers(shape):
            raise ValueError(f"Obstacle {idx} invalid or outside workspace")
        for other in shapes:
            if shape.intersection(other).area > 0:
                raise ValueError("Obstacle interiors must not overlap")
        shapes.append(shape)
    for key in ("start", "goal"):
        _point(instance.get(key), key)
        if not free_point(instance, instance[key]):
            raise ValueError(f"{key} is not in free space")

def load_map(path):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    validate_instance(data)
    return data
