"""Shared point-robot geometry. Obstacle interiors are forbidden."""
import json
from pathlib import Path
from math import hypot
from shapely.geometry import Point, Polygon, LineString

def load_map(path):
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    validate_instance(data)
    return data

def validate_instance(instance):
    xmin, ymin, xmax, ymax = instance["bounds"]
    if not (xmin < xmax and ymin < ymax):
        raise ValueError("Invalid workspace bounds")
    for poly in instance["obstacles"]:
        shape = Polygon(poly)
        if not shape.is_valid or shape.area <= 0:
            raise ValueError("Invalid obstacle polygon")
    for key in ("start", "goal"):
        if not in_bounds(instance, instance[key]) or not free_point(instance, instance[key]):
            raise ValueError(f"{key} not in free space")

def in_bounds(instance, p):
    xmin, ymin, xmax, ymax = instance["bounds"]
    return xmin <= p[0] <= xmax and ymin <= p[1] <= ymax

def free_point(instance, p):
    return in_bounds(instance, p) and not any(
        Polygon(poly).contains(Point(p)) for poly in instance["obstacles"]
    )

def free_segment(instance, a, b):
    if not free_point(instance, a) or not free_point(instance, b):
        return False
    line = LineString([a, b])
    return all(line.relate(Polygon(poly))[0] == "F" for poly in instance["obstacles"])

def length(path):
    return sum(hypot(b[0]-a[0], b[1]-a[1]) for a, b in zip(path, path[1:]))
