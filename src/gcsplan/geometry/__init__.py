"""Polygon geometry kernel: robust predicates, relative EPS, cleanup (owner A)."""

from .cleanup import (
    check_instance,
    clean_instance,
    clean_polygon,
    clean_vertices,
    point_is_free,
    polygons_overlap,
    polygons_touch,
    validate_instance,
)
from .eps import EPS_REL, eps_for
from .predicates import (
    BOUNDARY,
    INSIDE,
    OUTSIDE,
    Location,
    SegmentRelation,
    cross,
    on_segment,
    orient,
    point_in_polygon,
    point_segment_distance,
    segment_intersection,
    segments_intersect,
)
from .types import SCHEMA_VERSION, Instance, Polygon, canonical_json
from .visibility import segment_crosses_interior, segment_in_bounds, segment_is_free

__all__ = [
    "EPS_REL",
    "eps_for",
    "SCHEMA_VERSION",
    "Instance",
    "Polygon",
    "canonical_json",
    "INSIDE",
    "BOUNDARY",
    "OUTSIDE",
    "Location",
    "SegmentRelation",
    "cross",
    "orient",
    "on_segment",
    "point_segment_distance",
    "point_in_polygon",
    "segment_intersection",
    "segments_intersect",
    "segment_crosses_interior",
    "segment_in_bounds",
    "segment_is_free",
    "clean_vertices",
    "clean_polygon",
    "clean_instance",
    "point_is_free",
    "polygons_overlap",
    "polygons_touch",
    "validate_instance",
    "check_instance",
]
