"""Polygon geometry kernel: robust predicates, relative EPS, cleanup (owner A)."""

from .eps import EPS_REL, eps_for
from .types import SCHEMA_VERSION, Instance, Polygon, canonical_json

__all__ = ["EPS_REL", "eps_for", "SCHEMA_VERSION", "Instance", "Polygon", "canonical_json"]
