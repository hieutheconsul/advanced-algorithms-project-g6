"""Core geometric types: :class:`Polygon` and :class:`Instance` (W2-A1).

Status: DRAFT, to be frozen at the W2 Monday sync together with
``docs/schema.md`` (the JSON schema) and :mod:`gcsplan.geometry.eps`.

Conventions (Plan §4.1):

* An obstacle is a simple polygon without holes, stored with ``k >= 3``
  vertices in **counter-clockwise** order (positive shoelace area). The
  closing vertex is *not* repeated.
* Obstacles are open sets: touching their boundary is allowed, crossing
  their interior is not.
* Both types are immutable: numpy arrays are made read-only, and the
  ``params``/``meta`` dicts are normalised to JSON-native values on creation
  (do not mutate them afterwards).
"""

from __future__ import annotations

import copy
import hashlib
import json
import math
from dataclasses import dataclass, field
from typing import Any, Iterable, Sequence

import numpy as np
import shapely
from shapely.geometry import LinearRing
from shapely.geometry import Polygon as ShapelyPolygon
from shapely.geometry import box as shapely_box

from .eps import EPS_REL

#: Version of the Instance JSON schema (``docs/schema.md``).
SCHEMA_VERSION: int = 1

_INSTANCE_KEYS = frozenset(
    {"schema", "name", "family", "seed", "params", "bounds", "start", "goal", "obstacles", "meta"}
)


# --------------------------------------------------------------------------- #
# helpers
# --------------------------------------------------------------------------- #
def _readonly(a: np.ndarray) -> np.ndarray:
    a.setflags(write=False)
    return a


def _f(x: float) -> float:
    """Plain Python float, with ``-0.0`` normalised to ``0.0``."""
    return float(x) + 0.0


def _point(p: Any, name: str) -> np.ndarray:
    a = np.array(p, dtype=np.float64).reshape(-1)
    if a.shape != (2,):
        raise ValueError(f"{name} must be a 2-vector, got shape {np.shape(p)}")
    if not np.all(np.isfinite(a)):
        raise ValueError(f"{name} must be finite, got {a.tolist()}")
    return _readonly(a + 0.0)


def _json_native(obj: Any, name: str) -> Any:
    """Deep-copy ``obj`` through JSON so it only holds JSON-native values.

    Guarantees that ``to_dict -> json -> from_dict`` is an exact round trip
    (tuples become lists, numpy scalars become Python numbers, NaN rejected).
    """
    try:
        return json.loads(json.dumps(obj, allow_nan=False, default=_json_default))
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be JSON-serialisable with finite numbers: {exc}") from exc


def _json_default(o: Any) -> Any:
    if isinstance(o, np.generic):
        return o.item()
    if isinstance(o, np.ndarray):
        return o.tolist()
    raise TypeError(f"object of type {type(o).__name__} is not JSON serialisable")


def canonical_json(obj: Any) -> str:
    """Canonical JSON text: sorted keys, no whitespace, finite floats only.

    Python's ``json`` writes floats with ``repr`` (shortest round-trip form),
    so parsing the text gives back bit-identical float64 values.
    """
    return json.dumps(obj, sort_keys=True, separators=(",", ":"), allow_nan=False, default=_json_default)


def _shoelace(v: np.ndarray) -> float:
    x, y = v[:, 0], v[:, 1]
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(np.roll(x, -1), y))


# --------------------------------------------------------------------------- #
# Polygon
# --------------------------------------------------------------------------- #
@dataclass(frozen=True, eq=False)
class Polygon:
    """Simple polygon without holes, vertices stored CCW as a ``(k, 2)`` array.

    The constructor accepts any ``(k, 2)`` array-like. It

    1. drops a repeated closing vertex (``v[-1] == v[0]``),
    2. rejects ``k < 3``, non-finite values, (near-)zero area and
       self-intersecting rings,
    3. reverses clockwise input to counter-clockwise **keeping vertex 0
       first**: ``[v0, v1, ..., v_{k-1}] -> [v0, v_{k-1}, ..., v1]``.

    Zero area means ``|A| <= EPS_REL * d^2`` with ``d`` the diagonal of the
    polygon's own bounding box (scale-invariant, see :mod:`.eps`).
    Collinear or duplicate vertices are *not* removed here (that is
    ``geometry/cleanup.py``, W2-A4).

    Equality and hashing are by exact vertex values *and order*.
    """

    vertices: np.ndarray

    def __post_init__(self) -> None:
        v = np.array(self.vertices, dtype=np.float64)
        if v.ndim != 2 or v.shape[1] != 2:
            raise ValueError(f"polygon vertices must have shape (k, 2), got {v.shape}")
        if len(v) >= 2 and np.array_equal(v[0], v[-1]):
            v = v[:-1]
        if len(v) < 3:
            raise ValueError(f"polygon needs at least 3 distinct vertices, got {len(v)}")
        if not np.all(np.isfinite(v)):
            raise ValueError("polygon vertices must be finite")
        v = v + 0.0  # normalise -0.0
        area = _shoelace(v)
        diag = float(np.hypot(*(v.max(axis=0) - v.min(axis=0))))
        if abs(area) <= EPS_REL * diag * diag:
            raise ValueError(f"degenerate polygon: signed area {area!r} is (near) zero")
        if not LinearRing(v).is_simple:
            raise ValueError("polygon boundary is not simple (self-intersection or repeated vertex)")
        if area < 0.0:
            v = np.concatenate([v[:1], v[:0:-1]], axis=0)
        object.__setattr__(self, "vertices", _readonly(np.ascontiguousarray(v)))

    # -- constructors / converters ---------------------------------------- #
    @classmethod
    def from_list(cls, points: Iterable[Sequence[float]]) -> "Polygon":
        """Build from ``[[x, y], ...]`` (any orientation)."""
        return cls(np.asarray(list(points), dtype=np.float64))

    def to_list(self) -> list[list[float]]:
        """``[[x, y], ...]`` CCW, plain Python floats (JSON-ready)."""
        return [[_f(x), _f(y)] for x, y in self.vertices]

    def to_shapely(self) -> ShapelyPolygon:
        return ShapelyPolygon(self.vertices)

    # -- properties -------------------------------------------------------- #
    def __len__(self) -> int:
        return len(self.vertices)

    @property
    def k(self) -> int:
        """Number of vertices."""
        return len(self.vertices)

    @property
    def signed_area(self) -> float:
        """Shoelace signed area; always > 0 after normalisation."""
        return _shoelace(self.vertices)

    @property
    def area(self) -> float:
        return abs(self.signed_area)

    @property
    def bbox(self) -> tuple[float, float, float, float]:
        """``(xmin, ymin, xmax, ymax)``."""
        lo, hi = self.vertices.min(axis=0), self.vertices.max(axis=0)
        return (_f(lo[0]), _f(lo[1]), _f(hi[0]), _f(hi[1]))

    def edges(self) -> np.ndarray:
        """``(k, 2, 2)`` array; ``edges()[i] = [v_i, v_{(i+1) mod k}]`` (CCW, interior on the left)."""
        v = self.vertices
        return np.stack([v, np.roll(v, -1, axis=0)], axis=1)

    # -- equality ---------------------------------------------------------- #
    def __eq__(self, other: object) -> bool:
        if not isinstance(other, Polygon):
            return NotImplemented
        return self.vertices.shape == other.vertices.shape and bool(np.array_equal(self.vertices, other.vertices))

    def __hash__(self) -> int:
        return hash(self.vertices.tobytes())

    def __repr__(self) -> str:
        return f"Polygon(k={self.k}, vertices={self.to_list()})"


# --------------------------------------------------------------------------- #
# Instance
# --------------------------------------------------------------------------- #
@dataclass(frozen=True, eq=False)
class Instance:
    """A planning query: workspace box, polygonal obstacles, start and goal.

    Only structural checks are done here (shapes, finiteness, ``xmin < xmax``,
    ``ymin < ymax``). Semantic validity (obstacles disjoint and inside the
    box, start/goal in free space) is checked by ``geometry/cleanup.py``
    (W2-A4) and the generators.

    ``meta`` carries non-geometric annotations, e.g. ``{"feasible": False}``
    for the enclosed-goal trap. ``params`` holds the generator parameters.
    Both are normalised to JSON-native values.
    """

    bounds: tuple[float, float, float, float]
    obstacles: tuple[Polygon, ...]
    start: np.ndarray
    goal: np.ndarray
    family: str = "custom"
    seed: int | None = None
    params: dict = field(default_factory=dict)
    name: str = ""
    meta: dict = field(default_factory=dict)

    def __post_init__(self) -> None:
        b = tuple(_f(x) for x in self.bounds)
        if len(b) != 4 or not all(math.isfinite(x) for x in b):
            raise ValueError(f"bounds must be 4 finite numbers (xmin, ymin, xmax, ymax), got {self.bounds!r}")
        if not (b[0] < b[2] and b[1] < b[3]):
            raise ValueError(f"bounds must satisfy xmin < xmax and ymin < ymax, got {b!r}")
        obs = tuple(o if isinstance(o, Polygon) else Polygon(o) for o in self.obstacles)
        if self.seed is not None and (isinstance(self.seed, bool) or int(self.seed) != self.seed):
            raise ValueError(f"seed must be an int or None, got {self.seed!r}")
        set_ = object.__setattr__
        set_(self, "bounds", b)
        set_(self, "obstacles", obs)
        set_(self, "start", _point(self.start, "start"))
        set_(self, "goal", _point(self.goal, "goal"))
        set_(self, "family", str(self.family))
        set_(self, "name", str(self.name))
        set_(self, "seed", None if self.seed is None else int(self.seed))
        set_(self, "params", _json_native(dict(self.params), "params"))
        set_(self, "meta", _json_native(dict(self.meta), "meta"))

    # -- geometry ---------------------------------------------------------- #
    @property
    def n_obstacles(self) -> int:
        return len(self.obstacles)

    @property
    def n_vertices(self) -> int:
        """Total number of obstacle vertices ``n``."""
        return sum(len(o) for o in self.obstacles)

    def all_vertices(self) -> tuple[np.ndarray, np.ndarray]:
        """Stack all obstacle vertices.

        Returns ``(points, index)``: ``points`` is ``(n, 2)`` float64 and
        ``index`` is ``(n, 2)`` int64 with rows ``(obstacle_id, vertex_id)``,
        in obstacle order then CCW vertex order.
        """
        if not self.obstacles:
            return np.empty((0, 2), dtype=np.float64), np.empty((0, 2), dtype=np.int64)
        pts = np.concatenate([o.vertices for o in self.obstacles], axis=0)
        idx = np.concatenate(
            [np.column_stack([np.full(len(o), i), np.arange(len(o))]) for i, o in enumerate(self.obstacles)],
            axis=0,
        ).astype(np.int64)
        return pts, idx

    def bounds_polygon(self) -> ShapelyPolygon:
        return shapely_box(*self.bounds)

    def free_space(self):
        """Shapely geometry of the closed free space: bounds box minus the union of obstacles."""
        box = self.bounds_polygon()
        if not self.obstacles:
            return box
        return box.difference(shapely.union_all([o.to_shapely() for o in self.obstacles]))

    def scale(self) -> float:
        """Diagonal of the bounds box; the reference length for ``EPS`` (see :mod:`.eps`)."""
        xmin, ymin, xmax, ymax = self.bounds
        return float(math.hypot(xmax - xmin, ymax - ymin))

    # -- serialisation ----------------------------------------------------- #
    def to_dict(self) -> dict:
        """JSON-ready dict following ``docs/schema.md`` (schema version 1)."""
        return {
            "schema": SCHEMA_VERSION,
            "name": self.name,
            "family": self.family,
            "seed": self.seed,
            "params": copy.deepcopy(self.params),
            "bounds": list(self.bounds),
            "start": [_f(x) for x in self.start],
            "goal": [_f(x) for x in self.goal],
            "obstacles": [o.to_list() for o in self.obstacles],
            "meta": copy.deepcopy(self.meta),
        }

    @classmethod
    def from_dict(cls, d: dict) -> "Instance":
        """Inverse of :meth:`to_dict`. Strict: unknown keys or schema versions raise."""
        version = d.get("schema", SCHEMA_VERSION)
        if version != SCHEMA_VERSION:
            raise ValueError(f"unsupported instance schema version {version!r} (expected {SCHEMA_VERSION})")
        unknown = set(d) - _INSTANCE_KEYS
        if unknown:
            raise ValueError(f"unknown instance keys: {sorted(unknown)}")
        missing = {"bounds", "obstacles", "start", "goal"} - set(d)
        if missing:
            raise ValueError(f"missing instance keys: {sorted(missing)}")
        return cls(
            bounds=tuple(d["bounds"]),
            obstacles=tuple(Polygon.from_list(o) for o in d["obstacles"]),
            start=d["start"],
            goal=d["goal"],
            family=d.get("family", "custom"),
            seed=d.get("seed"),
            params=d.get("params", {}),
            name=d.get("name", ""),
            meta=d.get("meta", {}),
        )

    def to_json(self, indent: int | None = None) -> str:
        """Canonical JSON text (sorted keys). ``indent=None`` gives the compact canonical form."""
        if indent is None:
            return canonical_json(self.to_dict())
        return json.dumps(self.to_dict(), sort_keys=True, indent=indent, allow_nan=False)

    @classmethod
    def from_json(cls, text: str) -> "Instance":
        return cls.from_dict(json.loads(text))

    def geometry_dict(self) -> dict:
        """The hashed part of the instance: bounds, obstacles, start, goal."""
        d = self.to_dict()
        return {k: d[k] for k in ("bounds", "obstacles", "start", "goal")}

    def canonical_hash(self) -> str:
        """SHA-1 hex digest of the canonical JSON of :meth:`geometry_dict`.

        Independent of name/family/seed/params/meta, so two instances with the
        same geometry share an L* cache entry. Depends on obstacle order and on
        each obstacle's starting vertex.
        """
        return hashlib.sha1(canonical_json(self.geometry_dict()).encode("utf-8")).hexdigest()

    # -- equality ---------------------------------------------------------- #
    def __eq__(self, other: object) -> bool:
        if not isinstance(other, Instance):
            return NotImplemented
        return (
            self.bounds == other.bounds
            and self.obstacles == other.obstacles
            and bool(np.array_equal(self.start, other.start))
            and bool(np.array_equal(self.goal, other.goal))
            and self.family == other.family
            and self.seed == other.seed
            and self.params == other.params
            and self.name == other.name
            and self.meta == other.meta
        )

    __hash__ = None  # type: ignore[assignment]  # params/meta are dicts

    def __repr__(self) -> str:
        return (
            f"Instance(name={self.name!r}, family={self.family!r}, seed={self.seed!r}, "
            f"bounds={self.bounds}, m={self.n_obstacles}, n={self.n_vertices})"
        )
