"""Optimum oracle ``L*`` (W3-A5, W4-A1; Plan §4.2-4.3, M5).

:func:`optimal_length` builds the visibility graph and runs our A* on it.
By de Berg Lemma 15.1 a shortest path is a polyline through the nodes of
the visibility graph, so the A* length is the exact optimum ``L*`` (up to
float rounding), and ``inf`` certifies that no path exists (T4).

``method="sweep"`` (default) uses the O(n^2 log n) rotational sweep; it is
the default since the W3-A3 equivalence test (sweep edge set == naive edge
set on 200 random maps, mazes and traps) passes. ``method="naive"`` keeps
the O(n^3) reference available for cross-checks and the E2 curve.

L* cache (W4-A1)
----------------
So that E1 never recomputes ``L*``, results are cached as one JSON file per
key in the cache directory:

* directory: the ``cache_dir`` argument, else the environment variable
  ``GCSPLAN_ORACLE_CACHE``, else ``<repo>/results/oracle_cache`` (git-ignored;
  ``<repo>`` is found from this file's location, falling back to the current
  directory when the package is not installed in editable mode);
* key: SHA-1 of ``{geometry: Instance.canonical_hash(), method, eps, prune,
  version: CACHE_VERSION}``. ``canonical_hash`` is the SHA-1 of the canonical
  vertex list (bounds, obstacles, start, goal), so any geometry change gives a
  new key. The instance *seed* is deliberately not part of the key: ``L*`` is
  a function of the geometry only, and two instances with the same geometry
  may share an entry. ``prune`` is dropped from the key for ``naive`` (it is
  ignored there). Bump :data:`CACHE_VERSION` whenever a code change could
  alter ``L*`` or the stats, which invalidates every old entry;
* value: ``L*`` (``null`` if infeasible), the node path labels, the waypoint
  coordinates and the stats of the original (fresh) run, plus the key fields.

A file that cannot be read, does not parse, or whose stored key fields do not
match is ignored, recomputed and rewritten. Writes are atomic (temp file +
``os.replace``) so parallel runners never see half a file. ``stats`` always
carries ``cache_hit`` (bool) and ``cache_key``; on a hit the timing fields are
those of the original run, so callers that *time* the oracle as a method
(E2, ``vg_sweep`` in the runner) should pass ``use_cache=False``.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import tempfile
import time
from pathlib import Path
from typing import Any

import numpy as np

from ..geometry.types import canonical_json
from .astar import astar
from .naive import build_visgraph_naive
from .sweep import build_visgraph_sweep

__all__ = [
    "optimal_length",
    "ORACLE_METHODS",
    "CACHE_VERSION",
    "CACHE_ENV_VAR",
    "default_cache_dir",
    "cache_key",
    "cache_path",
]

ORACLE_METHODS = ("sweep", "naive")

#: Bump when a code change may alter L*, paths or stats: old entries then miss.
CACHE_VERSION = 1
#: Environment variable overriding the cache directory.
CACHE_ENV_VAR = "GCSPLAN_ORACLE_CACHE"


# --------------------------------------------------------------------------- #
# cache helpers
# --------------------------------------------------------------------------- #
def default_cache_dir() -> Path:
    """``$GCSPLAN_ORACLE_CACHE`` or ``<repo>/results/oracle_cache``."""
    env = os.environ.get(CACHE_ENV_VAR)
    if env:
        return Path(env).expanduser()
    here = Path(__file__).resolve()
    for parent in here.parents:
        if (parent / "pyproject.toml").is_file() and (parent / "src" / "gcsplan").is_dir():
            return parent / "results" / "oracle_cache"
    return Path.cwd() / "results" / "oracle_cache"


def _key_fields(instance: Any, method: str, eps: float | None, prune: str | None) -> dict:
    return {
        "geometry": instance.canonical_hash(),
        "method": method,
        "eps": None if eps is None else float(eps),
        "prune": None if method == "naive" else prune,
        "version": CACHE_VERSION,
    }


def _sha1(fields: dict) -> str:
    return hashlib.sha1(canonical_json(fields).encode("utf-8")).hexdigest()


def cache_key(instance: Any, method: str = "sweep", eps: float | None = None,
              prune: str | None = None) -> str:
    """SHA-1 hex key of an oracle query (see the module docstring)."""
    return _sha1(_key_fields(instance, method, eps, prune))


def cache_path(instance: Any, method: str = "sweep", eps: float | None = None,
               prune: str | None = None, cache_dir: str | os.PathLike | None = None) -> Path:
    """File that holds (or would hold) the cache entry of this query."""
    d = Path(cache_dir) if cache_dir is not None else default_cache_dir()
    return d / f"{cache_key(instance, method, eps, prune)}.json"


def _label_to_json(lab: Any) -> Any:
    return list(lab) if isinstance(lab, tuple) else lab


def _label_from_json(lab: Any) -> Any:
    return tuple(int(x) for x in lab) if isinstance(lab, list) else lab


def _jsonable(o: Any) -> Any:
    if isinstance(o, dict):
        return {str(k): _jsonable(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_jsonable(v) for v in o]
    if isinstance(o, np.ndarray):
        return _jsonable(o.tolist())
    if isinstance(o, np.integer):
        return int(o)
    if isinstance(o, np.floating):
        return float(o)
    if isinstance(o, np.bool_):
        return bool(o)
    return o


def _encode(fields: dict, L: float, path: np.ndarray | None, stats: dict) -> str:
    st = {k: v for k, v in stats.items() if k not in ("node_path", "cache_hit", "cache_key")}
    node_path = stats.get("node_path")
    doc = {
        "key_fields": fields,
        "L_star": None if not math.isfinite(L) else float(L),
        "node_path": None if node_path is None else [_label_to_json(x) for x in node_path],
        "waypoints": None if path is None else path.tolist(),
        "stats": _jsonable(st),
    }
    # allow_nan: stats may hold NaN timings; Python's json reads them back.
    return json.dumps(doc, indent=1, allow_nan=True)


def _decode(text: str, fields: dict) -> tuple[float, np.ndarray | None, dict]:
    doc = json.loads(text)
    if not isinstance(doc, dict) or doc.get("key_fields") != fields:
        raise ValueError("cache entry key mismatch")
    L = doc["L_star"]
    wp = doc["waypoints"]
    node_path = doc["node_path"]
    stats = doc["stats"]
    if not isinstance(stats, dict) or (L is None) != (wp is None) or (wp is None) != (node_path is None):
        raise ValueError("malformed cache entry")
    stats = dict(stats)
    stats["node_path"] = None if node_path is None else [_label_from_json(x) for x in node_path]
    if L is None:
        return math.inf, None, stats
    path = np.asarray(wp, dtype=np.float64)
    if path.ndim != 2 or path.shape[1] != 2 or len(path) != len(node_path):
        raise ValueError("malformed waypoint array")
    return float(L), path, stats


def _atomic_write(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=path.name + ".", suffix=".tmp", dir=path.parent)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write(text)
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


# --------------------------------------------------------------------------- #
# oracle
# --------------------------------------------------------------------------- #
def _compute(instance: Any, method: str, eps: float | None, prune: str | None):
    if method == "sweep":
        vg = build_visgraph_sweep(instance, eps=eps, prune=prune)
    else:
        vg = build_visgraph_naive(instance, eps=eps)
    t0 = time.perf_counter()
    res = astar(vg.adj, vg.coords, vg.s, vg.g)
    query_time = time.perf_counter() - t0
    stats = dict(vg.stats)
    stats.update(
        {
            "method": method,
            "n_nodes": vg.n_nodes,
            "n_edges": vg.n_edges,
            "expanded": res.expanded,
            "pushes": res.pushes,
            "edges_relaxed": res.edges_relaxed,
            "build_time_s": vg.stats.get("build_time_s", math.nan),
            "query_time_s": query_time,
            "node_path": None if res.path is None else [vg.labels[i] for i in res.path],
        }
    )
    if res.path is None:
        return math.inf, None, stats
    return res.length, vg.coords[res.path].copy(), stats


def optimal_length(
    instance: Any,
    method: str = "sweep",
    eps: float | None = None,
    prune: str | None = None,
    *,
    use_cache: bool = True,
    cache_dir: str | os.PathLike | None = None,
) -> tuple[float, np.ndarray | None, dict]:
    """``(L*, path, stats)`` for ``instance``.

    ``path`` is a ``(m, 2)`` waypoint array from start to goal, or ``None``
    (with ``L* = inf``) if the goal is unreachable. ``stats`` has
    ``n_nodes``, ``n_edges``, ``expanded``, ``pushes``, ``edges_relaxed``,
    ``build_time_s``, ``query_time_s`` plus ``method``, ``eps``,
    ``node_path`` (labels), the builder's own counters, ``cache_hit`` and
    ``cache_key``. ``prune`` is passed to the sweep only (``"supporting"``,
    W3-A4); it is ignored by ``method="naive"``.

    ``use_cache=False`` always recomputes and neither reads nor writes the
    cache. ``cache_dir`` overrides :func:`default_cache_dir`.
    """
    if method not in ORACLE_METHODS:
        raise ValueError(f"method must be one of {ORACLE_METHODS}, got {method!r}")
    if not use_cache:
        L, path, stats = _compute(instance, method, eps, prune)
        stats["cache_hit"] = False
        stats["cache_key"] = None
        return L, path, stats

    fields = _key_fields(instance, method, eps, prune)
    key = _sha1(fields)
    fpath = (Path(cache_dir) if cache_dir is not None else default_cache_dir()) / f"{key}.json"
    if fpath.is_file():
        try:
            L, path, stats = _decode(fpath.read_text(encoding="utf-8"), fields)
        except (OSError, ValueError, KeyError, TypeError, UnicodeDecodeError):
            pass  # corrupted / stale entry: recompute and rewrite below
        else:
            stats["cache_hit"] = True
            stats["cache_key"] = key
            return L, path, stats

    L, path, stats = _compute(instance, method, eps, prune)
    try:
        _atomic_write(fpath, _encode(fields, L, path, stats))
    except OSError:
        pass  # a read-only cache must never break the oracle
    stats["cache_hit"] = False
    stats["cache_key"] = key
    return L, path, stats
