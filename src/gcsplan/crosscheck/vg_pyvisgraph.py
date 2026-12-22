"""pyvisgraph cross-check of our visibility graph and ``L*`` (W4-A3).

pyvisgraph (Reksten-Monsen, MIT, unmaintained since 2018) is an independent
implementation of Lee's rotational sweep. It is **imported** here only (it
lives in ``requirements-extra.txt``); none of its code is copied into the
core. Run::

    python -m gcsplan.crosscheck.vg_pyvisgraph --out crosscheck/vg_table.csv

Per map we build

* ours: :func:`~gcsplan.visgraph.sweep.build_visgraph_sweep` (= naive, W3-A3)
  and ``L*`` from :func:`~gcsplan.visgraph.oracle.optimal_length`;
* theirs: ``pyvisgraph.VisGraph.build`` on the obstacles, plus the edges of
  ``s`` and ``g`` from ``visible_vertices`` (``s``-``g`` included when
  visible), and ``L`` from ``VisGraph.shortest_path(s, g)``.

pyvisgraph points are mapped back to our node labels by rounding both
coordinate sets to 1e-9. Every edge present in only one graph is classified:

* ``collinear``: another node lies within ``eps`` of the open segment;
* ``slit-rule``: the segment slides along an obstacle edge or the box
  boundary (our kernel's slit rule decides those);
* ``touching``: the segment grazes an obstacle it does not end on
  (distance < ``eps``) without crossing it;
* ``pyvisgraph-bug``: generic segment where an independent shapely check
  (length of the segment inside any obstacle > ``eps``) agrees with **our**
  verdict;
* ``ours-bug``: generic segment where shapely agrees with pyvisgraph.

Note that pyvisgraph has no bounding box; on the random families the box is
convex and all nodes lie in it, so this makes no difference there.
"""

from __future__ import annotations

import argparse
import csv
import math
from collections import Counter
from pathlib import Path
from typing import Any, Hashable

import numpy as np

from ..geometry.eps import eps_for
from ..geometry.predicates import polygon_vertices
from ..visgraph.oracle import optimal_length
from ..visgraph.sweep import build_visgraph_sweep

__all__ = [
    "pyvisgraph_graph",
    "compare_instance",
    "classify_edge",
    "tuning_maps",
    "run",
    "CSV_COLUMNS",
    "CLASSES",
]

CSV_COLUMNS = [
    "map", "n", "L_ours", "L_pyvisgraph", "abs_diff", "n_edges_ours", "n_edges_theirs",
    "n_only_ours", "n_only_theirs", "classification",
]
CLASSES = ("collinear", "slit-rule", "touching", "pyvisgraph-bug", "ours-bug")
ROUND = 9  # decimals for matching pyvisgraph points to our nodes (1e-9)


def _key(x: float, y: float) -> tuple[float, float]:
    return (round(float(x), ROUND) + 0.0, round(float(y), ROUND) + 0.0)


def pyvisgraph_graph(instance: Any) -> tuple[set[frozenset], float, list[tuple[float, float]] | None]:
    """``(edge set as coordinate-key pairs, L, path)`` computed by pyvisgraph.

    ``L`` is ``inf`` (and ``path`` ``None``) when pyvisgraph finds no path.
    """
    import pyvisgraph as pvg
    from pyvisgraph.visible_vertices import visible_vertices

    polys = [[pvg.Point(float(x), float(y)) for x, y in polygon_vertices(o)] for o in instance.obstacles]
    vis = pvg.VisGraph()
    vis.build(polys, workers=1, status=False)
    s = pvg.Point(float(instance.start[0]), float(instance.start[1]))
    g = pvg.Point(float(instance.goal[0]), float(instance.goal[1]))

    edges: set[frozenset] = set()
    for e in vis.visgraph.get_edges():
        edges.add(frozenset((_key(e.p1.x, e.p1.y), _key(e.p2.x, e.p2.y))))
    for p, other, kw in ((s, g, "destination"), (g, s, "origin")):
        for v in visible_vertices(p, vis.graph, **{kw: other}):
            edges.add(frozenset((_key(p.x, p.y), _key(v.x, v.y))))

    try:
        pts = vis.shortest_path(s, g)
    except (KeyError, ValueError):  # unreachable: P[destination] missing
        return edges, math.inf, None
    path = [(p.x, p.y) for p in pts]
    L = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
    return edges, L, path


# --------------------------------------------------------------------------- #
# classification of edge differences
# --------------------------------------------------------------------------- #
def _point_seg_dist(p, a, b) -> float:
    ab = b - a
    t = float(np.clip(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-300), 0.0, 1.0))
    return float(np.linalg.norm(p - (a + t * ab)))


def _seg_seg_dist(a, b, c, d) -> float:
    return min(_point_seg_dist(a, c, d), _point_seg_dist(b, c, d),
               _point_seg_dist(c, a, b), _point_seg_dist(d, a, b))


def _cross(o, a, b) -> float:
    return float((a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]))


def classify_edge(instance: Any, coords: np.ndarray, labels: list[Hashable], i: int, j: int,
                  in_ours: bool, eps: float | None = None) -> str:
    """Class of the edge ``(i, j)`` present in only one graph (see module docstring)."""
    from shapely.geometry import LineString, Polygon as SPoly

    if eps is None:
        eps = eps_for(instance)
    p, q = coords[i], coords[j]
    L = float(np.linalg.norm(q - p))
    # collinear: another node on the open segment
    for k in range(len(coords)):
        if k in (i, j):
            continue
        r = coords[k]
        t = float(np.dot(r - p, q - p)) / max(L * L, 1e-300)
        if eps / L < t < 1 - eps / L and _point_seg_dist(r, p, q) < eps:
            return "collinear"
    # slit rule: sliding along an obstacle edge or the box boundary
    polys = [np.asarray(polygon_vertices(o), dtype=float) for o in instance.obstacles]
    x0, y0, x1, y1 = (float(b) for b in instance.bounds)
    box = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
    own_edge = _polygon_edge(labels[i], labels[j], polys)  # (oid, m) if pq is that edge
    for oid, verts in enumerate(polys + [box]):
        k = len(verts)
        for m in range(k):
            if own_edge == (oid, m):
                continue
            a, b = verts[m], verts[(m + 1) % k]
            lab = max(float(np.linalg.norm(b - a)), 1e-300)
            if abs(_cross(a, b, p)) / lab < eps and abs(_cross(a, b, q)) / lab < eps:
                # same line: do pq and ab overlap by more than eps?
                d = (b - a) / lab
                lo, hi = sorted((float(np.dot(p - a, d)), float(np.dot(q - a, d))))
                if min(hi, lab) - max(lo, 0.0) > eps:
                    return "slit-rule"
    # touching: grazes an obstacle it does not end on
    owners = {lab[0] for lab in (labels[i], labels[j]) if isinstance(lab, tuple)}
    for oid, verts in enumerate(polys):
        if oid in owners:
            continue
        k = len(verts)
        if min(_seg_seg_dist(p, q, verts[m], verts[(m + 1) % k]) for m in range(k)) < eps:
            return "touching"
    # generic: who is right? Independent shapely verdict.
    seg = LineString([tuple(p), tuple(q)])
    # interior/interior intersection: boundary contact alone does not block
    blocked = any(seg.relate_pattern(SPoly(v), "T********") for v in polys)
    free = not blocked
    return "pyvisgraph-bug" if free == in_ours else "ours-bug"


def _polygon_edge(a: Hashable, b: Hashable, polys: list[np.ndarray]) -> tuple[int, int] | None:
    """``(obstacle, edge index)`` if nodes ``a``, ``b`` span an obstacle edge."""
    if not (isinstance(a, tuple) and isinstance(b, tuple)) or a[0] != b[0]:
        return None
    k = len(polys[a[0]])
    if (b[1] - a[1]) % k == 1:
        return (a[0], a[1])
    if (a[1] - b[1]) % k == 1:
        return (a[0], b[1])
    return None


# --------------------------------------------------------------------------- #
# per-map comparison and the 100-map table
# --------------------------------------------------------------------------- #
def compare_instance(instance: Any, name: str = "") -> dict:
    """One row of the cross-check table for ``instance`` (plus diff details)."""
    vg = build_visgraph_sweep(instance)
    L_ours, _, _ = optimal_length(instance, use_cache=False)
    key_to_node = {_key(x, y): i for i, (x, y) in enumerate(vg.coords)}
    if len(key_to_node) != vg.n_nodes:
        # shared vertices (touching obstacles): pyvisgraph merges equal points
        return _crash_row(instance, name, vg, L_ours, "not-comparable:coincident-nodes")
    try:
        theirs_raw, L_theirs, _ = pyvisgraph_graph(instance)
    except Exception as exc:  # pyvisgraph crashes on some degenerate input
        return _crash_row(instance, name, vg, L_ours, f"pyvisgraph-crash:{type(exc).__name__}")
    unmapped = [e for e in theirs_raw if not all(k in key_to_node for k in e)]
    if unmapped:
        raise ValueError(f"{name}: {len(unmapped)} pyvisgraph edges have points that are not our nodes")
    theirs = {frozenset(key_to_node[k] for k in e) for e in theirs_raw}
    ours = {frozenset(e) for e in vg.edges()}
    only_ours, only_theirs = ours - theirs, theirs - ours
    classes: Counter = Counter()
    details = []
    for e, in_ours in [(e, True) for e in only_ours] + [(e, False) for e in only_theirs]:
        i, j = sorted(e)
        c = classify_edge(instance, vg.coords, vg.labels, i, j, in_ours)
        classes[c] += 1
        details.append((vg.labels[i], vg.labels[j], "ours" if in_ours else "theirs", c))
    if math.isinf(L_ours) and math.isinf(L_theirs):
        diff = 0.0
    else:
        diff = abs(L_ours - L_theirs)
    return {
        "map": name,
        "n": instance.n_vertices,
        "L_ours": L_ours,
        "L_pyvisgraph": L_theirs,
        "abs_diff": diff,
        "n_edges_ours": len(ours),
        "n_edges_theirs": len(theirs),
        "n_only_ours": len(only_ours),
        "n_only_theirs": len(only_theirs),
        "classification": ";".join(f"{k}:{v}" for k, v in sorted(classes.items())) or "identical",
        "_details": details,
    }


def _crash_row(instance: Any, name: str, vg: Any, L_ours: float, why: str) -> dict:
    return {
        "map": name, "n": instance.n_vertices, "L_ours": L_ours, "L_pyvisgraph": math.nan,
        "abs_diff": math.nan, "n_edges_ours": vg.n_edges, "n_edges_theirs": -1,
        "n_only_ours": -1, "n_only_theirs": -1, "classification": why, "_details": [],
    }


def tuning_maps(n_seeds: int = 50) -> list[tuple[str, Any]]:
    """The 100 tuning maps: random_convex + random_nonconvex, seeds 0..49,
    size cycling 20, 30, 40 with the seed (tuning seeds only, Plan §2.4)."""
    from ..instances import generate

    out = []
    for family in ("random_convex", "random_nonconvex"):
        for seed in range(n_seeds):
            size = (20, 30, 40)[seed % 3]
            out.append((f"{family}_n{size}_s{seed}", generate(family, size, seed)))
    return out


def run(out: str | Path, n_seeds: int = 50, verbose: bool = True) -> list[dict]:
    rows = [compare_instance(inst, name) for name, inst in tuning_maps(n_seeds)]
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=CSV_COLUMNS, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow({**r, "L_ours": repr(r["L_ours"]), "L_pyvisgraph": repr(r["L_pyvisgraph"]),
                        "abs_diff": f"{r['abs_diff']:.3e}"})
    if verbose:
        tot: Counter = Counter()
        for r in rows:
            for c in r["_details"]:
                tot[c[3]] += 1
        print(f"{len(rows)} maps -> {out}")
        print(f"max |dL| = {max(r['abs_diff'] for r in rows):.3e}")
        print(f"maps with identical edge sets: {sum(r['classification'] == 'identical' for r in rows)}")
        print(f"edge differences by class: {dict(tot)}")
        for r in rows:
            for d in r["_details"]:
                print(f"  {r['map']}: {d}")
    return rows


def main(argv: list[str] | None = None) -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--out", default="crosscheck/vg_table.csv")
    ap.add_argument("--seeds", type=int, default=50)
    a = ap.parse_args(argv)
    run(a.out, a.seeds)


if __name__ == "__main__":
    main()
