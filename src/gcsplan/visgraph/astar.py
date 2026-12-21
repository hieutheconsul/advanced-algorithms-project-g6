"""Our own A* search (W2-A6, Plan §4.3, T4).

* Binary heap (``heapq``) with **lazy deletion**: a node is pushed again
  whenever its tentative distance improves; stale heap entries are skipped
  when popped (their ``g`` is larger than the best known ``g``).
* Heuristic ``h(v) = ||coords[v] - coords[t]||``. It is admissible and
  consistent when every edge weight is at least the Euclidean distance
  between its endpoints (true for visibility graphs and PRM* graphs).
  Because a node is re-expanded whenever a strictly better ``g`` appears,
  the result stays optimal even if the heuristic is only admissible (e.g.
  float rounding of ``hypot``).
* Counters (W4-A2, M5 "expanded nodes"): ``expanded`` = non-stale pops
  (the goal pop included), ``pushes`` = heap pushes (the initial push of
  ``s`` included, so ``pushes = 1 + #successful relaxations``) and
  ``edges_relaxed`` = adjacency entries ``(u, v, w)`` examined from expanded
  nodes, i.e. edges *tested* whether or not they improved ``g(v)``. The
  goal is not scanned, so ``edges_relaxed = sum(deg(u))`` over the expanded
  nodes other than ``t``.
* If the open set empties before ``t`` is popped, ``t`` is unreachable: the
  result has ``path=None`` and ``length=inf`` (the infeasibility certificate
  of T4 for a complete graph such as the visibility graph).

Graph input: ``adj`` maps node -> iterable of ``(neighbour, weight)``. Nodes
may be any hashable; ``coords[node]`` must give an ``(x, y)`` pair (a dict
or an indexable array both work).
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass
from itertools import count
from typing import Any, Callable, Hashable, Iterable, Mapping

__all__ = ["AStarResult", "astar"]


@dataclass(frozen=True)
class AStarResult:
    """Outcome of :func:`astar`.

    ``path`` is the node list from ``s`` to ``t`` (``None`` if unreachable),
    ``length`` its cost (``inf`` if unreachable), ``expanded`` the number of
    node expansions (pops that were not stale), ``pushes`` the number of
    heap pushes and ``edges_relaxed`` the number of edges tested from
    expanded nodes (see the module docstring).
    """

    path: list | None
    length: float
    expanded: int
    pushes: int
    edges_relaxed: int = 0

    def counters(self) -> dict[str, int]:
        """The three search counters as a dict (for runner metrics / JSONL)."""
        return {"expanded": self.expanded, "pushes": self.pushes, "edges_relaxed": self.edges_relaxed}

    @property
    def found(self) -> bool:
        return self.path is not None


def astar(
    adj: Mapping[Hashable, Iterable[tuple[Hashable, float]]],
    coords: Any,
    s: Hashable,
    t: Hashable,
    heuristic: Callable[[Hashable], float] | None = None,
) -> AStarResult:
    """Shortest ``s``-``t`` path by A* (see module docstring).

    ``heuristic`` overrides the default Euclidean ``h``; pass ``lambda v: 0.0``
    to get Dijkstra.
    """
    if heuristic is None:
        tx, ty = float(coords[t][0]), float(coords[t][1])

        def heuristic(v: Hashable) -> float:
            c = coords[v]
            return math.hypot(float(c[0]) - tx, float(c[1]) - ty)

    g: dict[Hashable, float] = {s: 0.0}
    parent: dict[Hashable, Hashable] = {}
    tie = count()
    heap: list[tuple[float, int, float, Hashable]] = [(heuristic(s), next(tie), 0.0, s)]
    pushes = 1
    expanded = 0
    relaxed = 0
    while heap:
        _, _, gu, u = heapq.heappop(heap)
        if gu > g[u]:
            continue  # stale entry (lazy deletion)
        expanded += 1
        if u == t:
            path = [u]
            while path[-1] != s:
                path.append(parent[path[-1]])
            path.reverse()
            return AStarResult(path=path, length=gu, expanded=expanded, pushes=pushes,
                               edges_relaxed=relaxed)
        for v, w in adj.get(u, ()):
            relaxed += 1
            gv = gu + float(w)
            if gv < g.get(v, math.inf):
                g[v] = gv
                parent[v] = u
                heapq.heappush(heap, (gv + heuristic(v), next(tie), gv, v))
                pushes += 1
    return AStarResult(path=None, length=math.inf, expanded=expanded, pushes=pushes,
                       edges_relaxed=relaxed)
