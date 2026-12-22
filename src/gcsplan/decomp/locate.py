"""Point location in a decomposition (W2-B6).

:class:`Locator` indexes the regions' shapely polygons in an ``STRtree``;
candidates from the bbox query are confirmed with the exact H-form test
``A @ x <= b + eps``. A point on a shared edge or vertex lies in several
closed regions: :meth:`Locator.locate_all` returns all of them (sorted) and
:meth:`Locator.locate` returns the smallest index, so the answer is
deterministic. A point in no region (inside an obstacle, outside the box, or
in an uncovered gap of a box cover) gives ``[]`` / ``None``.
"""

from __future__ import annotations

from typing import Any

import numpy as np
import shapely


class Locator:
    def __init__(self, decomposition: Any, eps: float | None = None) -> None:
        self.regions = list(decomposition.regions)
        self.eps = float(decomposition.eps if eps is None else eps)
        self._tree = shapely.STRtree([r.to_shapely() for r in self.regions])

    def locate_all(self, point: Any) -> list[int]:
        """Indices of every closed region containing ``point`` (within ``eps``), ascending."""
        p = np.asarray(point, dtype=np.float64).reshape(2)
        probe = shapely.box(p[0] - self.eps, p[1] - self.eps, p[0] + self.eps, p[1] + self.eps)
        cand = self._tree.query(probe)
        return sorted(int(c) for c in cand if self.regions[int(c)].contains(p, self.eps))

    def locate(self, point: Any) -> int | None:
        """Smallest index of a region containing ``point``, or ``None``."""
        hits = self.locate_all(point)
        return hits[0] if hits else None


def locate(decomposition: Any, point: Any) -> int | None:
    """Convenience wrapper using the decomposition's cached locator."""
    return decomposition.locator().locate(point)
