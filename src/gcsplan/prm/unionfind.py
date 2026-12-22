"""Disjoint-set forest (union-find) for PRM* connectivity (W3-C2, Plan W3-C#2).

Union by rank plus path compression (path halving in :meth:`UnionFind.find`,
iterative so deep trees cannot hit the recursion limit). A sequence of ``m``
operations on ``n`` elements costs ``O(m alpha(n))`` (Tarjan 1975).

PRM* unions the two endpoints of every collision-free edge while the roadmap
is built. Afterwards ``connected(s, g)`` answers the query "is there any path
in this roadmap?" in near-constant time, so A* is skipped when the answer is
no (for example on the ``enclosed_goal`` trap map), and :attr:`n_components`
gives the number of connected components of the roadmap.
"""

from __future__ import annotations

__all__ = ["UnionFind"]


class UnionFind:
    """Disjoint sets over the integers ``0 .. n-1``."""

    __slots__ = ("_parent", "_rank", "_n_sets")

    def __init__(self, n: int) -> None:
        if n < 0:
            raise ValueError(f"n must be >= 0, got {n}")
        self._parent = list(range(n))
        self._rank = [0] * n
        self._n_sets = n

    def __len__(self) -> int:
        return len(self._parent)

    def grow(self, n: int) -> None:
        """Extend the universe to ``0 .. n-1``; the new elements are singletons (no-op if ``n <= len``)."""
        old = len(self._parent)
        if n > old:
            self._parent.extend(range(old, n))
            self._rank.extend([0] * (n - old))
            self._n_sets += n - old

    @property
    def n_components(self) -> int:
        """Current number of disjoint sets."""
        return self._n_sets

    def find(self, x: int) -> int:
        """Representative of ``x``'s set (path halving: every node on the path skips to its grandparent)."""
        parent = self._parent
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    def union(self, a: int, b: int) -> bool:
        """Merge the sets of ``a`` and ``b``; return ``True`` iff they were different."""
        ra, rb = self.find(a), self.find(b)
        if ra == rb:
            return False
        rank = self._rank
        if rank[ra] < rank[rb]:
            ra, rb = rb, ra
        self._parent[rb] = ra
        if rank[ra] == rank[rb]:
            rank[ra] += 1
        self._n_sets -= 1
        return True

    def connected(self, a: int, b: int) -> bool:
        return self.find(a) == self.find(b)
