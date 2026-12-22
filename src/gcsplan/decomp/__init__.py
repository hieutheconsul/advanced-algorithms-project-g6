"""Convex decompositions: CDT, Hertel-Mehlhorn, trapezoids, boxes (owner B).

Entry point::

    from gcsplan.decomp import decompose
    dec = decompose(inst, kind="cdt", max_area=None, quality=False)

New builders (``"hm"``, ``"trapezoid"``, ``"boxes"``) register themselves with
:func:`register` and must return a :class:`Decomposition`.
"""

from __future__ import annotations

from typing import Any, Callable

from .adjacency import adjacency_by_geometry, adjacency_by_vertex_ids
from .cdt import CDTResult, cdt, cdt_decomposition
from .boxes import box_decomposition
from .hertel_mehlhorn import hertel_mehlhorn
from .locate import Locator, locate
from .pslg import instance_to_pslg
from .region import AdjEdge, ConvexRegion, Decomposition, RegionIntersection
from .trapezoid import trapezoid_decomposition

_REGISTRY: dict[str, Callable[..., Decomposition]] = {}


def register(kind: str, builder: Callable[..., Decomposition] | None = None):
    """Register ``builder(inst, **kw) -> Decomposition`` under ``kind``.

    Usable directly (``register("hm", build_hm)``) or as a decorator
    (``@register("hm")``). Re-registering a name with a different builder
    raises ``ValueError``.
    """

    def _add(fn: Callable[..., Decomposition]) -> Callable[..., Decomposition]:
        if kind in _REGISTRY and _REGISTRY[kind] is not fn:
            raise ValueError(f"decomposition kind {kind!r} already registered")
        _REGISTRY[kind] = fn
        return fn

    return _add if builder is None else _add(builder)


def available_kinds() -> list[str]:
    return sorted(_REGISTRY)


def decompose(inst: Any, kind: str = "cdt", **kw: Any) -> Decomposition:
    """Build the decomposition ``kind`` of ``inst``'s free space."""
    try:
        builder = _REGISTRY[kind]
    except KeyError:
        raise ValueError(f"unknown decomposition kind {kind!r}; available: {available_kinds()}") from None
    return builder(inst, **kw)


register("cdt", cdt_decomposition)
register("hm", hertel_mehlhorn)
register("trapezoid", trapezoid_decomposition)
register("boxes", box_decomposition)

__all__ = [
    "AdjEdge",
    "CDTResult",
    "ConvexRegion",
    "Decomposition",
    "Locator",
    "RegionIntersection",
    "adjacency_by_geometry",
    "adjacency_by_vertex_ids",
    "available_kinds",
    "box_decomposition",
    "cdt",
    "cdt_decomposition",
    "decompose",
    "hertel_mehlhorn",
    "instance_to_pslg",
    "locate",
    "register",
    "trapezoid_decomposition",
]
