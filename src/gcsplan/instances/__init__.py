"""Instance generators, trap maps and JSON I/O (owner C).

Registry: ``generate(family, size, seed)`` with the meaning of ``size`` per
family:

* ``random_convex`` / ``random_nonconvex``: total number of obstacle vertices n
  (exact), in the box [0, 100]^2.
* ``maze``: number of cells per side (``size x size`` grid, unit cells, box
  [0, size]^2).
"""

from __future__ import annotations

from typing import Callable

from gcsplan.geometry.types import Instance

from . import maze, random_convex, random_nonconvex
from .io import load_dir, load_instance, save_instance
from .trap_maps import TRAP_NAMES, load_trap
from .team_maps import TEAM_NAMES, load_team

FAMILIES: dict[str, Callable[..., Instance]] = {
    "random_convex": random_convex.generate,
    "random_nonconvex": random_nonconvex.generate,
    "maze": maze.generate,
}


def generate(family: str, size: int, seed: int, **kwargs) -> Instance:
    """Generate one instance of ``family``; see the module docstring for ``size``."""
    try:
        fn = FAMILIES[family]
    except KeyError:
        raise KeyError(f"unknown family {family!r}; known: {sorted(FAMILIES)}") from None
    return fn(size, seed, **kwargs)


__all__ = ["FAMILIES", "generate", "save_instance", "load_instance", "load_dir", "load_trap", "TRAP_NAMES", "load_team", "TEAM_NAMES"]
