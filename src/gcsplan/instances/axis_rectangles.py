"""Fixed-seed axis-aligned rectangular obstacle benchmarks (Group 6, 30 maps).

Three layouts, each with a fixed number of pairwise separated rectangles:
- rect_simple (size=1): one central blocker;
- rect_cluttered (size=4): four offset blockers;
- rect_narrow (size=3): two horizontal slabs and a central blocker
  that leaves narrow but strictly *positive-width* passages.

This deliberately does NOT modify the historical random_convex, random_nonconvex
or maze generators. It reuses the team's gcsplan Instance/Polygon structures
and the common YAML experiment runner through the family registry.

We use xorshift32 with integer (0.1-unit) coordinate jitter rather than global
random state so the same seed produces the same geometry on every OS/Python.
The static input adapter is scripts/generate_benchmark30.py.
"""
from __future__ import annotations

from gcsplan.geometry.types import Instance, Polygon

_SALTS = {
    "simple": 0xA341316C,
    "cluttered": 0xC8013EA4,
    "narrow": 0xAD90777D,
}
_COUNTS = {"simple": 1, "cluttered": 4, "narrow": 3}
_MASK = 0xFFFFFFFF


class _Rng:
    """Tiny deterministic PRNG, not for cryptography."""

    def __init__(self, seed: int, layout: str):
        s = (seed ^ _SALTS[layout]) & _MASK
        self.state = s if s else 0x6D2B79F5

    def next_uint32(self) -> int:
        s = self.state
        s ^= (s << 13) & _MASK
        s ^= s >> 17
        s ^= (s << 5) & _MASK
        self.state = s & _MASK
        return self.state

    def jitter(self, amplitude: int) -> int:
        """Integer in [-amplitude, amplitude], measured in 0.1 units."""
        return self.next_uint32() % (2 * amplitude + 1) - amplitude


def _rect(x0: int, y0: int, x1: int, y1: int) -> Polygon:
    """CCW rectangle with coordinates in tenths of a workspace unit."""
    if x0 >= x1 or y0 >= y1:
        raise AssertionError("invalid benchmark rectangle")
    return Polygon.from_list([
        [x0 / 10.0, y0 / 10.0],
        [x1 / 10.0, y0 / 10.0],
        [x1 / 10.0, y1 / 10.0],
        [x0 / 10.0, y1 / 10.0],
    ])


def _generate(size: int, seed: int, layout: str) -> Instance:
    expected = _COUNTS[layout]
    if isinstance(size, bool) or int(size) != expected:
        raise ValueError(f"rect_{layout}: size must be the obstacle count {expected}")
    if isinstance(seed, bool) or int(seed) != seed or not 0 <= int(seed) <= _MASK:
        raise ValueError("seed must be an integer in [0, 2**32 - 1]")

    seed = int(seed)
    r = _Rng(seed, layout)

    if layout == "simple":
        boxes = [(
            80 + r.jitter(8), 70 + r.jitter(8),
            120 + r.jitter(8), 130 + r.jitter(8),
        )]
    elif layout == "cluttered":
        bases = [
            (27, 60, 47, 126),
            (68, 79, 88, 148),
            (109, 54, 129, 118),
            (150, 83, 172, 151),
        ]
        boxes = [
            (x0 + r.jitter(3), y0 + r.jitter(5),
             x1 + r.jitter(3), y1 + r.jitter(5))
            for x0, y0, x1, y1 in bases
        ]
    else:  # narrow: two slabs, one central blocker, positive clearance throughout
        boxes = [
            (33 + r.jitter(3), 57 + r.jitter(4),
             167 + r.jitter(3), 89 + r.jitter(2)),
            (33 + r.jitter(3), 111 + r.jitter(2),
             167 + r.jitter(3), 143 + r.jitter(4)),
            (96 + r.jitter(3), 97 + r.jitter(1),
             104 + r.jitter(3), 103 + r.jitter(1)),
        ]

    obstacles = tuple(_rect(*b) for b in boxes)
    return Instance(
        bounds=(0.0, 0.0, 20.0, 20.0),
        start=(1.0, 10.0),
        goal=(19.0, 10.0),
        obstacles=obstacles,
        family=f"rect_{layout}",
        seed=seed,
        params={"layout": layout, "obstacle_count": expected, "generator": "axis_rect_v1"},
        name=f"rect_{layout}_n{expected}_s{seed}",
        meta={"feasible": True},
    )


def generate_simple(size: int, seed: int) -> Instance:
    return _generate(size, seed, "simple")


def generate_cluttered(size: int, seed: int) -> Instance:
    return _generate(size, seed, "cluttered")


def generate_narrow(size: int, seed: int) -> Instance:
    return _generate(size, seed, "narrow")
