"""Global relative tolerance policy (``EPS``) for the geometry kernel.

Status: DRAFT (W2-A1), to be frozen at the W2 Monday sync together with
``docs/schema.md``.

Policy
------
There is exactly **one** tolerance in the project, and it is *relative*::

    eps = EPS_REL * scale

where ``scale`` is the diagonal of the instance bounding box
(:meth:`gcsplan.geometry.types.Instance.scale`). ``eps`` has units of length.

Why relative (Plan, Week 2 "Pitfalls & tips")
---------------------------------------------
Our instance families live at very different sizes: mazes have unit cells
(scale ~ 10-30), random maps live in ``[0, 100]^2`` (scale ~ 141) and
hand-made traps can be anything. An absolute ``1e-9`` means "nine digits
below a unit" on one map and "eleven digits below the map size" on another,
so the same predicate would classify the same (scaled) configuration
differently. A relative tolerance makes every predicate scale-invariant:
scaling an instance by any factor gives the same visibility graph, the same
CDT and the same verdicts.

Why ``1e-9``
------------
* float64 has a unit round-off of ``2^-53 ~ 1.1e-16``. Coordinates of
  magnitude ``S`` carry rounding error of about ``1e-16 * S``, and a 2x2
  orientation determinant built from differences accumulates a few such
  errors. ``1e-9`` leaves roughly six to seven orders of magnitude of
  margin above that noise, so genuinely collinear / touching configurations
  (e.g. a visibility edge that grazes a vertex, or a maze wall flush with
  another) are classified as such.
* It is far below any meaningful geometric feature: our narrowest gaps
  (narrow-gap trap, thin maze walls) are ``>= 1e-3 * S``, i.e. six orders of
  magnitude above ``eps``, so the tolerance never closes a real passage.
* The near-collinear tests of W2-A2 perturb points by ``1e-12`` (relative),
  which is below ``EPS_REL`` and must therefore be treated as collinear.

Usage notes for kernel authors
------------------------------
* ``eps`` is a **length**. Compare distances against ``eps``. For an
  area-like quantity such as the orientation determinant
  ``cross(b - a, c - a)``, compare ``|det| <= eps * |b - a|`` (that is the
  distance of ``c`` from the line ``ab`` against ``eps``), not ``|det| <= eps``.
* Compute ``eps`` once per instance (``eps_for(instance)``) and pass it down;
  never hard-code another tolerance.
"""

from __future__ import annotations

from numbers import Real
from typing import Any

#: Relative tolerance; multiply by the instance scale (bbox diagonal) to get
#: the absolute tolerance in length units.
EPS_REL: float = 1e-9


def eps_for(instance_or_scale: Any) -> float:
    """Return the absolute tolerance ``EPS_REL * scale``.

    Parameters
    ----------
    instance_or_scale:
        Either a positive real number (the scale itself) or any object with a
        ``scale()`` method, e.g. :class:`~gcsplan.geometry.types.Instance`.
    """
    if isinstance(instance_or_scale, Real) and not isinstance(instance_or_scale, bool):
        scale = float(instance_or_scale)
    elif hasattr(instance_or_scale, "scale") and callable(instance_or_scale.scale):
        scale = float(instance_or_scale.scale())
    else:
        raise TypeError(
            "eps_for expects a positive number or an object with a scale() method, "
            f"got {type(instance_or_scale).__name__}"
        )
    if not (scale > 0.0) or scale == float("inf"):
        raise ValueError(f"scale must be finite and > 0, got {scale!r}")
    return EPS_REL * scale
