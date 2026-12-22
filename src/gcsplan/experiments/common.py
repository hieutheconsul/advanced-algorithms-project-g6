"""Helpers shared by the runner (parent) and the per-run child process."""

from __future__ import annotations

import hashlib
import importlib
import json
import math
from typing import Any

import numpy as np


def to_jsonable(obj: Any) -> Any:
    """Recursively convert numpy types / tuples; non-finite floats become ``None``."""
    if isinstance(obj, dict):
        return {str(k): to_jsonable(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [to_jsonable(v) for v in obj]
    if isinstance(obj, np.ndarray):
        return to_jsonable(obj.tolist())
    if isinstance(obj, (bool, np.bool_)):
        return bool(obj)
    if isinstance(obj, (int, np.integer)):
        return int(obj)
    if isinstance(obj, (float, np.floating)):
        f = float(obj)
        return f if math.isfinite(f) else None
    if obj is None or isinstance(obj, str):
        return obj
    return repr(obj)


def dumps(obj: Any) -> str:
    """Strict JSON (no NaN/Infinity), sorted keys, one line."""
    return json.dumps(to_jsonable(obj), sort_keys=True, allow_nan=False, separators=(",", ":"))


def stable_hash(obj: Any, n: int = 16) -> str:
    """Short SHA-1 hex digest of the canonical JSON of ``obj``."""
    return hashlib.sha1(dumps(obj).encode("utf-8")).hexdigest()[:n]


def import_plugins(modules: list[str] | None) -> None:
    """Import modules that register extra methods (``plugins:`` in the config)."""
    for mod in modules or ():
        importlib.import_module(mod)


def build_instance(inst_spec: dict):
    """Instance from a run spec's ``instance`` entry (``{family,size,seed,params}``, ``{trap}`` or ``{team}``)."""
    from gcsplan.instances import generate, load_team, load_trap

    if "trap" in inst_spec:
        return load_trap(inst_spec["trap"])
    if "team" in inst_spec:
        return load_team(inst_spec["team"])
    return generate(inst_spec["family"], int(inst_spec["size"]), int(inst_spec["seed"]), **(inst_spec.get("params") or {}))
