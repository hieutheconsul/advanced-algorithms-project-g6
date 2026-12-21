"""Child-process entry point: execute exactly one run spec.

Protocol: the parent writes ``{"spec": {...}, "plugins": [...]}`` as JSON to
stdin; the child writes exactly one JSON object (the partial result row) to
stdout and exits 0, even if the method raised (then ``status = "error"``).
Anything the method prints, from Python or C, goes to stderr: file
descriptor 1 is redirected to 2 before any work starts.

Run as ``python -m gcsplan.experiments.child``.
"""

from __future__ import annotations

import os
import sys
import time
import traceback


def _execute(payload: dict) -> dict:
    import numpy as np

    from gcsplan.envinfo import peak_memory
    from gcsplan.experiments.common import build_instance, import_plugins
    from gcsplan.methods import get_method

    spec = payload["spec"]
    row: dict = {"status": "error", "metrics": {}, "error": None}
    try:
        import_plugins(payload.get("plugins"))
        inst = build_instance(spec["instance"])
        row["instance_hash"] = inst.canonical_hash()
        row["n_obstacles"] = inst.n_obstacles
        row["n_vertices"] = inst.n_vertices
        info = get_method(spec["method"])
        seed = spec.get("seed")
        rng = np.random.default_rng(seed) if seed is not None else None
        t0 = time.perf_counter()
        metrics = info.fn(inst, dict(spec.get("params") or {}), rng)
        row["method_time_s"] = time.perf_counter() - t0
        if not isinstance(metrics, dict):
            raise TypeError(f"method {spec['method']!r} returned {type(metrics).__name__}, expected dict")
        row["metrics"] = metrics
        row["status"] = "ok"
    except Exception as exc:  # reported as an error row, never raised
        row["error"] = {
            "type": type(exc).__name__,
            "message": str(exc),
            "traceback": traceback.format_exc()[-4000:],
        }
    row["peak_rss_bytes"] = peak_memory()
    return row


def main() -> int:
    import json

    # Keep a private handle on the real stdout, then send fd 1 to stderr.
    real_out = os.fdopen(os.dup(1), "w")
    sys.stdout.flush()
    os.dup2(2, 1)
    sys.stdout = sys.stderr

    payload = json.loads(sys.stdin.read())
    row = _execute(payload)

    from gcsplan.experiments.common import dumps

    real_out.write(dumps(row) + "\n")
    real_out.flush()
    return 0


if __name__ == "__main__":
    sys.exit(main())
