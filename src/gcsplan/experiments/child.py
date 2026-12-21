"""Child-process entry point: execute exactly one run spec.

Protocol: the parent writes ``{"spec": {...}, "plugins": [...]}`` as JSON to
stdin; the child writes exactly one JSON object (the partial result row) to
stdout and exits 0, even if the method raised (then ``status = "error"``).
Anything the method prints, from Python or C, goes to stderr: file
descriptor 1 is redirected to 2 before any work starts.

Memory (plan §2.4): ``peak_rss_bytes`` is the child's peak resident set
size (``ru_maxrss`` normalised to bytes, see :func:`gcsplan.envinfo.peak_memory`;
it includes the interpreter and imports). ``tracemalloc_peak_bytes`` is the
peak of Python-tracked allocations (numpy arrays included) during the method
call only; ``payload["tracemalloc"] = False`` turns it off (``None``), since
tracing slows pure-Python code and so inflates the method's timings.

Run as ``python -m gcsplan.experiments.child``.
"""

from __future__ import annotations

import os
import sys
import time
import traceback
import tracemalloc


def _execute(payload: dict) -> dict:
    import numpy as np

    from gcsplan.envinfo import peak_memory
    from gcsplan.experiments.common import build_instance, import_plugins
    from gcsplan.methods import get_method

    spec = payload["spec"]
    row: dict = {"status": "error", "metrics": {}, "error": None, "tracemalloc_peak_bytes": None}
    trace = bool(payload.get("tracemalloc", True))
    try:
        import_plugins(payload.get("plugins"))
        inst = build_instance(spec["instance"])
        row["instance_hash"] = inst.canonical_hash()
        row["n_obstacles"] = inst.n_obstacles
        row["n_vertices"] = inst.n_vertices
        info = get_method(spec["method"])
        seed = spec.get("seed")
        rng = np.random.default_rng(seed) if seed is not None else None
        params = dict(spec.get("params") or {})
        if trace:
            tracemalloc.start()
        try:
            t0 = time.perf_counter()
            metrics = info.fn(inst, params, rng)
            row["method_time_s"] = time.perf_counter() - t0
        finally:
            if trace:
                row["tracemalloc_peak_bytes"] = tracemalloc.get_traced_memory()[1]
                tracemalloc.stop()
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
