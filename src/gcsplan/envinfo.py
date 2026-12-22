"""Environment information for reproducible results files (plan §2.4).

``collect()`` returns a JSON-serialisable dict describing the machine, the
Python interpreter, library and solver versions, the git commit and the
thread-count environment variables. ``peak_memory()`` returns the peak
resident set size of the current process in bytes.
"""

from __future__ import annotations

import datetime as _dt
import os
import platform
import subprocess
import sys
from importlib import metadata
from pathlib import Path
from typing import Any

#: Distribution names (as on PyPI) whose versions are recorded.
LIBRARIES: tuple[str, ...] = (
    "numpy",
    "scipy",
    "shapely",
    "networkx",
    "cvxpy",
    "clarabel",
    "pyscipopt",
    "triangle",
    "matplotlib",
    "pandas",
)

#: Environment variables that control BLAS/OpenMP threading.
THREAD_ENV_VARS: tuple[str, ...] = (
    "OMP_NUM_THREADS",
    "MKL_NUM_THREADS",
    "OPENBLAS_NUM_THREADS",
)

_REPO_ROOT = Path(__file__).resolve().parents[2]


def _version(dist: str) -> str | None:
    try:
        return metadata.version(dist)
    except metadata.PackageNotFoundError:
        return None


def _cpu() -> dict[str, Any]:
    info: dict[str, Any] = {"brand": None, "count": os.cpu_count()}
    try:
        import cpuinfo  # py-cpuinfo

        info["brand"] = cpuinfo.get_cpu_info().get("brand_raw")
    except Exception:  # missing package or detection failure
        info["brand"] = platform.processor() or None
    return info


def _cvxpy_solvers() -> list[str] | None:
    try:
        import cvxpy
    except Exception:
        return None
    try:
        return sorted(cvxpy.installed_solvers())
    except Exception:
        return None


def _git(*args: str) -> str | None:
    try:
        out = subprocess.run(
            ["git", *args],
            cwd=_REPO_ROOT,
            capture_output=True,
            text=True,
            timeout=10,
            check=True,
        )
    except (OSError, subprocess.SubprocessError):
        return None
    return out.stdout


def _git_info() -> dict[str, Any]:
    head = _git("rev-parse", "HEAD")
    if head is None:
        return {"commit": None, "dirty": None}
    status = _git("status", "--porcelain")
    return {
        "commit": head.strip(),
        "dirty": None if status is None else bool(status.strip()),
    }


def peak_memory() -> int | None:
    """Peak resident set size of this process in bytes (None if unknown).

    Uses ``resource.getrusage`` on Unix (macOS reports bytes, Linux KiB) and
    ``psutil`` on Windows, where the ``resource`` module does not exist.
    """
    try:
        import resource
    except ImportError:
        resource = None  # Windows
    if resource is not None:
        rss = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        return int(rss) if sys.platform == "darwin" else int(rss) * 1024
    try:
        import psutil

        mem = psutil.Process().memory_info()
        return int(getattr(mem, "peak_wset", mem.rss))
    except Exception:
        return None


def collect() -> dict[str, Any]:
    """Return a JSON-serialisable snapshot of the run environment."""
    return {
        "timestamp": _dt.datetime.now(_dt.timezone.utc).isoformat(),
        "os": {
            "platform": platform.platform(),
            "system": platform.system(),
            "release": platform.release(),
            "machine": platform.machine(),
        },
        "cpu": _cpu(),
        "python": {
            "version": platform.python_version(),
            "implementation": platform.python_implementation(),
        },
        "libraries": {name: _version(name) for name in LIBRARIES},
        "cvxpy_solvers": _cvxpy_solvers(),
        "git": _git_info(),
        "threads": {name: os.environ.get(name) for name in THREAD_ENV_VARS},
    }
