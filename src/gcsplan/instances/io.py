"""Instance JSON I/O (W2-C4).

File format (fixed here, see ``docs/schema.md`` §3): one instance per ``.json``
file, UTF-8, the compact canonical JSON of :meth:`Instance.to_dict` (sorted keys,
no whitespace, shortest round-trip floats) followed by a single ``"\\n"``.
Equal instances therefore give byte-identical files.
"""

from __future__ import annotations

from pathlib import Path

from gcsplan.geometry.types import Instance

__all__ = ["save_instance", "load_instance", "load_dir", "instance_bytes"]


def instance_bytes(inst: Instance) -> bytes:
    """The exact bytes :func:`save_instance` writes for ``inst``."""
    return (inst.to_json() + "\n").encode("utf-8")


def save_instance(inst: Instance, path: str | Path) -> Path:
    """Write ``inst`` to ``path`` (parent directories are created). Returns the path."""
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_bytes(instance_bytes(inst))
    return p


def load_instance(path: str | Path) -> Instance:
    """Read one instance file (strict schema check via :meth:`Instance.from_json`)."""
    return Instance.from_json(Path(path).read_text(encoding="utf-8"))


def load_dir(directory: str | Path, pattern: str = "*.json") -> list[Instance]:
    """Load every ``*.json`` file in ``directory`` (not recursive), sorted by file name."""
    d = Path(directory)
    if not d.is_dir():
        raise NotADirectoryError(str(d))
    return [load_instance(p) for p in sorted(d.glob(pattern), key=lambda q: q.name)]
