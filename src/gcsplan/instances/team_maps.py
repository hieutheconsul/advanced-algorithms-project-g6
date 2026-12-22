"""The team's four shared maps M01–M04 (from advanced-algorithms-project-g6, `instances/`).

The JSON files are copied unchanged into ``instances/team/``; their format is
``{name, bounds, start, goal, obstacles}``, which maps directly onto :class:`Instance`.
"""
from __future__ import annotations

import json
from pathlib import Path

from gcsplan.geometry.types import Instance

TEAM_DIR = Path(__file__).with_name("team")
TEAM_NAMES = ("M01_simple", "M02_cluttered", "M03_narrow_passage", "M04_complex_maze")


def team_path(name: str) -> Path:
    if name not in TEAM_NAMES:
        raise KeyError(f"unknown team map {name!r}; known: {list(TEAM_NAMES)}")
    return TEAM_DIR / f"{name}.json"


def load_team(name: str) -> Instance:
    """Load a team map as an :class:`Instance` (family ``team``)."""
    d = json.loads(team_path(name).read_text(encoding="utf-8"))
    return Instance(bounds=tuple(float(v) for v in d["bounds"]),
                    obstacles=tuple(d["obstacles"]),
                    start=d["start"], goal=d["goal"],
                    family="team", seed=None, name=d.get("name", name),
                    meta={"source": "advanced-algorithms-project-g6/instances", "feasible": True})
