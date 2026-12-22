#!/usr/bin/env python3
"""Export/check the 30 shared axis-aligned rectangle JSON maps.

Runs from the repository root:
    python scripts/generate_benchmark30.py
    python scripts/generate_benchmark30.py --check

Uses Toàn's registered gcsplan instance family generators, then exports only
the FIVE keys accepted by the original team schema (instances/schema.json).
This is an input-format adapter, not a second geometry generator.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "src"))

from gcsplan.instances import generate  # noqa: E402
from gcsplan.instances.validate import check_instance  # noqa: E402
from src.geometry import validate_instance  # noqa: E402

FAMILIES = (("rect_simple", 1), ("rect_cluttered", 4), ("rect_narrow", 3))
SEEDS = tuple(range(1000, 1010))
KEYS = ("name", "bounds", "start", "goal", "obstacles")
DEFAULT_OUT = ROOT / "instances" / "benchmark30"


def expected_maps() -> dict[str, dict]:
    output: dict[str, dict] = {}
    for group, (family, size) in enumerate(FAMILIES):
        for i, seed in enumerate(SEEDS):
            inst = generate(family, size, seed)
            problems = check_instance(inst, require_gap=True, expect_feasible=True)
            if problems:
                raise ValueError(f"{inst.name}: " + "; ".join(problems))
            if len(inst.obstacles) != size or any(o.k != 4 for o in inst.obstacles):
                raise ValueError(f"{inst.name}: not all obstacles are rectangles")
            for o in inst.obstacles:
                v = o.vertices
                for j in range(4):
                    a, b = v[j], v[(j + 1) % 4]
                    if (a[0] == b[0]) == (a[1] == b[1]):
                        raise ValueError(f"{inst.name}: non-axis-aligned/zero-length edge")
            raw = inst.to_dict()
            document = {key: raw[key] for key in KEYS}
            validate_instance(document)  # original team geometry & schema
            label = family.removeprefix("rect_")
            filename = f"B{group * 10 + i + 1:02d}_{label}_s{seed}.json"
            output[filename] = document
    return output


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="verify committed files, write nothing")
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = parser.parse_args()
    expected = expected_maps()
    out = args.out

    if args.check:
        present = {p.name for p in out.glob("*.json")} if out.is_dir() else set()
        if present != set(expected):
            print(f"map filenames differ: missing={sorted(set(expected)-present)}, extra={sorted(present-set(expected))}")
            return 1
        for filename, document in expected.items():
            if json.loads((out / filename).read_text(encoding="utf-8")) != document:
                print(f"map differs from generator: {filename}")
                return 1
        print(f"PASS: {len(expected)} committed maps match the registered generator")
        return 0

    out.mkdir(parents=True, exist_ok=True)
    for filename, document in expected.items():
        (out / filename).write_text(
            json.dumps(document, sort_keys=True, indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
    print(f"Exported {len(expected)} shared JSON maps to {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
