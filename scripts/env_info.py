"""Print the run environment (gcsplan.envinfo.collect()) as JSON.

Usage:
    python scripts/env_info.py [--out PATH]
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

try:
    from gcsplan.envinfo import collect
except ImportError:  # running from a checkout without `pip install -e .`
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
    from gcsplan.envinfo import collect


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, help="also write the JSON to this file")
    args = parser.parse_args(argv)

    text = json.dumps(collect(), sort_keys=True, indent=2)
    print(text)
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(text + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
