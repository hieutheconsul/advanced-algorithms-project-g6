#!/usr/bin/env python
"""Run an experiment config: one JSON line per run on stdout (W2-C6).

Usage::

    .venv/bin/python experiments/run.py experiments/configs/smoke.yaml
    .venv/bin/python experiments/run.py experiments/configs/smoke.yaml --dry-run
    .venv/bin/python experiments/run.py CONFIG --out results/x.jsonl --timeout 30 --fail-on-error

The logic lives in :mod:`gcsplan.experiments.runner`; methods are registered in
:mod:`gcsplan.methods`.
"""

import sys
from pathlib import Path

_SRC = Path(__file__).resolve().parents[1] / "src"
if str(_SRC) not in sys.path:
    sys.path.insert(0, str(_SRC))

from gcsplan.experiments.runner import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
