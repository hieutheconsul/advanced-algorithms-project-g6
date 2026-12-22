"""Regenerate the hand-made trap maps in src/gcsplan/instances/traps/ (W2-C3).

Usage: python scripts/make_traps.py
"""

from __future__ import annotations

from gcsplan.instances.io import save_instance
from gcsplan.instances.trap_maps import BUILDERS, trap_path
from gcsplan.instances.validate import check_instance


def main() -> None:
    for name, build in sorted(BUILDERS.items()):
        inst = build()
        errs = check_instance(inst)
        if errs:
            raise SystemExit(f"{name}: invalid: {errs}")
        print("wrote", save_instance(inst, trap_path(name)))


if __name__ == "__main__":
    main()
