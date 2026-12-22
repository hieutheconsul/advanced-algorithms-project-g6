"""Instance gallery (W2-C8): one seeded example per family, 2 x 2 panels.

Usage: python scripts/gallery.py [--out report/figures/instances_gallery.png]
"""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Polygon as MplPolygon  # noqa: E402

from gcsplan.instances import generate, load_trap  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUT = ROOT / "report" / "figures" / "instances_gallery.png"

# Tuning seeds only (0-99), Plan §2.4.
PANELS = [
    ("Random convex (n = 60, seed 1)", lambda: generate("random_convex", 60, 1)),
    ("Random non-convex (n = 80, seed 2)", lambda: generate("random_nonconvex", 80, 2)),
    ("Maze (12 x 12, seed 3)", lambda: generate("maze", 12, 3)),
    ("Trap: spiral", lambda: load_trap("spiral")),
]


def draw(ax, inst, title: str) -> None:
    xmin, ymin, xmax, ymax = inst.bounds
    ax.add_patch(plt.Rectangle((xmin, ymin), xmax - xmin, ymax - ymin, fill=False, lw=1.0, color="0.3"))
    for o in inst.obstacles:
        ax.add_patch(MplPolygon(o.vertices, closed=True, facecolor="0.55", edgecolor="0.2", lw=0.6))
    ax.plot(*inst.start, "o", color="#1f77b4", ms=7, label="start")
    ax.plot(*inst.goal, "*", color="#d62728", ms=11, label="goal")
    pad = 0.02 * max(xmax - xmin, ymax - ymin)
    ax.set_xlim(xmin - pad, xmax + pad)
    ax.set_ylim(ymin - pad, ymax + pad)
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    for s in ax.spines.values():
        s.set_visible(False)
    ax.set_title(f"{title}\nobstacles = {inst.n_obstacles}, vertices = {inst.n_vertices}", fontsize=9)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = ap.parse_args()
    fig, axes = plt.subplots(2, 2, figsize=(8, 8))
    for ax, (title, make) in zip(axes.ravel(), PANELS):
        draw(ax, make(), title)
    axes[0, 0].legend(loc="upper left", fontsize=7, framealpha=0.9)
    fig.tight_layout()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.out, dpi=150, metadata={"Software": None})
    plt.close(fig)
    print("wrote", args.out)


if __name__ == "__main__":
    main()
