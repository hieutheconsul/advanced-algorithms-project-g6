"""Generate clear PNG previews of maps and algorithm paths.

Usage:
    python -m src.visualization --all
    python -m src.visualization --map instances/M04_complex_maze.json
    python -m src.visualization --map instances/M01_simple.json --method visibility
"""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as PolygonPatch

from src.geometry import load_map, free_segment, length

def plot_map(instance, path=None, save_to=None, title=None):
    """Return (fig, ax); optionally draw and save collision-free path."""
    fig, ax = plt.subplots(figsize=(7, 7))
    xmin, ymin, xmax, ymax = instance["bounds"]
    for poly in instance["obstacles"]:
        ax.add_patch(PolygonPatch(poly, closed=True, facecolor="#79899a",
                                 edgecolor="#253442", linewidth=1.1, alpha=0.85))
    sx, sy = instance["start"]
    gx, gy = instance["goal"]
    ax.scatter([sx], [sy], marker="o", c=["#217346"], s=75, zorder=5, label="Start")
    ax.scatter([gx], [gy], marker="*", c=["#c43c39"], s=150, zorder=5, label="Goal")
    if path is not None:
        if not path or path[0] != instance["start"] or path[-1] != instance["goal"]:
            raise ValueError("Path must start at start, end at goal, and be nonempty")
        if not all(free_segment(instance, a, b) for a, b in zip(path, path[1:])):
            raise ValueError("Refusing to plot an invalid colliding path")
        ax.plot([p[0] for p in path], [p[1] for p in path],
                color="#e59b2c", linewidth=2.3, marker=".", markersize=6,
                label=f"Path (L={length(path):.2f})", zorder=4)
    ax.set_xlim(xmin, xmax)
    ax.set_ylim(ymin, ymax)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("x")
    ax.set_ylabel("y")
    ax.set_title(title or instance["name"])
    ax.grid(alpha=0.15)
    ax.legend(loc="best")
    fig.tight_layout()
    if save_to is not None:
        dst = Path(save_to)
        dst.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(dst, dpi=160)
    return fig, ax

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--map", default=None, help="Input JSON map")
    parser.add_argument("--all", action="store_true", help="Render all M01-M04")
    parser.add_argument("--method", choices=("none", "visibility", "prm_star"),
                        default="none", help="Optionally overlay a baseline path")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--output-dir", default="results/figures")
    args = parser.parse_args()
    if not args.all and not args.map:
        parser.error("Pass --all or --map PATH")
    files = sorted(Path("instances").glob("M??_*.json")) if args.all else [Path(args.map)]
    for filename in files:
        instance = load_map(filename)
        path = None
        if args.method == "visibility":
            from src.visibility_graph import solve
            result = solve(instance)
            path = result["path"] if result["success"] else None
        elif args.method == "prm_star":
            from gcsplan.prm import solve_map as solve  # PRM* from gcsplan
            result = solve(instance, seed=args.seed)
            path = result["path"] if result["success"] else None
        suffix = "_map" if args.method == "none" else "_" + args.method
        out = Path(args.output_dir) / f"{instance['name']}{suffix}.png"
        fig, _ = plot_map(instance, path=path, save_to=out)
        plt.close(fig)
        print(f"Saved {out}")

if __name__ == "__main__":
    main()
