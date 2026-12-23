"""Report figures for GCS and PRM* on one map, in the style of experiments/visualize_visibility.py.

    python -m experiments.visualize_gcs_prm     # writes report/figures/M04_gcs.png and M04_prm_star.png

PRM* is drawn with few samples so that the roadmap stays readable; the benchmark uses about 10,000.
"""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import LineCollection, PolyCollection

from gcsplan.decomp import decompose
from gcsplan.gcs import solve_gcs
from gcsplan.gcs.map_api import CONFIG
from gcsplan.prm import prm_star
from gcsplan.prm.map_api import instance_from_map
from src.geometry import free_segment, length, load_map
from src.visualization import plot_map


def finish(m, fig, ax, path, title, label, out):
    """Validate and draw the path, then save the figure."""
    path = [[float(x), float(y)] for x, y in path]
    if not all(free_segment(m, a, b) for a, b in zip(path, path[1:])):
        raise ValueError("Refusing to plot an invalid colliding path")
    ax.plot(*zip(*path), color="red", linewidth=2.5, label=label, zorder=4)
    ax.set_title(f"{title}, Path length: {length(path):.2f}")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.07), ncol=3)
    fig.savefig(out, dpi=200, bbox_inches="tight")
    plt.close(fig)
    print(f"Saved: {out}")


def draw_gcs(m, seed, out):
    inst = instance_from_map(m)
    r = solve_gcs(inst, seed=seed, **CONFIG)
    regions = decompose(inst, kind=CONFIG["kind"]).regions  # deterministic: same ids as in solve_gcs
    used = set(r["regions"])
    fig, ax = plot_map(m)
    for on_path, face, label in ((False, "white", "Triangle"), (True, "#cfe8f3", "Triangle on the chosen sequence")):
        ax.add_collection(PolyCollection([t.vertices for i, t in enumerate(regions) if (i in used) == on_path],
                                         facecolors=face, edgecolors="#5b9bb5", linewidths=0.8, zorder=0.5, label=label))
    finish(m, fig, ax, r["path"], f"{m['name']} | Triangles: {len(regions)}", "GCS path", out)


def draw_prm(m, seed, n_samples, out):
    r = prm_star(instance_from_map(m), n_samples, np.random.default_rng(seed))
    if not r.found:
        raise SystemExit(f"PRM* found no path with {n_samples} samples and seed {seed}")
    fig, ax = plot_map(m)
    ax.add_collection(LineCollection(r.coords[r.edges], colors="#8fc1d9", linewidths=0.5, alpha=0.6, zorder=0.5,
                                     label="Roadmap edge"))
    ax.scatter(*r.coords[:n_samples].T, color="blue", s=6, zorder=3, label="Sample")
    finish(m, fig, ax, r.path, f"{m['name']} | Samples: {n_samples}, Edges: {len(r.edges)}", "PRM* path", out)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--map", default="instances/M04_complex_maze.json")
    parser.add_argument("--samples", type=int, default=400, help="number of PRM* samples to draw")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--output-dir", default="report/figures")
    args = parser.parse_args()
    instance = load_map(args.map)
    prefix = Path(args.output_dir) / instance["name"].split("_")[0]
    prefix.parent.mkdir(parents=True, exist_ok=True)
    draw_gcs(instance, args.seed, f"{prefix}_gcs.png")
    draw_prm(instance, args.seed, args.samples, f"{prefix}_prm_star.png")
