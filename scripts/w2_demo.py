"""Three-method overlay demo (W2-T1).

One maze (8 x 8, seed 0) solved/visualised by:
  (1) the naive visibility graph + A*  -> exact shortest path, length L*;
  (2) the CDT convex decomposition      -> region outlines + region adjacency
      graph (centroid -> shared-facet midpoint -> centroid);
  (3) PRM* (n = 2000, rng seed 0)       -> roadmap + path, length L_prm.

Figure: 2 x 2 panels (VG, CDT, PRM*, overlay of all three).

Usage: python scripts/w2_demo.py [--out media/w2_demo.png]
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Polygon as MplPolygon  # noqa: E402

from gcsplan.decomp import decompose  # noqa: E402
from gcsplan.instances import generate  # noqa: E402
from gcsplan.prm import prm_star  # noqa: E402
from gcsplan.visgraph import build_visgraph_naive, shortest_path_naive  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUT = ROOT / "media" / "w2_demo.png"

C_VG = "#1f77b4"  # blue
C_CDT = "#2ca02c"  # green
C_PRM = "#ff7f0e"  # orange
C_ADJ = "#9467bd"  # purple (region adjacency graph)


def draw_instance(ax, inst) -> None:
    xmin, ymin, xmax, ymax = inst.bounds
    ax.add_patch(plt.Rectangle((xmin, ymin), xmax - xmin, ymax - ymin, fill=False, lw=1.0, color="0.3"))
    for o in inst.obstacles:
        ax.add_patch(MplPolygon(o.vertices, closed=True, facecolor="0.55", edgecolor="0.2", lw=0.6, zorder=2))
    pad = 0.03 * max(xmax - xmin, ymax - ymin)
    ax.set_xlim(xmin - pad, xmax + pad)
    ax.set_ylim(ymin - pad, ymax + pad)
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])


def draw_endpoints(ax, inst) -> None:
    ax.plot(*inst.start, "o", color="k", mfc="white", ms=8, mew=1.5, zorder=10)
    ax.plot(*inst.goal, "*", color="#d62728", ms=13, zorder=10)


def draw_vg(ax, vg, path, light: bool = False) -> None:
    if not light:
        segs = [vg.coords[[i, j]] for i, j in vg.edges()]
        ax.add_collection(LineCollection(segs, colors=C_VG, linewidths=0.3, alpha=0.25, zorder=1))
    if path is not None:
        ax.plot(path[:, 0], path[:, 1], "-", color=C_VG, lw=2.6, zorder=7)


def draw_cdt(ax, dec, light: bool = False) -> None:
    for r in dec.regions:
        ax.add_patch(
            MplPolygon(r.vertices, closed=True, fill=False, edgecolor=C_CDT, lw=0.5, alpha=0.35 if light else 0.7, zorder=3)
        )
    segs = []
    for e in dec.adjacency:
        ci, cj = dec.regions[e.i].centroid, dec.regions[e.j].centroid
        if e.facet is not None:
            m = e.facet.mean(axis=0)
            segs += [np.array([ci, m]), np.array([m, cj])]
        else:
            segs.append(np.array([ci, cj]))
    ax.add_collection(LineCollection(segs, colors=C_ADJ, linewidths=0.7, alpha=0.5 if light else 0.9, zorder=4))
    cents = np.array([r.centroid for r in dec.regions])
    ax.plot(cents[:, 0], cents[:, 1], ".", color=C_ADJ, ms=2.5 if light else 4, zorder=5)


def draw_prm(ax, res, light: bool = False) -> None:
    if len(res.edges):
        segs = res.coords[res.edges]
        ax.add_collection(LineCollection(segs, colors=C_PRM, linewidths=0.25, alpha=0.12 if light else 0.25, zorder=1))
    if res.path is not None:
        ax.plot(res.path[:, 0], res.path[:, 1], "--" if light else "-", color=C_PRM, lw=2.0, zorder=8)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = ap.parse_args()

    inst = generate("maze", 8, seed=0)

    vg = build_visgraph_naive(inst)
    L_star, vg_path, _ = shortest_path_naive(inst)
    dec = decompose(inst, kind="cdt")
    prm = prm_star(inst, n_samples=2000, rng=np.random.default_rng(0))
    L_prm = prm.length

    print(f"L*        = {L_star:.6f}")
    print(f"L_prm     = {L_prm:.6f}")
    print(f"n_regions = {dec.n_regions}")
    if math.isfinite(L_star) and math.isfinite(L_prm):
        print(f"L_prm/L*  = {L_prm / L_star:.4f}")

    fig, axes = plt.subplots(2, 2, figsize=(12, 13))
    (a1, a2), (a3, a4) = axes

    draw_instance(a1, inst)
    draw_vg(a1, vg, vg_path)
    draw_endpoints(a1, inst)
    a1.set_title(f"(1) Naive visibility graph + A*  ({vg.n_edges} edges)")

    draw_instance(a2, inst)
    draw_cdt(a2, dec)
    draw_endpoints(a2, inst)
    a2.set_title(f"(2) CDT regions + adjacency graph  ({dec.n_regions} regions, {len(dec.adjacency)} adj.)")

    draw_instance(a3, inst)
    draw_prm(a3, prm)
    draw_endpoints(a3, inst)
    a3.set_title(f"(3) PRM*  (n = 2000, {len(prm.edges)} roadmap edges)")

    draw_instance(a4, inst)
    draw_prm(a4, prm, light=True)
    draw_cdt(a4, dec, light=True)
    draw_vg(a4, vg, vg_path, light=True)
    draw_endpoints(a4, inst)
    a4.set_title("(4) Overlay of all three")

    handles = [
        Line2D([], [], color=C_VG, lw=2.6, label=f"VG shortest path, L* = {L_star:.4f}"),
        Line2D([], [], color=C_PRM, lw=2.0, label=f"PRM* path, L_prm = {L_prm:.4f}"),
        Line2D([], [], color=C_PRM, lw=0.8, alpha=0.5, label="PRM* roadmap"),
        Line2D([], [], color=C_CDT, lw=0.8, label=f"CDT region outlines ({dec.n_regions} regions)"),
        Line2D([], [], color=C_ADJ, lw=0.8, marker=".", label="CDT adjacency (centroid-facet midpoint)"),
        Line2D([], [], color=C_VG, lw=0.8, alpha=0.5, label="VG edges"),
        Line2D([], [], ls="", marker="o", color="k", mfc="white", label="start"),
        Line2D([], [], ls="", marker="*", color="#d62728", ms=11, label="goal"),
    ]
    fig.legend(handles=handles, loc="lower center", ncol=4, frameon=False, fontsize=10)
    fig.suptitle("W2 demo: maze 8x8, seed 0 — three methods", fontsize=14)
    fig.tight_layout(rect=(0, 0.06, 1, 0.97), h_pad=2.5)

    args.out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.out, dpi=150)
    print(f"saved {args.out}")


if __name__ == "__main__":
    main()
