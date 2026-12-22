"""Reduced FPP Section VII-B reproduction (Small-Scale Safe-Box Scaling Study).

Reproduces from Marcucci et al. (2024), arXiv:2305.01072v2:
- 2D randomized safe-box grid generator (§VII-B) at reduced scale (K = 25, 100, 400).
- Offline Preprocessing (§III): box-overlap line graph + representative points (Eq. 6).
- Online Polygonal Phase (§IV): Dijkstra + iterative polygonal optimization (Eqs. 7-9).

Explicitly NOT reproduced:
- Smooth / Bézier phase (§V).
- Large-scale 3D quadrotor experiment (§VII-C).
- Commercial MIQP benchmarks (§VII-D) and extensions (§VIII).
- Lower-bound certificates (FPP is heuristic; lower bounds belong to GCS MICP).
"""

import csv
from pathlib import Path
from time import perf_counter
import numpy as np
import scipy.sparse as sp
from scipy.sparse.csgraph import connected_components
import matplotlib.pyplot as plt

from src.fpp import FPPPolygonalPlanner


def generate_scaling_instance(P: int, seed: int = 0):
    """Generate a P x P grid of elongated axis-aligned safe boxes (§VII-B)."""
    rng = np.random.default_rng(seed)
    L, U = [], []
    for i in range(1, P + 1):
        for j in range(1, P + 1):
            center = np.array([i, j], dtype=float)
            short_half = rng.uniform(0.0, 0.5)
            long_half = rng.uniform(0.0, 2.0)
            half = (
                np.array([long_half, short_half])
                if rng.random() < 0.5
                else np.array([short_half, long_half])
            )
            L.append(center - half)
            U.append(center + half)
    return (
        np.asarray(L, dtype=float),
        np.asarray(U, dtype=float),
        np.array([1.0, 1.0]),
        np.array([float(P), float(P)]),
    )


def find_feasible_instance(P: int, max_seeds: int = 100):
    """Find the first seed yielding a connected safe-box cover from (1,1) to (P,P)."""
    for seed in range(max_seeds):
        L, U, p_init, p_term = generate_scaling_instance(P, seed=seed)
        adj = np.all(
            np.maximum(L[:, None, :], L[None, :, :])
            <= np.minimum(U[:, None, :], U[None, :, :]),
            axis=2,
        )
        _, labels = connected_components(sp.csr_matrix(adj), directed=False)
        init_b = np.where(np.all((L <= p_init) & (p_init <= U), axis=1))[0]
        term_b = np.where(np.all((L <= p_term) & (p_term <= U), axis=1))[0]
        if len(init_b) and len(term_b) and (set(labels[init_b]) & set(labels[term_b])):
            return seed, L, U, p_init, p_term
    raise RuntimeError(f"No feasible instance found for P={P} within {max_seeds} seeds.")


def polyline_length(path) -> float:
    arr = np.asarray(path, dtype=float)
    if len(arr) < 2:
        return 0.0
    return float(np.sum(np.linalg.norm(np.diff(arr, axis=0), axis=1)))


def main():
    # Reduced scale: K = P^2 in {25, 100, 400} (add 40 for K=1600 if desired)
    grid_sizes = [5, 10, 20]
    paper_ref = {
        25: {"V": 38, "E": 127},
        100: {"V": 179, "E": 708},
        400: {"V": 804, "E": 3583},
    }
    rows = []

    print(
        f"{'K':>5} | {'Seed':>4} | {'|V| (Paper)':>12} | {'|E| (Paper)':>12} | "
        f"{'Len':>8} | {'Off(s)':>8} | {'On(s)':>8}"
    )
    print("-" * 74)

    for P in grid_sizes:
        K = P * P
        seed, L, U, p_init, p_term = find_feasible_instance(P)

        t0 = perf_counter()
        planner = FPPPolygonalPlanner(L, U, optimize_rep_points=True, maxiter_off=40)
        offline_time = perf_counter() - t0

        t1 = perf_counter()
        path = planner.plan(p_init, p_term)
        online_time = perf_counter() - t1

        path_len = polyline_length(path)
        ref = paper_ref.get(K, {"V": "-", "E": "-"})

        rows.append(
            {
                "P": P,
                "K_boxes": K,
                "seed": seed,
                "n_vertices": planner.n_V,
                "paper_vertices": ref["V"],
                "n_edges": planner.n_E,
                "paper_edges": ref["E"],
                "path_length": round(path_len, 4),
                "offline_time_s": round(offline_time, 5),
                "online_time_s": round(online_time, 5),
            }
        )
        print(
            f"{K:5d} | {seed:4d} | {planner.n_V:5d} ({str(ref['V']):>4}) | "
            f"{planner.n_E:5d} ({str(ref['E']):>4}) | "
            f"{path_len:8.3f} | {offline_time:8.4f} | {online_time:8.4f}"
        )

    # Save CSV to results/
    Path("results").mkdir(exist_ok=True)
    csv_path = Path("results/fpp_scaling.csv")
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    # Save log-log scaling plot to report/figures/
    Path("report/figures").mkdir(parents=True, exist_ok=True)
    fig_path = Path("report/figures/fpp_scaling.png")
    Ks = [r["K_boxes"] for r in rows]
    offs = [r["offline_time_s"] for r in rows]
    ons = [r["online_time_s"] for r in rows]

    fig, ax = plt.subplots(figsize=(6.5, 4.5))
    ax.loglog(Ks, offs, "o-", linewidth=2, label="Offline Preprocessing (§III)")
    ax.loglog(Ks, ons, "s-", linewidth=2, label="Online Polygonal Phase (§IV)")
    for r in rows:
        ax.annotate(
            f"K={r['K_boxes']}\n{r['online_time_s']*1000:.1f}ms",
            (r["K_boxes"], r["online_time_s"]),
            textcoords="offset points",
            xytext=(0, 8),
            ha="center",
            fontsize=8,
        )
    ax.set_xlabel("Number of Safe Boxes $K$")
    ax.set_ylabel("Computation Time (s)")
    ax.set_title("FPP Small-Scale Scaling Study (Polygonal Only, §VII-B)")
    ax.grid(True, which="both", linestyle="--", alpha=0.5)
    ax.legend()
    plt.tight_layout()
    plt.savefig(fig_path, dpi=150)

    print(f"\nSaved: {csv_path} and {fig_path}")


if __name__ == "__main__":
    main()