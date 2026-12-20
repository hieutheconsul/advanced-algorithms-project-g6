import argparse
import matplotlib.pyplot as plt

from src.geometry import load_map
from src.visualization import plot_map
from src.visibility_graph import (
    build_visibility_graph,
    _astar
)


def visualize_visibility_graph(instance, output_path):
    # Step 1: Build graph
    points, adj = build_visibility_graph(instance)

    # Step 2: Find shortest path
    path = _astar(points, adj)
    # Step 3: Draw original map
    fig, ax = plot_map(instance)
    # Step 4: Draw visibility edges
    for i, neighbors in enumerate(adj):
        for j, weight in neighbors:
            if j <= i:
                continue
            x1, y1 = points[i]
            x2, y2 = points[j]
            ax.plot(
                [x1, x2],
                [y1, y2],
                color="lightblue",
                linewidth=0.8,
                alpha=0.5,
                zorder=1
            )

    # Step 5: Draw graph nodes
    for i, (x, y) in enumerate(points):
        ax.scatter(
            x,
            y,
            color="blue",
            s=25,
            zorder=3
        )
        ax.annotate(
            str(i),
            (x, y),
            xytext=(4, 4),
            textcoords="offset points",
            fontsize=8
        )

    # Step 6: Highlight shortest path
    if path:
        xs = [p[0] for p in path]
        ys = [p[1] for p in path]
        ax.plot(
            xs,
            ys,
            color="red",
            linewidth=2.5,
            label="A* Shortest Path",
            zorder=4
        )

    # Step 7: Show graph statistics
    n_nodes = len(points)
    n_edges = sum(
        len(neighbors) for neighbors in adj
    ) // 2
    ax.set_title(
        f"{instance['name']} | "
        f"Nodes: {n_nodes}, Edges: {n_edges}"
    )
    ax.legend()
    fig.savefig(
        output_path,
        dpi=200,
        bbox_inches="tight"
    )
    plt.close(fig)
    print(f"Saved: {output_path}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--map",
        default="instances/M01_simple.json"
    )
    parser.add_argument(
        "--output",
        default="results/figures/visibility_graph.png"
    )
    args = parser.parse_args()
    instance = load_map(args.map)
    visualize_visibility_graph(
        instance,
        args.output
    )