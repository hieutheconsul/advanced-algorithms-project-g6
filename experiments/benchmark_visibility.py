import csv
import statistics
from pathlib import Path
from src.geometry import load_map
from src.visibility_graph import solve

maps = ["M01_simple", "M02_cluttered", "M03_narrow_passage", "M04_complex_maze"]
raw_results = []
results = []
n_runs = 30

for name in maps:
    instance = load_map(f"instances/{name}.json")
    runs = [solve(instance) for _ in range(n_runs)]
    assert all(r["success"] for r in runs), f"Failed to find path on {name}"

    lengths = [r["path_length"] for r in runs]
    assert max(lengths) - min(lengths) < 1e-8

    for i, r in enumerate(runs):
        raw_results.append({
            "map": name,
            "run": i + 1,
            "n_nodes": r["n_nodes"],
            "n_edges": r["n_edges"],
            "path_length": r["path_length"],
            "build_time_ms": r["offline_time"] * 1000,
            "search_time_ms": r["online_time"] * 1000,
            "total_time_ms": r["total_time"] * 1000
        })

    build_times = [r["offline_time"] * 1000 for r in runs]
    search_times = [r["online_time"] * 1000 for r in runs]
    total_times = [r["total_time"] * 1000 for r in runs]

    def get_stats(values):
        q1, _, q3 = statistics.quantiles(values, n=4, method="inclusive")
        return statistics.median(values), q1, q3, q3 - q1

    build_med, build_q1, build_q3, build_iqr = get_stats(build_times)
    search_med, search_q1, search_q3, search_iqr = get_stats(search_times)
    total_med, total_q1, total_q3, total_iqr = get_stats(total_times)

    row = {
        "map": name,
        "n_nodes": runs[0]["n_nodes"],
        "n_edges": runs[0]["n_edges"],
        "path_length": runs[0]["path_length"],
        "build_median_ms": build_med,
        "build_q1_ms": build_q1,
        "build_q3_ms": build_q3,
        "build_iqr_ms": build_iqr,
        "search_median_ms": search_med,
        "search_q1_ms": search_q1,
        "search_q3_ms": search_q3,
        "search_iqr_ms": search_iqr,
        "total_median_ms": total_med,
        "total_q1_ms": total_q1,
        "total_q3_ms": total_q3,
        "total_iqr_ms": total_iqr
    }
    results.append(row)
    print(name, row)

Path("results").mkdir(exist_ok=True)

with open("results/visibility_raw.csv", "w", newline="") as f:
    writer = csv.DictWriter(f, fieldnames=raw_results[0].keys())
    writer.writeheader()
    writer.writerows(raw_results)

with open("results/visibility_summary.csv", "w", newline="") as f:
    writer = csv.DictWriter(f, fieldnames=results[0].keys())
    writer.writeheader()
    writer.writerows(results)