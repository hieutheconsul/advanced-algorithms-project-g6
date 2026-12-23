"""Run a single map/method and print validated JSON result (team single-run script; the common runner is experiments/run.py)."""
import argparse
import json
from src.geometry import load_map, free_segment, length
from src import visibility_graph, fpp
from gcsplan.gcs import solve_map as gcs_solve  # GCS, same configuration as the 30-map benchmark
from gcsplan.prm import solve_map as prm_star_solve  # PRM* from gcsplan (replaces the old src/prm_star.py)

ALGORITHMS = {
    "visibility": visibility_graph.solve,
    "prm_star": prm_star_solve,
    "fpp": fpp.solve,
    "gcs": gcs_solve,
}

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--map", default="instances/M01_simple.json")
    parser.add_argument("--method", choices=ALGORITHMS.keys(), default="visibility")
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()
    instance = load_map(args.map)
    result = ALGORITHMS[args.method](instance, seed=args.seed)
    if result["success"]:
        path = result["path"]
        assert path[0] == instance["start"] and path[-1] == instance["goal"], "invalid endpoints"
        assert all(free_segment(instance, a, b) for a, b in zip(path, path[1:])), "invalid path"
        assert abs(length(path)-result["path_length"]) < 1e-8, "invalid path length"
    print(json.dumps({"map": instance["name"], "method": args.method, **result}, ensure_ascii=False, indent=2))

if __name__ == "__main__":
    main()
