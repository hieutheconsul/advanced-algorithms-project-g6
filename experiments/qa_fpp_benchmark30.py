import csv
import glob
import json
import os
import numpy as np

from src.geometry import free_segment
from src.visibility_graph import solve as solve_vg
from src.fpp import solve as solve_fpp


def compute_path_length(path):
    pts = np.asarray(path, dtype=float)
    if len(pts) < 2:
        return float("nan")
    return float(np.sum(np.linalg.norm(np.diff(pts, axis=0), axis=1)))


def is_axis_aligned_polygon(poly, tol=1e-6):
    pts = np.asarray(poly, dtype=float)
    n = len(pts)
    for i in range(n):
        dx = abs(pts[(i + 1) % n, 0] - pts[i, 0])
        dy = abs(pts[(i + 1) % n, 1] - pts[i, 1])
        if dx > tol and dy > tol:
            return False
    return True


def point_in_any_aabb(pt, obstacles, tol=1e-9):
    x, y = pt
    for poly in obstacles:
        arr = np.asarray(poly, dtype=float)
        x0, y0 = arr.min(axis=0)
        x1, y1 = arr.max(axis=0)
        if (x0 - tol) < x < (x1 + tol) and (y0 - tol) < y < (y1 + tol):
            return True
    return False


def check_path_valid(path, map_data, tol=1e-5):
    if not path or len(path) < 2:
        return False, "empty_path"
    start = np.asarray(map_data["start"], dtype=float)
    goal = np.asarray(map_data["goal"], dtype=float)
    p0 = np.asarray(path[0], dtype=float)
    p1 = np.asarray(path[-1], dtype=float)
    if np.linalg.norm(p0 - start) > tol:
        return False, "start_mismatch"
    if np.linalg.norm(p1 - goal) > tol:
        return False, "goal_mismatch"

    xmin, ymin, xmax, ymax = map_data["bounds"]
    for pt in path:
        if not (xmin - tol <= pt[0] <= xmax + tol and ymin - tol <= pt[1] <= ymax + tol):
            return False, "out_of_bounds"
    for i in range(len(path) - 1):
        if not free_segment(map_data, path[i], path[i + 1]):
            return False, f"collision_seg_{i}"
    return True, "ok"


def diagnose_failure(map_data, fpp_status):
    if str(fpp_status).startswith("err:"):
        return fpp_status
    obs = map_data.get("obstacles", [])
    s_in = point_in_any_aabb(map_data["start"], obs)
    g_in = point_in_any_aabb(map_data["goal"], obs)
    if s_in or g_in:
        return "start_or_goal_in_aabb"
    return "corridor_blocked_by_aabb"


def main():
    map_files = sorted(glob.glob("instances/benchmark30/B*.json"))
    if not map_files:
        print("Không tìm thấy file nào trong instances/benchmark30/B*.json")
        return

    os.makedirs("results", exist_ok=True)
    rows = []

    header = (
        f"{'Map':<28} | {'AA':<2} | {'!AA':<3} | {'VG':<3} | {'FPP':<8} | "
        f"{'Valid':<5} | {'FInf':<4} | {'Gap(%)':<7} | {'Box':<4} | {'Off':<6} | {'On':<5} | {'Reason'}"
    )
    print(header)
    print("-" * (len(header) + 18))

    for path_file in map_files:
        with open(path_file, "r", encoding="utf-8") as f:
            map_data = json.load(f)

        name = os.path.basename(path_file).replace(".json", "")
        cat = "simple" if "simple" in name else ("cluttered" if "cluttered" in name else "narrow")
        obstacles = map_data.get("obstacles", [])
        non_aa_cnt = sum(1 for obs in obstacles if not is_axis_aligned_polygon(obs))
        all_aa = (non_aa_cnt == 0)

        vg_res = solve_vg(map_data)
        try:
            fpp_res = solve_fpp(map_data)
        except Exception as e:
            fpp_res = {
                "status": f"err:{type(e).__name__}",
                "path": [],
                "offline_time": 0.0,
                "online_time": 0.0,
                "n_regions": 0,
            }

        vg_ok = vg_res.get("status") == "ok"
        fpp_ok = fpp_res.get("status") == "ok"

        if fpp_ok:
            valid, valid_note = check_path_valid(fpp_res.get("path", []), map_data)
        else:
            valid, valid_note = False, diagnose_failure(map_data, fpp_res.get("status"))

        false_inf = vg_ok and (not fpp_ok)

        vg_len = vg_res.get("path_length") or (compute_path_length(vg_res["path"]) if vg_ok else float("nan"))
        fpp_len = fpp_res.get("path_length") or (compute_path_length(fpp_res["path"]) if fpp_ok else float("nan"))
        gap = ((fpp_len - vg_len) / vg_len * 100.0) if (vg_ok and fpp_ok and vg_len > 0) else float("nan")

        off_ms = fpp_res.get("offline_time", 0.0) * 1000.0
        on_ms = fpp_res.get("online_time", 0.0) * 1000.0
        tot_ms = off_ms + on_ms
        n_boxes = fpp_res.get("n_regions", 0)

        gap_str = f"{gap:6.2f}" if not np.isnan(gap) else "   N/A"
        print(
            f"{name:<28} | {'Y' if all_aa else 'N':<2} | {non_aa_cnt:<3} | "
            f"{'ok' if vg_ok else 'no':<3} | {fpp_res.get('status','?'):<8} | "
            f"{str(valid):<5} | {'YES' if false_inf else 'no':<4} | {gap_str:<7} | "
            f"{n_boxes:<4} | {off_ms:6.1f} | {on_ms:5.1f} | {valid_note}"
        )

        rows.append({
            "map": name,
            "category": cat,
            "axis_aligned": all_aa,
            "n_obstacles": len(obstacles),
            "n_non_aa_obstacles": non_aa_cnt,
            "vg_status": vg_res.get("status"),
            "fpp_status": fpp_res.get("status"),
            "path_valid": valid,
            "false_infeasibility": false_inf,
            "diagnostic": valid_note,
            "vg_length": vg_len,
            "fpp_length": fpp_len,
            "optimality_gap_pct": gap,
            "n_boxes": n_boxes,
            "offline_ms": off_ms,
            "online_ms": on_ms,
            "total_ms": tot_ms,
        })

    out_csv = "results/fpp_benchmark30_qa.csv"
    with open(out_csv, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)

    def summarize(label, subset):
        n = len(subset)
        if n == 0:
            return
        ok = sum(1 for r in subset if r["fpp_status"] == "ok")
        val = sum(1 for r in subset if r["path_valid"])
        fi = sum(1 for r in subset if r["false_infeasibility"])
        gaps = [r["optimality_gap_pct"] for r in subset if not np.isnan(r["optimality_gap_pct"])]
        offs = [r["offline_ms"] for r in subset if r["fpp_status"] == "ok"]
        ons = [r["online_ms"] for r in subset if r["fpp_status"] == "ok"]
        g_str = f"med={np.median(gaps):.2f}%, max={np.max(gaps):.2f}%" if gaps else "N/A"
        t_str = f"off_med={np.median(offs):.1f}ms, on_med={np.median(ons):.1f}ms" if offs else "N/A"
        print(f"{label:<16} | n={n:<2} | OK={ok}/{n} | Valid={val}/{ok} | FalseInf={fi} | Gap: {g_str} | {t_str}")

    print("\n=== SUMMARY BY CATEGORY ===")
    for c in ["simple", "cluttered", "narrow"]:
        summarize(c, [r for r in rows if r["category"] == c])

    print("\n=== SUMMARY BY GEOMETRY ===")
    summarize("Axis-Aligned", [r for r in rows if r["axis_aligned"]])
    summarize("Non-Axis-Aligned", [r for r in rows if not r["axis_aligned"]])
    summarize("ALL 30 MAPS", rows)
    print(f"\nSaved detailed QA CSV to: {out_csv}")


if __name__ == "__main__":
    main()