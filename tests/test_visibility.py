from src.geometry import load_map, free_segment
from src.visibility_graph import solve

def test_visibility():
    m = load_map("instances/M01_simple.json")
    r = solve(m)
    assert r["success"]
    assert r["path"][0] == m["start"] and r["path"][-1] == m["goal"]
    assert all(free_segment(m, a, b) for a, b in zip(r["path"], r["path"][1:]))
    assert r["path_length"] > 16
