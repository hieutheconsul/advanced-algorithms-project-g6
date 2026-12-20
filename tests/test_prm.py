from src.geometry import load_map, free_segment
from src.prm_star import solve

def test_prm_determinism():
    m = load_map("instances/M01_simple.json")
    a = solve(m, seed=42)
    b = solve(m, seed=42)
    assert a["path"] == b["path"]
    if a["success"]:
        assert all(free_segment(m, x, y) for x, y in zip(a["path"], a["path"][1:]))
