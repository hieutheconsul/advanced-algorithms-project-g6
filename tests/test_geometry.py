from src.geometry import load_map, free_segment, length

def test_geometry():
    m = load_map("instances/M01_simple.json")
    assert not free_segment(m, m["start"], m["goal"])
    assert free_segment(m, (1, 1), (2, 2))
    assert length([[0, 0], [3, 4]]) == 5
