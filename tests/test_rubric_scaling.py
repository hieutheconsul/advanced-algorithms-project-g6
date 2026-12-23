"""Targeted WP5 geometry, fit, and active-method checks."""
import json

from analysis.rubric_scaling import CONFIG, METHODS, fit_loglog, make_map, run_method


def test_nested_map_sizes_and_vertices():
    cfg = json.loads(CONFIG.read_text())
    earlier = []
    for count in cfg["obstacle_counts"]:
        map_data = make_map(count, 2100, cfg)
        assert len(map_data["obstacles"]) == count
        assert sum(map(len, map_data["obstacles"])) == 4*count
        assert map_data["obstacles"][:len(earlier)] == earlier
        earlier = map_data["obstacles"]


def test_loglog_fit_requires_three_points_and_recovers_power():
    assert fit_loglog([(1, 1), (2, 4)])["slope"] is None
    fit = fit_loglog([(2, 4), (4, 16), (8, 64)])
    assert abs(fit["slope"] - 2) < 1e-12
    assert abs(fit["r2"] - 1) < 1e-12


def test_active_methods_return_valid_paths_on_small_control_map():
    cfg = json.loads(CONFIG.read_text())
    map_data = make_map(1, 2100, cfg)
    for method in METHODS:
        result = run_method(method, map_data, cfg, sample_count=100 if method == "prm" else None)
        assert result["status"] == "ok", (method, result)
        assert result["path_length"] > 0
        assert result["total_wall_s"] > 0
