"""WP4 protocol, pairing, and small-sample comparison checks."""
from analysis.prm_gamma import comparisons, exact_sign_test, holm, ordered_gammas, read_config, summaries


def test_predeclared_protocol_and_rotated_pairing():
    config = read_config()
    assert config["maps"] == ["M01_simple", "M02_cluttered", "M03_narrow_passage"]
    assert config["seed_count"] == 50
    assert ordered_gammas(config["gamma_factors"], 1000, 1000) == [1.0, 1.1, 1.5]
    assert ordered_gammas(config["gamma_factors"], 1001, 1000) == [1.1, 1.5, 1.0]


def test_sign_test_ties_and_holm():
    result = exact_sign_test([1.0, 0.0, -2.0])
    assert result["n_nonzero"] == 2 and result["wins"] == 1 and result["losses"] == 1
    assert result["p"] == 1.0 and result["effect"] == 0.0
    assert exact_sign_test([0, 0])["p"] == 1.0
    assert holm([0.01, 0.03, 0.04]) == [0.03, 0.06, 0.06]


def test_failures_stay_in_success_denominator_and_gap_missing():
    config = {"maps": ["M01_simple"], "gamma_factors": [1.0, 1.1, 1.5]}
    rows = []
    for gamma in config["gamma_factors"]:
        rows.extend([{"map": "M01_simple", "gamma_factor": gamma, "success": True,
                      "status": "ok", "gap_to_vg_pct": 2.0, "path_length": 10.0},
                     {"map": "M01_simple", "gamma_factor": gamma, "success": False,
                      "status": "timeout", "gap_to_vg_pct": None, "path_length": None}])
    summary = summaries(rows, config)
    assert all(row["runs"] == 2 and row["success_rate"] == 0.5 and row["timeouts"] == 1 for row in summary)
    assert all(row["gap_to_vg_pct_median"] == 2.0 for row in summary)
    assert all(row["p_holm"] == 1.0 for row in comparisons(summary, config))
