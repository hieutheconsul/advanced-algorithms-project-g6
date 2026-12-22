"""Tests for analysis/repro.py (W5-B4/B5/B6/C7): maze_loops family, plugin methods, summaries, table, figure."""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from gcsplan.decomp import decompose  # noqa: E402
from gcsplan.experiments.common import build_instance  # noqa: E402
from gcsplan.instances import generate  # noqa: E402
from gcsplan.instances import FAMILIES  # noqa: E402
from gcsplan.methods import available_methods  # noqa: E402

repro = None


@pytest.fixture(autouse=True, scope="module")
def _plugin():
    """Import the plugin only while this module's tests run, and take the ``maze_loops``
    family out of the shared registry afterwards (test_instances checks its exact keys)."""
    global repro
    import analysis.repro as mod

    mod.register()
    repro = mod
    yield
    FAMILIES.pop("maze_loops", None)


def test_registration():
    assert {"repro_tightness", "repro_box_scaling"} <= set(available_methods())
    inst = build_instance({"family": "maze_loops", "size": 6, "seed": 4})
    assert inst.family == "maze_loops"


def test_n_remove_default_matches_paper_density():
    assert repro.n_remove_default(50) == 100
    assert repro.n_remove_default(1) == 0
    assert 0 < repro.n_remove_default(10) < 100


def test_maze_loops_deterministic_and_has_loops():
    a = generate("maze_loops", 12, 3)
    b = generate("maze_loops", 12, 3)
    assert a.canonical_hash() == b.canonical_hash()
    assert a.params["n_remove"] == repro.n_remove_default(12)
    # the perfect maze's region graph is a tree; removing walls creates cycles
    tree = decompose(generate("maze", 12, 3), kind="hm")
    assert len(tree.adjacency) == tree.n_regions - 1
    loopy = decompose(a, kind="hm")
    assert len(loopy.adjacency) >= loopy.n_regions
    none_removed = generate("maze_loops", 12, 3, n_remove=0)
    assert none_removed.params["n_remove"] == 0


def test_repro_tightness_small_map():
    inst = generate("random_convex", 20, 0)
    m = repro.repro_tightness(inst, {"kind": "hm", "time_limit_s": 60}, None)
    assert m["micp_status"] == "optimal"
    assert m["lb_off"] <= m["lb_on"] + 1e-6 * m["opt"] <= m["opt"] * (1 + 1e-5)
    assert -1e-6 <= m["gap_on"] <= m["gap_off"] + 1e-6
    with pytest.raises(TypeError):
        repro.repro_tightness(inst, {"bogus": 1}, None)


def test_repro_box_scaling_small_maze():
    inst = generate("maze_loops", 6, 0)
    m = repro.repro_box_scaling(inst, {"cells_per_unit": 3}, None)
    assert m["n_cells"] == 18 and m["n_boxes"] > 0
    assert m["relax_status"] in ("optimal", "optimal_inaccurate")
    assert m["fpp_status"] == "found"
    assert m["fpp_length"] >= m["lb"] * (1 - 1e-6)
    assert m["relax_time_s"] >= m["relax_solve_time_s"] >= 0


# ----------------------------------------------------------------------------- summaries


def _row(method, metrics, *, fam="maze_loops", size=50, seed=4, params=None, h="h4", status="ok", rid=None):
    return {"run_id": rid or f"{method}-{fam}-{seed}-{json.dumps(params, sort_keys=True)}", "method": method,
            "family": fam, "size": size, "instance_seed": seed, "instance_hash": h, "params": params or {},
            "status": status, "metrics": metrics}


def test_maze_summary_and_delta_opt():
    rows = [
        _row("vg_sweep", {"found": True, "length": 100.0, "method_wall_s": 2.0}),
        _row("gcs", {"feasible": True, "length": 101.0, "lb": 100.0, "gap_relax": 0.01, "n_regions": 10},
             params={"kind": "cdt"}),
        _row("gcs", {"feasible": True, "length": 110.0, "lb": 109.0, "gap_relax": 1 / 109, "n_regions": 7},
             params={"kind": "boxes", "decomp_kw": {"n_cells": 150}}),
        _row("gcs", {}, params={"kind": "hm"}, status="timeout"),
    ]
    s = repro.maze_summary(rows)
    g = {x["cover"]: x for x in s["groups"]}
    assert set(g) == {"cdt", "boxes/3", "hm"}
    assert g["cdt"]["delta_opt_median"] == pytest.approx(0.01)
    assert g["boxes/3"]["delta_opt_median"] == pytest.approx(0.10)
    assert g["hm"]["n_ok"] == 0 and g["hm"]["delta_relax_median"] is None
    assert g["cdt"]["seed4"]["L_star"] == 100.0


def test_tightness_summary_censoring_and_fractions():
    rows = []
    for i, (on, off) in enumerate([(0.0, 0.01), (1e-9, 0.02), (0.05, 0.06), (0.0, 0.0)]):
        rows.append(_row("repro_tightness", {"micp_status": "optimal", "gap_on": on, "gap_off": off, "n_regions": 10},
                         params={"kind": "cdt" if i % 2 else "hm"}, seed=i, rid=f"t{i}"))
    rows.append(_row("repro_tightness", {"micp_status": "time_limit", "gap_on": None, "gap_off": None},
                     params={"kind": "cdt"}, seed=9, rid="t9"))
    s = repro.tightness_summary(rows)
    assert s["n_graphs"] == 5 and s["n_censored"] == 1
    on = s["by"]["all"]["on"]
    assert on["n"] == 4 and on["n_total"] == 5
    assert on["frac_tight"] == pytest.approx(0.75)
    assert s["by"]["all"]["off"]["frac_tight"] == pytest.approx(0.25)
    assert on["median"] == pytest.approx(5e-10)


def _scaling_rows():
    rows = []
    for size, nb in ((5, 50), (10, 200), (20, 800), (40, 3200)):
        for rep in range(3):
            rows.append(_row("repro_box_scaling", {
                "n_boxes": nb, "relax_time_s": 1e-4 * nb, "relax_solve_time_s": 5e-5 * nb,
                "fpp_online_time_s": 1e-3 * nb ** 0.5, "fpp_offline_time_s": 1e-6 * nb,
                "lb": 10.0, "fpp_length": 10.5}, size=size, seed=0, rid=f"s{size}-{rep}"))
    rows.append(_row("repro_box_scaling", {}, size=80, seed=0, status="timeout", rid="s80"))
    return rows


def test_scaling_fits_recover_slopes():
    f = repro.scaling_fits(_scaling_rows(), fit_min=100)
    assert f["relax_time_s"]["slope"] == pytest.approx(1.0)
    assert f["fpp_online_time_s"]["slope"] == pytest.approx(0.5)
    assert f["relax_time_s"]["n_points"] == 3
    assert f["n_censored"] == 1 and f["n_boxes_range"] == [50, 3200]
    assert f["fpp_gap_vs_lb"][0] == pytest.approx(0.05)


def test_table_and_figure(tmp_path):
    rows = _scaling_rows()
    tex = repro.render_table(repro.maze_summary([]), repro.tightness_summary([]),
                             repro.scaling_fits(rows, fit_min=100), "abc1234")
    assert tex.startswith("% AUTO-GENERATED by analysis/repro.py @ abc1234: do not edit")
    assert "\\toprule" in tex and "\\bottomrule" in tex and "verify" in tex
    assert "1.00 $\\pm$" in tex
    out = repro.make_figure(rows, tmp_path / "f.pdf", fit_min=100)
    assert (tmp_path / "f.pdf").stat().st_size > 0
    assert out["relax_time_s"]["slope"] == pytest.approx(1.0)


def test_cli_table_on_missing_inputs(tmp_path):
    rc = repro.main(["table", "--maze", str(tmp_path / "no.jsonl"), "--tightness", str(tmp_path / "no.jsonl"),
                     "--scaling", str(tmp_path / "no.jsonl"), "--out", str(tmp_path / "t.tex"),
                     "--summary", str(tmp_path / "s.json")])
    assert rc == 0
    assert (tmp_path / "t.tex").read_text().startswith("% AUTO-GENERATED")
    assert json.loads((tmp_path / "s.json").read_text())["tightness"]["n_graphs"] == 0
