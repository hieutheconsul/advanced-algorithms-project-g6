"""Drake GCS cross-check (W4-B6); skipped when pydrake is not installed."""

from __future__ import annotations

import csv
import math

import pytest

pytest.importorskip("pydrake")

from gcsplan.crosscheck.gcs_drake import (  # noqa: E402
    ACCEPT_TOL,
    CSV_COLUMNS,
    compare,
    drake_gcs,
    drake_solve,
    run,
    tuning_maps,
)
from gcsplan.decomp import decompose  # noqa: E402
from gcsplan.gcs import build_gcs_graph, solve_relaxation  # noqa: E402
from gcsplan.instances import generate  # noqa: E402


@pytest.fixture(scope="module")
def graph():
    # HM on this map: without the two-cycle rows our LB is ~0.5% below Drake's
    inst = generate("random_convex", 30, 1)
    return build_gcs_graph(decompose(inst, kind="hm"), inst.start, inst.goal)


def test_drake_graph_mirrors_ours(graph):
    gcs, s, t = drake_gcs(graph)
    assert gcs.num_vertices() == graph.n_vertices
    assert gcs.num_edges() == graph.n_edges
    assert s.name() == "s" and t.name() == "t"


def test_default_lb_matches_drake(graph):
    gcs, s, t = drake_gcs(graph)
    d = drake_solve(gcs, s, t)
    assert d["status"] == "kSolutionFound"
    ours = solve_relaxation(graph)  # core model: cycle_cuts=True
    assert ours.constraints_on["cycle_cuts"] is True
    assert abs(ours.LB - d["value"]) / d["value"] < ACCEPT_TOL
    nocyc = solve_relaxation(graph, cycle_cuts=False).LB  # ablation: strictly looser on this map
    assert d["value"] >= nocyc * (1 - 1e-7)
    assert (d["value"] - nocyc) / d["value"] > 1e-3
    pre = drake_solve(gcs, s, t, preprocessing=True)
    assert abs(pre["value"] - d["value"]) / d["value"] < ACCEPT_TOL


def test_drake_rounding_and_mip_status(graph):
    gcs, s, t = drake_gcs(graph)
    lb = drake_solve(gcs, s, t)["value"]
    ub = drake_solve(gcs, s, t, rounded_paths=5)
    assert ub["status"] == "kSolutionFound" and ub["value"] >= lb * (1 - 1e-7)
    mip = drake_solve(gcs, s, t, relax=False)
    # no licensed MOSEK/Gurobi -> "no_mip_solver"; with one, the MICP optimum lies in [LB, UB]
    assert mip["status"] in ("no_mip_solver", "kSolutionFound")
    if mip["status"] == "kSolutionFound":
        assert lb * (1 - 1e-6) <= mip["value"] <= ub["value"] * (1 + 1e-6)


def test_compare_row():
    inst = generate("random_nonconvex", 30, 1)
    r = compare(inst, "cdt", "random_nonconvex_n30_s1")
    assert r["pass_default"] and r["bounds_ok"]
    assert r["LB_ours_nocyc"] <= r["LB_ours"] * (1 + 1e-7)
    assert r["status_ours"] == "optimal" and r["status_drake"] == "kSolutionFound"
    assert r["LB_drake"] <= r["UB_drake"] and math.isfinite(r["UB_ours"])


def test_tuning_maps():
    maps = tuning_maps()
    assert len(maps) == 20
    assert {m[1] for m in maps} == {"random_convex", "random_nonconvex"}
    assert {m[2] for m in maps} == {20, 30, 40} and max(m[3] for m in maps) == 9


def test_run_writes_csv_and_summary(tmp_path):
    out, summ = tmp_path / "t.csv", tmp_path / "s.md"
    rows = run(out, summ, n_seeds=1, kinds=("hm",), micp=False, verbose=False)
    assert len(rows) == 2
    with out.open() as f:
        rd = list(csv.DictReader(f))
    assert list(rd[0].keys()) == CSV_COLUMNS and len(rd) == 2
    text = summ.read_text()
    assert text.startswith("<!-- AUTO-GENERATED") and "Acceptance: PASS" in text
