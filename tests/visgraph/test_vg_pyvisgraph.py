"""pyvisgraph cross-check (W4-A3). Skipped when pyvisgraph is not installed."""

from __future__ import annotations

import csv
from pathlib import Path

import pytest

pytest.importorskip("pyvisgraph")

from gcsplan.crosscheck.vg_pyvisgraph import CSV_COLUMNS, compare_instance, run, tuning_maps  # noqa: E402
from gcsplan.geometry.types import Instance, Polygon  # noqa: E402
from gcsplan.instances import load_trap  # noqa: E402

REPO = Path(__file__).resolve().parents[2]


def _sq(x0, y0, x1, y1):
    return Polygon.from_list([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])


@pytest.mark.parametrize("idx", [0, 1, 2, 50, 51, 52])
def test_tuning_maps_agree(idx):
    name, inst = tuning_maps()[idx]
    r = compare_instance(inst, name)
    assert r["abs_diff"] < 1e-6
    assert r["classification"] == "identical"
    assert r["n_edges_ours"] == r["n_edges_theirs"] > 0


def test_collinear_differences_are_classified():
    inst = Instance(bounds=(0, 0, 10, 10), obstacles=[_sq(2, 2, 3, 3), _sq(5, 2, 6, 3), _sq(8, 2, 9, 3)],
                    start=[0.5, 2], goal=[9.5, 2])
    r = compare_instance(inst, "aligned")
    assert r["abs_diff"] < 1e-9
    assert r["n_only_ours"] > 0
    assert {d[3] for d in r["_details"]} == {"collinear"}


def test_slit_rule_differences_are_classified():
    r = compare_instance(load_trap("narrow_gap"), "narrow_gap")
    assert r["abs_diff"] < 1e-9
    classes = {d[3] for d in r["_details"]}
    assert "slit-rule" in classes and not classes & {"ours-bug", "pyvisgraph-bug"}


def test_run_writes_csv(tmp_path):
    rows = run(tmp_path / "t.csv", n_seeds=2, verbose=False)
    with (tmp_path / "t.csv").open() as f:
        got = list(csv.DictReader(f))
    assert len(got) == len(rows) == 4 and list(got[0]) == CSV_COLUMNS


def test_committed_table():
    p = REPO / "crosscheck" / "vg_table.csv"
    if not p.is_file():
        pytest.skip("crosscheck/vg_table.csv not generated")
    with p.open() as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 100
    assert max(float(r["abs_diff"]) for r in rows) < 1e-6
    assert not any("bug" in r["classification"] for r in rows)
