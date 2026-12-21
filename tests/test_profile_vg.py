"""Tests for analysis/profile_vg.py (W5-A4): line -> phase mapping, shares, end-to-end on a tiny map."""

from __future__ import annotations

import importlib.util
import inspect
import json
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location("analysis_profile_vg", ROOT / "analysis" / "profile_vg.py")
pv = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(pv)

from gcsplan.visgraph import sweep  # noqa: E402


def _phase_of(phases: dict[int, str], needle: str) -> set[str]:
    lines, first = inspect.getsourcelines(sweep.build_visgraph_sweep)
    return {phases[first + i] for i, t in enumerate(lines) if needle in t}


def test_line_phases_cover_builder_and_known_lines():
    phases = pv.line_phases(sweep.build_visgraph_sweep)
    lines, first = inspect.getsourcelines(sweep.build_visgraph_sweep)
    assert set(phases) == set(range(first, first + len(lines)))
    assert set(phases.values()) <= set(pv.PHASE_GROUP)
    assert set(pv.PHASE_GROUP.values()) <= set(pv.CATEGORIES)
    assert _phase_of(phases, "np.lexsort") == {"angular_sort"}
    assert _phase_of(phases, "status.add(ob)") == {"status_insert_delete"}
    assert _phase_of(phases, "status.remove(ob)") == {"status_insert_delete"}
    assert _phase_of(phases, "r = restricted(i, w)") == {"vis_restricted"}
    assert _phase_of(phases, "if kernel(i, w)") == {"vis_kernel"}
    assert _phase_of(phases, "if _proper_cross(") == {"vis_fast"}
    assert _phase_of(phases, "for ob in status:") == {"status_query"}
    assert _phase_of(phases, "ray.set_angle(0.5") == {"status_bookkeeping"}


def test_line_phases_missing_marker_raises():
    def f():  # no section markers at all
        return 1

    with pytest.raises(ValueError, match="marker"):
        pv.line_phases(f)


def test_compute_shares_rescales_to_plain_time():
    plain = {"total_s": 10.0, "build_s": 8.0, "astar_s": 1.0}
    lprof = {"total_profiled_s": 40.0, "phase_s": {"angular_sort": 10.0, "status_insert_delete": 20.0,
                                                   "vis_fast": 10.0}}
    s = pv.compute_shares(plain, lprof)
    assert s["fine"]["status_insert_delete"] == pytest.approx(0.4)
    assert s["top"]["angular sort + events"] == pytest.approx(0.2)
    assert s["top"]["A* query"] == pytest.approx(0.1)
    assert s["named_sum"] == pytest.approx(0.9)
    assert s["top"]["residual"] == pytest.approx(0.1)
    assert sum(s["top"].values()) == pytest.approx(1.0)


def test_a_star_points_from_e2_rows(tmp_path):
    p = tmp_path / "vg.jsonl"
    rows = [
        {"method": "vg_sweep", "status": "ok", "instance_hash": "a", "metrics": {"n_nodes": 100, "expanded": 10}},
        {"method": "vg_sweep", "status": "ok", "instance_hash": "a", "metrics": {"n_nodes": 100, "expanded": 10}},
        {"method": "vg_sweep", "status": "ok", "instance_hash": "b", "metrics": {"n_nodes": 1000, "expanded": 100}},
        {"method": "vg_naive", "status": "ok", "instance_hash": "c", "metrics": {"n_nodes": 9, "expanded": 9}},
        {"method": "vg_sweep", "status": "timeout", "instance_hash": "d", "metrics": {}},
    ]
    p.write_text("".join(json.dumps(r) + "\n" for r in rows))
    runs = [{"instance_hash": "e", "plain": {"counters": {"n_nodes": 10000, "expanded": 1000}}}]
    a = pv.a_star_points(p, runs)
    assert a["n_points"] == 3  # a, b (repeats collapse), e; naive and timeout rows ignored
    assert a["expanded_over_V_median"] == pytest.approx(0.1)
    assert a["loglog_slope"] == pytest.approx(1.0)


def test_cli_end_to_end_tiny(tmp_path):
    out, fig = tmp_path / "prof.json", tmp_path / "e3.pdf"
    r = subprocess.run([sys.executable, str(ROOT / "analysis" / "profile_vg.py"), "--sizes", "32", "--seeds", "0",
                        "--repeats", "1", "--e2", "", "--out", str(out), "--fig", str(fig)],
                       capture_output=True, text=True, cwd=ROOT)
    assert r.returncode == 0, r.stderr
    assert fig.read_bytes()[:4] == b"%PDF"
    prof = json.loads(out.read_text())
    run = prof["runs"][0]
    assert run["n"] == 32 and run["seed"] == 0
    assert sum(run["shares"]["top"].values()) == pytest.approx(1.0)
    assert run["shares"]["named_sum"] >= 0.9
    assert run["cprofile"]["ncalls"]["SortedList.add"] > 0
    assert prof["summary"]["32"]["named_sum_min"] >= 0.9


def test_cli_rejects_reporting_seeds(tmp_path):
    r = subprocess.run([sys.executable, str(ROOT / "analysis" / "profile_vg.py"), "--seeds", "1000",
                        "--out", str(tmp_path / "x.json"), "--fig", str(tmp_path / "x.pdf")],
                       capture_output=True, text=True, cwd=ROOT)
    assert r.returncode != 0 and "tuning seeds" in r.stderr
