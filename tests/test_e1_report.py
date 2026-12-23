"""analysis/e1_report.py: data checks, per-map statistics, inf handling."""
import math

import numpy as np
import pandas as pd

from analysis import e1_report as e


def _row(method, mp, length, L=10.0, found=True, **kw):
    d = dict(run_id=f"{method}{mp}{kw.get('i', 0)}", status="ok", commit="c", dirty=False, family="maze", cell=6,
             map=mp, method=method, ok=True, found=found, length=length if found else np.nan, lb=np.nan,
             offline=0.1, online=0.2, regions=np.nan, L=L, feasible=True)
    d.update({k: v for k, v in kw.items() if k != "i"})
    d["gap"] = d["length"] / L - 1 if found else math.inf
    d["correct"] = d["found"] == d["feasible"]
    d["total"], d["relax"], d["lb_above"] = d["offline"] + d["online"], np.nan, False
    return d


def _bad(df, **kw):
    return {k for k, n in e.checks(df, **kw) if n}


def test_checks_clean_and_violations():
    good = [_row("vg_sweep", "m1", 10.0), _row("prmstar", "m1", 10.5)]
    assert _bad(pd.DataFrame(good), expected={"vg_sweepm10", "prmstarm10"}) == set()
    assert _bad(pd.DataFrame(good), expected={"vg_sweepm10", "x"}) == {
        "runs of the config that are missing", "runs that are not in the config"}
    assert _bad(pd.DataFrame(good + [_row("gcs_cdt", "m1", 9.9)])) == {"found paths shorter than L* (rel. tol 1e-6)"}
    bad_lb = pd.DataFrame(good + [_row("gcs_cdt", "m1", 10.0)])
    bad_lb.loc[2, "lb_above"] = True
    assert _bad(bad_lb) == {"GCS exact covers: LB > L*"}
    t = _row("gcs_cdt", "m1", 0, found=False, status="timeout", ok=False)
    assert _bad(pd.DataFrame(good + [t])) == {"runs with status timeout"}


def test_summary_counts_maps_not_runs_and_keeps_failures():
    rows = [_row("prmstar", "m1", 11.0, i=i) for i in range(3)]
    rows += [_row("prmstar", "m2", 0, found=False, i=i) for i in range(2)] + [_row("prmstar", "m2", 12.0, i=2)]
    s = e.summarise(pd.DataFrame(rows)).iloc[0]
    assert (s.maps, s.runs) == (2, 6)
    assert math.isinf(s.gap_med_pct)  # between 10 % and a map where most seeds fail
    assert s.gap_max_found_pct == 100 * (12.0 / 10.0 - 1)
    assert round(s.correct_pct, 1) == 66.7


def test_holm_covers_all_rows_and_sign():
    rng = np.random.default_rng(0)
    rows = []
    for f in e.FAMILIES:
        for k in range(12):
            for m in e.METHODS:
                g = 0.0 if m in ("vg_sweep", "gcs_cdt") else rng.uniform(0.01, 0.1)
                rows.append(_row(m, f"{f}{k}", 10 * (1 + g), family=f))
    t = e.tests(pd.DataFrame(rows))
    assert len(t) == 15
    assert (t.p_holm >= t.p).all()
    prm = t[(t.metric == "gap") & (t.a == "prmstar")]
    assert (prm.r == 1.0).all() and prm.reject.all()


def test_fill_keeps_prose(tmp_path):
    p = tmp_path / "r.md"
    p.write_text(f"before\n{e.BEGIN}\nold\n{e.END}\nafter\n", encoding="utf-8")
    e.fill(p, "new")
    assert p.read_text(encoding="utf-8") == f"before\n{e.BEGIN}\nnew\n{e.END}\nafter\n"
