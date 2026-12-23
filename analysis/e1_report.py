"""E1 summary tables and paired tests: fills the generated block of ``results/e1/REPORT.md``.

    .venv/bin/python analysis/e1_report.py            # reads runs.jsonl, or runs.jsonl.gz if absent
    .venv/bin/python analysis/e1_report.py --check    # data checks only, writes nothing; exit 1 on a failure

Outputs: ``results/e1/summary.csv`` (one row per family x size x method),
``results/e1/tests.csv`` (paired Wilcoxon + Holm) and the text between the
``GENERATED`` markers of ``REPORT.md`` (all tables) and ``RESULTS_PROPOSAL.md`` (short tables for the
report's Results section). Files are written only when all checks pass. The prose outside the markers is written by hand.

Statistics follow ``analysis/stats.py``: seeds are first reduced to one median per map, so the
sample size of every gap/time value and test is the number of maps, not the number of runs.
A run that finds no path on a feasible map has gap = inf (kept, never dropped).
"""

from __future__ import annotations

import argparse
import gzip
import json
import math
import sys
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from analysis.stats import compare_pairs, format_p, holm  # noqa: E402

E1 = ROOT / "results" / "e1"
BEGIN, END = "<!-- GENERATED:BEGIN analysis/e1_report.py -->", "<!-- GENERATED:END -->"
FAMILIES = ("random_convex", "random_nonconvex", "maze")
METHODS = ("vg_sweep", "gcs_cdt", "gcs_hm", "gcs_trapezoid", "gcs_boxes", "prmstar")
TOL = 1e-6  # relative tolerance: "equal to L*"


def load() -> pd.DataFrame:
    """One row per run_id (last row wins), with L*, gap and times."""
    p = E1 / "runs.jsonl"
    fh = open(p, encoding="utf-8") if p.exists() else gzip.open(f"{p}.gz", "rt", encoding="utf-8")
    with fh:
        rows = list({r["run_id"]: r for r in map(json.loads, fh)}.values())
    recs = []
    for r in rows:
        m = r["metrics"]
        ok = r["status"] == "ok"
        recs.append(dict(
            run_id=r["run_id"], status=r["status"], commit=r["git"]["commit"], dirty=r["git"]["dirty"],
            family=r["family"], cell=r["instance_name"] or r["size"], map=r["instance_hash"],
            method=r["method"] + (f"_{r['params']['kind']}" if r["method"] == "gcs" else ""),
            ok=ok, found=ok and bool(m.get("found")), length=m.get("length") if ok else None,
            lb=m.get("lb"), offline=m.get("offline_time_s"), online=m.get("online_time_s"),
            regions=m.get("n_regions")))
    df = pd.DataFrame(recs)
    ref = df[df.method == "vg_sweep"].groupby("map").agg(L=("length", "first"), feasible=("found", "first"))
    df = df.join(ref, on="map")
    df["length"] = df["length"].astype(float)
    df["gap"] = np.where(df.found, df.length / df.L.astype(float) - 1, np.inf)
    df.loc[~df.feasible, "gap"] = np.nan  # no L*: gap undefined
    df["correct"] = df.ok & (df.found == df.feasible)
    df["total"] = df.offline + df.online
    df["relax"] = np.where(df.found, df.length / df.lb.astype(float) - 1, np.nan)
    df["lb_above"] = df.lb.astype(float) > df.L.astype(float) * (1 + TOL)
    return df


def checks(df: pd.DataFrame, expected: set[str] | None = None) -> list[tuple[str, int]]:
    """``(description, number of violations)``; every count must be 0."""
    ok = df[df.ok]
    found = ok[ok.found]
    exact = found.method.isin(METHODS[1:4])
    times = ok[["offline", "online"]].astype(float)
    out = [("runs with status error", int((df.status == "error").sum())),
           ("runs with status timeout", int((df.status == "timeout").sum())),
           ("runs with another status", int((~df.status.isin(["ok", "error", "timeout"])).sum())),
           ("maps without an L* reference run", int(df.loc[df.feasible.isna(), "map"].nunique())),
           ("found paths without a finite length", int((~np.isfinite(found.length)).sum())),
           ("found paths shorter than L* (rel. tol 1e-6)", int((found.gap < -TOL).sum())),
           ("paths returned on an infeasible map", int((found.feasible == False).sum())),  # noqa: E712
           ("missing or negative times", int((~(times >= 0)).any(axis=1).sum())),
           ("GCS exact covers: LB > L*", int((exact & found.lb_above).sum())),
           ("runs from a dirty tree", int((df.dirty != False).sum())),  # noqa: E712
           ("extra git commits", df.commit.nunique() - 1)]
    if expected is not None:
        ids = set(df.run_id)
        out += [("runs of the config that are missing", len(expected - ids)),
                ("runs that are not in the config", len(ids - expected))]
    return out


def expected_ids() -> set[str]:
    from gcsplan.experiments.runner import expand_config, load_config
    return {x["run_id"] for x in expand_config(load_config(str(ROOT / "experiments/configs/e1.yaml")))}


def summarise(df: pd.DataFrame) -> pd.DataFrame:
    out = []
    for (fam, cell, meth), g in df.groupby(["family", "cell", "method"], sort=False):
        pm = g.groupby("map").agg(gap=("gap", "median"), offline=("offline", "median"),
                                  online=("online", "median"), total=("total", "median"),
                                  relax=("relax", "median"), regions=("regions", "median"))
        def q(c, p):
            x = np.sort(pm[c].dropna().to_numpy(float))
            if not x.size:
                return math.nan
            # inf-safe quantile: linear interpolation would give nan between finite and inf
            i = (x.size - 1) * p
            lo, hi = x[math.floor(i)], x[math.ceil(i)]
            return float(lo if lo == hi else lo + (hi - lo) * (i - math.floor(i)))
        fin = g.gap[np.isfinite(g.gap)]
        out.append(dict(
            family=fam, cell=cell, method=meth, maps=len(pm), runs=len(g), correct_pct=100 * g.correct.mean(),
            maps_exact=int((pm.gap.abs() <= TOL).sum()), gap_med_pct=100 * q("gap", .5),
            gap_q1_pct=100 * q("gap", .25), gap_q3_pct=100 * q("gap", .75),
            gap_max_found_pct=100 * fin.max() if len(fin) else math.nan,
            relax_med_pct=100 * q("relax", .5), regions_med=q("regions", .5), offline_ms=1e3 * q("offline", .5),
            online_ms=1e3 * q("online", .5), total_ms=1e3 * q("total", .5), lb_above_Lstar=int(g.lb_above.sum())))
    s = pd.DataFrame(out)
    s["_f"] = s.family.map({f: i for i, f in enumerate((*FAMILIES, "trap"))})
    s["_m"] = s.method.map({m: i for i, m in enumerate(METHODS)})
    s["_c"] = s.cell.map(lambda c: (0, c, "") if isinstance(c, (int, np.integer)) else (1, 0, str(c)))
    return s.sort_values(["_f", "_c", "_m"]).drop(columns=["_f", "_m", "_c"]).reset_index(drop=True)


def tests(df: pd.DataFrame) -> pd.DataFrame:
    """One Holm family: 5 comparisons x 3 map families (90 maps each, sizes pooled)."""
    d = df[df.family.isin(FAMILIES)].copy()
    d["key"] = d.family + "|" + d.method
    parts = []
    for value, pairs in (("gap", [("prmstar", "gcs_cdt"), ("gcs_hm", "gcs_cdt"), ("gcs_trapezoid", "gcs_cdt"),
                                  ("gcs_boxes", "gcs_cdt")]), ("total", [("gcs_cdt", "vg_sweep")])):
        t = compare_pairs(d, value, [(f"{f}|{a}", f"{f}|{b}") for f in FAMILIES for a, b in pairs],
                          method_col="key", map_col="map", zero_tol=TOL if value == "gap" else 0.0)
        t.insert(0, "metric", value)
        parts.append(t.drop(columns=["p_holm", "reject"]))
    t = pd.concat(parts, ignore_index=True)
    t["reject"], t["p_holm"] = holm(t["p"].to_numpy())
    t.insert(1, "family", t.a.str.split("|").str[0])
    t["a"], t["b"] = t.a.str.split("|").str[1], t.b.str.split("|").str[1]
    return t


def pct(x: float) -> str:
    return "–" if math.isnan(x) else "no path" if math.isinf(x) else f"{x + 0.0:.2f}".replace("-0.00", "0.00")


def ms(x: float) -> str:
    return f"{x:.3f}" if x < 1 else f"{x:.1f}" if x < 1000 else f"{x:.0f}"


def render(df: pd.DataFrame, s: pd.DataFrame, t: pd.DataFrame) -> str:
    L = [f"Runs: {len(df)}; not ok: {int((~df.ok).sum())}; maps: {df["map"].nunique()}; "
         f"runs with length < L\\* (rel. tol 1e-6): {int((df.gap < -TOL).sum())}; "
         f"paths returned on the infeasible map: {int((df.found & ~df.feasible).sum())}.", "",
         "### Table 1. Path quality and time", "",
         "| Family | Size | Method | Correct (%) | Maps at L\\* | Gap median [IQR] (%) | Gap max (%) "
         "| Regions | Offline (ms) | Online (ms) | Total (ms) |",
         "|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for r in s.itertuples():
        reg = "–" if math.isnan(r.regions_med) else f"{r.regions_med:.0f}"
        gap = pct(r.gap_med_pct) + ("" if r.maps == 1 else f" [{pct(r.gap_q1_pct)}, {pct(r.gap_q3_pct)}]")
        exact = "–" if math.isnan(r.gap_med_pct) else f"{r.maps_exact}/{r.maps}"  # infeasible map: no L*
        L.append(f"| {r.family} | {r.cell} | {r.method} | {r.correct_pct:.1f} | {exact} | {gap} "
                 f"| {pct(r.gap_max_found_pct)} | {reg} | {ms(r.offline_ms)} | {ms(r.online_ms)} | {ms(r.total_ms)} |")
    L += ["", "### Table 2. GCS relaxation: certified gap (UB − LB)/LB, median over maps (%)", "",
          "| Family | Size | CDT | HM | Trapezoid | Boxes | Box runs with LB > L\\* |", "|---|---|---:|---:|---:|---:|---:|"]
    for (f, c), g in s[s.family != "trap"].groupby(["family", "cell"], sort=False):
        v = g.set_index("method")
        L.append(f"| {f} | {c} | " + " | ".join(pct(v.relax_med_pct[m]) for m in METHODS[1:5])
                 + f" | {v.lb_above_Lstar['gcs_boxes']}/{v.runs['gcs_boxes']} |")
    n_exact = int(s[s.method.isin(METHODS[1:4])].lb_above_Lstar.sum())
    L += ["", f"Runs with LB > L\\* on the exact covers (CDT, HM, trapezoid): {n_exact}.", "",
          "### Table 3. Paired Wilcoxon tests across maps (Holm over all rows)", "",
          "| Metric | Family | a | b | Maps | Non-zero pairs | Median a | Median b | p (Holm) | r |",
          "|---|---|---|---|---:|---:|---:|---:|---:|---:|"]
    for r in t.itertuples():
        f = (lambda x: pct(100 * x) + " %") if r.metric == "gap" else (lambda x: ms(1e3 * x) + " ms")
        L.append(f"| {r.metric} | {r.family} | {r.a} | {r.b} | {r.n} | {r.n_nonzero} | {f(r.median_a)} "
                 f"| {f(r.median_b)} | {format_p(r.p_holm)} | {r.r:+.2f} |")
    return "\n".join(L)


def render_short(df: pd.DataFrame, s: pd.DataFrame) -> str:
    """Two compact tables for the Results section."""
    L = ["**Table A.** VG, GCS (CDT cover) and PRM\\*, 30 maps per row. Times are medians of offline + online.", "",
         "| Family | Size | VG time (ms) | GCS maps at L\\* | GCS worst gap (%) | GCS time (ms) "
         "| PRM\\* runs with a path (%) | PRM\\* gap, median [IQR] (%) |", "|---|---:|---:|---:|---:|---:|---:|---:|"]
    gen = s[s.family.isin(FAMILIES)]
    for (f, c), g in gen.groupby(["family", "cell"], sort=False):
        v, g_, p = (g[g.method == m].iloc[0] for m in ("vg_sweep", "gcs_cdt", "prmstar"))
        L.append(f"| {f} | {c} | {ms(v.total_ms)} | {g_.maps_exact}/{g_.maps} | {pct(g_.gap_max_found_pct)} "
                 f"| {ms(g_.total_ms)} | {p.correct_pct:.1f} | {pct(p.gap_med_pct)} [{pct(p.gap_q1_pct)}, {pct(p.gap_q3_pct)}] |")
    L += ["", "**Table B.** GCS covers over the 270 generated maps.", "",
          "| Cover | Maps at L\\* | Worst gap (%) | Maps with no path found |", "|---|---:|---:|---:|"]
    d = df[df.family.isin(FAMILIES)]
    for m in METHODS[1:5]:
        g = gen[gen.method == m]
        x = d[d.method == m]
        L.append(f"| {m[4:]} | {g.maps_exact.sum()}/{g.maps.sum()} | {pct(g.gap_max_found_pct.max())} "
                 f"| {x.loc[~x.found, 'map'].nunique()} |")
    return "\n".join(L)


def fill(path: Path, block: str) -> None:
    """Replace the text between the markers of ``path``."""
    text = path.read_text(encoding="utf-8") if path.exists() else f"{BEGIN}\n{END}\n"
    head, rest = text.split(BEGIN)
    path.write_text(head + BEGIN + "\n" + block + "\n" + END + rest.split(END)[1], encoding="utf-8")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="E1 checks, summary tables and paired tests.")
    ap.add_argument("--check", action="store_true", help="run the data checks only, write nothing")
    args = ap.parse_args(argv)
    df = load()
    res = checks(df, expected_ids())
    print(f"{len(df)} runs, {df['map'].nunique()} maps")
    for name, n in res:
        print(f"[{'ok' if n == 0 else 'FAIL'}] {name}: {n}")
    if any(n for _, n in res):
        return 1
    if args.check:
        return 0
    s, t = summarise(df), tests(df)
    s.to_csv(E1 / "summary.csv", index=False, float_format="%.6g", lineterminator="\n")
    t.to_csv(E1 / "tests.csv", index=False, float_format="%.6g", lineterminator="\n")
    fill(E1 / "REPORT.md", render(df, s, t))
    fill(E1 / "RESULTS_PROPOSAL.md", render_short(df, s))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
