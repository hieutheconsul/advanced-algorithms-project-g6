"""Read-only postprocessing of the frozen 30-map benchmark.

Run: python -m analysis.rubric_wp1
Inputs are only results/benchmark30/runs.jsonl.gz and env.json. No planners run.
"""

from __future__ import annotations

import gzip
import json
from pathlib import Path

import numpy as np
import pandas as pd

from analysis import stats
from analysis.benchmark30_report import GROUPS, METHODS, TOL, checks, load

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "results/benchmark30/runs.jsonl.gz"
ENV = ROOT / "results/benchmark30/env.json"
OUT = ROOT / "results/rubric"
METRICS = ("length", "gap_pct", "offline_ms", "online_ms", "total_ms",
           "collision_checks", "expanded", "n_regions")
QUALITY_PAIRS = (("fpp_thu", "vg_hieu"), ("gcs", "vg_hieu"), ("prmstar", "vg_hieu"))
TIME_PAIRS = (("fpp_thu", "vg_hieu"), ("gcs", "vg_hieu"), ("gcs", "fpp_thu"))


def read_runs(path: Path = SOURCE) -> tuple[list[dict], bytes]:
    raw = gzip.decompress(path.read_bytes())
    rows = [json.loads(line) for line in raw.splitlines() if line.strip()]
    if len(rows) != 2700:
        raise ValueError(f"expected 2700 raw runs, found {len(rows)}")
    return rows, raw


def validate(rows: list[dict], raw: bytes, env: dict) -> pd.DataFrame:
    if any(r.get("git") != env.get("git") for r in rows):
        raise ValueError("run Git provenance differs from env.json")
    if len({r.get("config_hash") for r in rows}) != 1:
        raise ValueError("mixed config hashes")
    if len({r.get("run_id") for r in rows}) != len(rows):
        raise ValueError("duplicate run IDs")
    if any(r.get("peak_rss_bytes") is None or r["peak_rss_bytes"] <= 0 for r in rows):
        raise ValueError("missing/invalid peak RSS")
    expected = {"prmstar": ("collision_checks", "expanded"),
                "fpp_thu": ("n_regions",), "gcs": ("n_regions",)}
    for r in rows:
        m = r.get("metrics") or {}
        for key in expected.get(r["method"], ()):
            if m.get(key) is None:
                raise ValueError(f"{r['method']} missing {key}")
    df = load(raw)
    bad = {k: v for k, v in checks(df).items() if v}
    if bad:
        raise ValueError(f"benchmark checks failed: {bad}")
    return df


def add_recorded_fields(df: pd.DataFrame, rows: list[dict]) -> pd.DataFrame:
    df = df.copy()
    for name in ("collision_checks", "expanded", "n_regions"):
        df[name] = [r["metrics"].get(name) for r in rows]
    df["peak_rss_bytes"] = [r["peak_rss_bytes"] for r in rows]
    df["peak_rss_mib"] = df.peak_rss_bytes / 2**20
    # An observed within-tolerance difference is not evidence of a length gap.
    df["gap_pct_tolerant"] = np.where(df.gap_pct.isna(), np.nan,
                                      np.where(df.gap_pct.abs() > 100 * TOL, df.gap_pct, 0.0))
    return df


def quartiles(values) -> dict[str, float | str]:
    a = pd.to_numeric(pd.Series(values), errors="coerce").dropna().to_numpy(dtype=float)
    if not len(a):
        return {k: "N/A" for k in ("median", "q1", "q3", "iqr")}
    med, q1, q3 = stats.median_iqr(a)
    return {"median": med, "q1": q1, "q3": q3, "iqr": q3 - q1}


def holm_adjust(pvalues: list[float]) -> list[float]:
    """Holm step-down adjusted p values for one predeclared family."""
    order = np.argsort(pvalues)
    out = [1.0] * len(pvalues)
    running = 0.0
    for rank, index in enumerate(order):
        running = max(running, (len(pvalues) - rank) * pvalues[index])
        out[index] = min(1.0, running)
    return out


def summarise(df: pd.DataFrame, memory: bool = False) -> pd.DataFrame:
    measures = ("peak_rss_bytes", "peak_rss_mib") if memory else METRICS
    out = []
    for (group, method), group_df in df.groupby(["group", "method"], sort=False):
        for map_name, map_df in group_df.groupby("map", sort=True):
            out.append(_row(map_df, group, method, map_name, "map", measures, memory))
        # Equal weight per map: continuous group summaries use map medians.
        by_map = group_df.groupby("map", sort=True)
        map_medians = pd.DataFrame({metric: by_map[metric].median()
                                    if group_df[metric].notna().any()
                                    else pd.Series(index=sorted(group_df["map"].unique()), dtype=float)
                                    for metric in measures})
        out.append(_row(group_df, group, method, "ALL", "group", measures, memory, map_medians))
    return pd.DataFrame(out).sort_values(["level", "group", "map", "method"]).reset_index(drop=True)


def _row(frame, group, method, map_name, level, measures, memory, map_medians=None):
    row = {"level": level, "group": group, "map": map_name, "method": method,
           "maps": frame["map"].nunique(), "runs": len(frame),
           "successes": int(frame.found.sum()), "success_pct": 100 * frame.found.mean(),
           "distribution_unit": "runs" if level == "map" else "map medians"}
    for metric in measures:
        vals = frame[metric] if map_medians is None else map_medians[metric]
        for stat, value in quartiles(vals).items():
            row[f"{metric}_{stat}"] = value
    if memory:
        row["rss_scope"] = "child peak RSS; includes interpreter/imports"
    return row


def comparison_tests(df: pd.DataFrame) -> pd.DataFrame:
    # Predeclared families, all two-sided. No PRM timing test: fixed 1 s budget.
    plans = (("quality_gap_vs_vg", "gap_pct_tolerant", QUALITY_PAIRS),
             ("total_time_nonbudgeted", "total_ms", TIME_PAIRS))
    out = []
    for family, metric, pairs in plans:
        med = df.groupby(["map", "method"], sort=True)[metric].median().unstack()
        family_rows = []
        for a, b in pairs:
            pair = med[[a, b]].dropna()
            w = stats.paired_wilcoxon(pair[a], pair[b], zero_tol=0.0)
            family_rows.append({"family": family, "metric": metric, "method_a": a, "method_b": b,
                                "n_maps": w.n, "n_nonzero": w.n_nonzero, "n_ties": w.n-w.n_nonzero,
                                "median_a": float(pair[a].median()), "median_b": float(pair[b].median()),
                                "median_paired_difference_a_minus_b": w.median_diff,
                                "wilcoxon_statistic": w.statistic, "p_raw_two_sided": w.p,
                                "rank_biserial_a_minus_b": w.r})
        adjusted = holm_adjust([r["p_raw_two_sided"] for r in family_rows])
        for r, p in zip(family_rows, adjusted):
            r["p_holm"] = float(p)
            r["reject_0_05"] = bool(p < 0.05)
            out.append(r)
    return pd.DataFrame(out)


def main() -> None:
    rows, raw = read_runs()
    env = json.loads(ENV.read_text())
    df = add_recorded_fields(validate(rows, raw, env), rows)
    metrics = summarise(df)
    memory = summarise(df, memory=True)
    tests = comparison_tests(df)
    OUT.mkdir(parents=True, exist_ok=True)
    for name, table in (("benchmark_metrics.csv", metrics), ("benchmark_memory.csv", memory),
                        ("comparison_tests.csv", tests)):
        table.to_csv(OUT / name, index=False, na_rep="N/A", float_format="%.10g")
        print(f"{OUT / name}: {len(table)} rows")


if __name__ == "__main__":
    main()
