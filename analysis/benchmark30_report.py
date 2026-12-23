"""Summarise the 30-map benchmark (VG, FPP, GCS, PRM*) from its raw run log.

    .venv/bin/python -m analysis.benchmark30_report           # write CSVs, archive and report tables
    .venv/bin/python -m analysis.benchmark30_report --check   # fail if any of them is out of date

Reads ``results/benchmark30/runs.jsonl`` or, if absent, the committed
``runs.jsonl.gz``. ``vg_hieu`` is the reference length L*. Repeats and seeds are
reduced to one median per map first, so every map has the same weight.
"""

from __future__ import annotations

import argparse
import gzip
import json
import sys
from pathlib import Path

import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "results" / "benchmark30"
RAW, GZ = OUT / "runs.jsonl", OUT / "runs.jsonl.gz"
REPORT = ROOT / "report" / "sections" / "09_benchmark_results.md"
METHODS = {"vg_hieu": ("VG + A\\*", 5), "fpp_thu": ("FPP", 5), "gcs": ("GCS", 30), "prmstar": ("PRM\\*", 50)}
GROUPS = {"rect_simple": ("Simple", 0), "rect_cluttered": ("Cluttered", 10), "rect_narrow": ("Narrow", 20)}
TOL = 1e-6  # relative tolerance for "at L*" and for the L* sanity checks


def read_raw() -> bytes:
    return RAW.read_bytes() if RAW.exists() else gzip.decompress(GZ.read_bytes())


def load(raw: bytes) -> pd.DataFrame:
    """One row per run; failed runs are kept with ``found = False``."""
    out = []
    for line in raw.decode().splitlines():
        r = json.loads(line)
        m = r["metrics"] or {}
        found = r["status"] == "ok" and bool(m.get("found"))
        out.append({
            "map": f"B{GROUPS[r['family']][1] + r['instance_seed'] - 999:02d}", "group": r["family"],
            "method": r["method"], "status": r["status"], "found": found,
            "length": m.get("length") if found else None,
            "offline_ms": 1e3 * m["offline_time_s"] if found else None,
            "online_ms": 1e3 * m["online_time_s"] if found else None,
            "lb": m.get("lb"), "certified": m.get("certified_optimal"), "bound_gap": m.get("gap_relax"),
            "n_samples": m.get("n_samples"), "path_valid": m.get("path_valid"),
        })
    df = pd.DataFrame(out)
    df["total_ms"] = df.offline_ms + df.online_ms
    df["Lstar"] = df["map"].map(df[df.method == "vg_hieu"].groupby("map").length.min())
    df["gap_pct"] = 100 * (df.length - df.Lstar) / df.Lstar
    return df


def checks(df: pd.DataFrame) -> dict[str, int]:
    """Number of violations per data check (all must be 0)."""
    counts = df.groupby(["method", "map"]).size()
    want = {(m, f"B{i:02d}"): n for m, (_, n) in METHODS.items() for i in range(1, 31)}
    vg = df[df.method == "vg_hieu"].groupby("map").length
    return {
        "map/method pairs with a wrong number of runs": sum(counts.get(k, 0) != n for k, n in want.items())
        + len(set(counts.index) - set(want)),
        "maps without a reference length": int(df.Lstar.isna().sum()),
        "maps where VG repeats disagree": int((vg.max() - vg.min() > TOL * vg.min()).sum()),
        "paths shorter than L*": int((df.length < df.Lstar * (1 - TOL)).sum()),
        "GCS lower bounds above L*": int((df.lb > df.Lstar * (1 + TOL)).sum()),
        "VG/FPP paths rejected by the collision re-check": int((df.path_valid == False).sum()),  # noqa: E712
    }


def per_map(df: pd.DataFrame) -> pd.DataFrame:
    g = df.groupby(["map", "group", "method"], sort=False)
    t = g.agg(runs=("found", "size"), success_pct=("found", lambda x: 100 * x.mean()),
              errors=("status", lambda x: int((x == "error").sum())),
              timeouts=("status", lambda x: int((x == "timeout").sum())),
              Lstar=("Lstar", "first"), length_median=("length", "median"), gap_median_pct=("gap_pct", "median"),
              gap_max_pct=("gap_pct", "max"), offline_ms=("offline_ms", "median"), online_ms=("online_ms", "median"),
              total_ms=("total_ms", "median"), total_q1_ms=("total_ms", lambda x: x.quantile(.25)),
              total_q3_ms=("total_ms", lambda x: x.quantile(.75)),
              bound_gap_median=("bound_gap", "median"), n_samples_median=("n_samples", "median")).reset_index()
    t["method"] = pd.Categorical(t.method, list(METHODS))
    return t.sort_values(["map", "method"]).reset_index(drop=True)


def summarise(df: pd.DataFrame, pm: pd.DataFrame) -> pd.DataFrame:
    rows = []
    for grp in GROUPS:
        for m in METHODS:
            r, p = df[(df.group == grp) & (df.method == m)], pm[(pm.group == grp) & (pm.method == m)]
            rows.append({
                "group": grp, "method": m, "maps": len(p), "runs": len(r), "runs_found": int(r.found.sum()),
                "success_pct": 100 * r.found.mean(), "maps_at_Lstar": int((p.gap_max_pct <= 100 * TOL).sum()),
                "length_median": p.length_median.median(), "gap_median_pct": p.gap_median_pct.median(),
                "gap_max_pct": r.gap_pct.max(), "offline_ms": p.offline_ms.median(), "online_ms": p.online_ms.median(),
                "total_ms": p.total_ms.median(), "total_q1_ms": p.total_ms.quantile(.25),
                "total_q3_ms": p.total_ms.quantile(.75)})
    return pd.DataFrame(rows)


def ms(x: float) -> str:
    return f"{x:,.0f}" if x >= 100 else f"{x:.1f}" if x >= 1 else f"{x:.2f}"


def table(head: list[str], rows: list[list[str]], left: int) -> str:
    align = [":---"] * left + ["---:"] * (len(head) - left)
    return "\n".join("| " + " | ".join(r) + " |" for r in [head, align, *rows])


def blocks(df: pd.DataFrame, s: pd.DataFrame) -> dict[str, str]:
    name = lambda r: [GROUPS[r.group][0], METHODS[r.method][0]]  # noqa: E731
    pct = lambda x: f"{0.0 if abs(x) < 100 * TOL else x:.2f}"  # noqa: E731
    quality = table(["Group", "Method", "Paths found", "Median length", "Median gap (%)", "Largest gap (%)"],
                    [[*name(r), f"{r.runs_found} / {r.runs}", f"{r.length_median:.3f}", pct(r.gap_median_pct),
                      pct(r.gap_max_pct)] for r in s.itertuples()], 2)
    time = table(["Group", "Method", "Offline (ms)", "Online (ms)", "Total (ms)", "Total, Q1–Q3 (ms)"],
                 [[*name(r), ms(r.offline_ms), ms(r.online_ms), ms(r.total_ms),
                   f"{ms(r.total_q1_ms)}–{ms(r.total_q3_ms)}"] for r in s.itertuples()], 2)
    g = df[(df.method == "gcs") & df.found]
    bounds = table(["Group", "Runs certified optimal", "Median certified gap (%)", "Largest certified gap (%)"],
                   [[GROUPS[k][0], f"{int(x.certified.astype(bool).sum())} / {len(x)}", f"{100 * x.bound_gap.median():.2f}",
                     f"{100 * x.bound_gap.max():.2f}"] for k in GROUPS for x in [g[g.group == k]]], 1)
    return {"quality": quality, "time": time, "bounds": bounds}


def fill(text: str, parts: dict[str, str]) -> str:
    for k, body in parts.items():
        a, b = f"<!-- BEGIN {k} -->", f"<!-- END {k} -->"
        if text.count(a) != 1 or text.count(b) != 1:
            raise ValueError(f"marker {k!r} must occur exactly once in {REPORT.name}")
        text = text[:text.index(a) + len(a)] + "\n\n" + body + "\n\n" + text[text.index(b):]
    return text


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check", action="store_true", help="write nothing; fail if an output is out of date")
    args = ap.parse_args(argv)
    raw = read_raw()
    df = load(raw)
    bad = {k: v for k, v in checks(df).items() if v}
    if bad:
        print("data checks failed:", bad, file=sys.stderr)
        return 1
    pm = per_map(df)
    s = summarise(df, pm)
    csv = lambda t: t.to_csv(index=False, float_format="%.6g", lineterminator="\n")  # noqa: E731
    outputs = {OUT / "per_map.csv": csv(pm), OUT / "summary.csv": csv(s),
               REPORT: fill(REPORT.read_text(encoding="utf-8"), blocks(df, s))}
    if args.check:
        stale = [p.name for p, t in outputs.items() if not p.exists() or p.read_text(encoding="utf-8") != t]
        if not GZ.exists() or gzip.decompress(GZ.read_bytes()) != raw:
            stale.append(GZ.name)
        print("out of date: " + ", ".join(stale) if stale else "all checks passed; outputs up to date")
        return int(bool(stale))
    for p, t in outputs.items():
        p.write_text(t, encoding="utf-8")
    if not GZ.exists() or gzip.decompress(GZ.read_bytes()) != raw:
        GZ.write_bytes(gzip.compress(raw, mtime=0))
    print(s.to_string())
    return 0


if __name__ == "__main__":
    sys.exit(main())
