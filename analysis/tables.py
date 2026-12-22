#!/usr/bin/env python
"""Result tables from runner JSONL (W3-C6, Plan W3-C#6).

Usage::

    .venv/bin/python analysis/tables.py milestone results/milestone_w3/runs.jsonl --out results/milestone_w3.md
    .venv/bin/python analysis/tables.py e1 results/e1/runs.jsonl            # -> report/tables/e1_partial.tex

``gap_vs_opt`` is computed here, in post-processing, not by the runner: for
each instance (key ``instance_hash``) the length of the ``ok`` row of the
reference method (default ``vg_sweep``, the exact oracle) is ``L*``, and
every row of that instance gets ``L_star`` and
``gap_vs_opt = (length − L*) / L*`` (:func:`add_reference`). Rows of an
instance without a reference row get ``None`` (docs/plan.md §2).

Times are reported in milliseconds; lengths in workspace units.
"""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
from collections import defaultdict
from pathlib import Path
from typing import Any, Iterable

import numpy as np

ROOT = Path(__file__).resolve().parents[1]

#: Relative tolerance below which ``length < L*`` is reported as suspicious.
BELOW_OPT_TOL = 1e-6


# --------------------------------------------------------------------------- #
# Loading and post-processing
# --------------------------------------------------------------------------- #


def load_rows(path: str | Path) -> list[dict]:
    """Read a JSONL file; duplicate ``run_id`` keep the last row (append-mode reruns).

    Unparseable lines (e.g. the torn last line of a file a runner is still
    writing) are skipped with a warning on stderr, so partial files load.
    """
    by_id: dict[Any, dict] = {}
    anon: list[dict] = []
    n_bad = 0
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            try:
                row = json.loads(line)
            except json.JSONDecodeError:
                n_bad += 1
                continue
            rid = row.get("run_id")
            if rid is None:
                anon.append(row)
            else:
                by_id.pop(rid, None)
                by_id[rid] = row
    if n_bad:
        print(f"warning: {path}: skipped {n_bad} unparseable line(s)", file=sys.stderr)
    return list(by_id.values()) + anon


def method_label(row: dict) -> str:
    """``gcs``/``gcs_micp`` rows are split by decomposition kind: ``gcs_cdt``, ``gcs_micp_hm``, ..."""
    m = row.get("method")
    if m in ("gcs", "gcs_micp"):
        kind = (row.get("params") or {}).get("kind") or (row.get("metrics") or {}).get("kind") or "cdt"
        return f"{m}_{kind}"
    return str(m)


def _length(row: dict) -> float | None:
    if row.get("status") != "ok":
        return None
    v = (row.get("metrics") or {}).get("length")
    return None if v is None else float(v)


def add_reference(rows: list[dict], reference: str = "vg_sweep") -> dict[str, float]:
    """Add ``L_star`` and ``gap_vs_opt`` (top-level keys) to every row, in place.

    ``L*`` per ``instance_hash`` = length of the ``ok`` ``reference`` row
    (``inf`` if it reports ``found = False``, i.e. a certified infeasible
    instance). ``gap_vs_opt`` is ``None`` when the row has no length or the
    instance has no finite ``L*``. Returns the ``instance_hash -> L*`` map.
    """
    lstar: dict[str, float] = {}
    for r in rows:
        if r.get("method") != reference or r.get("status") != "ok":
            continue
        met = r.get("metrics") or {}
        lstar[r.get("instance_hash")] = float(met["length"]) if met.get("found") else math.inf
    for r in rows:
        ls = lstar.get(r.get("instance_hash"))
        r["L_star"] = ls
        length = _length(r)
        if ls is None or length is None or not math.isfinite(ls) or ls <= 0:
            r["gap_vs_opt"] = None
        else:
            r["gap_vs_opt"] = (length - ls) / ls
    return lstar


# --------------------------------------------------------------------------- #
# Statistics and formatting
# --------------------------------------------------------------------------- #


def _vals(xs: Iterable[Any]) -> list[float]:
    return [float(x) for x in xs if x is not None and math.isfinite(float(x))]


def median(xs: Iterable[Any]) -> float | None:
    v = _vals(xs)
    return float(np.median(v)) if v else None


def median_iqr(xs: Iterable[Any]) -> tuple[float, float, float] | None:
    v = _vals(xs)
    if not v:
        return None
    q1, q2, q3 = np.percentile(v, [25, 50, 75])
    return float(q2), float(q1), float(q3)


def fmt(x: float | None, nd: int = 2) -> str:
    if x is None:
        return "—"
    if isinstance(x, float) and math.isinf(x):
        return "∞"
    return f"{x:.{nd}f}"


def fmt_pct(x: float | None, nd: int = 2) -> str:
    return "—" if x is None else f"{100.0 * x:.{nd}f}%"


def fmt_ms(x: float | None) -> str:
    """Seconds -> milliseconds; sub-millisecond values keep 3 decimals."""
    if x is None:
        return "—"
    ms = 1000.0 * x
    return f"{ms:.3f}" if abs(ms) < 1.0 else f"{ms:.1f}"


def fmt_med_iqr(t: tuple[float, float, float] | None, f=fmt) -> str:
    if t is None:
        return "—"
    m, q1, q3 = t
    return f"{f(m)} [{f(q1)}, {f(q3)}]"


def git_hash(root: Path = ROOT) -> str:
    try:
        h = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=root, capture_output=True,
                           text=True, check=True).stdout.strip()
        dirty = subprocess.run(["git", "status", "--porcelain", "--untracked-files=no"], cwd=root,
                               capture_output=True, text=True).stdout.strip()
        return h + ("-dirty" if dirty else "")
    except Exception:
        return "unknown"


# --------------------------------------------------------------------------- #
# Milestone table (W3)
# --------------------------------------------------------------------------- #

METHODS = ("vg_sweep", "gcs_cdt", "gcs_hm", "prmstar")


def _instance_label(r: dict) -> tuple:
    if r.get("family") == "trap":
        return ("trap", r.get("instance_name"), None)
    return (r.get("family"), r.get("size"), r.get("instance_seed"))


def milestone_records(rows: list[dict], reference: str = "vg_sweep") -> list[dict]:
    """One record per instance (``instance_hash``), sorted by family/size/seed."""
    add_reference(rows, reference)
    groups: dict[str, list[dict]] = defaultdict(list)
    for r in rows:
        groups[r.get("instance_hash")].append(r)
    recs = []
    for h, rs in groups.items():
        by_m: dict[str, list[dict]] = defaultdict(list)
        for r in rs:
            by_m[method_label(r)].append(r)
        rec: dict[str, Any] = {"instance_hash": h, "label": _instance_label(rs[0]),
                               "n_vertices": rs[0].get("n_vertices"), "L_star": rs[0].get("L_star")}
        for m in METHODS:
            mr = by_m.get(m, [])
            ok = [r for r in mr if r.get("status") == "ok"]
            mets = [r.get("metrics") or {} for r in ok]
            rec[m] = {
                "n_runs": len(mr),
                "n_found": sum(1 for x in mets if x.get("found")),
                "length": median_iqr(_length(r) for r in ok),
                "gap": median_iqr(r.get("gap_vs_opt") for r in ok),
                "lb": median(x.get("lb") for x in mets),
                "gap_relax": median(x.get("gap_relax") for x in mets),
                "n_regions": median(x.get("n_regions") for x in mets),
                "offline": median(x.get("offline_time_s") for x in mets),
                "online": median(x.get("online_time_s") for x in mets),
                "statuses": sorted({str(x.get("status")) for x in mets if "status" in x}),
                "not_ok": len(mr) - len(ok),
            }
        recs.append(rec)
    recs.sort(key=lambda d: tuple("" if x is None else (f"{x:09d}" if isinstance(x, int) else str(x))
                                  for x in d["label"]))
    return recs


def below_optimum(rows: list[dict], tol: float = BELOW_OPT_TOL) -> list[dict]:
    """Rows whose length is below ``L*`` by more than ``tol`` (relative): bugs."""
    return [r for r in rows if r.get("gap_vs_opt") is not None and r["gap_vs_opt"] < -tol]


def _med(t: tuple[float, float, float] | None) -> float | None:
    return None if t is None else t[0]


def _label_str(lab: tuple) -> str:
    fam, size, seed = lab
    return f"{fam} n={size} s={seed}" if fam != "trap" else f"trap {size}"


def render_milestone(rows: list[dict], source: str = "", reference: str = "vg_sweep",
                     githash: str | None = None) -> str:
    recs = milestone_records(rows, reference)
    gh = githash if githash is not None else git_hash()
    n_ok = sum(1 for r in rows if r.get("status") == "ok")
    out = [
        f"<!-- AUTO-GENERATED by analysis/tables.py @ {gh} -- do not edit by hand. -->",
        f"<!-- Regenerate: .venv/bin/python analysis/tables.py milestone {source} --out <this file> -->",
        "",
        "# Week-3 milestone results (tuning seeds)",
        "",
        f"Source: `{source}` — {len(rows)} rows, {n_ok} ok, {len(recs)} instances. "
        f"L\\* = `{reference}` (exact visibility-graph oracle). "
        "gap = (L − L\\*)/L\\*. PRM\\*: median [IQR] over method seeds. "
        "GCS: L = rounded upper bound (UB), LB = convex relaxation. Times in ms (median).",
        "",
        "## Path length and optimality gap",
        "",
        "| Instance | L\\* | L_gcs CDT | gap CDT | LB CDT | L_gcs HM | gap HM | LB HM "
        "| L_prm median [IQR] | gap PRM\\* median [IQR] | PRM\\* found |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for d in recs:
        c, hm, p = d["gcs_cdt"], d["gcs_hm"], d["prmstar"]
        out.append(
            f"| {_label_str(d['label'])} | {fmt(d['L_star'])} "
            f"| {fmt(_med(c['length']))} | {fmt_pct(_med(c['gap']))} | {fmt(c['lb'])} "
            f"| {fmt(_med(hm['length']))} | {fmt_pct(_med(hm['gap']))} | {fmt(hm['lb'])} "
            f"| {fmt_med_iqr(p['length'])} | {fmt_med_iqr(p['gap'], fmt_pct)} | {p['n_found']}/{p['n_runs']} |"
        )
    out += [
        "",
        "## Regions and times (ms, median)",
        "",
        "| Instance | n | #regions CDT | #regions HM | VG off | VG on | CDT off | CDT on | HM off | HM on "
        "| PRM\\* off | PRM\\* on |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for d in recs:
        v, c, hm, p = d["vg_sweep"], d["gcs_cdt"], d["gcs_hm"], d["prmstar"]
        out.append(
            f"| {_label_str(d['label'])} | {d['n_vertices'] if d['n_vertices'] is not None else '—'} "
            f"| {fmt(c['n_regions'], 0)} | {fmt(hm['n_regions'], 0)} "
            f"| {fmt_ms(v['offline'])} | {fmt_ms(v['online'])} | {fmt_ms(c['offline'])} | {fmt_ms(c['online'])} "
            f"| {fmt_ms(hm['offline'])} | {fmt_ms(hm['online'])} | {fmt_ms(p['offline'])} | {fmt_ms(p['online'])} |"
        )

    # Per-family summary over instances (gap of every row, not of medians).
    out += [
        "",
        "## Summary per family",
        "",
        "| Family | Method | runs | found | not ok | gap median [IQR] | gap max | exact (gap ≤ 1e-6) "
        "| gap_relax median | offline ms | online ms |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    fams = sorted({r.get("family") for r in rows if r.get("family") is not None})
    for fam in fams:
        for m in METHODS:
            rs = [r for r in rows if r.get("family") == fam and method_label(r) == m]
            if not rs:
                continue
            ok = [r for r in rs if r.get("status") == "ok"]
            mets = [r.get("metrics") or {} for r in ok]
            gaps = _vals(r.get("gap_vs_opt") for r in ok)
            exact = sum(1 for g in gaps if g <= BELOW_OPT_TOL)
            out.append(
                f"| {fam} | {m} | {len(rs)} | {sum(1 for x in mets if x.get('found'))} | {len(rs) - len(ok)} "
                f"| {fmt_med_iqr(median_iqr(gaps), fmt_pct)} | {fmt_pct(max(gaps) if gaps else None)} "
                f"| {exact}/{len(gaps)} | {fmt_pct(median(x.get('gap_relax') for x in mets))} "
                f"| {fmt_ms(median(x.get('offline_time_s') for x in mets))} "
                f"| {fmt_ms(median(x.get('online_time_s') for x in mets))} |"
            )

    bad = below_optimum(rows)
    not_ok = [r for r in rows if r.get("status") != "ok"]
    out += ["", "## Checks", ""]
    out.append(f"- Rows with length < L\\* (rel. tol {BELOW_OPT_TOL:g}): **{len(bad)}**"
               + ("" if not bad else " — " + ", ".join(
                   f"{method_label(r)} on {_label_str(_instance_label(r))} seed={r.get('seed')} "
                   f"(gap {r['gap_vs_opt']:.3e})" for r in bad)))
    out.append(f"- Rows not ok (error/timeout): **{len(not_ok)}**"
               + ("" if not not_ok else " — " + ", ".join(
                   f"{method_label(r)} on {_label_str(_instance_label(r))}: {r.get('status')}" for r in not_ok)))
    no_ref = sum(1 for d in recs if d["L_star"] is None)
    out.append(f"- Instances without an L\\* reference row: **{no_ref}**")
    return "\n".join(out) + "\n"


# --------------------------------------------------------------------------- #
# E1 partial table (W4-C6, LaTeX)
# --------------------------------------------------------------------------- #

E1_FAMILY_ORDER = ("random_convex", "random_nonconvex", "maze", "trap")
E1_METHOD_ORDER = ("vg_sweep", "vg_naive", "gcs_cdt", "gcs_hm", "gcs_trapezoid", "gcs_boxes",
                   "gcs_micp_cdt", "gcs_micp_hm", "gcs_micp_trapezoid", "gcs_micp_boxes", "prmstar")
E1_DEFAULT_OUT = ROOT / "report" / "tables" / "e1_partial.tex"
_UNSET = object()
_FAMILY_TEX = {"random_convex": "Random convex", "random_nonconvex": "Random non-convex",
               "maze": "Maze", "trap": "Trap maps"}


def run_success(row: dict) -> bool:
    """Correct answer of one run (needs :func:`add_reference` first).

    ``ok`` and ``found`` on a feasible (or unreferenced) instance; ``ok`` and
    not ``found`` on a certified infeasible one (``L* = inf``). Errors and
    timeouts are failures (censored rows count, never dropped).
    """
    if row.get("status") != "ok":
        return False
    found = bool((row.get("metrics") or {}).get("found"))
    ls = row.get("L_star")
    if ls is not None and math.isinf(ls):
        return not found
    return found


def _order_key(x: Any, order: tuple) -> tuple:
    return (order.index(x), "") if x in order else (len(order), str(x))


def _size_key(r: dict) -> Any:
    """Family-size cell: the size, or the trap name for trap maps."""
    return r.get("instance_name") if r.get("family") == "trap" else r.get("size")


def e1_records(rows: list[dict], reference: str = "vg_sweep") -> list[dict]:
    """One record per (family, size, method label) with median [IQR] statistics.

    Keys: ``family``, ``size``, ``method``, ``n_runs``, ``n_ok``, ``n_maps``,
    ``success`` (fraction of runs, :func:`run_success`), and ``(median, q1, q3)``
    tuples (or ``None``) for ``gap`` (gap vs ``L*``, ok rows with a finite
    reference), ``offline``/``online`` (s), ``n_regions`` and ``peak_mb``
    (child peak RSS in MB, every row that reported it).
    """
    add_reference(rows, reference)
    groups: dict[tuple, list[dict]] = defaultdict(list)
    for r in rows:
        groups[(r.get("family"), _size_key(r), method_label(r))].append(r)
    recs = []
    for (fam, size, m), rs in groups.items():
        ok = [r for r in rs if r.get("status") == "ok"]
        mets = [r.get("metrics") or {} for r in ok]
        recs.append({
            "family": fam, "size": size, "method": m,
            "n_runs": len(rs), "n_ok": len(ok),
            "n_maps": len({r.get("instance_hash") for r in rs}),
            "success": sum(map(run_success, rs)) / len(rs),
            "gap": median_iqr(r.get("gap_vs_opt") for r in ok),
            "length": median_iqr(_length(r) for r in ok),
            "offline": median_iqr(x.get("offline_time_s") for x in mets),
            "online": median_iqr(x.get("online_time_s") for x in mets),
            "n_regions": median_iqr(x.get("n_regions") for x in mets),
            "peak_mb": median_iqr(None if r.get("peak_rss_bytes") is None else r["peak_rss_bytes"] / 2**20
                                  for r in rs),
        })
    recs.sort(key=lambda d: (_order_key(d["family"], E1_FAMILY_ORDER),
                             (0, d["size"], "") if isinstance(d["size"], (int, float)) else (1, 0, str(d["size"])),
                             _order_key(d["method"], E1_METHOD_ORDER)))
    return recs


_TEX_ESC = {"\\": r"\textbackslash{}", "&": r"\&", "%": r"\%", "$": r"\$", "#": r"\#", "_": r"\_",
            "{": r"\{", "}": r"\}", "~": r"\textasciitilde{}", "^": r"\^{}"}


def tex_escape(s: Any) -> str:
    return "".join(_TEX_ESC.get(c, c) for c in str(s))


def _tex_num(x: float | None, nd: int) -> str:
    if x is None:
        return "--"
    if math.isinf(x):
        return r"$\infty$"
    return f"{x:.{nd}f}"


def _tex_ms(x: float | None) -> str:
    if x is None:
        return "--"
    ms = 1000.0 * x
    return f"{ms:.3f}" if abs(ms) < 1.0 else (f"{ms:.1f}" if abs(ms) < 1000 else f"{ms:.0f}")


def _tex_med_iqr(t: tuple[float, float, float] | None, f) -> str:
    if t is None:
        return "--"
    m, q1, q3 = t
    return f"{f(m)} {{\\scriptsize[{f(q1)}, {f(q3)}]}}"


def render_e1_partial(rows: list[dict], source: str = "", reference: str = "vg_sweep",
                      githash: str | None = None) -> str:
    """LaTeX (booktabs) E1 table: one ``table`` per family, rows = size x method.

    Cells are median [IQR] over all runs of the cell (maps x seeds or
    repeats). Works on any subset of the E1 rows (partial runs).
    """
    recs = e1_records(rows, reference)
    gh = githash if githash is not None else git_hash()
    n_ok = sum(1 for r in rows if r.get("status") == "ok")
    bad = below_optimum(rows)
    n_maps = len({r.get("instance_hash") for r in rows})
    out = [
        f"% AUTO-GENERATED by analysis/tables.py @ {gh}: do not edit",
        f"% Regenerate: .venv/bin/python analysis/tables.py e1 {source} --out <this file>",
        f"% Source: {source} -- {len(rows)} rows, {n_ok} ok, {len(rows) - n_ok} not ok (censored), "
        f"{n_maps} instances. Reference L* = {reference}.",
        f"% Checks: rows with length < L* (rel. tol {BELOW_OPT_TOL:g}): {len(bad)}; "
        f"instances without a reference row: "
        f"{len({r.get('instance_hash') for r in rows if r.get('L_star') is None})}.",
        "% Needs \\usepackage{booktabs}.",
    ]
    fams = sorted({d["family"] for d in recs}, key=lambda f: _order_key(f, E1_FAMILY_ORDER))
    for fam in fams:
        fr = [d for d in recs if d["family"] == fam]
        size_head = "Map" if fam == "trap" else ("Cells" if fam == "maze" else "$n$")
        out += [
            "",
            "\\begin{table}[tbp]",
            "\\centering",
            f"\\caption{{E1 (partial): {tex_escape(_FAMILY_TEX.get(fam, fam))}. Median [IQR] over all runs "
            "of a cell (maps $\\times$ seeds). Gap $=(L-L^*)/L^*$; success = correct answer "
            "(path found, or no path on an infeasible map), errors and time-outs count as failures; "
            "peak memory = child peak RSS.}",
            f"\\label{{tab:e1-partial-{tex_escape(fam).replace(chr(92) + '_', '-')}}}",
            "\\scriptsize",
            "\\setlength{\\tabcolsep}{3pt}",
            "\\begin{tabular}{@{}llrrlllll@{}}",
            "\\toprule",
            f"{size_head} & Method & Runs & Succ.\\ (\\%) & Gap (\\%) & Offline (ms) & Online (ms) "
            "& \\#Regions & Peak (MB) \\\\",
            "\\midrule",
        ]
        prev: Any = _UNSET
        for d in fr:
            new_cell = d["size"] != prev
            if new_cell and prev is not _UNSET:
                out.append("\\midrule")
            size_txt = tex_escape(d["size"]) if new_cell else ""
            prev = d["size"]
            gap = None if d["gap"] is None else tuple(100.0 * g for g in d["gap"])
            out.append(
                f"{size_txt} & {tex_escape(d['method'])} & {d['n_runs']} & {100.0 * d['success']:.1f} "
                f"& {_tex_med_iqr(gap, lambda x: _tex_num(x, 2))} "
                f"& {_tex_med_iqr(d['offline'], _tex_ms)} & {_tex_med_iqr(d['online'], _tex_ms)} "
                f"& {_tex_med_iqr(d['n_regions'], lambda x: _tex_num(x, 0))} "
                f"& {_tex_med_iqr(d['peak_mb'], lambda x: _tex_num(x, 0))} \\\\"
            )
        out += ["\\bottomrule", "\\end{tabular}", "\\end{table}"]
    if not recs:
        out += ["", "% (no rows yet)"]
    return "\n".join(out) + "\n"


# --------------------------------------------------------------------------- #
# CLI
# --------------------------------------------------------------------------- #


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Build result tables from runner JSONL.")
    sub = ap.add_subparsers(dest="cmd", required=True)
    m = sub.add_parser("milestone", help="W3 milestone table (markdown)")
    m.add_argument("jsonl", help="runner output (JSONL)")
    m.add_argument("--out", help="write markdown here (default: stdout)")
    m.add_argument("--reference", default="vg_sweep", help="method giving L* (default vg_sweep)")
    e = sub.add_parser("e1", help="E1 partial table (LaTeX, booktabs)")
    e.add_argument("jsonl", help="runner output (JSONL); partial files are fine")
    e.add_argument("--out", default=str(E1_DEFAULT_OUT),
                   help="write LaTeX here (default report/tables/e1_partial.tex; '-' = stdout)")
    e.add_argument("--reference", default="vg_sweep", help="method giving L* (default vg_sweep)")
    args = ap.parse_args(argv)

    if args.cmd == "e1":
        tex = render_e1_partial(load_rows(args.jsonl), source=args.jsonl, reference=args.reference)
        if args.out == "-":
            sys.stdout.write(tex)
        else:
            Path(args.out).parent.mkdir(parents=True, exist_ok=True)
            Path(args.out).write_text(tex, encoding="utf-8")
            print(f"wrote {args.out}", file=sys.stderr)
        return 0

    if args.cmd == "milestone":
        rows = load_rows(args.jsonl)
        md = render_milestone(rows, source=args.jsonl, reference=args.reference)
        if args.out:
            Path(args.out).parent.mkdir(parents=True, exist_ok=True)
            Path(args.out).write_text(md, encoding="utf-8")
            print(f"wrote {args.out}", file=sys.stderr)
        else:
            sys.stdout.write(md)
    return 0


if __name__ == "__main__":
    sys.exit(main())
