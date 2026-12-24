"""Assemble the editable report sections in an explicit numeric order.

Run: python3 report/build_final_report.py
Check: python3 report/build_final_report.py --check
"""
from __future__ import annotations

import argparse
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REPORT = ROOT / "report"
SECTIONS = REPORT / "sections"
OUTPUT = REPORT / "final_report.md"

ORDER = (
    ("01_introduction.md", "Introduction"),
    ("02_related_work_and_paper_reproduction_scope.md", "Related Work and FPP Reproduction Scope"),
    ("03_problem_formulation.md", "Problem Formulation"),
    ("04_visibility_graph_astar.md", "Visibility Graph + A*"),
    ("05_algorithm2_partial_fpp.md", "Partial FPP"),
    ("06_gcs.md", "Graphs of Convex Sets (GCS)"),
    ("07_prm_star.md", "Probabilistic Roadmap* (PRM*)"),
    ("08_algorithm_analysis_fpp_gcs.md", "Algorithm Analysis"),
    ("09_benchmark_results.md", "Benchmark Results on 30 Maps"),
    ("10_references.md", "FPP Paper Reproduction and Application"),
    ("11_conclusion_and_limitations.md", "Conclusion and Limitations"),
    ("12_references_and_contributions.md", "References, Contributions, and AI-Use Disclosure"),
)

FRONT = '''---
title: "Geometry-Guided Planning in 2D Polygonal Environments"
subtitle: "Advanced Algorithms Group Project · Group 6"
author:
  - "Nguyen Minh Hieu [name/ID confirmation pending]"
  - "Tran Le Minh Thu [name/ID confirmation pending]"
  - "Duong Hua Toan [name/ID confirmation pending]"
date: "[Submission date pending]"
numbersections: false
---

\\newpage

'''

HEADING = re.compile(r"^(#{1,3})\s+(.+?)\s*$")
NUMBER = re.compile(r"^(?:\d+(?:\.\d+)*\.?\s+|Algorithm\s+\d+\s*[:—-]\s*)", re.I)
IMAGE = re.compile(r"!\[[^\]]*\]\(([^)]+)\)")


def clean_heading(text: str) -> str:
    previous = None
    while previous != text:
        previous = text
        text = NUMBER.sub("", text)
    return text.strip()


def section_text(number: int, filename: str, title: str) -> str:
    lines = (SECTIONS / filename).read_text(encoding="utf-8").splitlines()
    result = []
    fenced = False
    seen_top = False
    h2 = h3 = 0
    for line in lines:
        if line.lstrip().startswith("```") or line.lstrip().startswith("~~~"):
            fenced = not fenced
            result.append(line)
            continue
        match = HEADING.match(line) if not fenced else None
        if match:
            hashes, raw = match.groups()
            if len(hashes) == 1:
                if seen_top:
                    raise ValueError(f"extra top-level heading in {filename}: {raw}")
                seen_top = True
                result.append(f"# {number}. {title}")
            elif len(hashes) == 2:
                h2 += 1
                h3 = 0
                result.append(f"## {number}.{h2} {clean_heading(raw)}")
            else:
                if not h2:
                    raise ValueError(f"third-level heading before second-level in {filename}")
                h3 += 1
                result.append(f"### {number}.{h2}.{h3} {clean_heading(raw)}")
        else:
            result.append(line.replace("(../figures/", "(figures/")
                          .replace("(../../results/", "(../results/"))
    if fenced or not seen_top:
        raise ValueError(f"unbalanced code fence or missing title in {filename}")
    return "\n".join(result).strip() + "\n"


def build() -> str:
    found = {p.name for p in SECTIONS.glob("*.md")}
    expected = {filename for filename, _ in ORDER}
    if found != expected:
        raise ValueError(f"section set mismatch: missing={sorted(expected-found)}, extra={sorted(found-expected)}")
    body = "\n".join(section_text(n, file, title) for n, (file, title) in enumerate(ORDER, 1))
    output = FRONT + body
    for target in IMAGE.findall(output):
        if "://" not in target and not (REPORT / target.split("#", 1)[0]).exists():
            raise ValueError(f"missing image from final_report.md: {target}")
    return output


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--check", action="store_true", help="fail if final_report.md differs from sections")
    args = parser.parse_args()
    expected = build()
    if args.check:
        if not OUTPUT.exists() or OUTPUT.read_text(encoding="utf-8") != expected:
            raise SystemExit("final_report.md is stale; run python3 report/build_final_report.py")
    else:
        OUTPUT.write_text(expected, encoding="utf-8")


if __name__ == "__main__":
    main()
