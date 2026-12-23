# Advanced Algorithms — Group 6
## Topic 3: Geometry-Guided Path Planning in 2D

> **Scope Freeze Date:** 23 December 2026  
> **Internal Submission Target:** 24 December 2026

---

## 1. Project Scope & Algorithms

Four algorithms are evaluated on the same 2D point-robot shortest-path problem:

| # | Algorithm | Role in Project | Source Path | Owner |
| :-: | :--- | :--- | :--- | :--- |
| 1 | **Visibility Graph + A\*** | Primary exact-length baseline ($L^*$) | `src/visibility_graph.py` | Hiếu |
| 2 | **Partial FPP** | Safe boxes + polygonal waypoint optimization (**Primary Paper Reproduction**) | `src/fpp.py` | Thư |
| 3 | **GCS** | Independent method (one fixed convex decomposition & solver config) | `src/gcsplan/gcs/` | Toàn |
| 4 | **PRM\*** | Sampling-based baseline | `src/gcsplan/prm/` | Toàn |

* **Paper Reproduction Policy (FPP Only):** We replicate selected portions of *Fast Path Planning Through Large Collections of Safe Boxes* (Marcucci et al., 2024)—including its $K \in \{25, 100, 400\}$ box-scaling comparison—and apply the exact same implementation to the shared 30-map benchmark. **GCS is an independent method, not a second paper reproduction.**

### Explicitly Out of Scope (Final Report)
* Legacy `E1` (273-map/full-run plan), `E2`–`E6`, standalone scaling/profiling/ablation studies, solver/decomposition comparisons, GCS/FPP-lite paper reproduction, and cross-check result tables.
* *Note:* Source modules required by the algorithms or CI remain in the repository even when optional experiments are unreported. Historic artefacts and earlier LaTeX drafts are kept under `archive/` for provenance only—**do not cite or copy old claims from `archive/` into the final report.**

---

## 2. Benchmark Maps, Metrics & Collision Policy

* **Target Benchmark (30 Maps):** 30 generated 2D maps with axis-aligned rectangular obstacles (**10 Simple**, **10 Cluttered**, **10 Narrow/Maze**). Each map has fixed geometry, start, and goal, and must be evaluated by all four methods.
* **Case-Study Maps (`M01`–`M04`):** `instances/M01_*.json`–`M04_*.json` are retained as visual illustrations and sanity checks, not replacements for the 30-map benchmark. *(Status at cleanup: only `M01`–`M04` are tracked in `instances/`; the shared 30-map dataset, config, and final results are added/verified by the team.)*
* **Required Metrics:** Record success/failure (**do not drop failures**), collision validity, path length, optimality gap vs. Visibility Graph ($L^*$), offline/online/total runtime, random seeds, parameters, and machine/software versions.
* **Collision Policy:** Obstacle interiors are forbidden; boundary contact is allowed. Generated maps should avoid touching obstacles / zero-width passages so that the GCS kernel's slit rule does not diverge from `src/geometry.py`. Always verify all four methods' outputs with the agreed validator.

---

## 3. Repository Layout

```text
advanced-algorithms-project-g6/
├── instances/                # M01–M04 case-study JSON maps (+ shared 30-map benchmark)
├── src/
│   ├── geometry.py           # Shared team collision validator
│   ├── visibility_graph.py   # Hiếu: Visibility Graph + A* baseline
│   ├── fpp.py                # Thư: Partial FPP (Offline §III + Online Polygonal §IV)
│   └── gcsplan/              # Toàn: GCS, PRM*, and shared runner infrastructure
├── experiments/
│   ├── run_single.py         # Run one method on a single JSON map
│   ├── run.py                # Run YAML experiment configs via the common framework
│   ├── reproduce_fpp.py      # Thư: FPP §VII-B scaling reproduction (K = 25/100/400)
│   ├── qa_fpp_benchmark30.py # Thư: FPP 30-map QA validation script
│   └── configs/              # Smoke / integration YAML configs (avoid legacy E1/E2)
├── analysis/                 # Shared result-processing utilities
├── results/                  # Current benchmark & reproduction CSV outputs
├── report/
│   ├── sections/*.md         # Authoritative report content (Markdown + LaTeX math)
│   └── figures/              # Final figures referenced by the report
├── docs/
│   ├── fpp_scope.md          # Detailed FPP reproduction scope (included/excluded)
│   └── REPRODUCE.md          # Reproducibility quick start
└── archive/                  # Out-of-scope files, legacy plans, old LaTeX draft & results
```

---

## 4. Setup & Usage Guide

### Step 1: Environment Setup (Python 3.12+)

**Windows (PowerShell):**
```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
pip install -e .
```

**macOS / Linux:**
```bash
python3.12 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
pip install -e .
```

### Step 2: Run Smoke Tests
Verify the installation and core modules from the repository root:
```bash
python -m pytest -q
```

### Step 3: Run Single-Map Examples
Run individual algorithms on a JSON map (from repository root):
```bash
# Visibility Graph + A*
python -m experiments.run_single --map instances/M01_simple.json --method visibility

# Partial FPP
python -m experiments.run_single --map instances/M01_simple.json --method fpp

# PRM* (with fixed seed)
python -m experiments.run_single --map instances/M01_simple.json --method prm_star --seed 42
```

### Step 4: Run Batch Experiments (GCS & 4-Method Benchmark)
The `gcs` method and multi-map benchmarks use the YAML runner:
```bash
python -m experiments.run experiments/configs/<CONFIG_NAME>.yaml
```
> **Important:** Use only the current 30-map four-method config (provided by Toàn). Do **not** use legacy `E1`/`E2` configs for final report figures.

### Step 5: Run FPP Paper Reproduction & 30-Map QA
```bash
# FPP §VII-B scaling reproduction (K = 25, 100, 400 -> results/paper_repro.csv)
python -m experiments.reproduce_fpp

# FPP 30-map QA validation (-> results/fpp_benchmark30_qa.csv)
python -m experiments.qa_fpp_benchmark30
```

---

## 5. Team Workflow & Submission Checklist

### Ownership
* **Hiếu:** VG baseline, map/collision contract, report consolidation, video editing, and final submission.
* **Thư:** Partial FPP implementation, path QA, FPP-only paper reproduction ($K = 25/100/400$), and corresponding report sections.
* **Toàn:** GCS (one fixed configuration), PRM\*, common benchmark protocol, final raw/summary results, and corresponding report sections.

### Git & Report Rules
* Work on personal branches with short, focused commits and open a Pull Request into `main`.
* **Avoid `git add .`** when untracked drafts or temporary generated data are present; stage specific files instead.
* Author all report sections in Markdown (`report/sections/*.md`) using LaTeX syntax for math; export the final PDF only after consolidating all Markdown sections.

### Final Deliverables (Target: 24 December 2026)
- [ ] Reproducible codebase & verified results (`results/`).
- [ ] Final consolidated PDF report (including IEEE bibliography, team contributions, and AI-use disclosure).
- [ ] 15–20 minute presentation video (**at least 5 minutes per member**).
