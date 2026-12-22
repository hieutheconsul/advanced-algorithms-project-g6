# Advanced Algorithms — Group 6
**Topic 3: Geometry-guided path planning in 2D**

## Current scope (frozen 23 December 2026)

Four algorithms are in scope for the **same** point-robot problem:
1. **Visibility Graph + A\*** — primary exact-length baseline: `src/visibility_graph.py` (Hiếu).
2. **Partial FPP** — safe boxes + polygonal waypoint optimisation: `src/fpp.py` (Thư).
3. **GCS** — one fixed convex decomposition and solver configuration: `src/gcsplan/gcs/` (Toàn; configuration **still to be selected**).
4. **PRM\*** — `src/gcsplan/prm/` (Toàn).

**Paper reproduction: FPP only.** Replicate the selected portions of *Fast Path Planning Through Large Collections of Safe Boxes*, then apply this implementation to the common robot-planning benchmark and compare all four algorithms. GCS is an independent method, **not** a second paper reproduction.

### Maps and metrics
- Target benchmark: **30 generated 2D maps with axis-aligned rectangular obstacles**, 10 simple, 10 cluttered, 10 narrow/maze. Each map must have fixed geometry, start and goal, and must be evaluated by all four methods.
- The existing `instances/M01_*.json`–`M04_*.json` are **retained as illustrations and sanity checks**, not replacements for the 30-map benchmark.
- **Status at cleanup:** only M01–M04 are tracked under `instances/`; the shared 30-map dataset, its configuration and final results must still be added/verified by the team.
- Record success/failure (do not drop failures), collision validity, path length, gap against the VG baseline, offline/online/total time, seeds, parameters and machine/software versions.
- Collision policy **retains the team's original rule**: obstacle interiors are forbidden; boundary contact is allowed. The benchmark should avoid touching obstacles / zero-width passages so that the GCS kernel's additional slit rule does not give a different answer. Verify this condition on generated maps and test all four outputs with the agreed validator; this is **not yet a claim that the two kernels are identical**.

### Explicitly out of scope for the final report
E1 (273-map/full-run plan), E2–E6, standalone scaling/profiling/ablation, solver/decomposition comparison studies, GCS/FPP-lite paper reproduction, and cross-check result tables. Source modules needed by the algorithms or CI remain in place even when their optional experiments are not reported. Historic artefacts and earlier LaTeX drafts are stored under `archive/` and are **not** final evidence.

FPP's existing 25/100/400-box paper comparison remains in scope **as part of the chosen FPP reproduction**, not as an E2 experiment.

## Repository layout
```text
instances/                  Four original case-study JSON maps; 30-map set pending
src/geometry.py              Team collision checker
src/visibility_graph.py      Hiếu's VG + A* baseline
src/fpp.py                   Thư's partial FPP
src/gcsplan/                 Toàn's GCS and PRM*, plus runner infrastructure
experiments/run_single.py    Run a team method on one JSON map
experiments/run.py           Run YAML experiment configs with the common framework
experiments/configs/         Current smoke / integration configs; some legacy files retained for tests
analysis/                    Shared result-processing code (legacy modules retained for test compatibility)
results/                     Current benchmark/reproduction outputs
report/sections/*.md         Authoritative report content in Markdown
report/figures/              Figures actually used by current report
docs/fpp_scope.md            FPP reproduction detail (review and update as needed)
docs/REPRODUCE.md            Current reproducibility quick start
archive/                     Out-of-scope files, old plans, LaTeX draft, old results
```

## Setup and smoke tests
Python 3.12:
```bash
python3.12 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
pip install -e .
python -m pytest -q
```

Single-map examples (run from repository root):
```bash
python -m experiments.run_single --map instances/M01_simple.json --method visibility
python -m experiments.run_single --map instances/M01_simple.json --method fpp
python -m experiments.run_single --map instances/M01_simple.json --method prm_star --seed 42
```
The GCS algorithm uses the YAML experiment runner (`experiments/run.py CONFIG.yaml`) and its registered method `gcs`. The 30-map four-method configuration is pending from Toàn; **do not use legacy E1/E2 configs for the final figures**.

## Team workflow and ownership
- **Hiếu:** VG baseline, map/collision contract, report consolidation, video editing and submission.
- **Thư:** FPP implementation, path QA, FPP-only paper reproduction and section.
- **Toàn:** GCS (choose one fixed configuration), PRM*, common benchmark protocol, final raw/summary results, corresponding report sections.
- Make short commits on personal branches and open a pull request into `main`. Do not `git add .` when drafts or generated data are present.
- Finish authored report sections in **Markdown**; use LaTeX syntax within Markdown for mathematics. The earlier LaTeX document has been archived. Compile/export the final PDF after consolidating the Markdown sections.
- Keep `archive/` for provenance. **Do not copy old benchmark claims from it into the final report.**

**Submission:** verify the course LMS deadline (internal target: 24 December 2026); deliver reproducible code, PDF, and a 15–20 minute video in which each member presents for at least five minutes. Include bibliography, team contributions and AI-use disclosure.
