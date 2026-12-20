# Geometry-Guided Path Planning — Topic 3

Advanced Algorithms course project — **partial reproduction** of [Fast Path Planning Through Large Collections of Safe Boxes](https://arxiv.org/abs/2305.01072), compared with Visibility Graph + A* and PRM*.

**Status: starter repository.** Visibility Graph + A* and PRM* are educational prototypes, not validated research-grade algorithms. **FPP is not implemented yet**; no experimental results are claimed.

## Ownership

| Member | Main responsibility | Supporting responsibility |
|---|---|---|
| Hiếu | `src/geometry.py`, `src/visibility_graph.py`, `instances/` | report integration, video edit, submission |
| Thư | `src/fpp.py`, `experiments/reproduce_fpp.py` | partial FPP reproduction and theory |
| Toàn | `src/prm_star.py`, `experiments/run.py`, `experiments/analyze.py` | Git setup, experiments, results, README |

## Setup

```bash
python -m venv .venv
# macOS/Linux: source .venv/bin/activate
# Windows: .venv\Scripts\activate
pip install -r requirements.txt
```

## Run available baselines

```bash
python -m experiments.run --map instances/M01_simple.json --method visibility
python -m experiments.run --map instances/M01_simple.json --method prm_star --seed 42
python -m pytest -q
```

FPP raises `NotImplementedError` until Thư implements and validates it.

## Common interface

Each method exports `solve(instance: dict, seed: int = 42) -> dict` with keys `success`, `path`, `path_length`, `offline_time`, `online_time`, `n_regions`, `status`. Paths contain ordered 2D coordinates from start to goal. Failed queries return an empty path and a null length. `n_regions` is FPP-specific.

Robot is a point. Maps are bounded rectangles with polygonal obstacles. Obstacle interiors are forbidden; touching obstacle boundaries is allowed. Length is Euclidean polyline length. Timing: report preprocessing separately from query execution, and disclose exact per-method measurement boundary.

## Shared maps and visualization

- Map contract and collision rules: [`instances/README.md`](instances/README.md); schema: [`instances/schema.json`](instances/schema.json).
- M03 has offset start/goal so the 2-unit passage requires a bent path.
- M04 is a seven-obstacle zigzag/clutter stress test, not tuned to any one method.
- Render all maps: `python -m src.visualization --all`.
- Render Visibility Graph paths: `python -m src.visualization --all --method visibility`.
- Validate maps and shared collision policy: `python -m pytest -q tests/test_geometry.py`.

## Experiments

- Shared instances: `M01_simple`, `M02_cluttered`, `M03_narrow_passage`, `M04_complex_maze`; use the same start/goal and collision conventions.
- PRM* should run with recorded independent seeds, targeting 50–100 repeated runs per instance.
- Compute gap (%) versus the collision-free Visibility Graph shortest-path length on the **same geometry**: `100*(L_method-L_visibility)/L_visibility` where defined.
- Keep failed runs; save machine details and random seeds. Do not fabricate results or claim optimality certificates absent from code.
- FPP paper target: safe-box overlaps, polygonal path optimization, and a reduced Section VII-B scaling study. Smooth/Bézier phase is explicitly excluded. A centroid graph alone is not FPP.

## Deliverables

PDF report, 15–20 minute video (each person at least 5 minutes), runnable source/README/tests, raw experimental data, contribution declaration and AI-use statement.

**Verify LMS due date:** course instructions require submission at least two days before the final exam; the group's proposed 24 December date may not be the effective deadline.

## Git workflow

Use personal branches `hieu`, `thu`, `toan` and short PRs into `main` after review. Do not push unfinished features directly to main. Each student should contribute their own Git commits.

## Academic integrity

Reference implementations may be used to cross-check, but should not replace team-written core algorithms. Declare all AI assistance and external libraries in the final report.
