# Geometry-Guided Path Planning — Topic 3 (Advanced Algorithms, Group 6)

🔗 **Repository:** https://github.com/hieutheconsul/advanced-algorithms-project-g6

Course project for **Advanced Algorithms (Graduate CS)** — partial reproduction of *Fast Path Planning Through Large Collections of Safe Boxes* (Marcucci et al., 2024), benchmarked against **Visibility Graph + A\*** and **PRM\*** on a shared suite of 2D polygonal environments (`M01`–`M04`).

> **Status:** Starter / active development repository. Visibility Graph + A\* and PRM\* are educational prototypes, not validated research-grade algorithms. FPP raises `NotImplementedError` until implementation and validation are completed; no experimental results are claimed until verified.

---

## 1. Repository Structure

```text
advanced-algorithms-project-g6/
├── docs/
│   └── fpp_scope.md            # FPP reproduction scope & small-scale §VII-B validation (Thư)
├── instances/                  # 4 shared 2D polygonal benchmark maps M01–M04 (.json), schema & rules
├── src/                        # Core algorithm implementations & shared utilities
│   ├── geometry.py             # Shared collision checking & map validation policy
│   ├── visibility_graph.py     # Visibility Graph + A* (Hiếu)
│   ├── fpp.py                  # Fast Path Planning — Offline + Polygonal Phase (Thư)
│   ├── prm_star.py             # PRM* (Toàn)
│   └── visualization.py        # Map and shortest-path rendering utilities
├── experiments/                # Unified runners & statistical benchmark scripts
│   ├── run.py                  # Single-run executor for any algorithm on a given map
│   ├── benchmark_visibility.py # Repeated-run benchmark (30 runs) for median / Q1 / Q3 stats
│   ├── reproduce_fpp.py        # FPP §VII-B small-scale scaling study (K = 25, 100, 400)
│   └── analyze.py              # Result aggregation & gap analysis
├── results/                    # Raw experiment outputs (.csv, incl. fpp_scaling.csv) and generated plots
├── tests/                      # Unit tests (geometry, collision policy, VisGraph, FPP, PRM*)
├── report/
│   ├── sections/               # Report sections (.md / PDF), numbered by section order
│   └── figures/                # Final figures and charts (incl. fpp_M01_M04_paths.png, fpp_scaling.png)
└── requirements.txt            # Python dependencies (numpy, scipy, Shapely, matplotlib, pytest)
```

---

## 2. Team Ownership & Branches

| Member | Branch | Main Responsibility | Supporting Responsibility |
| :--- | :--- | :--- | :--- |
| **Hiếu** | `hieu` | `src/geometry.py`, `src/visibility_graph.py`, `instances/` | Report integration, video editing, submission |
| **Thư** | `thu` | `src/fpp.py`, `experiments/reproduce_fpp.py` | Partial FPP reproduction and theoretical analysis |
| **Toàn** | `toan` | `src/prm_star.py`, `experiments/run.py`, `experiments/analyze.py` | Git setup, experiments, results, README |

* `main`: Protected shared branch containing reviewed and merged code — **do not code or push unfinished features directly to `main`**.

---

## 3. Setup & Quick Start

### Environment Setup
```bash
python -m venv .venv
# macOS / Linux:
source .venv/bin/activate
# Windows:
.venv\Scripts\activate

pip install -r requirements.txt
```

### Run Available Baselines & Tests
```bash
# Single run on a specific map
python -m experiments.run --map instances/M01_simple.json --method visibility
python -m experiments.run --map instances/M01_simple.json --method prm_star --seed 42

# Statistical benchmark (30 repeated runs for median, Q1, Q3)
python -m experiments.benchmark_visibility

# Run unit test suite
python -m pytest -q
python -m pytest -q tests/test_geometry.py
```

### Visualization
```bash
# Render all shared maps
python -m src.visualization --all

# Render Visibility Graph shortest paths on all maps
python -m src.visualization --all --method visibility
```

---

## 4. Common Interface & Environment Contract

All algorithms share the exact same maps in `instances/`, collision checker in `src/geometry.py`, and runner entry point in `experiments/run.py`:

* **Function signature:** Each method exports:
  ```python
  solve(instance: dict, seed: int = 42) -> dict
  ```
* **Return dictionary keys:** `success`, `path`, `path_length`, `offline_time`, `online_time`, `n_regions`, `status`.
  * `path`: Ordered list of 2D coordinates from `start` to `goal`. Failed queries return `path = []` and `path_length = None`.
  * `n_regions`: FPP-specific (number of safe boxes); `None` for other methods.
* **Geometry & Collision Policy:**
  * Robot is modeled as a point; maps are bounded rectangles with polygonal obstacles.
  * Obstacle interiors are strictly forbidden; touching obstacle edges/vertices is allowed.
  * Path length is the exact Euclidean polyline length.
  * Map contract and schema are documented in `instances/README.md` and `instances/schema.json`.
* **Timing:** Report preprocessing (`offline_time`) separately from query execution (`online_time`), and disclose exact per-method measurement boundaries.

---

## 5. Shared Benchmark Maps & Experimental Protocol

### Shared Maps (`instances/`)
* `M01_simple`: Single central obstacle sanity check.
* `M02_cluttered`: Multi-obstacle cluttered environment.
* `M03_narrow_passage`: Offset start/goal forcing a bent path through a 2-unit narrow corridor.
* `M04_complex_maze`: Seven-obstacle zigzag/clutter stress test (not tuned to any single method).

### Evaluation Rules
* **Repeated Runs:**
  * Visibility Graph: 30 runs per map (via `experiments/benchmark_visibility.py`) to report median, Q1, and Q3 timing.
  * PRM\*: Target **50–100 repeated runs** per instance with recorded independent random seeds.
* **Optimality Gap (%):** Computed against the collision-free Visibility Graph shortest-path length on the exact same geometry:
  $$\text{Gap (\%)} = 100 \times \frac{L_{\text{method}} - L_{\text{visibility}}}{L_{\text{visibility}}}$$
* **FPP Reproduction Scope:**
  * **Included:** Safe-box overlap line graph (§III), continuous polygonal path optimization (§IV), and a reduced-scale Section VII-B scaling study. *(A centroid graph alone is not FPP.)*
  * **Excluded:** Smooth/Bézier phase (§V), 3D quadrotor experiment (§VII-C), and MIQP benchmarks (§VII-D).
* **Data Integrity:** Keep failed runs; record machine specs and random seeds. Do not fabricate results or claim optimality/lower-bound certificates absent from the implemented code.

---

## 6. Collaboration & Git Workflow

1. **Personal Branches & PRs:** Work on your personal branch (`hieu`, `thu`, `toan`) and open short Pull Requests into `main` for review. Every member must contribute their own Git commits.
2. **Shared Module Changes:** Notify the entire team **before** modifying `src/geometry.py`, `experiments/run.py`, or any JSON map in `instances/`, as changes affect all three algorithms.
3. **Report Organization:**
   * Place drafted report sections (numbered sequentially) in `report/sections/`.
   * Save all final report plots/charts in `report/figures/`.
4. **Keep the Repo Clean:** Never commit `.venv/`, `__pycache__/`, draft screenshots, or unnecessary temporary files.

---

## 7. Deliverables & Academic Integrity

* **Deliverables:** PDF report, 15–20 minute presentation video (at least 5 minutes per member), runnable source code / README / unit tests, raw experimental data, team contribution declaration, and AI-use statement.
* **Deadline Check:** Course instructions require submission via LMS at least **2 days before the final exam** — verify the official LMS due date (the group's internal target of 24 December may differ from the effective deadline).
* **Academic Integrity:** Official reference implementations may be consulted for cross-checking only and must **not** replace team-written core algorithms. All external libraries and AI assistance must be explicitly declared in the final report.
