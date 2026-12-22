# Geometry-Guided Path Planning — Topic 3 (Advanced Algorithms, Group 6)

🔗 **Repository:** https://github.com/hieutheconsul/advanced-algorithms-project-g6

Course project for **Advanced Algorithms (Graduate CS)**, Topic 3: shortest collision-free paths for a point robot among 2D polygonal obstacles, comparing
**(a) Visibility Graph + A\*** (exact optimum), **(b) Graphs of Convex Sets (GCS)** over convex decompositions (relaxation lower bound, randomised rounding, exact MICP on small maps) with a partial reproduction of **Fast Path Planning (FPP)** as the paper-reproduction part, and **(c) PRM\***.

> **Status (22/12):** the common experiment framework and the `gcsplan` package (GCS, VG sweep, PRM\*, decompositions, cross-checks, ~2,900 tests) were merged from Toàn's repo with full history; see [`docs/HANDOVER.md`](docs/HANDOVER.md). Team modules in `src/*.py` (geometry, visibility graph, FPP, PRM\* prototype, visualization) are kept unchanged and still work as before.

---

## 1. Why this experiment framework (decision of 22/12)

The course brief requires experiments that meet a common standard (Plan §2.4 / brief §3.3):
fixed seeds with separate tuning and reporting seeds, **≥ 30 instances**, PRM\* with **50–100 runs**, **median + IQR**,
**Wilcoxon / Mann–Whitney with Holm correction**, equal time budgets, and hardware, library/solver versions and the git commit
recorded with every result. The single-map runner could not meet this without rebuilding it, so the team now uses one
framework for all methods:

- **Runner:** `experiments/run.py CONFIG.yaml` (fresh process per run, timeouts, resume, one JSONL row per run with environment + git hash).
- **Methods:** registered in `src/gcsplan/methods.py` (`vg_sweep`, `vg_naive`, `gcs`, `gcs_micp`, `prmstar`, …); the team's VG and FPP are registered as further methods and used as cross-checks.
- **Benchmark:** generated map families (E1: 273 maps = 3 families × 3 sizes × 30 seeds + 3 traps) for statistics; **M01–M04** stay as illustration maps and for path overlays.
- **Statistics & tables:** `analysis/stats.py`, `analysis/tables.py`, generated report numbers `analysis/numbers_tex.py`.
- **Report:** LaTeX in `report/` (`main.tex`, IEEEtran); markdown drafts in `report/sections/*.md` are ported into it.

Every command to reproduce a result is in [`docs/REPRODUCE.md`](docs/REPRODUCE.md).

## 2. Repository structure

```text
src/gcsplan/            # common package: geometry, instances, visgraph, decomp, gcs, prm, crosscheck, methods, experiments
src/*.py                # team modules: geometry.py, visibility_graph.py (Hiếu), fpp.py (Thư), visualization.py
                        # (PRM* is gcsplan.prm; the old prototype src/prm_star.py was removed on 22/12)
experiments/run.py      # common runner (CONFIG.yaml); experiments/configs/*.yaml (e1 frozen, e2_*, milestone, repro_*)
experiments/run_single.py, benchmark_visibility.py, reproduce_fpp.py, visualize_visibility.py   # team scripts
                        # (result analysis = analysis/tables.py + analysis/stats.py; the placeholder experiments/analyze.py was removed on 22/12)
instances/              # M01–M04 shared maps, schema.json, README
analysis/  scripts/     # statistics, tables, figures, profiles; run_e1.sh, progress.py, verify_freeze.sh, ...
tests/                  # common + team tests (team tests renamed test_team_*.py where names clashed)
report/                 # LaTeX report (main.tex, sections/*.tex) + markdown drafts (sections/*.md), figures/, tables/
results/  crosscheck/   # results (raw JSONL git-ignored), cross-check tables (pyvisgraph, OMPL, Drake)
docs/                   # HANDOVER, REPRODUCE, WORKLOG, review_queue, plan, meetings/, project/ (plans), fpp_scope.md
```

**Ownership** (unchanged; code and report sections per member):

| Member | Branch | Main responsibility | Supporting responsibility |
| :--- | :--- | :--- | :--- |
| **Hiếu** | `hieu` | `src/geometry.py`, `src/visibility_graph.py`, `instances/` | Report integration, video editing, submission |
| **Thư** | `thu` | `src/fpp.py`, `experiments/reproduce_fpp.py` | Partial FPP reproduction and theoretical analysis |
| **Toàn** | `toan` | `src/gcsplan/` (GCS, VG sweep, PRM\*, decompositions), common runner, experiments/statistics | Git setup, experiments, results, README |

## 3. Setup (Python 3.12)

Python **3.12** is required on every OS. Core code runs natively on macOS, Linux and Windows.
Drake and OMPL cross-checks (`requirements-extra.txt`) run only on macOS, Linux or WSL2.

> Before your first commit: `git config user.email` must be the email of your GitHub account,
> and on Windows/WSL2 also run `git config --global core.autocrlf input`.

#### macOS / Linux

```bash
git clone git@github.com:hieutheconsul/advanced-algorithms-project-g6.git
cd advanced-algorithms-project-g6
python3.12 -m venv .venv
. .venv/bin/activate
python -m pip install --upgrade pip
pip install -r requirements.txt
pip install -e .
python -c "import gcsplan; print(gcsplan.__version__)"
pytest -q
```

Optional extras (Drake, OMPL, ...):

```bash
pip install -r requirements-extra.txt
```

With [uv](https://docs.astral.sh/uv/) instead of pip (uv downloads Python 3.12 if needed):

```bash
uv venv --python 3.12 .venv
. .venv/bin/activate
uv pip install -r requirements.txt
uv pip install -e .
```

#### Windows (native, core code only)

Install Python 3.12 from python.org (tick "Add python.exe to PATH"), then in PowerShell:

```powershell
git config --global core.autocrlf input
git clone git@github.com:hieutheconsul/advanced-algorithms-project-g6.git advanced-algorithms-project-g6
cd advanced-algorithms-project-g6
py -3.12 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
pip install -r requirements.txt
pip install -e .
python -c "import gcsplan; print(gcsplan.__version__)"
pytest -q
```

If `triangle` fails to install on Windows, record it in `docs/env_check.md` right away and use WSL2.
Do **not** install `requirements-extra.txt` natively on Windows; use WSL2 for that.

#### Windows: WSL2 (for Drake / OMPL cross-checks)

1. In an **administrator** PowerShell, install Ubuntu 24.04 and reboot when asked:

   ```powershell
   wsl --install -d Ubuntu-24.04
   ```

2. Open the "Ubuntu 24.04" terminal, create your Linux user, then install Python 3.12
   (Ubuntu 24.04 ships 3.12; the deadsnakes PPA is the fallback if `python3.12-venv` is missing):

   ```bash
   sudo apt update
   sudo apt install -y git build-essential software-properties-common
   sudo apt install -y python3.12 python3.12-venv python3.12-dev || {
     sudo add-apt-repository -y ppa:deadsnakes/ppa && sudo apt update &&
     sudo apt install -y python3.12 python3.12-venv python3.12-dev; }
   python3.12 --version
   ```

3. Clone **inside the Linux home directory** (`~/`), never under `/mnt/c/...` (about 10x slower I/O
   and broken line endings):

   ```bash
   git config --global core.autocrlf input
   git config --global user.email "<your GitHub email>"
   git config --global user.name "<your GitHub username>"
   mkdir -p ~/source && cd ~/source
   git clone git@github.com:hieutheconsul/advanced-algorithms-project-g6.git advanced-algorithms-project-g6
   cd advanced-algorithms-project-g6
   ```

4. Create the environment and install core + extras:

   ```bash
   python3.12 -m venv .venv
   . .venv/bin/activate
   python -m pip install --upgrade pip
   pip install -r requirements.txt
   pip install -e .
   pip install -r requirements-extra.txt
   python -c "import pydrake, ompl; print('drake + ompl OK')"
   pytest -q
   ```

5. Fill in your row in `docs/env_check.md`.

#### Solvers and licences

- **Clarabel** (SOCP) and **SCIP** via PySCIPOpt (MISOCP) are installed from `requirements.txt` and
  need no licence; CI uses only these.
- **MOSEK** (preferred exact MISOCP solver): each member requests a personal academic licence at
  <https://www.mosek.com/products/academic-licenses/> and places it at `~/mosek/mosek.lic`.
  Never commit `*.lic` files (they are git-ignored).

#### Reported timings

All reported timings run single-threaded on the designated timing machine:

```bash
export OMP_NUM_THREADS=1
```


## 4. Quick start

```bash
# common framework
.venv/bin/python -m pytest -q                                            # all tests (common + team)
.venv/bin/python experiments/run.py experiments/configs/smoke.yaml       # small end-to-end run
.venv/bin/python experiments/run.py experiments/configs/e1.yaml --dry-run
./scripts/run_e1.sh                                                       # E1 on the timing machine (resumable)
.venv/bin/python scripts/progress.py                                      # progress / ETA

# team scripts (unchanged behaviour)
python -m experiments.run_single --map instances/M01_simple.json --method visibility
python -m experiments.run_single --map instances/M01_simple.json --method prm_star --seed 42   # PRM* = gcsplan.prm.solve_map
python -m experiments.benchmark_visibility
python -m src.visualization --all --method visibility
```

## 5. Experiments

E1 (main comparison, frozen at tag `e1-frozen-v2`, decisions in `docs/meetings/g4_e1_freeze.md`), E2 scaling, E3 profiling and the paper
reproduction are described in `docs/REPRODUCE.md`; open decisions and checks are in `docs/review_queue.md`.

## 6. Team interface (`solve`) and environment contract

All algorithms share the exact same maps in `instances/`, collision checker in `src/geometry.py`, and single-run entry point in `experiments/run_single.py`:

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

## 7. Shared maps M01–M04 and protocol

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

## 8. Collaboration & Git workflow

1. **Personal Branches & PRs:** Work on your personal branch (`hieu`, `thu`, `toan`) and open short Pull Requests into `main` for review. Every member must contribute their own Git commits.
2. **Shared Module Changes:** Notify the entire team **before** modifying `src/geometry.py`, `experiments/run.py` (common runner), `src/gcsplan/`, or any JSON map in `instances/`, as changes affect all three algorithms.
3. **Report Organization:**
   * **New report content is written in LaTeX** (decision of 22/12): edit `report/sections/*.tex` (included by `report/main.tex`); do not add new markdown sections.
   * The existing markdown drafts `report/sections/*.md` stay as they are until they are ported into the `.tex` files (pending, see `migration_status.md`).
   * Numbers quoted in the text come from generated files (`report/tables/numbers.tex`, `analysis/numbers_tex.py`), never typed by hand.
   * Save all final report plots/charts in `report/figures/`.
4. **Keep the Repo Clean:** Never commit `.venv/`, `__pycache__/`, draft screenshots, or unnecessary temporary files.

---

## 9. Deliverables & academic integrity

* **Deliverables:** PDF report, 15–20 minute presentation video (at least 5 minutes per member), runnable source code / README / unit tests, raw experimental data, team contribution declaration, and AI-use statement.
* **Deadline Check:** Course instructions require submission via LMS at least **2 days before the final exam** — verify the official LMS due date (the group's internal target of 24 December may differ from the effective deadline).
* **Academic Integrity:** Official reference implementations may be consulted for cross-checking only and must **not** replace team-written core algorithms. All external libraries and AI assistance must be explicitly declared in the final report.
