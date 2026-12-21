# gcsplan: Geometry-guided planning and Graphs of Convex Sets

[![CI](https://github.com/<OWNER>/<REPO>/actions/workflows/ci.yml/badge.svg)](https://github.com/<OWNER>/<REPO>/actions/workflows/ci.yml)

Team project for the Master's course *Advanced Algorithms* (Topic 3). We compare three ways to find a
shortest collision-free path for a point robot among polygonal obstacles in 2D: (a) an exact
**visibility graph** built with a rotational sweep plus our own A\*, (b) **Graphs of Convex Sets (GCS)**
over a convex decomposition of free space (MICP, convex relaxation, randomised rounding) written in
cvxpy, and (c) the sampling-based **PRM\*** baseline. The code lives in the `gcsplan` package
(`src/` layout, Python 3.12); experiments, statistics, figures and the LaTeX report are generated
from this repository.

## Setup

Python **3.12** is required on every OS. Core code runs natively on macOS, Linux and Windows.
Drake and OMPL cross-checks (`requirements-extra.txt`) run only on macOS, Linux or WSL2.

> Before your first commit: `git config user.email` must be the email of your GitHub account,
> and on Windows/WSL2 also run `git config --global core.autocrlf input`.

### macOS / Linux

```bash
git clone <REPO_URL> ~/source/advanced-algorithm
cd ~/source/advanced-algorithm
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

### Windows (native, core code only)

Install Python 3.12 from python.org (tick "Add python.exe to PATH"), then in PowerShell:

```powershell
git config --global core.autocrlf input
git clone <REPO_URL> advanced-algorithm
cd advanced-algorithm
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

### Windows: WSL2 (for Drake / OMPL cross-checks)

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
   git clone <REPO_URL> advanced-algorithm
   cd advanced-algorithm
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

### Solvers and licences

- **Clarabel** (SOCP) and **SCIP** via PySCIPOpt (MISOCP) are installed from `requirements.txt` and
  need no licence; CI uses only these.
- **MOSEK** (preferred exact MISOCP solver): each member requests a personal academic licence at
  <https://www.mosek.com/products/academic-licenses/> and places it at `~/mosek/mosek.lic`.
  Never commit `*.lic` files (they are git-ignored).

### Reported timings

All reported timings run single-threaded on the designated timing machine:

```bash
export OMP_NUM_THREADS=1
```

## Reproducing results

_TODO (W6-C5): one command per table/figure; `bash scripts/make_all.sh` regenerates everything,
`bash scripts/make_all.sh --quick` runs on tuning seeds only._

## Repository layout

_TODO: fill in once the modules land (see Plan §9.3)._ Short version:

```
src/gcsplan/{geometry,instances,visgraph,decomp,gcs,prm,crosscheck,viz}/
experiments/configs/   analysis/   scripts/   tests/   results/   media/   report/   docs/
```
