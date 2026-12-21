# Environment check (W1-C5)

Each member fills in their own row after following the setup in `README.md` (W1-H2, W1-H3).
Use `OK`, `FAIL (<short reason>)` or `n/a`. For Drake/OMPL write where it works (`native` or `WSL2`).

How to check:

```bash
python --version
python -c "import numpy, scipy, shapely, networkx, matplotlib, pandas, triangle, cvxpy, clarabel, pyscipopt, yaml; print('core OK')"
python -c "import pydrake, ompl; print('drake + ompl OK')"          # macOS / Linux / WSL2 only
python -c "import mosek; print(mosek.Env().getversion())"           # needs ~/mosek/mosek.lic
python -c "import cvxpy as cp; print(cp.installed_solvers())"
```

| Member | OS (+ version) | Python | Core imports OK | Drake/OMPL OK (native / WSL2) | MOSEK / SCIP OK | Date | Notes |
|---|---|---|---|---|---|---|---|
| A |  |  |  |  |  |  |  |
| B |  |  |  |  |  |  |  |
| C |  |  |  |  |  |  |  |

## Issues and fallbacks

Record install problems here as soon as they happen (e.g. `triangle` wheel on Windows), with the
chosen fallback (shapely triangulation, or WSL2).

- 
