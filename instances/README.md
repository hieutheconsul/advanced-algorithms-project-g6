# Shared benchmark maps — frozen input contract

Two datasets now use the original `instances/schema.json` contract:

- **Primary 30-map benchmark:** [`benchmark30/`](benchmark30/README.md) — 10 simple, 10 cluttered, 10 narrow-passage maps; all obstacles are axis-aligned rectangles with positive clearance. These JSON files are committed and generated through Toàn's registered `gcsplan` framework.
- **Original case studies:** M01–M04 below — retained for visualization and regression tests. They are not substitutes for the 30-map benchmark.

## Original M01–M04 maps

| ID | Start → Goal | Obstacles | What it tests |
|---|---|---:|---|
| M01 Simple | (2,10) → (18,10) | 1 | Basic shortest detour around a rectangle |
| M02 Cluttered | (1,1) → (19,19) | 3 | Multiple obstacles and path choices |
| M03 Narrow passage | **(2,4) → (18,16)** | 2 | 2-unit-width passage requiring bends; direct line is blocked |
| M04 Complex maze | (1,2) → (19,18) | **7** | Alternating elongated barriers + smaller clutter; longer path and computational stress |

Maps are **deterministic hand-designed instances**, NOT the original data from the FPP paper.
Increasing map difficulty is a test hypothesis, not a claim that one algorithm must outperform another.

## JSON schema

```json
{
  "name": "M01_simple",
  "bounds": [0, 0, 20, 20],
  "start": [2, 10],
  "goal": [18, 10],
  "obstacles": [
    [[8, 7], [12, 7], [12, 13], [8, 13]]
  ]
}
```

- `bounds`: closed workspace rectangle `[xmin, ymin, xmax, ymax]`.
- `start` / `goal`: two finite coordinates in free space.
- `obstacles`: list of simple polygons (ordered vertices); positive area, valid, wholly inside workspace, non-overlapping interiors.
- No FPP-specific safe boxes in the shared input. The FPP owner constructs safe boxes in the algorithm, using these obstacles as input.

## Collision policy — **same for all methods**

1. Zero-radius **point robot** in 2D. No clearance inflation.
2. The workspace **includes** its boundary.
3. Polygon **interiors are forbidden**; touching vertices and moving along obstacle boundaries **is allowed**. This matters for exact visibility-graph paths.
4. A point is free when it lies in the workspace and outside every polygon interior.
5. A segment is free when both endpoints lie in the workspace and **no part of its interior intersects any polygon interior**. Shared implementation: `src.geometry.free_segment`.
6. All path segments must be collision-free; path starts/ends at exact specified coordinates.
7. Euclidean path length = sum of distances between successive path points.
8. Polygon coordinates use one shared unit system; no arbitrary numerical tolerance grants extra free space. Treat near-degenerate geometry carefully and report any solver tolerance.

**Important:** Under this zero-clearance boundary policy, paths may graze obstacles or workspace boundaries. Such paths are mathematically valid but may not be robot-executable with nonzero physical radius. Do not silently switch to a clearance policy for only one method.

## Common solver result

```python
{
    "success": True,
    "path": [[2, 10], ... , [18, 10]],
    "path_length": 20.1,
    "offline_time": 0.2,
    "online_time": 0.03,
    "n_regions": None,  # For FPP, otherwise None
    "status": "ok"
}
```

The numbers above are **illustrative**, not experimental measurements. On failures, `path=[]` and `path_length=None`.

## Usage

```bash
python -m pytest -q tests/test_geometry.py
python -m src.visualization --all
python -m src.visualization --all --method visibility
python -m experiments.run_single --map instances/M04_complex_maze.json --method visibility
```

Figures appear under `results/figures/`. PRM* should use multiple documented random seeds for fair statistics; failures must remain in the dataset. The paper reproduction's 25/100/400 safe-box scaling study is **separate** from the 30-map comparison. Generate/check the fixed inputs with `python scripts/generate_benchmark30.py --check`; see `benchmark30/README.md`.
