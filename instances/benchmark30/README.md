# Group 6 — frozen 30-map rectangular benchmark (v1)

All **30 committed JSON inputs** use exactly the original team's
`instances/schema.json` fields: `name`, `bounds`, `start`, `goal`,
`obstacles`. Every obstacle is a 4-vertex **axis-aligned rectangle**.

The maps use Toàn's `gcsplan.instances.generate` registry with the new
`rect_simple`, `rect_cluttered` and `rect_narrow` families. The geometry
is generated deterministically from a fixed seed, then converted to the team's
5-field JSON format by `scripts/generate_benchmark30.py`.

| IDs | Family | Obstacles/map | Purpose | Generator seeds |
| --- | --- | ---: | --- | --- |
| B01–B10 | `rect_simple` | 1 | One central blocked straight-line path | 1000–1009 |
| B11–B20 | `rect_cluttered` | 4 | Four offset blockers / route choices | 1000–1009 |
| B21–B30 | `rect_narrow` | 3 | Two long slabs + central blocker, narrow positive-width passages | 1000–1009 |

All maps have bounds `[0,0,20,20]`, start `[1,10]`, goal `[19,10]`,
and **strictly positive** obstacle-to-obstacle and obstacle-to-workspace
clearance. No touching-obstacle zero-width corridors are generated, so the
benchmark does not rely on the extra slit-rule semantics in Toàn's kernel.
The original team collision policy remains unchanged.

The `narrow` family is a **narrow-passage scenario**, not a full recursive
maze. The original M01–M04 are preserved separately for path illustrations.

## Regenerate and verify

```bash
python scripts/generate_benchmark30.py --check
python scripts/generate_benchmark30.py             # regenerate exactly the 30 files
python -m pytest -q tests/test_benchmark30.py
```

For QA using the existing YAML runner (VG and FPP only until Toàn signs off
on GCS configuration and PRM* time budget):
```bash
python experiments/run.py experiments/configs/benchmark30_qa.yaml --dry-run
python experiments/run.py experiments/configs/benchmark30_qa.yaml
```

The YAML runner regenerates **identical geometry** from family + size + seed;
the static JSON files let any member inspect the exact maps without needing
the generator. Use the same 30 inputs for all four algorithms. The QA config
does **not** replace the final four-method benchmark config/results.

**Status:** geometry is prevalidated for axis alignment, separation, start/goal,
and connectivity. Final FPP, GCS and PRM* success-rate/run-time QA remains the
respective algorithm owners' responsibility. Never silently remove failed runs.
