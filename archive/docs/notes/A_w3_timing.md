# W3-A6 · Timing sanity check: naive vs rotational sweep (not the E2 run)

Owner: A · Date: 2026-12-21 · Machine: macOS 27.3 arm64 (dev laptop, not the
official timing machine), Python 3.12.15, single process.

Setup: `random_nonconvex`, n = 16…512 total obstacle vertices, tuning seeds
0, 1, 2. Per (n, seed): best of 3 runs (1 run at n = 512) of
`build_visgraph_naive` and `build_visgraph_sweep`, timed with
`time.perf_counter`; the table shows the median over the 3 seeds. "equal" =
identical edge sets on all 3 seeds. Graph build only (no A*).

| n | h (obstacles) | E (edges) | naive [s] | sweep [s] | speed-up | equal |
|---|---|---|---|---|---|---|
| 16 | 2 | 46 | 0.0013 | 0.0025 | 0.53x | yes |
| 32 | 4 | 122 | 0.0054 | 0.0073 | 0.74x | yes |
| 64 | 8 | 309 | 0.0253 | 0.0231 | 1.09x | yes |
| 128 | 17 | 1103 | 0.1106 | 0.0816 | 1.36x | yes |
| 256 | 34 | 2700 | 0.5626 | 0.2899 | 1.94x | yes |
| 512 | 67 | 6329 | 2.6914 | 1.1214 | 2.40x | yes |

**Acceptance (sweep faster for n ≥ 128): met.** The crossover is around
n ≈ 64. Doubling n multiplies the naive time by about 4.8–5.1 (O(n^2·h),
h grows with n here, so roughly cubic) and the sweep time by about
3.5–3.9 (O(n^2 log n) plus Python constant factors).

Why the sweep loses below n ≈ 64: per source it pays a numpy sort and
array set-up, allocates one status object per obstacle edge, and makes
Python-level `SortedList` comparisons. The naive builder rejects most pairs
with a cheap bbox test when h is small.

Profile hint (cProfile, n = 512, seed 0): ~30 % of the time is the
per-event Python loop in `build_visgraph_sweep`, ~37 % is
`SortedList.add/remove` (cumulative, including the status comparator
`_StatusEdge.__lt__` / `dist` at ~20 % with ~2·10^6 calls), ~11 % is `_orient_xy` (proper-crossing tests), and
~12 % is the restricted kernel check on visible candidates. If E2 needs
more speed: vectorise the per-source event preparation, cache `dist` per
event instead of per comparison, or skip decisions for pairs `(p, w)` with
`w < p` earlier (already skipped, but the status still has to be
maintained for every event).

Path counters for the n = 512 map (seed 0): 123,882 pairs blocked by an
exact proper crossing with the nearest status edge (O(1) each), 7,447
visible candidates confirmed by the restricted check (obstacles of p and w
only), 512 pairs sent to the full kernel (one per source: the polygon edge
from a vertex to a neighbour, which slides along an edge, so the slit rule
needs every obstacle). Generic input never hits the degenerate-source path.

Reproduce: loop over `generate("random_nonconvex", n, seed)` and time both
builders with `time.perf_counter` as above. The full E2 run (multiple
families, more seeds, the official machine) is W5/W6 work.
