# Instance JSON schema and EPS policy

> **Status: DRAFT — to be frozen at W2 Monday sync** (`docs/meetings/w2-mon.md`). Owner: A (W2-A1).
> After the freeze, any change needs a schema version bump and a PR approved by A, B and C.
> Reference implementation: `src/gcsplan/geometry/types.py` (`Instance.to_dict` / `Instance.from_dict`) and `src/gcsplan/geometry/eps.py`.

## 1. Conventions

| Topic | Rule |
|---|---|
| Units | Dimensionless workspace units. Lengths, path costs and `EPS` are all in these units. |
| Coordinates | Cartesian, x to the right, y up. float64. |
| Workspace | The closed axis-aligned box `bounds = [xmin, ymin, xmax, ymax]`, `xmin < xmax`, `ymin < ymax`. |
| Obstacle shape | Simple polygon, **no holes**, k ≥ 3 vertices, non-zero area. A non-convex obstacle is allowed. A region with a hole must be split into several hole-free obstacles. |
| Vertex order | **Counter-clockwise** (positive shoelace area). The closing vertex is **not** repeated. The loader reverses CW input (keeping vertex 0 first) and drops a repeated closing vertex, but files we write are always CCW and open. |
| Obstacles as sets | Obstacles are **open** sets and pairwise **disjoint**: their closures may touch (share a boundary point or segment) but their interiors must not overlap. Obstacles lie inside the bounds box and may touch its boundary. |
| Start / goal | Must lie in the free space `bounds \ ∪ interior(P_i)`, and not on an obstacle boundary (checked by `geometry/cleanup.py`, W2-A4). |
| Collision rule | Touching an obstacle boundary is allowed; crossing its interior is not (Plan §4.1). |
| Vertex identity | A vertex is identified by `(obstacle_id, vertex_id)`: the index in `obstacles`, then the index in that obstacle's list. `Instance.all_vertices()` returns points in this order. |
| Infeasible maps | Allowed. Mark them with `"meta": {"feasible": false}` (e.g. the enclosed-goal trap for E6). Omitting `feasible` means "unknown / expected feasible". |

The constructor only checks structure (shapes, finiteness, k ≥ 3, non-zero area, simple ring, bounds order). Disjointness, containment in the box and start/goal validity are semantic checks done by the generators and `geometry/cleanup.py`.

## 2. Fields (schema version 1)

| Key | Type | Required | Meaning |
|---|---|---|---|
| `schema` | int | yes on write (defaults to 1 on read) | Schema version. Currently `1`. Any other value is rejected. |
| `name` | string | no (default `""`) | Human-readable id, e.g. `"convex_n50_s1003"`. |
| `family` | string | no (default `"custom"`) | `random_convex`, `random_nonconvex`, `maze`, `trap`, or `custom`. |
| `seed` | int or null | no (default `null`) | Generator seed (`numpy.random.default_rng(seed)`). `null` for hand-made maps. Tuning 0–99, reporting ≥ 1000. |
| `params` | object | no (default `{}`) | Generator parameters (e.g. `{"n": 50, "k": [3, 8]}`). JSON-native values only. |
| `bounds` | `[xmin, ymin, xmax, ymax]` | yes | Workspace box. |
| `start` | `[x, y]` | yes | Start point s. |
| `goal` | `[x, y]` | yes | Goal point g. |
| `obstacles` | `[[[x, y], ...], ...]` | yes | List of obstacles; each is a CCW list of k ≥ 3 vertices. May be empty. |
| `meta` | object | no (default `{}`) | Annotations that are not geometry, e.g. `{"feasible": false}`, `{"trap": "spiral"}`. JSON-native values only. |

Unknown top-level keys are rejected (they are almost always typos). All numbers must be finite (no `NaN`/`Infinity`).

## 3. Canonical form, hashing and files

- **Canonical JSON**: `json.dumps(d, sort_keys=True, separators=(",", ":"), allow_nan=False)` (`gcsplan.geometry.canonical_json`). Coordinates are written as plain floats with Python's shortest round-trip `repr`, and `-0.0` is written as `0.0`. Parsing gives back bit-identical float64 values, so `to_dict → json → from_dict` is an exact round trip.
- **Canonical hash**: `Instance.canonical_hash()` = SHA-1 hex digest of the canonical JSON of `{"bounds", "obstacles", "start", "goal"}` only. `name`, `family`, `seed`, `params` and `meta` do not change it. It is the key of the L\* cache. It does depend on obstacle order and on each obstacle's starting vertex.
- **Files on disk** (W2-C4 `instances/io.py`): one instance per `.json` file, UTF-8, sorted keys. The exact byte layout (compact vs indented) is fixed by `io.py`; it must be byte-identical for the same instance.

## 4. Example

One square obstacle in a 10 × 10 box:

```json
{
  "bounds": [0.0, 0.0, 10.0, 10.0],
  "family": "custom",
  "goal": [9.0, 9.0],
  "meta": {"feasible": true},
  "name": "one_square",
  "obstacles": [
    [[4.0, 4.0], [6.0, 4.0], [6.0, 6.0], [4.0, 6.0]]
  ],
  "params": {},
  "schema": 1,
  "seed": null,
  "start": [1.0, 1.0]
}
```

L\* for this map is `2·sqrt(3² + 5²) = 2·sqrt(34) ≈ 11.6619` (s → (6, 4) or (4, 6) → g, grazing a corner).

## 5. EPS policy

- One global tolerance, **relative** to the instance size: `eps = EPS_REL × scale`, with `EPS_REL = 1e-9` and `scale = Instance.scale()` = the diagonal of the bounds box. Call `gcsplan.geometry.eps_for(instance)`.
- **Why relative.** Mazes with unit cells and random maps in [0, 100]² have very different sizes. An absolute 1e-9 would make the same configuration, scaled, behave differently (Plan W2 Pitfalls). With a relative tolerance every predicate is scale-invariant.
- **Why 1e-9.** float64 rounding is about 1e-16 relative, so 1e-9 leaves six to seven orders of magnitude of margin for the rounding in orientation determinants. It is also six orders below our narrowest features (gaps and walls ≥ 1e-3 × scale), so it never closes a real passage. The 1e-12 perturbations in the W2-A2 tests fall below it and count as collinear.
- **How to use it.** `eps` is a length. Compare distances with `eps`. For the orientation determinant `cross(b − a, c − a)` (an area), test `|det| ≤ eps · |b − a|`, which is the distance from `c` to the line `ab`. Compute `eps` once per instance and pass it down; never hard-code another tolerance. The only other place `EPS_REL` is used directly is the polygon degeneracy check (`|area| ≤ EPS_REL · d²`, with `d` the polygon's own bbox diagonal), because a lone `Polygon` has no instance.
- Test tolerances such as "areas equal within 1e-9" (W2-B5) and "lengths agree within 1e-9" (W2-A6/A7) are acceptance thresholds for tests. They are not the kernel `EPS`.

## 6. Open points for the Monday sync

1. `EPS_REL = 1e-9` and scale = bounds diagonal (instead of the obstacle bbox).
2. Unknown keys rejected (strict) and only schema version 1 accepted.
3. The hash covers bounds + obstacles + start + goal, and depends on obstacle order and on each polygon's starting vertex (no canonical rotation).
4. CW input is reversed keeping vertex 0 first (`[v0, v_{k-1}, …, v1]`).
5. The `family` names listed in §2.
