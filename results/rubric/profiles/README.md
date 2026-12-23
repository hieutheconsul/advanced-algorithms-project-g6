# WP5 active-code profiles

Regenerate with `OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONPATH=src:. python -m analysis.rubric_scaling`. Each method uses the same 8-rectangle (32-obstacle-vertex), geometry-seed-2100 map; PRM* uses 400 fixed samples. For each method, two ordinary runs provide unprofiled stage medians, followed by one cProfile run. The `*.json` files retain stage medians, the profiled outcome, top functions, provenance and map hash; `*.prof` are the raw cProfile files. `stage_times.pdf` plots **unprofiled** stage medians. cProfile's function times carry instrumentation overhead and are not substituted for wall time. PRM* `sample_time_s` is a subset of `roadmap_build_s`, so the plot does not add the two.

| Method | Largest unprofiled stage on this case | Data-structure implication |
| --- | --- | --- |
| VG | Visibility-graph build | The naive pair loop repeatedly constructs Shapely polygons/points inside `free_segment`; the profile's geometry constructors dominate A*. Reusing obstacle geometry or a spatial filter could reduce constant work, but that optimization was not made here. |
| FPP | Line graph and representative-point optimization | Box overlaps create line-graph vertices and edges; repeated NumPy scatter accumulation (`np.add.at`) and L-BFGS-B objective evaluations cost more than the online polygonal query on this case. |
| GCS | Clarabel relaxation solve | Sparse region graph construction is small here, while conic model/solver and restriction costs dominate. Region count alone does not predict solver conditioning or iterations. |
| PRM* | Roadmap build | kd-tree candidate discovery, STRtree prefiltering and segment-kernel calls dominate the short A* query. The adjacency lists and union-find make connectivity/query cheap once collision-free edges exist. |

These profiles identify local bottlenecks on one map and one machine; they are not a global stage-share claim. The source commit is `d9062b48c578bd601497fef8474335787581484f`, with a dirty worktree; exact script/config hashes and package/hardware information are embedded in each JSON file.
