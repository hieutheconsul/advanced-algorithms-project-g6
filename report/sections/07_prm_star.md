# 7. Algorithm 4 — PRM\*

PRM\* [3] does not use the geometry of the obstacles directly. It draws random points in the free space, connects nearby points whose segment is collision-free, and searches the resulting graph (the **roadmap**). More samples give a better roadmap, so the method trades computation time for path quality. The implementation is our own (`src/gcsplan/prm/`); it uses the kd-tree of `scipy` and the spatial index of `shapely` as infrastructure.

---

## 7.1 Connection Radius

Let $N$ be the number of roadmap vertices, including the start $q_s$ and the goal $q_g$. In the plane, PRM\* connects vertices within the radius

$$
r(N)=\gamma\sqrt{\frac{\log N}{N}},\qquad
\gamma>\gamma^*=2\sqrt{\frac{3}{2}}\sqrt{\frac{\mu(C_{\mathrm{free}})}{\pi}},
$$

where $\mu(C_{\mathrm{free}})$ is the area of the free space [3]. The radius shrinks as $N$ grows, but slowly enough that each vertex still has about $\log N$ neighbours:

- With a radius that shrinks faster, the roadmap can fall apart into separate components.
- With a fixed radius, the number of neighbours grows linearly in $N$, and so does the cost per sample.

We use $\gamma=1.1\,\gamma^*$, just above the threshold that the theory requires, and compute $\mu(C_{\mathrm{free}})$ exactly for each map.

## 7.2 Algorithm

A run has a fixed **time budget** instead of a fixed number of samples. We grow one roadmap in batches until the budget is used, so no work is thrown away. Each new vertex $v$ is connected to earlier vertices within $r(v)$, the radius for the number of vertices at that moment. Edges found earlier with a larger radius are kept. The roadmap therefore contains every edge of the standard PRM\* roadmap on the same points.

**Pseudocode 4 — PRM\* with a time budget**

```text
Input: map I, start q_s, goal q_g, budget B, random generator rng
# offline: roadmap construction
V = [q_s, q_g]; E = empty; U = union-find on V
repeat
    draw a batch of uniform random points; reject points inside obstacles
        (first batch: 100 points; later: 25 % of the current samples, at least 64)
    build a kd-tree on V and the new points
    for each new point v, in order:
        for each earlier vertex u with distance(u, v) <= r(number of vertices so far):
            if segment (u, v) is collision-free:
                add edge (u, v) with weight distance(u, v) to E
                Union(u, v) in U
        add v to V
until B is used       # checked between groups of edge tests; unfinished points are dropped
# online: query
if Find(q_s) != Find(q_g): return "no path in this roadmap"
return AStar((V, E), q_s, q_g) with the straight-line heuristic
```

**Data structures.**

- The **kd-tree** finds all vertices within the radius without comparing every pair.
- A **spatial index** on the obstacle bounding boxes selects the obstacles near a segment, and only those are tested exactly.
- **Union-find** records which vertices are connected, so a disconnected query is answered without a search. It never skips an edge test, because PRM\* needs all edges within the radius to improve the path.

![PRM* roadmap and path on M04](../figures/M04_prm_star.png)

*Figure 7.1. PRM\* on M04 with only 400 samples (seed 42), so that the roadmap stays readable. The best path in this sparse roadmap takes the lower route and has length 32.00, against an optimum of 30.07. With 10,000 samples and the same seed, PRM\* uses the middle corridor and the length falls to 30.47.*

## 7.3 Correctness and Guarantees

**Every returned path is collision-free**, because each roadmap edge passes the exact segment test before it is added.

The theorem numbers below follow the arXiv version of [3] (arXiv:1105.1186).

**Probabilistic completeness [3, Theorem 22].** If a path with positive clearance exists, the probability that PRM\* finds one tends to 1 as the number of samples grows.

**Asymptotic optimality [3, Theorem 34].** If $\gamma>\gamma^*$ and the problem has a *robustly optimal* solution, the length of the PRM\* path converges to the optimum almost surely as the number of samples grows. A shortest path among polygons touches obstacle corners, so it has no clearance itself. For path length as the cost, robust optimality only requires *weak clearance*: the optimal path can be deformed continuously into a path with positive clearance, and every intermediate path also has positive clearance. The 30 benchmark maps satisfy this, because the obstacles are separated, the start and goal do not touch them, and the path can be moved slightly away from each corner.

Our implementation differs from [3] in two ways. The goal is a single point that is added to the roadmap like the start, not a goal region. The roadmap also grows incrementally and keeps old edges. It contains every edge of the standard PRM\* roadmap on the same points, so its path is never longer and the guarantee carries over.

Both guarantees describe the limit. For a finite budget they give **no bound** on the length of the returned path, which is why we measure the gap against the visibility graph over many seeds.

**No proof of infeasibility.** "No path in this roadmap" never proves that no path exists. The following argument is our own and is not taken from [3].

*Argument.* Take a map in which a wall separates $q_s$ from $q_g$, and open a gap of width $w$ in it. A path now exists. PRM\* finds one only if a sampled edge passes through the gap, or a sample falls inside it. For a fixed number of samples, the probability of both events tends to 0 as $w\to 0$. So for any number of samples there is a solvable map on which PRM\* almost always fails. $\square$

This is a real difference from the visibility graph and from GCS on an exact cover, which can prove infeasibility.

**Termination.** Construction stops when the budget is used, after finishing the current group of edge tests, and A\* runs on a finite graph.

## 7.4 Complexity

Let $c$ be the cost of one segment test. When vertex $v$ is added, the expected number of earlier vertices within the radius is at most

$$
v\cdot\frac{\pi\,r(v)^2}{\mu(C_{\mathrm{free}})}=\frac{\pi\gamma^2}{\mu(C_{\mathrm{free}})}\log v=O(\log N).
$$

Summing over all vertices gives $O(N\log N)$ expected edge tests.

| Step | Expected cost | Stage |
| :--- | :--- | :--- |
| Sampling | $O(N)$ samples, for a fixed fraction of free area | Offline |
| kd-tree builds | $O(N\log N)$ in total, because batch sizes grow geometrically | Offline |
| Edge tests | $O(N\log N\cdot c)$; the dominant step | Offline |
| Roadmap storage | $O(N\log N)$ edges | Offline |
| A\* query | $O(N\log^2 N)$ in the worst case with a binary heap | Online |

*Table 7.1. Expected PRM* work under the stated sampling and geometric assumptions.*

With a time budget, $N$ is not chosen in advance: it is the number of vertices reached when the time is over. A map with more expensive collision tests therefore gets fewer samples.

## 7.5 Configuration and Limitations

| Setting | Value |
| :--- | :--- |
| Connection rule | Radius, $\gamma=1.1\,\gamma^*$ |
| Roadmap budget | 1.0 s per run |
| Random seeds | 50 per map |
| Threads | 1 |

*Table 7.2. Frozen PRM* benchmark configuration (`experiments/configs/benchmark30.yaml`).*

These values were fixed before the final benchmark. Section 8.6 reports a **separate exploratory** radius-sensitivity sweep on M01–M03; it does not select a best gamma or provide an independent test on B01–B30. Budget sensitivity was not measured.

**Limitations.**

- **The offline time is set by us.** PRM\* uses its full budget on every map, even when a good path is found much earlier. Its time of about 1 s is a setting, not a measured speed, and must not be ranked against the times of the other methods.
- **Results depend on the machine.** A faster computer places more samples in the same second. The number of samples reached is recorded for every run.
- **Narrow passages are difficult.** The chance of sampling a passage is proportional to its area, so thin corridors may stay disconnected or give long detours.
- **Paths are not smoothed.** The path passes through random points instead of exact obstacle corners, so it is normally slightly longer than $L^*$.
