# Algorithm 1: Visibility Graph + A*

## Overview

The Visibility Graph (VG) converts planar geometric path planning into a shortest-path problem on a finite weighted graph. For a point robot among polygonal obstacles, a shortest route can be represented by straight segments between the start, goal, and selected obstacle vertices. Our implementation uses **pairwise visibility checks** followed by **A\*** search; it does not implement rotational sweep.

![Visibility graph and A* route on M01](../figures/M01_full_graph.png)

*Figure 4.1. M01: light-blue lines are valid visibility edges and the highlighted route is the A* shortest path.*

## Visibility Graph Construction

Define $G=(V,E)$ with

$$
V=\{q_s,q_g\}\cup\bigcup_{i=1}^{k}\operatorname{vertices}(O_i).
$$

A pair of vertices $(u,v)$ forms an edge exactly when the segment between their coordinates lies in $C_{\mathrm{free}}$. Its weight is $w(u,v)=\|u-v\|_2$. Since the point robot can travel in either direction, edges are undirected.

**Pseudocode 1 — BuildVisibilityGraph**

```text
Input: validated instance I
V = [start, goal] + all polygon vertices
adj = empty adjacency list for every node
for i = 0 to |V| - 1:
    for j = i + 1 to |V| - 1:
        if free_segment(I, V[i], V[j]):
            w = EuclideanDistance(V[i], V[j])
            add (j, w) to adj[i]
            add (i, w) to adj[j]
return V, adj
```

The algorithm tests $|V|(|V|-1)/2$ unordered pairs. Its adjacency lists store each undirected edge twice; consequently, the number of graph edges is half the sum of adjacency-list lengths.

## A* Shortest-Path Search

A* chooses a node according to $f(v)=g(v)+h(v)$, where $g(v)$ is the best discovered start-to-$v$ cost and the heuristic is the straight-line distance to the goal:

$$
h(v)=\|v-q_g\|_2.
$$

The triangle inequality gives $h(u)\leq w(u,v)+h(v)$, so this heuristic is **consistent** (and therefore admissible) on the weighted visibility graph. The implementation uses `heapq`, a `dist` dictionary of best discovered costs, and `parent` pointers for route reconstruction. Outdated heap entries are skipped.

**Pseudocode 2 — AStar**

```text
Input: graph G, start s, goal t
dist[s] = 0; parent = empty map
push (h(s), 0, s) into min-heap Q
while Q is not empty:
    (f, g, u) = pop minimum from Q
    if g is worse than dist[u]: continue
    if u == t: return reconstructed parent path
    for each (v, w) in adj[u]:
        ng = g + w
        if ng improves dist[v]:
            dist[v] = ng
            parent[v] = u
            push (ng + h(v), ng, v) into Q
return empty path
```

## Correctness and Optimality

First, every inserted visibility edge passes the shared collision test, so concatenating graph edges gives a feasible path. Second, for a point robot among polygonal obstacles, one globally shortest Euclidean path bends only at obstacle vertices (or is the direct start–goal segment); hence the full visibility graph contains such a path. Third, A* with nonnegative edge weights and a consistent heuristic returns a graph-shortest route. Together, these properties imply that VG + A* recovers a globally shortest path **under the stated geometric model and exact-predicate assumptions**.

The number of graph vertices is finite, so the search terminates. Floating-point geometry and a specific computational collision checker introduce practical numerical considerations; the theoretical guarantee should not be extended to a finite-size robot or to motion with curvature/dynamic constraints.

## Complexity

Let $n$ be the total number of polygon vertices and $V=n+2$. The naive builder tests $O(V^2)=O(n^2)$ candidate pairs. Under a standard computational-geometry model in which a segment is tested against all $O(n)$ obstacle edges, this costs $O(n)$ per candidate and yields **$O(n^3)$ graph-construction time**. Shapely's concrete implementation may have different constant factors and internal costs, so $O(n^3)$ describes the algorithmic model rather than a formally measured library bound.

A* takes $O((V+E)\log V)$ with a binary heap under the usual graph-search accounting. As a visibility graph can be dense ($E=O(V^2)$), the search is at most $O(n^2\log n)$ under this bound. The graph uses $O(V+E)=O(n^2)$ space in the worst case.

The theoretical **rotational-sweep** visibility-graph construction processes obstacle vertices by angle around each source while maintaining visibility information. Under standard assumptions, it can construct the full graph in $O(n^2\log n)$ time. **Rotational sweep is discussed for comparison only and was not implemented in this project.**

## Benchmark Results

VG + A* was run 30 times on each fixed map. Path lengths are deterministic; reported timing values below are medians with the first and third quartiles. The build and search medians are computed independently, so their sum need not equal the median total time.

| Map | Nodes | Edges | Path length | Build (ms) | A* search (ms) | Total (ms) |
|---|---:|---:|---:|---:|---:|---:|
| M01 | 6 | 8 | 17.4164 | 1.405 (1.288–1.624) | 0.0125 (0.0110–0.0150) | 1.419 (1.299–1.638) |
| M02 | 14 | 41 | 26.5251 | 18.122 (17.957–18.217) | 0.0243 (0.0207–0.0286) | 18.147 (17.978–18.246) |
| M03 | 10 | 26 | 20.0926 | 6.477 (6.446–6.560) | 0.0169 (0.0151–0.0190) | 6.497 (6.464–6.578) |
| M04 | 30 | 103 | 30.0725 | 172.251 (170.116–173.884) | 0.0805 (0.0748–0.0890) | 172.333 (170.206–173.962) |

*Table 4.1. Times over 30 runs per sanity-check map: median (Q1–Q3), from `results/visibility_summary.csv`.*

For M01, the route follows $(2,10)\to(8,7)\to(12,7)\to(18,10)$, with analytically verified length

$$
L^*=\sqrt{6^2+3^2}+4+\sqrt{6^2+3^2}=4+2\sqrt{45}\approx17.4164.
$$

All four sanity-check maps yielded feasible paths. Graph construction dominates total measured runtime, especially for M04 (about $99.95\%$ of its median total time). These four maps differ in vertex count and arrangement, so they alone do not establish a scaling law; the separate controlled current-code sweep is in Section 8.5.

![Visibility graph and route in the narrow passage](../figures/M03_full_graph.png)

*Figure 4.2. M03 demonstrates feasible routing through a narrow corridor.*

![Visibility graph and route in the complex environment](../figures/M04_full_graph.png)

*Figure 4.3. M04 has the largest number of visibility nodes and edges among the four sanity-check maps.*

## Limitations and Role as Baseline

The planner assumes perfect knowledge of static obstacles, point-robot geometry, and allowed boundary contact. The naive visibility builder may become costly on large maps. Its reported graph-build time is not pure query-independent preprocessing because the start and goal are included in graph construction. Nevertheless, for the defined model it provides a useful **optimal-length reference** for FPP and PRM*; gaps should only be calculated for successful collision-free paths under matching conditions.
