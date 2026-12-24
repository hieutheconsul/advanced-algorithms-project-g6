# 6. Algorithm 3 — Shortest Paths in Graphs of Convex Sets (GCS)

GCS [4] splits the free space into convex regions and searches for a sequence of regions and a path through them at the same time. We solve one convex relaxation of this problem, which gives a lower bound on the path length, and then round it to a collision-free path, which gives an upper bound. The gap between the two bounds is a certificate of quality that FPP and PRM\* do not provide.

This is an independent implementation in `src/gcsplan/gcs/`, not a reproduction of a GCS paper. The triangulation (`triangle`) and the convex solver (Clarabel, through `cvxpy`) are external libraries; the graph, the optimisation model, the rounding and the path extraction are our own code. The report uses **one fixed configuration** (see *Configuration and Limitations* below).

---

## Convex Decomposition

We compute a **constrained Delaunay triangulation (CDT)** of $C_{\mathrm{free}}$. Every obstacle edge and workspace edge is kept as a triangle edge, no extra points are inserted, and triangles inside obstacles are removed. The result is a set of closed triangles

$$
X_v=\{x\in\mathbb{R}^2 : A_v x\le b_v\},\quad v\in V,\qquad \bigcup_{v\in V}X_v=C_{\mathrm{free}} .
$$

The cover is **exact**: no free space is lost, whatever the shape of the polygons. If the $k$ obstacles are disjoint and do not touch the workspace boundary, and have $n$ vertices in total, the triangulation has exactly

$$
K=(n+4)+2k-2
$$

triangles. For example, M04 has $n=28$ and $k=7$, which gives $K=44$. Hence $K=O(n)$, and the number of adjacent pairs is also $O(n)$.

Two regions are adjacent when they share an edge. Each adjacent pair gives two directed edges $u\to v$ and $v\to u$. For a query, we add a source $s$ with an edge to every region that contains $q_s$, and a target $t$ with an edge from every region that contains $q_g$. We write $E$ for the set of all directed edges.

![Triangulation and GCS path on M04](../figures/M04_gcs.png)

*Figure 6.1. GCS on M04. The free space is divided into 44 triangles. The blue triangles form the chosen region sequence, and the red line is the shortest path through them. Its length, 30.07, equals the visibility-graph optimum.*

## Optimisation Model

Each region $v$ on the path gets a point $x_v$, the point where the path **enters** $v$. The path is the polyline through these points, and its cost is its Euclidean length. For every used edge $u\to v$ between two regions we require

$$
x_v\in X_u\cap X_v .
$$

Then $x_u$ and $x_v$ both lie in the convex set $X_u$, so the whole segment between them is collision-free. Without this condition, a segment between two neighbouring triangles could cut through an obstacle corner.

For each edge $e=(u,v)$, let $y_e$ be the flow on the edge, and let $z_e=y_e x_u$ and $z'_e=y_e x_v$ be scaled copies of its end points. (Section 8.3 uses the letters $y$ and $z$ the other way round.) The program is

$$
\min\ \sum_{e\in E}\lVert z'_e-z_e\rVert_2
$$

subject to:

1. **Flow.** One unit leaves $s$ and one unit enters $t$. At every region, inflow equals outflow and is at most 1.
2. **Point conservation.** At every region $v$, $\sum_{e\ \text{into}\ v}z'_e=\sum_{e\ \text{out of}\ v}z_e$, so the path leaves from the point at which it entered.
3. **Regions.** $A_u z_e\le b_u y_e$ and $A_v z'_e\le b_v y_e$. If $y_e=0$, these force $z_e=z'_e=0$, because the regions are bounded.
4. **Entry points.** $A_u z'_e\le b_u y_e$ on every edge between two regions, which is the condition $x_v\in X_u$ above.
5. **Start and goal.** $z_e=y_e q_s$ on source edges and $z'_e=y_e q_g$ on target edges.
6. **Two-cycle elimination.** Extra linear constraints that stop flow from going $u\to v\to u$. They hold for every simple path, so they do not change the exact optimum, but they tighten the relaxation.

With $y_e\in\{0,1\}$ this is a mixed-integer convex program whose optimum we call $\mathrm{OPT}$. With $y_e\in[0,1]$ it is a single second-order cone program (SOCP), the **relaxation**, whose optimum is the lower bound $\mathrm{LB}$. Our method solves only the relaxation; it does not solve the mixed-integer program.

## Rounding

The relaxation may spread the flow over several region sequences. Following the rounding approach of Marcucci et al. [5], we sample candidate sequences from the flow and solve a convex problem for each one. We add deterministic candidates, which are tried first. The candidates come from three sources:

- **Greedy:** a depth-first search that always tries the edge with the largest flow first.
- **Flow decomposition:** repeatedly take the path with the largest bottleneck flow and subtract it, up to 10 paths.
- **Random walks:** a depth-first walk that picks the next edge with probability proportional to its flow, up to 10 new sequences in at most 100 walks.

For a fixed sequence $P=(v_1,\dots,v_m)$, the best path is a small convex problem, the **restriction**:

$$
R(P)=\min\ \sum_{i=1}^{m}\lVert x_i-x_{i-1}\rVert_2
\quad\text{s.t.}\quad x_0=q_s,\ x_m=q_g,\ x_i\in X_{v_i}\cap X_{v_{i+1}} .
$$

The shortest restriction found is returned as the path, and its length is the upper bound $\mathrm{UB}$.

**Pseudocode 3 — GCS**

```text
Input: map I, start q_s, goal q_g, random generator rng
# offline: independent of the query
regions = ConstrainedDelaunayTriangulation(free space of I)
graph   = one node per region, two directed edges per shared triangle edge
# online
attach s to every region containing q_s, and every region containing q_g to t
if t is not reachable from s: return "no path"
LB, y = solve the relaxation (one SOCP)
UB = infinity
for P in [greedy path] + [up to 10 flow-decomposition paths]:
    UB, path = keep the better of (UB, path) and Restriction(P)
    if (UB - LB) / LB < 1e-6: return path, LB, UB      # certified optimal
repeat at most 100 times, until 10 new sequences have been tried:
    P = random walk from s to t guided by y, using rng
    if P is new:
        UB, path = keep the better of (UB, path) and Restriction(P)
        if (UB - LB) / LB < 1e-6: return path, LB, UB
return path, LB, UB
```

## Correctness

**Every returned path is collision-free.** Consecutive points $x_{i-1}$ and $x_i$ both lie in the convex region $X_{v_i}\subseteq C_{\mathrm{free}}$, so the segment between them does too.

**Bounds.** $\mathrm{LB}\le\mathrm{OPT}\le\mathrm{UB}$. The relaxation minimises the same objective over a larger set, which gives the first inequality. Every restriction value is the length of a feasible path, which gives the second. For $q_s\ne q_g$ it follows that

$$
\frac{\mathrm{UB}-\mathrm{OPT}}{\mathrm{OPT}}\ \le\ \frac{\mathrm{UB}-\mathrm{LB}}{\mathrm{LB}} .
$$

The right-hand side is computed in every run. It is a guarantee **after** the run, up to solver tolerance; there is no bound on it in advance.

**An exact cover loses nothing.** *Claim:* if obstacles do not touch each other or the workspace boundary, then $\mathrm{OPT}=L^*$, the true shortest length.

*Proof sketch.* Every feasible GCS path is a collision-free path, so $\mathrm{OPT}\ge L^*$. Conversely, take a shortest path. It is a polyline, and the triangles cover all of it, so it can be cut into pieces that each lie in one triangle. Where the path passes through a triangle vertex, the triangles around that vertex are connected through shared edges, because no two obstacles meet there; we insert them with zero-length pieces. If a triangle appears twice, we shortcut inside it, which does not make the path longer because the triangle is convex. The result is a feasible GCS path of length at most $L^*$. $\square$

So with this cover, any gap between $\mathrm{UB}$ and $L^*$ comes from the rounding step, not from the decomposition.

**Termination.** There is one SOCP, at most 21 restrictions and at most 100 random walks. A walk never enters a region twice, so it is finite.

**Infeasibility.** If the goal cannot be reached in the region graph, the method reports "no path" without calling the solver. Under the same separation condition as in the claim, the cover is exact and connected, so this answer is a **proof** that no path exists. If the goal can be reached, the greedy search always finds a candidate, so a path is returned.

## Complexity

The general GCS shortest-path problem is NP-hard [4] (see Section 8.3). The planar problem that we encode with it can be solved in polynomial time, for example by the visibility graph. The value of GCS is that it combines region choice and path optimisation in one convex model.

| Step | Cost | Stage |
| :--- | :--- | :--- |
| Triangulation | $O(n\log n)$ with standard algorithms; $K=O(n)$ regions | Offline |
| Region graph | $O(K)$ edges | Offline |
| Attach $q_s$ and $q_g$, reachability test | At most $O(K)$ | Online |
| Relaxation | One SOCP with $5\lvert E\rvert$ variables, $\lvert E\rvert$ cones and $O(\lvert E\rvert)$ linear constraints; polynomial time with an interior-point method | Online |
| Random walks | $O(\lvert E\rvert)$ each, at most 100 | Online |
| Restrictions | At most 21 SOCPs, each with a number of variables linear in the length of the sequence | Online |

*Table 6.1. GCS implementation stage and model-size accounting.*

Since $\lvert E\rvert=O(K)=O(n)$ for a triangulation, the model has linear size in the number of obstacle vertices.

## Configuration and Limitations

| Setting | Value |
| :--- | :--- |
| Decomposition | CDT, no inserted points |
| Relaxation solver | Clarabel, tolerances $10^{-8}$, one thread |
| Rounding | Greedy, up to 10 flow paths, up to 10 random paths in at most 100 walks |
| Early stop | $(\mathrm{UB}-\mathrm{LB})/\mathrm{LB}<10^{-6}$ |
| Random seeds | 30 per map |

*Table 6.2. Frozen GCS benchmark configuration (`experiments/configs/benchmark30.yaml`).*

**Why CDT.** It is exact for any polygon and has no resolution parameter to tune. An axis-aligned box grid, in contrast, can close a passage narrower than a cell.

**Why not the exact program.** Solving the mixed-integer program in *Optimisation Model* above would return the optimum $\mathrm{OPT}$ together with a proof of optimality from the solver. We do not use it in the benchmark for three reasons:

- **Cost.** The general problem is NP-hard [4], so the solution time of a mixed-integer solver can grow exponentially with the size of the map. The relaxation is a single convex problem.
- **No need for a second reference.** In this project, the visibility graph already gives the exact optimum $L^*$ against which every method is measured.
- **No shorter paths to gain on our maps.** Relaxation and rounding already reach $L^*$ on all 30 benchmark maps (Section 9).

The price is that our method cannot prove optimality by itself when the relaxation is weak, which is the case on these maps (Section 9.4).

**Limitations.**

- The rounding is a heuristic. It can miss the best region sequence, and then the returned path is longer than $L^*$ even though the cover is exact.
- A large certified gap does not mean that the path is bad: the relaxation itself can be loose.
- The method solves an optimisation problem for every query, while a visibility graph needs only a graph search once it is built.
- If two obstacles touch at a single point, the triangles on the two sides are not adjacent, so GCS treats that point as blocked. The benchmark maps have positive clearance between obstacles, so this case does not occur there.
