# Toàn's Script: GCS, PRM\* and Experimental Results

Target: about 9 minutes at a calm pace, or about 8.5 without the optional paragraphs (minimum 5). All numbers come from `report/sections/06_gcs.md`, `06_prm_star.md` and `09_benchmark_results.md`. Paragraphs marked **[Optional]** can be skipped to save time.

---

## 1. Introduction (~25 seconds)

**Screen:** speaker name, title "GCS, PRM\* and Experimental Results"

Hello everyone. My name is Toàn, and I am a member of Group 6.

Hiếu has presented the visibility graph, and Thư has presented FPP. I will present our two other algorithms, GCS and PRM star. Then I will compare all four algorithms on the same thirty maps.

## 2. GCS (~3 minutes)

**Screen:** `report/figures/M04_gcs.png`

Let me start with GCS, which stands for Graphs of Convex Sets.

The main idea is to divide the free space into convex regions. In a convex region, the straight line between any two points stays inside the region. So if both points are in the same region, the segment between them can never hit an obstacle.

We use a constrained Delaunay triangulation to create these regions. On this map, it gives forty-four triangles. Together they cover the free space exactly, so we do not lose any possible path. When two triangles share an edge, we connect them in a graph.

Now we have two questions to answer at the same time. First, which triangles should the path go through? Second, at which point should it enter each triangle? Solving this exactly needs a mixed-integer program, and the general problem is NP-hard. So we do it in two steps.

The first step is called relaxation. Normally, an edge of the graph is either used or not used. Here, we allow an edge to be partly used, for example fifty percent. The problem then becomes convex, and we can solve it efficiently. Its optimal value is a lower bound: no path can be shorter than this.

The second step is called rounding. We use the relaxed solution to choose up to twenty-one candidate sequences of triangles. For each sequence, we solve a small convex problem to find the shortest path through it. Then we keep the best one. This is a real, collision-free path, so its length is an upper bound.

**[Point to the blue triangles, then to the red line]**

In this figure, the blue triangles are the chosen sequence, and the red line is the final path. Its length is 30.07, which is equal to the optimal length from the visibility graph.

The strength of GCS is that it gives both a lower bound and an upper bound. After each run, we know how far the path can be from the optimum, in the worst case. The weakness is that rounding is a heuristic. It does not always guarantee the shortest path.

**[Optional]** You may ask why we did not solve the mixed-integer program. There are two main reasons. Its running time can grow exponentially in the worst case, and we already have the exact optimum from the visibility graph.

## 3. PRM\* (~2 minutes)

**Screen:** `report/figures/M04_prm_star.png`

The next algorithm is PRM star. It takes a very different approach: random sampling.

It has three steps. First, we place random points in the free space. Second, we connect two points if they are close enough and the segment between them is collision-free. This gives us a graph, called a roadmap. Third, we run A star on the roadmap to find the shortest path from start to goal.

The key design choice is the connection radius. It gets smaller as we add more points, in proportion to the square root of log N over N. If the radius shrinks too fast, the roadmap can break into separate parts. If it stays fixed, we get too many edges, and the algorithm becomes slow. With this radius, the average number of neighbours grows only like log N. So in total, we need about N log N edge tests.

Karaman and Frazzoli proved that PRM star is asymptotically optimal. This means that as the number of samples goes to infinity, the path length converges to the optimum with probability one.

**[Point to the red line]**

This figure uses only four hundred samples, so that you can see the roadmap clearly. The path takes the lower route, and its length is 32. With ten thousand samples, the algorithm finds the better route through the middle. The length goes down to 30.47, which is close to the optimum of 30.07.

PRM star has two important limitations. First, with a limited time, it cannot tell us how far its path is from the optimum. Second, if it finds no path, this does not prove that no path exists. Maybe we just need more samples.

## 4. Experimental Setup (~55 seconds)

**Screen:** the table of map groups in section 9.1

Now, let us look at the experiments.

We ran all four algorithms on the same thirty maps. There are three groups of ten maps: simple maps with one obstacle, cluttered maps with four obstacles, and maps with narrow passages.

Each algorithm has one fixed configuration, which we chose before the experiment. GCS and PRM star are randomized, so we ran them with many seeds: thirty seeds per map for GCS, and fifty for PRM star. The visibility graph and FPP are deterministic, so we repeated them five times, only to measure the time.

In total, we have two thousand seven hundred runs. Failed runs would also be recorded and counted in the success rate. Our reference is the visibility graph, because it gives the exact shortest path.

## 5. Results (~2 minutes 10 seconds)

**Screen:** Table 9.1

Let us start with path quality. All four algorithms found a path in every run, so the success rate is one hundred percent.

FPP and GCS reached the optimal length on all thirty maps. This is what we observed on these maps. It is not a guarantee for every map.

PRM star was always slightly longer than the optimum. The reason is simple. The shortest path touches the corners of the obstacles, but PRM star goes through random points near those corners. Still, the gap is small. The largest gap in all runs is only 1.47 percent.

**[Optional]** One result was surprising. We expected narrow passages to be difficult for PRM star, but this group has the smallest gap. When we looked at the maps, we found the reason. The shortest paths there are almost straight, and about ten thousand samples are enough to pass through the gaps.

**[Switch to Table 9.2]**

Next, the running time. The visibility graph and FPP are the fastest, with less than ten milliseconds in total. GCS takes about ten to fifteen milliseconds, because it solves several optimization problems for each query. PRM star takes about one second. But please be careful with this number. One second is the time budget that we gave it, so we should not use it to rank its speed.

**[Switch to Table 9.3]**

Finally, the lower bound of GCS. The paths are optimal, but the lower bound is weak. On every map, it is just the straight-line distance from start to goal. On the cluttered maps, the typical difference between the two bounds is about twenty-five percent. So GCS finds the best path, but it cannot prove this by itself. We only know it because of the visibility graph.

## 6. Limitations and Conclusion (~50 seconds)

**Screen:** three short lines

- Visibility graph: exact and fast
- GCS: adds a lower bound
- PRM\*: simple, approximate

Our experiment has some limits. The maps are small, with only one to four rectangular obstacles. So we cannot say how these algorithms behave on large and complex maps.

To conclude, for small two-dimensional problems like ours, the visibility graph is the best choice. It is exact, and it is fast. GCS is slower, but it also gives a lower bound on the path length. PRM star is simple and flexible, because it only needs a collision test, but its paths are approximate.

That is the end of my part. Thank you for listening.

---

## Pronunciation

| Written | Say |
| :--- | :--- |
| PRM\*, A\* | "P-R-M star", "A star" |
| NP-hard | "N-P hard" |
| 30.07 | "thirty point zero seven" |
| 30.47 | "thirty point four seven" |
| 1.47 % | "one point four seven percent" |
| Delaunay | "de-lo-NAY" |
| convex | "KON-veks" |
| heuristic | "hyu-RIS-tik" |
| asymptotically | "a-simp-TOT-ik-lee" |
| Karaman, Frazzoli | "KA-ra-man", "fra-TSO-lee" |

## Recording Notes

- Keep your name visible on screen during the whole part.
- The introduction assumes the order Hiếu, Thư, Toàn. Change it if the order changes.
- To save time, skip the two **[Optional]** paragraphs first.
