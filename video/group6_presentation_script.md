**GROUP 6 | ADVANCED ALGORITHMS**

**Presentation Script**

*Geometry-Guided Planning in 2D Polygonal Environments*

Three consecutive speaking parts • Approximately 18–19 minutes total

# 1. Hieu — Introduction, Problem & Visibility Graph + A\*

Estimated speaking time: ~6 minutes | Read naturally, with short pauses.

> *Hiếu: this part is the longer, older version. Your final version is “final script Hieu.docx”, and slides 1–7 follow that file. If you read from here, the slide order is 1, 2, 3, 5, 6, 4, 7.*

> **SLIDE 1: Geometry-Guided Planning in 2D Polygonal Environments**
>
> *On screen: project title, team names, drawing of map M04*

Hello everyone. My name is Hieu, and I'm representing Group 6.

Today, our group will present our Advanced Algorithms project, titled Geometry-Guided Planning in 2D Polygonal Environments.

> **SLIDE 2: Find the shortest collision-free path**
>
> *On screen: input, robot and goal; drawing of map M02 with the blocked straight line and the shortest path*

In this project, we study a fairly simple question: how can we find the shortest possible path from a starting point to a destination while avoiding obstacles?

Although the question sounds simple, solving it efficiently becomes more difficult when we have many obstacles, different possible routes, or narrow passages.

This problem is also closely related to real applications, such as robot navigation, warehouse automation, and autonomous systems.

For our project, we focus on a two-dimensional environment. We assume that the robot is just a point, and that we already know the positions and shapes of all obstacles. The environment is static, which means the obstacles do not move.

Our main objective is to find a collision-free path with the shortest possible Euclidean length.

> **SLIDE 3: Four algorithms, one planning problem**
>
> *On screen: four pictures of map M04, one per algorithm*

We decided to implement and compare four algorithms.

The first is Visibility Graph combined with A-star. The second is Fast Path Planning, or FPP. The third is Graphs of Convex Sets, or GCS. And the final algorithm is Probabilistic Roadmap Star, or PRM-star.

These algorithms take different approaches to the same planning problem, so comparing them helps us understand their strengths and weaknesses.

In our group, I was mainly responsible for the Visibility Graph implementation, the experiment environment, and the integration of our work.

Thư worked on FPP and reproduced selected parts of the original research paper, while Toàn implemented GCS and PRM-star and helped build our common benchmark.

> **SLIDE 5: Shortest paths turn only at obstacle corners**
>
> *On screen: the three steps; visibility graph of map M04*

Now, let me explain the Visibility Graph algorithm.

The main idea is actually quite intuitive.

Imagine that we want to walk from one point to another, but there are buildings blocking our way.

If we want to find the shortest route, we usually don't need to consider every possible point in the environment. Instead, we can focus on the corners of those buildings.

This is the key observation behind Visibility Graph.

For a point robot moving among polygonal obstacles, a shortest path can be represented by straight-line segments connecting the start, the goal, and certain obstacle vertices.

Based on this property, our algorithm first collects the start point, the goal point, and all obstacle vertices.

Then, it checks every pair of points to see whether a straight line between them is collision-free.

If the line is valid, we add an edge to the graph. The edge weight is simply the Euclidean distance between the two points.

Once the graph is constructed, we use A-star to find the shortest path.

Our A-star heuristic is the straight-line distance from the current node to the goal.

This heuristic is admissible because the straight-line distance can never be longer than the actual shortest collision-free route. It is also consistent because of the triangle inequality.

As a result, A-star can find the shortest path in the visibility graph, and under our geometric assumptions, this gives us the globally shortest path in the environment.

> **SLIDE 6: VG is exact, so it is our baseline**
>
> *On screen: O(n³) on the left; the 20 and 21 example on the right*

One important limitation is computational cost.

Our implementation uses a straightforward approach that checks pairs of vertices. In the usual geometric cost model, constructing this graph can take up to O of n cubed time, where n is the number of obstacle vertices.

There are more efficient approaches, such as rotational sweep, but we did not implement them in this project.

Because Visibility Graph provides an optimal path-length reference for our two-dimensional problem, we use it as the baseline to evaluate the other algorithms.

For example, if another algorithm produces a path of length 21, while Visibility Graph finds a path of length 20, the optimality gap is 5 percent.

This gives us a consistent way to measure solution quality.

> **SLIDE 4: We tested on 4 hand-made and 30 generated maps**
>
> *On screen: the two map groups; bar chart of the 2,700 runs*

Moving on to our experiments, we prepared two groups of environments.

The first group contains four manually designed maps, called M01 to M04.

We used these maps to check the algorithms and visualize different situations, including simple obstacles, cluttered environments, and narrow passages.

The second group contains 30 generated benchmark maps, called B01 to B30.

These are divided into three categories: Simple, Cluttered, and Narrow Passage.

All four algorithms were tested on the same 30 maps.

In total, we collected 2,700 runs: 150 for Visibility Graph, 150 for FPP, 900 for GCS, and 1,500 for PRM-star.

We measured path success, path length, optimality gap, running time, and other available performance metrics.

> **SLIDE 7: Building the graph dominates the run time**
>
> *On screen: bar chart of graph building and A\* search times on M01–M04*

For Visibility Graph, one result worth mentioning is that graph construction takes much longer than the A-star search itself.

This makes sense because most of the work happens when checking which pairs of vertices can be connected.

We also found that Visibility Graph was very fast on simple maps, but its construction cost increased with more complex geometry.

Overall, Visibility Graph gives us a reliable reference for evaluating path quality, but building the graph can become expensive as the environment gets larger.

That is why we were interested in alternative approaches that represent the free space differently.

And this brings us to the next algorithm.

I will now hand over to Thu, who will explain our Fast Path Planning implementation and paper reproduction.

# 2. Thu — Fast Path Planning & Paper Reproduction

Estimated speaking time: ~6 minutes | Read naturally, with short pauses.

> **SLIDE 8: Fast Path Planning**
>
> *On screen: section title and the paper; drawing of map M02*

Thank you, Hieu.

Hello everyone, my name is Thu. In this project, I was mainly responsible for implementing Fast Path Planning, or FPP, and reproducing selected parts of the original research paper.

The paper we studied is called Fast Path Planning Through Large Collections of Safe Boxes, by Marcucci and his co-authors.

> **SLIDE 9: FPP plans through overlapping safe boxes**
>
> *On screen: safe boxes on map M02; three key ideas*

Before explaining the implementation, I want to start with the main idea behind FPP.

Unlike Visibility Graph, which connects obstacle vertices, FPP represents free space using a collection of safe boxes.

Each box is a rectangular region where the robot can move without hitting an obstacle.

And because a rectangle is convex, any straight-line segment connecting two points inside the same box is also inside that box.

This is a very useful property, because it gives us a simple way to guarantee collision-free movement.

Instead of checking every possible path through the whole environment, we can work with a collection of safe regions and the connections between them.

> **SLIDE 10: Prepare offline, then answer online**
>
> *On screen: offline steps, the difference from the paper, online steps*

The FPP algorithm has two main stages: offline preprocessing and online planning.

Let's start with the offline stage.

First, we generate a collection of safe boxes.

For the axis-aligned rectangular obstacles used in our benchmark, our implementation constructs a box cover of the free space.

Then, we calculate which boxes overlap.

For every pair of overlapping boxes, we create a vertex in what is called a line graph.

Two vertices are connected when their corresponding intersections share a box.

After constructing this graph, we assign a representative point to each vertex.

These representative points are important because their positions affect the edge weights and, consequently, the box sequence selected during online planning.

In the original paper, the authors use convex optimization formulations based on second-order cone programming.

In our implementation, we use a different numerical approach: L-BFGS-B with a smooth approximation of Euclidean distance.

This is one of the differences between our reproduction and the original paper, and we make it clear in our report.

Now, let's move to the online stage.

Given a starting point and a destination, we first determine which safe boxes contain these points.

Then, we connect them to the precomputed graph and run Dijkstra's algorithm to find a feasible sequence of overlapping boxes.

However, there is an important detail here.

The shortest path in the representative-point graph is not necessarily the shortest path in the actual geometric environment.

The graph helps us choose a sequence of safe regions, but the representative points are only approximations.

So after finding the box sequence, we perform another optimization step.

We introduce waypoints inside the intersections of consecutive boxes, and adjust these waypoints to reduce the total length of the polygonal path.

The algorithm can also try to improve the selected box sequence by inserting additional safe boxes.

This is based on a dual optimality condition from the original paper.

Our implementation uses that condition as a heuristic, because we use finite-iteration numerical optimization rather than the exact conic-solver workflow.

> **SLIDE 11: Always safe, but not always shortest**
>
> *On screen: FPP path (blue) and VG path (dashed) on map M04; 3 of 4 and +2.36%*

Now, a natural question is: how do we know the final path is safe?

The answer comes from convexity.

For each path segment, both endpoints belong to the same safe box.

Since that box is convex, the entire segment stays inside the box.

And since every box lies in free space, the path is collision-free.

This is one of the main advantages of the FPP representation.

However, FPP does not guarantee that its final path is globally shortest.

The algorithm may select a box sequence that is feasible but longer than another possible route.

We actually observed this limitation in our experiments.

On three of our four sanity-check maps, FPP matched the Visibility Graph path length.

But on the fourth map, M04, FPP produced a path approximately 2.36 percent longer than the optimal path.

This was an interesting result because it showed that a collision-free and locally improved path is not necessarily globally optimal.

> **SLIDE 12: FPP matched VG on all 30 benchmark maps**
>
> *On screen: bar chart of VG and FPP times; 150 / 150*

For the main 30-map benchmark, FPP performed very well.

All 150 FPP runs were successful, and its path lengths matched the Visibility Graph baseline within numerical tolerance on every map.

In terms of running time, FPP was also competitive.

For example, on the Cluttered maps, the median total time was about 3.1 milliseconds, compared with 9.1 milliseconds for Visibility Graph.

On the Narrow Passage maps, FPP took about 2.2 milliseconds, compared with 4.5 milliseconds for Visibility Graph.

These results are specific to our small rectangular maps and our implementations. We do not claim that FPP is always faster.

> **SLIDE 13: We reproduced part of the paper at small scale**
>
> *On screen: bar chart for 25, 100 and 400 boxes; what we reproduced and left out*

Another important part of my work was reproducing selected experiments from the original research paper.

We focused on the offline graph construction, the online polygonal planning stage, and a reduced-scale box experiment.

We generated collections of 25, 100, and 400 safe boxes.

For each configuration, we measured the graph size and the offline and online running times.

For the largest case, with 400 boxes, our preprocessing time was approximately 0.094 seconds, while online planning took around 0.048 seconds.

However, we only used one random seed for this reproduction experiment, so it should be interpreted as a small-scale reproduction rather than a complete validation of the original paper's performance claims.

We also did not reproduce the paper's Bézier smoothing stage, three-dimensional planning experiments, or the larger optimization benchmarks.

These exclusions were intentional, because our group focused on geometric shortest-path planning in two dimensions.

To summarize my part, FPP demonstrates how convex safe regions can simplify collision-free path planning.

It can produce good paths with fast online computations after preprocessing, but the quality depends on the selected box sequence and the numerical optimization.

Our M04 result is a useful reminder of that limitation.

Next, Toan will present the remaining two algorithms, Graphs of Convex Sets and PRM-star, and discuss the overall experimental results.

Thank you.

# 3. Toan — GCS, PRM\* & Experimental Conclusions

Estimated speaking time: ~8–9 minutes | Read naturally, with short pauses.

> **SLIDE 14: GCS, PRM\* and results**
>
> *On screen: section title; triangulation of map M04*

Thank you, Thu.

Hello everyone, my name is Toan.

In this project, I was mainly responsible for implementing two algorithms: Graphs of Convex Sets, or GCS, and Probabilistic Roadmap Star, or PRM-star.

I also worked on our common benchmark pipeline and the experimental comparison.

I will first explain the main idea of GCS, then PRM-star, and finally summarize what we learned from comparing all four algorithms.

## GCS

> **SLIDE 15: GCS optimizes the regions and the path together**
>
> *On screen: the three steps; line with the lower and upper bounds*

Let's start with GCS.

Like FPP, GCS also uses convex regions to represent free space.

However, instead of covering the environment with overlapping rectangular boxes, our GCS implementation divides free space into triangles using constrained Delaunay triangulation.

Each triangle is a convex region, and neighboring triangles form a region graph.

The important difference between FPP and GCS is how we choose the path.

In FPP, we first select a box sequence using a graph search, and then optimize the path through that sequence.

GCS takes a different approach.

It formulates the problem so that the region sequence and the continuous path can be considered together in one optimization model.

In general, this is a mixed-integer convex problem, and it is NP-hard.

To make the problem easier, our implementation solves a convex relaxation instead.

The relaxation gives us a lower bound on the optimal path length.

Then, we use rounding to select candidate region sequences, and solve a smaller convex optimization problem to find a feasible path through each sequence.

The best feasible path gives us an upper bound.

> **SLIDE 16: On M04, GCS finds the optimal path**
>
> *On screen: triangulation of map M04. Point to the blue triangles, then to the red line*

In this figure, the blue triangles are the chosen sequence, and the red line is the final path.

Its length is 30.07, which is equal to the optimum.

So we have two values: a lower bound and an upper bound.

The difference between them tells us how much uncertainty remains about the optimality of the returned path.

If the two bounds are very close, then we have much stronger evidence of optimality.

## PRM\*

> **SLIDE 17: PRM\* connects random samples into a roadmap**
>
> *On screen: the three steps; chart of the shrinking radius*

Now, let's move to PRM-star.

PRM-star is quite different from the first three algorithms.

Instead of building a graph from obstacle vertices or dividing free space into convex regions, it samples random points in the environment.

It then connects nearby points when the straight line between them is collision-free.

These points and edges form a roadmap.

Once the roadmap is ready, we use A-star to find a path from the start to the goal.

One important parameter in PRM-star is the connection radius.

If the radius is too small, the roadmap may be disconnected.

If it is too large, we have to perform many more collision checks, making construction expensive.

In PRM-star, the radius shrinks as we add samples, in proportion to the square root of log N over N.

Under suitable assumptions, this allows the algorithm to approach the optimal path length as the number of samples increases.

This is called asymptotic optimality.

However, it does not mean that a finite number of samples will always give the shortest path.

> **SLIDE 18: More samples bring PRM\* closer to the optimum**
>
> *On screen: PRM\* roadmap on map M04 with 400 samples; table of path lengths. Point to the red line, then to the table*

This figure uses only four hundred samples, and the path length is 32.

With ten thousand samples, it goes down to 30.47, which is close to the optimum of 30.07.

PRM-star has another limitation. If it finds no path, this does not prove that no path exists. Maybe we just need more samples.

## Experimental Setup

> **SLIDE 19: Same 30 maps, one fixed setup per algorithm**
>
> *On screen: table of map groups; table of runs per map*

Now, let us look at the experiments.

We ran all four algorithms on the same thirty maps. There are three groups of ten maps: simple maps with one obstacle, cluttered maps with four obstacles, and maps with narrow passages.

Each algorithm has one fixed configuration, which we chose before the experiment. GCS and PRM-star are randomized, so we ran them with many seeds: thirty seeds per map for GCS, and fifty for PRM-star. The visibility graph and FPP are deterministic, so we repeated them five times, only to measure the time.

Failed runs would also be recorded and counted in the success rate. Our reference is the visibility graph, because it gives the exact shortest path.

## Results

> **SLIDE 20: Every run found a path, and PRM\* came close**
>
> *On screen: bar chart of the PRM\* gaps; 30 / 30 and 1.47%*

Let us start with path quality. All four algorithms found a path in every run.

One interesting result from our project is that GCS matched the Visibility Graph path length on all 30 benchmark maps.

For PRM-star, the median optimality gaps were approximately 0.26 percent for Simple maps, 0.68 percent for Cluttered maps, and only 0.05 percent for Narrow Passage maps.

The largest observed gap was around 1.47 percent.

We found the Narrow Passage result especially interesting.

Normally, narrow passages are considered difficult for sampling-based planners.

But in our generated maps, the shortest routes were actually quite close to a straight line.

So even though we called these environments Narrow Passage maps, they were not necessarily the most difficult cases for PRM-star.

> **SLIDE 21: GCS needs 10–15 ms; PRM\* uses its full budget**
>
> *On screen: table of running times. Point to the GCS row, then to the PRM\* row*

Next, the running time. GCS takes about ten to fifteen milliseconds in total. PRM-star takes about one second, because that is the time budget we gave it.

> **SLIDE 22: GCS finds the best path but cannot prove it**
>
> *On screen: bar chart of the certified gaps*

GCS also gives us a lower bound. However, on every map, this bound was just the straight-line distance from start to goal.

So it was tight when the path was almost straight, but weak on the Cluttered maps, where the median certified gap was about 25 percent.

This means GCS found excellent paths, but its own relaxation was not strong enough to prove that they were optimal.

This is an important distinction between finding a good solution and being able to certify its quality.

> **SLIDE 23: A larger PRM\* radius gave no clear benefit**
>
> *On screen: two bar charts: samples and gap for three radius factors*

We also ran a separate experiment to understand how the PRM-star connection radius affects performance.

We compared three radius factors: 1.0, 1.1, and 1.5 times the theoretical reference value, on three exploratory maps.

With the largest radius, the algorithm had time for far fewer samples, and the paths were not consistently shorter.

This was a useful result because it showed that increasing connectivity is not always beneficial when computation time is limited.

> **SLIDE 24: Each algorithm has a different bottleneck**
>
> *On screen: bar chart of the largest stage of each algorithm*

Another part of our analysis was runtime scaling and profiling.

We tested different environment sizes and examined which operations consumed the most time.

For Visibility Graph, graph construction was the main cost.

For FPP, the expensive parts were building the box graph and optimizing representative points.

For GCS, solving the convex relaxation was the main bottleneck.

And for PRM-star, most of the work was spent constructing the roadmap and checking candidate edges.

These observations help explain the differences in running time between the algorithms.

## Limitations and Conclusion

> **SLIDE 25: No single method is best in every situation**
>
> *On screen: limits of our experiments, the four methods, "Thank you"*

But we also recognize the limitations of our experiments.

Our main benchmark uses relatively small, rectangular environments.

PRM-star has a fixed one-second budget, while the other algorithms run until completion, so a direct speed ranking would not be fair.

Therefore, our conclusions should be understood within the exact conditions of our experiments.

To conclude, I think the most important lesson from this project is that there is no single planning method that is best in every situation.

Visibility Graph gives us an exact shortest-path reference in two dimensions.

FPP uses safe boxes to make planning efficient.

GCS combines convex optimization with a lower-bound certificate, although the bound may be weak.

And PRM-star offers a flexible sampling-based approach that improves with more samples, but introduces randomness and computational trade-offs.

By implementing and testing these four methods, we were able to connect the theoretical properties we studied in class with actual performance measurements.

That's the end of our presentation.

Thank you for listening.

## Pronunciation Notes (Toan, not spoken)

| Written | Say |
| :--- | :--- |
| PRM\*, A\* | "P-R-M star", "A star" |
| NP-hard | "N-P hard" |
| 30.07 | "thirty point zero seven" |
| 30.47 | "thirty point four seven" |
| 1.47 % | "one point four seven percent" |
| Delaunay | "de-lo-NAY" |
| convex | "KON-veks" |
| asymptotic | "a-simp-TOT-ik" |
