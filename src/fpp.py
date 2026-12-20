"""Partial FPP reproduction target: NOT YET IMPLEMENTED.

Owner: Thư.
1. Cover free space with safe convex boxes.
2. Build a graph of valid overlapping boxes/intersections.
3. Find an initial valid box sequence.
4. Optimize continuous waypoints in box intersections to minimize
   Euclidean polyline length (CVXPY is permitted as a solver).
5. Validate collision-free path and return method timing + n_regions.

This is a *partial* reproduction: no smooth/Bézier phase.
Do not replace FPP with A* between box centers and call it FPP.
"""

def solve(instance, seed=42):
    raise NotImplementedError("Thư: implement and validate partial FPP")
