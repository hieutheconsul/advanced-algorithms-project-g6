"""Visibility Graph + A* educational baseline for 2D point robots."""
import heapq
from math import hypot
from time import perf_counter
from src.geometry import free_segment, length, validate_instance
def build_visibility_graph(instance):
    """
    Build a visibility graph from a 2D polygonal map.
    Returns:
        points: list of vertex coordinates
        adj: weighted adjacency list
    """

    validate_instance(instance)

    # Step 1: Extract obstacle vertices
    corners = [
        tuple(v)
        for polygon in instance["obstacles"]
        for v in polygon
    ]

    # Step 2: Create graph nodes
    points = [
        tuple(instance["start"]),
        tuple(instance["goal"]),
        *corners
    ]

    # Step 3: Initialize adjacency list
    adj = [[] for _ in points]

    # Step 4: Connect mutually visible nodes
    for i in range(len(points)):
        for j in range(i + 1, len(points)):

            if free_segment(instance, points[i], points[j]):

                w = hypot(
                    points[i][0] - points[j][0],
                    points[i][1] - points[j][1]
                )

                adj[i].append((j, w))
                adj[j].append((i, w))

    return points, adj


def _astar(points, adj, start=0, goal=1):
    def h(u):
        a, b = points[u], points[goal]
        return hypot(a[0]-b[0], a[1]-b[1])
    dist = {start: 0.0}
    parent = {}
    queue = [(h(start), 0.0, start)]
    while queue:
        _, g, u = heapq.heappop(queue)
        if g > dist.get(u, float("inf")) + 1e-12:
            continue
        if u == goal:
            ids = [goal]
            while ids[-1] != start:
                ids.append(parent[ids[-1]])
            return [list(points[i]) for i in reversed(ids)]
        for v, w in adj[u]:
            ng = g + w
            if ng + 1e-12 < dist.get(v, float("inf")):
                dist[v] = ng
                parent[v] = u
                heapq.heappush(queue, (ng+h(v), ng, v))
    return []

def solve(instance, seed=42):
    # Step 1: Build visibility graph
    t0 = perf_counter()
    points, adj = build_visibility_graph(instance)
    build_time = perf_counter() - t0

    # Step 2: Run A*
    t1 = perf_counter()
    path = _astar(points, adj)
    search_time = perf_counter() - t1

    # Step 3: Calculate graph statistics
    n_nodes = len(points)
    n_edges = sum(len(neighbors) for neighbors in adj) // 2 #Handshaking Lemma

    # Step 4: Return results
    return {
        "success": bool(path),
        "path": path,
        "path_length": length(path) if path else None,
        "offline_time": build_time,
        "online_time": search_time,
        "total_time": build_time + search_time,
        "n_nodes": n_nodes,
        "n_edges": n_edges,
        "n_regions": None,
        "status": "ok" if path else "no_path"
    }
