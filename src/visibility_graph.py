"""Visibility Graph + A* educational baseline for 2D point robots."""
import heapq
from math import hypot
from time import perf_counter
from src.geometry import free_segment, length, validate_instance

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
    validate_instance(instance)
    t0 = perf_counter()
    corners = [tuple(v) for polygon in instance["obstacles"] for v in polygon]
    pts = [tuple(instance["start"]), tuple(instance["goal"]), *corners]
    adj = [[] for _ in pts]
    for i in range(len(pts)):
        for j in range(i+1, len(pts)):
            if free_segment(instance, pts[i], pts[j]):
                w = hypot(pts[i][0]-pts[j][0], pts[i][1]-pts[j][1])
                adj[i].append((j, w))
                adj[j].append((i, w))
    build_time = perf_counter()-t0
    t1 = perf_counter()
    path = _astar(pts, adj)
    query_time = perf_counter()-t1
    return dict(success=bool(path), path=path,
                path_length=length(path) if path else None,
                offline_time=build_time, online_time=query_time,
                n_regions=None, status="ok" if path else "no_path")
