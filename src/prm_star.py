"""Educational PRM* prototype; finite-sample experiments, no optimality claim."""
import random
import heapq
from math import hypot, log, sqrt
from time import perf_counter
from src.geometry import free_segment, free_point, length, validate_instance

def _search(points, adj):
    def h(u):
        return hypot(points[u][0]-points[1][0], points[u][1]-points[1][1])
    q = [(h(0), 0.0, 0)]
    dist = {0: 0.0}
    pred = {}
    while q:
        _, d, u = heapq.heappop(q)
        if d > dist.get(u, float("inf")) + 1e-12:
            continue
        if u == 1:
            seq = [1]
            while seq[-1] != 0:
                seq.append(pred[seq[-1]])
            return [list(points[i]) for i in reversed(seq)]
        for v, w in adj[u]:
            nd = d + w
            if nd < dist.get(v, float("inf")):
                dist[v] = nd
                pred[v] = u
                heapq.heappush(q, (nd+h(v), nd, v))
    return []

def solve(instance, seed=42, n_samples=250, gamma=35.0):
    validate_instance(instance)
    if n_samples < 2:
        raise ValueError("n_samples must be >= 2")
    t0 = perf_counter()
    rng = random.Random(seed)
    xmin, ymin, xmax, ymax = instance["bounds"]
    points = [tuple(instance["start"]), tuple(instance["goal"])]
    tries = 0
    while len(points) < n_samples+2 and tries < 100*n_samples:
        tries += 1
        p = (rng.uniform(xmin, xmax), rng.uniform(ymin, ymax))
        if free_point(instance, p):
            points.append(p)
    n = max(2, len(points)-2)
    radius = min(gamma*sqrt(log(n)/n), hypot(xmax-xmin, ymax-ymin))
    adj = [[] for _ in points]
    for i in range(len(points)):
        for j in range(i+1, len(points)):
            w = hypot(points[i][0]-points[j][0], points[i][1]-points[j][1])
            if w <= radius and free_segment(instance, points[i], points[j]):
                adj[i].append((j, w))
                adj[j].append((i, w))
    offline = perf_counter()-t0
    t1 = perf_counter()
    path = _search(points, adj)
    online = perf_counter()-t1
    return dict(success=bool(path), path=path,
                path_length=length(path) if path else None,
                offline_time=offline, online_time=online,
                n_regions=None, status="ok" if path else "no_path",
                seed=seed, n_samples=n, radius=radius)
