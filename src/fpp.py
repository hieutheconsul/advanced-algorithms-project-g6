"""Fast Path Planning (FPP — Offline + Polygonal Phase) for 2D point robots.

Partial from-scratch reproduction of:
T. Marcucci, P. Nobel, R. Tedrake, and S. Boyd,
"Fast Path Planning Through Large Collections of Safe Boxes," arXiv:2305.01072v2, 2024.

Scope:
1. Cover free space with safe convex boxes (exact maximal empty rectangles).
2. Build an undirected overlap line graph and optimize representative points (Eq. 6).
3. Find an initial valid box sequence via augmented Dijkstra (with infeasibility certificate).
4. Optimize continuous waypoints in box intersections (Eq. 7) and iteratively insert boxes
   via the dual optimality check (Eqs. 8-9) with box-repetition prevention (§VI).
5. Validate the resulting path with the shared collision checker and return timing + n_regions.

Note: Smooth / Bézier Phase (§V) is explicitly excluded.
"""

from time import perf_counter
import numpy as np
import scipy.sparse as sp
from scipy.sparse.csgraph import dijkstra
from scipy.optimize import minimize

from src.geometry import free_segment, length, validate_instance


def decompose_to_safe_boxes(instance):
    """Exact maximal empty-rectangle decomposition for 2D axis-aligned polygonal maps."""
    xmin, ymin, xmax, ymax = instance["bounds"]
    obs_rects = []
    xs = {float(xmin), float(xmax)}
    ys = {float(ymin), float(ymax)}

    for polygon in instance["obstacles"]:
        arr = np.asarray(polygon, dtype=float)
        ox0, oy0 = arr.min(axis=0)
        ox1, oy1 = arr.max(axis=0)
        obs_rects.append((ox0, oy0, ox1, oy1))
        xs.update([ox0, ox1])
        ys.update([oy0, oy1])

    xs = sorted(xs)
    ys = sorted(ys)
    nx, ny = len(xs) - 1, len(ys) - 1
    free = np.ones((nx, ny), dtype=bool)

    for ix in range(nx):
        cx = 0.5 * (xs[ix] + xs[ix + 1])
        for iy in range(ny):
            cy = 0.5 * (ys[iy] + ys[iy + 1])
            for ox0, oy0, ox1, oy1 in obs_rects:
                if ox0 < cx < ox1 and oy0 < cy < oy1:
                    free[ix, iy] = False
                    break

    ps = np.zeros((nx + 1, ny + 1), dtype=int)
    ps[1:, 1:] = np.cumsum(np.cumsum(~free, axis=0), axis=1)

    def is_free_rect(i0, i1, j0, j1):
        return (ps[i1, j1] - ps[i0, j1] - ps[i1, j0] + ps[i0, j0]) == 0

    boxes_L, boxes_U = [], []
    for i0 in range(nx):
        for i1 in range(i0 + 1, nx + 1):
            for j0 in range(ny):
                for j1 in range(j0 + 1, ny + 1):
                    if not is_free_rect(i0, i1, j0, j1):
                        continue
                    if i0 > 0 and is_free_rect(i0 - 1, i1, j0, j1):
                        continue
                    if i1 < nx and is_free_rect(i0, i1 + 1, j0, j1):
                        continue
                    if j0 > 0 and is_free_rect(i0, i1, j0 - 1, j1):
                        continue
                    if j1 < ny and is_free_rect(i0, i1, j0, j1 + 1):
                        continue
                    boxes_L.append([xs[i0], ys[j0]])
                    boxes_U.append([xs[i1], ys[j1]])

    if not boxes_L:
        return np.zeros((0, 2), dtype=float), np.zeros((0, 2), dtype=float)
    return np.asarray(boxes_L, dtype=float), np.asarray(boxes_U, dtype=float)


class FPPPolygonalPlanner:
    """Offline Preprocessing (§III) + Online Polygonal Phase (§IV)."""

    def __init__(self, L, U, optimize_rep_points=True, maxiter_off=100):
        self.L = np.asarray(L, dtype=float)
        self.U = np.asarray(U, dtype=float)
        self.K, self.d = self.L.shape if len(self.L) else (0, 2)
        self.optimize_rep_points = optimize_rep_points
        self.maxiter_off = maxiter_off

        self._build_line_graph()
        self._compute_representative_points()

    def _build_line_graph(self):
        self.vertices, self.inter_L, self.inter_U = [], [], []
        self.box_to_verts = [[] for _ in range(self.K)]

        for k in range(self.K):
            l_max = np.maximum(self.L[k], self.L[k + 1 :])
            u_min = np.minimum(self.U[k], self.U[k + 1 :])
            js = np.where(np.all(l_max <= u_min + 1e-12, axis=1))[0] + (k + 1)
            for l in js:
                v_id = len(self.vertices)
                self.vertices.append((k, int(l)))
                self.inter_L.append(l_max[l - (k + 1)])
                self.inter_U.append(u_min[l - (k + 1)])
                self.box_to_verts[k].append(v_id)
                self.box_to_verts[int(l)].append(v_id)

        self.n_V = len(self.vertices)
        self.inter_L = np.array(self.inter_L) if self.n_V else np.zeros((0, self.d))
        self.inter_U = np.array(self.inter_U) if self.n_V else np.zeros((0, self.d))

        edges, self.edge_box = set(), {}
        for k in range(self.K):
            vs = self.box_to_verts[k]
            for i in range(len(vs)):
                for j in range(i + 1, len(vs)):
                    e = (vs[i], vs[j]) if vs[i] < vs[j] else (vs[j], vs[i])
                    if e not in edges:
                        edges.add(e)
                        self.edge_box[e] = k
        self.edges = np.array(list(edges), dtype=int) if edges else np.zeros((0, 2), dtype=int)
        self.n_E = len(self.edges)

    def _compute_representative_points(self):
        x0 = 0.5 * (self.inter_L + self.inter_U)
        if not self.optimize_rep_points or self.n_V == 0 or self.n_E == 0:
            self.rep_points = x0
        else:
            u_idx, v_idx = self.edges[:, 0], self.edges[:, 1]

            def obj_and_grad(x_flat):
                X = x_flat.reshape(self.n_V, self.d)
                diff = X[u_idx] - X[v_idx]
                dist = np.sqrt(np.sum(diff * diff, axis=1) + 1e-10)
                g_edge = diff / dist[:, None]
                G = np.zeros_like(X)
                np.add.at(G, u_idx, g_edge)
                np.add.at(G, v_idx, -g_edge)
                return float(np.sum(dist)), G.ravel()

            bounds = list(zip(self.inter_L.ravel(), self.inter_U.ravel()))
            res = minimize(
                obj_and_grad,
                x0.ravel(),
                jac=True,
                method="L-BFGS-B",
                bounds=bounds,
                options={"maxiter": self.maxiter_off, "ftol": 1e-6},
            )
            self.rep_points = res.x.reshape(self.n_V, self.d)

        if self.n_E > 0:
            w = np.linalg.norm(
                self.rep_points[self.edges[:, 0]] - self.rep_points[self.edges[:, 1]], axis=1
            )
            rows = np.concatenate([self.edges[:, 0], self.edges[:, 1]])
            cols = np.concatenate([self.edges[:, 1], self.edges[:, 0]])
            self.adj = sp.csr_matrix(
                (np.concatenate([w, w]), (rows, cols)), shape=(self.n_V, self.n_V)
            )
        else:
            self.adj = sp.csr_matrix((self.n_V, self.n_V))

    def _stabbing_boxes(self, pt):
        if self.K == 0:
            return np.array([], dtype=int)
        return np.where(np.all((self.L <= pt + 1e-12) & (pt <= self.U + 1e-12), axis=1))[0]

    def _optimize_polygonal_curve(self, p_init, p_term, box_seq):
        N = len(box_seq)
        if N == 1:
            return np.vstack([p_init, p_term])
        M = N - 1
        l_b = np.maximum(self.L[box_seq[:-1]], self.L[box_seq[1:]])
        u_b = np.minimum(self.U[box_seq[:-1]], self.U[box_seq[1:]])
        y0 = 0.5 * (l_b + u_b)

        def obj_and_grad(y_flat):
            Y = y_flat.reshape(M, self.d)
            P = np.vstack([p_init, Y, p_term])
            diff = P[1:] - P[:-1]
            dist = np.sqrt(np.sum(diff * diff, axis=1) + 1e-12)
            g_seg = diff / dist[:, None]
            return float(np.sum(dist)), (g_seg[:-1] - g_seg[1:]).ravel()

        bounds = list(zip(l_b.ravel(), u_b.ravel()))
        res = minimize(
            obj_and_grad,
            y0.ravel(),
            jac=True,
            method="L-BFGS-B",
            bounds=bounds,
            options={"maxiter": 400, "ftol": 1e-11, "gtol": 1e-8},
        )
        return np.vstack([p_init, res.x.reshape(M, self.d), p_term])

    def _check_box_insertion(self, y_prev, y_j, y_next, s_j, s_next, k):
        v1, v2 = y_j - y_prev, y_next - y_j
        n1, n2 = np.linalg.norm(v1), np.linalg.norm(v2)
        if n1 < 1e-8 or n2 < 1e-8:
            return 0.0
        lam1, lam2 = v1 / n1, v2 / n2
        l1, u1 = np.maximum(self.L[s_j], self.L[k]), np.minimum(self.U[s_j], self.U[k])
        l2, u2 = np.maximum(self.L[k], self.L[s_next]), np.minimum(self.U[k], self.U[s_next])
        tol = 1e-6
        c1, c2 = np.full(self.d, -np.inf), np.full(self.d, np.inf)
        m = y_j > l1 + tol
        c1[m] = np.maximum(c1[m], lam1[m])
        m = y_j < u1 - tol
        c2[m] = np.minimum(c2[m], lam1[m])
        m = y_j > l2 + tol
        c2[m] = np.minimum(c2[m], lam2[m])
        m = y_j < u2 - tol
        c1[m] = np.maximum(c1[m], lam2[m])
        if np.any(c1 > c2 + 1e-8):
            return np.inf
        return float(np.linalg.norm(np.minimum(c2, np.maximum(c1, 0.0))))

    def plan(self, p_init, p_term, max_iters=15):
        p_init = np.asarray(p_init, dtype=float)
        p_term = np.asarray(p_term, dtype=float)
        init_boxes = self._stabbing_boxes(p_init)
        term_boxes = self._stabbing_boxes(p_term)
        if len(init_boxes) == 0 or len(term_boxes) == 0:
            return []

        common = np.intersect1d(init_boxes, term_boxes)
        if len(common) > 0:
            return [p_init.tolist(), p_term.tolist()]

        src, dst = self.n_V, self.n_V + 1
        rows, cols, data = [], [], []
        for b in init_boxes:
            for v in self.box_to_verts[b]:
                w = float(np.linalg.norm(self.rep_points[v] - p_init))
                rows.extend([src, v])
                cols.extend([v, src])
                data.extend([w, w])
        for b in term_boxes:
            for v in self.box_to_verts[b]:
                w = float(np.linalg.norm(self.rep_points[v] - p_term))
                rows.extend([dst, v])
                cols.extend([v, dst])
                data.extend([w, w])

        aug = sp.coo_matrix((data, (rows, cols)), shape=(self.n_V + 2, self.n_V + 2))
        base = self.adj.tocoo()
        full_adj = sp.csr_matrix(
            (
                np.concatenate([base.data, aug.data]),
                (np.concatenate([base.row, aug.row]), np.concatenate([base.col, aug.col])),
            ),
            shape=(self.n_V + 2, self.n_V + 2),
        )

        dist, pred = dijkstra(full_adj, directed=False, indices=src, return_predecessors=True)
        if not np.isfinite(dist[dst]):
            return []

        v_path, curr = [], dst
        while curr != src:
            v_path.append(curr)
            curr = pred[curr]
        v_path.append(src)
        v_path.reverse()
        inner_vs = v_path[1:-1]

        box_seq = [[b for b in self.vertices[inner_vs[0]] if b in init_boxes][0]]
        for i in range(len(inner_vs) - 1):
            e = (
                (inner_vs[i], inner_vs[i + 1])
                if inner_vs[i] < inner_vs[i + 1]
                else (inner_vs[i + 1], inner_vs[i])
            )
            box_seq.append(self.edge_box[e])
        box_seq.append([b for b in self.vertices[inner_vs[-1]] if b in term_boxes][0])

        path = self._optimize_polygonal_curve(p_init, p_term, box_seq)
        used_boxes = set(box_seq)

        for _ in range(max_iters):
            new_seq, inserted = [box_seq[0]], False
            for j in range(1, len(box_seq)):
                s_j, s_next = box_seq[j - 1], box_seq[j]
                best_k, best_norm = None, 1.0 + 1e-3
                for k in self._stabbing_boxes(path[j]):
                    k_int = int(k)
                    if k_int in used_boxes:
                        continue
                    nl = self._check_box_insertion(
                        path[j - 1], path[j], path[j + 1], s_j, s_next, k_int
                    )
                    if nl > best_norm:
                        best_norm, best_k = nl, k_int
                if best_k is not None:
                    new_seq.append(best_k)
                    used_boxes.add(best_k)
                    inserted = True
                new_seq.append(s_next)
            if not inserted:
                break
            box_seq = new_seq
            path = self._optimize_polygonal_curve(p_init, p_term, box_seq)

        return [pt.tolist() for pt in path]


def solve(instance, seed=42, optimize_rep_points=True):
    """Common interface matching src/visibility_graph.py and experiments/run.py."""
    validate_instance(instance)

    # Step 1: Offline (safe-box decomposition + overlap line graph + representative points)
    t0 = perf_counter()
    L, U = decompose_to_safe_boxes(instance)
    planner = FPPPolygonalPlanner(L, U, optimize_rep_points=optimize_rep_points)
    offline_time = perf_counter() - t0

    # Step 2: Online (augmented Dijkstra + iterative polygonal waypoint optimization)
    t1 = perf_counter()
    path = planner.plan(instance["start"], instance["goal"])
    online_time = perf_counter() - t1

    # Step 3: Validate collision-free path against shared geometry policy
    valid_path = bool(path) and all(
        free_segment(instance, tuple(path[i]), tuple(path[i + 1]))
        for i in range(len(path) - 1)
    )
    if path and not valid_path:
        path = []

    return {
        "success": valid_path,
        "path": path,
        "path_length": length(path) if valid_path else None,
        "offline_time": offline_time,
        "online_time": online_time,
        "total_time": offline_time + online_time,
        "n_nodes": planner.n_V,
        "n_edges": planner.n_E,
        "n_regions": planner.K,
        "status": "ok" if valid_path else "no_path",
    }