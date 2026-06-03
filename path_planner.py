# -*- coding: utf-8 -*-
"""
Path Planner for Lunar Environment with Elliptical Convex Obstacles.

Three approaches:
  1. A* on cost grid (fast, grid-discretized)
  2. Visibility graph + Dijkstra (exact shortest path, major obstacles only)
  3. RRT* (sampling-based, handles all obstacles)
"""

import numpy as np
import matplotlib as mpl
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.patches import Polygon as MplPolygon
from matplotlib.colors import ListedColormap
from dataclasses import dataclass
from typing import List, Tuple, Optional
import heapq

from lunar_environment import LunarEnvironment, Crater, Boulder

# Nature style
mpl.rcParams.update({
    'font.family': 'sans-serif',
    'font.sans-serif': ['Helvetica', 'Arial', 'DejaVu Sans'],
    'font.size': 7,
    'axes.linewidth': 0.5,
    'axes.spines.top': False,
    'axes.spines.right': False,
    'xtick.major.width': 0.4,
    'ytick.major.width': 0.4,
    'xtick.major.size': 2.5,
    'ytick.major.size': 2.5,
    'xtick.labelsize': 6,
    'ytick.labelsize': 6,
    'figure.dpi': 150,
    'savefig.dpi': 300,
    'savefig.bbox': 'tight',
    'savefig.pad_inches': 0.05,
})


# ── Collision Detection (pure numpy, no shapely) ──────────────────

def _point_in_polygon(px, py, verts):
    """Ray casting: check if point is inside convex polygon."""
    n = len(verts)
    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = verts[i]
        xj, yj = verts[j]
        if ((yi > py) != (yj > py)) and (px < (xj - xi) * (py - yi) / (yj - yi) + xi):
            inside = not inside
        j = i
    return inside


def _segments_intersect(p1, p2, p3, p4):
    """Check if segment p1-p2 intersects segment p3-p4."""
    d1x, d1y = p2[0] - p1[0], p2[1] - p1[1]
    d2x, d2y = p4[0] - p3[0], p4[1] - p3[1]
    cross = d1x * d2y - d1y * d2x
    if abs(cross) < 1e-12:
        return False
    t = ((p3[0] - p1[0]) * d2y - (p3[1] - p1[1]) * d2x) / cross
    u = ((p3[0] - p1[0]) * d1y - (p3[1] - p1[1]) * d1x) / cross
    return 0 < t < 1 and 0 < u < 1


def _line_intersects_polygon(x1, y1, x2, y2, verts):
    """Check if line segment intersects polygon interior."""
    n = len(verts)
    for i in range(n):
        j = (i + 1) % n
        if _segments_intersect((x1, y1), (x2, y2), verts[i], verts[j]):
            return True
    # Check if either endpoint is inside
    if _point_in_polygon(x1, y1, verts) or _point_in_polygon(x2, y2, verts):
        return True
    return False


class CollisionChecker:
    """Fast collision checking with convex polygon obstacles."""

    def __init__(self, env: LunarEnvironment, major_only: bool = False):
        self.env = env
        self.polygons = []

        for c in env.craters:
            if major_only and c.rx < 0.8:
                continue
            self.polygons.append(c.vertices(n=24))

        if not major_only:
            for b in env.boulders:
                self.polygons.append(b.vertices(n=12))

    def point_in_obstacle(self, x, y):
        for verts in self.polygons:
            if _point_in_polygon(x, y, verts):
                return True
        return False

    def segment_free(self, x1, y1, x2, y2):
        for verts in self.polygons:
            if _line_intersects_polygon(x1, y1, x2, y2, verts):
                return False
        return True


# ── A* on Cost Grid ───────────────────────────────────────────────

def astar_grid(env: LunarEnvironment,
               start: Tuple[float, float],
               goal: Tuple[float, float],
               resolution: int = 200) -> Optional[List[Tuple[float, float]]]:
    """A* search on discretized cost grid."""
    res = resolution
    size = env.size
    cell = size / res

    sx, sy = int(start[0] / cell), int(start[1] / cell)
    gx, gy = int(goal[0] / cell), int(goal[1] / cell)
    sx, sy = np.clip(sx, 0, res - 1), np.clip(sy, 0, res - 1)
    gx, gy = np.clip(gx, 0, res - 1), np.clip(gy, 0, res - 1)

    # Resample cost grid
    from scipy.ndimage import zoom
    cost_grid = zoom(env.cost_map, res / env.res, order=1)
    cost_grid = np.clip(cost_grid, 1, 50)
    obs_mask = zoom(env.get_obstacle_mask().astype(float), res / env.res, order=0)
    cost_grid[obs_mask > 0.5] = 1000

    neighbors = [(-1, 0), (1, 0), (0, -1), (0, 1),
                 (-1, -1), (-1, 1), (1, -1), (1, 1)]
    dist_f = [1, 1, 1, 1, 1.414, 1.414, 1.414, 1.414]

    def h(ax, ay):
        return np.sqrt((ax - gx)**2 + (ay - gy)**2) * cell

    open_set = [(h(sx, sy), 0, sx, sy)]
    came_from = {}
    g_score = {(sx, sy): 0}
    visited = set()

    while open_set:
        f, g, cx, cy = heapq.heappop(open_set)
        if (cx, cy) in visited:
            continue
        visited.add((cx, cy))
        if cx == gx and cy == gy:
            path = []
            node = (gx, gy)
            while node in came_from:
                path.append((node[0] * cell, node[1] * cell))
                node = came_from[node]
            path.append(start)
            path.reverse()
            return path
        for (dx, dy), df in zip(neighbors, dist_f):
            nx, ny = cx + dx, cy + dy
            if 0 <= nx < res and 0 <= ny < res and (nx, ny) not in visited:
                move_cost = cost_grid[ny, nx] * df * cell
                ng = g + move_cost
                if ng < g_score.get((nx, ny), float('inf')):
                    g_score[(nx, ny)] = ng
                    came_from[(nx, ny)] = (cx, cy)
                    heapq.heappush(open_set, (ng + h(nx, ny), ng, nx, ny))
    return None


# ── Visibility Graph + Dijkstra ───────────────────────────────────

def visibility_graph_path(env: LunarEnvironment,
                          start: Tuple[float, float],
                          goal: Tuple[float, float]) -> Optional[List[Tuple[float, float]]]:
    """
    Exact shortest path via visibility graph.
    Only uses major craters (rx >= 0.8 km) to keep graph manageable.
    """
    checker = CollisionChecker(env, major_only=True)

    nodes = [start, goal]
    for c in env.craters:
        if c.rx >= 0.8:
            verts = c.vertices(n=16)
            for v in verts:
                nodes.append((v[0], v[1]))

    n = len(nodes)
    print(f"    Visibility graph: {n} nodes")

    # Build adjacency
    adj = {i: [] for i in range(n)}
    for i in range(n):
        for j in range(i + 1, n):
            x1, y1 = nodes[i]
            x2, y2 = nodes[j]
            if checker.segment_free(x1, y1, x2, y2):
                d = np.sqrt((x2 - x1)**2 + (y2 - y1)**2)
                adj[i].append((j, d))
                adj[j].append((i, d))

    # Dijkstra
    dist = [float('inf')] * n
    prev = [-1] * n
    dist[0] = 0
    pq = [(0, 0)]
    while pq:
        d, u = heapq.heappop(pq)
        if d > dist[u]:
            continue
        if u == 1:
            break
        for v, w in adj[u]:
            if dist[u] + w < dist[v]:
                dist[v] = dist[u] + w
                prev[v] = u
                heapq.heappush(pq, (dist[v], v))

    if dist[1] == float('inf'):
        return None
    path = []
    node = 1
    while node != -1:
        path.append(nodes[node])
        node = prev[node]
    path.reverse()
    return path


# ── RRT* ──────────────────────────────────────────────────────────

def rrt_star(env: LunarEnvironment,
             start: Tuple[float, float],
             goal: Tuple[float, float],
             max_iter: int = 3000,
             step_size: float = 3.0,
             goal_bias: float = 0.1) -> Optional[List[Tuple[float, float]]]:
    """RRT* path planning with obstacle avoidance."""
    checker = CollisionChecker(env, major_only=False)
    rng = np.random.RandomState(42)
    size = env.size

    tree = [(start[0], start[1], -1)]
    tree_coords = [start]

    def nearest_node(x, y):
        coords = np.array(tree_coords)
        dists = np.sqrt((coords[:, 0] - x)**2 + (coords[:, 1] - y)**2)
        return int(np.argmin(dists))

    for _ in range(max_iter):
        if rng.random() < goal_bias:
            rx, ry = goal
        else:
            rx = rng.uniform(1, size - 1)
            ry = rng.uniform(1, size - 1)

        nearest = nearest_node(rx, ry)
        nx, ny = tree_coords[nearest]
        dx, dy = rx - nx, ry - ny
        d = np.sqrt(dx**2 + dy**2)
        if d <= step_size:
            sx, sy = rx, ry
        else:
            sx, sy = nx + dx * step_size / d, ny + dy * step_size / d

        if not checker.segment_free(nx, ny, sx, sy):
            continue
        if checker.point_in_obstacle(sx, sy):
            continue

        tree.append((sx, sy, nearest))
        tree_coords.append((sx, sy))

        dist_to_goal = np.sqrt((sx - goal[0])**2 + (sy - goal[1])**2)
        if dist_to_goal < step_size * 1.5:
            if checker.segment_free(sx, sy, goal[0], goal[1]):
                tree.append((goal[0], goal[1], len(tree) - 1))
                tree_coords.append(goal)
                path = []
                node = len(tree) - 1
                while node != -1:
                    path.append((tree[node][0], tree[node][1]))
                    node = tree[node][2]
                path.reverse()
                return path
    return None


# ── Visualization ─────────────────────────────────────────────────

def plot_path_comparison(env: LunarEnvironment,
                         start: Tuple[float, float],
                         goal: Tuple[float, float],
                         output_path: str = None):
    """Plot environment with paths from all three methods."""
    print("  Running A* grid search...")
    path_astar = astar_grid(env, start, goal, resolution=200)
    print(f"    A* path: {len(path_astar) if path_astar else 'None'} points")

    print("  Running visibility graph search...")
    path_vis = visibility_graph_path(env, start, goal)
    print(f"    Visibility path: {len(path_vis) if path_vis else 'None'} points")

    print("  Running RRT* search...")
    path_rrt = rrt_star(env, start, goal, max_iter=5000, step_size=3.0)
    print(f"    RRT* path: {len(path_rrt) if path_rrt else 'None'} points")

    fig, axes = plt.subplots(1, 2, figsize=(7.2, 3.3))
    colors = {'A*': '#2166AC', 'Visibility': '#B2182B', 'RRT*': '#1B7837'}

    for idx, ax in enumerate(axes):
        # Background
        obs_mask = env.get_obstacle_mask().astype(float)
        cmap_bin = ListedColormap(['#E8E8F0', '#2D2D44'])
        ax.pcolormesh(env.X, env.Y, obs_mask, cmap=cmap_bin,
                      shading='auto', rasterized=True, vmin=0, vmax=1)

        # Crater polygons
        for c in env.craters:
            verts = c.vertices(n=36)
            poly = MplPolygon(verts, closed=True, fill=False,
                              edgecolor='#999', linewidth=0.4, alpha=0.6)
            ax.add_patch(poly)

        # Boulder polygons
        for b in env.boulders:
            verts = b.vertices(n=12)
            poly = MplPolygon(verts, closed=True, fill=True,
                              facecolor='#2D2D44', edgecolor='#666',
                              linewidth=0.2, alpha=0.5)
            ax.add_patch(poly)

        if idx == 0:
            if path_astar:
                px = [p[0] for p in path_astar]
                py = [p[1] for p in path_astar]
                ax.plot(px, py, '-', color=colors['A*'], lw=1.2,
                        alpha=0.9, label=f'A* ({len(path_astar)} pts)', zorder=3)
            ax.set_title('(a) A* grid search', fontsize=8,
                         fontweight='bold', loc='left', pad=6)
        else:
            if path_vis:
                px = [p[0] for p in path_vis]
                py = [p[1] for p in path_vis]
                ax.plot(px, py, '-', color=colors['Visibility'], lw=1.2,
                        alpha=0.9, label=f'Visibility ({len(path_vis)} pts)', zorder=3)
            if path_rrt:
                px = [p[0] for p in path_rrt]
                py = [p[1] for p in path_rrt]
                ax.plot(px, py, '-', color=colors['RRT*'], lw=1.0,
                        alpha=0.7, label=f'RRT* ({len(path_rrt)} pts)', zorder=2)
            ax.set_title('(b) Visibility graph + RRT*', fontsize=8,
                         fontweight='bold', loc='left', pad=6)

        # Start / Goal
        ax.plot(start[0], start[1], 'o', color='#FFB300', markersize=6,
                markeredgecolor='#E65100', markeredgewidth=0.8, zorder=5)
        ax.plot(goal[0], goal[1], '*', color='#E53935', markersize=8,
                markeredgecolor='#B71C1C', markeredgewidth=0.5, zorder=5)
        ax.annotate('S', start, fontsize=5, ha='center', va='bottom',
                    fontweight='bold', color='#E65100',
                    xytext=(0, 4), textcoords='offset points')
        ax.annotate('G', goal, fontsize=5, ha='center', va='bottom',
                    fontweight='bold', color='#B71C1C',
                    xytext=(0, 4), textcoords='offset points')

        ax.set_xlim(0, env.size)
        ax.set_ylim(0, env.size)
        ax.set_aspect('equal')
        ax.set_xlabel('X (km)', fontsize=7)
        ax.set_ylabel('Y (km)', fontsize=7)
        ax.legend(loc='upper right', fontsize=5, framealpha=0.9,
                  edgecolor='#CCCCCC')

    fig.suptitle('Path Planning with Elliptical Convex Obstacles',
                 fontsize=9, fontweight='bold', y=0.99)
    plt.tight_layout()

    if output_path:
        fig.savefig(output_path, dpi=300, bbox_inches='tight')
        print(f"Saved: {output_path}")
    plt.close(fig)
    return fig


if __name__ == '__main__':
    import os
    output_dir = 'figures'
    os.makedirs(output_dir, exist_ok=True)

    print("Generating lunar environment...")
    env = LunarEnvironment(size_km=100.0, resolution=500, seed=42)
    env.generate()

    start = (5.0, 5.0)
    goal = (95.0, 95.0)
    print(f"Start: {start}, Goal: {goal}")
    plot_path_comparison(env, start, goal,
                         output_path=os.path.join(output_dir, 'path_planning.png'))
    print("Done.")
