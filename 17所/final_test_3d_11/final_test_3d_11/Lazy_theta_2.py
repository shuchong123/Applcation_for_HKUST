# -*- coding: utf-8 -*-
"""
Lazy-Theta_2.py
------------------------------------------------------------
Lazy-Theta* 细粒度（局部）版（智能可视检测）
用于 Function2 局部路径规划
------------------------------------------------------------
"""

import numpy as np
import open3d as o3d
import heapq, time, math
from scipy.ndimage import binary_dilation

# ===========================================================
# 参数区
# ===========================================================
CELL_SIZE = 5.0
SAFE_DIST_M = 5.0
STEP_BASE_M = 5.0
MAX_PITCH_DEG = 30.0
MAX_TURN_DEG = 60.0
CONE_DEG = 60.0
W_HEURISTIC = 1.2

# ===========================================================
# 工具函数
# ===========================================================
def euclid(a, b):
    return float(np.linalg.norm(np.array(a) - np.array(b)))

def angle_between(v1, v2):
    dot = np.dot(v1, v2)
    denom = np.linalg.norm(v1) * np.linalg.norm(v2) + 1e-6
    cos_a = np.clip(dot / denom, -1.0, 1.0)
    return np.degrees(np.arccos(cos_a))

def line_of_sight(p1, p2, grid, step_base_vox=1, safe_dist_layers=1):
    p1, p2 = np.array(p1, float), np.array(p2, float)
    dist = np.linalg.norm(p2 - p1)
    if dist < 1e-6:
        return True

    n_steps = max(int(dist * 2), int(dist / max(1, step_base_vox)), 20)
    direction = (p2 - p1) / n_steps
    shape = grid.shape

    for i in range(n_steps + 1):
        pt = p1 + direction * i
        x, y, z = np.round(pt).astype(int)

        if not (0 <= x < shape[0] and 0 <= y < shape[1] and 0 <= z < shape[2]):
            continue

        x0, x1 = max(0, x - safe_dist_layers), min(shape[0], x + safe_dist_layers + 1)
        y0, y1 = max(0, y - safe_dist_layers), min(shape[1], y + safe_dist_layers + 1)
        z0, z1 = max(0, z - safe_dist_layers), min(shape[2], z + safe_dist_layers + 1)

        if np.any(grid[x0:x1, y0:y1, z0:z1] == 1):
            return False

    return True

def line_of_sight_idx(grid, s_idx, g_idx):
    s = np.array(s_idx, dtype=int)
    g = np.array(g_idx, dtype=int)
    diff = g - s
    n = np.max(np.abs(diff))
    if n == 0:
        return True
    step = diff / float(n)

    for i in range(n + 1):
        p = np.round(s + i * step).astype(int)
        if np.any(p < 0) or np.any(p >= grid.shape):
            return False
        if grid[p[0], p[1], p[2]] != 0:
            return False

    return True


# ===========================================================
# Lazy-Theta 主体
# ===========================================================
def lazy_theta_star_constrained(grid, start, goal, step_base_vox=1, safe_dist_layers=1):
    start, goal = tuple(start), tuple(goal)
    open_list = [(euclid(start, goal), start)]
    came_from, g = {start: None}, {start: 0.0}
    closed = set()

    while open_list:
        _, current = heapq.heappop(open_list)
        if current in closed:
            continue

        closed.add(current)

        # 终止条件
        if euclid(current, goal) < 1.5:
            if current != goal:
                came_from[goal] = current
                g[goal] = g[current] + euclid(current, goal)
            break

        goal_vec = np.array(goal[:2]) - np.array(current[:2])
        gnorm = np.linalg.norm(goal_vec) + 1e-9
        goal_dir = goal_vec / gnorm

        for dx in range(-2, 3):
            for dy in range(-2, 3):
                for dz in (-1, 0, 1):
                    if dx == dy == dz == 0:
                        continue

                    nb = (current[0] + dx, current[1] + dy, current[2] + dz)

                    if (
                        nb in g
                        or nb[0] < 0 or nb[0] >= grid.shape[0]
                        or nb[1] < 0 or nb[1] >= grid.shape[1]
                        or nb[2] < 2 or nb[2] >= grid.shape[2]
                    ):
                        continue
                    if grid[nb] > 0:
                        continue

                    # 朝向锥约束
                    move_dir = np.array([dx, dy], float)
                    if np.linalg.norm(move_dir) > 1e-9:
                        cosang = np.dot(move_dir / np.linalg.norm(move_dir), goal_dir)
                        if cosang < np.cos(np.radians(CONE_DEG)):
                            continue

                    # 俯仰角
                    dz_val = nb[2] - current[2]
                    dist_xy = np.linalg.norm([dx, dy])
                    if dist_xy == 0:
                        continue
                    pitch = np.degrees(np.arctan2(dz_val, dist_xy))
                    if abs(pitch) > MAX_PITCH_DEG:
                        continue

                    # 转向角
                    parent = came_from.get(current)
                    if parent is not None:
                        v1 = np.array(current) - np.array(parent)
                        v2 = np.array(nb) - np.array(current)
                        if np.linalg.norm(v1[:2]) > 1e-6 and np.linalg.norm(v2[:2]) > 1e-6:
                            turn_angle = angle_between(v1[:2], v2[:2])
                            if turn_angle > MAX_TURN_DEG:
                                continue

                    # Lazy-Theta 连线
                    if parent and line_of_sight(parent, nb, grid, step_base_vox, safe_dist_layers):
                        new_g = g[parent] + euclid(parent, nb)
                        new_parent = parent
                    else:
                        new_g = g[current] + euclid(current, nb)
                        new_parent = current

                    came_from[nb] = new_parent
                    g[nb] = new_g
                    f_new = new_g + W_HEURISTIC * euclid(nb, goal)
                    heapq.heappush(open_list, (f_new, nb))

    if len(g) == 0:
        return []

    node = goal if goal in came_from else min(g.keys(), key=lambda n: euclid(n, goal))

    path, visited = [], set()
    while node is not None and node not in visited:
        path.append(node)
        visited.add(node)
        node = came_from.get(node)

    return path[::-1]


# ===========================================================
# 平滑
# ===========================================================
def smooth_path(path_points, grid, step_vox=1, safe_layers=1,
                alpha=0.4, iter_max=15, sample_stride=1):

    if len(path_points) < 4:
        return path_points

    pts = np.array(path_points, float)
    smoothed = pts.copy()
    shape = grid.shape

    def fast_los(p1, p2):
        p1, p2 = np.array(p1, float), np.array(p2, float)
        n = max(8, int(np.linalg.norm(p2 - p1) / sample_stride))
        xs = np.linspace(p1[0], p2[0], n).astype(int)
        ys = np.linspace(p1[1], p2[1], n).astype(int)
        zs = np.linspace(p1[2], p2[2], n).astype(int)
        xs = np.clip(xs, 0, shape[0] - 1)
        ys = np.clip(ys, 0, shape[1] - 1)
        zs = np.clip(zs, 0, shape[2] - 1)
        return not np.any(grid[xs, ys, zs] > 0)

    for _ in range(iter_max):
        moved = False
        for i in range(1, len(pts) - 1):
            p_prev, p_next = smoothed[i - 1], smoothed[i + 1]
            mid = (p_prev + p_next) / 2
            if fast_los(p_prev, mid) and fast_los(mid, p_next):
                smoothed[i] = smoothed[i] * (1 - alpha) + mid * alpha
                moved = True
        if not moved:
            break

    smoothed[0], smoothed[-1] = pts[0], pts[-1]
    return [tuple(p) for p in smoothed]


# ===========================================================
# 主入口
# ===========================================================
def coarse_lazytheta_path_2(mesh, start, goal, voxel_size=5.0, cell_size=5.0, max_radius=600.0):
    pts = np.asarray(mesh.vertices)

    safe_dist_layers = max(1, int(round(SAFE_DIST_M / cell_size)))
    step_base_vox = max(1, int(round(STEP_BASE_M / cell_size)))

    dist_xy = np.linalg.norm(np.array(start[:2]) - np.array(goal[:2]))
    base_radius = max(100.0, 0.5 * dist_xy)
    radius = min(max_radius, base_radius * 1.2)

    cropped = pts[
        (pts[:, 0] > min(start[0], goal[0]) - radius) &
        (pts[:, 0] < max(start[0], goal[0]) + radius) &
        (pts[:, 1] > min(start[1], goal[1]) - radius) &
        (pts[:, 1] < max(start[1], goal[1]) + radius)
    ]

    if len(cropped) < 200:
        return [], mesh

    xmin, ymin, zmin = cropped.min(0)
    xmax, ymax, zmax = cropped.max(0)

    zmin = min(zmin, start[2], goal[2]) - 20.0
    zmax = max(zmax, start[2], goal[2]) + 20.0

    nx = int(np.ceil((xmax - xmin) / cell_size)) + 1
    ny = int(np.ceil((ymax - ymin) / cell_size)) + 1
    nz = int(np.ceil((zmax - zmin) / cell_size)) + 1
    grid = np.zeros((nx, ny, nz), dtype=np.uint8)

    idx = ((cropped - [xmin, ymin, zmin]) / cell_size).astype(int)
    grid[idx[:, 0], idx[:, 1], idx[:, 2]] = 1
    grid = binary_dilation(grid == 1, iterations=safe_dist_layers).astype(np.uint8)

    s_idx = np.round((np.array(start) - [xmin, ymin, zmin]) / cell_size).astype(int)
    g_idx = np.round((np.array(goal) - [xmin, ymin, zmin]) / cell_size).astype(int)
    s_idx = np.clip(s_idx, 0, np.array(grid.shape) - 1)
    g_idx = np.clip(g_idx, 0, np.array(grid.shape) - 1)

    grid[s_idx[0], s_idx[1], s_idx[2]] = 0
    grid[g_idx[0], g_idx[1], g_idx[2]] = 0

    # 全局无遮挡
    if line_of_sight_idx(grid, s_idx, g_idx):
        return [start, goal], mesh

    path_idx = lazy_theta_star_constrained(
        grid, s_idx, g_idx,
        step_base_vox=step_base_vox,
        safe_dist_layers=safe_dist_layers
    )

    # 分类
    if len(path_idx) < 2:
        return [], mesh
    elif len(path_idx) == 2:
        if line_of_sight_idx(grid, s_idx, g_idx):
            return [start, goal], mesh
        else:
            return [], mesh

    # 平滑
    path_smooth_vox = smooth_path(
        path_idx, grid,
        step_vox=step_base_vox,
        safe_layers=safe_dist_layers,
        alpha=0.4
    )

    path_world_smooth = [
        tuple(np.array(p) * cell_size + [xmin, ymin, zmin])
        for p in path_smooth_vox
    ]

    return path_world_smooth, mesh
