# -*- coding: utf-8 -*-
"""
Lazy-Theta.py
------------------------------------------------------------
Lazy-Theta* 粗框架（支持外部 mesh 输入）
- 外部 mesh（已下采样）直接使用
- SAFE_DIST_M 自动转换膨胀层数
- 起终点豁免保护，防止被障碍吞没
- 含俯仰/转向/朝向锥约束（略）
- 终止条件 <1.5 稳定退出
- 自动执行平滑（首尾固定）
"""

import numpy as np
import open3d as o3d
import heapq, time, math
from scipy.ndimage import binary_dilation


# ===========================================================
# 参数区
# ===========================================================
CELL_SIZE = 30.0
SAFE_DIST_M = 45.0
STEP_BASE_M = 15.0
MAX_PITCH_DEG = 30.0
MAX_TURN_DEG = 60.0
CONE_DEG = 75.0
W_HEURISTIC = 1.6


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
    """密采样线视检测"""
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


# ===========================================================
# Lazy-Theta* 主体（无 debug）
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
        if euclid(current, goal) < 2.5:
            if current != goal:
                came_from[goal] = current
                g[goal] = g[current] + euclid(current, goal)
            break

        goal_vec = np.array(goal[:2]) - np.array(current[:2])
        gnorm = np.linalg.norm(goal_vec) + 1e-9
        goal_dir = goal_vec / gnorm

        # 周边扩张
        for dx in range(-3, 4):
            for dy in range(-3, 4):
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

                    parent = came_from.get(current)
                    if parent and line_of_sight(parent, nb, grid, step_base_vox, safe_dist_layers):
                        new_g = g[parent] + euclid(parent, nb)
                        new_parent = parent
                    else:
                        new_g = g[current] + euclid(current, nb)
                        new_parent = current

                    if nb == new_parent:
                        continue

                    came_from[nb] = new_parent
                    g[nb] = new_g

                    f_new = new_g + W_HEURISTIC * euclid(nb, goal)
                    heapq.heappush(open_list, (f_new, nb))

    if len(g) == 0:
        return []

    node = goal if goal in came_from else min(g.keys(), key=lambda n: euclid(n, goal))

    # 回溯路径
    path, visited = [], set()
    while node is not None and node not in visited:
        path.append(node)
        visited.add(node)
        node = came_from.get(node)

    return path[::-1]


# ===========================================================
# 路径平滑
# ===========================================================
def smooth_path(path_points, grid, step_vox=1, safe_layers=1,
                alpha=0.4, iter_max=12, sample_stride=2):
    if len(path_points) < 4:
        return path_points

    pts = np.array(path_points, float)
    smoothed = pts.copy()
    shape = grid.shape

    def fast_los(p1, p2):
        p1, p2 = np.array(p1, float), np.array(p2, float)
        d = np.linalg.norm(p2 - p1)
        if d < 1e-6:
            return True
        n = max(8, int(d / sample_stride))
        t = np.linspace(0, 1, n)
        xs = np.round(p1[0] + (p2[0] - p1[0]) * t).astype(int)
        ys = np.round(p1[1] + (p2[1] - p1[1]) * t).astype(int)
        zs = np.round(p1[2] + (p2[2] - p1[2]) * t).astype(int)
        xs = np.clip(xs, 0, shape[0] - 1)
        ys = np.clip(ys, 0, shape[1] - 1)
        zs = np.clip(zs, 0, shape[2] - 1)
        return not np.any(grid[xs, ys, zs] > 0)

    for _ in range(iter_max):
        moved = False
        for i in range(1, len(pts) - 1):
            p_prev, p_next = smoothed[i - 1], smoothed[i + 1]
            p_target = (p_prev + p_next) / 2
            if fast_los(p_prev, p_target) and fast_los(p_target, p_next):
                smoothed[i] = smoothed[i] * (1 - alpha) + p_target * alpha
                moved = True
        if not moved:
            break

    smoothed[0], smoothed[-1] = pts[0], pts[-1]
    return [tuple(p) for p in smoothed]


# ===========================================================
# 主函数：使用外部 mesh
# ===========================================================
def coarse_lazytheta_path(mesh, start, goal, voxel_size=15.0, cell_size=30.0, max_radius=2000.0):
    T0 = time.time()
    pts = np.asarray(mesh.vertices)

    safe_dist_layers = max(1, int(round(SAFE_DIST_M / cell_size)))
    step_base_vox = max(1, int(round(STEP_BASE_M / cell_size)))
    dist_xy = np.linalg.norm(np.array(start[:2]) - np.array(goal[:2]))
    base_radius = max(200.0, 0.5 * dist_xy)

    for scale in [1.0, 1.5, 2.0]:
        radius = min(max_radius, base_radius * scale)
        cropped = pts[
            (pts[:, 0] > min(start[0], goal[0]) - radius) &
            (pts[:, 0] < max(start[0], goal[0]) + radius) &
            (pts[:, 1] > min(start[1], goal[1]) - radius) &
            (pts[:, 1] < max(start[1], goal[1]) + radius)
        ]

        if len(cropped) < 300:
            continue

        xmin, ymin, zmin = cropped.min(0)
        xmax, ymax, zmax = cropped.max(0)
        nx = int(np.ceil((xmax - xmin) / cell_size)) + 1
        ny = int(np.ceil((ymax - ymin) / cell_size)) + 1
        nz = int(np.ceil((zmax - zmin) / cell_size)) + 1
        grid = np.zeros((nx, ny, nz), dtype=np.uint8)

        idx = ((cropped - [xmin, ymin, zmin]) / cell_size).astype(int)
        grid[idx[:, 0], idx[:, 1], idx[:, 2]] = 1

        # 实心填充
        top_idx = grid.shape[2] - np.argmax(grid[:, :, ::-1] > 0, axis=2)
        top_idx[top_idx == grid.shape[2]] = 0
        mask = (np.arange(grid.shape[2])[None, None, :] <= top_idx[:, :, None])
        grid = np.logical_or(grid, mask).astype(np.uint8)

        s_idx = np.round((np.array(start) - [xmin, ymin, zmin]) / cell_size).astype(int)
        g_idx = np.round((np.array(goal) - [xmin, ymin, zmin]) / cell_size).astype(int)

        # 起终点豁免
        def mark_region(center):
            r = max(2, int(round(SAFE_DIST_M / cell_size)))
            x0, y0, z0 = center
            for x in range(max(0, x0 - r), min(nx, x0 + r + 1)):
                for y in range(max(0, y0 - r), min(ny, y0 + r + 1)):
                    for z in range(max(0, z0 - r), min(nz, z0 + r + 1)):
                        grid[x, y, z] = 2

        mark_region(s_idx)
        mark_region(g_idx)

        # 膨胀
        inflate_layers = max(1, int(np.ceil(SAFE_DIST_M / cell_size)))
        grid = binary_dilation(grid == 1, iterations=inflate_layers).astype(np.uint8)
        grid[grid == 2] = 0

        # 起终点再清空
        for c in [s_idx, g_idx]:
            x0, y0, z0 = c
            grid[max(0, x0 - 2):x0 + 2,
                 max(0, y0 - 2):y0 + 2,
                 max(0, z0 - 2):z0 + 2] = 0

        # 搜索
        path_idx = lazy_theta_star_constrained(grid, s_idx, g_idx,
                                               step_base_vox=step_base_vox,
                                               safe_dist_layers=safe_dist_layers)

        if len(path_idx) > 2:
            path_smooth_vox = smooth_path(path_idx, grid,
                                          step_vox=step_base_vox,
                                          safe_layers=safe_dist_layers,
                                          alpha=0.4, iter_max=40)

            path_world_smooth = [
                tuple(np.array(p) * cell_size + [xmin, ymin, zmin])
                for p in path_smooth_vox
            ]
            return path_world_smooth, mesh

    return [], mesh


# ===========================================================
# binvox 加载 – 无 debug
# ===========================================================
from typing import List, Tuple
import os, binvox_rw

_cached_terrain = {}

def load_terrain_if_available(
    terrain_file: str,
    resolution: float = 15.0,
    sample_step: int = 1,
    auto_center: bool = False,
    align_to_ground: bool = False
) -> List[Tuple[float, float, float]]:

    if terrain_file in _cached_terrain:
        return _cached_terrain[terrain_file]

    binvox_path = f"{terrain_file}.binvox" if not terrain_file.endswith(".binvox") else terrain_file
    if not os.path.exists(binvox_path):
        _cached_terrain[terrain_file] = []
        return []

    try:
        t0 = time.time()

        with open(binvox_path, "rb") as f:
            model = binvox_rw.read_as_real_coord_array(
                fp=f, res=resolution, position=np.zeros(3), fix_coords=True
            )

        pts = model.data.T
        if pts.size == 0:
            return []

        if sample_step > 1:
            pts = pts[::sample_step]

        if auto_center:
            mean_shift = pts.mean(axis=0)
            pts -= mean_shift

        if align_to_ground:
            min_z = pts[:, 2].min()
            pts[:, 2] -= min_z

        obstacles = [tuple(p) for p in pts]
        _cached_terrain[terrain_file] = obstacles
        return obstacles

    except:
        _cached_terrain[terrain_file] = []
        return []
