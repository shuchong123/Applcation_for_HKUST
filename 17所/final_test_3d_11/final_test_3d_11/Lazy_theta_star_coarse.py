# -*- coding: utf-8 -*-
"""
Coarse_LazyTheta3D_constrained_fast_protected_dynamic_final.py
------------------------------------------------------------
Lazy-Theta* 粗框架 + 飞行约束 + PLY地形支持 + 动态豁免保护版（终点修复旧逻辑版）
✅ 改进要点：
  - 旧版距离终止条件 (<1.5) 回归，保证稳定退出
  - 起终点豁免保护
  - 平滑路径（首尾固定，快速版本）
  - 搜索与显示稳定，SAFE_DIST=45 仍能收敛
"""

import numpy as np
import open3d as o3d
import heapq, time, math
from scipy.ndimage import binary_dilation

# ===========================================================
# 参数区
# ===========================================================
MAX_PITCH_DEG = 30.0
MAX_TURN_DEG = 60.0
SAFE_Z_MARGIN = 2
SAFE_DIST_M = 45.0
STEP_BASE_M = 15.0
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
# Lazy-Theta 主体
# ===========================================================
def lazy_theta_star_constrained(grid, start, goal, step_base_vox=1, safe_dist_layers=1):
    start, goal = tuple(start), tuple(goal)
    open_list = [(euclid(start, goal), start)]
    came_from, g = {start: None}, {start: 0.0}
    t0 = time.time()

    while open_list:
        _, current = heapq.heappop(open_list)

        # [PATCH_EXIT_CONDITION_OLD] —— 使用旧版终止条件（不强制 LOS）
        if euclid(current, goal) < 1.5:
            came_from[goal] = current
            g[goal] = g[current] + euclid(current, goal)
            current = goal
            print(f"[EXIT] 终止条件触发: 当前 {current}, 距离 {euclid(current, goal):.2f} < 1.5")
            break

        goal_vec = np.array(goal[:2]) - np.array(current[:2])
        gnorm = np.linalg.norm(goal_vec) + 1e-9
        goal_dir = goal_vec / gnorm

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
                        or nb[2] < SAFE_Z_MARGIN or nb[2] >= grid.shape[2]
                    ):
                        continue
                    if grid[nb] > 0:
                        continue

                    # 朝向锥剪枝
                    move_dir = np.array([dx, dy], float)
                    if np.linalg.norm(move_dir) > 1e-9:
                        cosang = np.dot(move_dir / np.linalg.norm(move_dir), goal_dir)
                        if cosang < np.cos(np.radians(CONE_DEG)):
                            continue

                    # 俯仰角约束
                    dz_val = nb[2] - current[2]
                    dist_xy = np.linalg.norm([dx, dy])
                    if dist_xy == 0:
                        continue
                    pitch = np.degrees(np.arctan2(dz_val, dist_xy))
                    if abs(pitch) > MAX_PITCH_DEG:
                        continue

                    # 转向角约束
                    parent = came_from[current]
                    if parent is not None:
                        v1 = np.array(current) - np.array(parent)
                        v2 = np.array(nb) - np.array(current)
                        turn_angle = angle_between(v1[:2], v2[:2])
                        if turn_angle > MAX_TURN_DEG:
                            continue

                    # Lazy-Theta 跳线
                    if parent and line_of_sight(parent, nb, grid, step_base_vox, safe_dist_layers):
                        new_g = g[parent] + euclid(parent, nb)
                        came_from[nb] = parent
                    else:
                        new_g = g[current] + euclid(current, nb)
                        came_from[nb] = current

                    g[nb] = new_g
                    f_new = new_g + W_HEURISTIC * euclid(nb, goal)
                    heapq.heappush(open_list, (f_new, nb))

    print(f"[TIME] Lazy-Theta* 内核耗时: {time.time() - t0:.2f}s, 节点={len(g)}")

    if len(g) == 0:
        return []

    node = min(g.keys(), key=lambda n: euclid(n, goal))
    dist_end = euclid(node, goal)
    print(f"[DEBUG] 最接近终点节点: {node}, 偏差={dist_end:.2f} 体素")
    path = []
    while node:
        path.append(node)
        node = came_from[node]
    return path[::-1]


# ===========================================================
# 平滑函数（快速版）
# ===========================================================
def smooth_path(path_points, grid, step_vox=1, safe_layers=1,
                alpha=0.4, iter_max=12, sample_stride=2):
    """快速平滑（降采样 + 早停 + 首尾固定）"""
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
        xs = np.clip(xs, 0, shape[0]-1)
        ys = np.clip(ys, 0, shape[1]-1)
        zs = np.clip(zs, 0, shape[2]-1)
        return not np.any(grid[xs, ys, zs] > 0)

    for _ in range(iter_max):
        moved = False
        for i in range(1, len(pts)-1):
            p_prev, p_next = smoothed[i-1], smoothed[i+1]
            p_target = (p_prev + p_next) / 2
            if fast_los(p_prev, p_target) and fast_los(p_target, p_next):
                smoothed[i] = smoothed[i]*(1-alpha) + p_target*alpha
                moved = True
        if not moved:
            break

    smoothed[0] = pts[0]
    smoothed[-1] = pts[-1]
    return [tuple(p) for p in smoothed]


# ===========================================================
# 主函数
# ===========================================================
def coarse_lazytheta_path(ply_path, start, goal, voxel_size=15.0, cell_size=30.0, max_radius=2000.0):
    T0 = time.time()
    print("[STEP1] 读取并下采样地形 ...")
    mesh = o3d.io.read_triangle_mesh(ply_path)
    mesh_s = mesh.simplify_vertex_clustering(voxel_size=voxel_size)
    # ===== 新增打印：mesh_s 的顶点个数 =====
    print(f"[DEBUG] simplify_vertex_clustering(voxel_size={voxel_size}) 后 mesh_s 顶点数 = {len(mesh_s.vertices)}")
    pts = np.asarray(mesh_s.vertices)
    print(f"[TIME] ↓地形加载+下采样耗时: {time.time() - T0:.2f}s, 点数={len(pts)}")

    safe_dist_layers = max(1, int(round(SAFE_DIST_M / cell_size)))
    step_base_vox = max(1, int(round(STEP_BASE_M / cell_size)))
    dist_xy = np.linalg.norm(np.array(start[:2]) - np.array(goal[:2]))
    base_radius = max(200.0, 0.5 * dist_xy)

    for scale in [1.0, 1.5, 2.0]:
        print(f"\n[STEP2] ROI 裁剪 scale={scale:.1f} ...")
        radius = min(max_radius, base_radius * scale)
        cropped = pts[
            (pts[:, 0] > min(start[0], goal[0]) - radius) &
            (pts[:, 0] < max(start[0], goal[0]) + radius) &
            (pts[:, 1] > min(start[1], goal[1]) - radius) &
            (pts[:, 1] < max(start[1], goal[1]) + radius)
        ]
        print(f"[INFO] ROI点数={len(cropped)}")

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
        print(f"[TIME] Grid 建立完成: 尺寸=({nx},{ny},{nz})")

        # 填充 & 膨胀 & 豁免（同前略）
        top_idx = grid.shape[2] - np.argmax(grid[:, :, ::-1] > 0, axis=2)
        top_idx[top_idx == grid.shape[2]] = 0
        mask = (np.arange(grid.shape[2])[None, None, :] <= top_idx[:, :, None])
        grid = np.logical_or(grid, mask).astype(np.uint8)

        s_idx = np.round((np.array(start) - [xmin, ymin, zmin]) / cell_size).astype(int)
        g_idx = np.round((np.array(goal) - [xmin, ymin, zmin]) / cell_size).astype(int)
        # ===== DEBUG: s/g index & ground top =====
        print("g_idx =", g_idx)
        print("top_idx at goal XY =", top_idx[g_idx[0], g_idx[1]])
        print("grid[g_idx] =", grid[g_idx[0], g_idx[1], g_idx[2]])

        def mark_region(center):
            r = max(2, int(round(SAFE_DIST_M / cell_size)))
            x0, y0, z0 = center
            for x in range(max(0, x0-r), min(nx, x0+r+1)):
                for y in range(max(0, y0-r), min(ny, y0+r+1)):
                    for z in range(max(0, z0-r), min(nz, z0+r+1)):
                        grid[x,y,z]=2
        mark_region(s_idx); mark_region(g_idx)

        inflate_layers = max(1, int(np.ceil(SAFE_DIST_M / cell_size)))
        grid = binary_dilation(grid==1, iterations=inflate_layers).astype(np.uint8)
        grid[grid==2]=0
        for c in [s_idx,g_idx]:
            x0,y0,z0=c; grid[max(0,x0-1):x0+2,max(0,y0-1):y0+2,max(0,z0-1):z0+2]=0

        # 搜索
        path_idx = lazy_theta_star_constrained(grid, s_idx, g_idx,
                                               step_base_vox=step_base_vox,
                                               safe_dist_layers=safe_dist_layers)
        if len(path_idx)>2:
            path_world=[tuple(np.array(p)*cell_size+[xmin,ymin,zmin]) for p in path_idx]
            print("[STEP3] 执行路径平滑 ...")
            path_smooth_vox=smooth_path(path_idx,grid,step_vox=step_base_vox,
                                        safe_layers=safe_dist_layers,alpha=0.4,iter_max=40)
            path_world_smooth=[tuple(np.array(p)*cell_size+[xmin,ymin,zmin]) for p in path_smooth_vox]
            print(f"[TOTAL] 总耗时: {time.time()-T0:.2f}s")
            return path_world_smooth, mesh_s

    print("[WARN] 所有 ROI 均失败，使用全图")
    return [], mesh_s
