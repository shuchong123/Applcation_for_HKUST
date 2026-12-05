# -*- coding: utf-8 -*-
"""
测试 Coarse_LazyTheta3D.py（含 binvox Z翻转起终点对照）
------------------------------------------------------------
功能：
  ✅ 使用 binvox 文件加载并自动反转Z
  ✅ 可视化原始 Lazy-Theta* 路径
  ✅ 同时显示 Z轴反向坐标下的起点/终点位置 + 标签文字
"""

import open3d as o3d
import numpy as np
import time, os
import binvox_rw
from Lazy_theta_star_coarse import coarse_lazytheta_path


# ===========================================================
# 参数区
# ===========================================================
BINVOX_PATH = r"E:\17suo\final_test_3d_9\map_model\city.binvox"
PLY_PATH    = r"E:\17suo\final_test_3d_9\map_model\city.ply"

START = (0,0,100)
GOAL  = (-2005.02087, 2334.13696, -0.763856769)

SPHERE_CENTER =  (-2168.81, 1443.67, -1.06)
SPHERE_RADIUS = 600.0


# ===========================================================
# 函数定义：binvox加载 + Z翻转
# ===========================================================
def load_binvox(path):
    with open(path, "rb") as f:
        model = binvox_rw.read_as_real_coord_array(f, fix_coords=True)
    pts = model.data.T.astype(np.float64)

    print("\n[DEBUG] --- 加载阶段 ---")
    print(f"原始坐标范围: X[{pts[:,0].min():.1f},{pts[:,0].max():.1f}]  "
          f"Y[{pts[:,1].min():.1f},{pts[:,1].max():.1f}]  "
          f"Z[{pts[:,2].min():.1f},{pts[:,2].max():.1f}]")

    # === Z轴反向 ===
    pts[:, [0, 1]] = pts[:, [1, 0]]

    print(f"反转后坐标范围: X[{pts[:,0].min():.1f},{pts[:,0].max():.1f}]  "
          f"Y[{pts[:,1].min():.1f},{pts[:,1].max():.1f}]  "
          f"Z[{pts[:,2].min():.1f},{pts[:,2].max():.1f}]")
    print(f"Z样本(前5): {np.round(pts[:5,2],2)}")
    print(f"[INFO] 原始体素点数: {len(pts)} (Z轴已翻转)\n")
    return pts


# ===========================================================
# 加载 binvox 数据（用于可视化）
# ===========================================================
voxel_pcd = None
if os.path.exists(BINVOX_PATH):
    pts = load_binvox(BINVOX_PATH)
    voxel_pcd = o3d.geometry.PointCloud()
    voxel_pcd.points = o3d.utility.Vector3dVector(pts)
    voxel_pcd.paint_uniform_color([0.7, 0.7, 0.7])
else:
    print(f"[WARN] 未找到 binvox 文件: {BINVOX_PATH}")

# ===========================================================
# Lazy-Theta* 路径规划
# ===========================================================
print("\n[TEST] 执行 Lazy-Theta* 粗框架路径规划 ...")
t0 = time.time()
path, mesh_vis = coarse_lazytheta_path(
    ply_path=PLY_PATH,
    start=START,
    goal=GOAL,
    voxel_size=5.0,
    cell_size=30.0,
    max_radius=2000.0,
)
print(f"[INFO] 总耗时 {time.time() - t0:.2f}s")

# ===========================================================
# 创建原始视图对象
# ===========================================================
scene_objects_1 = []
if path is not None and len(path) > 1:
    mesh_vis.compute_vertex_normals()
    mesh_vis.paint_uniform_color([0.3, 0.8, 0.3])
    pts_np = np.array(path)
    lines = [[i, i + 1] for i in range(len(pts_np) - 1)]
    ls = o3d.geometry.LineSet(
        points=o3d.utility.Vector3dVector(pts_np),
        lines=o3d.utility.Vector2iVector(lines)
    )
    ls.colors = o3d.utility.Vector3dVector([[1, 0, 0]] * len(lines))

    s = o3d.geometry.TriangleMesh.create_sphere(radius=30.0)
    s.paint_uniform_color([0, 1, 0]); s.translate(START)
    g = o3d.geometry.TriangleMesh.create_sphere(radius=30.0)
    g.paint_uniform_color([1, 0, 1]); g.translate(GOAL)

    obstacle = o3d.geometry.TriangleMesh.create_sphere(radius=SPHERE_RADIUS)
    obstacle.paint_uniform_color([1, 0, 0]); obstacle.translate(SPHERE_CENTER)

    scene_objects_1 = [mesh_vis, ls, s, g, obstacle]
else:
    print("❌ 未找到路径或节点数不足。")

# ===========================================================
# 创建 Z翻转视图对象
# ===========================================================
START_FLIP = (START[0], START[1], START[2])
GOAL_FLIP  = (GOAL[0],  GOAL[1],  GOAL[2])

s_flip = o3d.geometry.TriangleMesh.create_sphere(radius=40.0)
s_flip.paint_uniform_color([0, 1, 0]); s_flip.translate(START_FLIP)
g_flip = o3d.geometry.TriangleMesh.create_sphere(radius=40.0)
g_flip.paint_uniform_color([1, 0, 1]); g_flip.translate(GOAL_FLIP)

line = o3d.geometry.LineSet(
    points=o3d.utility.Vector3dVector([START_FLIP, GOAL_FLIP]),
    lines=o3d.utility.Vector2iVector([[0, 1]])
)
line.colors = o3d.utility.Vector3dVector([[0, 1, 0]])

axis = o3d.geometry.TriangleMesh.create_coordinate_frame(size=500.0, origin=[0, 0, 0])

start_label = o3d.geometry.TriangleMesh.create_sphere(radius=10.0)
start_label.paint_uniform_color([0, 1, 0])
start_label.translate((START_FLIP[0], START_FLIP[1], START_FLIP[2] + 80))

goal_label = o3d.geometry.TriangleMesh.create_sphere(radius=10.0)
goal_label.paint_uniform_color([1, 0, 1])
goal_label.translate((GOAL_FLIP[0], GOAL_FLIP[1], GOAL_FLIP[2] + 80))

scene_objects_2 = [s_flip, g_flip, line, start_label, goal_label, axis]
if voxel_pcd is not None:
    scene_objects_2.insert(0, voxel_pcd)
# ===========================================================
# 将 Lazy-Theta* 路径加入到 binvox Z翻转窗口
# ===========================================================
if path is not None and len(path) > 1:
    pts_np2 = np.array(path)
    lines2 = [[i, i + 1] for i in range(len(pts_np2) - 1)]
    ls2 = o3d.geometry.LineSet(
        points=o3d.utility.Vector3dVector(pts_np2),
        lines=o3d.utility.Vector2iVector(lines2)
    )
    ls2.colors = o3d.utility.Vector3dVector([[1, 0, 0]] * len(lines2))  # 红色路径
    scene_objects_2.append(ls2)

    # 起点/终点球体（与窗口1保持一致）
    s2 = o3d.geometry.TriangleMesh.create_sphere(radius=30.0)
    s2.paint_uniform_color([0, 1, 0])
    s2.translate(START)

    g2 = o3d.geometry.TriangleMesh.create_sphere(radius=30.0)
    g2.paint_uniform_color([1, 0, 1])
    g2.translate(GOAL)

    scene_objects_2.extend([s2, g2])

# ===========================================================
# 同时显示两个窗口
# ===========================================================
vis1 = o3d.visualization.Visualizer()
vis1.create_window(window_name="Lazy-Theta* Terrain Path (Normal Z)", width=1200, height=800, left=100, top=100)
for obj in scene_objects_1:
    vis1.add_geometry(obj)

vis2 = o3d.visualization.Visualizer()
vis2.create_window(window_name="Binvox Z-Flipped Start/Goal Visualization", width=1200, height=800, left=1250, top=100)
for obj in scene_objects_2:
    vis2.add_geometry(obj)

while True:
    if not vis1.poll_events() or not vis2.poll_events():
        break
    vis1.update_renderer()
    vis2.update_renderer()

vis1.destroy_window()
vis2.destroy_window()

print("[DONE] ✅ 同时显示两个视图窗口（左：原始Z，右：Z翻转）。")
