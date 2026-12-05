import numpy as np
from scipy import interpolate


def interpolate_smooth_path(waypoints_list, total_points=200):
    """
    【适配版】使用B样条插值，输入和输出都使用 "列表套元组" 的格式。

    这个函数被设计为即插即用模块：
    1. 它接收一个包含元组的列表作为输入，例如 [(x1,y1,z1), (x2,y2,z2), ...]。
    2. 它在内部将数据转换为 NumPy 数组以进行科学计算。
    3. 它将计算出的平滑路径（NumPy 数组）再转换回包含元组的列表格式。
    4. 最终返回一个与输入格式相同的列表。

    参数:
    - waypoints_list (list[tuple]): 原始路径点，格式为 [(x,y,z), ...]。
    - total_points (int): 你希望生成的插值点的总数。

    返回:
    - list[tuple]: 插值后的平滑路径点，格式与输入相同。
    """
    # --- 1. 输入适配：将 "列表套元组" 转换为 NumPy 数组 ---
    #    这是函数内部的第一步，对调用者透明。
    try:
        waypoints_array = np.array(waypoints_list)
    except (TypeError, ValueError):
        print("错误: 输入的路径点格式不正确，无法转换为NumPy数组。")
        return []  # 返回一个空列表表示失败

    # 检查路径点数量，如果太少则无法进行样条插值
    if len(waypoints_array) < 2:
        # 如果无法插值，直接返回原始输入（已是正确格式）
        return waypoints_list

    # --- 2. 核心插值逻辑 (与之前相同，但操作在内部数组上) ---
    k = min(3, len(waypoints_array) - 1)

    # splprep 需要 x, y, z 坐标是分开的列表或数组
    xyz_coords = [waypoints_array[:, i] for i in range(waypoints_array.shape[1])]

    tck, u = interpolate.splprep(xyz_coords, s=0, k=k)
    u_new = np.linspace(u.min(), u.max(), total_points)
    new_points_list = interpolate.splev(u_new, tck)
    smooth_path_array = np.vstack(new_points_list).T

    # --- 3. 输出适配：将 NumPy 数组转换回 "列表套元组" ---
    #    这是函数返回前的最后一步，确保输出格式符合要求。
    final_smooth_path_list = [tuple(point) for point in smooth_path_array]

    return final_smooth_path_list
