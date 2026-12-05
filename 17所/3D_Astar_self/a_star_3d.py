# a_star_3d.py
import numpy as np
from math import sqrt, floor, ceil

class AStar3D:
    def __init__(self, K, E3d_safe, sizeE):
        """
        K: [kg, kh, ke] 权重
        E3d_safe: 3D安全区矩阵 (y,x,z)
        sizeE: [y_size, x_size, z_size]
        """
        self.kg, self.kh, self.ke = K
        self.E3d_safe = E3d_safe
        self.y_size, self.x_size, self.z_size = sizeE

    def plan(self, x0_old, y0_old, z0_old, xend_old, yend_old, zend_old):
        # 将起点终点取整（floor / ceil）
        x0 = floor(x0_old)
        y0 = floor(y0_old)
        z0 = floor(z0_old)
        xend = ceil(xend_old)
        yend = ceil(yend_old)
        zend = ceil(zend_old)

        # 初始化 came_from 数组
        came_fromx = np.zeros((self.y_size, self.x_size, self.z_size), dtype=int)
        came_fromy = np.zeros_like(came_fromx)
        came_fromz = np.zeros_like(came_fromx)
        came_fromx[y0, x0, z0] = x0
        came_fromy[y0, x0, z0] = y0
        came_fromz[y0, x0, z0] = z0

        closed = []  # 已经评估的节点
        open_list = [[y0, x0, z0]]  # 待评估节点

        # 初始化 G, F
        G = np.full((self.y_size, self.x_size, self.z_size), np.inf)
        G[y0, x0, z0] = 0
        F = np.full_like(G, np.inf)
        F[y0, x0, z0] = sqrt((xend - x0)**2 + (yend - y0)**2 + (zend - z0)**2)

        exit_path = False

        # 主循环
        while open_list and not exit_path:
            # 找到 F 最小的节点
            f_open = [F[p[0], p[1], p[2]] for p in open_list]
            i_min = int(np.argmin(f_open))
            ycurrent, xcurrent, zcurrent = open_list[i_min]

            # 检查是否到达终点
            if (xcurrent == xend) and (ycurrent == yend) and (zcurrent == zend):
                exit_path = True
            else:
                closed.append([ycurrent, xcurrent, zcurrent])
                # 从 open_list 移除当前节点
                open_list.pop(i_min)

                # 遍历邻居节点
                for di in (-1, 0, 1):
                    for dj in (-1, 0, 1):
                        for dk in (-1, 0, 1):
                            ny = ycurrent + dj
                            nx = xcurrent + di
                            nz = zcurrent + dk

                            # 在边界内
                            if 0 <= nx < self.x_size and 0 <= ny < self.y_size and 0 <= nz < self.z_size:
                                # 是否已在 open 或 closed
                                in_open = any((ny == p[0] and nx == p[1] and nz == p[2]) for p in open_list)
                                in_closed = any((ny == p[0] and nx == p[1] and nz == p[2]) for p in closed)

                                if not in_open and not in_closed:
                                    open_list.append([ny, nx, nz])

                                    g_try = G[ycurrent, xcurrent, zcurrent] + sqrt(di**2 + dj**2 + dk**2)

                                    if g_try < G[ny, nx, nz]:
                                        came_fromy[ny, nx, nz] = ycurrent
                                        came_fromx[ny, nx, nz] = xcurrent
                                        came_fromz[ny, nx, nz] = zcurrent

                                        G[ny, nx, nz] = g_try
                                        H = sqrt((xend - nx)**2 + (yend - ny)**2 + (zend - nz)**2)
                                        F[ny, nx, nz] = (
                                            self.kg * G[ny, nx, nz]
                                            + self.kh * H
                                            + self.ke * self.E3d_safe[ny, nx, nz]
                                        )

        # 回溯路径
        path_backwards = [[ycurrent, xcurrent, zcurrent]]
        while (xcurrent != x0) or (ycurrent != y0) or (zcurrent != z0):
            py = came_fromy[ycurrent, xcurrent, zcurrent]
            px = came_fromx[ycurrent, xcurrent, zcurrent]
            pz = came_fromz[ycurrent, xcurrent, zcurrent]
            path_backwards.append([py, px, pz])
            ycurrent, xcurrent, zcurrent = py, px, pz

        path_backwards = np.array(path_backwards)
        n_points = len(path_backwards)

        # 反转路径
        path = path_backwards[::-1]
        # 还原原始输入的起点终点
        path[0] = [y0_old, x0_old, z0_old]
        path[-1] = [yend_old, xend_old, zend_old]

        return path, n_points
