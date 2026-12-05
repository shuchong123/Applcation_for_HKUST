# main.py
import time
import numpy as np
import matplotlib
matplotlib.use('TkAgg')
import matplotlib.pyplot as plt
from map import Grid3DSafeZone
from a_star_3d import AStar3D


class PathPlanning3D:
    def __init__(self, sizeE, d_grid, start, end, n_low):
        """
        sizeE: [y_size, x_size, z_size]
        d_grid: 栅格分辨率
        start: [x0, y0, z0]
        end:   [xend, yend, zend]
        n_low: 起终点低高程范围
        """
        self.sizeE = sizeE
        self.d_grid = d_grid
        self.start = start
        self.end = end
        self.n_low = n_low

        self.E = None
        self.E_safe = None
        self.E3d = None
        self.E3d_safe = None
        self.path = None
        self.path_distance = None
        self.n_points = 0
        self.T_path = 0

    def generate_map(self):
        # 平均飞行高度
        h = max(self.start[2], self.end[2])
        P0 = [self.start[1], self.start[0], self.start[2]]  # [y, x, z]
        Pend = [self.end[1], self.end[0], self.end[2]]      # [y, x, z]

        grid_gen = Grid3DSafeZone(self.sizeE, self.d_grid, h, P0, Pend, self.n_low)
        self.E, self.E_safe, self.E3d, self.E3d_safe = grid_gen.generate()

    def plan_path(self):
        x0, y0, z0 = self.start
        xend, yend, zend = self.end

        # 代价权重
        kg = 1
        kh = 1.25
        ke = np.sqrt((xend - x0) ** 2 + (yend - y0) ** 2 + (zend - z0) ** 2)
        K = [kg, kh, ke]

        planner = AStar3D(K, self.E3d_safe, self.sizeE)

        t0 = time.time()
        self.path, self.n_points = planner.plan(x0, y0, z0, xend, yend, zend)
        self.T_path = time.time() - t0

        # 计算路径距离
        self.path_distance = np.zeros(self.n_points)
        for i in range(1, self.n_points):
            dy = self.path[i, 0] - self.path[i - 1, 0]
            dx = self.path[i, 1] - self.path[i - 1, 1]
            dz = self.path[i, 2] - self.path[i - 1, 2]
            self.path_distance[i] = self.path_distance[i - 1] + np.sqrt(dx ** 2 + dy ** 2 + dz ** 2)

    def plot_results(self):
        x0, y0, z0 = self.start
        xend, yend, zend = self.end
        x_grid = np.arange(1, self.sizeE[1] + 1, self.d_grid)
        y_grid = np.arange(1, self.sizeE[0] + 1, self.d_grid)

        X, Y = np.meshgrid(x_grid[1:-1], y_grid[1:-1])

        # Safe map
        fig1 = plt.figure(1)
        ax1 = fig1.add_subplot(111, projection='3d')
        ax1.plot_surface(X, Y, self.E_safe[1:-1, 1:-1], cmap='viridis', alpha=0.6)
        ax1.scatter(x0, y0, z0, c='g', marker='s', s=50, label='Start')
        ax1.scatter(xend, yend, zend, c='r', marker='d', s=50, label='End')
        ax1.plot(self.path[:, 1], self.path[:, 0], self.path[:, 2], 'y-', linewidth=2, label='Path')
        ax1.set_title(f'Path on Safe Map (Time: {self.T_path:.3f} s)')
        ax1.set_xlabel('X')
        ax1.set_ylabel('Y')
        ax1.set_zlabel('Z')
        ax1.legend()

        # Standard map
        fig2 = plt.figure(2)
        ax2 = fig2.add_subplot(111, projection='3d')
        ax2.plot_surface(X, Y, self.E[1:-1, 1:-1], cmap='terrain', alpha=0.7)
        ax2.scatter(x0, y0, z0, c='g', marker='s', s=50, label='Start')
        ax2.scatter(xend, yend, zend, c='r', marker='d', s=50, label='End')
        ax2.plot(self.path[:, 1], self.path[:, 0], self.path[:, 2], 'black', linewidth=2, label='Path')
        ax2.set_title(f'Path on Standard Map (Time: {self.T_path:.3f} s)')
        ax2.set_xlabel('X')
        ax2.set_ylabel('Y')
        ax2.set_zlabel('Z')
        ax2.legend()

        # Height profile
        plt.figure(3)
        plt.plot(self.path_distance, self.path[:, 2], 'b-', linewidth=2)
        plt.grid(True)
        plt.xlabel('Path distance')
        plt.ylabel('Path height')
        plt.title('Path Height Profile')

        plt.show(block=True)


if __name__ == "__main__":
    sizeE = [80, 80, 20]          # 地图尺寸
    d_grid = 1                    # 栅格分辨率
    start = [5, 7, 12]             # [x, y, z]
    end = [68, 66, 6]              # [x, y, z]
    n_low = 3                      # 起终点低高程安全区范围

    sim = PathPlanning3D(sizeE, d_grid, start, end, n_low)
    sim.generate_map()
    sim.plan_path()
    sim.plot_results()

    print("Path points:", sim.n_points)
    print("Computation time:", sim.T_path, "seconds")
