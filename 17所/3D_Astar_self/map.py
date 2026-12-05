# map.py
import numpy as np

class Grid3DSafeZone:
    def __init__(self, sizeE, d_grid, h, P0, Pend, n_low):
        """
        sizeE: [y_size, x_size, z_size]
        d_grid: vertical grid resolution
        h: average obstacle height
        P0: start point [y, x]
        Pend: end point [y, x]
        n_low: radius of low-elevation zone around start and end
        """
        self.y_size, self.x_size, self.z_size = sizeE
        self.d_grid = d_grid
        self.h = h
        self.P0 = P0
        self.Pend = Pend
        self.n_low = n_low
        self.z_grid = np.arange(1, self.z_size + 1, self.d_grid)

        # Outputs
        self.E = None
        self.E_safe = None
        self.E3d = None
        self.E3d_safe = None

    def generate(self):
        """Generate E, E_safe, E3d, E3d_safe."""
        # -------------------------
        # Random grid generation
        mean_E = 0
        sigma = 1
        k_sigma = 2.2
        E = np.random.normal(mean_E, sigma, (self.y_size, self.x_size))
        sigma_obstacle = k_sigma * sigma
        E = (E > sigma_obstacle).astype(float)

        # Assign random altitude to blocks
        hh_min = 3
        EE = E.copy()
        for i in range(self.x_size):
            for j in range(self.y_size):
                k = np.arange(i - 1 - round(np.random.beta(0.5, 0.5)),
                              i + 2 + round(np.random.beta(0.5, 0.5)) + 1)
                l = np.arange(j - 1 - round(np.random.beta(0.5, 0.5)),
                              j + 2 + round(np.random.beta(0.5, 0.5)) + 1)

                if (k.min() >= 0 and l.min() >= 0 and
                    k.max() < self.x_size and l.max() < self.y_size and
                    EE[j, i] == 1):
                    hh = round(np.random.normal(0.75 * self.h, 0.5 * self.h))
                    if hh < hh_min:
                        hh = hh_min
                    elif hh > self.z_size:
                        hh = self.z_size
                    E[np.ix_(l, k)] = hh

        # Low elevation around start and end
        E[self.P0[0] - self.n_low:self.P0[0] + self.n_low + 1,
          self.P0[1] - self.n_low:self.P0[1] + self.n_low + 1] = 0
        E[self.Pend[0] - self.n_low:self.Pend[0] + self.n_low + 1,
          self.Pend[1] - self.n_low:self.Pend[1] + self.n_low + 1] = 0

        # -------------------------
        # Create 3D grid
        E3d = np.zeros((self.y_size, self.x_size, self.z_size))
        for i in range(self.z_size):
            E3d[:, :, i] = E >= self.z_grid[i]

        # -------------------------
        # Create safe zone near high elevation
        E_safe = E.copy()
        for i in range(self.x_size):
            for j in range(self.y_size):
                k = np.arange(i - 1, i + 2)
                l = np.arange(j - 1, j + 2)
                k = k[(k >= 0) & (k < self.x_size)]
                l = l[(l >= 0) & (l < self.y_size)]

                E_eval = E[np.ix_(l, k)]
                if E[j, i] == 0 and E_eval.max() > 0:
                    E_safe[j, i] = E_eval.max()
                if E_safe[j, i] > 0 and E_safe[j, i] < self.z_size - 1:
                    E_safe[j, i] += 1

        # -------------------------
        # Create 3D safe grid
        E3d_safe = E3d.copy()
        for i in range(self.x_size):
            for j in range(self.y_size):
                for k in range(self.z_size):
                    l = np.arange(i - 1, i + 2)
                    m = np.arange(j - 1, j + 2)
                    n = np.arange(k - 1, k + 2)
                    l = l[(l >= 0) & (l < self.x_size)]
                    m = m[(m >= 0) & (m < self.y_size)]
                    n = n[(n >= 0) & (n < self.z_size)]

                    E_eval = E3d[np.ix_(m, l, n)]
                    if E3d[j, i, k] == 0 and E_eval.max() == 1:
                        E3d_safe[j, i, k] = 0.5

        # -------------------------
        # Safe zone near borders
        E[0, :] = self.z_size
        E[-1, :] = self.z_size
        E[:, 0] = self.z_size
        E[:, -1] = self.z_size

        E_safe[0, :] = self.z_size
        E_safe[-1, :] = self.z_size
        E_safe[:, 0] = self.z_size
        E_safe[:, -1] = self.z_size

        E3d[0, :, :] = 1
        E3d[-1, :, :] = 1
        E3d[:, 0, :] = 1
        E3d[:, -1, :] = 1
        E3d[:, :, 0] = 1
        E3d[:, :, -1] = 1

        E3d_safe[0, :, :] = 1
        E3d_safe[-1, :, :] = 1
        E3d_safe[:, 0, :] = 1
        E3d_safe[:, -1, :] = 1
        E3d_safe[:, :, 0] = 1
        E3d_safe[:, :, -1] = 1

        # Save results
        self.E = E
        self.E_safe = E_safe
        self.E3d = E3d
        self.E3d_safe = E3d_safe

        return E, E_safe, E3d, E3d_safe


if __name__ == "__main__":
    # Example usage
    sizeE = [80, 80, 20]
    d_grid = 1
    h = 10
    P0 = [5, 7]
    Pend = [68, 66]
    n_low = 2

    grid = Grid3DSafeZone(sizeE, d_grid, h, P0, Pend, n_low)
    E, E_safe, E3d, E3d_safe = grid.generate()
    print("E shape:", E.shape)
    print("E3d shape:", E3d.shape)
