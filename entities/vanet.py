"""
VANET ground-layer entities for TRUAV (arXiv:2607.23734v1):
- 200 ground vehicles following Car-Following Model (CFM) arterial platoons
- 4 corner-mounted Roadside Units (RSUs) for backhaul connectivity
"""

import numpy as np


AREA_SIZE = 5000.0
NUM_VEHICLES = 200
RSU_POSITIONS = np.array([
    [500.0, 500.0],
    [4500.0, 500.0],
    [500.0, 4500.0],
    [4500.0, 4500.0],
], dtype=np.float64)

MAJOR_HUBS = np.array([
    [1350.0, 1350.0],
    [3650.0, 1350.0],
    [2500.0, 2500.0],
    [1350.0, 3650.0],
    [3650.0, 3650.0],
], dtype=np.float64)


class RSUNode:
    """Static corner-mounted Roadside Unit (RSU) backhaul node."""

    def __init__(self, rsu_id: int, position):
        self.identifier = rsu_id
        self.coords = [float(position[0]), float(position[1]), 10.0]
        self.ground_range = 500.0


class UrbanVehicleSwarm:
    """
    200 ground vehicles on a 5000 m x 5000 m urban road grid with IDM-style
    car-following dynamics around 5 moving arterial platoon centers plus
    sparse residential vehicles, packet generation, and TTL expiration.
    """

    V0 = 12.0
    PKT_GEN_PROB = 0.65
    PKT_TTL = 10.0

    def __init__(self, rng: np.random.Generator, n_vehicles: int = NUM_VEHICLES, area: float = AREA_SIZE):
        self.rng = rng
        self.n = int(n_vehicles)
        self.area = float(area)

        jitter = rng.uniform(-350.0, 350.0, size=(5, 2))
        self.cluster_centers = np.clip(MAJOR_HUBS + jitter, 500.0, self.area - 500.0)
        cluster_angles = rng.uniform(0.0, 2.0 * np.pi, size=5)
        self.cluster_vel = np.column_stack([
            np.cos(cluster_angles), np.sin(cluster_angles)
        ]) * 5.5

        self.n_clustered = int(0.94 * self.n)
        self.cluster_id = np.empty(self.n, dtype=np.int32)
        self.cluster_id[:self.n_clustered] = np.arange(self.n_clustered) % 5
        self.cluster_id[self.n_clustered:] = -1

        self.pos = np.empty((self.n, 2), dtype=np.float64)
        self.axis = rng.integers(0, 2, size=self.n)
        self.direction = rng.choice([-1, 1], size=self.n)

        c_idx = self.cluster_id[:self.n_clustered]
        offsets = np.clip(rng.normal(0.0, 155.0, size=(self.n_clustered, 2)), -360.0, 360.0)
        self.pos[:self.n_clustered] = np.clip(self.cluster_centers[c_idx] + offsets, 150.0, self.area - 150.0)

        n_res = self.n - self.n_clustered
        self.pos[self.n_clustered:] = rng.uniform(300.0, self.area - 300.0, size=(n_res, 2))

        self.speed = rng.uniform(5.0, self.V0, size=self.n)
        self.queue = rng.integers(1, 5, size=self.n).astype(np.float64)
        self.step_count = 0

    def step(self, dt: float = 1.0):
        self.step_count += 1
        self.cluster_centers += self.cluster_vel * dt
        hit_lo = self.cluster_centers < 450.0
        hit_hi = self.cluster_centers > (self.area - 450.0)
        self.cluster_vel = np.where(hit_lo | hit_hi, -self.cluster_vel, self.cluster_vel)
        self.cluster_centers = np.clip(self.cluster_centers, 450.0, self.area - 450.0)

        if self.step_count % 20 == 0:
            turn_ang = self.rng.uniform(-0.6, 0.6, size=5)
            ca, sa = np.cos(turn_ang), np.sin(turn_ang)
            vx, vy = self.cluster_vel[:, 0].copy(), self.cluster_vel[:, 1].copy()
            self.cluster_vel[:, 0] = vx * ca - vy * sa
            self.cluster_vel[:, 1] = vx * sa + vy * ca

        nc = self.n_clustered
        c_idx = self.cluster_id[:nc]
        to_center = self.cluster_centers[c_idx] - self.pos[:nc]
        dist_c = np.hypot(to_center[:, 0], to_center[:, 1])
        des_vel = self.cluster_vel[c_idx] + (to_center / np.maximum(dist_c[:, None], 1.0)) * np.minimum(dist_c[:, None] * 0.04, 6.0)
        speed_noise = self.rng.normal(0.0, 0.8, size=(nc, 2))
        self.pos[:nc] = np.clip(self.pos[:nc] + (des_vel + speed_noise) * dt, 100.0, self.area - 100.0)

        nr = self.n - nc
        if nr > 0:
            r_ax = self.axis[nc:]
            r_dir = self.direction[nc:]
            r_spd = self.speed[nc:]
            m0 = r_ax == 0
            self.pos[nc:][m0, 0] += r_dir[m0] * r_spd[m0] * dt
            self.pos[nc:][~m0, 1] += r_dir[~m0] * r_spd[~m0] * dt
            self.pos[nc:] = np.clip(self.pos[nc:], 150.0, self.area - 150.0)
            if self.step_count % 15 == 0:
                flip = self.rng.random(nr) < 0.4
                self.axis[nc:] = np.where(flip, 1 - r_ax, r_ax)
                self.direction[nc:] = np.where(flip, self.rng.choice([-1, 1], size=nr), r_dir)

        self.queue += (self.rng.random(self.n) < self.PKT_GEN_PROB)
