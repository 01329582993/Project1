"""
VANET ground-layer entities for TRUAV (arXiv:2607.23734v1):
- 200 ground vehicles following Car-Following Model (CFM) dynamics
  (supports both dynamic platoon corridors and 5x5 km arterial road-grid lanes,
   plus clustered vs uniform spatial distributions)
- Timestamped FIFO vehicle packet queues with TTL expiration and real backlog draining
- 4 corner-mounted Roadside Units (RSUs) acting as real packet sinks
"""

from collections import deque
import numpy as np


AREA_SIZE = 5000.0
NUM_VEHICLES = 200
RSU_ID_BASE = 10000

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

ROAD_AVENUES = np.array([500.0, 1500.0, 2500.0, 3500.0, 4500.0], dtype=np.float64)


class RSUNode:
    """Static corner-mounted Roadside Unit (RSU) backhaul sink node."""

    is_rsu = True

    def __init__(self, rsu_id: int, position, identifier: int = None):
        self.rsu_index = int(rsu_id)
        self.identifier = int(identifier if identifier is not None else (RSU_ID_BASE + self.rsu_index))
        self.coords = [float(position[0]), float(position[1]), 10.0]
        self.ground_range = 500.0
        self.inbox = None


class UrbanVehicleSwarm:
    """
    200 ground vehicles on a 5000 m x 5000 m urban road network with CFM dynamics,
    per-vehicle timestamped packet queues, TTL expiration, and real UAV backlog draining.
    """

    V0 = 12.0
    PKT_GEN_PROB = 0.65
    PKT_TTL = 10.0

    def __init__(
        self,
        rng: np.random.Generator,
        n_vehicles: int = NUM_VEHICLES,
        area: float = AREA_SIZE,
        dist_mode: str = "clustered",
        road_grid: bool = False,
    ):
        self.rng = rng
        self.n = int(n_vehicles)
        self.area = float(area)
        self.dist_mode = dist_mode
        self.road_grid = bool(road_grid)

        jitter = rng.uniform(-350.0, 350.0, size=(5, 2))
        self.cluster_centers = np.clip(MAJOR_HUBS + jitter, 500.0, self.area - 500.0)
        cluster_angles = rng.uniform(0.0, 2.0 * np.pi, size=5)
        self.cluster_vel = np.column_stack([
            np.cos(cluster_angles), np.sin(cluster_angles)
        ]) * 5.5

        self.pos = np.empty((self.n, 2), dtype=np.float64)
        self.axis = rng.integers(0, 2, size=self.n)
        self.direction = rng.choice([-1, 1], size=self.n)
        self.speed = rng.uniform(5.0, self.V0, size=self.n)

        if self.dist_mode == "uniform":
            self.n_clustered = 0
            self.cluster_id = np.full(self.n, -1, dtype=np.int32)
            if self.road_grid:
                self._init_on_road_grid(np.arange(self.n))
            else:
                self.pos = rng.uniform(250.0, self.area - 250.0, size=(self.n, 2))
        else:
            self.n_clustered = int(0.94 * self.n)
            self.cluster_id = np.empty(self.n, dtype=np.int32)
            self.cluster_id[:self.n_clustered] = np.arange(self.n_clustered) % 5
            self.cluster_id[self.n_clustered:] = -1

            c_idx = self.cluster_id[:self.n_clustered]
            offsets = np.clip(rng.normal(0.0, 155.0, size=(self.n_clustered, 2)), -360.0, 360.0)
            self.pos[:self.n_clustered] = np.clip(self.cluster_centers[c_idx] + offsets, 150.0, self.area - 150.0)
            if self.road_grid:
                # Snap one coordinate onto nearest arterial lane for grid-constrained platoons
                lanes = ROAD_AVENUES * (self.area / 5000.0)
                for v in range(self.n_clustered):
                    if self.axis[v] == 0:
                        self.pos[v, 1] = lanes[int(np.argmin(np.abs(lanes - self.pos[v, 1])))]
                    else:
                        self.pos[v, 0] = lanes[int(np.argmin(np.abs(lanes - self.pos[v, 0])))]

            n_res = self.n - self.n_clustered
            if n_res > 0:
                if self.road_grid:
                    self._init_on_road_grid(np.arange(self.n_clustered, self.n))
                else:
                    self.pos[self.n_clustered:] = rng.uniform(300.0, self.area - 300.0, size=(n_res, 2))

        # Timestamped FIFO queues (seconds) for true TTL expiration & real service decrement
        self.pkt_queues = [deque() for _ in range(self.n)]
        init_counts = rng.integers(1, 3, size=self.n)
        for v in range(self.n):
            for _ in range(int(init_counts[v])):
                self.pkt_queues[v].append(0.0)
        self.queue = np.array([len(q) for q in self.pkt_queues], dtype=np.float64)

        self.step_count = 0
        self.generated_total = int(init_counts.sum())
        self.expired_total = 0
        self.serviced_total = 0

    def _init_on_road_grid(self, indices):
        lanes = ROAD_AVENUES * (self.area / 5000.0)
        chosen_lanes = self.rng.choice(lanes, size=len(indices))
        along = self.rng.uniform(250.0, self.area - 250.0, size=len(indices))
        for k, v in enumerate(indices):
            if self.axis[v] == 0:
                self.pos[v, 0] = along[k]
                self.pos[v, 1] = chosen_lanes[k]
            else:
                self.pos[v, 0] = chosen_lanes[k]
                self.pos[v, 1] = along[k]

    def step(self, dt: float = 1.0, sim_time_s: float = None):
        self.step_count += 1
        now_s = float(self.step_count * dt if sim_time_s is None else sim_time_s)
        lanes = ROAD_AVENUES * (self.area / 5000.0)

        # 1. Update cluster platoon centers (when clustered mode is active)
        if self.n_clustered > 0:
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
            speed_noise = self.rng.normal(0.0, 0.6, size=(nc, 2))
            self.pos[:nc] = np.clip(self.pos[:nc] + (des_vel + speed_noise) * dt, 100.0, self.area - 100.0)

        # 2. Free-flowing / road-grid CFM vehicles
        nc = self.n_clustered
        nr = self.n - nc
        if nr > 0:
            r_ax = self.axis[nc:]
            r_dir = self.direction[nc:]
            r_spd = self.speed[nc:]
            m0 = r_ax == 0
            self.pos[nc:][m0, 0] += r_dir[m0] * r_spd[m0] * dt
            self.pos[nc:][~m0, 1] += r_dir[~m0] * r_spd[~m0] * dt
            # Rebound at boundary
            for v in range(nc, self.n):
                for ax in (0, 1):
                    if self.pos[v, ax] < 150.0:
                        self.pos[v, ax] = 150.0
                        self.direction[v] = 1
                    elif self.pos[v, ax] > self.area - 150.0:
                        self.pos[v, ax] = self.area - 150.0
                        self.direction[v] = -1
            if self.step_count % 15 == 0:
                if self.road_grid:
                    # Turn at nearest grid intersection
                    for v in range(nc, self.n):
                        ax = int(self.axis[v])
                        nearest_x = lanes[int(np.argmin(np.abs(lanes - self.pos[v, ax])))]
                        if abs(self.pos[v, ax] - nearest_x) < 120.0 and self.rng.random() < 0.5:
                            self.pos[v, ax] = nearest_x
                            self.axis[v] = 1 - ax
                            self.direction[v] = int(self.rng.choice([-1, 1]))
                else:
                    flip = self.rng.random(nr) < 0.4
                    self.axis[nc:] = np.where(flip, 1 - r_ax, r_ax)
                    self.direction[nc:] = np.where(flip, self.rng.choice([-1, 1], size=nr), r_dir)

        # 3. Expire packets exceeding PKT_TTL and generate new packets
        step_expired = 0
        step_generated = 0
        gen_mask = self.rng.random(self.n) < self.PKT_GEN_PROB
        for v in range(self.n):
            q = self.pkt_queues[v]
            while q and (now_s - q[0]) > self.PKT_TTL:
                q.popleft()
                step_expired += 1
            if gen_mask[v]:
                q.append(now_s)
                step_generated += 1
            self.queue[v] = float(len(q))

        self.expired_total += step_expired
        self.generated_total += step_generated
        return step_generated, step_expired

    def pop_packets(self, veh_idx: int, max_count: int):
        """Pop up to max_count oldest packets from vehicle queue (true backlog service)."""
        q = self.pkt_queues[veh_idx]
        popped = []
        take = min(int(max_count), len(q))
        for _ in range(take):
            popped.append(q.popleft())
        self.queue[veh_idx] = float(len(q))
        self.serviced_total += take
        return popped
