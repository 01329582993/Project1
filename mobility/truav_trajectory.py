"""
TRUAV Distributed Trajectory Planning Mobility Model (arXiv:2607.23734v1)
and Zhou et al. [10] Patrol Baseline for Project1 (UavNetSim).

- 16 discrete actions: 8 directions (45 deg intervals) x 2 speeds (0.5v, 1.0v)
- Fixed flight altitude: 100.0 m (Table I)
- Queries the drone's TRUAV routing/MARL module at each 1.0 s step.
"""

import math
import numpy as np
from utils import config


ANGLES = np.linspace(0.0, 2.0 * np.pi, 8, endpoint=False)
DIR_VECTORS = np.column_stack([np.cos(ANGLES), np.sin(ANGLES)])
SPEED_MULTS = np.array([0.5, 1.0], dtype=np.float64)
ACTION_UNIT_VEL = np.vstack([DIR_VECTORS * m for m in SPEED_MULTS])  # (16, 2)
ACTION_SPEED_MULT = np.repeat(SPEED_MULTS, 8)
N_ACTIONS = 16


class TruavTrajectory:
    """Distributed Q-learning trajectory controller for UAV-aided VANETs."""

    def __init__(self, drone):
        self.my_drone = drone
        self.step_interval_us = 1_000_000  # 1.0 s per RL decision step
        self.altitude = min(100.0, float(config.MAP_HEIGHT))
        self.trajectory = []
        self.last_action = 0
        self.my_drone.simulator.env.process(self.mobility_update(self.my_drone))

    def mobility_update(self, drone):
        while True:
            yield drone.simulator.env.timeout(self.step_interval_us)
            rp = getattr(drone, "routing_protocol", None)
            if rp is not None and hasattr(rp, "step_trajectory_action"):
                action_idx = rp.step_trajectory_action()
            else:
                action_idx = int(drone.rng_drone.randrange(N_ACTIONS))
            self.last_action = action_idx

            unit_v = ACTION_UNIT_VEL[action_idx]
            vx = float(unit_v[0] * drone.speed)
            vy = float(unit_v[1] * drone.speed)
            vz = 0.0

            cur = drone.coords
            dt = self.step_interval_us / 1e6
            nx = max(100.0, min(float(config.MAP_LENGTH) - 100.0, cur[0] + vx * dt))
            ny = max(100.0, min(float(config.MAP_WIDTH) - 100.0, cur[1] + vy * dt))
            nz = self.altitude

            drone.move_to([nx, ny, nz], [vx, vy, vz])
            self.trajectory.append(list(drone.coords))


class ZhouPatrolTrajectory:
    """Fixed intersection patrol loop baseline (Zhou et al. [10])."""

    PATROL_LOOPS = [
        np.array([[1000.0, 1000.0], [2000.0, 1000.0], [2000.0, 2000.0], [1000.0, 2000.0]]),
        np.array([[3000.0, 1000.0], [4000.0, 1000.0], [4000.0, 2000.0], [3000.0, 2000.0]]),
        np.array([[2000.0, 2000.0], [3000.0, 2000.0], [3000.0, 3000.0], [2000.0, 3000.0]]),
        np.array([[1000.0, 3000.0], [2000.0, 3000.0], [2000.0, 4000.0], [1000.0, 4000.0]]),
        np.array([[3000.0, 3000.0], [4000.0, 3000.0], [4000.0, 4000.0], [3000.0, 4000.0]]),
    ]

    def __init__(self, drone):
        self.my_drone = drone
        self.step_interval_us = 1_000_000
        self.altitude = min(100.0, float(config.MAP_HEIGHT))
        self.loop = self.PATROL_LOOPS[drone.identifier % len(self.PATROL_LOOPS)]
        self.wp_idx = 0
        self.trajectory = []
        self.my_drone.simulator.env.process(self.mobility_update(self.my_drone))

    def mobility_update(self, drone):
        while True:
            yield drone.simulator.env.timeout(self.step_interval_us)
            cur = np.array(drone.coords[:2], dtype=np.float64)
            scale_x = float(config.MAP_LENGTH) / 5000.0
            scale_y = float(config.MAP_WIDTH) / 5000.0
            tgt = self.loop[self.wp_idx % len(self.loop)] * np.array([scale_x, scale_y])
            delta = tgt - cur
            dist = float(np.hypot(delta[0], delta[1]))
            step_d = float(drone.speed)
            if dist <= step_d:
                nx, ny = float(tgt[0]), float(tgt[1])
                vx, vy = float(delta[0]), float(delta[1])
                self.wp_idx += 1
            else:
                vx = float((delta[0] / dist) * drone.speed)
                vy = float((delta[1] / dist) * drone.speed)
                nx, ny = float(cur[0] + vx), float(cur[1] + vy)
            drone.move_to([nx, ny, self.altitude], [vx, vy, 0.0])
            self.trajectory.append(list(drone.coords))
