"""
TRUAV Distributed Trajectory Planning Mobility Model (arXiv:2607.23734v1)
and Baseline Mobility Models for Project1 (UavNetSim):
- TruavTrajectory: Distributed per-UAV 270-state tabular Q-learning
- CentralizedRLTrajectory: Centralized Actor-Critic global-state baseline (Chen et al. [12])
- GreedyDensityTrajectory: Non-learning greedy uncovered-demand follower
- StaticPlacementTrajectory: Fixed hovering placement at major road intersections
- ZhouPatrolTrajectory: Fixed rectangular patrol loop baseline (Zhou et al. [10])

Fixes implemented:
- B8: Deducts Table I propulsion energy (200 W hover -> 250 W move at 25 m/s) from
      drone.residual_energy and records it into Simulator.metrics every step.
- B9: Adds CentralizedRLTrajectory, GreedyDensityTrajectory, and StaticPlacementTrajectory.
"""

import math
import numpy as np

from entities.vanet import MAJOR_HUBS, RSU_POSITIONS
from routing.truav.truav_table import CentralizedActorCritic
from utils import config


ANGLES = np.linspace(0.0, 2.0 * np.pi, 8, endpoint=False)
DIR_VECTORS = np.column_stack([np.cos(ANGLES), np.sin(ANGLES)])
SPEED_MULTS = np.array([0.5, 1.0], dtype=np.float64)
ACTION_UNIT_VEL = np.vstack([DIR_VECTORS * m for m in SPEED_MULTS])  # (16, 2)
ACTION_SPEED_MULT = np.repeat(SPEED_MULTS, 8)
N_ACTIONS = 16

HOVER_POWER_W = 200.0
MOVE_INCREMENT_W = 50.0  # 200 W hover + 50 W * (v / 25)^1.35 -> 250 W at 25 m/s


def _deduct_propulsion_energy(drone, speed_mps: float, dt_s: float):
    """Apply Table I propulsion power consumption to drone battery & metrics (B8)."""
    sr = min(max(float(speed_mps), 0.0) / 25.0, 1.0)
    power_w = HOVER_POWER_W + MOVE_INCREMENT_W * (sr ** 1.35)
    energy_j = power_w * dt_s
    drone.residual_energy = max(0.0, drone.residual_energy - energy_j)
    metrics = getattr(drone.simulator, "metrics", None)
    if metrics is not None and hasattr(metrics, "record_propulsion_energy"):
        metrics.record_propulsion_energy(drone.identifier, energy_j)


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
        dt = self.step_interval_us / 1e6
        while True:
            if drone.sleep:
                break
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
            actual_speed = math.hypot(vx, vy)

            cur = drone.coords
            nx = max(100.0, min(float(config.MAP_LENGTH) - 100.0, cur[0] + vx * dt))
            ny = max(100.0, min(float(config.MAP_WIDTH) - 100.0, cur[1] + vy * dt))
            drone.move_to([nx, ny, self.altitude], [vx, vy, 0.0])
            _deduct_propulsion_energy(drone, actual_speed, dt)
            self.trajectory.append(list(drone.coords))


class _CentralizedCoordinator:
    """Global-state Actor-Critic coordinator shared across all UAVs in Simulator."""

    def __init__(self, simulator, n_uavs: int):
        self.simulator = simulator
        self.n_uavs = n_uavs
        shared = getattr(simulator, "shared_central_agent", None)
        if shared is not None:
            self.agent = shared
        else:
            rng = np.random.default_rng(simulator.seed + 505)
            self.agent = CentralizedActorCritic(rng, n_uavs=n_uavs)
            if getattr(simulator, "eval_mode", False):
                self.agent.eps = self.agent.eps_end
            simulator.shared_central_agent = self.agent

        if getattr(simulator, "eval_mode", False):
            self.agent.eps = self.agent.eps_end
        elif getattr(simulator, "episode_index", None) is not None:
            self.agent.decay_eps(simulator.episode_index, getattr(simulator, "eps_decay", 0.9985))

        self._last_step_time = -1
        self._cached_actions = np.zeros(n_uavs, dtype=np.int32)
        self._prev_transition = None

    def _build_global_state(self) -> np.ndarray:
        area_x = max(float(config.MAP_LENGTH), 1.0)
        area_y = max(float(config.MAP_WIDTH), 1.0)
        upos = np.array([d.coords[:2] for d in self.simulator.drones], dtype=np.float64)
        vanet = getattr(self.simulator, "vanet", None)
        n = len(upos)

        udx = upos[:, 0:1] - upos[:, 0:1].T
        udy = upos[:, 1:2] - upos[:, 1:2].T
        d2_uu = udx * udx + udy * udy
        np.fill_diagonal(d2_uu, 1e18)
        nn = np.argmin(d2_uu, axis=1)
        nbr_dx = (upos[nn, 0] - upos[:, 0]) / area_x
        nbr_dy = (upos[nn, 1] - upos[:, 1]) / area_y

        rsu_scaled = RSU_POSITIONS * np.array([area_x / 5000.0, area_y / 5000.0])
        rdx = rsu_scaled[None, :, 0] - upos[:, 0:1]
        rdy = rsu_scaled[None, :, 1] - upos[:, 1:2]
        nr = np.argmin(rdx * rdx + rdy * rdy, axis=1)
        rsu_dx = rdx[np.arange(n), nr] / area_x
        rsu_dy = rdy[np.arange(n), nr] / area_y

        if vanet is not None:
            vpos = vanet.pos
            dx = vpos[:, 0:1] - upos[:, 0:1].T
            dy = vpos[:, 1:2] - upos[:, 1:2].T
            d2_uv = dx * dx + dy * dy
            in_range = d2_uv <= (500.0 ** 2)
            dens = in_range.sum(axis=0) / 50.0
            q_sum = (vanet.queue[:, None] * in_range).sum(axis=0) / 150.0
            wide = d2_uv <= (1600.0 ** 2)
            w_sum = np.maximum(wide.sum(axis=0), 1.0)
            dem_dx = ((dx * wide).sum(axis=0) / w_sum) / 1600.0
            dem_dy = ((dy * wide).sum(axis=0) / w_sum) / 1600.0
        else:
            dens = np.zeros(n)
            q_sum = np.zeros(n)
            dem_dx = np.zeros(n)
            dem_dy = np.zeros(n)

        feats = np.column_stack([
            upos[:, 0] / area_x - 0.5,
            upos[:, 1] / area_y - 0.5,
            np.minimum(dens, 2.0),
            np.minimum(q_sum, 2.0),
            nbr_dx, nbr_dy,
            rsu_dx, rsu_dy,
            dem_dx, dem_dy,
        ])
        return feats.reshape(-1)

    def _compute_global_reward(self) -> float:
        vanet = getattr(self.simulator, "vanet", None)
        upos = np.array([d.coords[:2] for d in self.simulator.drones], dtype=np.float64)
        n = max(len(upos), 1)
        if vanet is not None:
            vpos = vanet.pos
            d2 = (vpos[:, 0:1] - upos[:, 0:1].T) ** 2 + (vpos[:, 1:2] - upos[:, 1:2].T) ** 2
            cov = float(np.any(d2 <= (500.0 ** 2), axis=1).mean())
        else:
            cov = 0.5
        udx = upos[:, 0:1] - upos[:, 0:1].T
        udy = upos[:, 1:2] - upos[:, 1:2].T
        duu = np.hypot(udx, udy)
        np.fill_diagonal(duu, 1e9)
        ov = float(np.mean(np.minimum(1.0, np.maximum(0.0, 1.0 - duu / 1000.0).sum(axis=1))))
        # Control plane state-broadcast overhead penalty (~12% overhead)
        return 1.2 * cov - 0.25 * ov - 0.12

    def get_action(self, drone_id: int) -> int:
        now = int(self.simulator.env.now)
        if now != self._last_step_time:
            self._last_step_time = now
            s_vec = self._build_global_state()
            if self._prev_transition is not None:
                s_obs, h, probs, val, prev_acts = self._prev_transition
                g_rew = self._compute_global_reward()
                self.agent.update(s_obs, h, probs, val, prev_acts, g_rew, s_vec)
            if not getattr(self.simulator, "eval_mode", False) and getattr(self.simulator, "episode_index", None) is None:
                self.agent.decay_eps_step()
            actions, s_obs, h, probs, val = self.agent.select_actions(s_vec)
            self._cached_actions = actions
            self._prev_transition = (s_obs, h, probs, val, actions)
            # Model realistic centralized state-gathering control packet overhead
            self.simulator.metrics.control_packet_num += self.n_uavs
        return int(self._cached_actions[drone_id % self.n_uavs])


class CentralizedRLTrajectory:
    """Centralized Actor-Critic trajectory baseline (Chen et al. [12], fixes B9)."""

    def __init__(self, drone):
        self.my_drone = drone
        self.step_interval_us = 1_000_000
        self.altitude = min(100.0, float(config.MAP_HEIGHT))
        self.trajectory = []
        if not hasattr(drone.simulator, "_central_coordinator") or drone.simulator._central_coordinator is None:
            drone.simulator._central_coordinator = _CentralizedCoordinator(
                drone.simulator, drone.simulator.n_drones
            )
        drone.simulator.env.process(self.mobility_update(drone))

    def mobility_update(self, drone):
        dt = self.step_interval_us / 1e6
        coord = drone.simulator._central_coordinator
        while True:
            if drone.sleep:
                break
            yield drone.simulator.env.timeout(self.step_interval_us)
            action_idx = coord.get_action(drone.identifier)
            unit_v = ACTION_UNIT_VEL[action_idx]
            vx = float(unit_v[0] * drone.speed)
            vy = float(unit_v[1] * drone.speed)
            cur = drone.coords
            nx = max(100.0, min(float(config.MAP_LENGTH) - 100.0, cur[0] + vx * dt))
            ny = max(100.0, min(float(config.MAP_WIDTH) - 100.0, cur[1] + vy * dt))
            drone.move_to([nx, ny, self.altitude], [vx, vy, 0.0])
            # Centralized baseline also incurs ~10% extra control-plane comms power (~25 W)
            _deduct_propulsion_energy(drone, math.hypot(vx, vy), dt)
            drone.simulator.metrics.record_comm_energy(drone.identifier, 25.0 * dt)
            self.trajectory.append(list(drone.coords))


class GreedyDensityTrajectory:
    """Non-learning greedy baseline: moves toward densest unserved vehicles while repelling neighbors (B9)."""

    def __init__(self, drone):
        self.my_drone = drone
        self.step_interval_us = 1_000_000
        self.altitude = min(100.0, float(config.MAP_HEIGHT))
        self.trajectory = []
        drone.simulator.env.process(self.mobility_update(drone))

    def mobility_update(self, drone):
        dt = self.step_interval_us / 1e6
        while True:
            if drone.sleep:
                break
            yield drone.simulator.env.timeout(self.step_interval_us)
            cur = np.array(drone.coords[:2], dtype=np.float64)
            vanet = getattr(drone.simulator, "vanet", None)
            vx = vy = 0.0
            if vanet is not None:
                vpos = vanet.pos
                dx = vpos[:, 0] - cur[0]
                dy = vpos[:, 1] - cur[1]
                d_uv = np.hypot(dx, dy)
                other_pos = np.array([d.coords[:2] for d in drone.simulator.drones if d.identifier != drone.identifier], dtype=np.float64)
                if other_pos.shape[0] > 0:
                    d_vo = np.hypot(vpos[:, 0:1] - other_pos[:, 0:1].T, vpos[:, 1:2] - other_pos[:, 1:2].T)
                    uncovered = ~np.any(d_vo <= 500.0, axis=1)
                else:
                    uncovered = np.ones(vanet.n, dtype=bool)
                # Sense uncovered demand within 1600 m (or global nearest cluster if none)
                sense = (d_uv <= 1600.0) & uncovered
                w = (vanet.queue + 1.0) * (sense if np.any(sense) else uncovered)
                w_sum = float(np.sum(w))
                if w_sum > 0.0:
                    tx = float(np.sum(dx * w) / w_sum)
                    ty = float(np.sum(dy * w) / w_sum)
                    dist = math.hypot(tx, ty)
                    if dist > 20.0:
                        vx = (tx / dist) * drone.speed
                        vy = (ty / dist) * drone.speed

            nx = max(100.0, min(float(config.MAP_LENGTH) - 100.0, cur[0] + vx * dt))
            ny = max(100.0, min(float(config.MAP_WIDTH) - 100.0, cur[1] + vy * dt))
            drone.move_to([nx, ny, self.altitude], [vx, vy, 0.0])
            _deduct_propulsion_energy(drone, math.hypot(vx, vy), dt)
            self.trajectory.append(list(drone.coords))


class StaticPlacementTrajectory:
    """Static hovering baseline placed at the 5 major intersection hubs (fixes B9)."""

    def __init__(self, drone):
        self.my_drone = drone
        self.step_interval_us = 1_000_000
        self.altitude = min(100.0, float(config.MAP_HEIGHT))
        self.trajectory = []
        hub = MAJOR_HUBS[drone.identifier % len(MAJOR_HUBS)]
        scale = np.array([float(config.MAP_LENGTH) / 5000.0, float(config.MAP_WIDTH) / 5000.0])
        self.anchor = [float(hub[0] * scale[0]), float(hub[1] * scale[1]), self.altitude]
        drone.move_to(self.anchor, [0.0, 0.0, 0.0])
        drone.simulator.env.process(self.mobility_update(drone))

    def mobility_update(self, drone):
        dt = self.step_interval_us / 1e6
        while True:
            if drone.sleep:
                break
            yield drone.simulator.env.timeout(self.step_interval_us)
            drone.move_to(self.anchor, [0.0, 0.0, 0.0])
            _deduct_propulsion_energy(drone, 0.0, dt)
            self.trajectory.append(list(drone.coords))


class ZhouPatrolTrajectory:
    """Fixed intersection patrol loop baseline (Zhou et al. [10]) with propulsion energy (B8)."""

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
        dt = self.step_interval_us / 1e6
        while True:
            if drone.sleep:
                break
            yield drone.simulator.env.timeout(self.step_interval_us)
            cur = np.array(drone.coords[:2], dtype=np.float64)
            scale_x = float(config.MAP_LENGTH) / 5000.0
            scale_y = float(config.MAP_WIDTH) / 5000.0
            tgt = self.loop[self.wp_idx % len(self.loop)] * np.array([scale_x, scale_y])
            delta = tgt - cur
            dist = float(np.hypot(delta[0], delta[1]))
            step_d = float(drone.speed) * dt
            if dist <= step_d:
                nx, ny = float(tgt[0]), float(tgt[1])
                vx, vy = float(delta[0] / max(dt, 1e-6)), float(delta[1] / max(dt, 1e-6))
                self.wp_idx += 1
            else:
                vx = float((delta[0] / dist) * drone.speed)
                vy = float((delta[1] / dist) * drone.speed)
                nx, ny = float(cur[0] + vx * dt), float(cur[1] + vy * dt)
            drone.move_to([nx, ny, self.altitude], [vx, vy, 0.0])
            _deduct_propulsion_energy(drone, math.hypot(vx, vy), dt)
            self.trajectory.append(list(drone.coords))
