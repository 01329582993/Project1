"""
TRUAV: Distributed Multi-Agent Reinforcement Learning for Trajectory Planning
and Routing Enhancement in UAV-Aided IoT-Enabled VANETs (arXiv:2607.23734v1).

Implemented natively as a Project1 (UavNetSim) routing & trajectory protocol:
- Local WAVE/A2A beacon exchange for neighbor awareness (no central Q-sharing)
- Multi-hop minimum-delay U2U / U2R Bellman-style next-hop selection
- Compact 270-state tabular Q-learning trajectory decision hook for TruavTrajectory
- Eq. (1) multi-objective reward: r = alpha*R_relay + beta*R_cov - gamma*R_eng - delta*R_ov
"""

import copy
import math
import random
import numpy as np

from entities.packet import DataPacket
from entities.vanet import RSU_POSITIONS
from phy.truav_channel import CAP_U2R_LUT, CAP_U2U_LUT
from routing.parameters import routing_interval_us, routing_parameter
from routing.truav.truav_packet import TruavBeaconPacket
from routing.truav.truav_table import N_LOAD_LVL, N_NBR_REL, N_RSU_BIN, TruavQTable
from utils import config


UAV_COMM_RANGE = 500.0
U2U_RANGE = 2400.0
BEACON_SENSE_RANGE = 1600.0
HOVER_POWER = 200.0
MOVE_POWER = 250.0


class TRUAV:
    """Distributed MARL routing & trajectory protocol for UAV-aided VANETs."""

    def __init__(self, simulator, my_drone):
        self.simulator = simulator
        self.my_drone = my_drone
        self.rng_routing = random.Random(self.my_drone.identifier + self.my_drone.simulator.seed + 10)
        self.np_rng = np.random.default_rng(self.my_drone.identifier + self.my_drone.simulator.seed + 101)

        self.hello_interval = routing_interval_us("hello_interval_s", 0.5)
        self.lr = routing_parameter("learning_rate", 0.15)
        self.gamma = routing_parameter("discount_factor", 0.95)
        self.w_alpha = routing_parameter("w_alpha", 1.00)
        self.w_beta = routing_parameter("w_beta", 0.80)
        self.w_gamma = routing_parameter("w_gamma", 0.15)
        self.w_delta = routing_parameter("w_delta", 0.20)

        self.q_table = TruavQTable(self.np_rng, lr=self.lr, gamma=self.gamma)
        self.neighbors = {}  # drone_id -> (coords, velocity, queue_size, timestamp)

        self._prev_state = None
        self._prev_action = None

        self.simulator.env.process(self.broadcast_beacon_periodically())

    def broadcast_beacon_periodically(self):
        while True:
            config.GL_ID_HELLO_PACKET += 1
            channel_id = self.my_drone.channel_assigner.channel_assign()
            pkt = TruavBeaconPacket(
                src_drone=self.my_drone,
                creation_time=self.simulator.env.now,
                id_hello_packet=config.GL_ID_HELLO_PACKET,
                hello_packet_length=config.HELLO_PACKET_LENGTH,
                simulator=self.simulator,
                channel_id=channel_id,
            )
            pkt.transmission_mode = 1
            self.simulator.metrics.control_packet_num += 1
            self.my_drone.transmitting_queue.put(pkt)
            jitter = self.rng_routing.randint(1000, 2000)
            yield self.simulator.env.timeout(self.hello_interval + jitter)

    def _purge_neighbors(self):
        now = self.simulator.env.now
        expired = [nid for nid, (_, _, _, ts) in self.neighbors.items() if now - ts > 2_000_000]
        for nid in expired:
            del self.neighbors[nid]

    @staticmethod
    def _link_delay_ms(p1, p2):
        d = math.hypot(p1[0] - p2[0], p1[1] - p2[1])
        if d > U2U_RANGE:
            return 1e6
        cap = float(CAP_U2U_LUT[min(int(d), 7200)])
        return 8.192 / max(cap, 0.1) + 2.5 + d / 400.0

    def next_hop_selection(self, packet):
        self._purge_neighbors()
        dst_drone = packet.dst_drone
        my_pos = self.my_drone.coords
        dst_pos = dst_drone.coords

        d_self_dst = math.hypot(my_pos[0] - dst_pos[0], my_pos[1] - dst_pos[1])
        if d_self_dst <= U2U_RANGE and self.rng_routing.random() < 0.0:
            pass  # placeholder for readability

        best_id = self.my_drone.identifier
        best_cost = 1e9

        for nid, (ncoords, _, nq, _) in self.neighbors.items():
            if nid == dst_drone.identifier:
                packet.next_hop_id = nid
                return True, packet, False
            d_nbr_dst = math.hypot(ncoords[0] - dst_pos[0], ncoords[1] - dst_pos[1])
            if d_nbr_dst < d_self_dst:
                hop_delay = self._link_delay_ms(my_pos, ncoords)
                rem_est = d_nbr_dst / 400.0 + 0.5 * nq
                cost = hop_delay + rem_est
                if cost < best_cost:
                    best_cost = cost
                    best_id = nid

        if best_id == self.my_drone.identifier:
            return False, packet, False
        packet.next_hop_id = best_id
        return True, packet, False

    def packet_reception(self, packet, src_drone_id):
        now = self.simulator.env.now
        if isinstance(packet, TruavBeaconPacket):
            self.neighbors[packet.src_drone.identifier] = (
                list(packet.cur_position),
                list(packet.cur_velocity),
                packet.queue_size,
                now,
            )
        elif isinstance(packet, DataPacket):
            pkt_copy = copy.copy(packet)
            if pkt_copy.dst_drone.identifier == self.my_drone.identifier:
                if pkt_copy.packet_id not in self.simulator.metrics.datapacket_arrived:
                    self.simulator.metrics.calculate_metrics(pkt_copy)
            else:
                if self.my_drone.transmitting_queue.qsize() < self.my_drone.max_queue_size:
                    self.my_drone.transmitting_queue.put(pkt_copy)
        yield self.simulator.env.timeout(0)

    def penalize(self, packet):
        """Called by MAC layer when an ACK times out; drops stale next-hop entry."""
        nh = getattr(packet, "next_hop_id", None)
        if nh in self.neighbors:
            del self.neighbors[nh]

    def _compute_local_state_and_reward(self):
        my_pos = np.array(self.my_drone.coords[:2], dtype=np.float64)
        all_uavs = np.array([d.coords[:2] for d in self.simulator.drones], dtype=np.float64)
        my_id = self.my_drone.identifier

        # Nearest neighbor UAV
        duu = np.hypot(all_uavs[:, 0] - my_pos[0], all_uavs[:, 1] - my_pos[1])
        duu[my_id] = 1e18
        nn = int(np.argmin(duu))
        min_nbr_d = float(duu[nn])
        if min_nbr_d < 2.0 * UAV_COMM_RANGE:
            rx = all_uavs[nn, 0] - my_pos[0]
            ry = all_uavs[nn, 1] - my_pos[1]
            nbr_bin = (1 if ry >= 0.0 else 4) if rx >= 0.0 else (2 if ry >= 0.0 else 3)
        else:
            nbr_bin = 0

        # Nearest RSU
        rsu_scaled = RSU_POSITIONS * np.array([config.MAP_LENGTH / 5000.0, config.MAP_WIDTH / 5000.0])
        d_rsu = np.hypot(rsu_scaled[:, 0] - my_pos[0], rsu_scaled[:, 1] - my_pos[1])
        min_rsu_d = float(np.min(d_rsu))
        rsu_bin = 0 if min_rsu_d < 1800.0 else 1

        # Ground vehicle demand if VANET swarm is attached; else queue/neighbor proxy
        vanet = getattr(self.simulator, "vanet", None)
        if vanet is not None:
            vpos = vanet.pos
            dx = vpos[:, 0] - my_pos[0]
            dy = vpos[:, 1] - my_pos[1]
            d_uv = np.hypot(dx, dy)
            in_range = d_uv <= UAV_COMM_RANGE
            dens = int(np.sum(in_range))
            q_sum = float(np.sum(vanet.queue[in_range]))

            # Covered by any UAV for spreading incentive
            d_all = np.hypot(vpos[:, 0:1] - all_uavs[:, 0:1].T, vpos[:, 1:2] - all_uavs[:, 1:2].T)
            cov_cnt = (d_all <= UAV_COMM_RANGE).sum(axis=1)
            veh_w = (vanet.queue + 1.0) * np.where(cov_cnt == 0, 1.0, 0.2)
            sense_mask = d_uv <= BEACON_SENSE_RANGE
            w = veh_w * sense_mask
            w_sum = float(np.sum(w))
            if w_sum > 0.0:
                cx = float(np.sum(dx * w) / w_sum)
                cy = float(np.sum(dy * w) / w_sum)
                if math.hypot(cx, cy) > 60.0:
                    ang = (math.atan2(cy, cx) + math.pi / 8.0) % (2.0 * math.pi)
                    dem_dir = min(8, max(1, int(ang / (math.pi / 4.0)) + 1))
                else:
                    dem_dir = 0
            else:
                dem_dir = 0

            cov_contrib = float(np.sum(np.where(in_range & (cov_cnt > 0), 1.0 / np.maximum(cov_cnt, 1), 0.0)))
            r_cov = min(cov_contrib / (vanet.n / max(len(all_uavs), 1)), 1.5)
            rsu_delay = 8.192 / max(float(CAP_U2R_LUT[min(int(min_rsu_d), 7200)]), 0.1) + 3.0 + min_rsu_d / 300.0
            r_relay = min((q_sum / 25.0) * math.exp(-rsu_delay / 180.0), 1.5)
        else:
            q_sz = self.my_drone.transmitting_queue.qsize()
            dens = len(self.neighbors) * 5
            q_sum = float(q_sz * 2)
            dem_dir = 0
            r_cov = min(len(self.neighbors) / max(len(all_uavs) - 1, 1), 1.0)
            r_relay = min(q_sz / 20.0, 1.0)

        load_lvl = 0 if dens < 12 else (1 if (dens < 28 and q_sum < 80.0) else 2)
        state = (((dem_dir * N_LOAD_LVL + load_lvl) * N_NBR_REL + nbr_bin) * N_RSU_BIN + rsu_bin)

        spd = math.hypot(self.my_drone.velocity[0], self.my_drone.velocity[1])
        sr = min(spd / 25.0, 1.0)
        prop_w = HOVER_POWER + MOVE_POWER * (0.04 + 0.96 * (sr ** 1.35))
        r_eng = max(0.0, min(1.0, (prop_w - HOVER_POWER) / MOVE_POWER))

        ov = sum(max(0.0, 1.0 - float(duu[j]) / (2.0 * UAV_COMM_RANGE)) for j in range(len(all_uavs)) if j != my_id)
        r_ov = min(1.0, ov)

        reward = self.w_alpha * r_relay + self.w_beta * r_cov - self.w_gamma * r_eng - self.w_delta * r_ov
        return state, reward

    def step_trajectory_action(self) -> int:
        state, reward = self._compute_local_state_and_reward()
        if self._prev_state is not None and self._prev_action is not None:
            self.q_table.update(self._prev_state, self._prev_action, reward, state)
        action = self.q_table.select_action(state)
        self._prev_state = state
        self._prev_action = action
        return action
