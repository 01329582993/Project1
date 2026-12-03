"""
TRUAV: Distributed Multi-Agent Reinforcement Learning for Trajectory Planning
and Routing Enhancement in UAV-Aided IoT-Enabled VANETs (arXiv:2607.23734v1).

Fixes implemented over initial draft:
- B1: Calls q_table.decay_eps(ep) across episodes AND q_table.decay_eps_step() online
      (and locks eps=eps_end during evaluation mode).
- B3/B7: Multi-hop Vehicle -> UAV -> UAV -> RSU delivery with real AckPacket replies,
         hard U2U (2400 m) / U2R (2400 m + SNR) range checks, RSU anycast shortcut,
         loop-free visited tracking, and active check_waiting_list() recovery every 0.2 s.
- B5: Real relay reward from ACKed forwards + RSU deliveries + V2U serviced packets,
      with full step-by-step reward logging into Metrics.
- B6: Strict local observations by default (500 m V2U sensing + A2A beacon neighbors only).
- B10: Supports --paper-params (lr=0.1, w_beta=0.25) vs tuned defaults (lr=0.15, w_beta=0.80).
"""

import copy
import math
import random
import numpy as np

from entities.packet import AckPacket, DataPacket
from entities.vanet import RSU_POSITIONS
from phy.truav_channel import CAP_U2R_LUT, CAP_U2U_LUT, UAV_TX_W
from routing.parameters import routing_interval_us, routing_parameter
from routing.truav.truav_packet import TruavBeaconPacket
from routing.truav.truav_table import N_LOAD_LVL, N_NBR_REL, N_RSU_BIN, TruavQTable
from utils import config


HOVER_POWER = 200.0
MOVE_INCREMENT_W = 50.0  # Table I: 200 W hover -> 250 W full move


class TRUAV:
    """Distributed MARL trajectory & multi-hop U2U/U2R routing protocol."""

    def __init__(self, simulator, my_drone):
        self.simulator = simulator
        self.my_drone = my_drone
        self.rng_routing = random.Random(self.my_drone.identifier + self.my_drone.simulator.seed + 10)
        self.np_rng = np.random.default_rng(self.my_drone.identifier + self.my_drone.simulator.seed + 101)

        self.uav_comm_range = float(getattr(config, "VANET_V2U_RANGE_M", 500.0))
        self.u2u_range = float(getattr(config, "VANET_U2U_RANGE_M", 2400.0))
        self.u2r_range = float(getattr(config, "VANET_U2R_RANGE_M", 2400.0))
        self.strict_local = bool(getattr(config, "TRUAV_STRICT_LOCAL", True))
        self.sense_range = self.uav_comm_range if self.strict_local else 1600.0

        self.paper_params = bool(getattr(config, "TRUAV_PAPER_PARAMS", False))
        default_lr = 0.10 if self.paper_params else 0.15
        default_beta = 0.25 if self.paper_params else 0.80

        self.hello_interval = routing_interval_us("hello_interval_s", 0.5)
        self.check_interval = 200_000  # 0.2 s waiting_list retry
        self.lr = routing_parameter("learning_rate", default_lr)
        self.gamma = routing_parameter("discount_factor", 0.95)
        self.w_alpha = routing_parameter("w_alpha", 1.00)
        self.w_beta = routing_parameter("w_beta", default_beta)
        self.w_gamma = routing_parameter("w_gamma", 0.15)
        self.w_delta = routing_parameter("w_delta", 0.20)

        # Reuse persistent Q-table across multi-episode training if provided by Simulator
        shared_qtables = getattr(simulator, "shared_qtables", None)
        if shared_qtables is not None and my_drone.identifier in shared_qtables:
            self.q_table = shared_qtables[my_drone.identifier]
        else:
            eps_decay = float(getattr(simulator, "eps_decay", 0.9985))
            step_decay = float(getattr(simulator, "step_eps_decay", 0.96))
            self.q_table = TruavQTable(
                self.np_rng,
                lr=self.lr,
                gamma=self.gamma,
                eps_decay=eps_decay,
                step_eps_decay=step_decay,
            )
            if shared_qtables is not None:
                shared_qtables[my_drone.identifier] = self.q_table

        self.eval_mode = bool(getattr(simulator, "eval_mode", False))
        episode_idx = getattr(simulator, "episode_index", None)
        if self.eval_mode:
            self.q_table.eps = self.q_table.eps_end
        elif episode_idx is not None:
            self.q_table.decay_eps(episode_idx)

        self.neighbors = {}  # drone_id -> (coords, velocity, queue_size, timestamp)
        self._prev_state = None
        self._prev_action = None

        # Real per-step relay counters (reset each RL step, fixes B5)
        self._step_v2u_ingested = 0
        self._step_acked_forwards = 0
        self._step_rsu_deliveries = 0

        self.simulator.env.process(self.broadcast_beacon_periodically())
        self.simulator.env.process(self.check_waiting_list())

    def record_v2u_ingested(self, count: int = 1):
        self._step_v2u_ingested += int(count)

    def broadcast_beacon_periodically(self):
        while True:
            if self.my_drone.sleep:
                break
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

    def _link_snr_ok(self, p1, p2, max_range_m: float) -> bool:
        d2d = math.hypot(float(p1[0]) - float(p2[0]), float(p1[1]) - float(p2[1]))
        if d2d > max_range_m:
            return False
        cm = getattr(self.simulator.channel, "channel_model", None)
        if cm is not None and hasattr(cm, "get_path_gain_db"):
            gain_db = cm.get_path_gain_db(p1, p2)
            rx_w = UAV_TX_W * (10.0 ** (gain_db / 10.0))
            snr_db = 10.0 * math.log10(max(rx_w, 1e-30) / config.noise_power_watt())
            return snr_db >= config.SINR_THRESHOLD_DB
        return True

    def _link_delay_ms(self, p1, p2, is_rsu: bool = False):
        d = math.hypot(float(p1[0]) - float(p2[0]), float(p1[1]) - float(p2[1]))
        limit = self.u2r_range if is_rsu else self.u2u_range
        if d > limit:
            return 1e6
        lut = CAP_U2R_LUT if is_rsu else CAP_U2U_LUT
        cap = float(lut[min(int(d), 7200)])
        if cap <= 0.0:
            return 1e6
        return 8.192 / max(cap, 0.1) + (3.0 if is_rsu else 2.5) + d / (300.0 if is_rsu else 400.0)

    def _nearest_rsu_dist(self, pos_xy) -> float:
        rsu_scaled = RSU_POSITIONS * np.array([config.MAP_LENGTH / 5000.0, config.MAP_WIDTH / 5000.0])
        dists = np.hypot(rsu_scaled[:, 0] - pos_xy[0], rsu_scaled[:, 1] - pos_xy[1])
        return float(np.min(dists))

    def next_hop_selection(self, packet):
        self._purge_neighbors()
        dst_drone = packet.dst_drone
        my_pos = self.my_drone.coords
        visited = set(getattr(packet, "visited_uavs", ()))
        visited.add(self.my_drone.identifier)
        packet.visited_uavs = visited

        # 1. Direct U2R delivery if target RSU (or any RSU in VANET anycast) passes hard range & SNR (B4/B7)
        if getattr(dst_drone, "is_rsu", False):
            rsus = [dst_drone] + [r for r in getattr(self.simulator, "rsus", []) if r.identifier != dst_drone.identifier]
            best_rsu = None
            best_rsu_delay = 1e9
            for rsu in rsus:
                if self._link_snr_ok(my_pos, rsu.coords, self.u2r_range):
                    d_ms = self._link_delay_ms(my_pos, rsu.coords, is_rsu=True)
                    if d_ms < best_rsu_delay:
                        best_rsu_delay = d_ms
                        best_rsu = rsu
            if best_rsu is not None:
                packet.dst_drone = best_rsu
                packet.next_hop_id = best_rsu.identifier
                return True, packet, False
        else:
            if self._link_snr_ok(my_pos, dst_drone.coords, self.u2u_range):
                packet.next_hop_id = dst_drone.identifier
                return True, packet, False

        # 2. Multi-hop U2U relay selection among beacon neighbors within hard U2U_RANGE (B7)
        dst_pos = dst_drone.coords
        d_self_dst = self._nearest_rsu_dist(my_pos[:2]) if getattr(dst_drone, "is_rsu", False) else math.hypot(
            my_pos[0] - dst_pos[0], my_pos[1] - dst_pos[1]
        )

        best_id = None
        best_cost = 1e9
        fallback_id = None
        fallback_cost = 1e9

        for nid, (ncoords, _, nq, _) in self.neighbors.items():
            if nid in visited:
                continue
            d_hop = math.hypot(my_pos[0] - ncoords[0], my_pos[1] - ncoords[1])
            if d_hop > self.u2u_range or not self._link_snr_ok(my_pos, ncoords, self.u2u_range):
                continue

            if nid == dst_drone.identifier:
                packet.next_hop_id = nid
                return True, packet, False

            d_nbr_dst = (
                self._nearest_rsu_dist(ncoords[:2])
                if getattr(dst_drone, "is_rsu", False)
                else math.hypot(ncoords[0] - dst_pos[0], ncoords[1] - dst_pos[1])
            )
            hop_delay = self._link_delay_ms(my_pos, ncoords, is_rsu=False)
            cost = hop_delay + (d_nbr_dst / 400.0) + 0.5 * nq

            if d_nbr_dst < d_self_dst:
                if cost < best_cost:
                    best_cost = cost
                    best_id = nid
            elif cost < fallback_cost:
                # Track best unvisited neighbor within range for void recovery
                fallback_cost = cost
                fallback_id = nid

        chosen = best_id if best_id is not None else fallback_id
        if chosen is None:
            return False, packet, False
        packet.next_hop_id = chosen
        return True, packet, False

    def _send_ack(self, packet_copy, src_drone_id: int):
        nodes = {d.identifier: d for d in self.simulator.drones}
        for rsu in getattr(self.simulator, "rsus", []):
            nodes[rsu.identifier] = rsu
        prev_node = nodes.get(src_drone_id)
        if prev_node is None or self.my_drone.sleep:
            return
        config.GL_ID_ACK_PACKET += 1
        ack_pkt = AckPacket(
            src_drone=self.my_drone,
            dst_drone=prev_node,
            ack_packet_id=config.GL_ID_ACK_PACKET,
            ack_packet_length=config.ACK_PACKET_LENGTH,
            ack_packet=packet_copy,
            simulator=self.simulator,
            channel_id=packet_copy.channel_id,
            creation_time=self.simulator.env.now,
        )
        ack_pkt.increase_ttl()
        self.my_drone.mac_protocol.phy.unicast(ack_pkt, src_drone_id)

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
                yield self.simulator.env.timeout(config.SIFS_DURATION)
                if not self.my_drone.sleep:
                    self._send_ack(pkt_copy, src_drone_id)
                    yield self.simulator.env.timeout(config.ACK_PACKET_LENGTH / config.BIT_RATE * 1e6)
            else:
                if self.my_drone.transmitting_queue.qsize() < self.my_drone.max_queue_size:
                    self.my_drone.transmitting_queue.put(pkt_copy)
                    yield self.simulator.env.timeout(config.SIFS_DURATION)
                    if not self.my_drone.sleep:
                        self._send_ack(pkt_copy, src_drone_id)
                        yield self.simulator.env.timeout(config.ACK_PACKET_LENGTH / config.BIT_RATE * 1e6)
        elif isinstance(packet, AckPacket):
            acked = packet.ack_packet
            self.simulator.metrics.mac_delay.append((now - acked.first_attempt_time) / 1e3)
            self.my_drone.remove_from_queue(acked)

            # Credit real MAC-confirmed forward / RSU delivery (fixes B5)
            src_obj = getattr(packet, "src_drone", None)
            if getattr(src_obj, "is_rsu", False):
                self._step_rsu_deliveries += 1
            else:
                self._step_acked_forwards += 1

            key2 = "".join(["wait_ack", str(self.my_drone.identifier), "_", str(acked.packet_id)])
            if key2 in self.my_drone.mac_protocol.wait_ack_process_finish:
                if self.my_drone.mac_protocol.wait_ack_process_finish[key2] == 0:
                    proc = self.my_drone.mac_protocol.wait_ack_process_dict.get(key2)
                    if proc is not None and not proc.triggered:
                        self.my_drone.mac_protocol.wait_ack_process_finish[key2] = 1
                        proc.interrupt()
        yield self.simulator.env.timeout(0)

    def check_waiting_list(self):
        """Periodically retry packets parked in waiting_list once neighbors move into range (B7)."""
        while True:
            if self.my_drone.sleep:
                break
            yield self.simulator.env.timeout(self.check_interval)
            now = self.simulator.env.now
            for waiting_pkd in list(self.my_drone.waiting_list):
                if now > waiting_pkd.creation_time + waiting_pkd.deadline:
                    self.my_drone.waiting_list.remove(waiting_pkd)
                    self.simulator.metrics.waiting_list_dropped += 1
                else:
                    has_route, _, _ = self.next_hop_selection(waiting_pkd)
                    if has_route:
                        if self.my_drone.transmitting_queue.qsize() < self.my_drone.max_queue_size:
                            self.my_drone.transmitting_queue.put(waiting_pkd)
                            self.my_drone.waiting_list.remove(waiting_pkd)

    def penalize(self, packet):
        """Called by MAC layer when an ACK times out; drops stale next-hop entry."""
        nh = getattr(packet, "next_hop_id", None)
        if nh in self.neighbors:
            del self.neighbors[nh]

    def _compute_local_state_and_reward(self):
        self._purge_neighbors()
        my_pos = np.array(self.my_drone.coords[:2], dtype=np.float64)
        my_id = self.my_drone.identifier

        # Neighbor info: strictly from A2A beacons when strict_local=True (fixes B6)
        if self.strict_local:
            nbr_positions = [np.array(ncoords[:2], dtype=np.float64) for (ncoords, _, _, _) in self.neighbors.values()]
        else:
            nbr_positions = [
                np.array(d.coords[:2], dtype=np.float64)
                for d in self.simulator.drones if d.identifier != my_id
            ]

        if nbr_positions:
            nbr_arr = np.vstack(nbr_positions)
            duu = np.hypot(nbr_arr[:, 0] - my_pos[0], nbr_arr[:, 1] - my_pos[1])
            nn = int(np.argmin(duu))
            min_nbr_d = float(duu[nn])
            if min_nbr_d < 2.0 * self.uav_comm_range:
                rx = nbr_arr[nn, 0] - my_pos[0]
                ry = nbr_arr[nn, 1] - my_pos[1]
                nbr_bin = (1 if ry >= 0.0 else 4) if rx >= 0.0 else (2 if ry >= 0.0 else 3)
            else:
                nbr_bin = 0
        else:
            nbr_arr = np.empty((0, 2), dtype=np.float64)
            duu = np.empty(0, dtype=np.float64)
            nbr_bin = 0

        # Static corner RSU coordinates (known infrastructure)
        rsu_scaled = RSU_POSITIONS * np.array([config.MAP_LENGTH / 5000.0, config.MAP_WIDTH / 5000.0])
        d_rsu = np.hypot(rsu_scaled[:, 0] - my_pos[0], rsu_scaled[:, 1] - my_pos[1])
        min_rsu_d = float(np.min(d_rsu))
        rsu_bin = 0 if min_rsu_d < 1800.0 else 1

        # Ground vehicle sensing strictly within V2U range (500 m) when strict_local=True (B6)
        vanet = getattr(self.simulator, "vanet", None)
        if vanet is not None:
            vpos = vanet.pos
            dx = vpos[:, 0] - my_pos[0]
            dy = vpos[:, 1] - my_pos[1]
            d_uv = np.hypot(dx, dy)
            in_range = d_uv <= self.uav_comm_range
            dens = int(np.sum(in_range))
            q_sum = float(np.sum(vanet.queue[in_range]))

            # Local coverage credit: divide by (1 + beacon-known covering neighbor UAVs) (fixes B6)
            if nbr_arr.shape[0] > 0:
                d_vn = np.hypot(vpos[:, 0:1] - nbr_arr[:, 0:1].T, vpos[:, 1:2] - nbr_arr[:, 1:2].T)
                nbr_cov = (d_vn <= self.uav_comm_range).sum(axis=1)
            else:
                nbr_cov = np.zeros(vanet.n, dtype=np.int32)
            tot_cov = nbr_cov + in_range.astype(np.int32)

            # Weight vehicles inside sensing range that are NOT yet covered by neighbor beacons
            veh_w = (vanet.queue + 1.0) * np.where(nbr_cov == 0, 1.0, 0.25)
            sense_mask = d_uv <= self.sense_range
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

            n_uavs_est = max(len(self.simulator.drones), 1)
            cov_contrib = float(np.sum(np.where(in_range, 1.0 / np.maximum(tot_cov, 1), 0.0)))
            r_cov = min(cov_contrib / (vanet.n / n_uavs_est), 1.5)

            # Real relay reward based on MAC-ACKed forwards, RSU deliveries & V2U pickups (fixes B5)
            relay_score = (
                1.0 * self._step_rsu_deliveries
                + 0.6 * self._step_acked_forwards
                + 0.3 * self._step_v2u_ingested
            )
            r_relay = min(relay_score / 35.0, 1.5)
        else:
            q_sz = self.my_drone.transmitting_queue.qsize()
            dens = len(self.neighbors) * 5
            q_sum = float(q_sz * 2)
            dem_dir = 0
            r_cov = min(len(self.neighbors) / max(len(self.simulator.drones) - 1, 1), 1.0)
            r_relay = min((self._step_acked_forwards + 0.1 * q_sz) / 10.0, 1.5)

        self._step_v2u_ingested = 0
        self._step_acked_forwards = 0
        self._step_rsu_deliveries = 0

        load_lvl = 0 if dens < 12 else (1 if (dens < 28 and q_sum < 80.0) else 2)
        state = (((dem_dir * N_LOAD_LVL + load_lvl) * N_NBR_REL + nbr_bin) * N_RSU_BIN + rsu_bin)

        # Table I propulsion energy penalty in [0, 1] (200 W hover -> 250 W move)
        spd = math.hypot(self.my_drone.velocity[0], self.my_drone.velocity[1])
        sr = min(spd / 25.0, 1.0)
        prop_w = HOVER_POWER + MOVE_INCREMENT_W * (sr ** 1.35)
        r_eng = max(0.0, min(1.0, (prop_w - HOVER_POWER) / MOVE_INCREMENT_W))

        ov = float(np.sum(np.maximum(0.0, 1.0 - duu / (2.0 * self.uav_comm_range)))) if duu.size > 0 else 0.0
        r_ov = min(1.0, ov)

        reward = self.w_alpha * r_relay + self.w_beta * r_cov - self.w_gamma * r_eng - self.w_delta * r_ov
        return state, reward, (r_relay, r_cov, r_eng, r_ov)

    def step_trajectory_action(self) -> int:
        state, reward, (r_relay, r_cov, r_eng, r_ov) = self._compute_local_state_and_reward()
        if self._prev_state is not None and self._prev_action is not None:
            self.q_table.update(self._prev_state, self._prev_action, reward, state)

        # Online per-step epsilon decay if running single-episode without pre-trained Q-table (fixes B1)
        if not self.eval_mode and getattr(self.simulator, "episode_index", None) is None:
            self.q_table.decay_eps_step()

        action = self.q_table.select_action(state)
        self.simulator.metrics.record_truav_step(
            time_s=self.simulator.env.now / 1e6,
            drone_id=self.my_drone.identifier,
            state=state,
            action=action,
            eps=self.q_table.eps,
            reward=reward,
            r_relay=r_relay,
            r_cov=r_cov,
            r_eng=r_eng,
            r_ov=r_ov,
        )
        self._prev_state = state
        self._prev_action = action
        return action
