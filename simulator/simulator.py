import copy
import math
import random
from pathlib import Path

import numpy as np
import simpy

from entities.drone import Drone
from entities.packet import AckPacket, DataPacket
from entities.vanet import MAJOR_HUBS, RSU_POSITIONS, RSUNode, UrbanVehicleSwarm
from mobility import start_coords
from phy.channel import Channel
from phy.truav_channel import CAP_V2U_LUT
from scene.airspace import Airspace
from simulator.metrics import Metrics
from telemetry import EventBus
from utils import config


class Simulator:
    """Discrete-event UAV + VANET network simulator."""

    def __init__(self,
                 seed,
                 env,
                 n_drones,
                 total_simulation_time=config.SIM_TIME,
                 event_bus=None,
                 action_queue=None,
                 obs_queue=None,
                 drone_speed=config.UAV_SPEED,
                 trajectory_trace=None,
                 channel_trace=None,
                 shared_qtables=None,
                 shared_central_agent=None,
                 episode_index=None,
                 eval_mode=False,
                 eps_decay=0.9985,
                 step_eps_decay=0.96):
        self.env = env
        self.seed = seed
        self.total_simulation_time = total_simulation_time
        self.n_drones = n_drones
        self.drone_speed = drone_speed
        self.trajectory_trace = trajectory_trace
        self.event_bus = event_bus or EventBus()
        self.metrics = Metrics(self)
        self.action_queue = action_queue
        self.obs_queue = obs_queue

        # Persistent RL hooks for multi-episode training & evaluation (B1, B2, B9)
        self.shared_qtables = shared_qtables
        self.shared_central_agent = shared_central_agent
        self.episode_index = episode_index
        self.eval_mode = bool(eval_mode)
        self.eps_decay = float(eps_decay)
        self.step_eps_decay = float(step_eps_decay)
        self._central_coordinator = None

        scene_path = Path(config.SIONNA_SCENE_PATH).with_name("scene.json")
        if not scene_path.exists():
            fallback_name = "truav_urban_vanet.json" if getattr(config, "ENABLE_VANET", False) else "default_scene.json"
            scene_path = config.PROJECT_ROOT / "scenarios" / fallback_name
        self.airspace = Airspace.from_file(
            scene_path,
            max_height=config.MAP_HEIGHT,
            building_clearance=config.UAV_BUILDING_CLEARANCE,
            boundary_clearance=config.UAV_BOUNDARY_CLEARANCE,
        )
        config.MAP_LENGTH = self.airspace.size_x
        config.MAP_WIDTH = self.airspace.size_y
        config.MAP_HEIGHT = self.airspace.max_height

        self.vanet = None
        self.rsus = []
        self._vanet_rng = np.random.default_rng(seed + 777)
        if getattr(config, "ENABLE_VANET", False) or config.ROUTING_PROTOCOL.upper() == "TRUAV":
            self.vanet = UrbanVehicleSwarm(
                self._vanet_rng,
                n_vehicles=getattr(config, "VANET_VEHICLES", 200),
                area=config.MAP_LENGTH,
                dist_mode=getattr(config, "VANET_VEHICLE_DIST", "clustered"),
                road_grid=getattr(config, "VANET_ROAD_GRID", False),
            )
            self.metrics.vanet_packets_generated = self.vanet.generated_total
            scale_xy = np.array([config.MAP_LENGTH / 5000.0, config.MAP_WIDTH / 5000.0])
            self.rsus = [RSUNode(i, pos * scale_xy) for i, pos in enumerate(RSU_POSITIONS)]
            self.env.process(self._step_vanet())

        self.channel_states = {i: simpy.Resource(env, capacity=1) for i in range(n_drones)}
        self.channel = Channel(self.env, self, channel_trace)
        for rsu in self.rsus:
            rsu.inbox = self.channel.create_inbox_for_receiver(rsu.identifier)
            self.env.process(self._rsu_receive(rsu))

        config.reset_runtime_ids()
        if self.vanet is not None:
            start_position = self._vanet_start_positions(seed, n_drones)
        else:
            start_position = start_coords.get_random_start_point_3d(seed, n_drones, self.airspace)

        self.drones = []
        for identifier in range(n_drones):
            speed = random.Random(seed + identifier).randint(5, 60) if config.HETEROGENEOUS else self.drone_speed
            drone = Drone(
                env=env,
                node_id=identifier,
                coords=start_position[identifier],
                speed=speed,
                inbox=self.channel.create_inbox_for_receiver(identifier),
                simulator=self,
            )
            self.drones.append(drone)

        if self.vanet is not None:
            self._record_vanet_coverage()

        self.event_bus.publish(
            "simulation_initialized",
            self.env.now,
            seed=seed,
            node_count=n_drones,
            duration_us=total_simulation_time,
            routing=config.ROUTING_PROTOCOL,
            mac=config.MAC_PROTOCOL,
            mobility=config.MOBILITY_MODEL,
            uav_speed_mps=drone_speed,
            initial_energy_j=config.INITIAL_ENERGY,
            traffic_pattern=config.TRAFFIC_PATTERN,
            packet_arrival_rate=config.PACKET_ARRIVAL_RATE,
            routing_parameters=config.ROUTING_PROTOCOL_PARAMETERS.copy(),
            sionna={
                "channel_mode": config.CHANNEL_MODE,
                "max_depth": config.SIONNA_MAX_DEPTH,
                "samples_per_source": config.SIONNA_SAMPLES_PER_SOURCE,
                "frequency_samples": config.SIONNA_FREQUENCY_SAMPLES,
                "los": config.SIONNA_LOS,
                "specular_reflection": config.SIONNA_SPECULAR_REFLECTION,
                "diffuse_reflection": config.SIONNA_DIFFUSE_REFLECTION,
                "refraction": config.SIONNA_REFRACTION,
                "diffraction": config.SIONNA_DIFFRACTION,
                "edge_diffraction": config.SIONNA_EDGE_DIFFRACTION,
                "snapshot_interval_us": config.CHANNEL_SNAPSHOT_INTERVAL,
                "snapshot_displacement_m": config.CHANNEL_SNAPSHOT_DISPLACEMENT,
            },
        )
        self.env.process(self.publish_state())
        self.env.process(self.finish())

    def _vanet_start_positions(self, seed: int, n_drones: int):
        rng = np.random.default_rng(seed + 313)
        z = min(100.0, float(config.MAP_HEIGHT))
        scale_xy = np.array([config.MAP_LENGTH / 5000.0, config.MAP_WIDTH / 5000.0])
        anchors = self.vanet.cluster_centers if self.vanet.n_clustered > 0 else (MAJOR_HUBS * scale_xy)
        positions = []
        fallback = None
        for i in range(n_drones):
            base = anchors[i % len(anchors)]
            jitter = rng.uniform(-160.0, 160.0, size=2)
            cand = (
                float(np.clip(base[0] + jitter[0], 200.0, config.MAP_LENGTH - 200.0)),
                float(np.clip(base[1] + jitter[1], 200.0, config.MAP_WIDTH - 200.0)),
                z,
            )
            if self.airspace.position_is_free(cand):
                positions.append(cand)
            else:
                if fallback is None:
                    fallback = start_coords.get_random_start_point_3d(seed, n_drones, self.airspace)
                positions.append(fallback[i])
        return positions

    def _record_vanet_coverage(self):
        if self.vanet is None or not self.drones:
            return
        vpos = self.vanet.pos
        upos = np.array([d.coords[:2] for d in self.drones], dtype=np.float64)
        u3d = np.array([d.coords for d in self.drones], dtype=np.float64)
        d2 = (vpos[:, 0:1] - upos[:, 0:1].T) ** 2 + (vpos[:, 1:2] - upos[:, 1:2].T) ** 2
        v2u_r = float(getattr(config, "VANET_V2U_RANGE_M", 500.0))
        geom_mask = np.any(d2 <= (v2u_r ** 2), axis=1)
        geom_cov = float(geom_mask.mean())

        cm = getattr(self.channel, "channel_model", None)
        if cm is not None and hasattr(cm, "v2u_snr_db"):
            nn = np.argmin(d2, axis=1)
            snr_ok = np.zeros(self.vanet.n, dtype=bool)
            for v in np.where(geom_mask)[0]:
                snr_ok[v] = cm.v2u_snr_db(vpos[v], u3d[nn[v]]) >= config.SINR_THRESHOLD_DB
            snr_cov = float(snr_ok.mean())
        else:
            snr_cov = geom_cov
        self.metrics.record_coverage(geom_cov, snr_cov)

    def _service_vanet_v2u(self):
        """Transfer packets from covered vehicles to nearest UAV queue (true V2U->RSU flow, B3/B5)."""
        if self.vanet is None or not self.drones or not self.rsus:
            return
        active_drones = [d for d in self.drones if not d.sleep]
        if not active_drones:
            return

        vpos = self.vanet.pos
        upos = np.array([d.coords[:2] for d in active_drones], dtype=np.float64)
        dx = vpos[:, 0:1] - upos[:, 0:1].T
        dy = vpos[:, 1:2] - upos[:, 1:2].T
        d_uv = np.hypot(dx, dy)

        v2u_r = float(getattr(config, "VANET_V2U_RANGE_M", 500.0))
        in_range = d_uv <= v2u_r
        load_per_uav = np.maximum(in_range.sum(axis=0), 1)
        nearest_col = np.argmin(d_uv, axis=1)

        rsu_xy = np.array([r.coords[:2] for r in self.rsus], dtype=np.float64)
        cm = getattr(self.channel, "channel_model", None)
        has_snr = cm is not None and hasattr(cm, "v2u_snr_db")

        payload_bits = (
            config.IP_HEADER_LENGTH
            + config.MAC_HEADER_LENGTH
            + config.PHY_HEADER_LENGTH
            + config.AVERAGE_PAYLOAD_LENGTH
        )

        # Process vehicles with packets in randomized order for fairness
        cand_vehs = np.where(self.vanet.queue > 0)[0]
        if cand_vehs.size == 0:
            return
        self._vanet_rng.shuffle(cand_vehs)

        for v in cand_vehs:
            col = int(nearest_col[v])
            d = float(d_uv[v, col])
            if d > v2u_r:
                continue
            u = active_drones[col]
            if u.transmitting_queue.qsize() >= u.max_queue_size:
                continue
            if has_snr and cm.v2u_snr_db(vpos[v], u.coords) < config.SINR_THRESHOLD_DB:
                continue

            cap_mbps = float(CAP_V2U_LUT[min(int(d), 7200)])
            if cap_mbps <= 0.0:
                continue
            eff_cap = cap_mbps / float(load_per_uav[col])
            # Max 1-2 packets per vehicle per 1 s step so queues remain tractable
            max_take = min(2 if eff_cap >= 0.5 else 1, u.max_queue_size - u.transmitting_queue.qsize())
            popped_times = self.vanet.pop_packets(int(v), max_take)
            if not popped_times:
                continue

            # Target nearest corner RSU to the ingress UAV
            d_rsu = np.hypot(rsu_xy[:, 0] - u.coords[0], rsu_xy[:, 1] - u.coords[1])
            target_rsu = self.rsus[int(np.argmin(d_rsu))]
            v2u_tx_us = int((payload_bits / max(cap_mbps * 1e6, 1e5)) * 1e6)

            for gen_time_s in popped_times:
                config.GL_ID_DATA_PACKET += 1
                channel_id = u.channel_assigner.channel_assign()
                pkd = DataPacket(
                    src_drone=u,
                    dst_drone=target_rsu,
                    creation_time=max(0, int(self.env.now) - v2u_tx_us),
                    data_packet_id=config.GL_ID_DATA_PACKET,
                    data_packet_length=payload_bits,
                    simulator=self,
                    channel_id=channel_id,
                )
                pkd.vehicle_gen_time_us = int(gen_time_s * 1e6)
                pkd.transmission_mode = 0
                pkd.waiting_start_time = self.env.now
                self.metrics.record_generated(pkd)
                self.metrics.vanet_v2u_ingested += 1
                u.transmitting_queue.put(pkd)
                rp = getattr(u, "routing_protocol", None)
                if rp is not None and hasattr(rp, "record_v2u_ingested"):
                    rp.record_v2u_ingested(1)

    def _rsu_receive(self, rsu: RSUNode):
        """RSU sink packet reception + AckPacket response over wireless channel (B3)."""
        while True:
            reception = yield rsu.inbox.get()
            packet = reception.packet
            if isinstance(packet, DataPacket):
                pkt_copy = copy.copy(packet)
                if pkt_copy.packet_id not in self.metrics.datapacket_arrived:
                    self.metrics.calculate_metrics(pkt_copy)
                tx_drone = next((d for d in self.drones if d.identifier == reception.transmitter_id), None)
                if tx_drone is not None:
                    yield self.env.timeout(config.SIFS_DURATION)
                    config.GL_ID_ACK_PACKET += 1
                    ack_pkt = AckPacket(
                        src_drone=rsu,
                        dst_drone=tx_drone,
                        ack_packet_id=config.GL_ID_ACK_PACKET,
                        ack_packet_length=config.ACK_PACKET_LENGTH,
                        ack_packet=pkt_copy,
                        simulator=self,
                        channel_id=pkt_copy.channel_id,
                        creation_time=self.env.now,
                    )
                    ack_pkt.increase_ttl()
                    self.channel.transmit(ack_pkt, rsu.identifier, [tx_drone.identifier])

    def _step_vanet(self):
        while True:
            yield self.env.timeout(1_000_000)
            if self.vanet is not None:
                gen_cnt, exp_cnt = self.vanet.step(1.0, sim_time_s=self.env.now / 1e6)
                self.metrics.vanet_packets_generated += gen_cnt
                self.metrics.vanet_packets_expired += exp_cnt
                self._record_vanet_coverage()
                self._service_vanet_v2u()

    def publish_state(self):
        while True:
            self.event_bus.publish(
                "simulation_state",
                self.env.now,
                duration_us=float(self.total_simulation_time),
                nodes=self.node_snapshot(),
                metrics=self.metrics.snapshot(),
            )
            yield self.env.timeout(100000)

    def finish(self):
        yield self.env.timeout(self.total_simulation_time)
        self.event_bus.publish(
            "simulation_finished",
            self.env.now,
            metrics=self.metrics.snapshot(),
        )

    def node_snapshot(self):
        return [
            {
                "id": drone.identifier,
                "position": [float(value) for value in drone.coords],
                "velocity": [float(value) for value in drone.velocity],
                "energy_j": float(drone.residual_energy),
                "queue_size": drone.transmitting_queue.qsize(),
                "sleeping": drone.sleep,
            }
            for drone in self.drones
        ]

    def snapshot(self):
        return {
            "sim_time_us": float(self.env.now),
            "duration_us": float(self.total_simulation_time),
            "nodes": self.node_snapshot(),
            "metrics": self.metrics.snapshot(),
        }

    def close(self):
        self.channel.close()
