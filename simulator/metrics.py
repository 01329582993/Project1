from collections import defaultdict
import json
from pathlib import Path

import numpy as np


class Metrics:
    """Collect network, MAC, physical-layer, VANET coverage, energy, and RL measurements."""

    def __init__(self, simulator):
        self.simulator = simulator
        self.control_packet_num = 0
        self.datapacket_generated = set()
        self.datapacket_arrived = set()
        self.datapacket_generated_num = 0
        self.delivery_time = []
        self.deliver_time_dict = defaultdict(float)
        self.throughput = []
        self.throughput_dict = defaultdict(float)
        self.hop_cnt = []
        self.hop_cnt_dict = defaultdict(float)
        self.mac_delay = []
        self.collision_num = 0
        self.phy_success_num = 0
        self.phy_failure_num = 0

        # TRUAV / VANET end-to-end, coverage, energy, and reward logs (fixes B3, B5, B8)
        self.vanet_packets_generated = 0
        self.vanet_packets_expired = 0
        self.vanet_v2u_ingested = 0
        self.waiting_list_dropped = 0
        self.coverage_samples = []
        self.coverage_snr_samples = []
        self.propulsion_energy_by_drone = defaultdict(float)
        self.comm_energy_by_drone = defaultdict(float)
        self.truav_step_logs = []

    def record_generated(self, packet):
        self.datapacket_generated_num += 1
        self.datapacket_generated.add(packet.packet_id)
        self.simulator.event_bus.publish(
            "packet_generated",
            self.simulator.env.now,
            packet_id=packet.packet_id,
            source=packet.src_drone.identifier,
            destination=packet.dst_drone.identifier,
            length_bits=packet.packet_length,
            channel=packet.channel_id,
        )

    def record_phy_result(self, success, collided):
        if success:
            self.phy_success_num += 1
        else:
            self.phy_failure_num += 1
        if collided and not success:
            self.collision_num += 1

    def record_coverage(self, geometric_cov: float, snr_cov: float = None):
        self.coverage_samples.append(float(geometric_cov))
        if snr_cov is not None:
            self.coverage_snr_samples.append(float(snr_cov))

    def record_propulsion_energy(self, drone_id: int, energy_j: float):
        self.propulsion_energy_by_drone[int(drone_id)] += float(energy_j)

    def record_comm_energy(self, drone_id: int, energy_j: float):
        self.comm_energy_by_drone[int(drone_id)] += float(energy_j)

    def record_truav_step(
        self,
        time_s: float,
        drone_id: int,
        state: int,
        action: int,
        eps: float,
        reward: float,
        r_relay: float,
        r_cov: float,
        r_eng: float,
        r_ov: float,
    ):
        self.truav_step_logs.append({
            "time_s": float(time_s),
            "drone_id": int(drone_id),
            "state": int(state),
            "action": int(action),
            "eps": float(eps),
            "reward": float(reward),
            "r_relay": float(r_relay),
            "r_cov": float(r_cov),
            "r_eng": float(r_eng),
            "r_ov": float(r_ov),
        })

    def calculate_metrics(self, received_packet):
        latency = max(1.0, float(self.simulator.env.now - received_packet.creation_time))
        self.deliver_time_dict[received_packet.packet_id] = latency
        self.throughput_dict[received_packet.packet_id] = received_packet.packet_length / (latency / 1e6)
        self.hop_cnt_dict[received_packet.packet_id] = received_packet.get_current_ttl()
        self.datapacket_arrived.add(received_packet.packet_id)
        self.simulator.event_bus.publish(
            "packet_delivered",
            self.simulator.env.now,
            packet_id=received_packet.packet_id,
            source=received_packet.src_drone.identifier,
            destination=received_packet.dst_drone.identifier,
            delay_ms=latency / 1e3,
            hops=received_packet.get_current_ttl(),
        )

    @staticmethod
    def _mean(values):
        return float(np.mean(list(values))) if values else 0.0

    def snapshot(self):
        delivered = len(self.datapacket_arrived)
        total_phy = self.phy_success_num + self.phy_failure_num
        vanet_active = self.vanet_packets_generated > 0
        pdr_denom = self.vanet_packets_generated if vanet_active else self.datapacket_generated_num
        total_prop_j = float(sum(self.propulsion_energy_by_drone.values()))
        total_comm_j = float(sum(self.comm_energy_by_drone.values()))
        n_drones = max(len(getattr(self.simulator, "drones", [])), 1)
        total_energy_kj = (total_prop_j + total_comm_j) / 1000.0
        mean_uav_energy_kj = total_energy_kj / n_drones

        eps_vals = []
        for d in getattr(self.simulator, "drones", []):
            rp = getattr(d, "routing_protocol", None)
            qt = getattr(rp, "q_table", None)
            if qt is not None:
                eps_vals.append(float(qt.eps))

        return {
            "generated": self.datapacket_generated_num,
            "delivered": delivered,
            "pdr_percent": delivered / pdr_denom * 100.0 if pdr_denom else 0.0,
            "v2u_ingested_pdr_percent": (
                delivered / self.datapacket_generated_num * 100.0
                if self.datapacket_generated_num else 0.0
            ),
            "vanet_generated": self.vanet_packets_generated,
            "vanet_v2u_ingested": self.vanet_v2u_ingested,
            "vanet_expired": self.vanet_packets_expired,
            "waiting_list_dropped": self.waiting_list_dropped,
            "e2e_delay_ms": self._mean(self.deliver_time_dict.values()) / 1e3,
            "routing_load": self.control_packet_num / delivered if delivered else 0.0,
            "throughput_kbps": self._mean(self.throughput_dict.values()) / 1e3,
            "average_hops": self._mean(self.hop_cnt_dict.values()),
            "average_mac_delay_ms": self._mean(self.mac_delay),
            "phy_success": self.phy_success_num,
            "phy_failure": self.phy_failure_num,
            "phy_success_percent": self.phy_success_num / total_phy * 100.0 if total_phy else 0.0,
            "collisions": self.collision_num,
            "mean_coverage_percent": self._mean(self.coverage_samples) * 100.0,
            "mean_snr_coverage_percent": self._mean(self.coverage_snr_samples) * 100.0,
            "final_coverage_percent": (self.coverage_samples[-1] * 100.0) if self.coverage_samples else 0.0,
            "total_propulsion_energy_kj": total_prop_j / 1000.0,
            "total_comm_energy_kj": total_comm_j / 1000.0,
            "total_energy_kj": total_energy_kj,
            "mean_uav_energy_kj": mean_uav_energy_kj,
            "final_eps": self._mean(eps_vals) if eps_vals else None,
            "mean_reward": self._mean([x["reward"] for x in self.truav_step_logs]),
            "mean_r_relay": self._mean([x["r_relay"] for x in self.truav_step_logs]),
            "mean_r_cov": self._mean([x["r_cov"] for x in self.truav_step_logs]),
            "mean_r_eng": self._mean([x["r_eng"] for x in self.truav_step_logs]),
            "mean_r_ov": self._mean([x["r_ov"] for x in self.truav_step_logs]),
        }

    def export_json(self, path: str, include_step_logs: bool = False):
        out = Path(path)
        out.parent.mkdir(parents=True, exist_ok=True)
        payload = {"summary": self.snapshot()}
        if include_step_logs:
            payload["truav_step_logs"] = self.truav_step_logs
        out.write_text(json.dumps(payload, indent=2), encoding="utf-8")

    def print_metrics(self):
        values = self.snapshot()
        print("Totally sent:", values["generated"], "data packets (UAV-network)")
        if values["vanet_generated"] > 0:
            print(
                f"VANET ground pkts: generated={values['vanet_generated']}, "
                f"v2u_ingested={values['vanet_v2u_ingested']}, "
                f"rsu_delivered={values['delivered']}, "
                f"expired_ground={values['vanet_expired']}"
            )
            print(f"V2U->RSU E2E PDR is: {values['pdr_percent']:.2f} % "
                  f"(UAV-relayed PDR: {values['v2u_ingested_pdr_percent']:.2f} %)")
            print(f"Mean vehicle coverage (500 m): {values['mean_coverage_percent']:.2f} % "
                  f"(SNR-valid: {values['mean_snr_coverage_percent']:.2f} %)")
        else:
            print("Packet delivery ratio is:", values["pdr_percent"], "%")
        print("Average end-to-end delay is:", values["e2e_delay_ms"], "ms")
        print("Routing load is:", values["routing_load"])
        print("Average throughput is:", values["throughput_kbps"], "Kbps")
        print("Average hop count is:", values["average_hops"])
        print("Collision num is:", values["collisions"])
        print("PHY success rate:", f"{values['phy_success_percent']:.2f} % "
              f"({values['phy_success']}/{values['phy_success'] + values['phy_failure']})")
        print("Average MAC delay is:", values["average_mac_delay_ms"], "ms")
        print(
            f"Energy consumed: total={values['total_energy_kj']:.3f} kJ "
            f"(per-UAV={values['mean_uav_energy_kj']:.3f} kJ: "
            f"prop={values['total_propulsion_energy_kj']:.3f} kJ, "
            f"comm={values['total_comm_energy_kj']:.6f} kJ)"
        )
        if values["final_eps"] is not None:
            print(
                f"TRUAV RL: eps={values['final_eps']:.4f}, "
                f"mean_r={values['mean_reward']:.3f} "
                f"(relay={values['mean_r_relay']:.3f}, cov={values['mean_r_cov']:.3f}, "
                f"eng={values['mean_r_eng']:.3f}, ov={values['mean_r_ov']:.3f})"
            )
