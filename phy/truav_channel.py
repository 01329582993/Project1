"""
IEEE 802.11p (5.9 GHz, 20 MHz) Air-to-Ground & Air-to-Air channel model
matching Section III-B & Table I of TRUAV (arXiv:2607.23734v1).

Link budget calibration (fixes B4):
- Uses realistic combined TX+RX antenna gain = 12.0 dBi (e.g. 6 dBi UAV + 6 dBi RSU/vehicle
  collinear antennas) with 5.9 GHz / 20 MHz thermal noise (~ -94 dBm, NF=7 dB):
  * V2U (0.1 W, 100 m alt): natural 6 dB SNR cutoff near ~515 m (hard-capped at 500 m).
  * U2R (1.0 W, 100 m alt): natural 6 dB SNR cutoff near ~1350 m (hard-capped at 2400 m).
  * U2U (1.0 W, A2A): LoS 0.98 up to hard 2400 m horizon cutoff.
  Because corner RSUs are ~2828 m from map center (2500, 2500), center UAVs cannot
  reach RSUs in 1 hop and must form multi-hop UAV relays.
"""

import math
import numpy as np
from utils import config


BANDWIDTH_HZ = 20e6
# Thermal noise at 20 MHz + 7 dB NF (~4e-13 W = -94 dBm) for physical link budget,
# matching Channel._evaluate(config.noise_power_watt()).
THERMAL_NOISE_W = 10.0 ** ((-174.0 + 10.0 * math.log10(BANDWIDTH_HZ) + 7.0 - 30.0) / 10.0)
VEHICLE_TX_W = 0.1
UAV_TX_W = 1.0
CARRIER_FREQ_HZ = 5.9e9
SPEED_OF_LIGHT = 3e8
ANTENNA_GAIN_DB = 12.0
UAV_ALT_M = 100.0

MAX_V2U_RANGE_M = 500.0
MAX_U2U_RANGE_M = 2400.0
MAX_U2R_RANGE_M = 2400.0


def build_truav_channel_luts():
    d = np.arange(0, 7201, dtype=np.float64)
    d3d_atg = np.maximum(np.sqrt(d * d + UAV_ALT_M * UAV_ALT_M), 1.0)
    theta = np.degrees(np.arctan2(UAV_ALT_M, np.maximum(d, 1e-3)))
    p_los = 1.0 / (1.0 + 9.61 * np.exp(-0.16 * (theta - 9.61)))
    pl_fs_atg = 20.0 * np.log10(4.0 * np.pi * CARRIER_FREQ_HZ * d3d_atg / SPEED_OF_LIGHT)
    pl_atg = pl_fs_atg + p_los * 1.0 + (1.0 - p_los) * 20.0

    snr_v2u = (VEHICLE_TX_W * 10.0 ** ((ANTENNA_GAIN_DB - pl_atg) / 10.0)) / THERMAL_NOISE_W
    snr_u2r = (UAV_TX_W * 10.0 ** ((ANTENNA_GAIN_DB - pl_atg) / 10.0)) / THERMAL_NOISE_W
    cap_v2u = np.where(d <= MAX_V2U_RANGE_M, (BANDWIDTH_HZ * np.log2(1.0 + snr_v2u)) * 1e-6, 0.0)
    cap_u2r = np.where(d <= MAX_U2R_RANGE_M, (BANDWIDTH_HZ * np.log2(1.0 + snr_u2r)) * 1e-6, 0.0)

    d3d_a2a = np.maximum(d, 1.0)
    pl_fs_a2a = 20.0 * np.log10(4.0 * np.pi * CARRIER_FREQ_HZ * d3d_a2a / SPEED_OF_LIGHT)
    pl_a2a = pl_fs_a2a + 0.98 * 1.0 + 0.02 * 20.0
    snr_u2u = (UAV_TX_W * 10.0 ** ((ANTENNA_GAIN_DB - pl_a2a) / 10.0)) / THERMAL_NOISE_W
    cap_u2u = np.where(d <= MAX_U2U_RANGE_M, (BANDWIDTH_HZ * np.log2(1.0 + snr_u2u)) * 1e-6, 0.0)
    return cap_v2u, cap_u2r, cap_u2u


CAP_V2U_LUT, CAP_U2R_LUT, CAP_U2U_LUT = build_truav_channel_luts()


class TruavAnalyticalChannelModel:
    """Drop-in Project1 channel model using TRUAV 5.9 GHz LoS/NLoS propagation & hard range limits."""

    def __init__(self, event_bus=None):
        self.event_bus = event_bus

    def get_path_gain_db(self, tx_coords, rx_coords):
        dx = float(tx_coords[0]) - float(rx_coords[0])
        dy = float(tx_coords[1]) - float(rx_coords[1])
        dz = float(tx_coords[2]) - float(rx_coords[2])
        d3d = max(math.sqrt(dx * dx + dy * dy + dz * dz), 1.0)
        d2d = math.hypot(dx, dy)
        if abs(dz) < 10.0:
            p_los = 0.98
        else:
            theta = math.degrees(math.atan2(abs(dz), max(d2d, 1e-3)))
            p_los = 1.0 / (1.0 + 9.61 * math.exp(-0.16 * (theta - 9.61)))
        pl_fs = 20.0 * math.log10(4.0 * math.pi * CARRIER_FREQ_HZ * d3d / SPEED_OF_LIGHT)
        pl = pl_fs + p_los * 1.0 + (1.0 - p_los) * 20.0
        return ANTENNA_GAIN_DB - pl

    def v2u_snr_db(self, veh_xy, uav_coords):
        veh_coords = [float(veh_xy[0]), float(veh_xy[1]), 1.5]
        d2d = math.hypot(veh_coords[0] - float(uav_coords[0]), veh_coords[1] - float(uav_coords[1]))
        if d2d > MAX_V2U_RANGE_M:
            return -200.0
        gain_db = self.get_path_gain_db(veh_coords, uav_coords)
        rx_w = VEHICLE_TX_W * (10.0 ** (gain_db / 10.0))
        return 10.0 * math.log10(max(rx_w, 1e-30) / config.noise_power_watt())

    def compute_received_power_dbm(self, tx_coords, rx_coords, tx_power_w):
        gain_db = self.get_path_gain_db(tx_coords, rx_coords)
        tx_dbm = 10.0 * math.log10(max(tx_power_w, 1e-12) * 1000.0)
        return tx_dbm + gain_db

    def gains(self, sim_time_us, nodes, transmitter_ids, receiver_ids):
        by_id = {n.identifier: n for n in nodes}
        result = {}
        max_u2u = float(getattr(config, "VANET_U2U_RANGE_M", MAX_U2U_RANGE_M))
        max_u2r = float(getattr(config, "VANET_U2R_RANGE_M", MAX_U2R_RANGE_M))
        for tx_id in transmitter_ids:
            tx = by_id.get(tx_id)
            for rx_id in receiver_ids:
                rx = by_id.get(rx_id)
                if tx is None or rx is None:
                    result[(tx_id, rx_id)] = 0.0
                elif tx_id == rx_id:
                    result[(tx_id, rx_id)] = 1.0
                else:
                    d2d = math.hypot(float(tx.coords[0]) - float(rx.coords[0]),
                                     float(tx.coords[1]) - float(rx.coords[1]))
                    is_rsu_link = getattr(tx, "is_rsu", False) or getattr(rx, "is_rsu", False)
                    limit = max_u2r if is_rsu_link else max_u2u
                    if d2d > limit:
                        result[(tx_id, rx_id)] = 0.0
                    else:
                        gain_db = self.get_path_gain_db(tx.coords, rx.coords)
                        result[(tx_id, rx_id)] = 10.0 ** (gain_db / 10.0)
        return result

    def update(self, *args, **kwargs):
        return None

    def close(self):
        return None
