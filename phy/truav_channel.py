"""
IEEE 802.11p (5.9 GHz, 20 MHz) Air-to-Ground & Air-to-Air channel model
matching Section III-B & Table I of TRUAV (arXiv:2607.23734v1).

Provides both:
1. Vectorized lookup tables (CAP_V2U_LUT, CAP_U2R_LUT, CAP_U2U_LUT) for fast MARL.
2. AnalyticalChannelModel compatible with Project1's phy.channel.Channel interface
   so Simulator can run without requiring Sionna RT.
"""

import math
import numpy as np
from utils import config


BANDWIDTH_HZ = 20e6
NOISE_POWER_W = 1e-9
VEHICLE_TX_W = 0.1
UAV_TX_W = 1.0
CARRIER_FREQ_HZ = 5.9e9
SPEED_OF_LIGHT = 3e8
ANTENNA_GAIN_DB = 42.0
UAV_ALT_M = 100.0


def build_truav_channel_luts():
    d = np.arange(0, 7201, dtype=np.float64)
    d3d_atg = np.maximum(np.sqrt(d * d + UAV_ALT_M * UAV_ALT_M), 1.0)
    theta = np.degrees(np.arctan2(UAV_ALT_M, np.maximum(d, 1e-3)))
    p_los = 1.0 / (1.0 + 9.61 * np.exp(-0.16 * (theta - 9.61)))
    pl_fs_atg = 20.0 * np.log10(4.0 * np.pi * CARRIER_FREQ_HZ * d3d_atg / SPEED_OF_LIGHT)
    pl_atg = pl_fs_atg + p_los * 1.0 + (1.0 - p_los) * 20.0

    snr_v2u = (VEHICLE_TX_W * 10.0 ** ((ANTENNA_GAIN_DB - pl_atg) / 10.0)) / NOISE_POWER_W
    snr_u2r = (UAV_TX_W * 10.0 ** ((ANTENNA_GAIN_DB - pl_atg) / 10.0)) / NOISE_POWER_W
    cap_v2u = (BANDWIDTH_HZ * np.log2(1.0 + snr_v2u)) * 1e-6
    cap_u2r = (BANDWIDTH_HZ * np.log2(1.0 + snr_u2r)) * 1e-6

    d3d_a2a = np.maximum(d, 1.0)
    pl_fs_a2a = 20.0 * np.log10(4.0 * np.pi * CARRIER_FREQ_HZ * d3d_a2a / SPEED_OF_LIGHT)
    pl_a2a = pl_fs_a2a + 0.98 * 1.0 + 0.02 * 20.0
    snr_u2u = (UAV_TX_W * 10.0 ** ((ANTENNA_GAIN_DB - pl_a2a) / 10.0)) / NOISE_POWER_W
    cap_u2u = (BANDWIDTH_HZ * np.log2(1.0 + snr_u2u)) * 1e-6
    return cap_v2u, cap_u2r, cap_u2u


CAP_V2U_LUT, CAP_U2R_LUT, CAP_U2U_LUT = build_truav_channel_luts()


class TruavAnalyticalChannelModel:
    """Drop-in Project1 channel model using TRUAV 5.9 GHz LoS/NLoS propagation."""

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

    def compute_received_power_dbm(self, tx_coords, rx_coords, tx_power_w):
        gain_db = self.get_path_gain_db(tx_coords, rx_coords)
        tx_dbm = 10.0 * math.log10(max(tx_power_w, 1e-12) * 1000.0)
        return tx_dbm + gain_db

    def gains(self, sim_time_us, drones, transmitter_ids, receiver_ids):
        by_id = {d.identifier: d for d in drones}
        result = {}
        for tx_id in transmitter_ids:
            tx = by_id.get(tx_id)
            for rx_id in receiver_ids:
                rx = by_id.get(rx_id)
                if tx is None or rx is None:
                    result[(tx_id, rx_id)] = 0.0
                elif tx_id == rx_id:
                    result[(tx_id, rx_id)] = 1.0
                else:
                    gain_db = self.get_path_gain_db(tx.coords, rx.coords)
                    result[(tx_id, rx_id)] = 10.0 ** (gain_db / 10.0)
        return result

    def update(self, *args, **kwargs):
        return None

    def close(self):
        return None
