# TRUAV Integration in UavNetSim (`Project1`)

This branch integrates the distributed Multi-Agent Reinforcement Learning (MARL) trajectory planning and routing framework from:

> **TRUAV: Distributed Multi-Agent Reinforcement Learning for Trajectory Planning and Routing Enhancement in UAV-Aided IoT-Enabled VANETs** (`arXiv:2607.23734v1`)

## Added & Modified Files

| File | Purpose |
|---|---|
| `scenarios/truav_urban_vanet.json` | 5000 m × 5000 m urban road grid scenario (4 horizontal + 4 vertical corridors) |
| `entities/vanet.py` | `UrbanVehicleSwarm` (200 CFM vehicles, 5 moving arterial platoons) & `RSUNode` (4 corner RSUs) |
| `phy/truav_channel.py` | 5.9 GHz IEEE 802.11p ATG/A2A LoS/NLoS channel model (`TruavAnalyticalChannelModel` + LUTs) |
| `phy/channel.py` | Added `CHANNEL_MODE="truav"` and analytical fallback when Sionna RT is unavailable |
| `routing/truav/` | `TRUAV` protocol (`truav.py`), 270-state tabular Q-learning (`truav_table.py`), `TruavBeaconPacket` (`truav_packet.py`) |
| `mobility/truav_trajectory.py` | `TruavTrajectory` (16 discrete actions: 8 dirs × 2 speeds at 100 m alt) & `ZhouPatrolTrajectory` baseline |
| `entities/drone.py`, `simulator/simulator.py`, `routing/parameters.py`, `utils/config.py`, `main.py` | Registered `TRUAV`, `TruavTrajectory`, `ZhouPatrolTrajectory`, and `--vanet` ground layer |
| `run_project1_truav.sh` | Launcher script with environment setup |

## Quick Run

```bash
python3 main.py run --routing TRUAV --mobility TruavTrajectory --nodes 5 --duration 20 --uav-speed 15 --vanet
```

Patrol baseline:
```bash
python3 main.py run --routing TRUAV --mobility ZhouPatrolTrajectory --nodes 5 --duration 20 --uav-speed 15 --vanet
```
