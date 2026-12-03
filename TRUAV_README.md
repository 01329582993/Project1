# TRUAV Integration in UavNetSim (`Project1`)

This branch integrates and calibrates the distributed Multi-Agent Reinforcement Learning (MARL) trajectory planning and routing framework from:

> **TRUAV: Distributed Multi-Agent Reinforcement Learning for Trajectory Planning and Routing Enhancement in UAV-Aided IoT-Enabled VANETs** (`arXiv:2607.23734v1`)

## Fixes & Modeling Choices Applied (Addressing Code & Paper Audit B1–B11)

- **B1/B2 (Real RL Training & ε-Decay):** Multi-episode training (`--episodes N`) persists Q-tables across episodes while resetting positions/queues/vehicles, calls `decay_eps(ep)` from `1.0 → 0.05`, supports online step decay in single runs, evaluates greedily at `eps = 0.05` (`--eval-episodes M`), and saves/loads Q-tables (`--save-qtable` / `--load-qtable`).
- **B3 (True Vehicle → UAV → RSU Traffic):** In VANET mode, ground vehicles generate timestamped packets (`PKT_GEN_PROB = 0.65`, `PKT_TTL = 10 s`), uncovered packets expire on the ground, covered vehicles transfer packets via V2U into UAVs, and UAVs relay multi-hop to the 4 corner `RSUNode` sinks (which receive packets over `Channel` SINR and reply with `AckPacket`s). PDR = `rsu_delivered / vanet_packets_generated`.
- **B4 (Calibrated IEEE 802.11p Link Budget & Hard Ranges):** Applies 802.11p (`5.9 GHz`, `20 MHz`, `6 Mbps`, `1.0 W` UAV Tx, `13 µs` slot, `32 µs` SIFS, `6 dB` SNR threshold) and `12 dBi` combined link antenna gain (realistic V2U cutoff near `500 m`, U2R near `~1350 m` SNR / `2400 m` hard cap, U2U `2400 m` hard cap). Corner RSUs (`~2828 m` from center) require multi-hop relaying.
- **B5 (True Backlog Draining & Relay Reward):** Covered vehicles pop packets from `vanet.pkt_queues` (`serviced_total`); `r_relay` uses real MAC-ACKed forwards, RSU deliveries, and V2U pickups; step-level reward terms are logged to `Metrics` and exported via `--output`.
- **B6 (Strict Local Observations):** By default (`TRUAV_STRICT_LOCAL=True`), agents observe ONLY vehicles within `500 m` V2U range and neighbor UAVs heard via `TruavBeaconPacket`s (`<= 2400 m`). Use `--no-strict-local` to compare against `1600 m` / global neighbor ablation.
- **B7 (Waiting-List Recovery & ACKs):** `TRUAV` sends & handles `AckPacket`s, tracks `visited_uavs` to prevent loops, anycasts to reachable corner RSUs, and runs `check_waiting_list()` every `0.2 s` to retry parked packets.
- **B8 (Propulsion Energy & Coverage Metrics):** All VANET mobility models deduct Table I propulsion energy (`200 W` hover + `50 W * (v/25)^1.35`) per step and `Metrics` logs geometric + SNR-valid `500 m` coverage, propulsion kJ, and comm kJ.
- **B9 (Baselines Added):** `TruavTrajectory`, `CentralizedRLTrajectory` (50-D global Actor-Critic with control overhead), `GreedyDensityTrajectory` (non-learning greedy follower), `StaticPlacementTrajectory` (hover at intersection hubs), and `ZhouPatrolTrajectory` (fixed patrol loops).
- **B10/B11 (Paper Preset & Portability):** `--paper-params` sets Table I `lr = 0.1`, `w_beta = 0.25`, and arterial `--road-grid`; `--vehicle-dist uniform|clustered` tests vehicle clustering sensitivity (A2). `run_project1_truav.sh` detects optional local packages conditionally without hardcoding host paths.

## Documented Assumptions Where the Paper Is Silent (A1–A9)

1. **Energy scale (A1):** `200 W` hover for `100 s` = `20 kJ/UAV` (`20–25 kJ` per 100 s episode, `~2 kJ` per 10 s); reported both total and per-UAV (`prop + comm`).
2. **Vehicle distribution (A2):** Supports both clustered arterial platoons (`94%` in 5 moving corridors, `6%` residential) and `--vehicle-dist uniform` / `--road-grid` Manhattan avenues (`500..4500 m`).
3. **Ranges & RSU link budget (A3):** V2U `500 m` (`0.1 W`), U2U `2400 m` (`1.0 W`), U2R `2400 m` (`1.0 W`), thermal noise `-94 dBm` (`20 MHz`, `7 dB` NF), `12 dBi` total TX+RX gain.
4. **Compact State Space (A5):** `270` local states (`9 demand_dir × 3 load_lvl × 5 nbr_rel × 2 rsu_bin`) × `16` actions.

## Usage Examples

Single run with online step ε-decay:
```bash
bash run_project1_truav.sh run --routing TRUAV --mobility TruavTrajectory \
     --nodes 5 --duration 10 --uav-speed 15 --vanet
```

Multi-episode training + evaluation + JSON export:
```bash
bash run_project1_truav.sh run --routing TRUAV --mobility TruavTrajectory \
     --nodes 5 --duration 20 --uav-speed 15 --vanet \
     --episodes 20 --eval-episodes 5 --save-qtable results/truav_q.npz --output results/truav_run.json
```

Exact paper parameters + uniform road-grid check:
```bash
bash run_project1_truav.sh run --routing TRUAV --mobility TruavTrajectory \
     --nodes 5 --duration 20 --uav-speed 15 --vanet --paper-params --vehicle-dist uniform
```

Multi-seed, multi-velocity, multi-baseline comparison sweep (95% CIs):
```bash
bash run_project1_truav.sh truav-sweep --nodes 5 --duration 20 --seeds 3 \
     --train-episodes 10 --eval-episodes 3 --velocities 5 15 25 --output results/sweep.json
```
