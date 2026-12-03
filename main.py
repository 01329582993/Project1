import argparse
import json
from pathlib import Path

import numpy as np
import simpy

from routing.truav.truav_table import STATE_DIM, N_ACTIONS, TruavQTable
from simulator.simulator import Simulator
from utils import config


def _load_qtables(path: str, n_drones: int, seed: int):
    data = np.load(path, allow_pickle=False)
    arr = data["Q"]
    qtables = {}
    for i in range(n_drones):
        rng = np.random.default_rng(seed + i + 101)
        qt = TruavQTable(rng)
        qt.Q = arr[i % arr.shape[0]].copy()
        qt.eps = qt.eps_end
        qtables[i] = qt
    return qtables


def _save_qtables(path: str, shared_qtables: dict):
    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    ordered = [shared_qtables[i].Q for i in sorted(shared_qtables)]
    np.savez(out, Q=np.stack(ordered, axis=0))


def _configure_truav_flags(arguments):
    vanet_on = getattr(arguments, "vanet", False) or arguments.routing.upper() == "TRUAV"
    if vanet_on:
        config.ENABLE_VANET = True
        config.CHANNEL_MODE = "truav"
        config.SIONNA_SCENE_PATH = str(config.PROJECT_ROOT / "scenarios" / "truav_urban_vanet.json")
        config.VANET_VEHICLE_DIST = getattr(arguments, "vehicle_dist", "clustered")
        config.VANET_ROAD_GRID = bool(getattr(arguments, "road_grid", False) or getattr(arguments, "paper_params", False))
        config.TRUAV_STRICT_LOCAL = not bool(getattr(arguments, "no_strict_local", False))
        config.apply_truav_profile(paper_params=bool(getattr(arguments, "paper_params", False)))


def _run_episode(
    seed: int,
    n_drones: int,
    duration_s: float,
    uav_speed: float,
    shared_qtables=None,
    shared_central_agent=None,
    episode_index=None,
    eval_mode: bool = False,
    eps_decay: float = 0.9985,
):
    env = simpy.Environment()
    sim = Simulator(
        seed=seed,
        env=env,
        n_drones=n_drones,
        total_simulation_time=duration_s * 1e6,
        drone_speed=uav_speed,
        shared_qtables=shared_qtables,
        shared_central_agent=shared_central_agent,
        episode_index=episode_index,
        eval_mode=eval_mode,
        eps_decay=eps_decay,
    )
    try:
        env.run(until=duration_s * 1e6)
        snap = sim.metrics.snapshot()
        return snap, sim
    except Exception:
        sim.close()
        raise


def run_simulation(arguments):
    config.ROUTING_PROTOCOL = arguments.routing
    config.MAC_PROTOCOL = arguments.mac
    config.MOBILITY_MODEL = arguments.mobility
    config.NUMBER_OF_DRONES = arguments.nodes
    config.MAX_TTL = arguments.nodes + 1
    config.SIONNA_SAMPLES_PER_SOURCE = arguments.samples
    _configure_truav_flags(arguments)

    n_episodes = max(1, int(getattr(arguments, "episodes", 1)))
    eval_eps = max(0, int(getattr(arguments, "eval_episodes", 0)))
    load_path = getattr(arguments, "load_qtable", None)
    save_path = getattr(arguments, "save_qtable", None)

    shared_qtables = _load_qtables(load_path, arguments.nodes, arguments.seed) if load_path else {}
    shared_central = None

    # Calibrate episode epsilon decay so eps reaches 0.05 by ~75% of training horizon
    if n_episodes > 1:
        eps_decay = (0.05 / 1.0) ** (1.0 / max(0.75 * n_episodes, 1.0))
    else:
        eps_decay = 0.9985

    history = []
    last_sim = None
    for ep in range(n_episodes):
        ep_seed = arguments.seed + ep * 17
        ep_idx = None if (n_episodes == 1 and not load_path) else ep
        eval_flag = bool(load_path) and n_episodes == 1
        snap, sim = _run_episode(
            seed=ep_seed,
            n_drones=arguments.nodes,
            duration_s=arguments.duration,
            uav_speed=arguments.uav_speed,
            shared_qtables=shared_qtables,
            shared_central_agent=shared_central,
            episode_index=ep_idx,
            eval_mode=eval_flag,
            eps_decay=eps_decay,
        )
        shared_central = sim.shared_central_agent
        snap["episode"] = ep
        snap["phase"] = "eval" if eval_flag else "train"
        history.append(snap)
        if ep < n_episodes - 1:
            if n_episodes <= 10 or (ep + 1) % max(1, n_episodes // 5) == 0:
                print(
                    f"[Train ep {ep + 1}/{n_episodes}] eps={snap.get('final_eps') or 0:.3f} | "
                    f"cov={snap['mean_coverage_percent']:.1f}% | "
                    f"pdr={snap['pdr_percent']:.1f}% | "
                    f"delay={snap['e2e_delay_ms']:.2f}ms | "
                    f"uav_E={snap['mean_uav_energy_kj']:.2f}kJ"
                )
            sim.close()
        else:
            last_sim = sim

    eval_snaps = []
    for k in range(eval_eps):
        if last_sim is not None:
            last_sim.close()
            last_sim = None
        snap, sim = _run_episode(
            seed=arguments.seed + 10000 + k * 31,
            n_drones=arguments.nodes,
            duration_s=arguments.duration,
            uav_speed=arguments.uav_speed,
            shared_qtables=shared_qtables,
            shared_central_agent=shared_central,
            episode_index=n_episodes + k,
            eval_mode=True,
            eps_decay=eps_decay,
        )
        snap["episode"] = k
        snap["phase"] = "eval"
        eval_snaps.append(snap)
        last_sim = sim

    if last_sim is not None:
        print("\n=== Final Run Summary ===")
        last_sim.metrics.print_metrics()
        if eval_snaps:
            print(
                f"\n=== Eval Mean ({len(eval_snaps)} ep @ eps=0.05) === "
                f"cov={np.mean([s['mean_coverage_percent'] for s in eval_snaps]):.2f}% | "
                f"pdr={np.mean([s['pdr_percent'] for s in eval_snaps]):.2f}% | "
                f"delay={np.mean([s['e2e_delay_ms'] for s in eval_snaps]):.2f}ms | "
                f"hops={np.mean([s['average_hops'] for s in eval_snaps]):.2f} | "
                f"uav_E={np.mean([s['mean_uav_energy_kj'] for s in eval_snaps]):.2f}kJ"
            )
        if save_path and shared_qtables:
            _save_qtables(save_path, shared_qtables)
            print(f"Saved Q-tables to {save_path}")
        out_json = getattr(arguments, "output", None)
        if out_json:
            payload = {
                "config": {
                    "routing": arguments.routing,
                    "mobility": arguments.mobility,
                    "nodes": arguments.nodes,
                    "duration_s": arguments.duration,
                    "uav_speed_mps": arguments.uav_speed,
                    "episodes": n_episodes,
                    "eval_episodes": eval_eps,
                    "paper_params": bool(getattr(arguments, "paper_params", False)),
                    "vehicle_dist": getattr(arguments, "vehicle_dist", "clustered"),
                    "road_grid": bool(config.VANET_ROAD_GRID),
                    "strict_local": bool(config.TRUAV_STRICT_LOCAL),
                },
                "final_summary": last_sim.metrics.snapshot(),
                "train_history": history,
                "eval_history": eval_snaps,
                "last_step_logs": last_sim.metrics.truav_step_logs,
            }
            out_file = Path(out_json)
            out_file.parent.mkdir(parents=True, exist_ok=True)
            out_file.write_text(json.dumps(payload, indent=2), encoding="utf-8")
            print(f"Saved metrics report to {out_json}")
        last_sim.close()


def run_truav_sweep(arguments):
    """Multi-seed, multi-velocity, multi-baseline benchmark with 95% CIs (B2, B9)."""
    schemes = arguments.schemes
    velocities = arguments.velocities
    seeds = [arguments.seed + s * 100 for s in range(arguments.seeds)]

    config.ROUTING_PROTOCOL = "TRUAV"
    config.MAC_PROTOCOL = "CSMA_CA"
    config.NUMBER_OF_DRONES = arguments.nodes
    config.MAX_TTL = arguments.nodes + 1
    _configure_truav_flags(arguments)

    n_train = max(1, int(arguments.train_episodes))
    n_eval = max(1, int(arguments.eval_episodes))
    eps_decay = (0.05 / 1.0) ** (1.0 / max(0.75 * n_train, 1.0))

    summary_rows = []
    for mob in schemes:
        config.MOBILITY_MODEL = mob
        for vel in velocities:
            covs, pdrs, dels, engs, hops = [], [], [], [], []
            for base_seed in seeds:
                shared_qtables = {}
                shared_central = None
                for ep in range(n_train):
                    _, sim = _run_episode(
                        seed=base_seed + ep * 13,
                        n_drones=arguments.nodes,
                        duration_s=arguments.duration,
                        uav_speed=vel,
                        shared_qtables=shared_qtables,
                        shared_central_agent=shared_central,
                        episode_index=ep,
                        eval_mode=False,
                        eps_decay=eps_decay,
                    )
                    shared_central = sim.shared_central_agent
                    sim.close()

                eval_metrics = []
                for k in range(n_eval):
                    snap, sim = _run_episode(
                        seed=base_seed + 5000 + k * 29,
                        n_drones=arguments.nodes,
                        duration_s=arguments.duration,
                        uav_speed=vel,
                        shared_qtables=shared_qtables,
                        shared_central_agent=shared_central,
                        episode_index=n_train + k,
                        eval_mode=True,
                        eps_decay=eps_decay,
                    )
                    eval_metrics.append(snap)
                    sim.close()

                covs.append(float(np.mean([m["mean_coverage_percent"] for m in eval_metrics])))
                pdrs.append(float(np.mean([m["pdr_percent"] for m in eval_metrics])))
                dels.append(float(np.mean([m["e2e_delay_ms"] for m in eval_metrics])))
                engs.append(float(np.mean([m["mean_uav_energy_kj"] for m in eval_metrics])))
                hops.append(float(np.mean([m["average_hops"] for m in eval_metrics])))

            def _ci(vals):
                arr = np.array(vals, dtype=np.float64)
                return float(arr.mean()), float(1.96 * arr.std(ddof=0) / max(np.sqrt(len(arr)), 1.0))

            c_m, c_ci = _ci(covs)
            p_m, p_ci = _ci(pdrs)
            d_m, d_ci = _ci(dels)
            e_m, e_ci = _ci(engs)
            h_m, h_ci = _ci(hops)
            row = {
                "mobility": mob,
                "uav_speed_mps": vel,
                "coverage_mean": c_m, "coverage_ci95": c_ci,
                "pdr_mean": p_m, "pdr_ci95": p_ci,
                "delay_ms_mean": d_m, "delay_ms_ci95": d_ci,
                "uav_energy_kj_mean": e_m, "uav_energy_kj_ci95": e_ci,
                "hops_mean": h_m, "hops_ci95": h_ci,
            }
            summary_rows.append(row)
            print(
                f"{mob:<24} v={vel:4.1f} | cov={c_m:5.1f}±{c_ci:4.1f}% | "
                f"pdr={p_m:5.1f}±{p_ci:4.1f}% | del={d_m:6.2f}±{d_ci:4.2f}ms | "
                f"E={e_m:5.2f}±{e_ci:4.2f}kJ | hops={h_m:.2f}"
            )

    if arguments.output:
        out_file = Path(arguments.output)
        out_file.parent.mkdir(parents=True, exist_ok=True)
        out_file.write_text(json.dumps({"results": summary_rows}, indent=2), encoding="utf-8")
        print(f"Saved sweep summary to {arguments.output}")


def compile_scene_file(arguments):
    from scene.compiler import compile_scene
    from scene.models import SceneModel
    scene = SceneModel.model_validate_json(Path(arguments.input).read_text(encoding="utf-8"))
    print(compile_scene(scene, arguments.output))


def import_osm(arguments):
    from scene.compiler import compile_scene
    from scene.models import GeoBounds
    from scene.osm_importer import fetch_osm_scene
    bounds = GeoBounds(south=arguments.south, west=arguments.west,
                       north=arguments.north, east=arguments.east)
    scene = fetch_osm_scene(bounds, arguments.name)
    compile_scene(scene, arguments.output)
    print(json.dumps(scene.model_dump(), indent=2))


def parser():
    root = argparse.ArgumentParser(prog="uavnetsim")
    commands = root.add_subparsers(dest="command", required=True)

    run = commands.add_parser("run")
    run.add_argument("--nodes", type=int, default=10)
    run.add_argument("--duration", type=float, default=20)
    run.add_argument("--seed", type=int, default=2025)
    run.add_argument("--routing", default="Greedy",
                     choices=["Greedy", "DSDV", "GRAD", "OPAR", "QRouting", "QFANET", "QGeo", "QMR", "Baseline_DRL", "RLFR", "TRUAV"])
    run.add_argument("--mac", default="CSMA_CA")
    run.add_argument("--mobility", default="GaussMarkov3D")
    run.add_argument("--vanet", action="store_true", help="Enable TRUAV 200-vehicle urban VANET & 4-RSU ground layer")
    run.add_argument("--uav-speed", type=float, default=config.UAV_SPEED)
    run.add_argument("--samples", type=int, default=100000)
    run.add_argument("--episodes", type=int, default=1, help="Number of training episodes (persists RL Q-tables)")
    run.add_argument("--eval-episodes", type=int, default=0, help="Number of greedy eval episodes at eps=0.05")
    run.add_argument("--paper-params", action="store_true", help="Use Table I TRUAV hyperparameters (lr=0.1, w_beta=0.25, road-grid)")
    run.add_argument("--vehicle-dist", default="clustered", choices=["clustered", "uniform"], help="Ground vehicle distribution")
    run.add_argument("--road-grid", action="store_true", help="Constrain ground vehicles to 5x5 km arterial road grid")
    run.add_argument("--no-strict-local", action="store_true", help="Allow 1600 m sensing & global neighbor coords instead of strict 500 m + beacons")
    run.add_argument("--save-qtable", default=None, help="Save learned TRUAV Q-tables (.npz)")
    run.add_argument("--load-qtable", default=None, help="Load pre-trained TRUAV Q-tables (.npz)")
    run.add_argument("--output", default=None, help="Export full metrics & step reward logs as JSON")
    run.set_defaults(handler=run_simulation)

    sweep = commands.add_parser("truav-sweep", help="Multi-seed multi-baseline TRUAV comparison sweep")
    sweep.add_argument("--nodes", type=int, default=5)
    sweep.add_argument("--duration", type=float, default=20)
    sweep.add_argument("--seed", type=int, default=2025)
    sweep.add_argument("--seeds", type=int, default=3)
    sweep.add_argument("--train-episodes", type=int, default=10)
    sweep.add_argument("--eval-episodes", type=int, default=3)
    sweep.add_argument("--velocities", type=float, nargs="+", default=[5.0, 15.0, 25.0])
    sweep.add_argument("--schemes", nargs="+", default=[
        "TruavTrajectory",
        "CentralizedRLTrajectory",
        "GreedyDensityTrajectory",
        "StaticPlacementTrajectory",
        "ZhouPatrolTrajectory",
    ])
    sweep.add_argument("--paper-params", action="store_true")
    sweep.add_argument("--vehicle-dist", default="clustered", choices=["clustered", "uniform"])
    sweep.add_argument("--road-grid", action="store_true")
    sweep.add_argument("--no-strict-local", action="store_true")
    sweep.add_argument("--vanet", action="store_true", default=True)
    sweep.add_argument("--routing", default="TRUAV")
    sweep.add_argument("--output", default=None)
    sweep.set_defaults(handler=run_truav_sweep)

    serve = commands.add_parser("serve")
    serve.add_argument("--host", default="127.0.0.1")
    serve.add_argument("--port", type=int, default=8000)
    serve.set_defaults(handler=lambda args: __import__("uvicorn").run("api.app:app", host=args.host, port=args.port))

    compile_command = commands.add_parser("compile-scene")
    compile_command.add_argument("input")
    compile_command.add_argument("--output", default="artifacts/scene")
    compile_command.set_defaults(handler=compile_scene_file)

    osm = commands.add_parser("import-osm")
    osm.add_argument("--south", type=float, required=True)
    osm.add_argument("--west", type=float, required=True)
    osm.add_argument("--north", type=float, required=True)
    osm.add_argument("--east", type=float, required=True)
    osm.add_argument("--name", default="OSM Scene")
    osm.add_argument("--output", default="artifacts/scene")
    osm.set_defaults(handler=import_osm)
    return root


def main():
    arguments = parser().parse_args()
    arguments.handler(arguments)


if __name__ == "__main__":
    main()
