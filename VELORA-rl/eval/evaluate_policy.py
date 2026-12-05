"""Evaluacion de una politica PPO entrenada (Bloque E).

Carga el modelo `.zip` y las estadisticas de `VecNormalize`, corre N
episodios en un nivel fijo o en laberintos procedurales, guarda el
resultado por episodio, un resumen y cinco trayectorias para inspeccion
visual.

Es importante normalizar la observacion con las mismas estadisticas del
entrenamiento; de lo contrario la politica falla aunque el modelo cargue.

Uso:
    python -m eval.evaluate_policy --level 1 --episodes 100 \
        --model models/level1/ppo_level1_final.zip \
        --vecnormalize models/level1/ppo_level1_vecnormalize.pkl
    python -m eval.evaluate_policy --level 3 --episodes 50 \
        --model models/level3/ppo_level3_final.zip \
        --vecnormalize models/level3/ppo_level3_vecnormalize.pkl \
        --results logs/ppo_level3_results.csv --summary logs/ppo_level3_summary.csv
"""

from __future__ import annotations

import argparse
import csv
import time
from collections.abc import Callable
from pathlib import Path
from typing import Any

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

try:
    from sim.load_config import DEFAULT_ENV_CFG, load_yaml
    from sim.maze_env import MazeEnv
    from .evaluate_baselines import LOGS_DIR, draw_maze
except ImportError:  # ejecucion directa: python eval/evaluate_policy.py
    import sys

    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from sim.load_config import DEFAULT_ENV_CFG, load_yaml
    from sim.maze_env import MazeEnv
    from eval.evaluate_baselines import LOGS_DIR, draw_maze

ROOT_DIR = Path(__file__).resolve().parents[1]


def default_seeds(split: str, count: int, start: int | None = None) -> list[int]:
    first, last = load_yaml(DEFAULT_ENV_CFG)["seeds"][split]
    start = first if start is None else start
    if count < 1 or start < first or start + count - 1 > last:
        raise ValueError(f"Las semillas deben estar dentro de {split} [{first}, {last}]")
    return list(range(start, start + count))


def build_eval_normalizer(
    vecnormalize_path: Path,
    level: int | None,
    rows: int,
    cols: int,
    split: str,
) -> VecNormalize:
    """Carga VecNormalize con un entorno auxiliar para validar el espacio."""

    def _init() -> Monitor:
        env = (
            MazeEnv(level=level)
            if level is not None
            else MazeEnv(split=split, rows=rows, cols=cols)
        )
        return Monitor(env)

    venv = DummyVecEnv([_init])
    vec_normalize = VecNormalize.load(str(vecnormalize_path), venv)
    vec_normalize.training = False
    vec_normalize.norm_reward = False
    return vec_normalize


def run_episode(
    env: MazeEnv,
    predict: Callable[[np.ndarray], np.ndarray],
    maze_seed: int,
    split: str,
    on_reset: Callable[[dict], None] | None = None,
) -> dict[str, Any]:
    obs, info = env.reset(options={"maze_seed": maze_seed, "split": split})
    if on_reset is not None:
        on_reset(info)
    poses = [info["pose"][:2].copy()]
    total_reward = 0.0
    total_abs_rotation = 0.0
    max_abs_rotation = 0.0
    speed_sum = 0.0
    terminated = truncated = False
    while not (terminated or truncated):
        action = predict(obs)
        obs, reward, terminated, truncated, info = env.step(action)
        total_reward += float(reward)
        applied = np.asarray(info["applied_action"], dtype=float)
        rotation = abs(float(applied[1])) * env.dt
        total_abs_rotation += rotation
        max_abs_rotation = max(max_abs_rotation, rotation)
        speed_sum += abs(float(applied[0]))
        poses.append(info["pose"][:2].copy())
    steps = max(int(info["steps"]), 1)
    failure = ""
    if info["is_collision"]:
        row, col = env.cell_at(*poses[-1])
        exits = [direction for _, _, direction in env.maze.neighbors(row, col)]
        if len(exits) <= 1:
            failure = "collision_dead_end"
        elif len(exits) == 2 and exits[0] + exits[1] not in ("NS", "SN", "EW", "WE"):
            failure = "collision_corner"
        else:
            failure = "collision_wall"
    elif truncated:
        recent = np.asarray(poses[-100:])
        displacement = np.linalg.norm(recent[-1] - recent[0])
        travel = np.linalg.norm(np.diff(recent, axis=0), axis=1).sum()
        failure = (
            "timeout_oscillation"
            if displacement < env.cell_size / 4 and travel > env.cell_size
            else "timeout"
        )
    return {
        "episode_seed": int(maze_seed),
        "success": int(info["is_success"]),
        "collision": int(info["is_collision"]),
        "truncated": int(truncated and not info["is_success"]),
        "failure": failure,
        "steps": int(info["steps"]),
        "sim_seconds": steps * env.dt,
        "total_reward": total_reward,
        "final_distance": float(info["distance_to_goal"]),
        "total_abs_rotation": total_abs_rotation,
        "max_abs_rotation": max_abs_rotation,
        "mean_abs_speed": speed_sum / steps,
        "poses": poses,
        "maze": env.maze,
    }


def summarize(results: list[dict[str, Any]], model_path: Path) -> dict[str, Any]:
    episodes = max(len(results), 1)
    return {
        "model": str(model_path),
        "episodes": len(results),
        "success_rate": sum(item["success"] for item in results) / episodes,
        "collision_rate": sum(item["collision"] for item in results) / episodes,
        "timeout_rate": sum(item["truncated"] for item in results) / episodes,
        "avg_steps": sum(item["steps"] for item in results) / episodes,
        "avg_sim_seconds": sum(item["sim_seconds"] for item in results) / episodes,
        "avg_reward": sum(item["total_reward"] for item in results) / episodes,
        "avg_final_distance": sum(item["final_distance"] for item in results) / episodes,
        "avg_total_abs_rotation": sum(
            item["total_abs_rotation"] for item in results
        )
        / episodes,
        "avg_max_abs_rotation": sum(item["max_abs_rotation"] for item in results)
        / episodes,
        "avg_abs_speed": sum(item["mean_abs_speed"] for item in results) / episodes,
    }


def write_csv(path: Path, results: list[dict[str, Any]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fields = [
        "episode",
        "episode_seed",
        "level",
        "success",
        "collision",
        "truncated",
        "failure",
        "steps",
        "sim_seconds",
        "total_reward",
        "final_distance",
        "total_abs_rotation",
        "max_abs_rotation",
        "mean_abs_speed",
    ]
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        for index, result in enumerate(results):
            writer.writerow(
                {
                    "episode": index,
                    **{field: result[field] for field in fields if field != "episode"},
                }
            )


def write_summary_csv(path: Path, summary: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(summary))
        writer.writeheader()
        writer.writerow(
            {
                key: f"{value:.4f}" if isinstance(value, float) else value
                for key, value in summary.items()
            }
        )


def plot_trajectory(
    path: Path,
    maze,
    poses: list[np.ndarray],
    title: str,
    failed: bool,
) -> None:
    fig, ax = plt.subplots(figsize=(6.4, 6.4))
    draw_maze(ax, maze)
    data = np.asarray(poses)
    ax.plot(data[:, 0], data[:, 1], color="#1f77b4", linewidth=2.0, label="trayectoria")
    start = maze.cell_center(*maze.start)
    goal = maze.cell_center(*maze.goal)
    ax.scatter(*start, color="#2ca02c", s=90, marker="o", label="inicio", zorder=5)
    ax.scatter(*goal, color="#d62728", s=120, marker="*", label="meta", zorder=5)
    if failed:
        ax.scatter(*data[-1], color="#a61b1b", s=70, marker="x", label="fin", zorder=6)
    ax.set_title(title)
    ax.legend(loc="best", fontsize=9)
    ax.grid(True, alpha=0.2)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def plot_evaluation_trajectories(
    results: list[dict[str, Any]],
    filename_prefix: Path,
    title_prefix: str,
    worst: bool,
) -> list[Path]:
    paths = []
    selected = results[:5]
    if worst:
        failures = [result for result in results if not result["success"]]
        selected = sorted(failures, key=lambda result: result["final_distance"], reverse=True)[:10]
    for index, result in enumerate(selected, start=1):
        path = Path(f"{filename_prefix}_{index}.png")
        status = {
            "": "éxito",
            "collision_dead_end": "colisión en callejón",
            "collision_corner": "colisión en esquina",
            "collision_wall": "colisión con pared",
            "timeout_oscillation": "tiempo agotado con oscilaciones",
            "timeout": "tiempo agotado",
        }[result["failure"]]
        plot_trajectory(
            path,
            result["maze"],
            result["poses"],
            f"{title_prefix} - semilla {result['episode_seed']} "
            f"({status}, {result['steps']} pasos)",
            failed=not bool(result["success"]),
        )
        paths.append(path)
    return paths


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Evaluacion PPO del Bloque E")
    parser.add_argument("--level", type=int, choices=range(1, 6), default=None)
    parser.add_argument("--maze-size", type=int, help="tamaño de una cuadrícula procedural")
    parser.add_argument("--rows", type=int, default=3)
    parser.add_argument("--cols", type=int, default=3)
    parser.add_argument("--split", choices=("train", "val", "test"), default="val")
    parser.add_argument("--episodes", type=int, default=100)
    parser.add_argument("--seed-start", type=int, help="primera semilla dentro del conjunto elegido")
    parser.add_argument("--max-steps", type=int, default=None)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--model", type=Path)
    source.add_argument("--onnx", type=Path)
    source.add_argument("--navigator", action="store_true", help="exploración con LiDAR, odometría y memoria")
    parser.add_argument("--vecnormalize", type=Path)
    parser.add_argument("--norm-json", type=Path)
    parser.add_argument("--worst-trajectories", action="store_true")
    parser.add_argument("--compare-wall", type=Path, metavar="CSV")
    parser.add_argument("--device", type=str, default="cpu")
    parser.add_argument(
        "--results", type=Path, default=LOGS_DIR / "ppo_results.csv"
    )
    parser.add_argument(
        "--summary", type=Path, default=LOGS_DIR / "ppo_summary.csv"
    )
    parser.add_argument(
        "--trajectory-prefix",
        type=Path,
        default=LOGS_DIR / "block_e_trajectory",
    )
    parser.add_argument(
        "--deterministic",
        action=argparse.BooleanOptionalAction,
        default=True,
    )
    args = parser.parse_args()
    if args.model and (not args.vecnormalize or args.norm_json):
        parser.error("--model requiere --vecnormalize")
    if args.onnx and (not args.norm_json or args.vecnormalize or not args.deterministic):
        parser.error("--onnx requiere --norm-json y evaluación determinista")
    if args.navigator and (args.level not in (4, 5) or args.vecnormalize or args.norm_json):
        parser.error("--navigator requiere el nivel 4 o 5")
    if args.maze_size is not None and (args.level not in (4, 5) or args.maze_size < 2):
        parser.error("--maze-size requiere un nivel procedural (4 o 5) y un tamaño de al menos 2")
    try:
        args.seeds = default_seeds(args.split, args.episodes, args.seed_start)
    except ValueError as error:
        parser.error(str(error))
    return args


def main() -> int:
    args = parse_args()
    started = time.perf_counter()
    vec_normalize = None
    if args.onnx:
        from export.policy_runner import PolicyRunner

        runner = PolicyRunner(args.onnx, args.norm_json)
        predict = runner.predict_observation
    elif not args.navigator:
        model = PPO.load(str(args.model), device=args.device)
        vec_normalize = build_eval_normalizer(
            args.vecnormalize, args.level, args.rows, args.cols, args.split
        )

        def predict(obs):
            return model.predict(vec_normalize.normalize_obs(obs), deterministic=args.deterministic)[0]

    model_path = args.model or args.onnx or Path("grid_navigator")
    env = (
        MazeEnv(level=args.level, max_steps=args.max_steps, maze_size=args.maze_size)
        if args.level is not None
        else MazeEnv(
            split=args.split,
            rows=args.rows,
            cols=args.cols,
            max_steps=args.max_steps,
        )
    )
    on_reset = None
    if args.navigator:
        from eval.grid_navigation import GridNavigator

        navigator = GridNavigator.for_environment(env, args.level)

        def on_reset(info):
            navigator.reset(info["odom_pose"], info["distance_to_goal"], info["angle_to_goal"])

        def predict(_obs):
            return navigator.act(env.latest_scan, env.odom_pose)

    results: list[dict[str, Any]] = []
    wall_results: list[dict[str, Any]] = []
    if args.compare_wall:
        from eval.policies import WallFollower

        wall = WallFollower()

        def follow_wall(_obs):
            return wall.act(env)

    try:
        for episode_seed in args.seeds:
            result = run_episode(
                env,
                predict,
                episode_seed,
                args.split,
                on_reset=on_reset,
            )
            result["level"] = args.level if args.level is not None else -1
            results.append(result)
            if args.compare_wall:
                wall.reset()
                wall_results.append(run_episode(env, follow_wall, episode_seed, args.split))
        summary = summarize(results, model_path)
        write_csv(args.results, results)
        write_summary_csv(args.summary, summary)
    finally:
        env.close()
        if vec_normalize is not None:
            vec_normalize.close()

    if args.compare_wall:
        args.compare_wall.parent.mkdir(parents=True, exist_ok=True)
        fields = ["policy", "episodes", "success_rate", "collision_rate", "timeout_rate",
                  "avg_steps", "avg_sim_seconds", "avg_reward", "avg_final_distance"]
        with args.compare_wall.open("w", encoding="utf-8", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=fields, extrasaction="ignore")
            writer.writeheader()
            policy = "grid_navigator" if args.navigator else "onnx" if args.onnx else "ppo"
            writer.writerow({**summary, "policy": policy})
            writer.writerow({**summarize(wall_results, Path("wall_follower")), "policy": "wall_follower"})

    title = f"Laberinto {args.maze_size}×{args.maze_size}" if args.maze_size else (
        f"Nivel {args.level}" if args.level is not None else "PPO"
    )
    paths = plot_evaluation_trajectories(
        results,
        args.trajectory_prefix,
        title,
        args.worst_trajectories,
    )

    print(
        f"Politica: {model_path}\n"
        f"Episodios: {summary['episodes']}  "
        f"exito={summary['success_rate'] * 100:.1f}%  "
        f"colision={summary['collision_rate'] * 100:.1f}%  "
        f"timeout={summary['timeout_rate'] * 100:.1f}%  "
        f"pasos={summary['avg_steps']:.1f}\n"
        f"Rotacion media total: {summary['avg_total_abs_rotation']:.1f} rad  "
        f"(max {summary['avg_max_abs_rotation']:.2f} rad)\n"
        f"Resultados: {args.results}\nResumen: {args.summary}"
    )
    print("Trayectorias:")
    for path in paths:
        print(f"  {path}")
    print(f"Tiempo total: {time.perf_counter() - started:.1f} s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
