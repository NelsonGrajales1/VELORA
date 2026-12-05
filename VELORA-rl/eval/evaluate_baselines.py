"""Evaluacion de las lineas base del Bloque D.

Ejecuta episodios con la politica aleatoria y con el seguidor de pared,
guarda los resultados por episodio en `logs/baseline_results.csv`, un
resumen en `logs/baseline_summary.csv` y una grafica de trayectoria en
`logs/block_d_trajectory.png`.

Uso:
    python -m eval.evaluate_baselines
    python -m eval.evaluate_baselines --wall-episodes 100 --workers 8
    python -m eval.evaluate_baselines --rows 3 --cols 3 --wall-episodes 20
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import Any

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

try:
    from sim.maze_env import MazeEnv
    from .policies import RandomPolicy, WallFollower
except ImportError:  # ejecucion directa: python eval/evaluate_baselines.py
    import sys

    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from sim.maze_env import MazeEnv
    from eval.policies import RandomPolicy, WallFollower

ROOT_DIR = Path(__file__).resolve().parents[1]
LOGS_DIR = ROOT_DIR / "logs"


def _make_policy(name: str, episode_seed: int):
    if name == "random":
        return RandomPolicy(seed=episode_seed)
    if name == "wall_follower":
        return WallFollower()
    raise ValueError(f"Politica desconocida: {name!r}")


def run_chunk(
    policy_name: str,
    seeds: list[int],
    split: str,
    rows: int,
    cols: int,
    max_steps: int | None,
) -> list[dict[str, Any]]:
    """Ejecuta un lote de episodios en un proceso con su propio PyBullet."""
    env = MazeEnv(split=split, rows=rows, cols=cols, max_steps=max_steps)
    results: list[dict[str, Any]] = []
    try:
        for episode_seed in seeds:
            policy = _make_policy(policy_name, episode_seed)
            if hasattr(policy, "reset"):
                policy.reset()
            obs, info = env.reset(options={"maze_seed": episode_seed})
            total_reward = 0.0
            chunks = [info["pose"][:2].copy()]
            terminated = truncated = False
            while not (terminated or truncated):
                obs, reward, terminated, truncated, info = env.step(policy.act(env))
                total_reward += float(reward)
                if len(chunks) < 4000:
                    chunks.append(info["pose"][:2].copy())
            results.append(
                {
                    "policy": policy_name,
                    "split": split,
                    "rows": rows,
                    "cols": cols,
                    "episode": len(results),
                    "maze_seed": episode_seed,
                    "success": int(info["is_success"]),
                    "collision": int(info["is_collision"]),
                    "truncated": int(truncated and not info["is_success"]),
                    "steps": int(info["steps"]),
                    "sim_seconds": info["steps"] * env.dt,
                    "total_reward": total_reward,
                    "final_distance": float(info["distance_to_goal"]),
                    "maze_loops": int(env.maze.loops_opened) if env.maze else -1,
                    "poses": chunks,
                }
            )
    finally:
        env.close()
    return results


def _chunk_seeds(seeds: list[int], workers: int) -> list[list[int]]:
    workers = max(1, min(workers, len(seeds)))
    size = math.ceil(len(seeds) / workers)
    return [seeds[index : index + size] for index in range(0, len(seeds), size)]


def run_policy(
    policy_name: str,
    seeds: list[int],
    split: str,
    rows: int,
    cols: int,
    max_steps: int | None,
    workers: int,
) -> list[dict[str, Any]]:
    chunks = _chunk_seeds(seeds, workers)
    results: list[dict[str, Any]] = []
    if len(chunks) == 1:
        return run_chunk(policy_name, chunks[0], split, rows, cols, max_steps)
    with ProcessPoolExecutor(max_workers=len(chunks)) as executor:
        futures = [
            executor.submit(
                run_chunk, policy_name, chunk, split, rows, cols, max_steps
            )
            for chunk in chunks
        ]
        for future in futures:
            results.extend(future.result())
    for index, result in enumerate(sorted(results, key=lambda item: item["maze_seed"])):
        result["episode"] = index
    return results


def summarize(results: list[dict[str, Any]]) -> list[dict[str, Any]]:
    groups: dict[str, list[dict[str, Any]]] = {}
    for result in results:
        groups.setdefault(result["policy"], []).append(result)
    summary: list[dict[str, Any]] = []
    for policy, items in sorted(groups.items()):
        episodes = len(items)
        summary.append(
            {
                "policy": policy,
                "episodes": episodes,
                "success_rate": sum(item["success"] for item in items) / episodes,
                "collision_rate": sum(item["collision"] for item in items) / episodes,
                "timeout_rate": sum(item["truncated"] for item in items) / episodes,
                "avg_steps": sum(item["steps"] for item in items) / episodes,
                "avg_sim_seconds": sum(item["sim_seconds"] for item in items) / episodes,
                "avg_reward": sum(item["total_reward"] for item in items) / episodes,
                "avg_final_distance": sum(
                    item["final_distance"] for item in items
                )
                / episodes,
            }
        )
    return summary


def write_csv(path: Path, results: list[dict[str, Any]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fields = [
        "policy",
        "split",
        "rows",
        "cols",
        "episode",
        "maze_seed",
        "success",
        "collision",
        "truncated",
        "steps",
        "sim_seconds",
        "total_reward",
        "final_distance",
        "maze_loops",
    ]
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        for result in sorted(results, key=lambda item: (item["policy"], item["episode"])):
            writer.writerow({field: result[field] for field in fields})


def write_summary_csv(path: Path, summary: list[dict[str, Any]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fields = [
        "policy",
        "episodes",
        "success_rate",
        "collision_rate",
        "timeout_rate",
        "avg_steps",
        "avg_sim_seconds",
        "avg_reward",
        "avg_final_distance",
    ]
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        for row in summary:
            writer.writerow(
                {
                    **row,
                    "success_rate": f"{row['success_rate']:.4f}",
                    "collision_rate": f"{row['collision_rate']:.4f}",
                    "timeout_rate": f"{row['timeout_rate']:.4f}",
                    "avg_steps": f"{row['avg_steps']:.2f}",
                    "avg_sim_seconds": f"{row['avg_sim_seconds']:.2f}",
                    "avg_reward": f"{row['avg_reward']:.2f}",
                    "avg_final_distance": f"{row['avg_final_distance']:.4f}",
                }
            )


def draw_maze(ax, maze) -> None:
    size = maze.cell_size
    for x, y, length, horizontal in maze.wall_segments(0.0):
        half = length / 2
        xs = [x - half, x + half] if horizontal else [x, x]
        ys = [y, y] if horizontal else [y - half, y + half]
        ax.plot(xs, ys, color="#333333", linewidth=3.0, solid_capstyle="butt")
    ax.set_aspect("equal")
    ax.set_xlim(-0.05, maze.cols * size + 0.05)
    ax.set_ylim(-0.05, maze.rows * size + 0.05)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")


def plot_trajectory(
    path: Path,
    policy_name: str,
    rows: int,
    cols: int,
    episode_seed: int,
    max_steps: int | None,
    split: str = "val",
) -> dict[str, Any]:
    env = MazeEnv(split=split, rows=rows, cols=cols, max_steps=max_steps)
    policy = _make_policy(policy_name, episode_seed)
    if hasattr(policy, "reset"):
        policy.reset()
    obs, info = env.reset(options={"maze_seed": episode_seed})
    poses = [info["pose"][:2].copy()]
    rewards = 0.0
    terminated = truncated = False
    while not (terminated or truncated):
        obs, reward, terminated, truncated, info = env.step(policy.act(env))
        rewards += float(reward)
        poses.append(info["pose"][:2].copy())
    maze = env.maze
    start = maze.cell_center(*maze.start) if maze else (0.0, 0.0)
    goal = maze.cell_center(*maze.goal) if maze else (0.0, 0.0)

    fig, ax = plt.subplots(figsize=(6.4, 6.4))
    if maze is not None:
        draw_maze(ax, maze)
    data = np.asarray(poses)
    ax.plot(data[:, 0], data[:, 1], color="#1f77b4", linewidth=2.0, label="trayectoria")
    ax.scatter(*start, color="#2ca02c", s=90, marker="o", label="inicio", zorder=5)
    ax.scatter(*goal, color="#d62728", s=120, marker="*", label="meta", zorder=5)
    ax.annotate(
        "inicio",
        start,
        textcoords="offset points",
        xytext=(6, 6),
        fontsize=9,
        color="#2ca02c",
    )
    ax.annotate(
        "meta",
        goal,
        textcoords="offset points",
        xytext=(6, 6),
        fontsize=9,
        color="#d62728",
    )
    status = "exito" if info["is_success"] else (
        "colision" if info["is_collision"] else "timeout"
    )
    ax.set_title(
        f"Seguidor de pared - semilla {episode_seed} ({status}, "
        f"{info['steps']} pasos)"
    )
    ax.legend(loc="upper right", fontsize=9)
    ax.grid(True, alpha=0.2)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)

    result = {
        "policy": policy_name,
        "episode_seed": episode_seed,
        "success": bool(info["is_success"]),
        "collision": bool(info["is_collision"]),
        "truncated": bool(truncated and not info["is_success"]),
        "steps": int(info["steps"]),
        "total_reward": rewards,
        "final_distance": float(info["distance_to_goal"]),
    }
    env.close()
    return result


def default_seeds(split: str, count: int, start: int | None = None) -> list[int]:
    if start is not None:
        return list(range(start, start + count))
    if split == "val":
        return list(range(10000, 10000 + count))
    if split == "test":
        return list(range(20000, 20000 + count))
    return list(range(0, count))


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Lineas base del Bloque D")
    parser.add_argument("--random-episodes", type=int, default=50)
    parser.add_argument("--wall-episodes", type=int, default=100)
    parser.add_argument("--rows", type=int, default=5)
    parser.add_argument("--cols", type=int, default=5)
    parser.add_argument("--split", choices=("train", "val", "test"), default="val")
    parser.add_argument("--max-steps", type=int, default=None)
    parser.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) // 2))
    parser.add_argument(
        "--results",
        type=Path,
        default=LOGS_DIR / "baseline_results.csv",
    )
    parser.add_argument(
        "--summary",
        type=Path,
        default=LOGS_DIR / "baseline_summary.csv",
    )
    parser.add_argument(
        "--trajectory",
        type=Path,
        default=LOGS_DIR / "block_d_trajectory.png",
    )
    parser.add_argument("--trajectory-seed", type=int, default=None)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.rows < 2 or args.cols < 2:
        raise ValueError("El laberinto debe tener al menos 2x2 celdas")

    started = time.perf_counter()
    random_seeds = default_seeds(args.split, args.random_episodes)
    wall_seeds = default_seeds(args.split, args.wall_episodes)

    print(
        f"Politica aleatoria: {len(random_seeds)} episodios "
        f"({args.rows}x{args.cols}, {args.workers} workers)..."
    )
    random_results = run_policy(
        "random",
        random_seeds,
        args.split,
        args.rows,
        args.cols,
        args.max_steps,
        args.workers,
    )
    print(
        f"Seguidor de pared: {len(wall_seeds)} episodios "
        f"({args.rows}x{args.cols}, split={args.split})..."
    )
    wall_results = run_policy(
        "wall_follower",
        wall_seeds,
        args.split,
        args.rows,
        args.cols,
        args.max_steps,
        args.workers,
    )

    all_results = random_results + wall_results
    summary = summarize(all_results)
    write_csv(args.results, all_results)
    write_summary_csv(args.summary, summary)

    print("\nResumen:")
    for row in summary:
        print(
            f"  {row['policy']:>14s}: "
            f"exito={row['success_rate'] * 100:5.1f}%  "
            f"colision={row['collision_rate'] * 100:5.1f}%  "
            f"timeout={row['timeout_rate'] * 100:5.1f}%  "
            f"pasos={row['avg_steps']:6.1f}"
        )

    # Elige una trayectoria exitosa del seguidor de pared; si no hay,
    # usa el episodio que termino mas cerca de la meta.
    successful = [item for item in wall_results if item["success"]]
    if args.trajectory_seed is not None:
        trajectory_seed = args.trajectory_seed
    elif successful:
        trajectory_seed = successful[0]["maze_seed"]
    else:
        trajectory_seed = min(
            wall_results, key=lambda item: item["final_distance"]
        )["maze_seed"]
    trajectory_info = plot_trajectory(
        args.trajectory,
        "wall_follower",
        args.rows,
        args.cols,
        trajectory_seed,
        args.max_steps,
        args.split,
    )
    print(
        f"\nTrayectoria: semilla {trajectory_seed} "
        f"({trajectory_info['success'] and 'exito' or 'sin exito'}) "
        f"-> {args.trajectory}"
    )
    print(f"Resultados por episodio: {args.results}")
    print(f"Resumen: {args.summary}")
    print(f"Tiempo total: {time.perf_counter() - started:.1f} s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
