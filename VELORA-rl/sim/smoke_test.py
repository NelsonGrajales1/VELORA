"""Prueba rapida del entorno: formas, LiDAR, colisiones y velocidad."""

from __future__ import annotations

import argparse
import time

import numpy as np

from sim.maze_env import MazeEnv


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--level", type=int, default=1)
    ap.add_argument("--steps", type=int, default=300)
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--debug-rays", action="store_true")
    args = ap.parse_args()

    env = MazeEnv(level=args.level, gui=args.gui, debug_rays=args.debug_rays, seed=0)
    obs, info = env.reset()
    print("obs shape:", obs.shape, "obs range:", float(obs.min()), float(obs.max()))
    print("maze:", env.maze.rows, "x", env.maze.cols, "start", env.maze.start, "goal", env.maze.goal)
    print("reset info:", info)

    t0 = time.perf_counter()
    n = 0
    ep_success = 0
    for i in range(args.steps):
        action = env.action_space.sample()
        obs, reward, terminated, truncated, info = env.step(action)
        n += 1
        if terminated or truncated:
            ep_success += int(info["success"])
            if i % 20 == 0:
                print(
                    f"ep {i}: success={info['success']} collision={info['collision']} "
                    f"timeout={info['timeout']} steps={info['steps']} d={info['distance']:.2f} "
                    f"min_lidar={info['min_lidar']:.2f}"
                )
            obs, info = env.reset()
    dt = time.perf_counter() - t0
    print(f"\n{n} pasos en {dt:.1f}s -> {n / dt:.0f} pasos/s")
    print("episodios con exito:", ep_success)
    print("ultima obs shape:", obs.shape, "reward:", round(float(reward), 3))
    env.close()


if __name__ == "__main__":
    main()
