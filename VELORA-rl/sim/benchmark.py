"""Mide pasos/segundo del entorno en modo DIRECT (documento 03, C8)."""

from __future__ import annotations

import argparse
import time

from sim.maze_env import MazeEnv


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--level", type=int, default=1)
    ap.add_argument("--steps", type=int, default=2000)
    args = ap.parse_args()

    env = MazeEnv(level=args.level, seed=0)
    env.reset()
    t0 = time.perf_counter()
    episodes = 0
    for _ in range(args.steps):
        _, _, term, trunc, _ = env.step(env.action_space.sample())
        if term or trunc:
            episodes += 1
            env.reset()
    dt = time.perf_counter() - t0
    print(f"{args.steps} pasos en {dt:.2f}s -> {args.steps / dt:.0f} pasos/s (level {args.level})")
    print(f"episodios: {episodes}")
    env.close()


if __name__ == "__main__":
    main()
