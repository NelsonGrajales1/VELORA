"""Politica aleatoria (linea base D1): mide exito/colisiones en N episodios."""

from __future__ import annotations

import argparse

import numpy as np

from sim.maze_env import MazeEnv


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--level", type=int, default=1)
    ap.add_argument("--episodes", type=int, default=100)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--std", type=float, default=1.0, help="desviacion de las acciones aleatorias")
    args = ap.parse_args()

    env = MazeEnv(level=args.level, seed=args.seed, randomize=True)
    rng = np.random.default_rng(args.seed)
    successes = collisions = timeouts = 0
    steps = []
    for _ in range(args.episodes):
        env.reset()
        done = False
        while not done:
            action = np.clip(rng.normal(0.0, args.std, size=2), -1.0, 1.0).astype(np.float32)
            _, _, term, trunc, info = env.step(action)
            done = term or trunc
        successes += int(info["success"])
        collisions += int(info["collision"])
        timeouts += int(info["timeout"])
        steps.append(info["steps"])
    env.close()
    print(
        f"level={args.level} episodes={args.episodes} std={args.std} success={successes} "
        f"({100.0 * successes / args.episodes:.0f}%) collisions={collisions} "
        f"timeouts={timeouts} mean_steps={np.mean(steps):.1f}"
    )


if __name__ == "__main__":
    main()
