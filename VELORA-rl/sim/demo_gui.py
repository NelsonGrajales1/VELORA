"""Visualiza la navegación en PyBullet con seguidor de pared, PPO o LiDAR y odometría."""

import argparse
import math
import time

import pybullet as p

from eval.policies import WallFollower
from sim.maze_env import MazeEnv


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--level", type=int, choices=range(1, 6), default=1)
    parser.add_argument("--episodes", type=int, default=3)
    parser.add_argument("--debug-rays", action="store_true")
    parser.add_argument("--model")
    parser.add_argument("--vecnormalize")
    parser.add_argument("--navigator", action="store_true", help="exploración con LiDAR y odometría")
    parser.add_argument("--speed", type=float, default=1.0, help="velocidad de reproducción")
    args = parser.parse_args()
    if bool(args.model) != bool(args.vecnormalize):
        parser.error("--model y --vecnormalize se requieren juntos")
    if args.navigator and (args.model or args.level not in (4, 5)):
        parser.error("--navigator requiere el nivel 4 o 5 y no utiliza un modelo PPO")
    if args.episodes < 1:
        parser.error("--episodes debe ser positivo")
    if not math.isfinite(args.speed) or args.speed <= 0:
        parser.error("--speed debe ser finito y positivo")

    normalizer = None
    if args.model:
        from pathlib import Path

        from stable_baselines3 import PPO

        from eval.evaluate_policy import build_eval_normalizer

        model = PPO.load(args.model, device="cpu")
        normalizer = build_eval_normalizer(Path(args.vecnormalize), args.level, 3, 3, "val")

    policy = WallFollower()
    env = MazeEnv(level=args.level, gui=True, randomize=False, debug_rays=args.debug_rays, split="val")
    try:
        navigator = None
        if args.navigator:
            from eval.grid_navigation import GridNavigator

            navigator = GridNavigator.for_environment(env, args.level)
        for episode in range(args.episodes):
            obs, info = env.reset(seed=episode)
            if navigator is not None:
                navigator.reset(info["odom_pose"], info["distance_to_goal"], info["angle_to_goal"])
            else:
                policy.reset()
            while p.isConnected(env.physics_client):
                started = time.perf_counter()
                if navigator is not None:
                    action = navigator.act(env.latest_scan, env.odom_pose)
                elif normalizer is None:
                    action = policy.act(env)
                else:
                    action, _ = model.predict(normalizer.normalize_obs(obs), deterministic=True)
                obs, _, terminated, truncated, info = env.step(action)
                if terminated or truncated:
                    print(f"Episodio {episode + 1} | meta={info['success']} | "
                          f"colisión={info['collision']} | pasos={info['steps']}")
                    break
                time.sleep(max(0, env.dt / args.speed - (time.perf_counter() - started)))
            if not p.isConnected(env.physics_client):
                break
    except p.error:
        if p.isConnected(env.physics_client):
            raise
    finally:
        env.close()
        if normalizer is not None:
            normalizer.close()


if __name__ == "__main__":
    main()
