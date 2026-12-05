"""Evalua un modelo PPO guardado e imprime metricas y la trayectoria."""

from __future__ import annotations

import argparse
import numpy as np

from sim.maze_env import MazeEnv

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True)
    ap.add_argument("--vecnorm", required=True)
    ap.add_argument("--level", type=int, default=1)
    ap.add_argument("--episodes", type=int, default=10)
    ap.add_argument("--seed", type=int, default=12345)
    ap.add_argument("--split", choices=("val", "test"), default="test")
    ap.add_argument("--trace", action="store_true")
    args = ap.parse_args()

    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

    def make():
        return MazeEnv(level=args.level, seed=args.seed, randomize=False, split=args.split)

    venv = VecNormalize.load(args.vecnorm, DummyVecEnv([make]))
    venv.training = False
    venv.norm_reward = False
    model = PPO.load(args.model, env=venv, device="cpu")

    successes = 0
    collisions = 0
    steps_list = []
    for ep in range(args.episodes):
        obs = venv.reset()
        done = False
        total_r = 0.0
        raw_env = venv
        while isinstance(raw_env, VecNormalize):
            raw_env = raw_env.venv
        env0 = raw_env.envs[0]
        while not done:
            actions, _ = model.predict(obs, deterministic=True)
            obs, rewards, dones, infos = venv.step(actions)
            total_r += float(rewards[0])
            if args.trace and (env0._steps % 10 == 0):
                x, y, yaw = env0.pose
                d, a = env0._goal_vector(env0.pose)
                print(
                    f"  step={env0._steps:3d} act=({actions[0][0]:+.2f},{actions[0][1]:+.2f}) "
                    f"v={env0.v:+.2f} w={env0.w:+.2f} pose=({x:.2f},{y:.2f},{yaw:+.2f}) "
                    f"d={d:.2f} minlidar={np.min(env0.lidar.scan(env0.pose)[0]):.2f}"
                )
            if bool(dones[0]):
                info = infos[0]
                done = True
                successes += int(info.get("success", False))
                collisions += int(info.get("collision", False))
                steps_list.append(int(info.get("steps", 0)))
                print(
                    f"ep {ep}: success={info.get('success')} collision={info.get('collision')} "
                    f"timeout={info.get('timeout')} steps={info.get('steps')} ret={total_r:.1f} "
                    f"min_lidar={info.get('min_lidar'):.3f}"
                )
    print(
        f"\nRESULT level={args.level}: success={successes}/{args.episodes} "
        f"collisions={collisions} mean_steps={np.mean(steps_list):.1f}"
    )
    venv.close()


if __name__ == "__main__":
    main()
