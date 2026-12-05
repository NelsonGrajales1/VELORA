"""Entrenamiento PPO del navegador LiDAR (Stable-Baselines3, CPU).

Uso tipico (entorno conda `maze`):
    python -m train.train_ppo --level 1 --timesteps 300000

Checkpoints, mejor modelo y estadisticas VecNormalize quedan en
`models/<run_name>/`; curvas en `logs/<run_name>/` (TensorBoard).
"""

from __future__ import annotations

import argparse
import functools
import json
import math
from datetime import datetime
from pathlib import Path

import numpy as np

from sim.load_config import load_robot_config, load_yaml
from sim.maze_env import MazeEnv

ROOT = Path(__file__).resolve().parents[1]
TRAIN_CFG = ROOT / "configs" / "train_ppo.yaml"


def make_env(
    rank: int = 0,
    seed: int = 0,
    level: int = 1,
    randomize: bool = True,
    split: str = "train",
    front_clearance_penalty: float = 0.0,
    maze_size: int | None = None,
    dead_end_start_prob: float = 0.0,
):
    """Devuelve un callable picklable para SubprocVecEnv (Windows spawn)."""
    return functools.partial(
        MazeEnv, level=level, seed=seed + rank, randomize=randomize, split=split,
        front_clearance_penalty=front_clearance_penalty,
        maze_size=maze_size,
        dead_end_start_prob=dead_end_start_prob,
    )


def linear_schedule(initial: float):
    def func(progress_remaining: float) -> float:
        return float(initial) * float(progress_remaining)

    return func


def main():
    ap = argparse.ArgumentParser(description="Entrena PPO en laberintos con LiDAR")
    ap.add_argument("--level", type=int, default=1, help="nivel del curriculum (env.yaml)")
    ap.add_argument("--curriculum", action="store_true", help="avanza de nivel con al menos 80 % en validación")
    ap.add_argument("--maze-size", type=int, help="tamaño de un laberinto procedural para una etapa fija")
    ap.add_argument(
        "--dead-end-start-prob", type=float, default=0.0,
        help="fracción de episodios de entrenamiento que pueden empezar dentro de un callejón",
    )
    ap.add_argument("--timesteps", type=int, default=None)
    ap.add_argument("--n-envs", type=int, default=None)
    ap.add_argument("--seed", type=int, default=None)
    ap.add_argument("--run-name", type=str, default=None)
    ap.add_argument("--no-randomize", action="store_true", help="desactiva domain randomization")
    ap.add_argument("--resume-model", type=str, default=None, help="checkpoint .zip para reanudar")
    ap.add_argument("--resume-vecnorm", type=str, default=None, help="VecNormalize .pkl para reanudar")
    ap.add_argument("--device", type=str, default="cpu")
    ap.add_argument(
        "--front-clearance-penalty", type=float, default=0.0,
        help="penaliza el avance rápido cerca de paredes frontales durante el entrenamiento",
    )
    args = ap.parse_args()
    if bool(args.resume_model) != bool(args.resume_vecnorm):
        ap.error("--resume-model y --resume-vecnorm se requieren juntos")
    if not math.isfinite(args.front_clearance_penalty) or args.front_clearance_penalty < 0:
        ap.error("--front-clearance-penalty debe ser finita y no negativa")

    from stable_baselines3 import PPO
    from stable_baselines3.common.callbacks import BaseCallback
    from stable_baselines3.common.vec_env import (
        DummyVecEnv,
        SubprocVecEnv,
        VecMonitor,
        VecNormalize,
        sync_envs_normalization,
    )

    cfg = load_yaml(TRAIN_CFG)
    env_cfg = load_yaml(ROOT / "configs" / "env.yaml")
    levels = sorted(env_cfg["curriculum"]["levels"])
    if args.level not in levels:
        ap.error(f"--level debe ser uno de {levels}")
    if not 0.0 <= args.dead_end_start_prob <= 1.0:
        ap.error("--dead-end-start-prob debe estar entre 0 y 1")
    if args.dead_end_start_prob and env_cfg["curriculum"]["levels"][args.level].get("kind", "maze") != "maze":
        ap.error("--dead-end-start-prob requiere un nivel procedural")
    if args.maze_size is not None and (
        args.curriculum or args.maze_size < 2
        or env_cfg["curriculum"]["levels"][args.level].get("kind", "maze") != "maze"
    ):
        ap.error("--maze-size requiere un nivel procedural fijo y un tamaño de al menos 2")
    val_start, val_end = env_cfg["seeds"]["val"]
    timesteps = int(args.timesteps or cfg["total_timesteps"])
    n_envs = int(args.n_envs or cfg["n_envs"])
    seed = int(args.seed if args.seed is not None else cfg["seed"])
    randomize = not args.no_randomize

    run_name = args.run_name or f"{datetime.now():%Y%m%d_%H%M}_level{args.level}_ppo"
    model_dir = ROOT / "models" / run_name
    log_dir = ROOT / "logs" / run_name
    model_dir.mkdir(parents=True, exist_ok=True)
    log_dir.mkdir(parents=True, exist_ok=True)
    (model_dir / "run_config.json").write_text(
        json.dumps(
            {"robot": load_robot_config(), "environment": env_cfg, "ppo": cfg, "options": vars(args)},
            indent=2,
        ),
        encoding="utf-8",
    )

    print(f"[train] run={run_name} level={args.level} n_envs={n_envs} timesteps={timesteps}")

    class EvalSaveCallback(BaseCallback):
        """Evalua la politica en laberintos deterministas y guarda el mejor modelo."""

        def __init__(self, eval_level: int):
            super().__init__(verbose=1)
            self.eval_level = eval_level
            self.eval_env = None
            self.best_success = -1.0
            self.best_collision = float("inf")
            self.good_evals = 0
            self._last_eval = 0
            self._last_ckpt = 0

        def _on_training_start(self) -> None:
            # Si se reanuda, no perder el primer eval/checkpoint por el offset.
            self._last_eval = self.num_timesteps
            self._last_ckpt = self.num_timesteps

        def _ensure_eval_env(self):
            if self.eval_env is None:
                venv = DummyVecEnv([
                    make_env(level=self.eval_level, randomize=False, split="val", maze_size=args.maze_size)
                ])
                venv = VecMonitor(venv)
                self.eval_env = VecNormalize(
                    venv, norm_obs=True, norm_reward=False, clip_obs=10.0, training=False
                )

        def _sync(self):
            sync_envs_normalization(self.training_env, self.eval_env)

        def _evaluate(self) -> tuple[float, float, float, float]:
            self._ensure_eval_env()
            self._sync()
            n = val_end - val_start + 1 if args.curriculum else int(cfg["eval_episodes"])
            self.eval_env.set_options({"maze_seed": val_start})
            obs = self.eval_env.reset()
            episodes = 0
            successes = 0
            collisions = 0
            steps = 0
            ret = 0.0
            ep_ret = 0.0
            while episodes < n:
                actions, _ = self.model.predict(obs, deterministic=True)
                obs, rewards, dones, infos = self.eval_env.step(actions)
                steps += 1
                ep_ret += float(rewards[0])
                if bool(dones[0]):
                    info = infos[0]
                    episodes += 1
                    successes += int(info.get("success", False))
                    collisions += int(info.get("collision", False))
                    ret += ep_ret
                    ep_ret = 0.0
                    if episodes < n:
                        self.eval_env.set_options({"maze_seed": val_start + episodes})
                        obs = self.eval_env.reset()
            return successes / max(episodes, 1), collisions / max(episodes, 1), ret / max(episodes, 1), steps / max(episodes, 1)

        def _on_step(self) -> bool:
            freq = int(cfg["eval_freq"])
            ckpt = int(cfg["checkpoint_freq"])
            if self.num_timesteps - self._last_ckpt >= ckpt:
                self._last_ckpt = self.num_timesteps
                self.model.save(str(model_dir / "last_model"))
                self.training_env.save(str(model_dir / "last_vecnormalize.pkl"))
                print(f"[ckpt] {self.num_timesteps} pasos -> {model_dir}")

            if self.num_timesteps - self._last_eval >= freq:
                self._last_eval = self.num_timesteps
                rate, collision_rate, mean_ret, mean_len = self._evaluate()
                self.logger.record("eval/success_rate", rate)
                self.logger.record("eval/collision_rate", collision_rate)
                self.logger.record("eval/mean_return", mean_ret)
                self.logger.record("eval/mean_steps", mean_len)
                print(
                    f"[eval] t={self.num_timesteps} success={rate:.2f} "
                    f"collision={collision_rate:.2f} ret={mean_ret:.1f} steps={mean_len:.0f}"
                )

                if (rate, -collision_rate) > (self.best_success, -self.best_collision):
                    self.best_success = rate
                    self.best_collision = collision_rate
                    self.model.save(str(model_dir / "best_model"))
                    self.training_env.save(str(model_dir / "best_vecnormalize.pkl"))
                    (model_dir / "best_score.txt").write_text(
                        f"success={rate:.3f} collision={collision_rate:.3f} "
                        f"timesteps={self.num_timesteps} level={self.eval_level}\n",
                        encoding="utf-8",
                    )
                    print("[eval] nuevo mejor modelo guardado")

                if args.curriculum:
                    next_index = levels.index(self.eval_level) + 1
                    if rate >= 0.80 and next_index < len(levels):
                        archive = model_dir / f"level{self.eval_level}"
                        archive.mkdir(exist_ok=True)
                        self.model.save(str(archive / "promoted_model"))
                        self.training_env.save(str(archive / "promoted_vecnormalize.pkl"))
                        self.eval_level = levels[next_index]
                        self.logger.record("curriculum/level", self.eval_level)
                        print(f"[curriculum] nivel {self.eval_level} desde el próximo episodio")
                        self.training_env.env_method("set_level", self.eval_level)
                        self.eval_env.close()
                        self.eval_env = None
                        self.best_success = -1.0
                        self.best_collision = float("inf")
                    elif rate >= 0.80:
                        print("[curriculum] último nivel validado")
                        return False
                    return True

                target = float(cfg["target_success"])
                if rate >= target:
                    self.good_evals += 1
                else:
                    self.good_evals = 0
                if self.good_evals >= int(cfg["patience"]):
                    print(f"[eval] objetivo alcanzado ({rate:.2f}); deteniendo entrenamiento")
                    return False
            return True

        def _on_training_end(self):
            if self.eval_env is not None:
                self.eval_env.close()

    venv = SubprocVecEnv(
        [
            make_env(
                i, seed, args.level, randomize,
                front_clearance_penalty=args.front_clearance_penalty, maze_size=args.maze_size,
                dead_end_start_prob=args.dead_end_start_prob,
            )
            for i in range(n_envs)
        ],
        start_method="spawn",
    )
    venv = VecMonitor(venv, info_keywords=("success", "collision", "timeout"))
    if args.resume_vecnorm:
        # VecNormalize.load espera el env SIN envolver (si no, se anidan wrappers).
        venv = VecNormalize.load(args.resume_vecnorm, venv)
        venv.training = True
        venv.norm_obs = True
        venv.norm_reward = True
        print(f"[train] estadisticas VecNormalize cargadas de {args.resume_vecnorm}")
    else:
        venv = VecNormalize(
            venv,
            norm_obs=True,
            norm_reward=True,
            clip_obs=10.0,
            clip_reward=10.0,
            gamma=float(cfg["gamma"]),
            epsilon=1e-8,
        )

    policy_kwargs = dict(net_arch=list(cfg["net_arch"]))
    if args.level == 1:
        policy_kwargs["log_std_init"] = float(cfg["level1_log_std"])
    ppo_kwargs = dict(
        n_steps=int(cfg["n_steps"]),
        batch_size=int(cfg["batch_size"]),
        n_epochs=int(cfg["n_epochs"]),
        gamma=float(cfg["gamma"]),
        gae_lambda=float(cfg["gae_lambda"]),
        clip_range=float(cfg["clip_range"]),
        ent_coef=float(cfg["ent_coef"]),
        learning_rate=linear_schedule(float(cfg["learning_rate"])),
        policy_kwargs=policy_kwargs,
        tensorboard_log=str(log_dir),
        verbose=1,
        seed=seed,
        device=args.device,
    )

    if args.resume_model:
        model = PPO.load(
            args.resume_model,
            env=venv,
            custom_objects={"learning_rate": linear_schedule(float(cfg["learning_rate"]))},
            tensorboard_log=str(log_dir),
            device=args.device,
        )
        print(f"[train] reanudado desde {args.resume_model}")
    else:
        model = PPO("MlpPolicy", venv, **ppo_kwargs)
        if args.level == 1:
            import torch

            with torch.no_grad():
                model.policy.action_net.bias[0] = float(cfg["level1_initial_forward"])
        print(model.policy)

    callback = EvalSaveCallback(args.level)
    try:
        model.learn(
            total_timesteps=timesteps,
            callback=callback,
            reset_num_timesteps=not bool(args.resume_model),
            progress_bar=False,
        )
    finally:
        model.save(str(model_dir / "final_model"))
        venv.save(str(model_dir / "final_vecnormalize.pkl"))
        venv.close()
        np.save(model_dir / "final_best_success.npy", np.array([callback.best_success]))
        (model_dir / "final_level.txt").write_text(f"{callback.eval_level}\n", encoding="utf-8")
        print(f"[train] terminado. modelos en {model_dir}")
        print(f"[train] tensorboard --logdir {ROOT / 'logs'}")


if __name__ == "__main__":
    main()
