"""Entorno minimo (sin PyBullet) para cargar VecNormalize desde un .pkl."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import yaml
from gymnasium import Env
from gymnasium import spaces

ROOT = Path(__file__).resolve().parents[1]


class DummyNavEnv(Env):
    """Cumple solo la interfaz de espacios que VecNormalize necesita."""

    def __init__(self, obs_dim: int = 293):
        self.observation_space = spaces.Box(-1.0, 1.0, shape=(obs_dim,), dtype=np.float32)
        self.action_space = spaces.Box(-1.0, 1.0, shape=(2,), dtype=np.float32)

    def reset(self, *, seed=None, options=None):
        return np.zeros(self.observation_space.shape, dtype=np.float32), {}

    def step(self, action):
        return (
            np.zeros(self.observation_space.shape, dtype=np.float32),
            0.0,
            False,
            False,
            {},
        )

    def close(self):
        pass


def make_dummy_vecenv():
    from stable_baselines3.common.vec_env import DummyVecEnv

    with open(ROOT / "configs" / "robot.yaml", "r", encoding="utf-8") as f:
        robot = yaml.safe_load(f)
    sectors = int(robot["lidar"]["sectors"])
    with open(ROOT / "configs" / "env.yaml", encoding="utf-8") as f:
        frames = int(yaml.safe_load(f)["lidar_env"]["stack_frames"])
    env = DummyNavEnv(obs_dim=sectors * frames + 5)
    return DummyVecEnv([lambda: env])
