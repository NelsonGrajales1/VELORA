"""Runner de inferencia para el robot (ONNX + normalizacion + preprocesamiento).

Este archivo y `sim/preprocess.py` deben ser identicos en simulacion y robot.
Uso en el bucle de control:

    runner = PolicyRunner("policy.onnx", "obs_norm.json")
    v, w = runner.act(distancias_lidar, distancia_meta_m, angulo_meta_rad)

El LiDAR se entrega en metros, index 0 = frente y sentido antihorario (igual
que en simulacion). La distancia a la meta se normaliza con la diagonal del
laberinto configurado (filas, columnas, celda).
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from sim.load_config import DEFAULT_ENV_CFG, DEFAULT_ROBOT_CFG, load_robot_config, load_yaml
from sim.preprocess import build_observation, lidar_to_bins


class PolicyRunner:
    def __init__(
        self,
        onnx_path,
        norm_json_path,
        robot_cfg_path=DEFAULT_ROBOT_CFG,
        env_cfg_path=DEFAULT_ENV_CFG,
        maze_rows: int = 8,
        maze_cols: int = 8,
        providers=None,
    ):
        import onnxruntime as ort

        self.robot = load_robot_config(robot_cfg_path)
        self.env_cfg = load_yaml(env_cfg_path)
        lidar = self.robot["lidar"]
        self.sectors = int(lidar["sectors"])
        self.min_range = float(lidar["min_range"])
        self.max_range = float(lidar["max_range"])
        self.n_rays = int(lidar["n_rays"])
        self.stack_frames = int(self.env_cfg["lidar_env"]["stack_frames"])
        self.max_v = float(self.robot["robot"]["max_linear_vel"])
        self.max_w = float(self.robot["robot"]["max_angular_vel"])

        self.cell_size = float(self.env_cfg["maze"]["cell_size"])
        self.goal_scale = float(np.hypot(maze_rows, maze_cols) * self.cell_size)

        stats = json.loads(Path(norm_json_path).read_text(encoding="utf-8"))
        self.mean = np.asarray(stats["mean"], dtype=np.float32)
        self.var = np.asarray(stats["var"], dtype=np.float32)
        self.eps = float(stats["epsilon"])
        self.clip_obs = float(stats["clip_obs"])
        self.norm_obs = bool(stats["norm_obs"])
        obs_dim = self.sectors * self.stack_frames + 5
        if self.mean.shape != (obs_dim,) or self.var.shape != (obs_dim,):
            raise ValueError(f"Las estadísticas de normalización deben tener {obs_dim} valores")

        self.session = ort.InferenceSession(
            str(onnx_path), providers=providers or ["CPUExecutionProvider"]
        )
        self.input_name = self.session.get_inputs()[0].name
        self.output_name = self.session.get_outputs()[0].name

        self.reset()

    def reset(self):
        self._frames = []
        self._prev_action = np.zeros(2, dtype=np.float32)

    def _normalize(self, obs: np.ndarray) -> np.ndarray:
        if not self.norm_obs:
            return obs
        norm = (obs - self.mean) / np.sqrt(self.var + self.eps)
        return np.clip(norm, -self.clip_obs, self.clip_obs).astype(np.float32)

    def act(
        self,
        lidar_distances_m,
        distance_to_goal_m: float,
        goal_angle_rad: float,
        angles_rad=None,
    ):
        bins = lidar_to_bins(
            lidar_distances_m,
            n_rays=self.n_rays,
            sectors=self.sectors,
            min_range=self.min_range,
            max_range=self.max_range,
            angles_rad=angles_rad,
            beam_offset_rad=float(np.deg2rad(self.robot["lidar"].get("beam_offset_deg", 0.0))),
        )
        self._frames.append(bins)
        while len(self._frames) < self.stack_frames:
            self._frames.insert(0, bins)
        if len(self._frames) > self.stack_frames:
            self._frames = self._frames[-self.stack_frames :]

        obs = build_observation(
            np.stack(self._frames, axis=0),
            float(distance_to_goal_m) / max(self.goal_scale, 1e-6),
            float(goal_angle_rad),
            float(self._prev_action[0]),
            float(self._prev_action[1]),
        )
        action = self.predict_observation(obs)
        self._prev_action = action

        v = float(action[0]) * self.max_v
        w = float(action[1]) * self.max_w
        return v, w

    def predict_observation(self, observation: np.ndarray) -> np.ndarray:
        """Ejecuta la política determinista sobre una observación de Gymnasium."""
        normalized = self._normalize(np.asarray(observation, dtype=np.float32))
        raw_action = self.session.run(
            [self.output_name], {self.input_name: normalized[None, :]},
        )[0][0]
        self.last_obs_normalized = normalized
        self.last_action = np.clip(raw_action, -1.0, 1.0).astype(np.float32)
        return self.last_action
