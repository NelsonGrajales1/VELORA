"""Politicas de linea base para el Bloque D."""

from __future__ import annotations

import math

import numpy as np


class RandomPolicy:
    """Acciones continuas uniformes en [-1, 1]."""

    def __init__(self, seed: int | None = None) -> None:
        self.rng = np.random.default_rng(seed)

    def act(self, env) -> np.ndarray:
        return self.rng.uniform(-1.0, 1.0, size=2).astype(np.float32)


class WallFollower:
    """Seguidor de pared basado en los 72 sectores del LiDAR.

    Por defecto mantiene la pared derecha a `target_right_m` y gira a la
    izquierda cuando el frente se cierra. Si la pared desaparece, gira hacia
    ese lado para volver a encontrarla (regla de la mano derecha).

    En laberintos con bucles la regla de pared puede quedar dando vueltas.
    Para evitarlo la politica vigila la distancia a la meta y, si pasa
    `stall_steps` pasos sin acercarse, cambia de pared y hace una maniobra de
    escape (`escape_length`) para abandonar el bucle.
    """

    def __init__(
        self,
        target_right_m: float = 0.32,
        front_safe_m: float = 0.45,
        front_stop_m: float = 0.28,
        close_right_m: float = 0.22,
        corner_safe_m: float = 0.22,
        lost_right_m: float = 0.75,
        v_max_m_s: float = 0.30,
        w_max_rad_s: float = 1.30,
        max_range_m: float = 3.0,
        kp: float = 2.2,
        stall_steps: int = 450,
        switch_steps: int = 200,
        escape_length: int = 40,
        escape_turn_steps: int = 10,
    ) -> None:
        self.target_right_m = float(target_right_m)
        self.front_safe_m = float(front_safe_m)
        self.front_stop_m = float(front_stop_m)
        self.close_right_m = float(close_right_m)
        self.corner_safe_m = float(corner_safe_m)
        self.lost_right_m = float(lost_right_m)
        self.v_max_m_s = float(v_max_m_s)
        self.w_max_rad_s = float(w_max_rad_s)
        self.max_range_m = float(max_range_m)
        self.kp = float(kp)
        self.stall_steps = int(stall_steps)
        self.switch_steps = int(switch_steps)
        self.escape_length = int(escape_length)
        self.escape_turn_steps = int(escape_turn_steps)
        self.reset()

    def reset(self) -> None:
        """Reinicia el estado interno entre episodios."""
        self.side = 1  # +1 = pared derecha, -1 = pared izquierda
        self.best_distance = math.inf
        self.no_progress_steps = 0
        self.switch_steps_left = 0
        self.escape_steps = 0
        self.escape_turn = 1

    def _track_goal(self, env) -> None:
        distance = getattr(env, "latest_goal_distance", math.inf)
        if distance < self.best_distance - 0.05:
            self.best_distance = distance
            self.no_progress_steps = 0
            return
        self.no_progress_steps += 1
        if self.switch_steps_left > 0:
            self.switch_steps_left -= 1
            return
        if self.no_progress_steps >= self.stall_steps:
            # Atasco: cambia de pared y hace una maniobra de escape para
            # abandonar el bucle en el que estaba atrapado.
            self.side *= -1
            self.escape_turn = -self.side
            self.escape_steps = self.escape_length
            self.best_distance = distance
            self.no_progress_steps = 0
            self.switch_steps_left = self.switch_steps

    def act(self, env) -> np.ndarray:
        sectors = env.latest_sectors
        if sectors is None:
            return np.zeros(2, dtype=np.float32)
        self._track_goal(env)
        max_range = float(getattr(env.lidar, "max_range", self.max_range_m))
        distances = np.asarray(sectors, dtype=np.float64) * max_range

        # Sectores: 0 = frente, 18 = izquierda, 36 = atras, 54 = derecha.
        front = min(distances[0:4].min(), distances[68:72].min())
        front_left = distances[4:12].min()
        front_right = distances[60:68].min()
        if self.side > 0:
            side_distance = distances[52:57].min()
        else:
            side_distance = distances[15:20].min()

        v = self.v_max_m_s
        w = 0.0

        corner_clearance = min(front_left, front_right)
        if self.escape_steps > 0:
            # Maniobra de escape: gira 90 grados y avanza para buscar otra
            # pared. El seguro frontal sigue activo.
            self.escape_steps -= 1
            if front < self.front_stop_m:
                v = 0.0
                w = self.escape_turn * self.w_max_rad_s
            elif self.escape_steps > self.escape_length - self.escape_turn_steps:
                v = 0.0
                w = self.escape_turn * self.w_max_rad_s * 0.9
            else:
                v = 0.18
                w = 0.0
        elif front < self.front_stop_m:
            # Frente bloqueado: retrocede y gira siguiendo la pared.
            v = -0.08
            w = self.side * self.w_max_rad_s
        elif corner_clearance < self.corner_safe_m:
            # Una esquina entra por el costado delantero: frena y gira
            # hacia el lado con mas espacio antes de tocarla.
            v = 0.03
            w = (
                self.w_max_rad_s * 0.8
                if front_left > front_right
                else -self.w_max_rad_s * 0.8
            )
        elif front < self.front_safe_m:
            # Esquina cercana: avanza despacio y empieza el giro.
            v = 0.06
            w = (
                self.w_max_rad_s * 0.9
                if front_left >= front_right
                else -self.w_max_rad_s * 0.9
            )
        else:
            # Mantiene la pared a la distancia objetivo.
            error = side_distance - self.target_right_m
            w = -self.side * self.kp * error
            if side_distance > self.lost_right_m:
                # Se perdio la pared: gira hacia ese lado para buscarla.
                w = -self.side * self.w_max_rad_s
                v = min(v, 0.16)
            elif side_distance > self.front_safe_m + 0.10:
                w = self.side * min(self.side * w, -0.35)
                v = min(v, 0.22)
            elif side_distance < self.close_right_m:
                w = self.side * max(self.side * w, 0.45)

        w = float(np.clip(w, -self.w_max_rad_s, self.w_max_rad_s))
        v = float(np.clip(v, -0.10, self.v_max_m_s))
        action = np.array(
            [
                v / env.max_v,
                w / env.max_w,
            ],
            dtype=np.float32,
        )
        return np.clip(action, -1.0, 1.0)
