"""Preprocesamiento del LiDAR compartido entre simulacion y robot real.

REGLA CRITICA: este archivo se copia tal cual al repositorio del robot
(`pi/preprocess.py`). Si cambia aqui, debe cambiar alla.

Entrada: distancias crudas (metros) de una vuelta completa.
Salida: vector de `sectors` valores en [0, 1] con el minimo de cada sector.
Las lecturas invalidas (<= 0, NaN, inf, < min_range) se tratan como
rango maximo (1.0), igual que un dropout del RPLIDAR.
"""

from __future__ import annotations

import numpy as np


def lidar_to_bins(
    distances_m,
    n_rays: int = 360,
    sectors: int = 72,
    min_range: float = 0.15,
    max_range: float = 3.0,
    angles_rad=None,
    beam_offset_rad: float = 0.0,
) -> np.ndarray:
    """Agrupa una vuelta LiDAR en `sectors` sectores tomando el minimo.

    Parameters
    ----------
    distances_m:
        Distancias por rayo (metros), idealmente `n_rays` valores ordenados
        en sentido antihorario empezando por el frente.
    angles_rad:
        Angulos opcionales de cada rayo. Si se entrega, se hace un binning
        angular real (util con RPLIDAR real, que no muestrea uniforme).
        Si es None se asume una vuelta uniforme de `n_rays` rayos.
    beam_offset_rad:
        Correccion para alinear el cero del sensor con el frente del robot.
    """
    d = np.asarray(distances_m, dtype=np.float32).reshape(-1)
    if d.size == 0:
        return np.ones(sectors, dtype=np.float32)

    if angles_rad is None:
        angles = np.linspace(0.0, 2.0 * np.pi, d.size, endpoint=False, dtype=np.float32)
    else:
        angles = np.asarray(angles_rad, dtype=np.float32).reshape(-1)
        if angles.size != d.size:
            raise ValueError("angles_rad y distances_m deben tener el mismo tamano")

    # Un sector sin lecturas válidas conserva el rango máximo.
    valid = np.isfinite(angles) & np.isfinite(d) & (d >= min_range) & (d <= max_range)
    angles = np.mod(angles[valid] + beam_offset_rad, 2.0 * np.pi)

    bin_width = 2.0 * np.pi / sectors
    idx = np.floor(angles / bin_width).astype(np.int32) % sectors

    bins = np.full(sectors, max_range, dtype=np.float32)
    np.minimum.at(bins, idx, d[valid])

    bins = np.clip(bins, 0.0, max_range) / max_range
    return bins.astype(np.float32)


def build_observation(
    lidar_stack: np.ndarray,
    distance_to_goal_norm: float,
    goal_angle_rel: float,
    prev_action_v: float,
    prev_action_w: float,
) -> np.ndarray:
    """Concatena LiDAR apilado (4 x 72) + vector meta + accion previa = 293."""
    flat = np.asarray(lidar_stack, dtype=np.float32).reshape(-1)
    tail = np.array(
        [
            float(np.clip(distance_to_goal_norm, 0.0, 1.0)),
            float(np.sin(goal_angle_rel)),
            float(np.cos(goal_angle_rel)),
            float(np.clip(prev_action_v, -1.0, 1.0)),
            float(np.clip(prev_action_w, -1.0, 1.0)),
        ],
        dtype=np.float32,
    )
    return np.concatenate([flat, tail]).astype(np.float32)


def wrap_angle(angle: float) -> float:
    """Normaliza un ángulo a [-pi, pi)."""
    return float((angle + np.pi) % (2.0 * np.pi) - np.pi)
