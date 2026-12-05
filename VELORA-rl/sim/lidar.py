"""LiDAR 2D simulado con `rayTestBatch` de PyBullet.

Modela lo que entrega un RPLIDAR A1/C1:
 - una vuelta completa de N rayos (360 por defecto, 1 por grado),
 - ruido gaussiano en distancia,
 - lecturas invalidas (dropouts) y por debajo del rango minimo,
 - salida reducida a 72 sectores (minimo por sector, normalizado a [0,1]).
"""

from __future__ import annotations

import numpy as np

from .preprocess import lidar_to_bins


class LidarSensor:
    def __init__(
        self,
        bullet_client,
        n_rays: int = 360,
        min_range: float = 0.15,
        max_range: float = 3.0,
        height: float = 0.14,
        offset_x: float = 0.0,
        offset_y: float = 0.0,
        beam_offset_deg: float = 0.0,
        sectors: int = 72,
        client_id: int = 0,
        noise_per_meter: float = 0.0,
        resolution: float = 0.0,
    ):
        self.p = bullet_client
        self.n_rays = int(n_rays)
        self.min_range = float(min_range)
        self.max_range = float(max_range)
        self.height = float(height)
        self.offset_x = float(offset_x)
        self.offset_y = float(offset_y)
        self.sectors = int(sectors)
        self.client_id = client_id
        self.noise_per_meter = noise_per_meter
        self.resolution = resolution
        self.beam_offset = float(np.deg2rad(beam_offset_deg))

        # Angulos locales de los rayos: 0 = frente, sentido antihorario.
        self.angles = np.linspace(0.0, 2.0 * np.pi, self.n_rays, endpoint=False, dtype=np.float64)
        self._directions = np.stack([np.cos(self.angles), np.sin(self.angles)], axis=1)

    def scan(self, pose, noise_std: float = 0.0, dropout_prob: float = 0.0, rng=None):
        """Devuelve (distancias_verdaderas, distancias_medidas, bins_72).

        `distancias_verdaderas`: sin ruido, usadas para detectar colision.
        `distancias_medidas`: con ruido/dropouts como el sensor real.
        `bins_72`: vector normalizado [0,1] listo para la politica.
        """
        p = self.p
        x, y, yaw = pose
        rng = rng if rng is not None else np.random

        ca, sa = np.cos(yaw), np.sin(yaw)
        ox = x + ca * self.offset_x - sa * self.offset_y
        oy = y + sa * self.offset_x + ca * self.offset_y

        world_dirs = np.empty_like(self._directions)
        world_dirs[:, 0] = ca * self._directions[:, 0] - sa * self._directions[:, 1]
        world_dirs[:, 1] = sa * self._directions[:, 0] + ca * self._directions[:, 1]

        starts = [[ox, oy, self.height]] * self.n_rays
        ends = np.empty((self.n_rays, 3), dtype=np.float64)
        ends[:, 0] = ox + world_dirs[:, 0] * self.max_range
        ends[:, 1] = oy + world_dirs[:, 1] * self.max_range
        ends[:, 2] = self.height

        hits = p.rayTestBatch(
            starts, ends.tolist(), numThreads=1,
            collisionFilterMask=1, physicsClientId=self.client_id,
        )
        fractions = np.fromiter((h[2] for h in hits), dtype=np.float64, count=self.n_rays)
        true_dist = np.clip(fractions * self.max_range, 0.0, self.max_range)

        measured = true_dist.copy()
        if noise_std > 0.0:
            valid = fractions < 1.0
            sigma = noise_std + self.noise_per_meter * true_dist[valid]
            measured[valid] += rng.normal(0.0, sigma)
        if dropout_prob > 0.0:
            dropout = rng.random(self.n_rays) < dropout_prob
            measured[dropout] = self.max_range

        # Un RPLIDAR no reporta nada por debajo de su rango minimo.
        measured = np.where(measured < self.min_range, self.max_range, measured)
        if self.resolution > 0.0:
            measured = np.round(measured / self.resolution) * self.resolution
        measured = np.clip(measured, 0.0, self.max_range)

        bins = lidar_to_bins(
            measured,
            n_rays=self.n_rays,
            sectors=self.sectors,
            min_range=self.min_range,
            max_range=self.max_range,
            angles_rad=self.angles,
            beam_offset_rad=self.beam_offset,
        )
        return true_dist.astype(np.float32), measured.astype(np.float32), bins

    def debug_draw(self, pose, true_dist, color=(1, 0.3, 0.3)):
        """Dibuja los rayos en la GUI (solo depuracion)."""
        x, y, yaw = pose
        ca, sa = np.cos(yaw), np.sin(yaw)
        ox = x + ca * self.offset_x - sa * self.offset_y
        oy = y + sa * self.offset_x + ca * self.offset_y
        for ang, d in zip(self.angles, true_dist):
            ex = ox + np.cos(yaw + ang) * float(d)
            ey = oy + np.sin(yaw + ang) * float(d)
            self.p.addUserDebugLine(
                [ox, oy, self.height], [ex, ey, self.height],
                color, lineWidth=0.7, lifeTime=0.2, physicsClientId=self.client_id,
            )
