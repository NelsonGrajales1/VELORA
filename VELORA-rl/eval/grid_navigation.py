"""Navegación en cuadrícula con LiDAR, odometría y memoria de pasos abiertos."""

import math
from collections import deque

import numpy as np

from sim.preprocess import wrap_angle


# Las celdas se representan en orden (x, y).
DIRECTIONS = ((1, 0), (0, 1), (-1, 0), (0, -1))
HEADINGS = np.arange(4) * math.pi / 2


class GridNavigator:
    def __init__(self, size, pitch, wall_thickness, ray_angles, max_range, dt, max_v, max_w):
        self.size = size
        self.pitch = pitch
        self.half_wall = wall_thickness / 2
        self.ray_angles = np.asarray(ray_angles)
        self.max_range = max_range
        self.dt = dt
        self.max_v = max_v
        self.max_w = max_w
        self.ray_step = 2 * math.pi / len(self.ray_angles)
        self.sample = slice(None, None, max(1, len(self.ray_angles) // 144))
        self.cos = np.cos(self.ray_angles[self.sample])
        self.sin = np.sin(self.ray_angles[self.sample])

    @classmethod
    def for_environment(cls, env, level):
        return cls(
            env.levels[level]["rows"], env.cell_size, env.wall_thickness,
            env.lidar.angles, env.lidar.max_range, env.dt, env.max_v, env.max_w,
        )

    def reset(self, odometry, distance, angle):
        self.previous_odom = np.asarray(odometry, dtype=float)
        self.pose = self.previous_odom.copy()
        heading = self.pose[2] + angle
        self.goal = self._cell(self.pose[:2] + distance * np.array([math.cos(heading), math.sin(heading)]))
        self.graph = {}
        self.target = None
        self.omega = 0.0

    def _cell(self, xy):
        return tuple(np.clip(np.floor(xy / self.pitch).astype(int), 0, self.size - 1))

    def _center(self, cell):
        return (np.asarray(cell) + 0.5) * self.pitch

    def _wall_residual(self, coordinate):
        to_grid = np.abs((coordinate + self.pitch / 2) % self.pitch - self.pitch / 2)
        return np.abs(to_grid - self.half_wall)

    def _localize(self, scan, odometry):
        odom = np.asarray(odometry)
        delta = wrap_angle(odom[2] - self.previous_odom[2])
        odom_mid = self.previous_odom[2] + delta / 2
        advance = float((odom[:2] - self.previous_odom[:2]) @ [math.cos(odom_mid), math.sin(odom_mid)])
        middle = self.pose[2] + delta / 2
        x, y = self.pose[:2] + advance * np.array([math.cos(middle), math.sin(middle)])
        yaw = self.pose[2] + delta
        self.previous_odom = odom.copy()
        self.omega = delta / self.dt

        samples = np.asarray(scan)[self.sample]
        valid = (samples > 0.15) & (samples < min(2.2, self.max_range - 0.02))
        px = self.cos[valid] * samples[valid]
        py = self.sin[valid] * samples[valid]
        if px.size >= 12:
            # Ajuste a las caras de pared sobre la cuadrícula, con un límite
            # de corrección por lectura para conservar continuidad odométrica.
            shifts = np.linspace(-0.07, 0.07, 11)
            turns = np.linspace(-0.14, 0.14, 15)
            for _ in range(2):
                angles = yaw + turns[:, None]
                dx = np.cos(angles) * px - np.sin(angles) * py
                dy = np.sin(angles) * px + np.cos(angles) * py
                cost = np.minimum(self._wall_residual(x + dx), self._wall_residual(y + dy))
                yaw += turns[np.argmin(np.minimum(cost, 0.075).mean(axis=1) + 0.023 * np.abs(turns))]

                c, s = math.cos(yaw), math.sin(yaw)
                wx = x + c * px - s * py
                wy = y + s * px + c * py
                cost_x = np.minimum(self._wall_residual(wx + shifts[:, None]), self._wall_residual(wy))
                shift_x = shifts[np.argmin(np.minimum(cost_x, 0.075).mean(axis=1) + 0.065 * np.abs(shifts))]
                x += shift_x
                cost_y = np.minimum(
                    self._wall_residual(wx + shift_x),
                    self._wall_residual(wy + shifts[:, None]),
                )
                y += shifts[np.argmin(np.minimum(cost_y, 0.075).mean(axis=1) + 0.065 * np.abs(shifts))]
                shifts = shifts / 2
                turns = turns / 2
        self.pose[:] = x, y, wrap_angle(yaw)

    def _beam_range(self, scan, heading, width=5):
        beam = int(round(heading / self.ray_step))
        return float(np.median(scan[(beam + np.arange(-width, width + 1)) % len(scan)]))

    def _map_cell(self, cell, scan):
        edges = self.graph.setdefault(cell, set())
        for heading, direction in zip(HEADINGS, DIRECTIONS):
            neighbor = tuple(a + b for a, b in zip(cell, direction))
            if not all(0 <= value < self.size for value in neighbor):
                continue
            boundary = self.pitch / 2 - (self.pose[:2] - self._center(cell)) @ direction
            distance = self._beam_range(scan, heading - self.pose[2], width=12)
            if distance > boundary + 0.11:
                edges.add(neighbor)
                if neighbor in self.graph:
                    self.graph[neighbor].add(cell)

    def _next_cell(self, start):
        previous = {start: None}
        distance = {start: 0}
        queue = deque([start])
        candidates = []
        while queue:
            cell = queue.popleft()
            if cell == self.goal:
                candidates = [(0, cell)]
                break
            if cell not in self.graph:
                heuristic = sum(abs(a - b) for a, b in zip(cell, self.goal))
                candidates.append((distance[cell] + 1.45 * heuristic, cell))
                continue
            for neighbor in sorted(self.graph[cell]):
                if neighbor not in previous:
                    previous[neighbor] = cell
                    distance[neighbor] = distance[cell] + 1
                    queue.append(neighbor)
        if not candidates:
            return start
        cell = min(candidates)[1]
        while previous[cell] not in (None, start):
            cell = previous[cell]
        return cell

    def act(self, scan, odometry):
        self._localize(scan, odometry)
        if self.target is None:
            self.target = self._cell(self.pose[:2])
        displacement = self._center(self.target) - self.pose[:2]
        distance = float(np.linalg.norm(displacement))
        if distance < 0.092:
            cell = self.target
            self._map_cell(cell, scan)
            self.target = self._next_cell(cell)
            displacement = self._center(self.target) - self.pose[:2]
            distance = float(np.linalg.norm(displacement))
        if distance < 0.092:
            return np.zeros(2, dtype=np.float32)

        heading = math.atan2(displacement[1], displacement[0])
        error = wrap_angle(heading - self.pose[2])
        anticipated = wrap_angle(error - 0.19 * self.omega)
        w = np.clip(2.8 * anticipated / self.max_w, -1.0, 1.0)
        speed = max(0.0, math.cos(error) - 0.79) / 0.21
        v = min(1.0, 1.8 * max(0.0, distance - 0.033) / self.max_v) * speed
        return np.array([v, w], dtype=np.float32)
