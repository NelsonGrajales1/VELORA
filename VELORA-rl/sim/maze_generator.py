"""Generador de laberintos procedurales (recursive backtracker + loops).

El laberinto se representa en una cuadricula `rows x cols` de celdas.
Cada celda tiene 4 paredes (N, E, S, W). Las celdas se ensanchan a la
escala real (`cell_size`) y las paredes se convierten en cajas de PyBullet.

Las semillas son la unica fuente de aleatoriedad: la misma semilla produce
siempre el mismo laberinto.
"""

from __future__ import annotations

import random
from collections import deque
from dataclasses import dataclass, field

# Direcciones: (dr, dc, pared, pared_opuesta)
DIRS = {
    "N": (1, 0, "N", "S"),
    "S": (-1, 0, "S", "N"),
    "E": (0, 1, "E", "W"),
    "W": (0, -1, "W", "E"),
}
DIR_VECTORS = {"N": (0.0, 1.0), "S": (0.0, -1.0), "E": (1.0, 0.0), "W": (-1.0, 0.0)}
DIR_YAW = {"E": 0.0, "N": 1.5707963267948966, "W": 3.141592653589793, "S": -1.5707963267948966}


@dataclass
class Maze:
    rows: int
    cols: int
    cell_size: float = 0.5
    # walls[(r, c)] = {"N": bool, "E": bool, "S": bool, "W": bool}
    walls: dict = field(default_factory=dict)
    start: tuple = (0, 0)
    goal: tuple = (0, 0)
    start_dir: str = "E"
    loops_opened: int = 0

    @property
    def start_heading(self) -> float:
        return DIR_YAW[self.start_dir]

    def inside(self, r: int, c: int) -> bool:
        return 0 <= r < self.rows and 0 <= c < self.cols

    def has_wall(self, r: int, c: int, d: str) -> bool:
        return bool(self.walls[(r, c)][d])

    def cell_center(self, r: int, c: int) -> tuple:
        return ((c + 0.5) * self.cell_size, (r + 0.5) * self.cell_size)

    def neighbors(self, r: int, c: int):
        out = []
        for d, (dr, dc, _, _) in DIRS.items():
            nr, nc = r + dr, c + dc
            if self.inside(nr, nc) and not self.has_wall(r, c, d):
                out.append((nr, nc, d))
        return out

    def bfs_path(self, start=None, goal=None):
        """Camino mas corto (celdas) entre start y goal usando las paredes abiertas."""
        start = start or self.start
        goal = goal or self.goal
        q = deque([start])
        prev = {start: None}
        while q:
            cur = q.popleft()
            if cur == goal:
                break
            for nr, nc, _ in self.neighbors(*cur):
                if (nr, nc) not in prev:
                    prev[(nr, nc)] = cur
                    q.append((nr, nc))
        if goal not in prev:
            return []
        path = []
        cur = goal
        while cur is not None:
            path.append(cur)
            cur = prev[cur]
        return path[::-1]

    def farthest_cell(self, start=None) -> tuple:
        start = start or self.start
        distances = self.cell_distances(start)
        return max(distances, key=distances.get)

    def cell_distances(self, start) -> dict:
        """Distancias de la cuadrícula siguiendo las paredes abiertas."""
        dist = {start: 0}
        q = deque([start])
        while q:
            cur = q.popleft()
            for nr, nc, _ in self.neighbors(*cur):
                if (nr, nc) not in dist:
                    dist[(nr, nc)] = dist[cur] + 1
                    q.append((nr, nc))
        return dist

    def wall_segments(self, thickness: float):
        """Devuelve cajas (cx, cy, largo, es_horizontal) sin duplicados.

        Las paredes colineales contiguas se fusionan para reducir el numero
        de cuerpos en PyBullet (menos costo en rayTestBatch).
        """
        h_lines = []  # (y, x0, x1)
        v_lines = []  # (x, y0, y1)
        cs = self.cell_size
        for r in range(self.rows):
            for c in range(self.cols):
                w = self.walls[(r, c)]
                # Paredes horizontales (a lo largo de x)
                if w["N"] and r == self.rows - 1:
                    h_lines.append((r * cs + cs, c * cs, c * cs + cs))
                if w["S"] and r == 0:
                    h_lines.append((r * cs, c * cs, c * cs + cs))
                if w["N"] and r < self.rows - 1:
                    h_lines.append((r * cs + cs, c * cs, c * cs + cs))
                # Paredes verticales (a lo largo de y)
                if w["E"] and c == self.cols - 1:
                    v_lines.append((c * cs + cs, r * cs, r * cs + cs))
                if w["W"] and c == 0:
                    v_lines.append((c * cs, r * cs, r * cs + cs))
                if w["E"] and c < self.cols - 1:
                    v_lines.append((c * cs + cs, r * cs, r * cs + cs))

        def merge(lines, axis_pos=0, axis0=1, axis1=2):
            groups = {}
            for line in lines:
                key = round(line[axis_pos], 6)
                groups.setdefault(key, []).append((line[axis0], line[axis1]))
            merged = []
            for key, spans in groups.items():
                spans.sort()
                cur0, cur1 = spans[0]
                for a, b in spans[1:]:
                    if a <= cur1 + 1e-6:
                        cur1 = max(cur1, b)
                    else:
                        merged.append((key, cur0, cur1))
                        cur0, cur1 = a, b
                merged.append((key, cur0, cur1))
            return merged

        segments = []
        for y, x0, x1 in merge(h_lines, 0, 1, 2):
            segments.append(((x0 + x1) / 2.0, y, x1 - x0, True))
        for x, y0, y1 in merge(v_lines, 0, 1, 2):
            segments.append((x, (y0 + y1) / 2.0, y1 - y0, False))
        return segments

    def around_walls(self) -> list:
        """Cajas exteriores del laberinto (4 paredes largas)."""
        cs = self.cell_size
        w = self.cols * cs
        h = self.rows * cs
        return [
            (w / 2.0, 0.0, w, True),
            (w / 2.0, h, w, True),
            (0.0, h / 2.0, h, False),
            (w, h / 2.0, h, False),
        ]


def _blank_walls(rows: int, cols: int) -> dict:
    return {(r, c): {"N": True, "E": True, "S": True, "W": True} for r in range(rows) for c in range(cols)}


def _open(walls: dict, r: int, c: int, d: str, rows: int, cols: int) -> None:
    dr, dc, wall, opposite = DIRS[d]
    nr, nc = r + dr, c + dc
    if 0 <= nr < rows and 0 <= nc < cols:
        walls[(r, c)][wall] = False
        walls[(nr, nc)][opposite] = False


def generate_maze(
    seed: int,
    rows: int,
    cols: int,
    cell_size: float = 0.5,
    loop_prob: float = 0.0,
    start=(0, 0),
) -> Maze:
    """Recursive backtracker (DFS) + apertura aleatoria de paredes (loops)."""
    rng = random.Random(seed)
    walls = _blank_walls(rows, cols)

    visited = {start}
    stack = [start]
    while stack:
        r, c = stack[-1]
        candidates = []
        for d, (dr, dc, _, _) in DIRS.items():
            nr, nc = r + dr, c + dc
            if 0 <= nr < rows and 0 <= nc < cols and (nr, nc) not in visited:
                candidates.append((d, nr, nc))
        if not candidates:
            stack.pop()
            continue
        d, nr, nc = rng.choice(candidates)
        _open(walls, r, c, d, rows, cols)
        visited.add((nr, nc))
        stack.append((nr, nc))

    # Bucles: abrir paredes internas al azar (evita laberintos "perfectos").
    loops_opened = 0
    if loop_prob > 0.0:
        for r in range(rows):
            for c in range(cols):
                if r + 1 < rows and rng.random() < loop_prob and walls[(r, c)]["N"]:
                    _open(walls, r, c, "N", rows, cols)
                    loops_opened += 1
                if c + 1 < cols and rng.random() < loop_prob and walls[(r, c)]["E"]:
                    _open(walls, r, c, "E", rows, cols)
                    loops_opened += 1

    maze = Maze(rows=rows, cols=cols, cell_size=cell_size, walls=walls, start=start)
    maze.loops_opened = loops_opened
    maze.goal = maze.farthest_cell(start)
    path = maze.bfs_path()
    if len(path) >= 2:
        dr = path[1][0] - path[0][0]
        dc = path[1][1] - path[0][1]
        for d, (vdr, vdc, _, _) in DIRS.items():
            if (vdr, vdc) == (dr, dc):
                maze.start_dir = d
                break
    return maze


def generate_corridor(
    seed: int,
    length: int = 6,
    cell_size: float = 0.5,
    turn_after: int = 0,
) -> Maze:
    """Pasillo recto (turn_after=0) o en L (turn_after>0) de una celda de ancho."""
    if length < 2:
        raise ValueError("El pasillo requiere al menos dos celdas")
    turn_after = max(0, min(turn_after, length - 1))
    if turn_after == 0:
        rows, cols = 1, length
        cells = [(0, c) for c in range(length)]
    else:
        rows, cols = length - turn_after + 1, turn_after
        cells = [(0, c) for c in range(turn_after)] + [(r, turn_after - 1) for r in range(1, rows)]

    return _maze_from_path(rows, cols, cell_size, cells)


def _maze_from_path(rows, cols, cell_size, cells):
    walls = _blank_walls(rows, cols)
    for (r0, c0), (r1, c1) in zip(cells[:-1], cells[1:]):
        dr, dc = r1 - r0, c1 - c0
        for d, (vdr, vdc, _, _) in DIRS.items():
            if (vdr, vdc) == (dr, dc):
                _open(walls, r0, c0, d, rows, cols)
                break

    maze = Maze(rows=rows, cols=cols, cell_size=cell_size, walls=walls, start=cells[0])
    maze.goal = cells[-1]
    # Direccion inicial = direccion del primer tramo del camino.
    dr, dc = cells[1][0] - cells[0][0], cells[1][1] - cells[0][1]
    for d, (vdr, vdc, _, _) in DIRS.items():
        if (vdr, vdc) == (dr, dc):
            maze.start_dir = d
            break
    return maze


def make_level(level_cfg: dict, seed: int, cell_size: float = 0.5) -> Maze:
    """Construye el laberinto de un nivel del curriculum."""
    kind = level_cfg.get("kind", "maze")
    if kind == "path":
        return _maze_from_path(
            level_cfg["rows"], level_cfg["cols"], cell_size,
            [tuple(cell) for cell in level_cfg["cells"]],
        )
    if kind == "corridor":
        return generate_corridor(
            seed,
            length=int(level_cfg.get("length", 6)),
            cell_size=cell_size,
            turn_after=int(level_cfg.get("turn_after", 0)),
        )
    return generate_maze(
        seed,
        rows=int(level_cfg.get("rows", 5)),
        cols=int(level_cfg.get("cols", 5)),
        cell_size=cell_size,
        loop_prob=float(level_cfg.get("loop_prob", 0.0)),
    )
