"""Entorno Gymnasium con robot cinemático, colisiones y LiDAR en PyBullet.

Observacion (293 valores):
    lidar_72 x 4 frames + [dist_meta_norm, sin(ang), cos(ang), v_prev, w_prev]

Accion: [v_norm, w_norm] en [-1, 1], escalada con robot.yaml.
"""

from __future__ import annotations

import math
from collections import deque

import gymnasium as gym
import numpy as np
import pybullet as p
from gymnasium import spaces

from .lidar import LidarSensor
from .load_config import DEFAULT_ENV_CFG, DEFAULT_ROBOT_CFG, load_robot_config, load_yaml
from .maze_generator import DIR_YAW, make_level
from .preprocess import build_observation, wrap_angle

class MazeEnv(gym.Env):
    metadata = {"render_modes": ["human"], "render_fps": 5.5}

    def __init__(
        self,
        robot_cfg_path=DEFAULT_ROBOT_CFG,
        env_cfg_path=DEFAULT_ENV_CFG,
        level: int | None = None,
        seed: int | None = None,
        gui: bool = False,
        randomize: bool = True,
        debug_rays: bool = False,
        split: str = "train",
        rows: int = 5,
        cols: int = 5,
        max_steps: int | None = None,
        front_clearance_penalty: float = 0.0,
        maze_size: int | None = None,
        dead_end_start_prob: float = 0.0,
    ):
        super().__init__()
        self.robot_cfg = load_robot_config(robot_cfg_path)
        self.env_cfg = load_yaml(env_cfg_path)
        if not 0.0 <= dead_end_start_prob <= 1.0:
            raise ValueError("dead_end_start_prob debe estar entre 0 y 1")
        self.dead_end_start_prob = dead_end_start_prob

        rb = self.robot_cfg["robot"]
        lid = self.robot_cfg["lidar"]
        maze_cfg = self.env_cfg["maze"]
        ep = self.env_cfg["episode"]

        self.radius = math.hypot(rb["outer_length"], rb["outer_width"]) / 2
        self.robot_z = rb["clearance"] + rb["body_height"] / 2
        self.max_v = float(rb["max_linear_vel"])
        self.max_w = float(rb["max_angular_vel"])
        self.max_av = float(rb["max_linear_accel"])
        self.max_aw = float(rb["max_angular_accel"])
        self.dt = float(self.robot_cfg["control"]["dt"])
        self.metadata = {**type(self).metadata, "render_fps": 1 / self.dt}

        self.cell_size = float(maze_cfg["cell_size"])
        self.wall_thickness = float(maze_cfg["wall_thickness"])
        self.wall_height = float(maze_cfg["wall_height"])
        self.goal_tolerance = float(maze_cfg["goal_tolerance"])
        if 2 * self.radius >= self.cell_size - self.wall_thickness:
            raise ValueError("El robot no puede girar dentro del pasillo configurado")
        if not 0 < lid["height"] < self.wall_height:
            raise ValueError("El plano LiDAR debe quedar entre el piso y el tope de las paredes")

        self.sectors = int(lid["sectors"])
        self.stack_frames = int(self.env_cfg["lidar_env"]["stack_frames"])
        self.noise_range = self.env_cfg["lidar_env"]["noise_std_range"]
        self.dropout_range = self.env_cfg["lidar_env"]["dropout_range"]
        self.offset_noise = float(self.env_cfg["lidar_env"]["offset_noise"])

        self.max_steps = int(ep["max_steps"] if max_steps is None else max_steps)
        if self.max_steps < 1:
            raise ValueError("max_steps debe ser positivo")
        self.start_yaw_noise = float(ep["start_yaw_noise"])
        self.speed_range = ep["speed_factor_range"]
        self.drift_range = ep["odom_drift_range"]
        self.action_delay_max = int(self.robot_cfg["control"]["action_delay_max"])

        rw = self.env_cfg["reward"]
        self.r_goal = float(rw["goal"])
        self.r_collision = float(rw["collision"])
        self.r_timeout = float(rw["timeout"])
        self.r_progress = float(rw["progress_scale"])
        self.r_new_cell = float(rw["new_cell_bonus"])
        self.wall_threshold = float(rw["wall_threshold"])
        self.r_wall = float(rw["wall_penalty"])
        self.r_time = float(rw["time_penalty"])
        self.r_spin = float(rw["spin_penalty"])
        self.front_clearance_penalty = float(front_clearance_penalty)
        if not math.isfinite(self.front_clearance_penalty) or self.front_clearance_penalty < 0:
            raise ValueError("front_clearance_penalty debe ser finita y no negativa")

        levels = {int(k): v for k, v in self.env_cfg["curriculum"]["levels"].items()}
        if level is not None and int(level) not in levels:
            raise ValueError(f"Nivel {level} no definido en env.yaml (validos: {sorted(levels)})")
        if maze_size is not None:
            if level is None or levels[int(level)].get("kind", "maze") != "maze" or maze_size < 2:
                raise ValueError("maze_size requiere un nivel procedural y un tamaño de al menos 2")
            levels[int(level)] = {**levels[int(level)], "rows": maze_size, "cols": maze_size}
        self.level = int(level) if level is not None else None
        self._next_level = self.level
        self.levels = levels
        self.split = split
        self.rows = int(rows)
        self.cols = int(cols)
        self.seed_ranges = self.env_cfg["seeds"]
        if split not in self.seed_ranges:
            raise ValueError(f"Split desconocido: {split!r}")

        self.randomize = bool(randomize)
        self.debug_rays = bool(debug_rays)
        self.gui = bool(gui)
        self.render_mode = "human" if gui else None

        # Un cliente de PyBullet por proceso/entorno.
        self.physics_client = p.connect(p.GUI if gui else p.DIRECT)
        if self.physics_client < 0:
            raise RuntimeError("No se pudo iniciar PyBullet")
        p.setGravity(0, 0, -9.81, physicsClientId=self.physics_client)
        p.setTimeStep(self.dt, physicsClientId=self.physics_client)
        if gui:
            p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0, physicsClientId=self.physics_client)
            p.resetDebugVisualizerCamera(
                cameraDistance=4.0,
                cameraYaw=45,
                cameraPitch=-60,
                cameraTargetPosition=[1.0, 1.0, 0.0],
                physicsClientId=self.physics_client,
            )

        self._floor_id = self._create_floor()
        self._wall_ids: list[int] = []
        self._wall_shapes: dict = {}
        self._robot_id = self._create_robot()
        self._goal_id = None
        if self.gui:
            marker = p.createVisualShape(
                p.GEOM_CYLINDER, radius=self.goal_tolerance, length=0.006,
                rgbaColor=[0.18, 0.76, 0.38, 1], physicsClientId=self.physics_client,
            )
            self._goal_id = p.createMultiBody(0, -1, marker, physicsClientId=self.physics_client)

        self.lidar = LidarSensor(
            p,
            n_rays=int(lid["n_rays"]),
            min_range=float(lid["min_range"]),
            max_range=float(lid["max_range"]),
            height=float(lid["height"]),
            offset_x=float(lid["offset_x"]),
            offset_y=float(lid["offset_y"]),
            beam_offset_deg=float(lid["beam_offset_deg"]),
            sectors=self.sectors,
            client_id=self.physics_client,
            noise_per_meter=float(lid["noise_per_meter"]),
            resolution=float(lid["resolution"]),
        )

        obs_dim = self.sectors * self.stack_frames + 5
        self.observation_space = spaces.Box(low=-1.0, high=1.0, shape=(obs_dim,), dtype=np.float32)
        self.action_space = spaces.Box(low=-1.0, high=1.0, shape=(2,), dtype=np.float32)

        # Estado del episodio (reset lo inicializa).
        self.pose = (0.0, 0.0, 0.0)
        self.odom_pose = (0.0, 0.0, 0.0)
        self.v = 0.0
        self.w = 0.0
        self.maze = None
        self._frame_stack = deque(maxlen=self.stack_frames)
        self._action_queue = deque()
        self._visited = set()
        self._steps = 0
        self._prev_action = np.zeros(2, dtype=np.float32)
        self._d_prev = 0.0
        self._maze_seed = 0
        self._episode_noise = 0.0
        self._episode_dropout = 0.0
        self._speed_factor = 1.0
        self._odom_drift = 0.0
        self._episode_goal = (0, 0)

        super().reset(seed=seed)

    # ------------------------------------------------------------------ utils
    def _create_floor(self) -> int:
        col = p.createCollisionShape(p.GEOM_PLANE, physicsClientId=self.physics_client)
        vis = -1
        if self.gui:
            vis = p.createVisualShape(
                p.GEOM_BOX,
                halfExtents=[50, 50, 0.005],
                visualFramePosition=[0, 0, -0.005],
                rgbaColor=[0.18, 0.20, 0.23, 1.0],
                physicsClientId=self.physics_client,
            )
        return p.createMultiBody(0, col, vis, [0, 0, 0], [0, 0, 0, 1], physicsClientId=self.physics_client)

    def _create_robot(self) -> int:
        rb = self.robot_cfg["robot"]
        chassis = [rb["length"] / 2, rb["width"] / 2, rb["body_height"] / 2]
        envelope = [rb["outer_length"] / 2, rb["outer_width"] / 2, chassis[2]]
        collision = p.createCollisionShape(
            p.GEOM_BOX, halfExtents=envelope, physicsClientId=self.physics_client,
        )
        visual = -1
        if self.gui:
            wheel_y = (rb["outer_width"] - rb["wheel_width"]) / 2
            wheel_x = rb["wheelbase"] / 2
            wheel_z = rb["wheel_radius"] - self.robot_z
            wheel_positions = [
                [x, y, wheel_z] for x in (-wheel_x, wheel_x) for y in (-wheel_y, wheel_y)
            ]
            wheel_rotation = p.getQuaternionFromEuler([math.pi / 2, 0, 0])
            visual = p.createVisualShapeArray(
                shapeTypes=[p.GEOM_BOX] + [p.GEOM_CYLINDER] * 4,
                halfExtents=[chassis] + [[0, 0, 0]] * 4,
                radii=[0] + [rb["wheel_radius"]] * 4,
                lengths=[0] + [rb["wheel_width"]] * 4,
                rgbaColors=[[0.15, 0.55, 0.95, 1]] + [[0.12, 0.12, 0.15, 1]] * 4,
                visualFramePositions=[[0, 0, 0]] + wheel_positions,
                visualFrameOrientations=[[0, 0, 0, 1]] + [wheel_rotation] * 4,
                physicsClientId=self.physics_client,
            )
        body = p.createMultiBody(
            0, collision, visual, [0, 0, self.robot_z],
            physicsClientId=self.physics_client,
        )
        p.setCollisionFilterGroupMask(body, -1, 2, 1, physicsClientId=self.physics_client)
        return body

    def set_level(self, level: int) -> None:
        if int(level) not in self.levels:
            raise ValueError(f"Nivel {level} no definido")
        self._next_level = int(level)

    def _build_walls(self) -> None:
        for body in self._wall_ids:
            p.removeBody(body, physicsClientId=self.physics_client)
        self._wall_ids.clear()

        segments = self.maze.wall_segments(self.wall_thickness)
        h = self.wall_height
        for cx, cy, length, horizontal in segments:
            if horizontal:
                half = [length / 2.0, self.wall_thickness / 2.0, h / 2.0]
            else:
                half = [self.wall_thickness / 2.0, length / 2.0, h / 2.0]
            key = tuple(round(value, 8) for value in half)
            if key not in self._wall_shapes:
                col = p.createCollisionShape(
                    p.GEOM_BOX, halfExtents=half, physicsClientId=self.physics_client
                )
                vis = -1
                if self.gui:
                    vis = p.createVisualShape(
                        p.GEOM_BOX, halfExtents=half, rgbaColor=[0.80, 0.80, 0.86, 1.0],
                        physicsClientId=self.physics_client,
                    )
                self._wall_shapes[key] = col, vis
            col, vis = self._wall_shapes[key]
            body = p.createMultiBody(
                0, col, vis, [cx, cy, h / 2.0], [0, 0, 0, 1], physicsClientId=self.physics_client
            )
            p.setCollisionFilterGroupMask(body, -1, 1, -1, physicsClientId=self.physics_client)
            self._wall_ids.append(body)
        self._walls = set(self._wall_ids)

    def cell_at(self, x: float, y: float) -> tuple[int, int]:
        r = int(math.floor(y / self.cell_size))
        c = int(math.floor(x / self.cell_size))
        r = max(0, min(self.maze.rows - 1, r))
        c = max(0, min(self.maze.cols - 1, c))
        return r, c

    def _goal_vector(self, pose) -> tuple:
        gx, gy = self.maze.cell_center(*self._episode_goal)
        x, y, yaw = pose
        dx, dy = gx - x, gy - y
        dist = math.hypot(dx, dy)
        angle = wrap_angle(math.atan2(dy, dx) - yaw)
        return dist, angle

    def _progress_distance(self, goal_distance: float) -> float:
        """En el laberinto procedural, premia el avance por pasillos transitables."""
        if self._goal_cells is None:
            return goal_distance
        x, y, _ = self.pose
        row, col = self.cell_at(x, y)
        steps = self._goal_cells[(row, col)]
        if steps == 0:
            return goal_distance
        cx, cy = self.maze.cell_center(row, col)
        approaches = []
        for nr, nc, _ in self.maze.neighbors(row, col):
            if self._goal_cells[(nr, nc)] < steps:
                nx, ny = self.maze.cell_center(nr, nc)
                approaches.append(math.hypot(x - (cx + nx) / 2, y - (cy + ny) / 2))
        return (steps - 0.5) * self.cell_size + min(approaches)

    def _place_robot(self, pose) -> None:
        x, y, yaw = pose
        quat = p.getQuaternionFromEuler([0, 0, yaw])
        p.resetBasePositionAndOrientation(
            self._robot_id, [x, y, self.robot_z], quat, physicsClientId=self.physics_client
        )

    def _touches_wall(self) -> bool:
        client = self.physics_client
        low, high = p.getAABB(self._robot_id, physicsClientId=client)
        candidates = p.getOverlappingObjects(low, high, physicsClientId=client) or ()
        return any(
            p.getClosestPoints(self._robot_id, body, 0.0, physicsClientId=client)
            for body, _ in candidates if body in self._walls
        )

    def _update_robot_visual(self) -> None:
        if not self.gui:
            return
        x, y, yaw = self.pose
        p.addUserDebugLine(
            [x, y, 0.07],
            [x + self.radius * 1.4 * math.cos(yaw), y + self.radius * 1.4 * math.sin(yaw), 0.07],
            [1.0, 0.5, 0.0],
            lineWidth=2.5,
            lifeTime=0.2,
            physicsClientId=self.physics_client,
        )

    def _make_obs(self, bins: np.ndarray) -> np.ndarray:
        self._frame_stack.append(bins)
        while len(self._frame_stack) < self.stack_frames:
            self._frame_stack.appendleft(bins)
        dist, ang = self._goal_vector(self.odom_pose)
        max_diag = math.hypot(self.maze.rows, self.maze.cols) * self.cell_size
        return build_observation(
            np.stack(self._frame_stack, axis=0),
            dist / max(max_diag, 1e-6),
            ang,
            self._prev_action[0],
            self._prev_action[1],
        )

    @property
    def latest_sectors(self) -> np.ndarray:
        return self._frame_stack[-1]

    @property
    def latest_goal_distance(self) -> float:
        return self._goal_vector(self.odom_pose)[0]

    def _info(self, min_lidar, *, success=False, collision=False, timeout=False):
        distance, _ = self._goal_vector(self.pose)
        _, angle = self._goal_vector(self.odom_pose)
        return {
            "success": success, "is_success": success,
            "collision": collision, "is_collision": collision, "timeout": timeout,
            "distance": distance, "distance_to_goal": distance, "angle_to_goal": angle,
            "steps": self._steps, "min_lidar": min_lidar, "level": self.level,
            "maze_seed": self._maze_seed, "split": self._episode_split,
            "pose": np.asarray(self.pose), "odom_pose": self.odom_pose,
            "applied_action": np.asarray([self.v, self.w]),
            "speed_factor": self._speed_factor, "noise_std": self._episode_noise,
            "dropout": self._episode_dropout, "delay": self._delay,
            "dead_end_start": self._dead_end_start,
        }

    def _start_pose(self, practice_dead_ends: bool) -> tuple[float, float, float]:
        self._dead_end_start = False
        cell = self.maze.start
        yaw = self.maze.start_heading
        if practice_dead_ends and self.dead_end_start_prob and self.np_random.random() < self.dead_end_start_prob:
            candidates = []
            for position in self.maze.walls:
                if position in (self.maze.start, self._episode_goal):
                    continue
                exits = self.maze.neighbors(*position)
                if len(exits) == 1:
                    candidates.append((position, exits[0][2]))
            if candidates:
                cell, exit_direction = candidates[self.np_random.integers(len(candidates))]
                yaw = DIR_YAW[exit_direction] + math.pi
                self._dead_end_start = True

        x, y = self.maze.cell_center(*cell)
        if self._dead_end_start:
            # Mantiene espacio para girar incluso con cambios de dimensiones.
            available = (self.cell_size - self.wall_thickness) / 2 - self.radius
            offset = min(float(self.np_random.uniform(0.08, 0.16)), available / 2)
            x += math.cos(yaw) * offset
            y += math.sin(yaw) * offset
            yaw += float(self.np_random.uniform(-math.pi / 9, math.pi / 9))
        if self.randomize:
            yaw += float(self.np_random.uniform(-self.start_yaw_noise, self.start_yaw_noise))
        return x, y, yaw

    # ------------------------------------------------------------------ gym API
    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)

        options = options or {}
        self.level = self._next_level
        self._episode_split = options.get("split", self.split)
        if self._episode_split not in self.seed_ranges:
            raise ValueError(f"Split desconocido: {self._episode_split!r}")
        first, last = self.seed_ranges[self._episode_split]
        explicit_seed = options.get("maze_seed")
        self._maze_seed = (
            int(explicit_seed) if explicit_seed is not None
            else int(self.np_random.integers(first, last + 1))
        )
        if not first <= self._maze_seed <= last:
            raise ValueError(f"Semilla {self._maze_seed} fuera de {self._episode_split} [{first}, {last}]")
        if explicit_seed is not None and seed is None:
            self._np_random, self._np_random_seed = gym.utils.seeding.np_random(self._maze_seed)
        if self.level is None:
            rows = int(options.get("rows", self.rows))
            cols = int(options.get("cols", self.cols))
            if min(rows, cols) < 1 or rows * cols < 2:
                raise ValueError("El laberinto requiere al menos dos celdas")
            level_cfg = {
                "rows": rows, "cols": cols,
                "loop_prob": self.env_cfg["maze"]["loop_prob"] if min(rows, cols) >= 5 else 0,
            }
        else:
            level_cfg = self.levels[self.level]
        self.maze = make_level(level_cfg, self._maze_seed, cell_size=self.cell_size)
        self._episode_goal = self.maze.goal
        self._goal_cells = (
            self.maze.cell_distances(self.maze.goal) if level_cfg.get("route_progress") else None
        )
        self._build_walls()
        if self._goal_id is not None:
            gx, gy = self.maze.cell_center(*self._episode_goal)
            p.resetBasePositionAndOrientation(
                self._goal_id, [gx, gy, 0.005], [0, 0, 0, 1], physicsClientId=self.physics_client,
            )
            extent = self.cell_size * max(self.maze.rows, self.maze.cols)
            p.resetDebugVisualizerCamera(
                cameraDistance=extent * 1.35, cameraYaw=0, cameraPitch=-75,
                cameraTargetPosition=[self.maze.cols * self.cell_size / 2,
                                      self.maze.rows * self.cell_size / 2, 0],
                physicsClientId=self.physics_client,
            )

        # Parametros aleatorizados por episodio (domain randomization).
        if self.randomize:
            self._episode_noise = float(self.np_random.uniform(*self.noise_range))
            self._episode_dropout = float(self.np_random.uniform(*self.dropout_range))
            self._speed_factor = float(self.np_random.uniform(*self.speed_range))
            self._odom_drift = float(self.np_random.uniform(*self.drift_range))
            self._delay = int(self.np_random.integers(0, self.action_delay_max + 1))
            offset_x, offset_y = self.np_random.uniform(-self.offset_noise, self.offset_noise, size=2)
        else:
            self._episode_noise = float(self.robot_cfg["lidar"]["noise_std"])
            self._episode_dropout = float(self.robot_cfg["lidar"]["dropout_prob"])
            self._speed_factor = 1.0
            self._odom_drift = 0.0
            self._delay = 0
            offset_x = offset_y = 0.0

        self.lidar.offset_x = float(self.robot_cfg["lidar"]["offset_x"]) + offset_x
        self.lidar.offset_y = float(self.robot_cfg["lidar"]["offset_y"]) + offset_y

        x, y, yaw = self._start_pose(
            self._episode_split == "train" and level_cfg.get("kind", "maze") == "maze"
        )
        self.pose = (x, y, yaw)
        self.odom_pose = self.pose
        self.v = 0.0
        self.w = 0.0
        self._steps = 0
        self._prev_action = np.zeros(2, dtype=np.float32)
        self._action_queue = deque([np.zeros(2, dtype=np.float32)] * self._delay)
        self._visited = {self.cell_at(x, y)}

        self._place_robot(self.pose)
        true_dist, self.latest_scan, bins = self.lidar.scan(
            self.pose,
            noise_std=self._episode_noise,
            dropout_prob=self._episode_dropout,
            rng=self.np_random,
        )
        self._frame_stack.clear()
        for _ in range(self.stack_frames):
            self._frame_stack.append(bins)

        dist, _ = self._goal_vector(self.pose)
        self._d_prev = self._progress_distance(dist)
        self._update_robot_visual()
        obs = self._make_obs(bins)
        return obs, self._info(float(np.min(true_dist)))

    def step(self, action):
        action = np.clip(np.asarray(action, dtype=np.float32).reshape(2), -1.0, 1.0)

        # Retardo de actuacion (domain randomization).
        self._action_queue.append(action)
        applied = self._action_queue.popleft()

        target_v = float(applied[0]) * self.max_v * self._speed_factor
        target_w = float(applied[1]) * self.max_w * self._speed_factor
        dv = float(np.clip(target_v - self.v, -self.max_av * self.dt, self.max_av * self.dt))
        dw = float(np.clip(target_w - self.w, -self.max_aw * self.dt, self.max_aw * self.dt))
        self.v += dv
        self.w += dw

        collision = False
        travel = (abs(self.v) + abs(self.w) * self.radius) * self.dt
        substeps = max(1, math.ceil(travel / min(0.02, self.wall_thickness / 2)))
        dt = self.dt / substeps
        elapsed = 0.0
        for _ in range(substeps):
            x, y, yaw = self.pose
            next_pose = (
                x + self.v * dt * math.cos(yaw + self.w * dt / 2),
                y + self.v * dt * math.sin(yaw + self.w * dt / 2),
                wrap_angle(yaw + self.w * dt),
            )
            self._place_robot(next_pose)
            if self._touches_wall():
                self._place_robot(self.pose)
                collision = True
                break
            self.pose = next_pose
            elapsed += dt

        # Odometria con deriva (solo para el vector meta observado).
        ox, oy, oyaw = self.odom_pose
        middle_yaw = oyaw + self.w * elapsed / 2
        ox += self.v * elapsed * math.cos(middle_yaw)
        oy += self.v * elapsed * math.sin(middle_yaw)
        oyaw = wrap_angle(oyaw + self.w * elapsed + float(self.np_random.normal(0.0, self._odom_drift)))
        self.odom_pose = (ox, oy, oyaw)

        true_dist, self.latest_scan, bins = self.lidar.scan(
            self.pose,
            noise_std=self._episode_noise,
            dropout_prob=self._episode_dropout,
            rng=self.np_random,
        )
        min_lidar = float(np.min(true_dist))

        dist, _ = self._goal_vector(self.pose)
        success = not collision and dist <= self.goal_tolerance
        self._steps += 1
        timeout = self._steps >= self.max_steps

        # ------------------------------- recompensa (documento 01, seccion 5.5)
        progress_distance = self._progress_distance(dist)
        reward = self.r_progress * (self._d_prev - progress_distance)
        reward -= self.r_time
        reward -= self.r_spin * abs(float(applied[1]))
        if min_lidar < self.wall_threshold:
            reward -= self.r_wall * (1.0 - min_lidar / self.wall_threshold)
        if self.front_clearance_penalty and self.v > 0:
            # Margen frontal de 25 cm en un cono de ±20° respecto al chasis.
            cone_rays = self.lidar.n_rays // 18
            front_distance = min(
                true_dist[:cone_rays + 1].min(),
                true_dist[self.lidar.n_rays - cone_rays:].min(initial=self.lidar.max_range),
            )
            approach = max(0.0, 1.0 - float(front_distance) / 0.25)
            reward -= self.front_clearance_penalty * approach * (self.v / self.max_v)

        cell = self.cell_at(*self.pose[:2])
        if cell not in self._visited:
            self._visited.add(cell)
            reward += self.r_new_cell

        if success:
            reward += self.r_goal
        if collision:
            reward += self.r_collision
        terminated = bool(success or collision)
        truncated = bool(timeout and not terminated)
        if truncated:
            reward += self.r_timeout

        self._prev_action = action
        self._d_prev = progress_distance
        obs = self._make_obs(bins)

        info = self._info(min_lidar, success=success, collision=collision, timeout=truncated)

        if self.gui:
            self._update_robot_visual()
            if self.debug_rays:
                self.lidar.debug_draw(self.pose, true_dist)

        return obs, float(reward), terminated, truncated, info

    def render(self):
        if self.gui:
            self._update_robot_visual()

    def close(self):
        try:
            if self.physics_client >= 0 and p.isConnected(self.physics_client):
                p.disconnect(self.physics_client)
        finally:
            self.physics_client = -1
