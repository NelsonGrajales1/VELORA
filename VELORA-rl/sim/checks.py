"""Comprobaciones del entorno: controlador proporcional a la meta y colision."""

from __future__ import annotations

import numpy as np
from stable_baselines3.common.env_checker import check_env

from sim.maze_env import MazeEnv


def check_simulation():
    corridor = MazeEnv(level=1, split="val", randomize=False)
    procedural = MazeEnv(level=5, split="test")
    fixed_seed = {"maze_seed": 10000}
    try:
        obs, info = corridor.reset(options=fixed_seed)
        assert obs.shape == (293,)
        expected_range = (corridor.cell_size - corridor.wall_thickness) / 2
        assert np.isclose(info["min_lidar"], expected_range, atol=1e-4)
        procedural.reset(options={"maze_seed": 20000})
        np.testing.assert_array_equal(corridor.reset(options=fixed_seed)[0], obs)
        for direction, outcome in ((-1.0, "collision"), (1.0, "success")):
            corridor.reset(options=fixed_seed)
            for _ in range(100):
                _, _, terminated, truncated, info = corridor.step([direction, 0.0])
                if terminated or truncated:
                    break
            assert terminated and info[outcome], info
            assert not corridor._touches_wall()
        corridor.set_level(2)
        assert corridor.level == 1 and corridor.reset()[1]["level"] == 2
        check_env(procedural)
        print("Comprobados LiDAR, clientes independientes, colisión, meta, cambio de nivel y Gymnasium.")
    finally:
        corridor.close()
        procedural.close()


def drive_to_goal(level: int, seed: int, randomize: bool = True, verbose: bool = True):
    env = MazeEnv(level=level, seed=seed, randomize=randomize)
    obs, info = env.reset(seed=seed)
    done = False
    total_r = 0.0
    while not done:
        # Controlador simple con el vector meta de la odometria (sin usar LiDAR).
        dist, ang = env._goal_vector(env.odom_pose)
        v = 0.8 if abs(ang) < 0.8 else 0.2
        w = float(np.clip(1.8 * ang, -1.0, 1.0))
        obs, r, term, trunc, info = env.step([v, w])
        total_r += r
        done = term or trunc
    if verbose:
        print(
            f"level={level} seed={seed} success={info['success']} collision={info['collision']} "
            f"timeout={info['timeout']} steps={info['steps']} ret={total_r:.2f} "
            f"min_lidar={info['min_lidar']:.3f}"
        )
    env.close()
    return info


def ram_wall(level: int = 1, seed: int = 0):
    """Gira en el sitio y avanza hacia la pared para verificar la colision."""
    env = MazeEnv(level=level, seed=seed, randomize=False)
    env.reset(seed=seed)
    info = {}
    # Girar 90 grados y avanzar recto contra la pared lateral.
    for i in range(400):
        action = [0.0, 1.0] if i < 30 else [1.0, 0.0]
        _, _, term, trunc, info = env.step(action)
        if term or trunc:
            break
    print(
        f"ram_wall: collision={info.get('collision')} min_lidar={info.get('min_lidar'):.3f} "
        f"steps={info.get('steps')} pose={info.get('pose')}"
    )
    env.close()


if __name__ == "__main__":
    check_simulation()
