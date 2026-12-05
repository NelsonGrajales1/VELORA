"""Verificacion automatica del Bloque E (primer entrenamiento PPO).

Comprueba:
  E1 el entorno se genera con `level=1` (pasillo recto) y niveles 2/3;
  E2 existe `train_ppo.py` y el log de entrenamiento;
  E3 TensorBoard, monitor CSV y checkpoints cada ~100k pasos;
  E4 exito >= 90 % en el nivel 1;
  E5 cinco trayectorias de la politica entrenada;
  E6 comportamiento limpio (sin giros descontrolados ni choques);
  E7 exito >= 50 % en el laberinto 3x3 (nivel 3).

Uso:
    python -m eval.verify_block_e
    python eval/verify_block_e.py
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path

try:
    from sim.maze_env import MazeEnv
    from .evaluate_policy import default_seeds
except ImportError:  # ejecucion directa: python eval/verify_block_e.py
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from sim.maze_env import MazeEnv
    from eval.evaluate_policy import default_seeds

ROOT_DIR = Path(__file__).resolve().parents[1]
LOGS_DIR = ROOT_DIR / "logs"
MODELS_DIR = ROOT_DIR / "models"
TRAIN_SCRIPT = ROOT_DIR / "train" / "train_ppo.py"


class Checker:
    def __init__(self) -> None:
        self.failures: list[str] = []

    def check(self, name: str, condition: bool, detail: str = "") -> None:
        status = "PASS" if condition else "FAIL"
        print(f"[{status}] {name}" + (f"  ({detail})" if detail else ""))
        if not condition:
            self.failures.append(name)


def _read_csv(path: Path) -> list[dict[str, str]]:
    with path.open("r", encoding="utf-8", newline="") as handle:
        return list(csv.DictReader(handle))


def _read_summary(path: Path) -> dict[str, str]:
    rows = _read_csv(path)
    return rows[0] if rows else {}


def _rate(rows: list[dict[str, str]], key: str) -> float:
    return sum(int(row[key]) for row in rows) / max(len(rows), 1)


def _float(summary: dict[str, str], key: str, default: float = float("inf")) -> float:
    try:
        return float(summary[key])
    except (KeyError, TypeError, ValueError):
        return default


def _check_level_1(checker: Checker) -> None:
    env = MazeEnv(level=1, split="val")
    try:
        obs, info = env.reset(
            options={"maze_seed": default_seeds("val", 1)[0], "split": "val"}
        )
        maze = env.maze
        checker.check(
            "E1 el entorno acepta level=1 y devuelve 293 observaciones",
            obs.shape == (293,),
            f"obs={obs.shape}",
        )
        checker.check(
            "E1 level=1 es un pasillo recto de una fila con la meta al final",
            maze is not None
            and maze.rows == 1
            and maze.cols >= 2
            and info["level"] == 1
            and maze.goal == (0, maze.cols - 1)
            and maze.start_heading is not None,
            f"{maze.rows if maze else '?'}x{maze.cols if maze else '?'}, "
            f"meta={maze.goal if maze else None}",
        )
        checker.check(
            "E1 la meta esta en linea recta al este del inicio",
            maze is not None
            and abs(math.degrees(maze.start_heading or 0.0)) < 1e-6,
            f"heading={math.degrees(maze.start_heading or 0.0):.1f} deg",
        )
    finally:
        env.close()

    for level in (2, 3):
        env = MazeEnv(level=level, split="val")
        try:
            _, info = env.reset()
            checker.check(
                f"E1 el entorno acepta level={level}",
                info["level"] == level and env.maze is not None,
                f"filas={env.maze.rows if env.maze else '?'} "
                f"columnas={env.maze.cols if env.maze else '?'}",
            )
        finally:
            env.close()


def _check_artifacts(checker: Checker) -> None:
    checker.check("E2 existe train/train_ppo.py", TRAIN_SCRIPT.exists(), str(TRAIN_SCRIPT))
    log_path = LOGS_DIR / "train_level1.log"
    checker.check(
        "E2 existe el log de entrenamiento de nivel 1",
        log_path.exists() and log_path.stat().st_size > 1000,
        f"{log_path} ({log_path.stat().st_size if log_path.exists() else 0} bytes)",
    )

    model_path = MODELS_DIR / "level1" / "ppo_level1_final.zip"
    vec_path = MODELS_DIR / "level1" / "ppo_level1_vecnormalize.pkl"
    checker.check("E2 existe el modelo final de nivel 1", model_path.exists(), str(model_path))
    checker.check(
        "E2 existe la normalizacion VecNormalize de nivel 1",
        vec_path.exists(),
        str(vec_path),
    )

    event_files = sorted((LOGS_DIR / "tensorboard").rglob("events.out.tfevents.*"))
    checker.check(
        "E3 TensorBoard tiene eventos de entrenamiento",
        len(event_files) > 0,
        f"{len(event_files)} archivos de eventos",
    )
    monitor_files = sorted((LOGS_DIR / "monitor" / "level1").glob("monitor_*.csv"))
    checker.check(
        "E3 hay un Monitor CSV por entorno",
        len(monitor_files) >= 4,
        f"{len(monitor_files)} archivos",
    )
    checkpoints = sorted((MODELS_DIR / "level1" / "checkpoints").glob("*_steps.zip"))
    checkpoint_vecs = sorted(
        (MODELS_DIR / "level1" / "checkpoints").glob("*vecnormalize*.pkl")
    )
    checker.check(
        "E3 hay al menos un checkpoint de politica",
        len(checkpoints) >= 1,
        f"{len(checkpoints)} checkpoints",
    )
    checker.check(
        "E3 los checkpoints guardan VecNormalize",
        len(checkpoint_vecs) >= len(checkpoints) and len(checkpoint_vecs) >= 1,
        f"{len(checkpoint_vecs)} archivos de normalizacion",
    )


def _check_level_1_results(checker: Checker) -> None:
    results_path = LOGS_DIR / "ppo_level1_results.csv"
    summary_path = LOGS_DIR / "ppo_level1_summary.csv"
    checker.check(
        "E4 existe logs/ppo_level1_results.csv",
        results_path.exists(),
        str(results_path),
    )
    checker.check(
        "E4 existe logs/ppo_level1_summary.csv",
        summary_path.exists(),
        str(summary_path),
    )
    if not results_path.exists() or not summary_path.exists():
        return

    rows = _read_csv(results_path)
    summary = _read_summary(summary_path)
    success = _rate(rows, "success")
    checker.check(
        "E4 exito >= 90 % en el nivel 1",
        success >= 0.90,
        f"exito={success * 100:.1f}% ({len(rows)} episodios)",
    )
    checker.check(
        "E4 el resumen coincide con los episodios",
        abs(_float(summary, "success_rate", -1.0) - success) < 1e-3,
        f"resumen={_float(summary, 'success_rate', -1.0):.4f}",
    )

    trajectory_paths = [
        LOGS_DIR / f"block_e_trajectory_{index}.png" for index in range(1, 6)
    ]
    checker.check(
        "E5 existen 5 trayectorias de la politica",
        all(path.exists() and path.stat().st_size > 10_000 for path in trajectory_paths),
        f"{sum(path.exists() for path in trajectory_paths)}/5 archivos",
    )

    collision = _rate(rows, "collision")
    rotation = _float(summary, "avg_total_abs_rotation")
    max_rotation = _float(summary, "avg_max_abs_rotation")
    checker.check(
        "E6 colisiones <= 10 % en nivel 1",
        collision <= 0.10,
        f"colision={collision * 100:.1f}%",
    )
    checker.check(
        "E6 sin giros descontrolados (rotacion media total < 40 rad)",
        rotation < 40.0,
        f"rotacion={rotation:.2f} rad, max={max_rotation:.2f} rad",
    )
    checker.check(
        "E6 el robot no se queda quieto (tiempo medio < 500 pasos)",
        _float(summary, "avg_steps") < 500.0,
        f"pasos={_float(summary, 'avg_steps'):.1f}",
    )


def _check_level_2(checker: Checker) -> None:
    results_path = LOGS_DIR / "ppo_level2_results.csv"
    summary_path = LOGS_DIR / "ppo_level2_summary.csv"
    model_path = MODELS_DIR / "level2" / "ppo_level2_final.zip"
    checker.check(
        "E7 existe el modelo de nivel 2",
        model_path.exists(),
        str(model_path),
    )
    checker.check(
        "E7 existe logs/ppo_level2_results.csv",
        results_path.exists(),
        str(results_path),
    )
    checker.check(
        "E7 existe logs/ppo_level2_summary.csv",
        summary_path.exists(),
        str(summary_path),
    )
    if not results_path.exists():
        return

    rows = _read_csv(results_path)
    success = _rate(rows, "success")
    checker.check(
        "E7 exito >= 50 % en la curva en L (nivel 2)",
        success >= 0.50,
        f"exito={success * 100:.1f}% ({len(rows)} episodios)",
    )
    level2_trajectories = [
        LOGS_DIR / f"block_e_level2_trajectory_{index}.png" for index in range(1, 6)
    ]
    checker.check(
        "E7 hay 5 trayectorias del nivel 2",
        all(path.exists() and path.stat().st_size > 10_000 for path in level2_trajectories),
        f"{sum(path.exists() for path in level2_trajectories)}/5 archivos",
    )


def _check_level_3(checker: Checker) -> None:
    results_path = LOGS_DIR / "ppo_level3_results.csv"
    summary_path = LOGS_DIR / "ppo_level3_summary.csv"
    model_path = MODELS_DIR / "level3" / "ppo_level3_final.zip"
    checker.check(
        "E7 existe el modelo de nivel 3",
        model_path.exists(),
        str(model_path),
    )
    checker.check(
        "E7 existe logs/ppo_level3_results.csv",
        results_path.exists(),
        str(results_path),
    )
    checker.check(
        "E7 existe logs/ppo_level3_summary.csv",
        summary_path.exists(),
        str(summary_path),
    )
    if not results_path.exists() or not summary_path.exists():
        return

    rows = _read_csv(results_path)
    success = _rate(rows, "success")
    checker.check(
        "E7 exito >= 50 % en laberintos 3x3 faciles",
        success >= 0.50,
        f"exito={success * 100:.1f}% ({len(rows)} episodios)",
    )
    level3_trajectories = [
        LOGS_DIR / f"block_e_level3_trajectory_{index}.png" for index in range(1, 6)
    ]
    checker.check(
        "E7 hay 5 trayectorias del nivel 3",
        all(path.exists() and path.stat().st_size > 10_000 for path in level3_trajectories),
        f"{sum(path.exists() for path in level3_trajectories)}/5 archivos",
    )


def main() -> int:
    parser = argparse.ArgumentParser(description="Verificacion del Bloque E")
    parser.add_argument("--run", type=Path, help="corrida del currículo que se desea verificar")
    parser.add_argument("--episodes", type=int, default=10)
    args = parser.parse_args()
    if not 1 <= args.episodes <= 200:
        parser.error("--episodes debe estar entre 1 y 200")

    checker = Checker()
    _check_level_1(checker)
    if args.run:
        _check_curriculum_run(checker, args.run, args.episodes)
    else:
        _check_artifacts(checker)
        _check_level_1_results(checker)
        _check_level_2(checker)
        _check_level_3(checker)

    print()
    if checker.failures:
        print(f"FALLARON {len(checker.failures)} comprobaciones:")
        for failure in checker.failures:
            print(f"  - {failure}")
        print("\nVerifica una corrida actual con --run models/<corrida>.")
        return 1
    print("Bloque E verificado: todas las comprobaciones pasaron.")
    return 0


def _check_curriculum_run(checker: Checker, run: Path, episodes: int) -> None:
    from stable_baselines3 import PPO

    from eval.evaluate_policy import build_eval_normalizer, run_episode

    event_files = list((LOGS_DIR / run.name).rglob("events.out.tfevents.*"))
    checker.check("E3 la corrida tiene eventos de TensorBoard", bool(event_files))
    for level, target in ((1, 0.90), (2, 0.50), (3, 0.50)):
        directory = run / f"level{level}"
        model_path = directory / "promoted_model.zip"
        stats_path = directory / "promoted_vecnormalize.pkl"
        ready = model_path.is_file() and stats_path.is_file()
        checker.check(f"Nivel {level}: modelo y normalización guardados", ready, str(directory))
        if not ready:
            continue
        model = PPO.load(model_path, device="cpu")
        normalizer = build_eval_normalizer(stats_path, level, 3, 3, "test")
        env = MazeEnv(level=level, split="test")
        try:
            def predict(obs):
                return model.predict(normalizer.normalize_obs(obs), deterministic=True)[0]

            outcomes = [
                run_episode(env, predict, seed, "test")
                for seed in default_seeds("test", episodes)
            ]
        finally:
            env.close()
            normalizer.close()
        rate = _rate(outcomes, "success")
        collision = _rate(outcomes, "collision")
        checker.check(f"Nivel {level}: éxito >= {target:.0%}", rate >= target, f"{rate:.0%}")
        checker.check(f"Nivel {level}: colisiones <= 10 %", collision <= 0.10, f"{collision:.0%}")


if __name__ == "__main__":
    raise SystemExit(main())
