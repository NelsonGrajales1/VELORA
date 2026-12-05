"""Recorre escenarios de VELORA en PyBullet con control por ROS 2."""

import argparse
import json
import math
import os
import subprocess
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
SCENARIOS = {
    "pasillo": (1, "Pasillo recto", 10000, None),
    "curva": (2, "Curva en L", 10000, None),
    "3x3": (3, "Laberinto fijo 3×3", 10000, None),
    "5x5": (4, "Laberinto procedural 5×5", 10000, None),
    "8x8": (5, "Laberinto procedural 8×8", 10000, None),
    "8x8-dificil": (5, "Reto 8×8", 10073, None),
    "10x10": (5, "Laberinto procedural 10×10", 10058, 10),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=("reto", "all", "ppo", *SCENARIOS), default="reto")
    parser.add_argument("--speed", type=float, default=5)
    parser.add_argument("--seed", type=int, help="semilla de validación para el escenario elegido")
    parser.add_argument("--headless", action="store_true", help="ejecuta la demostración por consola")
    args = parser.parse_args()
    if not math.isfinite(args.speed) or args.speed <= 0:
        parser.error("--speed debe ser positiva y finita")
    if args.seed is not None and (args.scenario not in SCENARIOS or not 10000 <= args.seed <= 10099):
        parser.error("--seed requiere un escenario individual y un valor de 10000 a 10099")

    if args.scenario == "all":
        selected = list(SCENARIOS.values())
    elif args.scenario == "reto":
        selected = [SCENARIOS[name] for name in ("8x8-dificil", "10x10")]
    elif args.scenario == "ppo":
        selected = [case for case in SCENARIOS.values() if case[0] <= 3]
    else:
        selected = [SCENARIOS[args.scenario]]

    environment = os.environ.copy()
    environment.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    for level, name, default_seed, size in selected:
        seed = args.seed if args.seed is not None else default_seed
        command = [
            sys.executable, "-m", "ros_velora.launch", "--level", str(level),
            "--split", "val", "--seed", str(seed), "--speed", str(args.speed),
        ]
        if not args.headless:
            command.append("--gui")
        if size is not None:
            command.extend(["--maze-size", str(size)])
        policy = "Navegador con memoria"
        if level <= 3:
            policy = "PPO entrenado"
            base = ROOT / "models" / "windows_curriculum" / f"level{level}"
            command.extend([
                "--model", str(base / "promoted_model.zip"),
                "--vecnormalize", str(base / "promoted_vecnormalize.pkl"),
            ])
        print(f"\n{name} | {policy} | semilla {seed}", flush=True)
        result = subprocess.run(
            command, cwd=ROOT, env=environment, check=False,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace",
        )
        status_line = next(
            (line for line in reversed(result.stdout.splitlines()) if "VELORA_RESULT " in line),
            None,
        )
        if result.returncode or status_line is None:
            print(result.stdout, file=sys.stderr, end="")
            return result.returncode or 1
        status = json.loads(status_line.partition("VELORA_RESULT ")[2])
        if size is not None and (status["rows"], status["cols"]) != (size, size):
            print("El tamaño ejecutado difiere del escenario seleccionado.", file=sys.stderr)
            return 1
        outcome = "Meta alcanzada" if status["success"] else "Colisión" if status["collision"] else "Tiempo agotado"
        print(f"{outcome} | {status['steps']} pasos", flush=True)
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
