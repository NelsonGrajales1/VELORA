"""Verificacion automatica del Bloque D (lineas base).

Comprueba:
  D1 politica aleatoria: exito ~0% en laberintos 3x3;
  D2 seguidor de pared: exito >= 90% en laberintos 3x3;
  D3 tabla de resultados de 100 laberintos val 5x5;
  D4 grafica de trayectoria de un episodio exitoso.

Uso:
    python -m eval.verify_block_d
    python eval/verify_block_d.py --workers 4
"""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

try:
    from .evaluate_baselines import LOGS_DIR, default_seeds, run_policy
except ImportError:  # ejecucion directa: python eval/verify_block_d.py
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from eval.evaluate_baselines import LOGS_DIR, default_seeds, run_policy


class Checker:
    def __init__(self) -> None:
        self.failures: list[str] = []

    def check(self, name: str, condition: bool, detail: str = "") -> None:
        status = "PASS" if condition else "FAIL"
        print(f"[{status}] {name}" + (f"  ({detail})" if detail else ""))
        if not condition:
            self.failures.append(name)


def _rate(results: list[dict], key: str) -> float:
    return sum(int(item[key]) for item in results) / max(len(results), 1)


def _read_csv(path: Path) -> list[dict[str, str]]:
    with path.open("r", encoding="utf-8", newline="") as handle:
        return list(csv.DictReader(handle))


def main() -> int:
    parser = argparse.ArgumentParser(description="Verificacion del Bloque D")
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--episodes", type=int, default=20)
    args = parser.parse_args()

    checker = Checker()
    seeds = default_seeds("val", args.episodes)

    print(f"D1: politica aleatoria en {args.episodes} laberintos 3x3...")
    random_results = run_policy(
        "random", seeds, "val", 3, 3, None, args.workers
    )
    random_success = _rate(random_results, "success")
    checker.check(
        "D1 exito de la politica aleatoria <= 5%",
        random_success <= 0.05,
        f"exito={random_success * 100:.1f}% ({len(random_results)} episodios)",
    )

    print(f"D2: seguidor de pared en {args.episodes} laberintos 3x3...")
    wall_results = run_policy(
        "wall_follower", seeds, "val", 3, 3, None, args.workers
    )
    wall_success = _rate(wall_results, "success")
    checker.check(
        "D2 exito del seguidor de pared >= 90% en 3x3",
        wall_success >= 0.90,
        f"exito={wall_success * 100:.1f}% ({len(wall_results)} episodios)",
    )
    checker.check(
        "D2 el seguidor de pared supera claramente al azar",
        wall_success >= random_success + 0.50,
        f"pared={wall_success * 100:.1f}% azar={random_success * 100:.1f}%",
    )

    # D3: valida la tabla completa generada por evaluate_baselines.py.
    results_path = LOGS_DIR / "baseline_results.csv"
    summary_path = LOGS_DIR / "baseline_summary.csv"
    checker.check(
        "D3 existe logs/baseline_results.csv",
        results_path.exists(),
        str(results_path),
    )
    checker.check(
        "D3 existe logs/baseline_summary.csv",
        summary_path.exists(),
        str(summary_path),
    )
    if results_path.exists():
        rows = _read_csv(results_path)
        random_rows = [row for row in rows if row["policy"] == "random"]
        wall_rows = [row for row in rows if row["policy"] == "wall_follower"]
        checker.check(
            "D3 tabla con 50 episodios aleatorios y 100 de pared",
            len(random_rows) == 50 and len(wall_rows) == 100,
            f"random={len(random_rows)} pared={len(wall_rows)} total={len(rows)}",
        )
        checker.check(
            "D3 la tabla es de laberintos val 5x5",
            all(
                row["split"] == "val"
                and row["rows"] == "5"
                and row["cols"] == "5"
                for row in wall_rows
            ),
            "split=val, rows=5, cols=5",
        )
        if wall_rows:
            wall_rate = sum(int(row["success"]) for row in wall_rows) / len(wall_rows)
            checker.check(
                "D3 el seguidor de pared resuelve una parte de los 5x5",
                wall_rate > 0.40,
                f"exito={wall_rate * 100:.1f}% ({len(wall_rows)} episodios)",
            )

    trajectory_path = LOGS_DIR / "block_d_trajectory.png"
    checker.check(
        "D4 existe logs/block_d_trajectory.png",
        trajectory_path.exists() and trajectory_path.stat().st_size > 10_000,
        f"{trajectory_path} ({trajectory_path.stat().st_size if trajectory_path.exists() else 0} bytes)",
    )

    print()
    if checker.failures:
        print(f"FALLARON {len(checker.failures)} comprobaciones:")
        for failure in checker.failures:
            print(f"  - {failure}")
        print(
            "\nSi faltan los artefactos del Bloque D, ejecuta primero:\n"
            "  python -m eval.evaluate_baselines"
        )
        return 1
    print("Bloque D verificado: todas las comprobaciones pasaron.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
