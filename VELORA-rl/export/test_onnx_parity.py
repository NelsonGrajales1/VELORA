"""Verifica que ONNX + normalizacion == PyTorch (documento 03, H2).

Recorre la misma secuencia de observaciones con `PolicyRunner` (ONNX) y con la
politica SB3 en PyTorch, comparando la accion final. El runner conserva el
historial de frames y la accion previa, de modo que se prueba tambien el
preprocesamiento y el apilado.

Uso:
    python -m export.test_onnx_parity --model models/<run>/best_model.zip \
        --onnx models/<run>/policy.onnx --norm models/<run>/obs_norm.json
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
import torch as th


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True)
    ap.add_argument("--onnx", required=True)
    ap.add_argument("--norm", required=True)
    ap.add_argument("--samples", type=int, default=1000)
    ap.add_argument("--rows", type=int, default=8)
    ap.add_argument("--cols", type=int, default=8)
    ap.add_argument("--tol", type=float, default=1e-5)
    args = ap.parse_args()

    from stable_baselines3 import PPO

    from export.export_onnx import ActorOnly
    from export.policy_runner import PolicyRunner

    model = PPO.load(args.model, device="cpu")
    actor = ActorOnly(model.policy).eval()
    runner = PolicyRunner(args.onnx, args.norm, maze_rows=args.rows, maze_cols=args.cols)

    rng = np.random.default_rng(0)
    diffs = []

    for _ in range(args.samples):
        raw = rng.uniform(runner.min_range, runner.max_range, size=runner.n_rays).astype(
            np.float32
        )
        dist = float(rng.uniform(0.0, runner.goal_scale))
        angle = float(rng.uniform(-np.pi, np.pi))

        runner.act(raw, dist, angle)
        action = runner.last_action

        with th.no_grad():
            ref = actor(
                th.from_numpy(runner.last_obs_normalized[None, :].astype(np.float32))
            ).numpy()[0]
        ref = np.clip(ref, -1.0, 1.0)

        diffs.append(np.max(np.abs(action - ref)))

    diff = float(np.max(diffs))
    print(
        f"max |accion ONNX - accion PyTorch| = {diff:.3e} "
        f"sobre {args.samples} muestras"
    )
    if not np.isfinite(diff) or diff >= args.tol:
        raise SystemExit(f"Paridad insuficiente (>= {args.tol})")


if __name__ == "__main__":
    main()
