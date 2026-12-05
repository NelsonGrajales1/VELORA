"""Exporta la parte determinista (accion media) de PPO a ONNX.

Uso:
    python -m export.export_onnx --model models/<run>/best_model.zip \
        --vecnorm models/<run>/best_vecnormalize.pkl --out models/<run>/policy.onnx
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import torch as th

ROOT = Path(__file__).resolve().parents[1]


class ActorOnly(th.nn.Module):
    """Extrae solo la accion media (deterministica) de la politica SB3."""

    def __init__(self, policy):
        super().__init__()
        self.policy = policy

    def forward(self, obs):
        features = self.policy.extract_features(obs, self.policy.pi_features_extractor)
        latent = self.policy.mlp_extractor.forward_actor(features)
        return self.policy.action_net(latent)


def export_vecnormalize_stats(vecnorm_path: str, out_path: Path) -> dict:
    """Guarda media/varianza/epsilon/clip para replicar VecNormalize en el robot."""
    from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

    from export.dummy_env import make_dummy_vecenv

    dummy = make_dummy_vecenv()
    vec = VecNormalize.load(vecnorm_path, dummy)
    stats = {
        "mean": vec.obs_rms.mean.astype(float).tolist(),
        "var": vec.obs_rms.var.astype(float).tolist(),
        "epsilon": float(vec.epsilon),
        "clip_obs": float(vec.clip_obs),
        "norm_obs": bool(vec.norm_obs),
        "norm_reward": bool(vec.norm_reward),
        "gamma": float(vec.gamma),
    }
    out_path.write_text(json.dumps(stats), encoding="utf-8")
    vec.close()
    return stats


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True)
    ap.add_argument("--vecnorm", default=None)
    ap.add_argument("--out", default=None, help="ruta del .onnx")
    ap.add_argument("--stats-out", default=None, help="ruta del .json de normalizacion")
    ap.add_argument("--check", action="store_true", help="verifica paridad contra PyTorch")
    args = ap.parse_args()

    from stable_baselines3 import PPO

    model_path = Path(args.model)
    out_path = Path(args.out) if args.out else model_path.with_name("policy.onnx")
    stats_path = Path(args.stats_out) if args.stats_out else model_path.with_name("obs_norm.json")

    model = PPO.load(str(model_path), device="cpu")
    policy = model.policy
    policy.eval()
    actor = ActorOnly(policy).eval()

    obs_dim = int(np.prod(policy.observation_space.shape))
    dummy_obs = th.zeros((1, obs_dim), dtype=th.float32)

    th.onnx.export(
        actor,
        dummy_obs,
        str(out_path),
        input_names=["obs"],
        output_names=["action"],
        dynamic_axes={"obs": {0: "batch"}, "action": {0: "batch"}},
        opset_version=17,
        do_constant_folding=True,
        dynamo=False,
    )
    print(f"[export] ONNX -> {out_path}")

    if args.vecnorm:
        stats = export_vecnormalize_stats(args.vecnorm, stats_path)
        print(f"[export] normalizacion -> {stats_path} (dim={len(stats['mean'])})")
    else:
        print("[export] AVISO: sin --vecnorm no se exportaron estadisticas de normalizacion")

    if args.check:
        import onnxruntime as ort

        sess = ort.InferenceSession(str(out_path), providers=["CPUExecutionProvider"])
        rng = np.random.default_rng(0)
        batch = rng.normal(0.0, 1.0, size=(1000, obs_dim)).astype(np.float32)
        with th.no_grad():
            torch_out = actor(th.from_numpy(batch)).numpy()
        onnx_out = sess.run(None, {"obs": batch})[0]
        diff = float(np.max(np.abs(torch_out - onnx_out)))
        print(f"[export] paridad max |PyTorch - ONNX| = {diff:.3e}")
        if diff >= 1e-5:
            raise SystemExit(f"Paridad insuficiente: {diff}")


if __name__ == "__main__":
    main()
