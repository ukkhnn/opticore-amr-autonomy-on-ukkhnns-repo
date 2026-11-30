"""Verify the portable train-only return models and replay their saved golden actions on CPU."""
import numpy as np
from stable_baselines3 import PPO
import torch

from select_candidate import ROOT, freeze_stage, load_candidate_set, sha256_file
from amr_lite.deploy.runtime import PolicyRuntime


def main():
    root = ROOT / "experiments/m6/models"
    paths = set()
    for line in (root / "SHA256SUMS").read_text().splitlines():
        digest, name = line.split("  ", 1)
        if name in paths or sha256_file(root / name) != digest:
            raise ValueError(f"duplicate file or checksum mismatch for {name}")
        paths.add(name)
    stages = ("return-bc-v1", "return-bc-passing-v2")
    seeds = (7, 19, 31, 43, 55)
    roles = ("final.zip", "training.json", "bundle/bundle.json", "bundle/weights.npz", "bundle/golden.npz")
    if paths != {f"{stage}/{seed}/{name}" for stage in stages for seed in seeds for name in roles}:
        raise ValueError("checksum manifest differs from expected model files")
    torch.set_num_threads(1)
    parent = None
    for stage in stages:
        registry = load_candidate_set(f"experiments/m5/candidates/{stage}.json")
        models = freeze_stage(root / stage, registry, "HEAD", seeds, parent)
        parent = {"candidate_set": registry.evidence, "models": models}
        for seed in seeds:
            directory = root / stage / str(seed)
            policy = PolicyRuntime.load(directory / "bundle")
            checkpoint = PPO.load(directory / "final.zip", device="cpu")
            with np.load(directory / "bundle/golden.npz") as golden:
                observations = golden["observations"]
                actions, _ = checkpoint.predict(observations, deterministic=True)
                np.testing.assert_allclose(actions, golden["actions"], rtol=0, atol=1e-5)
                delta = np.max(np.abs(actions - policy.predict_batch(observations)))
                if not delta <= 1e-5:
                    raise ValueError(f"{stage}/{seed} checkpoint and bundle differ by {delta}")
                print(f"{stage}/{seed}: {len(observations)} golden inputs, max action error {delta:.3g}")


if __name__ == "__main__":
    main()
