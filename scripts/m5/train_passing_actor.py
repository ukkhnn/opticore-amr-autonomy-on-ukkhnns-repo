"""Distill train-only passing demonstrations alongside the station-return actor."""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import time

import numpy as np
from stable_baselines3 import PPO
import torch
from torch import nn

from amr_lite.deploy.runtime import PolicyRuntime
from amr_lite.deploy.sb3 import export_sb3
from amr_lite.envs.m3_variation import measured_variation
from amr_lite.envs.m3_warehouse import DynamicsProfile, M3WarehouseEnv, environment_config
from amr_lite.experiments.manifest import dependency_snapshot, sha256_file
from evaluate_transfer import TransferEnv

# History, lidar and the goal/velocity/path terms are the only actor inputs.
# Object poses and velocities are available exclusively to the demonstrator.
INDICES = np.r_[10:62, 226:278, 288:296]
CENTRE = np.r_[np.ones(104), np.zeros(8)].astype(np.float32)
SCALE = np.r_[np.full(104, 3.), np.ones(8)].astype(np.float32)
HIDDEN = 64


def teach(obs, env, base_action):
    box = env.geometry.box
    if box is None:
        return base_action, False
    x0, y0, x1, y1 = box
    if max(y1-y0, x1-x0) > .9:
        return base_action, False
    robot = env.robot
    relative_heading = math.atan2(obs[-2], obs[-1])
    bearing = robot.theta + relative_heading
    dx, dy = (x1+x0)/2 - robot.x, (y1+y0)/2 - robot.y
    c, s = math.cos(bearing), math.sin(bearing)
    along = c * dx + s * dy
    cross = obs[-3] * 2
    actor_cross = cross - s * dx + c * dy
    if not (-1.2 < along < 6.0 and abs(actor_cross) < .85 and abs(relative_heading) < 1.6):
        return base_action, False
    offset = min(1., (6. - along) / 2.) * 1.15
    turn = relative_heading + math.atan2(-offset - cross, 1.)
    turn = math.remainder(turn, math.tau)
    speed = .68 * max(.2, 1. - abs(turn) / 1.5)
    yaw = np.clip(2.3 * turn, -.85, .85)
    return np.array([speed/.75 - 1, yaw/1.5], dtype=np.float32), True


def collect(base, learner, specs, seed):
    observations, changes, active, episodes = [], [], [], []
    for index, (case, variant) in enumerate(specs):
        sensor_seed = seed * 1000 + 17 * index + 87 * variant
        rng = np.random.default_rng(sensor_seed)
        profile = measured_variation(rng) if variant % 2 else DynamicsProfile()
        if case.startswith("train-"):
            env = M3WarehouseEnv(case, profile)
        else:
            env = TransferEnv(case, profile)
        try:
            # Development-only path/time perturbations keep the policy from
            # learning a fixed time/location for a passing maneuver.
            if case in ("train-crossing", "train-headon") and variant:
                env.geometry.positions = env.geometry.positions + rng.uniform(-.3, .3, 2)
                env.geometry.times = env.geometry.times * rng.uniform(.85, 1.15)
            obs, _ = env.reset(seed=sensor_seed)
            prior = []
            while True:
                proposal = base.predict(obs)
                label, passing = teach(obs, env, proposal)
                observations.append(obs.copy())
                changes.append(label - proposal)
                active.append(passing)
                prior.append(passing)
                action = label if learner is None else learner(obs, proposal)
                obs, _, end, truncated, info = env.step(action)
                if end or truncated:
                    break
            episodes.append({"case": case, "variant": variant, "sensor_seed": sensor_seed,
                             "outcome": info["disposition"], "ticks": len(prior),
                             "passing_labels": sum(prior)})
        finally:
            env.close()
    return np.stack(observations), np.stack(changes), np.array(active), episodes


def labelled_gates(deltas):
    # Positive/negative corrections get separate rectified heads. Inactive
    # gates fit a negative margin to preserve exact zeros at stationary states.
    values = np.column_stack((deltas[:, 0], -deltas[:, 0], deltas[:, 1], -deltas[:, 1]))
    return np.where(values > .005, values, -.15).astype(np.float32)


def fit(net, optimizer, rng, banks):
    all_x = np.concatenate([d[0] for d in banks])
    all_y = np.concatenate([d[1] for d in banks])
    active = np.concatenate([d[2] for d in banks])
    pos, neg = np.flatnonzero(active), np.flatnonzero(~active)
    x = torch.from_numpy((all_x[:, INDICES] - CENTRE) * SCALE)
    y = torch.from_numpy(labelled_gates(all_y))
    for _ in range(900):
        ids = np.r_[rng.choice(pos, 96),rng.choice(neg, 160)]
        loss = (net(x[ids]) - y[ids]).square().mean()
        optimizer.zero_grad()
        loss.backward()
        optimizer.step()


def combined_actor(parent, aux, env, seed):
    # The two trained branches share one ordinary dense network in the
    # exported bundle. The physical action is the clipped sum of their outputs.
    model = PPO("MlpPolicy", env, seed=seed, device="cpu", n_steps=64, batch_size=64,
                policy_kwargs={"net_arch": {"pi": [64+HIDDEN, 64+HIDDEN, 7], "vf": [64, 64]},
                               "activation_fn": nn.ReLU})
    net = model.policy.mlp_extractor.policy_net
    base_net = parent.policy.mlp_extractor.policy_net
    net[0].weight.zero_()
    net[0].weight[:64].copy_(base_net[0].weight)
    net[0].bias[:64].copy_(base_net[0].bias)
    scaled = aux[0].weight * torch.from_numpy(SCALE)
    net[0].weight[64:, INDICES] = scaled
    net[0].bias[64:].copy_(aux[0].bias - scaled @ torch.from_numpy(CENTRE))
    for index, size in ((2, 64), (4, 3)):
        net[index].weight.zero_()
        net[index].weight[:size,:64].copy_(base_net[index].weight)
        net[index].weight[size:,64:].copy_(aux[index].weight)
        net[index].bias[:size].copy_(base_net[index].bias)
        net[index].bias[size:].copy_(aux[index].bias)
    model.policy.action_net.weight[:,:3].copy_(parent.policy.action_net.weight)
    model.policy.action_net.bias.copy_(parent.policy.action_net.bias)
    model.policy.action_net.weight[:,3:].copy_(torch.tensor([[1., -1., 0., 0.], [0., 0., 1., -1.]]))
    return model


def train(parent_root, out_root, seed):
    out = out_root / str(seed)
    out.mkdir(parents=True,exist_ok=False)
    start = datetime.now(timezone.utc).isoformat()
    clock = time.perf_counter()
    torch.set_num_threads(1)
    torch.use_deterministic_algorithms(True)
    torch.manual_seed(seed+401)
    rng = np.random.default_rng(seed+405)
    directory = parent_root / str(seed)
    parent = PPO.load(directory/"final.zip",device="cpu")
    base = PolicyRuntime.load(directory/"bundle")
    aux = nn.Sequential(nn.Linear(len(INDICES), HIDDEN), nn.ReLU(), nn.Linear(HIDDEN,HIDDEN),
                        nn.ReLU(), nn.Linear(HIDDEN,4))
    optimizer = torch.optim.Adam(aux.parameters(), lr=.001)
    def learner(obs, action):
        with torch.no_grad():
            output = aux(torch.from_numpy((obs[INDICES] - CENTRE) * SCALE)).relu().numpy()
        return np.clip(action + output[::2] - output[1::2], -1, 1)

    # Pure teacher, unmodified parent on the same class of hazards, and a
    # DAgger pass on model-generated states. All episodes use train geometry.
    common = ["train-headon", "train-crossing"]
    teacher_cases = [(name, v) for v in range(4) for name in common]
    teacher_cases += [(name, 0) for name in ("train-static","train-blockage","blockage","sequence")]
    banks = [collect(base, None, teacher_cases, seed),
             collect(base, lambda obs, action: action, [(name, 4) for name in common], seed)]
    fit(aux, optimizer, rng, banks)
    banks.append(collect(base, learner, [(name, 5) for name in common] + [("sequence",1),("blockage",1)], seed))
    fit(aux, optimizer, rng, banks)
    probe = np.concatenate([b[0] for b in banks])
    probe = probe[rng.integers(len(probe), size=96)]
    env = M3WarehouseEnv("train-static")
    try:
        with torch.no_grad():
            model = combined_actor(parent, aux, env, seed)
        model.save(out/"final.zip")
        model = PPO.load(out/"final.zip",device="cpu")
        expected = np.stack([learner(obs,base.predict(obs)) for obs in probe])
        np.testing.assert_allclose(model.predict(probe,deterministic=True)[0],expected,rtol=0,atol=1e-5)
        provenance = {"method": "behavior_cloning_dagger", "split": "train", "seed": seed,
                      "parent_bundle_sha256": sha256_file(directory/"bundle/bundle.json"),
                      "training_source_sha256": sha256_file(Path(__file__))}
        error = export_sb3(model,out/"final.zip",out/"bundle",environment_config(),probe,provenance)
    finally:
        env.close()
    result = {**provenance, "started_at_utc": start, "finished_at_utc": datetime.now(timezone.utc).isoformat(),
              "training_wall_seconds": time.perf_counter()-clock, "cpu_threads": 1,
              "dependencies":dependency_snapshot(), "episodes": [e for bank in banks for e in bank[3]],
              "optimizer_steps": 1800, "batch_size":256, "supervised_examples":1800*256,
              "checkpoint_sha256":sha256_file(out/"final.zip"),"numpy_golden_max_abs_error":error}
    (out/"training.json").write_text(json.dumps(result,indent=2)+"\n")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--parent-runs",type=Path,required=True)
    parser.add_argument("--out",type=Path,required=True)
    parser.add_argument("--seed",type=int,required=True)
    args = parser.parse_args()
    print(train(args.parent_runs,args.out,args.seed)["checkpoint_sha256"],flush=True)
