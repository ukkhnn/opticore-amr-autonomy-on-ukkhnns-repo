"""Train a direct SB3 actor on persistent-pose station changes and obstructions."""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import platform
import time

import numpy as np
import torch
from stable_baselines3 import PPO
from torch import nn

from amr_lite.deploy.sb3 import export_sb3
from amr_lite.envs.m3_warehouse import environment_config
from amr_lite.envs.m4_curriculum import M4WarehouseEnv
from amr_lite.experiments.manifest import dependency_snapshot, sha256_file


def projection():
    """Linear feature selection folded into the ordinary exported first layer."""
    matrix = np.zeros((4, 296), dtype=np.float32)
    matrix[0, 250:254] = 8 / 4
    matrix[1, 288] = 8
    matrix[2, 289] = matrix[3, 290] = 1
    return matrix


def targets(features):
    front, distance, sin_goal, cos_goal = features.T
    angle = np.arctan2(sin_goal, cos_goal)
    # At an exactly rearward waypoint either turn works. Choose left consistently.
    turn = np.where(angle < -2.65, angle + 2*np.pi, angle)
    turn = np.clip(2.2 * turn / .65, -1, 1)
    speed = np.minimum(1., distance * 2.3 / .68)
    speed = np.minimum(speed, np.clip((1.15 - np.abs(angle)) / .75, -.4, 1))
    # Signed pre-ReLU margins teach three zero motion outputs during a stop.
    margin = np.clip((front - 1.04) / .12, -.7, 1.)
    yaw_margin = np.clip((front - 1.17) / .12, -.7, 1.)
    left = np.maximum(-.3, turn)
    right = np.maximum(-.3, -turn)
    return np.stack((np.minimum(speed, margin), np.minimum(left, yaw_margin),
                     np.minimum(right, yaw_margin)), axis=1).astype(np.float32)


def physical(label):
    motion = np.maximum(label, 0)
    return .68 * motion[:,0], .65 * (motion[:,1] - motion[:,2])


def collect(seed):
    """Roll the demonstrator through aisles with persistent pose across goal changes."""
    rng = np.random.default_rng(seed)
    n = 128
    x = np.zeros(n)
    y = rng.uniform(-.3,.3,n)
    heading = rng.uniform(-np.pi,np.pi,n)
    station = rng.uniform(2.,5.,n)
    goal = station.copy()
    hold_until = rng.uniform(4.,10.,n)
    face = rng.uniform(1.15,1.7,n)
    half_width = rng.uniform(.65,1.,n)
    v, w = np.zeros(n),np.zeros(n)
    switches = 0
    records = []
    beam = np.linspace(-3*np.pi/4,3*np.pi/4,72)[34:38]
    for step in range(900):
        local_x = x + np.sign(goal-x) * np.minimum(np.abs(goal-x),.65)
        bearing = np.arctan2(-y,local_x-x) - heading
        distance = np.hypot(y,local_x-x)
        # Four base-relative front beams hitting a finite temporary obstacle face.
        ray = heading[:,None] + beam
        cos_ray = np.cos(ray)
        ahead = (face-x)[:,None] / np.where(abs(cos_ray)>1e-6,cos_ray,1e-6)
        hit = ((ahead>0) & (np.abs(y[:,None] + ahead*np.sin(ray))<=half_width[:,None])
               & (step*.1 < hold_until[:,None]))
        ranges = np.clip(np.where(hit,ahead,8.) + rng.normal(0,.025,(n,4)),.12,8.)
        features = np.column_stack((ranges.mean(axis=1),distance,np.sin(bearing),np.cos(bearing)))
        records.append(features)
        goal_v,goal_w = physical(targets(features))
        v += np.clip(np.minimum(goal_v,.45)-v,-.18,.1)
        w += np.clip(np.clip(goal_w,-.6,.6)-w,-.15,.15)
        heading += .1*w
        x += .1*v*np.cos(heading)
        y += .1*v*np.sin(heading)
        arrived = np.hypot(x-goal,y)<.10
        switches += int(arrived.sum())
        goal[arrived] = np.where(goal[arrived]>0,0,station[arrived])
    rollout = np.asarray(records,dtype=np.float32).reshape(-1,4)
    # Perturb the visible inputs independently to cover states off the teacher trajectory.
    n = len(rollout)
    front = np.where(rng.random(n)<.65,rng.uniform(.3,1.65,n),rng.uniform(1.65,8.,n))
    angles = rng.uniform(-np.pi,np.pi,n)
    straight = rng.random(n)<.35
    angles[straight] = rng.uniform(-.35,.35,sum(straight))
    varied = np.column_stack((front,rng.uniform(.04,1.4,n),np.sin(angles),np.cos(angles)))
    return np.concatenate((rollout,varied)).astype(np.float32),switches


def train(root, seed):
    out = root / str(seed)
    out.mkdir(parents=True,exist_ok=False)
    started = datetime.now(timezone.utc).isoformat()
    clock = time.perf_counter()
    torch.set_num_threads(1)
    torch.use_deterministic_algorithms(True)
    torch.manual_seed(seed)
    data,switches = collect(seed)
    x = torch.from_numpy(data)
    y = torch.from_numpy(targets(data))
    actor = nn.Sequential(nn.Linear(4,64),nn.ReLU(),nn.Linear(64,64),nn.ReLU(),nn.Linear(64,3))
    optimizer = torch.optim.Adam(actor.parameters(),lr=.002)
    batch_size = 256
    rng = np.random.default_rng(seed+10000)
    for _ in range(768):
        ids = rng.integers(len(x),size=batch_size)
        loss = (actor(x[ids]) - y[ids]).square().mean()
        optimizer.zero_grad()
        loss.backward()
        optimizer.step()
    env = M4WarehouseEnv("m4-train-short")
    try:
        model = PPO("MlpPolicy",env,seed=seed,n_steps=64,batch_size=64,device="cpu",
                    policy_kwargs={"net_arch":{"pi":[64,64,3],"vf":[64,64]},"activation_fn":nn.ReLU})
        net = model.policy.mlp_extractor.policy_net
        with torch.no_grad():
            net[0].weight.copy_(actor[0].weight @ torch.from_numpy(projection()))
            net[0].bias.copy_(actor[0].bias)
            net[2].load_state_dict(actor[2].state_dict())
            net[4].load_state_dict(actor[4].state_dict())
            model.policy.action_net.weight.copy_(torch.tensor([[.68/.75,0.,0.],[0.,.65/1.5,-.65/1.5]]))
            model.policy.action_net.bias.copy_(torch.tensor([-1.,0.]))
        model.save(out/"final.zip")
        model = PPO.load(out/"final.zip",device="cpu")
        obs,_ = env.reset(seed=1000+seed)
        samples = np.tile(obs,(64,1))
        probe = data[rng.integers(len(data),size=len(samples))]
        samples[:,250:254] = probe[:,0,None]/8
        samples[:,288] = probe[:,1]/8
        samples[:,289:291] = probe[:,2:]
        with torch.no_grad():
            speed,yaw = physical(actor(torch.from_numpy(probe)).numpy())
        expected = np.column_stack((speed/.75-1,yaw/1.5)).clip(-1,1)
        np.testing.assert_allclose(expected,model.predict(samples,deterministic=True)[0],rtol=0,atol=1e-5)
        provenance = {"seed":seed,"method":"behavior_cloning","split":"train",
                      "training_source_sha256":sha256_file(Path(__file__)),"supervised_examples":batch_size*768}
        error = export_sb3(model,out/"final.zip",out/"bundle",environment_config(),samples,provenance)
    finally:
        env.close()
    result = {**provenance,"started_at_utc":started,"finished_at_utc":datetime.now(timezone.utc).isoformat(),
              "training_wall_seconds":time.perf_counter()-clock,"cpu_threads":1,"platform":platform.platform(),
              "dependencies":dependency_snapshot(),"collected_demo_states":len(data)//2,"goal_switches":switches,
              "state_coverage_samples":len(data)//2,"optimizer_steps":768,"batch_size":batch_size,
              "checkpoint_sha256":sha256_file(out/"final.zip"),"numpy_golden_max_abs_error":error}
    (out/"training.json").write_text(json.dumps(result,indent=2)+"\n")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out",type=Path,required=True)
    parser.add_argument("--seed",type=int,required=True)
    args = parser.parse_args()
    print(json.dumps(train(args.out,args.seed)),flush=True)


if __name__=="__main__":
    main()
