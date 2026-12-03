"""Nearest-neighbour trajectory DAgger initialization for KP=4 StandUp expert.
Usage: dagger_getup_k4.py <base.pt> <down.npz> <up.npz> <out.pt>
"""
import copy
import sys
import numpy as np
import torch
import mjlab_microduck.tasks  # noqa: F401
from mjlab.tasks.registry import load_env_cfg
from mjlab.envs import ManagerBasedRlEnv
from mjlab_microduck.tasks import mdp as M

BASE_PT, DOWN_NPZ, UP_NPZ, OUT_PT = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]
N = 1024
LOOK = 2

cfg = load_env_cfg("Mjlab-StandUp-Flat-JDuck")
cfg.scene.num_envs = N
cfg.episode_length_s = 40
for k in [k for k in cfg.events if "push" in k]:
    cfg.events[k].interval_range_s = (1e6, 1e6)
for k in ("set_ground_state", "spawn_from_replay"):
    cfg.events.pop(k, None)
cfg.curriculum = {k: v for k, v in cfg.curriculum.items() if "ground_state" not in k and "push" not in k}
for k in list(cfg.terminations):
    if k != "nan_state":
        cfg.terminations.pop(k)

env = ManagerBasedRlEnv(cfg=cfg, device="cuda:0")
r = env.scene["robot"]
dev = env.device
nq = env.sim.data.qpos.shape[1]
servo = torch.tensor([i for i, n in enumerate(r.joint_names) if not n.startswith("passive_")], device=dev)


def feat_from_qpos(qpos):
    w, x, y, z = qpos[:, 3], qpos[:, 4], qpos[:, 5], qpos[:, 6]
    gx = -2 * (x * z - w * y)
    gy = -2 * (y * z + w * x)
    gz = -(1 - 2 * (x * x + y * y))
    return torch.cat([qpos[:, 7:][:, servo], 3 * torch.stack([gx, gy, gz], 1)], 1)


DB_F, DB_A = [], []
for npz_path in (DOWN_NPZ, UP_NPZ):
    f = np.load(npz_path)
    L = int(f["L"])
    S = torch.tensor(f["s"], device=dev).view(-1, L, f["s"].shape[1])
    A = torch.tensor(f["a"], device=dev).view(-1, L, 14)
    Aahead = torch.cat([A[:, LOOK:], A[:, -1:].expand(-1, LOOK, -1)], 1)
    DB_F.append(feat_from_qpos(S[:, :, :nq].reshape(-1, nq)))
    DB_A.append(Aahead.reshape(-1, 14))
DB_F, DB_A = torch.cat(DB_F)[::2], torch.cat(DB_A)[::2]
print("expert db:", DB_F.shape, flush=True)


def expert():
    q = torch.as_tensor(env.sim.data.qpos[:]).clone()
    fq = feat_from_qpos(q)
    out = torch.empty(N, 14, device=dev)
    for i in range(0, N, 256):
        d = torch.cdist(fq[i : i + 256], DB_F)
        out[i : i + 256] = DB_A[d.argmin(1)]
    return out


ck = torch.load(BASE_PT, map_location=dev, weights_only=False)
sd = ck["actor_state_dict"]
mlp = torch.nn.Sequential(
    torch.nn.Linear(61, 512),
    torch.nn.ELU(),
    torch.nn.Linear(512, 256),
    torch.nn.ELU(),
    torch.nn.Linear(256, 128),
    torch.nn.ELU(),
    torch.nn.Linear(128, 14),
).to(dev)
mlp.load_state_dict({k[4:]: v for k, v in sd.items() if k.startswith("mlp.")})
mu, std = sd["obs_normalizer._mean"], sd["obs_normalizer._std"]
norm = lambda o: (o - mu) / (std + 1e-2)
ct = env.command_manager.get_term("twist")


def spawn(kind):
    env.reset()
    ids = torch.arange(N, device=dev)
    if kind != "standing":
        M.maybe_set_random_prone_orientation(
            env,
            ids,
            prone_prob=1.0,
            face_down_prob=1.0 if kind == "face_down" else 0.0,
            side_prob=1.0 if kind == "side" else 0.0,
            prone_z_min=0.035,
            prone_z_max=0.114,
        )
    return env.observation_manager.compute()


def upright():
    z = r.data.root_link_pos_w[:, 2] - env.scene.terrain.env_origins[:, 2]
    g = -r.data.projected_gravity_b[:, 2]
    return ((z > 0.122) & (g > 0.9)).float()


O_buf, A_buf = [], []


def collect(beta, kind, T=850, noise=0.03):
    obs = spawn(kind)
    drift = torch.zeros(N, 14, device=dev)
    for _ in range(T):
        ct.vel_command_b[:] = 0
        o = obs["actor"]
        ea = expert()
        with torch.no_grad():
            pa = mlp(norm(o))
        O_buf.append(o.clone())
        A_buf.append(ea)
        drift = 0.9 * drift + noise * 0.436 * torch.randn(N, 14, device=dev)
        obs, *_ = env.step(beta * ea + (1 - beta) * pa + drift)
    return upright().mean().item()


def fit(steps):
    Oc, Ac = torch.cat(O_buf), torch.cat(A_buf)
    opt = torch.optim.Adam(mlp.parameters(), lr=3e-4)
    loss_val = 0.0
    for _ in range(steps):
        idx = torch.randint(0, len(Oc), (8192,), device=dev)
        loss = ((mlp(norm(Oc[idx])) - Ac[idx]) ** 2).mean()
        opt.zero_grad()
        loss.backward()
        opt.step()
        loss_val = loss.item()
    return loss_val, len(Oc)


for rnd, beta in enumerate((1.0, 0.7, 0.4, 0.2, 0.0, 0.0, 0.0)):
    res = {k: collect(beta, k) for k in ("face_down", "face_up", "side", "standing")}
    loss, n = fit(3000)
    print(
        f"[DAgger-GetUp] round {rnd} beta={beta}: "
        + " ".join(f"{k}={v:.2f}" for k, v in res.items())
        + f" | mse={loss:.5f} data={n}",
        flush=True,
    )
    out_ck = copy.deepcopy(ck)
    for k_, v_ in mlp.state_dict().items():
        out_ck["actor_state_dict"]["mlp." + k_] = v_
    out_ck["iter"] = 0
    torch.save(out_ck, OUT_PT)

for k in ("face_down", "face_up", "side", "standing"):
    obs = spawn(k)
    for _ in range(850):
        ct.vel_command_b[:] = 0
        with torch.no_grad():
            obs, *_ = env.step(mlp(norm(obs["actor"])))
    print(f"[DAgger-GetUp] pure policy {k:9s}: upright={upright().mean().item():.2f}", flush=True)
