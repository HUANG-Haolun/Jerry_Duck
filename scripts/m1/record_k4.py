"""Replay CEM plans in KP=4 Mjlab-StandUp-Flat-JDuck and save successful trajectories.
Usage: record_k4.py <out.npz> <down.json> [roll.json] [noise=0.03]
"""
import json
import sys
import numpy as np
import torch
import mjlab_microduck.tasks  # noqa: F401
from mjlab.tasks.registry import load_env_cfg
from mjlab.envs import ManagerBasedRlEnv
from mjlab_microduck.tasks import mdp as M

OUT_NPZ = sys.argv[1]
DOWN_JS = sys.argv[2]
ROLL_JS = sys.argv[3] if len(sys.argv) > 3 and sys.argv[3].endswith(".json") else None
NOISE = float(sys.argv[-1]) if not sys.argv[-1].endswith((".json", ".npz")) else 0.03

N = 512
NK, NP = 4, 10
HOME = np.array([0, 0, 0.25, -0.30, 0.05, 0, 0, 0, 0, 0, 0, -0.25, 0.30, -0.05])
lo = np.array([-2.48, -2.05, -3.73, -1.52, -1.47, -1.50, -1.98, -0.81, -0.30, -0.46, -0.41, -0.44, -2.15, -1.83]) + 0.02
hi = np.array([0.45, 0.48, 0.47, 2.18, 1.85, 1.97, 2.00, 0.64, 0.25, 2.46, 2.15, 3.77, 1.53, 1.52]) - 0.02


def poses(x):
    out = []
    for k in range(NK):
        p = x[k * NP : (k + 1) * NP]
        q = HOME.copy()
        q[1:5] = p[0:4]
        q[10:14] = p[4:8]
        q[5], q[6] = p[8], p[9]
        out.append((np.clip(q, lo, hi), 0.3 + abs(x[NK * NP + k])))
    return out + [(HOME, 1.0)]


def plan(x):
    tr = []
    qc = HOME.copy()
    for g, du in poses(x):
        n = max(1, int(du / 0.02))
        q0 = qc.copy()
        for t in range(n):
            qc = q0 + min(1.0, (t + 1) / (0.6 * n)) * (g - q0)
            tr.append(qc.copy())
    return np.array(tr)


cfg = load_env_cfg("Mjlab-StandUp-Flat-JDuck")
cfg.scene.num_envs = N
cfg.episode_length_s = 30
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

tr = plan(np.array(json.load(open(DOWN_JS))))
if ROLL_JS:
    tr = np.concatenate([plan(np.array(json.load(open(ROLL_JS)))), tr])

T = len(tr) + 200
A = np.zeros((T, 14)) + HOME
A[: len(tr)] = tr
A = torch.tensor(A - HOME, dtype=torch.float32, device=dev)

S_list, AC_list = [], []
for rep in range(4):
    env.reset()
    ids = torch.arange(N, device=dev)
    M.maybe_set_random_prone_orientation(
        env,
        ids,
        prone_prob=1.0,
        face_down_prob=0.0 if ROLL_JS else 1.0,
        side_prob=0.0,
        prone_z_min=0.035,
        prone_z_max=0.114 if ROLL_JS else 0.05,
    )
    for _ in range(25):
        env.step(torch.zeros(N, 14, device=dev))
    drift = torch.zeros(N, 14, device=dev)
    st, ac = [], []
    for t in range(T):
        q = torch.as_tensor(env.sim.data.qpos[:]).clone()
        q[:, :3] = q[:, :3] - env.scene.env_origins
        st.append(torch.cat([q, torch.as_tensor(env.sim.data.qvel[:]).clone()], 1))
        ac.append(A[t].expand(N, 14).clone())
        drift = 0.9 * drift + NOISE * 0.436 * torch.randn(N, 14, device=dev)
        env.step(A[t] + drift)
    z = r.data.root_link_pos_w[:, 2] - env.scene.terrain.env_origins[:, 2]
    g = -r.data.projected_gravity_b[:, 2]
    ok = (z > 0.122) & (g > 0.9)
    print(f"rep {rep}: upright_rate={ok.float().mean():.2f} ({int(ok.sum())}/{N})", flush=True)
    S_list.append(torch.stack(st, 1)[ok][:80])
    AC_list.append(torch.stack(ac, 1)[ok][:80])

S = torch.cat(S_list).cpu().numpy()
AC = torch.cat(AC_list).cpu().numpy()
print(f"recorded {OUT_NPZ}: shape={S.shape}", flush=True)
np.savez(OUT_NPZ, s=S.reshape(-1, S.shape[-1]), a=AC.reshape(-1, 14), L=S.shape[1], nq=env.sim.data.qpos.shape[1])
