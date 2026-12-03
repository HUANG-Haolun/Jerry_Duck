"""Robust get-up keyframe search in Mjlab-StandUp-Flat-JDuck under KP=4, 1.4 Nm.
Usage: cem_k4.py <down|roll> <out.json> [noise=0.03] [gens=40] [init.json]
"""
import json
import sys
import numpy as np
import torch
import mjlab_microduck.tasks  # noqa: F401
from mjlab.tasks.registry import load_env_cfg
from mjlab.envs import ManagerBasedRlEnv
from mjlab_microduck.tasks import mdp as M

MODE = sys.argv[1]
ROLL = (MODE == "roll")
START = "up" if ROLL else MODE
OUT_JSON = sys.argv[2]
NOISE = float(sys.argv[3]) if len(sys.argv) > 3 else 0.03
GENS = int(sys.argv[4]) if len(sys.argv) > 4 else 40
INIT_JSON = sys.argv[5] if len(sys.argv) > 5 else None

P, E = 32, 32
N = P * E
NK, NP = 4, 10
HOME = np.array([0, 0, 0.25, -0.30, 0.05, 0, 0, 0, 0, 0, 0, -0.25, 0.30, -0.05])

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


FD_SIGN = 1.0
if ROLL:
    env.reset()
    ids = torch.arange(N, device=dev)
    M.maybe_set_random_prone_orientation(
        env, ids, prone_prob=1.0, face_down_prob=1.0, side_prob=0.0, prone_z_min=0.035, prone_z_max=0.05
    )
    for _ in range(25):
        env.step(torch.zeros(N, 14, device=dev))
    FD_SIGN = float(torch.sign(r.data.projected_gravity_b[:, 0].mean()))
    print("face-down gravity_x sign:", FD_SIGN, flush=True)


def evaluate(X):
    trs = [plan(x) for x in X]
    T = max(len(t) for t in trs) + 75
    A = np.zeros((P, T, 14)) + HOME
    for i, t in enumerate(trs):
        A[i, : len(t)] = t
    A = torch.tensor(A - HOME, dtype=torch.float32, device=dev).repeat_interleave(E, 0)
    env.reset()
    ids = torch.arange(N, device=dev)
    M.maybe_set_random_prone_orientation(
        env,
        ids,
        prone_prob=1.0,
        face_down_prob=1.0 if START == "down" else 0.0,
        side_prob=0.0,
        prone_z_min=0.035,
        prone_z_max=0.05 if START == "down" else 0.114,
    )
    for _ in range(25):
        env.step(torch.zeros(N, 14, device=dev))
    drift = torch.zeros(N, 14, device=dev)
    for t in range(T):
        drift = 0.9 * drift + NOISE * 0.436 * torch.randn(N, 14, device=dev)
        env.step(A[:, t] + drift)
    z = r.data.root_link_pos_w[:, 2] - env.scene.terrain.env_origins[:, 2]
    g = -r.data.projected_gravity_b[:, 2]
    if ROLL:
        gb = r.data.projected_gravity_b
        fd = (gb[:, 0] * FD_SIGN > 0.8).float()
        up = fd.view(P, E).mean(1)
        shaped = (gb[:, 0] * FD_SIGN).view(P, E).mean(1) * 0.1
        return (up + shaped).cpu().numpy(), up.cpu().numpy()
    up = ((z > 0.122) & (g > 0.9)).float().view(P, E).mean(1)
    shaped = (-(z - 0.133).abs() * 20 + g).view(P, E).mean(1) * 0.1
    return (up + shaped).cpu().numpy(), up.cpu().numpy()


rng = np.random.default_rng(0)
if INIT_JSON:
    mu = np.array(json.load(open(INIT_JSON)))
    sd = np.full(len(mu), 0.22)
else:
    k0 = [0, -1.25, -2.23, 2.37, 0, 1.25, 2.23, -2.37, 1.43, -0.04] if START == "down" else [0, 0.45, -1.4, 0.9, 0, -0.45, 1.4, -0.9, -1.0, 0]
    mu = np.array(k0 * NK + [0.8] * NK)
    sd = np.r_[np.tile(np.array([0.5, 1.0, 1.0, 1.0] * 2 + [1.0, 1.0]), NK), [0.4] * NK]

best_f, best_x = -9.0, mu.copy()
for gen in range(GENS):
    Xs = mu + sd * rng.standard_normal((P, len(mu)))
    Xs[0] = best_x
    f, up = evaluate(Xs)
    idx = np.argsort(f)[::-1]
    if f[idx[0]] > best_f:
        best_f, best_x = float(f[idx[0]]), Xs[idx[0]].copy()
    el = Xs[idx[:6]]
    mu = el.mean(0)
    sd = 0.6 * sd + 0.4 * el.std(0) + 0.025
    print(
        f"[{MODE}] gen {gen:3d}/{GENS} best_up={up[idx[0]]:.2f} (cand0={up[0]:.2f}) top6_mean={up[idx[:6]].mean():.2f}",
        flush=True,
    )
    with open(OUT_JSON, "w") as fp:
        json.dump(best_x.tolist(), fp)
print(f"[{MODE}] DONE best_fitness={best_f:.3f} saved -> {OUT_JSON}", flush=True)
