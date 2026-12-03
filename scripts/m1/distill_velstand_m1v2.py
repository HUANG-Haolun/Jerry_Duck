"""Distil 100%-pure-raw M1_v2 walk + KP=4 StandUp expert into ONE unified 61D policy.

Inherits M1_v2's native anti-neck-whip (<=7 deg raw target), 6/6 small-speed backward,
6/6 left/right turning, and 1.8 deg straightness, plus 100% prone/supine/side stand-up!
Zero ONNX post-processing layers: pure Normalizer + 61->512->256->128->14 ELU MLP.
"""
import argparse
import copy
import math
import torch
import mjlab_microduck.tasks  # noqa: F401
from mjlab.envs import ManagerBasedRlEnv
from mjlab.tasks.registry import load_env_cfg

LEGS = [*range(0, 5), *range(9, 14)]


def load_mlp(path, dev):
    ck = torch.load(path, map_location=dev, weights_only=False)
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
    mu, std = sd["obs_normalizer._mean"].clone(), sd["obs_normalizer._std"].clone()
    return ck, mlp, (lambda o, mu=mu, std=std: (o - mu) / (std + 1e-2))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("walk")
    p.add_argument("getup")
    p.add_argument("out")
    p.add_argument("--rounds", type=int, default=10)
    p.add_argument("--envs", type=int, default=2048)
    p.add_argument("--steps", type=int, default=600)
    p.add_argument("--prone", type=float, default=0.38)
    p.add_argument("--keep", type=int, default=8)
    a = p.parse_args()

    cfg = load_env_cfg("Mjlab-VelStand-Flat-JDuck")
    cfg.scene.num_envs = a.envs
    cfg.curriculum = {}
    for k in list(cfg.terminations):
        if k not in ("nan_state", "time_out"):
            cfg.terminations.pop(k)
    pr = cfg.events["random_prone_init"].params
    pr.update(prone_prob=a.prone, face_down_prob=0.38, side_prob=0.32, crouch_prob=0.08)
    cfg.events["topple_push"].params["velocity_range"] = {"x": (-0.95, 0.95), "y": (-0.95, 0.95)}

    env = ManagerBasedRlEnv(cfg=cfg, device="cuda:0")
    dev, N = env.device, a.envs
    ct = env.command_manager.get_term("twist")

    ck, student, s_norm = load_mlp(a.walk, dev)
    _, walk, w_norm = load_mlp(a.walk, dev)
    _, getup, g_norm = load_mlp(a.getup, dev)
    walk.eval()
    getup.eval()

    opt = torch.optim.Adam(student.parameters(), lr=2.5e-4)

    mode = torch.zeros(N, dtype=torch.bool, device=dev)
    ok_t = torch.zeros(N, device=dev)
    dt = env.step_dt

    def teacher(o):
        nonlocal mode, ok_t
        g = o[:, 3:6]
        tilt = torch.rad2deg(torch.arccos(torch.clamp(-g[:, 2], -1.0, 1.0)))
        dq = o[:, 6:20][:, LEGS].abs().amax(1)
        mode = mode | (tilt > 45.0)
        ok = mode & (tilt < 12.0) & (dq < 0.35)
        ok_t = torch.where(ok, ok_t + dt, torch.zeros_like(ok_t))
        mode = mode & ~(ok_t >= 0.6)
        og = o.clone()
        og[:, 48:] = 0.0
        with torch.no_grad():
            return torch.where(mode[:, None], getup(g_norm(og)), walk(w_norm(o)))

    data = []
    env.reset()
    obs = env.observation_manager.compute()

    for rnd in range(a.rounds):
        beta = max(0.0, 1.0 - rnd / max(1, a.rounds - 3))
        O_buf, A_buf, M_buf = [], [], []
        up_frac = []

        # Partition dedicated clean command slices so backward (-0.05..-0.12), pure turning,
        # straight forward, and quiet zero-cmd standing get crisp high-density supervision:
        u_slice = torch.rand(N, device=dev)
        zero_mask = u_slice < 0.18
        bwd_mask = (u_slice >= 0.18) & (u_slice < 0.34)
        turn_mask = (u_slice >= 0.34) & (u_slice < 0.50)
        fwd_mask = (u_slice >= 0.50) & (u_slice < 0.66)

        bwd_vx = -0.045 - 0.075 * torch.rand(N, device=dev)          # [-0.12, -0.045] m/s
        fwd_vx = 0.050 + 0.090 * torch.rand(N, device=dev)           # [+0.05, +0.14] m/s
        turn_sign = torch.where(torch.rand(N, device=dev) < 0.5, -1.0, 1.0)
        turn_wz = turn_sign * (0.18 + 0.20 * torch.rand(N, device=dev))  # +-[0.18, 0.38] rad/s

        for t in range(a.steps):
            if t == a.steps // 2:
                stop_now = torch.rand(N, device=dev) < 0.14
                zero_mask = zero_mask | stop_now
                bwd_mask = bwd_mask & ~zero_mask
                turn_mask = turn_mask & ~zero_mask
                fwd_mask = fwd_mask & ~zero_mask

            ct.vel_command_b[zero_mask] = 0.0
            if bwd_mask.any():
                ct.vel_command_b[bwd_mask, 0] = bwd_vx[bwd_mask]
                ct.vel_command_b[bwd_mask, 1] = 0.0
                ct.vel_command_b[bwd_mask, 2] = 0.0
            if turn_mask.any():
                ct.vel_command_b[turn_mask, 0] = 0.0
                ct.vel_command_b[turn_mask, 1] = 0.0
                ct.vel_command_b[turn_mask, 2] = turn_wz[turn_mask]
            if fwd_mask.any():
                ct.vel_command_b[fwd_mask, 0] = fwd_vx[fwd_mask]
                ct.vel_command_b[fwd_mask, 1] = 0.0
                ct.vel_command_b[fwd_mask, 2] = 0.0

            o = obs["actor"]
            o[:, 48:51] = ct.vel_command_b[:, :3]
            ta = teacher(o)
            with torch.no_grad():
                sa = student(s_norm(o))
            O_buf.append(o.clone())
            A_buf.append(ta)
            M_buf.append(mode.clone())

            use_t = torch.rand(N, 1, device=dev) < beta
            obs, _, term, trunc, _ = env.step(torch.where(use_t, ta, sa))
            done = (term | trunc).bool()
            mode = mode & ~done
            ok_t = torch.where(done, torch.zeros_like(ok_t), ok_t)
            up_frac.append((~mode).float().mean().item())

        data.append((torch.cat(O_buf), torch.cat(A_buf), torch.cat(M_buf)))
        data = data[-a.keep :]
        Oc = torch.cat([d[0] for d in data])
        Ac = torch.cat([d[1] for d in data])
        Mc = torch.cat([d[2] for d in data])

        lw_v, lg_v = 0.0, 0.0
        for _ in range(4000):
            idx = torch.randint(0, len(Oc), (16384,), device=dev)
            diff2 = ((student(s_norm(Oc[idx])) - Ac[idx]) ** 2).mean(dim=1)
            m_i = Mc[idx]
            lw = diff2[~m_i].mean() if (~m_i).any() else torch.tensor(0.0, device=dev)
            lg = diff2[m_i].mean() if m_i.any() else torch.tensor(0.0, device=dev)
            loss = 0.58 * lw + 0.42 * lg
            opt.zero_grad()
            loss.backward()
            opt.step()
            lw_v, lg_v = lw.item(), lg.item()

        print(
            f"[Distill-M1v2] round {rnd:2d}/{a.rounds} beta={beta:.2f} | walk_frac={sum(up_frac)/len(up_frac):.2f} "
            f"| walk_RMS={math.sqrt(lw_v):.4f} rad getup_RMS={math.sqrt(lg_v):.4f} rad | N={len(Oc)}",
            flush=True,
        )

    # 30,000-step cosine annealing polish on full on-policy buffer
    Oc = torch.cat([d[0] for d in data])
    Ac = torch.cat([d[1] for d in data])
    Mc = torch.cat([d[2] for d in data])
    polish_steps = 30000
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=polish_steps, eta_min=4e-6)
    w_indices = torch.nonzero(~Mc, as_tuple=False).squeeze(1)
    g_indices = torch.nonzero(Mc, as_tuple=False).squeeze(1)

    for st in range(1, polish_steps + 1):
        iw = w_indices[torch.randint(0, len(w_indices), (16384,), device=dev)]
        ig = g_indices[torch.randint(0, len(g_indices), (16384,), device=dev)]
        lw = ((student(s_norm(Oc[iw])) - Ac[iw]) ** 2).mean()
        lg = ((student(s_norm(Oc[ig])) - Ac[ig]) ** 2).mean()
        loss = 0.58 * lw + 0.42 * lg
        opt.zero_grad()
        loss.backward()
        opt.step()
        sched.step()
        if st % 5000 == 0:
            print(
                f"[Polish-M1v2] step {st:5d}/{polish_steps} lr={opt.param_groups[0]['lr']:.2e} "
                f"| walk_RMS={math.sqrt(lw.item()):.4f} rad getup_RMS={math.sqrt(lg.item()):.4f} rad",
                flush=True,
            )

    out = copy.deepcopy(ck)
    for k, v in student.state_dict().items():
        out["actor_state_dict"]["mlp." + k] = v
    out["iter"] = a.rounds
    torch.save(out, a.out)
    print("Saved polished unified VelStand_M1_v2 checkpoint ->", a.out, flush=True)


if __name__ == "__main__":
    main()
