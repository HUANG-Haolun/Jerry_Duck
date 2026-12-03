"""Evaluate candidate StandUp checkpoints (.pt + exported .onnx) across 5 states x 128 envs and pick the best."""
import json
import math
import sys
import numpy as np
import onnxruntime as ort
import torch
import mjlab_microduck.tasks  # noqa: F401
from mjlab.tasks.registry import load_env_cfg
from mjlab.envs import ManagerBasedRlEnv
from mjlab_microduck.tasks import mdp as M
from mjlab_microduck.tasks.jduck_sitstand_env_cfg import JDUCK_SIT_OVERRIDES

# Usage: pick_best_getup.py <best_link_prefix> <cand1.pt:cand1.onnx> <cand2.pt:cand2.onnx> ...
OUT_PREFIX = sys.argv[1]
PAIRS = [arg.split(":") for arg in sys.argv[2:]]
T = 6.0

cfg = load_env_cfg("Mjlab-StandUp-Flat-JDuck")
cfg.scene.num_envs = 128
cfg.episode_length_s = T + 2
for k in [k for k in cfg.events if any(x in k for x in ("push", "tip", "jerk", "topple"))]:
    cfg.events[k].interval_range_s = (1e6, 1e6)
for k in ("set_ground_state", "random_prone_init", "spawn_from_replay"):
    cfg.events.pop(k, None)
cfg.curriculum = {k: v for k, v in cfg.curriculum.items() if "prone" not in k and "ground_state" not in k and "push" not in k}
for k in ("fell_over", "fallen_too_long"):
    cfg.terminations.pop(k, None)

env = ManagerBasedRlEnv(cfg=cfg, device="cuda:0")
r = env.scene["robot"]
ct = env.command_manager.get_term("twist")


def spawn(state):
    torch.manual_seed(42)
    env.reset()
    ids = torch.arange(env.num_envs, device=env.device)
    if state == "standing":
        return
    if state == "squat":
        M.set_random_ground_state(
            env, ids, face_down_prob=0, face_up_prob=0, sitting_prob=1, standing_prob=0,
            sitting_joint_overrides=JDUCK_SIT_OVERRIDES, sitting_joint_noise_std=0.03,
            sitting_tilt_max=math.radians(3), sitting_z_min=0.108, sitting_z_max=0.112,
            standing_z_min=0.136, standing_z_max=0.14
        )
    else:
        M.maybe_set_random_prone_orientation(
            env, ids, prone_prob=1.0, face_down_prob=1.0 if state == "face_down" else 0.0,
            side_prob=1.0 if state == "side" else 0.0, prone_z_min=0.035, prone_z_max=0.114
        )
    for _ in range(10):
        env.step(torch.zeros(env.num_envs, 14, device=env.device))


best_score = -1e9
best_pair = None
summary = {}

for pt_path, onnx_path in PAIRS:
    sess = ort.InferenceSession(onnx_path, providers=["CPUExecutionProvider"])
    in_name = sess.get_inputs()[0].name
    res = {}
    for state in ("standing", "squat", "face_down", "face_up", "side"):
        spawn(state)
        obs = env.observation_manager.compute()
        t_up = np.full(env.num_envs, np.nan)
        for step in range(int(T / 0.02)):
            ct.vel_command_b[:] = 0
            o = obs["actor"].cpu().numpy().astype(np.float32)
            act = np.concatenate([sess.run(None, {in_name: o[i:i+1]})[0] for i in range(len(o))])
            obs, *_ = env.step(torch.from_numpy(act).to(env.device))
            z = (r.data.root_link_pos_w[:, 2] - env.scene.terrain.env_origins[:, 2]).cpu().numpy()
            tilt = np.degrees(np.arccos(np.clip(-r.data.projected_gravity_b[:, 2].cpu().numpy(), -1, 1)))
            up = (tilt < 25) & (z > 0.122)
            t_up = np.where(np.isnan(t_up) & up, step * 0.02, t_up)
        z = (r.data.root_link_pos_w[:, 2] - env.scene.terrain.env_origins[:, 2]).cpu().numpy()
        tilt = np.degrees(np.arccos(np.clip(-r.data.projected_gravity_b[:, 2].cpu().numpy(), -1, 1)))
        rate = float(((tilt < 25) & (z > 0.122)).mean())
        med_t = float(np.nanmedian(t_up)) if np.any(~np.isnan(t_up)) else 6.0
        res[state] = {"rate": round(rate, 4), "med_s": round(med_t, 2)}

    # Weighted score: face_down, face_up, side carry highest weight, penalize slow get-up
    avg_fall_rate = (res["face_down"]["rate"] + res["face_up"]["rate"] + res["side"]["rate"]) / 3.0
    avg_all_rate = sum(v["rate"] for v in res.values()) / 5.0
    avg_fall_time = (res["face_down"]["med_s"] + res["face_up"]["med_s"] + res["side"]["med_s"]) / 3.0
    score = 100.0 * avg_fall_rate + 30.0 * avg_all_rate - 2.0 * avg_fall_time
    summary[onnx_path] = {"score": round(score, 2), "states": res}
    print(f"[GetUp Eval] {onnx_path}: score={score:.2f} | " + " ".join(f"{k}:{v['rate']*100:.0f}%({v['med_s']:.1f}s)" for k, v in res.items()), flush=True)
    if score > best_score:
        best_score = score
        best_pair = (pt_path, onnx_path)

import shutil
shutil.copy2(best_pair[0], OUT_PREFIX + ".pt")
shutil.copy2(best_pair[1], OUT_PREFIX + ".onnx")
with open(OUT_PREFIX + "_eval.json", "w") as fp:
    json.dump({"winner_pt": best_pair[0], "winner_onnx": best_pair[1], "summary": summary}, fp, indent=2)
print(f"WINNER -> {best_pair[1]} (score={best_score:.2f}) copied to {OUT_PREFIX}.{{pt,onnx}}", flush=True)
