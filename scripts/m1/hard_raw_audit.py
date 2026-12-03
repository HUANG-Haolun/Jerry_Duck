"""Verify 100% RAW ONNX has NO backward/forward neck whipping on real Dec-02 crash obs & 7.4V backward pitch kicks."""
import json, math, sys
from pathlib import Path
import numpy as np

sys.path.insert(0, "/home/navi/rl_control/jduck_tools")
import jduck_run as JR
import sim_robot as S
from calibration import Calibration, load_servo_map

def check_raw(onnx_path: Path) -> dict:
    pol = JR.Policy(onnx_path)
    # 1. Replay early pre-runaway observations (0..1.96s) of real hardware crash log N3yXkR1X
    n3y = Path("/home/navi/jduck_ops/real_logs_dec02/m1_hl_walk_N3yXkR1X/walk.npz")
    n3y_neck_min, n3y_neck_max = 0.0, 0.0
    if n3y.exists():
        z = np.load(n3y, allow_pickle=True)
        t = z["t"]; t0 = t[np.where(z["cmd"][:, 0] > 0.04)[0][0]]
        obs_early = z["obs"][(t >= t0) & (t <= t0 + 1.96)].copy()
        # Roll policy's own last_action forward on the real sensor trajectory!
        last = np.zeros(14, np.float32)
        acts = []
        for o in obs_early:
            o_use = o.copy()
            o_use[34:48] = last
            a = pol(o_use).astype(np.float32)
            last = a
            acts.append(a)
        acts = np.degrees(np.array(acts))
        n3y_neck_min = float(acts[:, 5].min())
        n3y_neck_max = float(acts[:, 5].max())

    # 2. 7.4V low-battery + real board calibration + backward angular/linear kicks
    cal = Calibration.load(Path("/home/navi/jduck_ops/real_logs_dec01/board_tools/calibration.yaml"))
    smap = load_servo_map(Path("/home/navi/rl_control/jduck_tools/servo_map.yaml"))
    fw = dict(S.SimRobot.FW_PD, K=4.0, FF=0.0, DB=0.0)
    surv, tot = 0, 0
    max_abs_neck, max_abs_headp = 0.0, 0.0
    bwd_vx = 0.0
    for seed in (0, 1, 2):
        for cmd_main, kicks in [
            ((0.09, 0.0, 0.0), [(2.2, -0.22, -1.0), (4.5, +0.24, +1.0)]),
            ((-0.05, 0.0, 0.0), [(3.5, -0.18, -0.8)]),
            ((-0.08, 0.0, 0.0), [(3.5, -0.20, -0.9)]),
        ]:
            tot += 1
            rob = S.SimRobot(cal, smap, pol.home, fw=fw, seed=seed, friction=0.015, stall=1.18, no_load=5.4)
            bus = S.SimBus(rob); joints = JR.Joints(bus, cal, smap, math.radians(5.0)); imu = S.SimImu(rob)
            q = joints.move(pol.home); q_old = q.copy(); qd_f = np.zeros(14, np.float32); last = np.zeros(14, np.float32)
            ki = 0; fell = False; x0 = 0.0
            for tick in range(300):
                t_now = tick * 0.02
                if tick == 50: x0 = float(rob.d.qpos[0])
                if ki < len(kicks) and t_now >= kicks[ki][0]:
                    _, dvx, dwy = kicks[ki]
                    rob.d.qvel[0] += dvx
                    rob.d.qvel[4] += dwy
                    ki += 1
                cmd = np.zeros(13, np.float32)
                if tick >= 50:
                    cmd[:3] = np.array(cmd_main, np.float32) * min(1.0, (tick - 50) / 15.0)
                t0_s = rob.d.time
                w, g = imu.read()
                qd_f += pol.qd_ema * ((q - q_old) / 0.02 - qd_f)
                obs = np.concatenate([w, g, q - pol.home, qd_f, last, cmd]).astype(np.float32)
                act = pol(obs).astype(np.float32); last = act
                tgt = pol.home + act * pol.action_scale
                max_abs_neck = max(max_abs_neck, abs(math.degrees(tgt[5])))
                max_abs_headp = max(max_abs_headp, abs(math.degrees(tgt[6])))
                q_old, q = q, joints.move(tgt)
                rem = 0.02 - (rob.d.time - t0_s)
                if rem > 0: rob.step(rem)
                if rob.tilt_deg() > 35.0:
                    fell = True; break
            if not fell:
                surv += 1
            if cmd_main[0] == -0.05 and seed == 0:
                bwd_vx = (float(rob.d.qpos[0]) - x0) / 5.0
    return {
        "bwd_kick_survival": f"{surv}/{tot}",
        "n3y_neck_deg_range": [round(n3y_neck_min, 1), round(n3y_neck_max, 1)],
        "max_abs_neck_deg": round(max_abs_neck, 1),
        "max_abs_headp_deg": round(max_abs_headp, 1),
        "vx_at_minus_0p05": round(bwd_vx, 4),
    }

if __name__ == "__main__":
    print(json.dumps(check_raw(Path(sys.argv[1])), indent=2))
