"""Audit a RAW (zero post-processing) ONNX policy under walking, abrupt stops, zero-offset, and heavy pushes:
Checks:
  1. Max |neck_pitch_tgt| and |head_pitch_tgt| when pushed to 12..18 deg tilt (must NOT whip head 60..90 deg!)
  2. Leg tracking error |tgt - q| p95 & max (without any external knee22 clamp!)
  3. Zero-command standing quietness (deg/tick) & tilted-calibration tolerance (±2.5 deg zero offset)
  4. Push-recovery survival across 16 directional pushes during walk & stand
"""
import argparse, json, math, sys
from pathlib import Path
import numpy as np

ROOT = Path.home() / "rl_control"
sys.path.insert(0, str(ROOT / "jduck_tools"))
import jduck_run  # noqa: E402
import sim_robot as S  # noqa: E402
from calibration import Calibration, load_servo_map  # noqa: E402

LEGS = [*range(0, 5), *range(9, 14)]
KNEES = [3, 12]

def run_audit(onnx_path: Path) -> dict:
    cal = Calibration.load(ROOT / "jduck_tools/calibration.yaml")
    smap = load_servo_map(ROOT / "jduck_tools/servo_map.yaml")
    pol = jduck_run.Policy(onnx_path)
    fw = dict(K=4.0, FF=0.0, DB=0.0, floor=0.0, timeout_ms=200, params=True)

    max_neck_tgt_deg = 0.0
    max_headp_tgt_deg = 0.0
    max_neck_q_deg = 0.0
    knee_errs = []
    leg_errs = []
    stand_dtgts = []
    survived = 0
    total = 0

    scenarios = [
        ("stand_zero_off", (0.0, 0.0, 0.0), 2.5, [(3.0, 0.28, 0.0), (6.0, -0.24, 0.0), (9.0, 0.0, 0.28)]),
        ("fwd_push_stop",  (0.12, 0.0, 0.0), 2.0, [(2.5, 0.30, 0.0), (5.0, 0.0, -0.28)]),
        ("bwd_push_stop",  (-0.10, 0.0, 0.0), 2.0, [(2.5, -0.25, 0.0), (5.0, 0.0, 0.25)]),
        ("side_L_push",    (0.0, 0.07, 0.0), 2.0, [(2.5, 0.22, 0.22)]),
        ("side_R_push",    (0.0, -0.07, 0.0), 2.0, [(2.5, 0.22, -0.22)]),
        ("turn_walk",      (0.10, 0.0, 0.30), 2.0, [(3.0, -0.22, 0.20)]),
    ]

    for seed in (0, 1, 2):
        for sc_name, cmd_main, z_deg, pushes in scenarios:
            total += 1
            z_off = np.radians(np.random.default_rng(500 + seed).uniform(-z_deg, z_deg, 14))
            robot = S.SimRobot(cal, smap, pol.home, fw=fw, seed=seed, friction=0.02,
                               stall=1.4, no_load=6.5, zero_offset=z_off)
            bus = S.SimBus(robot)
            joints = jduck_run.Joints(bus, cal, smap, math.radians(5))
            imu = S.SimImu(robot)
            home = pol.home
            q = joints.move(home)
            q_old = q.copy()
            qd_f = np.zeros(14, np.float32)
            last = np.zeros(14, np.float32)
            dt = jduck_run.CONTROL_DT
            tp = None
            fell = False
            push_idx = 0
            for tick in range(int(11.0 / dt)):
                t_now = tick * dt
                if push_idx < len(pushes) and t_now >= pushes[push_idx][0]:
                    _, vx_p, vy_p = pushes[push_idx]
                    robot.d.qvel[0] += vx_p
                    robot.d.qvel[1] += vy_p
                    push_idx += 1
                cmd = np.zeros(13, np.float32)
                if 1.0 <= t_now < 7.5:
                    cmd[:3] = cmd_main
                t_used = robot.d.time
                w, g = imu.read()
                qd_f += pol.qd_ema * ((q - q_old) / dt - qd_f)
                obs = np.concatenate([w, g, q - home, qd_f, last, cmd]).astype(np.float32)
                act = pol(obs).astype(np.float32)
                last = act
                tgt = home + act * pol.action_scale
                q_new = joints.move(tgt)

                max_neck_tgt_deg = max(max_neck_tgt_deg, abs(math.degrees(tgt[5])))
                max_headp_tgt_deg = max(max_headp_tgt_deg, abs(math.degrees(tgt[6])))
                max_neck_q_deg = max(max_neck_q_deg, abs(math.degrees(q_new[5])))
                err_deg = np.degrees(np.abs(tgt - q))
                knee_errs.extend(err_deg[KNEES].tolist())
                leg_errs.extend(err_deg[LEGS].tolist())
                if sc_name == "stand_zero_off" and 1.2 <= t_now <= 2.8 and tp is not None:
                    stand_dtgts.append(float(np.degrees(np.abs(tgt - tp)[LEGS]).mean()))
                tp = tgt
                q_old, q = q, q_new
                robot.step(max(0.0, dt - (robot.d.time - t_used)))
                if robot.tilt_deg() > 35.0:
                    fell = True
                    break
            if not fell:
                survived += 1

    return {
        "push_survival": f"{survived}/{total}",
        "survived": survived,
        "total": total,
        "max_neck_tgt_deg": round(max_neck_tgt_deg, 1),
        "max_headp_tgt_deg": round(max_headp_tgt_deg, 1),
        "max_neck_q_deg": round(max_neck_q_deg, 1),
        "knee_err_p95_deg": round(float(np.percentile(knee_errs, 95)), 1),
        "knee_err_max_deg": round(float(np.max(knee_errs)), 1),
        "leg_err_p95_deg": round(float(np.percentile(leg_errs, 95)), 1),
        "stand_jitter_deg_per_tick": round(float(np.mean(stand_dtgts)) if stand_dtgts else 99.0, 3),
    }

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("onnx", type=Path)
    args = ap.parse_args()
    print(json.dumps(run_audit(args.onnx), indent=2, ensure_ascii=False))
