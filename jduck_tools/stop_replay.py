#!/usr/bin/env python3
"""Branch a MuJoCo rollout from a logged jduck_run.py stop.

The log provides joint states, trunk orientation and angular velocity. The
body's linear velocity and foot contacts are unobserved. Run with both
--base-vx and --anchor-foot to check sensitivity to their initialization.

Use a matched battery.csv with --supply trace to replay measured voltage.
--supply demand instead estimates voltage from simulated per-servo demand.
That model was cross-checked on the two November 23 N9d logs. It is a
simulation sensitivity model and has no measured current or individual
servo input voltages.
"""
from __future__ import annotations

import argparse
from collections import deque
from pathlib import Path

import mujoco
import numpy as np

from calibration import JOINTS, Calibration, load_servo_map
from jduck_run import CONTROL_DT, Joints, Policy, StandHold
from real_calib import Bus, LEGS, SLOW_HEAD, make_robot
from servo_bus import ADC_MAX, ADC_MIN, CMD_MOVE
from sim_robot import SimImu, SimRobot

HERE = Path(__file__).resolve().parent
FW = dict(K=4, FF=0, DB=0, floor=0, timeout_ms=200)
V_REFERENCE = 7.72  # unloaded step-test voltage for the nominal actuator fit
STALL, NO_LOAD = 1.4, 6.5
FULL_RATE = [i for i in range(len(JOINTS)) if i not in SLOW_HEAD]


def demand(target, position, velocity, rad_per_count):
    """Supply demand proxy based on PWM duty and estimated motor back EMF."""
    duty = np.clip((target - position) * (FW["K"] / (255 * rad_per_count)), -1, 1)
    return float(np.maximum(duty * (duty - velocity / NO_LOAD), 0).sum())


def initialize(robot, joints, observation, home, previous_target, base_vx, anchor_foot):
    """Initialize from a logged pre-inference frame and an explicit support assumption."""
    model, data = robot.m, robot.d
    gravity = observation[3:6].astype(float)
    gravity /= np.linalg.norm(gravity)
    data.qpos[3:7] = [1 - gravity[2], -gravity[1], gravity[0], 0]
    data.qpos[3:7] /= np.linalg.norm(data.qpos[3:7])
    q = home + observation[6:20]
    data.qpos[robot.qa] = q
    data.qvel[robot.va] = observation[20:34]
    data.qvel[3:6] = observation[:3]
    mujoco.mj_forward(model, data)

    corners = []
    for side in ("left", "right"):
        geom = model.geom(f"{side}_foot_collision").id
        rotation = data.geom_xmat[geom].reshape(3, 3)
        corner = data.geom_xpos[geom] - rotation @ (np.sign(rotation[2]) * model.geom_size[geom])
        corners.append((corner, model.geom_bodyid[geom]))
    corner, body = min(corners, key=lambda entry: entry[0][2])
    if anchor_foot:
        jacobian = np.empty((3, model.nv))
        mujoco.mj_jac(model, data, jacobian, None, corner, body)
        data.qvel[:3] = np.clip(-jacobian @ data.qvel, -0.32, 0.32)
    else:
        data.qvel[:3] = [base_vx, 0, 0]
    data.qpos[2] -= corner[2] + 0.0005

    # These targets were already present on the board when the branch frame was sampled.
    for i, sid in enumerate(joints.ids):
        adc = int(round(joints.cal[i].to_adc(float(previous_target[i]), joints.k)))
        adc = max(ADC_MIN, min(ADC_MAX, adc))
        SimRobot.command(robot, sid, CMD_MOVE, adc)
        joints.target_sent[i] = joints.cal[i].to_rad(adc, joints.k)
    mujoco.mj_forward(model, data)
    return q


def replay(args, log, battery, policy):
    t = log["t"]
    command = log["cmd"]
    last_move = np.flatnonzero(np.abs(command).sum(axis=1) > 1e-6)
    if not last_move.size or last_move[-1] + 1 >= len(t):
        raise SystemExit("日志必须包含运动指令和随后至少一拍零指令")
    zero = last_move[-1] + 1
    start = int(np.searchsorted(t, t[zero] + args.phase))
    if start < 4 or start >= len(t):
        raise SystemExit("--phase 选到日志范围外")

    median_period = float(np.median(np.diff(t[max(0, start - 30) : start + 1])))
    wire = float(np.median((log["el"] - log["t_pol"]) / log["active"].sum(1)))
    cal = Calibration.load(HERE / "calibration.yaml")
    servo_map = load_servo_map(HERE / "servo_map.yaml")
    home = policy.home
    robot = make_robot(cal, servo_map, home, FW, 0, 0, STALL, 0, 5, 0.05, NO_LOAD)
    for name in ("left_foot_collision", "right_foot_collision", "floor"):
        geom = robot.m.geom(name).id
        robot.m.geom_friction[geom, 0] = args.foot_mu
        robot.m.geom_solref[geom, 0] = args.contact_time
    bus = Bus(robot, wire)
    joints = Joints(bus, cal, servo_map, np.radians(5))
    obs0 = log["obs"][start]
    q = initialize(robot, joints, obs0, home, log["target_sent"][start - 1], args.base_vx, args.anchor_foot)
    imu = SimImu(robot)
    stand = StandHold(args.home_delay, args.home_fade)
    if start >= zero:
        stand.zero_since = 0.0
    stand_offset = np.zeros(len(JOINTS), np.float32)
    stand_offset[[JOINTS.index("left_ankle"), JOINTS.index("right_ankle")]] = np.radians(
        [args.stand_ankle_deg, -args.stand_ankle_deg]
    )
    cmd = np.zeros(13, np.float32)
    qd = obs0[20:34].copy()
    last = obs0[34:48].copy()
    sample_q = q.copy()
    sample_t = np.full(len(JOINTS), -median_period)
    load = deque(
        (demand(log["target_sent"][k], log["q"][k], log["obs"][k + 1, 20:34], joints.k)
         for k in range(start - 4, start)),
        maxlen=4,
    )
    leg_rate = np.radians(args.stop_leg_rate) / policy.action_scale
    out = []
    data = robot.d
    sim_dt = robot.m.opt.timestep
    wall = t[start]
    for frame in range(start, start + int(np.ceil(args.seconds / median_period))):
        begin = data.time
        observed_frame = min(frame, len(t) - 1)
        cmd[:3] = command[observed_frame]
        period = t[frame + 1] - t[frame] if frame + 1 < len(t) else median_period
        if args.supply == "trace":
            volts = float(np.interp(wall, battery["monotonic_s"], battery["battery_v"]))
        elif args.supply == "demand":
            volts = args.idle_v - 0.197 - 0.219 * np.mean(load)
        else:
            volts = args.idle_v
        strength = max(0.5, volts / V_REFERENCE)
        robot.stall, robot.no_load = STALL * strength, NO_LOAD * strength

        gyro, gravity = (obs0[:3], obs0[3:6]) if frame == start else imu.read()
        alpha = stand.scale(cmd[:3], (frame - zero) * CONTROL_DT)
        policy_obs = np.concatenate([gyro, gravity, q - home, qd, last, cmd]).astype(np.float32)
        act = policy(policy_obs) * alpha + (1 - alpha) * stand_offset / policy.action_scale
        if leg_rate > 0 and frame >= zero:
            act[LEGS] = np.clip(act[LEGS], last[LEGS] - leg_rate, last[LEGS] + leg_rate)
        active = FULL_RATE + SLOW_HEAD[frame % 2 :: 2]
        new_q = joints.move(home + act * policy.action_scale, q, active)
        sampled_at = data.time
        for j in active:
            speed = (new_q[j] - sample_q[j]) / max(0.001, sampled_at - sample_t[j])
            qd[j] += policy.qd_ema * (speed - qd[j])
            sample_q[j], sample_t[j] = new_q[j], sampled_at
        last, q = act, new_q
        load.append(demand(joints.target_sent, q, qd, joints.k))
        steps = round((period - (data.time - begin)) / sim_dt)
        if steps > 0:
            robot.step(steps * sim_dt)
        wall += period
        tilt = robot.tilt_deg()
        _, gravity = imu.read()
        pitch = np.degrees(np.arctan2(gravity[0], -gravity[2]))
        max_error = np.degrees(np.max(np.abs(joints.target_sent[LEGS] - q[LEGS])))
        out.append((wall - t[zero], tilt, pitch, volts, alpha, max_error))
        if tilt >= args.max_tilt:
            break
    return np.asarray(out)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("log", type=Path)
    p.add_argument("--policy", type=Path, required=True)
    p.add_argument("--phase", type=float, default=0.0, help="branch time relative to the first zero frame in seconds")
    p.add_argument("--seconds", type=float, default=1.0)
    p.add_argument("--foot-mu", type=float, default=0.8)
    p.add_argument("--contact-time", type=float, default=0.02)
    p.add_argument("--base-vx", type=float, default=0.05)
    p.add_argument("--anchor-foot", action="store_true")
    p.add_argument("--supply", choices=("fixed", "trace", "demand"), default="fixed")
    p.add_argument("--battery-csv", type=Path)
    p.add_argument("--idle-v", type=float, default=V_REFERENCE)
    p.add_argument("--home-delay", type=float, default=0.4)
    p.add_argument("--home-fade", type=float, default=0.4)
    p.add_argument("--stand-ankle-deg", type=float, default=3)
    p.add_argument("--stop-leg-rate", type=float, default=0, help="experimental cap in degrees per control tick")
    p.add_argument("--max-tilt", type=float, default=20)
    p.add_argument("--out", type=Path, help="save the simulated timeline as CSV")
    a = p.parse_args()
    if a.supply == "trace" and a.battery_csv is None:
        p.error("--supply trace requires --battery-csv")
    numeric = (a.phase, a.seconds, a.base_vx, a.idle_v, a.foot_mu, a.contact_time, a.home_delay,
               a.home_fade, a.stand_ankle_deg, a.stop_leg_rate, a.max_tilt)
    if not np.isfinite(numeric).all():
        p.error("numeric arguments must be finite")
    if min(a.seconds, a.idle_v, a.contact_time, a.home_fade, a.max_tilt) <= 0:
        p.error("duration, voltage, contact time, HOME fade and tilt limit must be positive")
    if min(a.foot_mu, a.home_delay, a.stop_leg_rate) < 0:
        p.error("friction, HOME delay and action rate limit must be nonnegative")
    with np.load(a.log) as source:
        required = {"t", "el", "t_pol", "cmd", "active", "obs", "q", "target_sent", "home", "joints"}
        if missing := required.difference(source.files):
            p.error(f"log is missing {', '.join(sorted(missing))}")
        log = {key: source[key] for key in required}
    battery = None
    if a.battery_csv:
        battery = np.genfromtxt(a.battery_csv, delimiter=",", names=True, ndmin=1)
        if not {"monotonic_s", "battery_v"}.issubset(battery.dtype.names or ()):
            p.error("battery CSV needs monotonic_s and battery_v columns")
        if (len(battery) < 2 or not np.all(np.diff(battery["monotonic_s"]) > 0)
                or not np.isfinite(battery["battery_v"]).all()):
            p.error("battery CSV needs at least two samples in ascending monotonic order")
    policy = Policy(a.policy)
    if log["joints"].tolist() != JOINTS or not np.allclose(log["home"], policy.home, atol=1e-4):
        p.error("policy and log must use the same joint order and HOME pose")
    log_sim = replay(a, log, battery, policy)
    if a.out:
        np.savetxt(a.out, log_sim, fmt="%.6f", delimiter=",", comments="",
                   header="zero_seconds,tilt_deg,pitch_deg,voltage_v,policy_weight,max_leg_error_deg")
    print(f"tilt peak {log_sim[:, 1].max():.2f}° | pitch [{log_sim[:, 2].min():.2f}, {log_sim[:, 2].max():.2f}]°"
          f" | minimum voltage {log_sim[:, 3].min():.2f} V | end {log_sim[-1, 0]:+.3f} s"
          f" | {'tilt stop' if log_sim[-1, 1] >= a.max_tilt else 'complete'}")


if __name__ == "__main__":
    main()
