#!/usr/bin/env python3
"""jduck on-board 50 Hz policy runner (Taishanpi RK3566 or any Linux box).

    python3 jduck_tools/jduck_run.py --port /dev/ttyS3 --policy jduck_walk.onnx --dry-run
    python3 jduck_tools/jduck_run.py --port /dev/ttyS3 --policy jduck_walk.onnx

One control tick (20 ms), with the same observation as training (61D):

    [ base_ang_vel(3) | projected_gravity(3) | q - HOME (14) | qd (14) | last_action (14) | command (13) ]

  - q comes from the servo ADC via calibration.yaml. qd is a finite difference of
    q, because the servo's own 40 ms speed is too coarse.
  - Angular velocity and gravity come from the IMU in the trunk_base frame. The
    IMU axis mapping is set in --imu-config (see imu_lsm6dsv16x.py).
  - target = HOME + action, converted to ADC with calibration.yaml and clamped to
    the calibrated range (minus a margin), then sent as CMD 0x01.

Safety:
  - --dry-run reads sensors and runs the policy but never powers the servos.
  - Any read failure, a NaN, or a tilt beyond --max-tilt makes every servo relax.
  - Ctrl+C makes every servo relax.
  - Start with the robot HUNG UP (feet off the ground).

Commands come from the keyboard in this terminal (same keys as infer_policy.py),
or from an Xbox pad via /dev/input/js* with --gamepad.
"""

from __future__ import annotations

import argparse
import math
import os
import select
import sys
import termios
import time
import tty
from contextlib import contextmanager
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from calibration import JOINTS, Calibration, load_servo_map  # noqa: E402
from servo_bus import ADC_MAX, ADC_MIN, CMD_MOVE, ServoBus  # noqa: E402

CONTROL_DT = 0.02
CMD_DIM = 13
HEAD_JOINTS = {"neck_pitch", "head_pitch", "head_yaw", "head_roll"}
FULL_RATE_HEAD_JOINTS = {"neck_pitch", "head_pitch"}


# ---------------------------------------------------------------- policy
class Policy:
    """ONNX policy plus the HOME pose stored in its metadata at export."""

    def __init__(self, path: Path):
        import onnxruntime as ort

        self.sess = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
        self.inp = self.sess.get_inputs()[0].name
        self.out = self.sess.get_outputs()[0].name
        meta = self.sess.get_modelmeta().custom_metadata_map
        names = meta.get("joint_names", "").split(",")
        if names != JOINTS:
            raise SystemExit(f"ONNX joint order {names} != expected {JOINTS}")
        self.home = np.array([float(x) for x in meta["default_joint_pos"].split(",")], np.float32)
        self.action_scale = float(meta.get("action_scale", "1.0"))
        # qd low-pass used in training (JDUCK_QD_EMA); 1 = raw finite difference
        self.qd_ema = float(meta.get("jduck_qd_ema", "1"))
        n_in = self.sess.get_inputs()[0].shape[1]
        if n_in != 61:
            raise SystemExit(f"policy expects {n_in}D obs, this runner builds 61D")

    def __call__(self, obs: np.ndarray) -> np.ndarray:
        return self.sess.run([self.out], {self.inp: obs[None].astype(np.float32)})[0][0]


class PolicySwitch:
    """Walk policy while upright, stand-up policy after a fall (until VelStand works on jduck).
    Fall: tilt > fall_deg → get-up. Back to walking: tilt < up_deg AND every leg joint within
    leg_tol of HOME, held for hold_s. Both policies share the 61-D obs and HOME."""

    LEGS = [*range(0, 5), *range(9, 14)]

    def __init__(self, walk: Policy, getup: Policy, fall_deg=45.0, up_deg=12.0, leg_tol=0.35, hold_s=0.6):
        self.walk, self.getup = walk, getup
        self.fall_deg, self.up_deg, self.leg_tol, self.hold_s = fall_deg, up_deg, leg_tol, hold_s
        self.active, self.ok_since, self.switches = walk, None, 0

    def select(self, tilt_deg: float, dq: np.ndarray, t: float) -> Policy:
        if self.active is self.walk:
            if tilt_deg > self.fall_deg:
                self.active, self.ok_since = self.getup, None
                self.switches += 1
        else:
            ok = tilt_deg < self.up_deg and np.abs(dq[self.LEGS]).max() < self.leg_tol
            if not ok:
                self.ok_since = None
            elif self.ok_since is None:
                self.ok_since = t
            elif t - self.ok_since >= self.hold_s:
                self.active = self.walk
                self.switches += 1
        return self.active


class StandHold:
    """At zero command, fade the action to 0 (= hold HOME) instead of running the policy.

    2026-11-12: every walk policy for the stock firmware stood worse than plain HOME (O15b right foot forward,
    O18a leaning back 7° and falling backwards), while --hold-home stands still. The policy only walks:
    `delay_s` after the command goes to 0 the action fades to 0 over `fade_s`; a nonzero command hands
    control straight back (the policy keeps seeing the true last_action, so it restarts from what it sent).
    A separate post-walk delay lets the policy finish a stop while keeping the initial standing behavior.
    scale() returns the factor applied to the raw policy action this tick.
    """

    def __init__(self, delay_s: float = 0.4, fade_s: float = 0.4, post_walk_delay_s: float | None = None):
        self.delay_s, self.fade_s = delay_s, max(1e-3, fade_s)
        self.post_walk_delay_s = delay_s if post_walk_delay_s is None else post_walk_delay_s
        self.has_moved = False
        self.zero_since = None

    def scale(self, cmd3, t: float) -> float:
        if float(np.abs(np.asarray(cmd3)).sum()) > 1e-6:
            self.has_moved = True
            self.zero_since = None
            return 1.0
        if self.zero_since is None:
            self.zero_since = t
        delay = self.post_walk_delay_s if self.has_moved else self.delay_s
        u = t - self.zero_since - delay
        return float(np.clip(1.0 - u / self.fade_s, 0.0, 1.0))


class HeadingHold:
    """Lock initial heading during pure straight forward/backward walking."""

    def __init__(self, gain: float = 0.85):
        self.gain = gain
        self.last_time = None
        self.error = 0.0
        self.correction = 0.0

    def update(self, cmd3, gyro, gravity, t: float, stopping: bool = False) -> float:
        vx, vy, wz = cmd3
        if stopping or abs(vx) <= 0.01 or abs(vy) > 1e-6 or abs(wz) > 1e-6 or float(gravity[2]) > -0.90:
            self.last_time = None
            self.error = self.correction = 0.0
            return 0.0
        if self.last_time is not None:
            dt = min(0.05, max(0.0, t - self.last_time))
            yaw_rate = -float(np.dot(gravity[1:3], gyro[1:3])) / max(0.7, 1.0 - float(gravity[0]) ** 2)
            self.error = float(np.clip(self.error + yaw_rate * dt, -0.6, 0.6))
            gain_at_speed = np.clip((abs(vx) - 0.01) / 0.025, 0.0, 1.0)
            target = np.clip(-self.gain * self.error, -0.18, 0.18) * gain_at_speed
            self.correction += (1.0 - math.exp(-dt / 0.08)) * (target - self.correction)
        self.last_time = t
        return float(self.correction)


# ---------------------------------------------------------------- joints
class Joints:
    """14 servos over the bus: ADC <-> URDF rad via calibration.yaml."""

    def __init__(self, bus: ServoBus, cal: Calibration, servo_map: dict[str, int],
                 margin_rad: float):
        missing = [j for j in JOINTS if j not in servo_map or not cal.joints.get(j) or not cal.joints[j].complete]
        if missing:
            raise SystemExit(f"not calibrated / no servo ID: {missing}")
        self.bus, self.k = bus, cal.k_rad_per_count
        self.cal = [cal.joints[j] for j in JOINTS]
        self.ids = [servo_map[j] for j in JOINTS]
        self.last_failed_id = None
        self.retry_count = 0
        lo_hi = [c.urdf_range(self.k, margin_rad) for c in self.cal]
        self.q_lo = np.array([a for a, _ in lo_hi], np.float32)
        self.q_hi = np.array([b for _, b in lo_hi], np.float32)
        self.target_sent = np.full(len(JOINTS), np.nan, np.float32)
        self.target_limited = np.zeros(len(JOINTS), bool)

    def _to_q(self, i: int, adc: int) -> float:
        return self.cal[i].to_rad(adc, self.k)

    def read_relaxed(self, q_prev: np.ndarray | None = None,
                     indices=None) -> np.ndarray | None:
        """Positions in rad, sending CMD 0x03 (motor OFF). Use only while unpowered:
        before the ramp, and in --dry-run.  Unread joints retain q_prev."""
        q = np.empty(len(JOINTS), np.float32) if q_prev is None else q_prev.copy()
        indices = range(len(JOINTS)) if indices is None else indices
        self.last_failed_id = None
        for i in indices:
            sid = self.ids[i]
            r = self.bus.relax(sid)
            if r is None:
                self.retry_count += 1
                r = self.bus.relax(sid)
                if r is None:
                    self.last_failed_id = sid
                    return None
            q[i] = self._to_q(i, r.pos)
        return q

    def move(self, q_target: np.ndarray, q_prev: np.ndarray | None = None,
             indices=None) -> np.ndarray | None:
        """Send selected targets and return positions; unread joints retain q_prev."""
        clipped = np.clip(q_target, self.q_lo, self.q_hi)
        q = np.empty(len(JOINTS), np.float32) if q_prev is None else q_prev.copy()
        indices = range(len(JOINTS)) if indices is None else indices
        self.last_failed_id = None
        for i in indices:
            sid = self.ids[i]
            adc = int(round(self.cal[i].to_adc(float(clipped[i]), self.k)))
            safe_adc = max(ADC_MIN, min(ADC_MAX, adc))
            r = self.bus.transact(sid, CMD_MOVE, safe_adc)
            if r is None:
                self.retry_count += 1
                r = self.bus.transact(sid, CMD_MOVE, safe_adc)
                if r is None:
                    self.last_failed_id = sid
                    return None
            self.target_sent[i] = self._to_q(i, safe_adc)
            self.target_limited[i] = clipped[i] != q_target[i] or safe_adc != adc
            q[i] = self._to_q(i, r.pos)
        return q

    def relax_all(self) -> None:
        for _ in range(2):
            for sid in self.ids:
                self.bus.relax(sid)


# ---------------------------------------------------------------- IMU
class NoImu:
    """Upright, still. Only for --dry-run without an IMU."""

    def read(self):
        return np.zeros(3, np.float32), np.array([0.0, 0.0, -1.0], np.float32)


def quat_to_gravity(qw, qx, qy, qz) -> np.ndarray:
    """Body-frame unit gravity from a body->world quaternion (same as training)."""
    v = np.array([0.0, 0.0, -1.0])
    q_vec = np.array([qx, qy, qz])
    a = v * (2.0 * qw * qw - 1.0)
    b = np.cross(-q_vec, v) * qw * 2.0   # inverse rotation
    c = q_vec * np.dot(q_vec, v) * 2.0
    return (a + b + c).astype(np.float32)


# ---------------------------------------------------------------- commands
@contextmanager
def raw_keys():
    if not sys.stdin.isatty():
        yield
        return
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setcbreak(fd)
        yield
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


class Commands:
    """13D command block: [vx, vy, wz, head(4), body(6)]."""

    def __init__(self, vmax=(0.25, 0.15, 0.8), slew_per_s=(0.12, 0.12, 0.6)):
        self.vmax = vmax
        self.slew = np.array(slew_per_s, np.float32)
        self.goal = np.zeros(CMD_DIM, np.float32)
        self.cmd = np.zeros(CMD_DIM, np.float32)
        self._last_t = None
        self.quit = False
        self.js = None

    def open_gamepad(self, dev: str) -> None:
        self.js = os.open(dev, os.O_RDONLY | os.O_NONBLOCK)
        self.axes = [0.0] * 8

    def _poll_fd(self, fd: int, vx: float, vy: float, wz: float) -> None:
        buf = bytearray()
        while select.select([fd], [], [], 0)[0]:
            chunk = os.read(fd, 64)
            if not chunk:
                break
            buf.extend(chunk)
            if buf.endswith(b"\x1b") or buf.endswith(b"\x1b[") or buf.endswith(b"\x1bO"):
                if select.select([fd], [], [], 0.010)[0]:
                    buf.extend(os.read(fd, 64))
        i = 0
        n = len(buf)
        tokens = []
        while i < n:
            b0 = buf[i]
            if b0 == 0x1B:
                if i + 2 < n and buf[i + 1] in (0x5B, 0x4F):
                    code = chr(buf[i + 2])
                    tok = {"A": "up", "B": "down", "C": "right", "D": "left"}.get(code, "")
                    if tok:
                        tokens.append(tok)
                    i += 3
                    continue
                i += 1
                continue
            tokens.append(chr(b0))
            i += 1
        for ch in tokens:
            c = self.goal
            prev = c[:3].copy()
            if ch in ("up", "w", "W"):
                if c[0] < -0.085: c[0] = -0.08
                elif c[0] < -1e-4: c[0] = 0.0
                elif c[0] < 0.075: c[0] = min(vx, 0.08)
                else: c[0] = min(vx, round(float(c[0]) + 0.03, 2))
            elif ch in ("down", "s", "S"):
                if c[0] > 0.085: c[0] = 0.08
                elif c[0] > 1e-4: c[0] = 0.0
                elif c[0] > -0.075: c[0] = -min(vx, 0.08)
                else: c[0] = max(-vx, round(float(c[0]) - 0.03, 2))
            elif ch == "left":
                if c[2] < -0.31: c[2] = -0.30
                elif c[2] < -1e-4: c[2] = 0.0
                elif c[2] < 0.29: c[2] = min(wz, 0.30)
                else: c[2] = min(wz, round(float(c[2]) + 0.12, 2))
            elif ch == "right":
                if c[2] > 0.31: c[2] = 0.30
                elif c[2] > 1e-4: c[2] = 0.0
                elif c[2] > -0.29: c[2] = -min(wz, 0.30)
                else: c[2] = max(-wz, round(float(c[2]) - 0.12, 2))
            elif ch in ("a", "A"):
                c[1] = 0.0 if c[1] < -1e-4 else min(vy, round(float(c[1]) + 0.05, 2))
            elif ch in ("d", "D"):
                c[1] = 0.0 if c[1] > 1e-4 else max(-vy, round(float(c[1]) - 0.05, 2))
            elif ch == " ":
                c[:3] = 0.0
            if not np.allclose(c[:3], prev):
                sys.stdout.write(f"\r[按键目标] vx={c[0]:+.2f} vy={c[1]:+.2f} wz={c[2]:+.2f}                                        \n")
                sys.stdout.flush()

    def poll(self) -> None:
        vx, vy, wz = self.vmax
        # keyboard: MUST use unbuffered os.read(fd) — never mix select() with buffered sys.stdin.read()!
        if sys.stdin.isatty():
            self._poll_fd(sys.stdin.fileno(), vx, vy, wz)
        # gamepad (Linux joystick API: 8-byte events)
        if self.js is not None:
            try:
                while True:
                    ev = os.read(self.js, 8)
                    if len(ev) < 8:
                        break
                    _, value, etype, number = np.frombuffer(ev, dtype=np.dtype("<u4,<i2,u1,u1"))[0]
                    if etype & 0x02 and number < len(self.axes):
                        self.axes[number] = value / 32767.0
            except BlockingIOError:
                pass
            dz = lambda a: 0.0 if abs(a) < 0.12 else a  # noqa: E731
            # Xbox on xpad: 0 LX, 1 LY, 3 RX (2 is LT on most mappings)
            self.goal[0] = -dz(self.axes[1]) * vx
            self.goal[1] = -dz(self.axes[0]) * vy
            self.goal[2] = -dz(self.axes[3]) * wz
        now = time.monotonic()
        dt = CONTROL_DT if self._last_t is None else min(0.1, max(0.0, now - self._last_t))
        self._last_t = now
        stop_slew = np.array([0.32, 0.25, 1.2], np.float32)
        eff_slew = np.where(np.abs(self.goal[:3]) < np.abs(self.cmd[:3]) - 1e-5, stop_slew, self.slew)
        step = eff_slew * dt
        self.cmd[:3] += np.clip(self.goal[:3] - self.cmd[:3], -step, step)


# ---------------------------------------------------------------- main loop
def run(args) -> None:
    cal = Calibration.load(args.cal)
    servo_map = load_servo_map(args.map)
    policy = Policy(args.policy)
    switch = PolicySwitch(policy, Policy(args.getup_policy)) if args.getup_policy else None
    if switch is not None and np.abs(switch.getup.home - policy.home).max() > 1e-4:
        raise SystemExit("两个策略的 HOME 不一样")
    if args.imu_config:
        import yaml
        chip = (yaml.safe_load(Path(args.imu_config).read_text()) or {}).get("chip", "LSM6DSV16X")
        if chip == "ICM42688P":            # the robot's IMU (SPI, /dev/spidev3.0, libjduck_icm.so)
            from imu_spi_board import Imu
        else:
            from imu_lsm6dsv16x import Imu
        imu = Imu.from_config(args.imu_config)
    elif args.dry_run:
        print("⚠ 没有 --imu-config：dry-run 用假的 IMU（水平静止）")
        imu = NoImu()
    else:
        raise SystemExit("真机运行需要 --imu-config")
    cmds = Commands((args.max_vx, args.max_vy, args.max_wz))
    stand = StandHold(args.stand_hold_delay_s, args.stand_hold_fade_s,
                      args.stand_hold_post_walk_delay_s) if args.stand_hold else None
    heading = HeadingHold() if args.heading_hold else None
    if not math.isfinite(args.stand_ankle_deg) or abs(args.stand_ankle_deg) > 10:
        raise SystemExit("--stand-ankle-deg 必须在 -10 到 10 度之间")
    if args.stand_ankle_deg and stand is None and not args.hold_home:
        raise SystemExit("--stand-ankle-deg 需要 --stand-hold 或 --hold-home")
    stand_home_offset = np.zeros(len(JOINTS), np.float32)
    stand_home_offset[JOINTS.index("left_ankle")] = math.radians(args.stand_ankle_deg)
    stand_home_offset[JOINTS.index("right_ankle")] = -math.radians(args.stand_ankle_deg)
    if args.gamepad:
        cmds.open_gamepad(args.gamepad)

    bus = ServoBus(args.port, args.baud, args.timeout, args.direction)
    joints = Joints(bus, cal, servo_map, math.radians(args.limit_margin_deg))
    home = policy.home
    last_action = np.zeros(len(JOINTS), np.float32)
    q = joints.read_relaxed()
    if q is None:
        raise SystemExit(f"读不到全部 14 个舵机（失败 ID {joints.last_failed_id}）")
    print("当前姿态与 HOME 的差（度）：", np.round(np.degrees(q - home), 1))

    if not args.dry_run:
        print(f"\n⚠ 即将上电，先用 {args.ramp_s:.0f} s 慢慢移到 HOME。机器人要吊起来！")
        if not args.yes and input("继续？[y/N] ").strip().lower() != "y":
            joints.relax_all()
            return
        # ramp to HOME (each reply also gives us the position)
        q_start = q.copy()
        n = max(1, int(args.ramp_s / CONTROL_DT))
        try:
            for i in range(1, n + 1):
                t0 = time.monotonic()
                _, grav_ramp = imu.read()
                tilt_ramp = math.degrees(math.acos(max(-1.0, min(1.0, -float(grav_ramp[2])))))
                if tilt_ramp > args.max_tilt:
                    raise RuntimeError(
                        f"ramp 时倾斜 {tilt_ramp:.0f}° > {args.max_tilt}°")
                q_new = joints.move(q_start + (home - q_start) * (i / n))
                if q_new is None:
                    raise RuntimeError(f"ramp 时舵机 ID {joints.last_failed_id} 无应答")
                q = q_new
                time.sleep(max(0.0, CONTROL_DT - (time.monotonic() - t0)))
        except BaseException:
            try:
                joints.relax_all()
            finally:
                bus.close()
            raise
        print("已到 HOME。按键: ↑/↓ 前进后退(跨死区±0.08) | ←/→ 左右转弯 | A/D 左右横移 | 空格 急停 | Ctrl+C 安全退出")

    # Legs, neck pitch and head pitch update every tick; yaw and roll alternate.
    full_rate_indices = [i for i, name in enumerate(JOINTS)
                         if name not in HEAD_JOINTS or name in FULL_RATE_HEAD_JOINTS]
    slow_head_indices = [i for i, name in enumerate(JOINTS)
                         if name in HEAD_JOINTS and name not in FULL_RATE_HEAD_JOINTS]
    sample_q = q.copy()
    sample_t = np.full(len(JOINTS), time.monotonic() - CONTROL_DT)
    qd_f = np.zeros(len(JOINTS), np.float32)
    worst_dt = 0.0
    loop_times = []
    LOG = {k: [] for k in ('t', 'el', 't_pol', 'q', 'target', 'raw_action', 'action', 'gyro', 'grav', 'cmd',
                          'active', 'obs', 'target_sent', 'target_limited', 'retry_count')}
    tick = 0
    stop_reason = "quit"
    tilt = math.nan
    ang_vel = grav = np.full(3, np.nan, np.float32)
    control_started = time.monotonic()
    try:
        with raw_keys():
            while not cmds.quit:
                t0 = time.monotonic()
                cmds.poll()
                if args.walk_test_vx:
                    # One conservative forward pulse, then remain at zero speed.
                    # This is deterministic and safer than a persistent key command.
                    u = t0 - control_started - args.walk_test_delay_s
                    ramp = max(0.1, args.walk_test_ramp_s)
                    hold = max(0.0, args.walk_test_hold_s)
                    if u <= 0:
                        vx_test = 0.0
                    elif u < ramp:
                        vx_test = args.walk_test_vx * (u / ramp)
                    elif u < ramp + hold:
                        vx_test = args.walk_test_vx
                    elif u < 2 * ramp + hold:
                        vx_test = args.walk_test_vx * (1 - (u - ramp - hold) / ramp)
                    else:
                        vx_test = 0.0
                    cmds.cmd[:3] = (vx_test, 0.0, 0.0)
                ang_vel, grav = imu.read()
                tilt = math.degrees(math.acos(max(-1.0, min(1.0, -float(grav[2])))))
                if switch is None and tilt > args.max_tilt:
                    stop_reason = "tilt"
                    print(f"\n倾斜 {tilt:.0f}° > {args.max_tilt}°，卸力停止")
                    break
                qd = qd_f
                cmd_pol = cmds.cmd.copy()
                cmd_pol[2] *= args.wz_scale              # policies over-turn: send less yaw than the key asks
                if args.turn_vx_trim and not args.walk_test_vx and abs(float(cmds.goal[0])) < 1e-4 and abs(float(cmd_pol[2])) > 0.05:
                    cmd_pol[0] += float(args.turn_vx_trim) * min(1.0, abs(float(cmd_pol[2])) / 0.25)
                if heading is not None:
                    cmd_pol[2] += heading.update(cmds.cmd[:3], ang_vel, grav, t0, stopping=(not args.walk_test_vx and abs(float(cmds.goal[0])) <= 0.01))
                obs = np.concatenate([ang_vel, grav, q - home, qd, last_action, cmd_pol]).astype(np.float32)
                if not np.isfinite(obs).all():
                    stop_reason = "invalid_observation"
                    print("\nobs 有 NaN，卸力停止")
                    break
                pol = policy
                if switch is not None:
                    pol = switch.select(tilt, q - home, tick * CONTROL_DT)
                    if pol is switch.getup:
                        obs[48:] = 0.0                   # the get-up policy runs at zero command
                raw_action = (np.zeros(len(JOINTS), np.float32) if args.hold_home else
                              pol(obs).astype(np.float32))
                if not np.isfinite(raw_action).all() or np.abs(raw_action).max() > args.max_abs_action:
                    stop_reason = "invalid_action"
                    print(f"\n策略输出异常 max|a|={np.abs(raw_action).max():.2f}，卸力停止")
                    break
                if args.dry_run or args.hold_home or args.policy_blend_s <= 0:
                    blend = 1.0
                else:
                    blend = min(1.0, (tick + 1) * CONTROL_DT / args.policy_blend_s)
                stand_scale = stand.scale(cmds.cmd[:3], tick * CONTROL_DT) if stand is not None else 1.0
                blend *= stand_scale
                action = raw_action * blend
                if args.hold_home:
                    # After the initial ramp to the policy HOME, move to the stand target over at least 1 s.
                    stand_offset_scale = min(1.0, (tick + 1) * CONTROL_DT / max(1.0, args.policy_blend_s))
                else:
                    stand_offset_scale = 1.0 - stand_scale
                action += stand_offset_scale * stand_home_offset / policy.action_scale
                if args.action_ema > 0:
                    action = (1 - args.action_ema) * action + args.action_ema * last_action
                last_action = action
                target = home + action * policy.action_scale
                phase = tick % args.head_rate_div
                active = full_rate_indices + slow_head_indices[phase::args.head_rate_div]
                t_pol = time.monotonic() - t0
                q_new = (joints.read_relaxed(q, active) if args.dry_run else
                         joints.move(target, q, active))
                if q_new is None:
                    stop_reason = "servo_timeout"
                    print(f"\n舵机 ID {joints.last_failed_id} 两次无应答，卸力停止")
                    break
                sampled_at = time.monotonic()
                for i in active:
                    dt_i = max(1e-3, sampled_at - sample_t[i])
                    raw_qd = (q_new[i] - sample_q[i]) / dt_i
                    qd_f[i] += policy.qd_ema * (raw_qd - qd_f[i])
                    sample_q[i] = q_new[i]
                    sample_t[i] = sampled_at
                q = q_new
                tick += 1
                el = time.monotonic() - t0
                loop_times.append(el)
                if args.log:
                    active_mask = np.zeros(len(JOINTS), bool)
                    active_mask[active] = True
                    for key, value in (
                        ('t', t0), ('el', el), ('t_pol', t_pol), ('q', q), ('target', target),
                        ('raw_action', raw_action), ('action', action), ('gyro', ang_vel),
                        ('grav', grav), ('cmd', cmd_pol[:3]), ('active', active_mask),
                        ('obs', obs), ('target_sent', joints.target_sent),
                        ('target_limited', joints.target_limited), ('retry_count', joints.retry_count),
                    ):
                        LOG[key].append(np.array(value))
                worst_dt = max(worst_dt, el)
                if tick % 50 == 0:
                    sys.stdout.write(
                        f"\rcmd vx={cmds.cmd[0]:+.2f} vy={cmds.cmd[1]:+.2f} wz={cmds.cmd[2]:+.2f} | "
                        f"tilt {tilt:4.1f}° | loop {el * 1000:4.1f} ms (worst {worst_dt * 1000:4.1f}) "
                        f"| max|a| {np.abs(action).max():.2f} | retry {joints.retry_count}   ")
                    sys.stdout.flush()
                if args.max_ticks and tick >= args.max_ticks:
                    stop_reason = "max_ticks"
                    break
                time.sleep(max(0.0, CONTROL_DT - (time.monotonic() - t0)))
    except KeyboardInterrupt:
        stop_reason = "interrupt"
        print("\n收到停止信号，正在卸力")
    except Exception:
        stop_reason = "exception"
        raise
    finally:
        stop_t = time.monotonic()
        joints.relax_all()
        bus.close()
        if LOG['t'] and args.log:
            np.savez(args.log, home=home, joints=np.array(JOINTS), policy=str(args.policy),
                     stop_reason=stop_reason, stop_t=stop_t, stop_tilt=tilt,
                     stop_gyro=ang_vel, stop_grav=grav, stop_retry_count=joints.retry_count,
                     stop_servo_id=joints.last_failed_id if joints.last_failed_id is not None else -1,
                     **{k: np.stack(v) for k, v in LOG.items()})
            print(f"\n已记录 {len(LOG['t'])} 拍到 {args.log}")
        if loop_times:
            ms = np.asarray(loop_times) * 1000
            print("\n已卸力。loop p50 %.1f / p95 %.1f / max %.1f ms（目标 < 20 ms）" %
                  (np.percentile(ms, 50), np.percentile(ms, 95), ms.max()))
        else:
            print("\n已卸力。没有完成控制周期")


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", required=True)
    p.add_argument("--policy", type=Path, required=True)
    p.add_argument("--baud", type=int, default=230400)
    p.add_argument("--direction", default="none", choices=["none", "rts", "rts-inv"])
    p.add_argument("--timeout", type=float, default=0.006,
                   help="每个舵机应答超时（秒）；单次失败会对同一 ID 重试一次")
    p.add_argument("--cal", type=Path, default=HERE / "calibration.yaml")
    p.add_argument("--map", type=Path, default=HERE / "servo_map.yaml")
    p.add_argument("--imu-config", type=Path, default=None)
    p.add_argument("--gamepad", default=None, help="例如 /dev/input/js0")
    p.add_argument("--dry-run", action="store_true", help="只读传感器 + 跑策略，不给舵机上电")
    p.add_argument("--action-ema", type=float, default=0.0,
                   help="动作平滑：发出 = (1-a)*新动作 + a*上一拍动作；0 = 关")
    p.add_argument("--log", type=Path, default=None,
                   help="把每一拍的 q / 目标 / 动作 / IMU / 指令存成 .npz（给 jitter_compare.py、real_calib.py 用）")
    p.add_argument("--getup-policy", type=Path, default=None,
                   help="摔倒（倾斜 > 45°）后切到这个起身策略，站稳后切回 --policy；给了它 --max-tilt 不生效")
    p.add_argument("--max-ticks", type=int, default=0, help="完成指定控制周期后正常退出；0 表示持续运行")
    p.add_argument("--head-rate-div", type=int, default=2, choices=[1, 2],
                   help="2=头部偏航和侧倾交替更新，腿、脖子俯仰和头部俯仰每拍更新")
    p.add_argument("--ramp-s", type=float, default=3.0)
    p.add_argument("--hold-home", action="store_true",
                   help="首次上电测试：慢移到 HOME 后只保持 HOME，不执行策略动作")
    p.add_argument("--stand-hold", action="store_true",
                   help="零指令时不跑策略，动作渐变到 0 保持 HOME；给速度立即交回策略（StandHold）")
    p.add_argument("--stand-hold-delay-s", type=float, default=0.4, help="松开按键后多久开始收回 HOME")
    p.add_argument("--stand-hold-fade-s", type=float, default=0.4, help="收回 HOME 用几秒")
    p.add_argument("--stand-hold-post-walk-delay-s", type=float,
                   help="走过以后，速度归零到收回 HOME 的等待时间，默认同 --stand-hold-delay-s")
    p.add_argument("--stand-ankle-deg", type=float, default=0.0,
                   help="--stand-hold 或 --hold-home 的零速目标相对策略 HOME：左踝 +角度、右踝 −角度")
    p.add_argument("--yes", action="store_true", help="已确认安全条件，跳过交互式上电提示")
    p.add_argument("--policy-blend-s", type=float, default=3.0,
                   help="上电后用多少秒从 HOME 平滑加入策略输出")
    p.add_argument("--max-abs-action", type=float, default=5.0,
                   help="任一策略原始输出超过此值立即卸力")
    p.add_argument("--max-vx", type=float, default=0.08)
    p.add_argument("--max-vy", type=float, default=0.05)
    p.add_argument("--max-wz", type=float, default=0.25)
    p.add_argument("--turn-vx-trim", type=float, default=0.0, help="纯原地转弯时叠加的 vx 补偿(如 -0.032 抵消前移漂移)")
    p.add_argument("--wz-scale", type=float, default=1.0,
                   help="发给策略的转向指令 = 按键 × 这个系数（O21b/O22 在 0.25 rad/s 下多转 25–40%%，可设 0.75）")
    p.add_argument("--heading-hold", action="store_true",
                   help="实验选项：仅直向前进时用陀螺仪小幅修正航向")
    p.add_argument("--walk-test-vx", type=float, default=0.0,
                   help="一次性前进测试速度；结束后自动回到零速度")
    p.add_argument("--walk-test-delay-s", type=float, default=6.0)
    p.add_argument("--walk-test-ramp-s", type=float, default=0.5)
    p.add_argument("--walk-test-hold-s", type=float, default=1.0)
    p.add_argument("--max-tilt", type=float, default=50.0, help="超过就卸力（给了 --getup-policy 时不生效）")
    p.add_argument("--limit-margin-deg", type=float, default=5.0)
    args = p.parse_args()
    if args.stand_hold_post_walk_delay_s is not None:
        if not args.stand_hold:
            p.error("--stand-hold-post-walk-delay-s requires --stand-hold")
        if not math.isfinite(args.stand_hold_post_walk_delay_s) or args.stand_hold_post_walk_delay_s < 0:
            p.error("--stand-hold-post-walk-delay-s must be finite and nonnegative")
    if abs(args.walk_test_vx) > args.max_vx:
        p.error("abs(--walk-test-vx) must be <= --max-vx")
    run(args)


if __name__ == "__main__":
    main()
