"""Build hardware-protected ONNX graphs for M1_v2 and VelStand_M1_v2:
- Leaves lateral hip_yaw / hip_roll [0, 1, 9, 10] free for instant lateral catch steps!
- Clamps sagittal anti-windup |tgt - q| on hip_pitch/ankle (26 deg) & knee (22 deg)
  so obs[34:48] (last_action) never winds up 75..97 deg during sagittal recovery.
- Clamps 2-sided head/neck to [-7, +4] deg pitch, [-5, +5] deg yaw/roll, |tgt - q| <= 12 deg.
- On velstand, smoothly gates protection on only when tilt <= 28 deg (100% free >= 35 deg).
"""
import argparse
from pathlib import Path
import numpy as np
import onnx
from onnx import helper, numpy_helper


def build(src: Path, dst: Path, mode: str) -> None:
    model = onnx.load(str(src))
    graph = model.graph
    assert graph.node[-1].output[0] == "actions"
    graph.node[-1].output[0] = "thl_raw"

    err_lim = np.array([
        1e6,               # 0 left_hip_yaw   (free for fast yaw/lateral catch)
        1e6,               # 1 left_hip_roll  (free for fast lateral foot placement)
        np.radians(26.0),  # 2 left_hip_pitch
        np.radians(22.0),  # 3 left_knee
        np.radians(26.0),  # 4 left_ankle
        np.radians(12.0),  # 5 neck_pitch
        np.radians(12.0),  # 6 head_pitch
        np.radians(12.0),  # 7 head_yaw
        np.radians(12.0),  # 8 head_roll
        1e6,               # 9 right_hip_yaw
        1e6,               # 10 right_hip_roll
        np.radians(26.0),  # 11 right_hip_pitch
        np.radians(22.0),  # 12 right_knee
        np.radians(26.0),  # 13 right_ankle
    ], dtype=np.float32)

    cmd_gather_idx = np.array([0, 0, 0, 0, 0, 51, 52, 53, 54, 0, 0, 0, 0, 0], dtype=np.int64)
    cmd_mask = np.array([0, 0, 0, 0, 0, 1, 1, 1, 1, 0, 0, 0, 0, 0], dtype=np.float32)

    abs_lo = np.full(14, -1e6, dtype=np.float32)
    abs_hi = np.full(14, +1e6, dtype=np.float32)
    abs_lo[[5, 6]] = np.radians(-7.0)
    abs_hi[[5, 6]] = np.radians(+4.0)
    abs_lo[[7, 8]] = np.radians(-5.0)
    abs_hi[[7, 8]] = np.radians(+5.0)

    graph.initializer.extend([
        numpy_helper.from_array(np.arange(6, 20, dtype=np.int64), "thl_q_idx"),
        numpy_helper.from_array(err_lim, "thl_err_lim"),
        numpy_helper.from_array(cmd_gather_idx, "thl_cmd_idx"),
        numpy_helper.from_array(cmd_mask, "thl_cmd_mask"),
        numpy_helper.from_array(abs_lo, "thl_abs_lo"),
        numpy_helper.from_array(abs_hi, "thl_abs_hi"),
    ])

    def node(op, inputs, out, **attrs):
        graph.node.append(helper.make_node(op, inputs, [out], **attrs))

    node("Gather", ["obs", "thl_q_idx"], "thl_q_rel", axis=1)
    node("Add", ["thl_q_rel", "thl_err_lim"], "thl_q_hi")
    node("Sub", ["thl_q_rel", "thl_err_lim"], "thl_q_lo")
    node("Min", ["thl_raw", "thl_q_hi"], "thl_s1_hi")
    node("Max", ["thl_s1_hi", "thl_q_lo"], "thl_s1")

    node("Gather", ["obs", "thl_cmd_idx"], "thl_cmd_raw", axis=1)
    node("Mul", ["thl_cmd_raw", "thl_cmd_mask"], "thl_cmd_ref")
    node("Add", ["thl_cmd_ref", "thl_abs_lo"], "thl_lo_bound")
    node("Add", ["thl_cmd_ref", "thl_abs_hi"], "thl_hi_bound")
    node("Max", ["thl_s1", "thl_lo_bound"], "thl_s2_lo")

    if mode == "walk":
        node("Min", ["thl_s2_lo", "thl_hi_bound"], "actions")
    elif mode == "velstand":
        node("Min", ["thl_s2_lo", "thl_hi_bound"], "thl_prot")
        # Upright gate: 100% protected at tilt <= 28 deg (grav_z <= -0.883),
        # 100% free at tilt >= 35 deg (grav_z >= -0.819) so GetUp crouch-rise is completely unhindered!
        graph.initializer.extend([
            numpy_helper.from_array(np.array([5], dtype=np.int64), "thl_gz_idx"),
            numpy_helper.from_array(np.array([[-0.819]], dtype=np.float32), "thl_gz_hi"),
            numpy_helper.from_array(np.array([[-1.0 / 0.064]], dtype=np.float32), "thl_gz_scale"),
            numpy_helper.from_array(np.array([[0.0]], dtype=np.float32), "thl_zero"),
            numpy_helper.from_array(np.array([[1.0]], dtype=np.float32), "thl_one"),
        ])
        node("Gather", ["obs", "thl_gz_idx"], "thl_gz", axis=1)
        node("Sub", ["thl_gz", "thl_gz_hi"], "thl_gz_diff")
        node("Mul", ["thl_gz_diff", "thl_gz_scale"], "thl_w_raw")
        node("Max", ["thl_w_raw", "thl_zero"], "thl_w_lo")
        node("Min", ["thl_w_lo", "thl_one"], "thl_w_up")
        node("Sub", ["thl_one", "thl_w_up"], "thl_w_fall")
        node("Mul", ["thl_prot", "thl_w_up"], "thl_p_up")
        node("Mul", ["thl_raw", "thl_w_fall"], "thl_p_fall")
        node("Add", ["thl_p_up", "thl_p_fall"], "actions")

    onnx.checker.check_model(model)
    onnx.save(model, str(dst))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("src", type=Path)
    ap.add_argument("dst", type=Path)
    ap.add_argument("--mode", choices=["walk", "velstand"], required=True)
    args = ap.parse_args()
    build(args.src, args.dst, args.mode)
